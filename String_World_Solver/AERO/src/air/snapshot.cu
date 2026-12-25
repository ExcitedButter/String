// The snapshot of the particles and the host values before a step, and its restore (snapshot.h; S2 section 4.9).
#include "snapshot.h"
#include "FluidEuler.h"
#include "air_arena.h"   // air::Arena: the compact buffer (S7 A3, P1)
#include "MetaData.h"
#include <new>
#include <stdexcept>
#include <string>

namespace {

constexpr int kFieldFloats = 15;   // pos 3, impulse 3, matT 9
static_assert(sizeof(double) + kFieldFloats * sizeof(float) == ParticleStore::kBytesPerParticle, "a particle's persistent fields: 68 bytes");
constexpr int kBlock = 256;

void CheckCuda(cudaError_t err, const char* what) {
    if (err != cudaSuccess) throw std::runtime_error(std::string("air snapshot: ") + what + ": " + cudaGetErrorString(err));
}

// a block of the air's arena; its out-of-memory (air::CudaBadAlloc, which carries the CUDA error's text) thrown with the snapshot's
// message as before the arena (S7 Task 6's review, M-5)
void* ArenaBlock(size_t n) {
    try {
        return air::Arena().allocate(std::ptrdiff_t(n));
    } catch (const std::bad_alloc& e) {
        throw std::runtime_error(std::string("air snapshot: cudaMalloc of the compact buffer: ") + e.what());
    }
}

// a device buffer for one call, from the air's arena (S7 A3, P1: was a cudaMalloc and a cudaFree per call): the call synchronises before it
// ends, so the block goes back to the cache with no work of this call still queued
struct DeviceBuffer {
    void* ptr = nullptr;
    size_t bytes = 0;
    explicit DeviceBuffer(size_t n) : ptr(ArenaBlock(n)), bytes(n) {}
    ~DeviceBuffer() { air::Arena().deallocate(static_cast<char*>(ptr), bytes); }
    DeviceBuffer(const DeviceBuffer&) = delete;
    DeviceBuffer& operator=(const DeviceBuffer&) = delete;
};

// the time of a call: an event recorded at its start and one at its end, on the default stream, which the step's kernels,
// thrust and the copies below all use
struct EventTimer {
    cudaEvent_t start = nullptr, stop = nullptr;
    EventTimer() {
        const cudaError_t a = cudaEventCreate(&start), b = cudaEventCreate(&stop);
        CheckCuda(a != cudaSuccess ? a : b, "cudaEventCreate");
        CheckCuda(cudaEventRecord(start, 0), "cudaEventRecord");
    }
    ~EventTimer() {
        if (start) cudaEventDestroy(start);
        if (stop) cudaEventDestroy(stop);
    }
    EventTimer(const EventTimer&) = delete;
    EventTimer& operator=(const EventTimer&) = delete;
    double elapsed_ms() {
        CheckCuda(cudaEventRecord(stop, 0), "cudaEventRecord");
        CheckCuda(cudaEventSynchronize(stop), "cudaEventSynchronize");
        float ms = 0;
        CheckCuda(cudaEventElapsedTime(&ms, start, stop), "cudaEventElapsedTime");
        return double(ms);
    }
};

// the compact buffer of n particles: start_time[n], then f[15][n] (pos x, y, z, impulse x, y, z, matT column by column)
__global__ void GatherParticlesKernel(const Particle* particles, size_t n, double* start_time, float* f) {
    const size_t i = size_t(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const Particle& p = particles[i];
    start_time[i] = p.start_time;
    for (int a = 0; a < 3; ++a) {
        f[size_t(a) * n + i] = p.pos[a];
        f[size_t(3 + a) * n + i] = p.impulse[a];
    }
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) f[size_t(6 + 3 * c + r) * n + i] = p.matT(r, c);
}

__global__ void ScatterParticlesKernel(Particle* particles, size_t n, const double* start_time, const float* f) {
    const size_t i = size_t(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i >= n) return;
    Particle& p = particles[i];
    p.start_time = start_time[i];
    for (int a = 0; a < 3; ++a) {
        p.pos[a] = f[size_t(a) * n + i];
        p.impulse[a] = f[size_t(3 + a) * n + i];
    }
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) p.matT(r, c) = f[size_t(6 + 3 * c + r) * n + i];
}

unsigned Blocks(size_t n) { return unsigned((n + kBlock - 1) / kBlock); }

}  // namespace

ParticleStore::~ParticleStore() {
    if (mHost) cudaFreeHost(mHost);
}

void ParticleStore::save(const thrust::device_vector<Particle>& particles) {
    mCount = 0;
    const size_t n = particles.size(), bytes = n * kBytesPerParticle;
    if (bytes > mHostBytes) {   // grown by half, or to the size needed if that is more
        const size_t grown = mHostBytes + mHostBytes / 2, want = bytes > grown ? bytes : grown;
        if (mHost) CheckCuda(cudaFreeHost(mHost), "cudaFreeHost");
        mHost = nullptr, mHostBytes = 0;
        CheckCuda(cudaMallocHost(&mHost, want), "cudaMallocHost of the snapshot's particles");
        mHostBytes = want;
    }
    if (n > 0) {
        DeviceBuffer compact(bytes);
        double* start_time = static_cast<double*>(compact.ptr);
        float* f = reinterpret_cast<float*>(start_time + n);
        GatherParticlesKernel<<<Blocks(n), kBlock>>>(thrust::raw_pointer_cast(particles.data()), n, start_time, f);
        CheckCuda(cudaGetLastError(), "the particles' gather");
        CheckCuda(cudaMemcpyAsync(mHost, compact.ptr, bytes, cudaMemcpyDeviceToHost, 0), "the copy of the particles to the host");
        CheckCuda(cudaStreamSynchronize(0), "the copy of the particles to the host");
    }
    mCount = n;
}

void ParticleStore::load(thrust::device_vector<Particle>& particles) const {
    const size_t n = mCount;
    if (particles.capacity() < n)
        throw std::logic_error("air snapshot: the particle vector's capacity " + std::to_string(particles.capacity()) + " is below the " + std::to_string(n) +
                               " particles of the snapshot (a capacity only grows)");
    particles.resize(n);   // within the capacity: the storage stays where it is
    if (n == 0) return;
    const size_t bytes = n * kBytesPerParticle;
    DeviceBuffer compact(bytes);
    CheckCuda(cudaMemcpyAsync(compact.ptr, mHost, bytes, cudaMemcpyHostToDevice, 0), "the copy of the particles to the device");
    const double* start_time = static_cast<const double*>(compact.ptr);
    const float* f = reinterpret_cast<const float*>(start_time + n);
    ScatterParticlesKernel<<<Blocks(n), kBlock>>>(thrust::raw_pointer_cast(particles.data()), n, start_time, f);
    CheckCuda(cudaGetLastError(), "the particles' scatter");
    CheckCuda(cudaStreamSynchronize(0), "the particles' scatter");
}

double SaveFluidSnapshot(FluidEuler& fluid, const DriverMetaData& meta, FluidSnapshot& snap) {
    EventTimer timer;
    if (int(fluid.grid_ptrs.size()) != fluid.ringCapacity())
        throw std::logic_error("air snapshot: the flow-map ring holds " + std::to_string(fluid.grid_ptrs.size()) + " of its " +
                               std::to_string(fluid.ringCapacity()) + " grids");
    const int query = fluid.nfmQueryGridIndex();
    if (query < 0) throw std::logic_error("air snapshot: the NFM query grid is not a grid of the ring");
    snap.ring = fluid.grid_ptrs;
    snap.time_steps = fluid.time_steps;
    snap.time_step_counter = fluid.time_step_counter;
    snap.nfm_query_index = query;
    snap.rng = fluid.mReseedRng;
    snap.particle_counter = fluid.mGlobalParticleCounter;
    snap.dryer_areas.clear();
    for (int k = 0; k < fluid.mParams.mBoxNumSolids; ++k) {
        const BoxSolid& s = fluid.mParams.mBoxSolids[k];
        snap.dryer_areas.insert(snap.dryer_areas.end(), {s.area_out, s.area_in, s.intake_ratio});
    }
    snap.current_frame = meta.current_frame;
    snap.current_time = meta.current_time;
    snap.dt = meta.dt;
    snap.running_cfl = meta.running_cfl;
    snap.particles.save(fluid.particles);
    return timer.elapsed_ms();
}

double RestoreFluidSnapshot(FluidEuler& fluid, DriverMetaData& meta, const FluidSnapshot& snap) {
    EventTimer timer;
    std::vector<std::shared_ptr<HADeviceGrid<Tile>>>& ring = fluid.grid_ptrs;
    const size_t n = snap.ring.size();
    if (ring != snap.ring) {   // a step's rotation since the snapshot: its newest grid goes back to the front, the spare
        bool rotated = n > 0 && ring.size() == n && fluid.time_steps.size() == snap.time_steps.size();
        for (size_t i = 0; rotated && i < n; ++i) rotated = ring[i] == snap.ring[(i + 1) % n];
        if (!rotated) throw std::logic_error("air snapshot: the flow-map ring is neither the snapshot's nor the snapshot's after a step's rotation");
        fluid.rotateRingBack(snap.time_steps.front());
    }
    if (ring != snap.ring || fluid.time_steps != snap.time_steps)
        throw std::logic_error("air snapshot: the flow-map ring rotated back differs from the snapshot's (its order or its time steps)");
    fluid.time_step_counter = snap.time_step_counter;
    fluid.nfm_query_grid_ptr = ring[snap.nfm_query_index];
    fluid.mReseedRng = snap.rng;
    fluid.mGlobalParticleCounter = snap.particle_counter;
    for (int k = 0; k < fluid.mParams.mBoxNumSolids && 3 * k + 2 < int(snap.dryer_areas.size()); ++k) {
        BoxSolid& s = fluid.mParams.mBoxSolids[k];
        s.area_out = snap.dryer_areas[3 * k], s.area_in = snap.dryer_areas[3 * k + 1], s.intake_ratio = snap.dryer_areas[3 * k + 2];
    }
    meta.current_frame = snap.current_frame;
    meta.current_time = snap.current_time;
    meta.dt = snap.dt;
    meta.running_cfl = snap.running_cfl;
    snap.particles.load(fluid.particles);
    return timer.elapsed_ms();
}
