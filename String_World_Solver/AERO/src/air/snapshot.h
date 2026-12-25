// The snapshot of the air before a step and its restore (doc/aero-s2-spec.md section 4.9, P10; CM sections 5.7, 13.2 item 4).
// A step of FluidEuler changes, besides the new grid it builds: the ring's order (its rotation recycles the oldest grid, the
// spare, into the new one: FluidEuler::rotateRing), the particles (compacted in place, appended to by the reseeding, their pos,
// start_time, impulse and matT rewritten), the scratch channels of `last` (3, the reseeding's count; 9, the dye's node values;
// 0 to 2, the node velocities; the non-leaf and ghost tiles' velocities and the ghost tiles' dye), each recomputed from its
// leaf data before it is read, and the host values (time_steps, time_step_counter, the NFM query grid, the reseeding RNG and
// the particle counter, the dryers' discrete areas, the Driver's time). The snapshot keeps the particles and the host
// values, and no grid data: the particles' persistent fields, 68 bytes each, gathered into one compact device buffer and
// copied to pinned host memory with one cudaMemcpyAsync; the restore rotates the ring back (FluidEuler::rotateRingBack),
// uploads the particles into the existing vector (its capacity kept) and puts the host values back. air::AirSolver
// (air_solver.h) keeps one, with its own counters. A device header of air, for air's .cu files (air_solver.cu, snapshot.cu); a test_air_*
// test does not include it (src/air/README.md, Tests).
#pragma once
#include "FMParticles.h"   // Particle; HADeviceGrid<Tile>, Tile through FlowMap.h
#include "Random.h"        // RandomGenerator
#include <cstddef>
#include <cstdint>
#include <memory>
#include <thrust/device_vector.h>
#include <vector>

class FluidEuler;       // src/cirrus/src/FluidEuler.h
class DriverMetaData;   // src/cirrus/common/MetaData.h

// The particles' persistent fields (S2 section 4.9), 68 bytes per particle: start_time (a double), pos, impulse and matT (15
// floats). gradm and the sort fields (tile_idx, local_offset, idx_in_voxel) are rewritten in every step before they are read
// (the histogram sort, the advection kernel), and global_idx is a tag that only the VTK writer (compiled out) reads: neither
// is saved. The host copy is a pinned buffer, kept and grown (never shrunk); the device buffer that gathers or scatters the
// fields lives for one call, so that the snapshot holds no GPU memory between calls
class ParticleStore {
public:
    static constexpr size_t kBytesPerParticle = 68;

    ParticleStore() = default;
    ~ParticleStore();
    ParticleStore(const ParticleStore&) = delete;
    ParticleStore& operator=(const ParticleStore&) = delete;

    // the particles' fields to the host: a gather kernel into a compact device buffer (start_time of every particle, then
    // pos x, y, z, impulse x, y, z and matT's 9 entries, each an array over the particles), then one cudaMemcpyAsync of it
    // into the pinned buffer; synchronous (the copy is complete when it returns)
    void save(const thrust::device_vector<Particle>& particles);
    // the fields back into the vector, in the order saved: the vector resized to the count saved, which never reallocates
    // (its capacity is at least that count: a capacity only grows, FluidEuler.cu's SmartResizeParticlesForInsert, and
    // EraseInvalidParticles's erase keeps it; std::logic_error otherwise), one cudaMemcpyAsync of the pinned buffer into a
    // compact device buffer, a scatter kernel; synchronous
    void load(thrust::device_vector<Particle>& particles) const;
    // the particles saved
    size_t count() const { return mCount; }

private:
    size_t mCount = 0;
    void* mHost = nullptr;   // pinned (cudaMallocHost), mHostBytes
    size_t mHostBytes = 0;
};

// The host values of a FluidEuler and of the Driver's metadata that a step changes, and the particles, as they were before
// the step
struct FluidSnapshot {
    std::vector<std::shared_ptr<HADeviceGrid<Tile>>> ring;   // FluidEuler::grid_ptrs, in its order
    std::vector<double> time_steps;                          // FluidEuler::time_steps
    int time_step_counter = 0;                               // FluidEuler::time_step_counter, which sets the flow-map phase
    int nfm_query_index = -1;                                // FluidEuler::nfmQueryGridIndex()
    RandomGenerator rng;                                     // FluidEuler::mReseedRng
    uint64_t particle_counter = 0;                           // FluidEuler::mGlobalParticleCounter
    std::vector<double> dryer_areas;                         // per solid of FluidParams::mBoxSolids: area_out, area_in, intake_ratio
    int current_frame = 0;                                   // DriverMetaData's
    double current_time = 0, dt = 0, running_cfl = 0;
    ParticleStore particles;
};

// The snapshot of fluid and meta into snap: the host values, then the particles (ParticleStore::save). The ring must be full
// (air::AirSolver::snapshot refuses a snapshot before: while the ring fills, a step appends a grid instead of rotating) and
// the NFM query grid one of its grids (std::logic_error otherwise). Returns its time in ms (cudaEvents around the whole call)
double SaveFluidSnapshot(FluidEuler& fluid, const DriverMetaData& meta, FluidSnapshot& snap);
// The restore of snap into fluid and meta: the ring, which is the snapshot's or, after a step's rotation, the snapshot's
// rotated by one, rotated back (FluidEuler::rotateRingBack) and checked against the snapshot's order and time steps
// (std::logic_error, before anything is changed, when it is neither); then the host values and the particles
// (ParticleStore::load). No grid's content is restored: the newest grid is the one the step read as `last`, whose leaf
// velocities, dye, cell types (wall bits included) and channel 4 (the committed x) the step does not write, and the spare is
// re-adapted by the next step. Returns its time in ms (cudaEvents around the whole call)
double RestoreFluidSnapshot(FluidEuler& fluid, DriverMetaData& meta, const FluidSnapshot& snap);

// air::AirSolver's snapshot (air_solver.cu): the FluidEuler's, and the solver's own state before the step
struct SolverSnapshot {
    bool valid = false;            // snapshot() completed
    int begin_steps = 0;           // begin_step calls since the snapshot or the last restore; a restore goes back one at most
    int steps = 0;                 // AirSolver's begin_step count
    bool committed_xc = false;     // RobinState's: the newest grid's channel 4 holds its committed x
    bool last_has_xc = false;
    bool committed_pc = false;     // RobinState's: the newest grid's channel 5 holds its commit's pressure impulse P
    bool last_has_pc = false;
    double committed_h = 0;        // S7 phase 2 Task 3 (P-RB6): RobinState's, the step size of the newest grid's commit
    std::vector<double> last_J_c;  // RobinState::last_J_c, the last commit's J_c (the step's pressure impulse)
    std::vector<double> last_J_x;  // RobinState::last_J_x, the last commit's gauge readout
    FluidSnapshot fluid;
};
