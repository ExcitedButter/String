// wall_ops.cu - the wall operators of the coupled step; see wall_ops.h. The CSRs are built as ContactSystem::build_incidence
// builds the contact incidence (src/contact/contact_system.cu): count, scan, fill with integer atomics, sort every row.
#include "couple/wall_ops.h"
#include "core/cuda_check.h"
#include "core/device_arena.cuh"
#include "core/device_buffer.cuh"
#ifdef CCCL_VERSION_GREATER_EQUAL_13_0
#include <cccl/thrust/device_ptr.h>
#include <cccl/thrust/scan.h>
#include <cccl/thrust/execution_policy.h>
#else
#include <thrust/device_ptr.h>
#include <thrust/scan.h>
#include <thrust/execution_policy.h>
#endif

#include <cuda_runtime.h>
#include <algorithm>
#include <stdexcept>
#include <string>

namespace couple {

using cs::real;
using cs::real3;

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }

__device__ __forceinline__ double3 to_d3(const real3& v) { return make_double3(double(v.x), double(v.y), double(v.z)); }

// ---- the triangle -> wall CSR over the sheet's triangles, and the wall triangles ------------------------------------------
// (S7 D2: a wall refused by build_device carries the triangle -1 and is skipped by every kernel below; build's walls are all valid)
__global__ void k_tri_count(int nw, const int* __restrict__ w_tri, int* __restrict__ count) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw || w_tri[f] < 0) return;
    atomicAdd(&count[w_tri[f]], 1);
}

__global__ void k_tri_fill(int nw, const int* __restrict__ w_tri, const int* __restrict__ ptr, int* __restrict__ fill,
                           int* __restrict__ wall) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw) return;
    const int t = w_tri[f];
    if (t < 0) return;
    wall[ptr[t] + atomicAdd(&fill[t], 1)] = f;
}

// S7 D2: build's per-wall host loop and its two uploads as one gather from the device wall list; a wall whose triangle is not one of
// the sheet's gets -1 and its index goes to counts[2] (the smallest, atomicMin: build's first refused wall)
__global__ void k_gather_walls(int nw, int n_tri, const Wall* __restrict__ walls, int* __restrict__ w_tri, double* __restrict__ w_b,
                               int* __restrict__ counts) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw) return;
    const Wall w = walls[f];
    const bool ok = w.triangle >= 0 && w.triangle < n_tri;
    w_tri[f] = ok ? w.triangle : -1;
    for (int j = 0; j < 3; ++j) w_b[3 * f + j] = w.b[j];
    if (!ok) atomicMin(&counts[2], f);
}

__global__ void k_counts_reset(int* __restrict__ counts) {
    counts[0] = 0;
    counts[1] = 0;
    counts[2] = 0x7FFFFFFF;
}

// the wall triangles' count: the scanned flags' last entry (the extra row's, whose flag is 0)
__global__ void k_counts_wall_triangles(int nt, const int* __restrict__ wt_index, int* __restrict__ counts) { counts[0] = wt_index[nt]; }

// per-row insertion sort by wall index (rows are short): the atomic fill is order-nondeterministic, the sort makes it canonical
__global__ void k_sort_rows(int n_rows, const int* __restrict__ ptr, int* __restrict__ key, unsigned char* __restrict__ slot) {
    const int r = blockIdx.x * blockDim.x + threadIdx.x;
    if (r >= n_rows) return;
    const int b = ptr[r], e = ptr[r + 1];
    for (int i = b + 1; i < e; ++i) {
        const int k = key[i];
        const unsigned char s = slot ? slot[i] : 0;
        int j = i - 1;
        while (j >= b && key[j] > k) {
            key[j + 1] = key[j];
            if (slot) slot[j + 1] = slot[j];
            --j;
        }
        key[j + 1] = k;
        if (slot) slot[j + 1] = s;
    }
}

__global__ void k_has_walls(int n, const int* __restrict__ count, int* __restrict__ flag) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    flag[t] = count[t] > 0 ? 1 : 0;
}

// the wall triangles in sheet order: ids, the unit normal (B - A) x (C - A) / |.| at x^n in double (0 for a degenerate one)
__global__ void k_wall_triangles(int n_tri, const int* __restrict__ count, const int* __restrict__ index, const int3* __restrict__ tris,
                                 const real3* __restrict__ x, int* __restrict__ sheet, int3* __restrict__ ids,
                                 real3* __restrict__ normal, double3* __restrict__ normal_d) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n_tri || count[t] == 0) return;
    const int c = index[t];
    const int3 id = tris[t];
    const double3 a = to_d3(x[id.x]), b = to_d3(x[id.y]), d = to_d3(x[id.z]);
    const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
    const double vx = d.x - a.x, vy = d.y - a.y, vz = d.z - a.z;
    double mx = uy * vz - uz * vy, my = uz * vx - ux * vz, mz = ux * vy - uy * vx;
    const double len = sqrt(mx * mx + my * my + mz * mz);
    if (len > 0.0) {
        mx /= len;
        my /= len;
        mz /= len;
    } else {
        mx = my = mz = 0.0;
    }
    sheet[c] = t;
    ids[c] = id;
    normal[c] = cs::make_real3(real(mx), real(my), real(mz));
    normal_d[c] = make_double3(mx, my, mz);
}

__global__ void k_wall_normals(int nw, const int* __restrict__ w_tri, const int* __restrict__ index,
                               const double3* __restrict__ tri_normal, double3* __restrict__ w_normal) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw) return;
    w_normal[f] = w_tri[f] < 0 ? make_double3(0.0, 0.0, 0.0) : tri_normal[index[w_tri[f]]];
}

// ---- the vertex -> (wall, slot) CSR over the interface set ----------------------------------------------------------------
__device__ __forceinline__ bool on_interface(int v, int n_free, const uint8_t* known) { return v < n_free && known[v] == 0; }

__global__ void k_vw_count(int nw, int n_free, const int* __restrict__ w_tri, const int3* __restrict__ tris,
                           const uint8_t* __restrict__ known, int* __restrict__ count) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw || w_tri[f] < 0) return;
    const int3 id = tris[w_tri[f]];
    const int v[3] = {id.x, id.y, id.z};
    for (int j = 0; j < 3; ++j)
        if (on_interface(v[j], n_free, known)) atomicAdd(&count[v[j]], 1);
}

__global__ void k_vw_fill(int nw, int n_free, const int* __restrict__ w_tri, const int3* __restrict__ tris,
                          const uint8_t* __restrict__ known, const int* __restrict__ ptr, int* __restrict__ fill,
                          int* __restrict__ wall, unsigned char* __restrict__ slot) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw || w_tri[f] < 0) return;
    const int3 id = tris[w_tri[f]];
    const int v[3] = {id.x, id.y, id.z};
    for (int j = 0; j < 3; ++j)
        if (on_interface(v[j], n_free, known)) {
            const int pos = ptr[v[j]] + atomicAdd(&fill[v[j]], 1);
            wall[pos] = f;
            slot[pos] = (unsigned char)j;
        }
}

__global__ void k_interface(int n_free, const int* __restrict__ count, uint8_t* __restrict__ iface, int* __restrict__ n_iface) {
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_free) return;
    const bool on = count[v] > 0;
    iface[v] = on ? 1 : 0;
    if (on) atomicAdd(n_iface, 1);   // an integer count: the same at any order
}

// ---- the operators -----------------------------------------------------------------------------------------------------
__global__ void k_N(int nw, const int* __restrict__ w_tri, const double* __restrict__ w_b, const double3* __restrict__ w_normal,
                    const int3* __restrict__ tris, const double3* __restrict__ v, double* __restrict__ out) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nw) return;
    if (w_tri[f] < 0) {   // a refused wall (build_device; thrown at the step's end)
        out[f] = 0.0;
        return;
    }
    const int3 id = tris[w_tri[f]];
    const int vi[3] = {id.x, id.y, id.z};
    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (int j = 0; j < 3; ++j) {
        const double b = w_b[3 * f + j];
        const double3 u = v[vi[j]];
        sx += b * u.x;
        sy += b * u.y;
        sz += b * u.z;
    }
    const double3 n = w_normal[f];
    out[f] = n.x * sx + n.y * sy + n.z * sz;
}

__global__ void k_NT(int n_free, const int* __restrict__ ptr, const int* __restrict__ wall, const unsigned char* __restrict__ slot,
                     const double* __restrict__ w_b, const double3* __restrict__ w_normal, const double* __restrict__ J,
                     double3* __restrict__ out) {
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_free) return;
    double ax = 0.0, ay = 0.0, az = 0.0;
    for (int k = ptr[v]; k < ptr[v + 1]; ++k) {
        const int f = wall[k];
        const double s = w_b[3 * f + slot[k]] * J[f];
        const double3 n = w_normal[f];
        ax += s * n.x;
        ay += s * n.y;
        az += s * n.z;
    }
    out[v] = make_double3(ax, ay, az);
}

// (S7 D2: n_wt_d, when given, is the device count of the wall triangles and n_wt the launch's bound)
__global__ void k_K(int n_wt, const int* __restrict__ n_wt_d, const int* __restrict__ sheet, const int* __restrict__ ptr,
                    const int* __restrict__ wall, const double* __restrict__ w_b, const double* __restrict__ beta, real* __restrict__ K) {
    const int c = blockIdx.x * blockDim.x + threadIdx.x;
    if (c >= n_wt || (n_wt_d && c >= *n_wt_d)) return;
    const int t = sheet[c];
    double k00 = 0, k01 = 0, k02 = 0, k11 = 0, k12 = 0, k22 = 0;
    for (int k = ptr[t]; k < ptr[t + 1]; ++k) {
        const int f = wall[k];
        const double bt = beta[f], b0 = w_b[3 * f], b1 = w_b[3 * f + 1], b2 = w_b[3 * f + 2];
        k00 += bt * b0 * b0;
        k01 += bt * b0 * b1;
        k02 += bt * b0 * b2;
        k11 += bt * b1 * b1;
        k12 += bt * b1 * b2;
        k22 += bt * b2 * b2;
    }
    real* o = K + 6 * c;
    o[0] = real(k00);
    o[1] = real(k01);
    o[2] = real(k02);
    o[3] = real(k11);
    o[4] = real(k12);
    o[5] = real(k22);
}

__global__ void k_g(int n_wt, const int* __restrict__ n_wt_d, const int* __restrict__ sheet, const int* __restrict__ ptr,
                    const int* __restrict__ wall, const double* __restrict__ w_b, const double* __restrict__ beta,
                    const double* __restrict__ nu_hat, real* __restrict__ g) {
    const int c = blockIdx.x * blockDim.x + threadIdx.x;
    if (c >= n_wt || (n_wt_d && c >= *n_wt_d)) return;
    const int t = sheet[c];
    double g0 = 0, g1 = 0, g2 = 0;
    for (int k = ptr[t]; k < ptr[t + 1]; ++k) {
        const int f = wall[k];
        const double s = beta[f] * nu_hat[f];
        g0 += s * w_b[3 * f];
        g1 += s * w_b[3 * f + 1];
        g2 += s * w_b[3 * f + 2];
    }
    real* o = g + 3 * c;
    o[0] = real(g0);
    o[1] = real(g1);
    o[2] = real(g2);
}

void exclusive_scan(int* in, int* out, int n) {
    thrust::exclusive_scan(thrust::device, thrust::device_ptr<int>(in), thrust::device_ptr<int>(in + n), thrust::device_ptr<int>(out));
}

}  // namespace

struct WallOps::Impl {
    int n_vertices = 0, n_free = 0, n_tri = 0;
    int nw = 0, n_wt = 0, n_iface = 0;
    cs::DeviceArray<int3> tris;
    // per wall
    cs::DeviceArray<int> w_tri;
    cs::DeviceArray<double> w_b;          // 3 per wall
    cs::DeviceArray<double3> w_normal;
    cs::DeviceArray<double> beta, scratch_w, Nv;
    // triangle -> wall over the sheet's triangles (n_tri + 1 rows of pointers), and the wall triangles
    cs::DeviceArray<int> tri_count, tri_ptr, tri_fill, tri_wall, wt_flag, wt_index;
    cs::DeviceArray<int> wt_sheet;
    cs::DeviceArray<int3> wt_ids;
    cs::DeviceArray<real3> wt_normal;
    cs::DeviceArray<double3> wt_normal_d;
    cs::DeviceArray<real> K, g;
    // vertex -> (wall, slot) over the free vertices
    cs::DeviceArray<int> vw_count, vw_ptr, vw_fill, vw_wall;
    cs::DeviceArray<unsigned char> vw_slot;
    cs::DeviceArray<uint8_t> iface;
    cs::DeviceVar<int> count_iface;
    std::vector<double> h_normals;   // 3 per wall
    std::vector<int> h_tri;
    std::vector<double> h_b;
    // S7 D2 (build_device): the counts on the device and their pinned mirror behind an event, the launch bound of the wall triangles'
    // kernels, assemble_K_device's beta (the driver's array), and which build ran last
    cs::DeviceArray<int> counts;     // 3: the wall triangles, the interface vertices, the first refused wall
    int* h_counts = nullptr;         // pinned, 3
    cudaEvent_t counts_event = nullptr;
    int bound = 0;
    const double* beta_dev = nullptr;
    bool device_built = false;

    void clear() {
        nw = n_wt = n_iface = 0;
        h_normals.clear();
        vw_ptr.zero();
        iface.zero();
    }
    ~Impl() {
        if (h_counts) (void)cudaFreeHost(h_counts);
        if (counts_event) (void)cudaEventDestroy(counts_event);
    }
};

WallOps::WallOps(int n_vertices, int n_free, const std::vector<int3>& triangles) : impl_(new Impl) {
    Impl& I = *impl_;
    try {
        if (n_free < 0 || n_vertices < n_free)
            throw std::invalid_argument("WallOps: need 0 <= n_free <= n_vertices");
        for (const int3& t : triangles)
            if (t.x < 0 || t.y < 0 || t.z < 0 || t.x >= n_vertices || t.y >= n_vertices || t.z >= n_vertices)
                throw std::invalid_argument("WallOps: a sheet triangle has a vertex id outside [0, n_vertices)");
        I.n_vertices = n_vertices;
        I.n_free = n_free;
        I.n_tri = int(triangles.size());
        I.tris.upload(triangles);
        I.tri_count.resize(size_t(I.n_tri) + 1);
        I.tri_ptr.resize(size_t(I.n_tri) + 1);
        I.tri_fill.resize(size_t(I.n_tri) + 1);
        I.wt_flag.resize(size_t(I.n_tri) + 1);
        I.wt_index.resize(size_t(I.n_tri) + 1);
        I.vw_count.resize(size_t(n_free) + 1);
        I.vw_ptr.resize(size_t(n_free) + 1);
        I.vw_fill.resize(size_t(n_free) + 1);
        I.iface.resize(size_t(std::max(n_free, 1)));
        I.clear();
    } catch (...) {
        delete impl_;
        throw;
    }
}

WallOps::~WallOps() { delete impl_; }

void WallOps::build(const Wall* walls, int n_walls, const real3* d_x, const uint8_t* d_known) {
    Impl& I = *impl_;
    I.device_built = false;
    I.clear();
    if (n_walls < 0) throw std::invalid_argument("WallOps::build: negative wall count");
    if (n_walls > 0 && (walls == nullptr || d_x == nullptr || d_known == nullptr))
        throw std::invalid_argument("WallOps::build: null walls, positions or known flags");
    I.h_tri.resize(size_t(n_walls));
    I.h_b.resize(3 * size_t(n_walls));
    for (int f = 0; f < n_walls; ++f) {
        const Wall& w = walls[f];
        if (w.triangle < 0 || w.triangle >= I.n_tri)
            throw std::invalid_argument("WallOps::build: wall " + std::to_string(f) + " crosses triangle " +
                                        std::to_string(w.triangle) + ", not one of the sheet's " + std::to_string(I.n_tri));
        I.h_tri[size_t(f)] = w.triangle;
        for (int j = 0; j < 3; ++j) I.h_b[3 * size_t(f) + size_t(j)] = w.b[j];
    }
    const int nw = n_walls, nt = I.n_tri;
    if (nw == 0) return;
    I.w_tri.upload(I.h_tri);
    I.w_b.upload(I.h_b);
    I.w_normal.resize(size_t(nw));
    I.beta.resize(size_t(nw));
    I.scratch_w.resize(size_t(nw));
    I.Nv.resize(size_t(nw));

    // triangle -> wall: count, scan, fill, sort; the wall triangles are the rows with a wall, numbered in sheet order
    I.tri_count.zero();
    k_tri_count<<<grid_for(nw), kBlock>>>(nw, I.w_tri.data(), I.tri_count.data());
    CS_CUDA_KERNEL_CHECK();
    exclusive_scan(I.tri_count.data(), I.tri_ptr.data(), nt + 1);
    I.tri_fill.zero();
    I.tri_wall.resize(size_t(nw));
    k_tri_fill<<<grid_for(nw), kBlock>>>(nw, I.w_tri.data(), I.tri_ptr.data(), I.tri_fill.data(), I.tri_wall.data());
    CS_CUDA_KERNEL_CHECK();
    k_sort_rows<<<grid_for(nt), kBlock>>>(nt, I.tri_ptr.data(), I.tri_wall.data(), nullptr);
    CS_CUDA_KERNEL_CHECK();
    k_has_walls<<<grid_for(nt + 1), kBlock>>>(nt + 1, I.tri_count.data(), I.wt_flag.data());   // the extra row has count 0
    CS_CUDA_KERNEL_CHECK();
    exclusive_scan(I.wt_flag.data(), I.wt_index.data(), nt + 1);
    int n_wt = 0;
    CS_CUDA_CHECK(cudaMemcpy(&n_wt, I.wt_index.data() + nt, sizeof(int), cudaMemcpyDeviceToHost));
    I.wt_sheet.resize(size_t(n_wt));
    I.wt_ids.resize(size_t(n_wt));
    I.wt_normal.resize(size_t(n_wt));
    I.wt_normal_d.resize(size_t(n_wt));
    I.K.resize(6 * size_t(n_wt));
    I.g.resize(3 * size_t(n_wt));
    I.g.zero();
    k_wall_triangles<<<grid_for(nt), kBlock>>>(nt, I.tri_count.data(), I.wt_index.data(), I.tris.data(), d_x, I.wt_sheet.data(),
                                               I.wt_ids.data(), I.wt_normal.data(), I.wt_normal_d.data());
    CS_CUDA_KERNEL_CHECK();
    k_wall_normals<<<grid_for(nw), kBlock>>>(nw, I.w_tri.data(), I.wt_index.data(), I.wt_normal_d.data(), I.w_normal.data());
    CS_CUDA_KERNEL_CHECK();

    // vertex -> (wall, slot) over the interface set: count, scan, fill, sort
    const int nf = I.n_free;
    I.vw_count.zero();
    k_vw_count<<<grid_for(nw), kBlock>>>(nw, nf, I.w_tri.data(), I.tris.data(), d_known, I.vw_count.data());
    CS_CUDA_KERNEL_CHECK();
    exclusive_scan(I.vw_count.data(), I.vw_ptr.data(), nf + 1);
    I.vw_wall.resize(3 * size_t(nw));
    I.vw_slot.resize(3 * size_t(nw));
    I.vw_fill.zero();
    k_vw_fill<<<grid_for(nw), kBlock>>>(nw, nf, I.w_tri.data(), I.tris.data(), d_known, I.vw_ptr.data(), I.vw_fill.data(),
                                        I.vw_wall.data(), I.vw_slot.data());
    CS_CUDA_KERNEL_CHECK();
    k_sort_rows<<<grid_for(nf), kBlock>>>(nf, I.vw_ptr.data(), I.vw_wall.data(), I.vw_slot.data());
    CS_CUDA_KERNEL_CHECK();
    I.count_iface.set(0);
    k_interface<<<grid_for(nf), kBlock>>>(nf, I.vw_count.data(), I.iface.data(), I.count_iface.data());
    CS_CUDA_KERNEL_CHECK();
    I.n_iface = I.count_iface.get();

    I.h_normals.resize(3 * size_t(nw));
    CS_CUDA_CHECK(cudaMemcpy(I.h_normals.data(), I.w_normal.data(), sizeof(double3) * size_t(nw), cudaMemcpyDeviceToHost));
    I.nw = nw;
    I.n_wt = n_wt;
}

// S7 D2: build's statements on the device wall list, in build's order, with nothing synchronising: the counts stay on the device (and
// go to the pinned mirror behind an event), every array of the wall triangles is sized to the bound min(n_walls, n_tri), the arrays
// grow by half again and never shrink, the memsets and copies are asynchronous on the legacy stream, the scans take the arena
void WallOps::build_device(const DeviceWallList& walls, const real3* d_x, const uint8_t* d_known, cs::DeviceArena* arena) {
    Impl& I = *impl_;
    I.device_built = true;
    I.nw = I.n_wt = I.n_iface = 0;
    I.h_normals.clear();
    if (walls.n < 0) throw std::invalid_argument("WallOps::build: negative wall count");
    if (walls.n > 0 && (walls.d_walls == nullptr || d_x == nullptr || d_known == nullptr))
        throw std::invalid_argument("WallOps::build: null walls, positions or known flags");
    if (!I.h_counts) {   // once: the pinned mirror and its event
        CS_CUDA_CHECK(cudaMallocHost(reinterpret_cast<void**>(&I.h_counts), 3 * sizeof(int)));
        I.h_counts[0] = I.h_counts[1] = 0, I.h_counts[2] = 0x7FFFFFFF;
        CS_CUDA_CHECK(cudaEventCreateWithFlags(&I.counts_event, cudaEventDisableTiming));
        I.counts.resize(3);
    }
    k_counts_reset<<<1, 1>>>(I.counts.data());
    CS_CUDA_KERNEL_CHECK();
    const int nw = walls.n, nt = I.n_tri, nf = I.n_free;
    I.bound = std::min(nw, nt);
    if (nw == 0) {   // clear()'s two zeroings, asynchronous
        CS_CUDA_CHECK(cudaMemsetAsync(I.vw_ptr.data(), 0, I.vw_ptr.bytes(), 0));
        CS_CUDA_CHECK(cudaMemsetAsync(I.iface.data(), 0, I.iface.bytes(), 0));
    } else {
        const size_t n = size_t(nw), b = size_t(I.bound);
        I.w_tri.loose_resize(n);
        I.w_b.loose_resize(3 * n);
        I.w_normal.loose_resize(n);
        I.scratch_w.loose_resize(n);
        I.Nv.loose_resize(n);
        k_gather_walls<<<grid_for(nw), kBlock>>>(nw, nt, walls.d_walls, I.w_tri.data(), I.w_b.data(), I.counts.data());
        CS_CUDA_KERNEL_CHECK();
        // triangle -> wall: count, scan, fill, sort; the wall triangles are the rows with a wall, numbered in sheet order
        CS_CUDA_CHECK(cudaMemsetAsync(I.tri_count.data(), 0, I.tri_count.bytes(), 0));
        k_tri_count<<<grid_for(nw), kBlock>>>(nw, I.w_tri.data(), I.tri_count.data());
        CS_CUDA_KERNEL_CHECK();
        cs::exclusive_scan_ints(arena, I.tri_count.data(), I.tri_count.data() + nt + 1, I.tri_ptr.data());
        CS_CUDA_CHECK(cudaMemsetAsync(I.tri_fill.data(), 0, I.tri_fill.bytes(), 0));
        I.tri_wall.loose_resize(n);
        k_tri_fill<<<grid_for(nw), kBlock>>>(nw, I.w_tri.data(), I.tri_ptr.data(), I.tri_fill.data(), I.tri_wall.data());
        CS_CUDA_KERNEL_CHECK();
        k_sort_rows<<<grid_for(nt), kBlock>>>(nt, I.tri_ptr.data(), I.tri_wall.data(), nullptr);
        CS_CUDA_KERNEL_CHECK();
        k_has_walls<<<grid_for(nt + 1), kBlock>>>(nt + 1, I.tri_count.data(), I.wt_flag.data());   // the extra row has count 0
        CS_CUDA_KERNEL_CHECK();
        cs::exclusive_scan_ints(arena, I.wt_flag.data(), I.wt_flag.data() + nt + 1, I.wt_index.data());
        k_counts_wall_triangles<<<1, 1>>>(nt, I.wt_index.data(), I.counts.data());
        CS_CUDA_KERNEL_CHECK();
        I.wt_sheet.loose_resize(b);
        I.wt_ids.loose_resize(b);
        I.wt_normal.loose_resize(b);
        I.wt_normal_d.loose_resize(b);
        I.K.loose_resize(6 * b);
        I.g.loose_resize(3 * b);
        CS_CUDA_CHECK(cudaMemsetAsync(I.g.data(), 0, I.g.bytes(), 0));
        k_wall_triangles<<<grid_for(nt), kBlock>>>(nt, I.tri_count.data(), I.wt_index.data(), I.tris.data(), d_x, I.wt_sheet.data(),
                                                   I.wt_ids.data(), I.wt_normal.data(), I.wt_normal_d.data());
        CS_CUDA_KERNEL_CHECK();
        k_wall_normals<<<grid_for(nw), kBlock>>>(nw, I.w_tri.data(), I.wt_index.data(), I.wt_normal_d.data(), I.w_normal.data());
        CS_CUDA_KERNEL_CHECK();
        // vertex -> (wall, slot) over the interface set: count, scan, fill, sort
        CS_CUDA_CHECK(cudaMemsetAsync(I.vw_count.data(), 0, I.vw_count.bytes(), 0));
        k_vw_count<<<grid_for(nw), kBlock>>>(nw, nf, I.w_tri.data(), I.tris.data(), d_known, I.vw_count.data());
        CS_CUDA_KERNEL_CHECK();
        cs::exclusive_scan_ints(arena, I.vw_count.data(), I.vw_count.data() + nf + 1, I.vw_ptr.data());
        I.vw_wall.loose_resize(3 * n);
        I.vw_slot.loose_resize(3 * n);
        CS_CUDA_CHECK(cudaMemsetAsync(I.vw_fill.data(), 0, I.vw_fill.bytes(), 0));
        k_vw_fill<<<grid_for(nw), kBlock>>>(nw, nf, I.w_tri.data(), I.tris.data(), d_known, I.vw_ptr.data(), I.vw_fill.data(),
                                            I.vw_wall.data(), I.vw_slot.data());
        CS_CUDA_KERNEL_CHECK();
        k_sort_rows<<<grid_for(nf), kBlock>>>(nf, I.vw_ptr.data(), I.vw_wall.data(), I.vw_slot.data());
        CS_CUDA_KERNEL_CHECK();
        k_interface<<<grid_for(nf), kBlock>>>(nf, I.vw_count.data(), I.iface.data(), I.counts.data() + 1);
        CS_CUDA_KERNEL_CHECK();
    }
    CS_CUDA_CHECK(cudaMemcpyAsync(I.h_counts, I.counts.data(), 3 * sizeof(int), cudaMemcpyDeviceToHost, 0));
    CS_CUDA_CHECK(cudaEventRecord(I.counts_event, 0));
    I.nw = nw;
}

int WallOps::n_walls() const { return impl_->nw; }
// (S7 D2: after build_device, the device counts from the pinned mirror: counts_host waits for its copy)
int WallOps::n_wall_triangles() const { return impl_->device_built ? counts_host(0) : impl_->n_wt; }
int WallOps::n_interface() const { return impl_->device_built ? counts_host(1) : impl_->n_iface; }

const int* WallOps::d_counts() const { return impl_->counts.data(); }

int WallOps::counts_host(int k) const {
    const Impl& I = *impl_;
    if (!I.h_counts || k < 0 || k > 2) throw std::logic_error("WallOps::counts_host: no build_device, or k outside [0, 2]");
    const cudaError_t q = cudaEventQuery(I.counts_event);
    if (q == cudaErrorNotReady) CS_CUDA_CHECK(cudaEventSynchronize(I.counts_event));
    else CS_CUDA_CHECK(q);
    return I.h_counts[k];
}

const double3* WallOps::d_wall_normals() const { return impl_->w_normal.data(); }

void WallOps::apply_N_device(const double3* d_v, double* d_Nv) const {
    const Impl& I = *impl_;
    if (I.nw == 0) return;
    k_N<<<grid_for(I.nw), kBlock>>>(I.nw, I.w_tri.data(), I.w_b.data(), I.w_normal.data(), I.tris.data(), d_v, d_Nv);
    CS_CUDA_KERNEL_CHECK();
}

void WallOps::apply_NT_device(const double* d_J, double3* d_out) const {
    const Impl& I = *impl_;
    if (I.n_free == 0) return;
    k_NT<<<grid_for(I.n_free), kBlock>>>(I.n_free, I.vw_ptr.data(), I.vw_wall.data(), I.vw_slot.data(), I.w_b.data(), I.w_normal.data(),
                                         d_J, d_out);
    CS_CUDA_KERNEL_CHECK();
}

void WallOps::assemble_K_device(const double* d_beta) {
    Impl& I = *impl_;
    I.beta_dev = d_beta;
    if (I.nw == 0) return;
    k_K<<<grid_for(I.bound), kBlock>>>(I.bound, I.counts.data(), I.wt_sheet.data(), I.tri_ptr.data(), I.tri_wall.data(), I.w_b.data(),
                                       d_beta, I.K.data());
    CS_CUDA_KERNEL_CHECK();
}

void WallOps::assemble_g_device(const double* d_nu_hat) {
    Impl& I = *impl_;
    if (I.nw == 0) return;
    k_g<<<grid_for(I.bound), kBlock>>>(I.bound, I.counts.data(), I.wt_sheet.data(), I.tri_ptr.data(), I.tri_wall.data(), I.w_b.data(),
                                       I.beta_dev, d_nu_hat, I.g.data());
    CS_CUDA_KERNEL_CHECK();
}

void WallOps::apply_N(const double3* d_v, double* h_Nv) const {
    Impl& I = *impl_;
    if (I.nw == 0) return;
    k_N<<<grid_for(I.nw), kBlock>>>(I.nw, I.w_tri.data(), I.w_b.data(), I.w_normal.data(), I.tris.data(), d_v, I.Nv.data());
    CS_CUDA_KERNEL_CHECK();
    I.Nv.download(h_Nv, size_t(I.nw));
}

void WallOps::apply_NT(const double* h_J, double3* d_out) const {
    Impl& I = *impl_;
    if (I.n_free == 0) return;
    if (I.nw > 0)
        CS_CUDA_CHECK(cudaMemcpy(I.scratch_w.data(), h_J, sizeof(double) * size_t(I.nw), cudaMemcpyHostToDevice));
    k_NT<<<grid_for(I.n_free), kBlock>>>(I.n_free, I.vw_ptr.data(), I.vw_wall.data(), I.vw_slot.data(), I.w_b.data(),
                                         I.w_normal.data(), I.scratch_w.data(), d_out);
    CS_CUDA_KERNEL_CHECK();
}

void WallOps::assemble_K(const double* h_beta) {
    Impl& I = *impl_;
    if (I.nw == 0) return;
    CS_CUDA_CHECK(cudaMemcpy(I.beta.data(), h_beta, sizeof(double) * size_t(I.nw), cudaMemcpyHostToDevice));
    k_K<<<grid_for(I.n_wt), kBlock>>>(I.n_wt, nullptr, I.wt_sheet.data(), I.tri_ptr.data(), I.tri_wall.data(), I.w_b.data(),
                                      I.beta.data(), I.K.data());
    CS_CUDA_KERNEL_CHECK();
}

void WallOps::assemble_g(const double* h_nu_hat) {
    Impl& I = *impl_;
    if (I.nw == 0) return;
    CS_CUDA_CHECK(cudaMemcpy(I.scratch_w.data(), h_nu_hat, sizeof(double) * size_t(I.nw), cudaMemcpyHostToDevice));
    k_g<<<grid_for(I.n_wt), kBlock>>>(I.n_wt, nullptr, I.wt_sheet.data(), I.tri_ptr.data(), I.tri_wall.data(), I.w_b.data(),
                                      I.beta.data(), I.scratch_w.data(), I.g.data());
    CS_CUDA_KERNEL_CHECK();
}

const int3* WallOps::d_wall_triangle_ids() const { return impl_->wt_ids.data(); }
const real3* WallOps::d_wall_triangle_normals() const { return impl_->wt_normal.data(); }
const real* WallOps::d_K() const { return impl_->K.data(); }
const real* WallOps::d_g() const { return impl_->g.data(); }
const int* WallOps::d_wall_triangle_sheet_index() const { return impl_->wt_sheet.data(); }
const uint8_t* WallOps::d_interface() const { return impl_->iface.data(); }
const std::vector<double>& WallOps::wall_normals() const { return impl_->h_normals; }

WallOps::Csr WallOps::vertex_csr() const {
    const Impl& I = *impl_;
    return Csr{I.n_free, I.vw_ptr.data(), I.vw_wall.data(), I.vw_slot.data()};
}

WallOps::Csr WallOps::triangle_csr() const {
    const Impl& I = *impl_;
    return Csr{I.n_tri, I.tri_ptr.data(), I.tri_wall.data(), nullptr};
}

}  // namespace couple
