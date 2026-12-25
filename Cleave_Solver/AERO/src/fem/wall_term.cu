// wall_term.cu - the per-triangle wall term of the coupled step (S3 §3.1, P4; CM §6.1, §6.2); see
// wall_term.cuh. The product's two passes run the device functions of wall_spmv_view.cuh, which
// the fused CG kernel calls too, and the CSR is built like the contact incidence
// (ContactSystem::build_incidence, contact_system.cu).
#include "fem/wall_term.cuh"
#include "core/cuda_check.h"
#include "core/device_arena.cuh"
#include "core/device_buffer.cuh"

#include <cuda_runtime.h>
#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace cs {

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }

// s_{t,j} = n_t . (x_hat[i_j] - x_prev[i_j]) over all three vertices, prescribed and held ones
// included (CM §6.1: their known displacement enters s_t)
__device__ __forceinline__ void normal_displacements(const int3& id, const real3& nt, const real3* __restrict__ x_hat,
                                                     const real3* __restrict__ x_prev, double s[3]) {
    const int v[3] = {id.x, id.y, id.z};
    for (int j = 0; j < 3; ++j) {
        const real3 a = x_hat[v[j]], b = x_prev[v[j]];
        s[j] = double(nt.x) * (double(a.x) - double(b.x)) + double(nt.y) * (double(a.y) - double(b.y)) +
               double(nt.z) * (double(a.z) - double(b.z));
    }
}

// K_t s from the six stored entries of K_t
__device__ __forceinline__ void k_times(const real* __restrict__ k, const double s[3], double ks[3]) {
    const double k00 = double(k[0]), k01 = double(k[1]), k02 = double(k[2]);
    const double k11 = double(k[3]), k12 = double(k[4]), k22 = double(k[5]);
    ks[0] = k00 * s[0] + k01 * s[1] + k02 * s[2];
    ks[1] = k01 * s[0] + k11 * s[1] + k12 * s[2];
    ks[2] = k02 * s[0] + k12 * s[1] + k22 * s[2];
}

// W_t = 1/2 s_t^T K_t s_t - h g_t^T s_t, one double per triangle
__global__ void k_energy(int n, const int3* __restrict__ ids, const real3* __restrict__ normal, const real* __restrict__ K,
                         const real* __restrict__ g, double h, const real3* __restrict__ x_hat,
                         const real3* __restrict__ x_prev, double* __restrict__ out) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    double s[3], ks[3];
    normal_displacements(ids[t], normal[t], x_hat, x_prev, s);
    k_times(K + 6 * t, s, ks);
    const real* gt = g + 3 * t;
    const double sks = s[0] * ks[0] + s[1] * ks[1] + s[2] * ks[2];
    const double gs = double(gt[0]) * s[0] + double(gt[1]) * s[1] + double(gt[2]) * s[2];
    out[t] = 0.5 * sks - h * gs;
}

// gradient scalars: sigma_t = K_t s_t - h g_t
__global__ void k_grad_sigma(int n, const int3* __restrict__ ids, const real3* __restrict__ normal, const real* __restrict__ K,
                             const real* __restrict__ g, double h, const real3* __restrict__ x_hat,
                             const real3* __restrict__ x_prev, real* __restrict__ sigma) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    double s[3], ks[3];
    normal_displacements(ids[t], normal[t], x_hat, x_prev, s);
    k_times(K + 6 * t, s, ks);
    const real* gt = g + 3 * t;
    for (int j = 0; j < 3; ++j) sigma[3 * t + j] = real(ks[j] - h * double(gt[j]));
}

// pass 1 of the product: sigma_t = K_t s_t(p) (wall_tri_sigma)
__global__ void k_tri_sigma(const int* __restrict__ skip, WallSpmvView V, const real3* __restrict__ p) {
    if (skip != nullptr && *skip) return;
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= V.n) return;
    wall_tri_sigma(V, t, p);
}

// pass 2 of the product and of the gradient: y_v += sum over v's row of sigma_t[slot] n_t
// (wall_vertex_gather) for the first n_rows free vertices; accumulates, never overwrites
__global__ void k_gather(const int* __restrict__ skip, int n_rows, WallSpmvView V, real3* __restrict__ y) {
    if (skip != nullptr && *skip) return;
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_rows) return;
    wall_vertex_gather(V, v, y);
}

// diag_v (row-major 3x3) += sum over v's row of K_t[slot][slot] n_t n_t^T
__global__ void k_diag(int n_rows, WallSpmvView V, real* __restrict__ diag) {
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_rows) return;
    const int b = V.vt_ptr[v], e = V.vt_ptr[v + 1];
    if (b == e) return;
    double m[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    for (int k = b; k < e; ++k) {
        const int t = V.vt_tri[k];
        const int j = V.vt_slot[k];
        const int jj = j == 0 ? 0 : (j == 1 ? 3 : 5);   // K00, K11, K22 in the stored upper triangle
        const double c = double(V.K[6 * t + jj]);
        const real3 nt = V.normal[t];
        const double nn[3] = {double(nt.x), double(nt.y), double(nt.z)};
        for (int r = 0; r < 3; ++r)
            for (int cc = 0; cc < 3; ++cc) m[3 * r + cc] += c * nn[r] * nn[cc];
    }
    for (int i = 0; i < 9; ++i) diag[9 * v + i] += real(m[i]);
}

// single block, fixed order (as k_reduce_sum in bending.cu): every thread walks a fixed stride
// and a shared tree folds the 256 partials; n = 0 writes 0
__global__ void k_reduce_sum(int n, const double* __restrict__ in, double* __restrict__ out) {
    __shared__ double sh[kBlock];
    double acc = 0.0;
    for (int i = threadIdx.x; i < n; i += kBlock) acc += in[i];
    sh[threadIdx.x] = acc;
    __syncthreads();
    for (int w = kBlock / 2; w > 0; w >>= 1) {
        if (threadIdx.x < w) sh[threadIdx.x] += sh[threadIdx.x + w];
        __syncthreads();
    }
    if (threadIdx.x == 0) *out = sh[0];
}

// ---- the vertex -> (triangle, slot) CSR over the free vertices (ContactSystem::build_incidence) ----
// A triangle with a vertex id outside [0, n_vertices) is counted in *bad and contributes nothing.
__global__ void k_count_incidence(int n, int n_free, int n_vertices, const int3* __restrict__ ids, int* __restrict__ count,
                                  int* __restrict__ bad) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    const int3 id = ids[t];
    const int v[3] = {id.x, id.y, id.z};
    for (int j = 0; j < 3; ++j)
        if (v[j] < 0 || v[j] >= n_vertices) {
            atomicAdd(bad, 1);
            return;
        }
    for (int j = 0; j < 3; ++j)
        if (v[j] < n_free) atomicAdd(&count[v[j]], 1);
}

// A triangle with a vertex id outside [0, n_vertices) is skipped, as the count kernel does not count it (S7 S8: set_walls no
// longer stops at the bad count, so the fill must not read ptr[] out of range for it).
__global__ void k_fill_incidence(int n, int n_free, int n_vertices, const int3* __restrict__ ids, const int* __restrict__ ptr,
                                 int* __restrict__ fill, int* __restrict__ tri, unsigned char* __restrict__ slot) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    const int3 id = ids[t];
    const int v[3] = {id.x, id.y, id.z};
    for (int j = 0; j < 3; ++j)
        if (v[j] < 0 || v[j] >= n_vertices) return;
    for (int j = 0; j < 3; ++j)
        if (v[j] < n_free) {
            const int pos = ptr[v[j]] + atomicAdd(&fill[v[j]], 1);
            tri[pos] = t;
            slot[pos] = (unsigned char)j;
        }
}

// Per-row insertion sort by (triangle, slot): the atomic fill above is order-nondeterministic,
// this makes the gather order canonical (rows are short: the triangles around a vertex).
__global__ void k_sort_rows(int n_free, const int* __restrict__ ptr, int* __restrict__ tri,
                            unsigned char* __restrict__ slot) {
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_free) return;
    const int b = ptr[v], e = ptr[v + 1];
    for (int i = b + 1; i < e; ++i) {
        const int t = tri[i];
        const unsigned char s = slot[i];
        int j = i - 1;
        while (j >= b && (tri[j] > t || (tri[j] == t && slot[j] > s))) {
            tri[j + 1] = tri[j];
            slot[j + 1] = slot[j];
            --j;
        }
        tri[j + 1] = t;
        slot[j + 1] = s;
    }
}

}  // namespace

struct WallTerm::Impl {
    int n_free = 0, n_vertices = 0;
    int n_tri = 0;           // walls of the last set_walls
    bool enabled = true;
    double h = 0.0;
    DeviceArray<int3> ids;
    DeviceArray<real3> normal;
    DeviceArray<real> K, g, sigma;   // 6, 3 and 3 per triangle
    DeviceArray<int> vt_ptr, vt_count, vt_fill, vt_tri;
    DeviceArray<unsigned char> vt_slot;
    DeviceArray<double> scratch;     // the per-triangle energies
    DeviceVar<int> bad;              // triangles of the last set_walls with an id outside [0, n_vertices): read by throw_if_bad
    DeviceArena* arena = nullptr;    // the stepper's (set_arena): the scan's temporaries

    int active() const { return enabled ? n_tri : 0; }
    WallSpmvView view() {
        WallSpmvView v;
        v.n = active();
        v.n_free = n_free;
        v.ids = ids.data();
        v.normal = normal.data();
        v.K = K.data();
        v.sigma = sigma.data();
        v.vt_ptr = vt_ptr.data();
        v.vt_tri = vt_tri.data();
        v.vt_slot = vt_slot.data();
        return v;
    }
};

WallTerm::WallTerm(int n_free, int n_vertices) : impl_(nullptr) {
    if (n_free < 0 || n_vertices < n_free)
        throw std::invalid_argument("WallTerm: need 0 <= n_free <= n_vertices (got n_free " + std::to_string(n_free) +
                                    ", n_vertices " + std::to_string(n_vertices) + ")");
    Impl* I = new Impl;
    try {
        I->n_free = n_free;
        I->n_vertices = n_vertices;
        // every row empty until set_walls: the view is valid from the start
        I->vt_ptr.resize(size_t(n_free) + 1);
        I->vt_ptr.zero();
        I->vt_count.resize(size_t(n_free) + 1);
        I->vt_fill.resize(size_t(n_free) + 1);
    } catch (...) {
        delete I;
        throw;
    }
    impl_ = I;
}

WallTerm::~WallTerm() { delete impl_; }

void WallTerm::set_walls(int n_tri, const int3* d_ids, const real3* d_normals, const real* d_K) {
    Impl& I = *impl_;
    I.n_tri = 0;   // no walls until the new ones are in place
    if (n_tri < 0) throw std::invalid_argument("WallTerm::set_walls: negative triangle count " + std::to_string(n_tri));
    if (n_tri > 0 && (d_ids == nullptr || d_normals == nullptr || d_K == nullptr))
        throw std::invalid_argument("WallTerm::set_walls: null ids, normals or K for " + std::to_string(n_tri) + " walls");
    const size_t nt = size_t(n_tri);
    I.ids.loose_resize(nt);
    I.normal.loose_resize(nt);
    I.K.loose_resize(6 * nt);
    I.g.loose_resize(3 * nt);
    I.sigma.loose_resize(3 * nt);
    I.scratch.loose_resize(nt);
    I.vt_tri.loose_resize(3 * nt);
    I.vt_slot.loose_resize(3 * nt);
    // S7 D1 (the plan's Task 16): the copies and the zeroings asynchronous on the default stream (the term's kernels run on it or on a
    // stream that orders with it), no synchronisation per step
    if (n_tri > 0) {
        CS_CUDA_CHECK(cudaMemcpyAsync(I.ids.data(), d_ids, sizeof(int3) * nt, cudaMemcpyDeviceToDevice, 0));
        CS_CUDA_CHECK(cudaMemcpyAsync(I.normal.data(), d_normals, sizeof(real3) * nt, cudaMemcpyDeviceToDevice, 0));
        CS_CUDA_CHECK(cudaMemcpyAsync(I.K.data(), d_K, sizeof(real) * 6 * nt, cudaMemcpyDeviceToDevice, 0));
        I.g.zero(cudaStream_t(0));
    }
    // count, scan, fill, sort rows (ContactSystem::build_incidence)
    I.vt_count.zero(cudaStream_t(0));
    CS_CUDA_CHECK(cudaMemsetAsync(I.bad.data(), 0, sizeof(int), 0));
    if (n_tri > 0) {
        k_count_incidence<<<grid_for(n_tri), kBlock>>>(n_tri, I.n_free, I.n_vertices, I.ids.data(), I.vt_count.data(),
                                                       I.bad.data());
        CS_CUDA_KERNEL_CHECK();
        // S7 S8: the bad count stays on the device (throw_if_bad reads it when the caller synchronises anyway); the fill below
        // skips a bad triangle and the term is set as for good ids
    }
    // S7 S8, S9: the scan on the stepper's arena, nothing synchronising at its end (the fill below is a kernel on this stream)
    exclusive_scan_ints(I.arena, I.vt_count.data(), I.vt_count.data() + I.n_free + 1, I.vt_ptr.data());
    if (n_tri > 0) {
        I.vt_fill.zero(cudaStream_t(0));
        k_fill_incidence<<<grid_for(n_tri), kBlock>>>(n_tri, I.n_free, I.n_vertices, I.ids.data(), I.vt_ptr.data(),
                                                      I.vt_fill.data(), I.vt_tri.data(), I.vt_slot.data());
        CS_CUDA_KERNEL_CHECK();
        k_sort_rows<<<grid_for(I.n_free), kBlock>>>(I.n_free, I.vt_ptr.data(), I.vt_tri.data(), I.vt_slot.data());
        CS_CUDA_KERNEL_CHECK();
    }
    I.n_tri = n_tri;
}

void WallTerm::throw_if_bad() {   // S7 S8: the vertex-id check of set_walls, read when the caller synchronises anyway
    Impl& I = *impl_;
    if (I.n_tri == 0) return;
    const int bad = I.bad.get();
    if (bad == 0) return;
    const int n_tri = I.n_tri;
    I.n_tri = 0;   // the term without walls, as the synchronous refusal left it
    I.vt_ptr.zero();
    throw std::invalid_argument("WallTerm::set_walls: a vertex id outside [0, " + std::to_string(I.n_vertices) + ") in " +
                                std::to_string(bad) + " of " + std::to_string(n_tri) + " triangles");
}

const int* WallTerm::d_bad() const { return impl_->bad.data(); }

void WallTerm::set_arena(DeviceArena* arena) { impl_->arena = arena; }

void WallTerm::set_targets(const real* d_g) {
    Impl& I = *impl_;
    if (I.n_tri == 0) return;
    if (d_g == nullptr) throw std::invalid_argument("WallTerm::set_targets: null targets for " + std::to_string(I.n_tri) + " walls");
    CS_CUDA_CHECK(cudaMemcpyAsync(I.g.data(), d_g, sizeof(real) * 3 * size_t(I.n_tri), cudaMemcpyDeviceToDevice, 0));   // S7 D1
}

void WallTerm::enable(bool on) { impl_->enabled = on; }
bool WallTerm::enabled() const { return impl_->enabled; }   // S7 phase 2 Task 6

void WallTerm::set_h(double h) { impl_->h = h; }

void WallTerm::energy_to(const real3* d_x_hat, const real3* d_x_prev, double* d_out, cudaStream_t stream) const {
    Impl& I = *impl_;
    const int n = I.active();
    k_energy<<<grid_for(n), kBlock, 0, stream>>>(n, I.ids.data(), I.normal.data(), I.K.data(), I.g.data(), I.h, d_x_hat,
                                                 d_x_prev, I.scratch.data());
    CS_CUDA_KERNEL_CHECK();
    k_reduce_sum<<<1, kBlock, 0, stream>>>(n, I.scratch.data(), d_out);
    CS_CUDA_KERNEL_CHECK();
}

void WallTerm::add_gradient(const real3* d_x_hat, const real3* d_x_prev, real3* d_G, cudaStream_t stream) const {
    Impl& I = *impl_;
    const int n = I.active();
    k_grad_sigma<<<grid_for(n), kBlock, 0, stream>>>(n, I.ids.data(), I.normal.data(), I.K.data(), I.g.data(), I.h, d_x_hat,
                                                     d_x_prev, I.sigma.data());
    CS_CUDA_KERNEL_CHECK();
    const int rows = n ? I.n_free : 0;
    k_gather<<<grid_for(rows), kBlock, 0, stream>>>(nullptr, rows, I.view(), d_G);
    CS_CUDA_KERNEL_CHECK();
}

void WallTerm::preload_spmv_kernels() {   // S7 phase 2 Task 9 (folds-t9.md M6)
    cudaFuncAttributes a{};
    CS_CUDA_CHECK(cudaFuncGetAttributes(&a, k_tri_sigma));
    CS_CUDA_CHECK(cudaFuncGetAttributes(&a, k_gather));
}

void WallTerm::spmv_add(const real3* d_p, real3* d_y, cudaStream_t stream, const int* d_skip) const {
    Impl& I = *impl_;
    const WallSpmvView V = I.view();
    const int rows = V.n ? I.n_free : 0;
    k_tri_sigma<<<grid_for(V.n), kBlock, 0, stream>>>(d_skip, V, d_p);
    CS_CUDA_KERNEL_CHECK();
    k_gather<<<grid_for(rows), kBlock, 0, stream>>>(d_skip, rows, V, d_y);
    CS_CUDA_KERNEL_CHECK();
}

WallSpmvView WallTerm::spmv_view() const { return impl_->view(); }

void WallTerm::add_diagonal_blocks(real* d_diag9, cudaStream_t stream) const {
    Impl& I = *impl_;
    const WallSpmvView V = I.view();
    const int rows = V.n ? I.n_free : 0;
    k_diag<<<grid_for(rows), kBlock, 0, stream>>>(rows, V, d_diag9);
    CS_CUDA_KERNEL_CHECK();
}

}  // namespace cs
