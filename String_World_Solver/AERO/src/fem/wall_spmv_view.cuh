#pragma once
// POD view of the wall term's SpMV data for the fused CG iteration (S3 §3.1, P4; IS §12.3 item 14).
// The device functions are the SpMV of wall_term.cu: its kernels k_tri_sigma and k_gather call
// them, so the kernel path and the fused kernel form the term's products expression for
// expression. Keep the two in step if either changes.
#ifndef CS_WALL_SPMV_VIEW_CUH
#define CS_WALL_SPMV_VIEW_CUH

#include "core/typedef.cuh"

namespace cs {

namespace wall_detail {
__device__ __forceinline__ double dot3d(const real3& u, const real3& v) {
    return double(u.x) * double(v.x) + double(u.y) * double(v.y) + double(u.z) * double(v.z);
}
__device__ __forceinline__ real3 add3(const real3& u, const real3& v) { return make_real3(u.x + v.x, u.y + v.y, u.z + v.z); }
}  // namespace wall_detail

struct WallSpmvView {
    int n = 0;                       // triangles the term applies: 0 while it is disabled or has no walls
    int n_free = 0;
    const int3* ids = nullptr;       // global vertex ids
    const real3* normal = nullptr;   // n_t
    const real* K = nullptr;         // 6 per triangle: K_t's upper triangle over the vertex slots, K00 K01 K02 K11 K12 K22
    real* sigma = nullptr;           // 3 per triangle
    const int* vt_ptr = nullptr;     // n_free + 1: free vertex -> its (triangle, slot) pairs, sorted by (triangle, slot)
    const int* vt_tri = nullptr;
    const unsigned char* vt_slot = nullptr;
};

// pass 1 for triangle t: s_j = n_t . p[i_j] over the free vertices (0 for a prescribed one), sigma_t = K_t s
__device__ __forceinline__ void wall_tri_sigma(const WallSpmvView& V, int t, const real3* __restrict__ p) {
    const int3 id = V.ids[t];
    const real3 nt = V.normal[t];
    const double s0 = id.x < V.n_free ? wall_detail::dot3d(nt, p[id.x]) : 0.0;
    const double s1 = id.y < V.n_free ? wall_detail::dot3d(nt, p[id.y]) : 0.0;
    const double s2 = id.z < V.n_free ? wall_detail::dot3d(nt, p[id.z]) : 0.0;
    const real* k = V.K + 6 * t;
    const double k00 = double(k[0]), k01 = double(k[1]), k02 = double(k[2]);
    const double k11 = double(k[3]), k12 = double(k[4]), k22 = double(k[5]);
    real* sg = V.sigma + 3 * t;
    sg[0] = real(k00 * s0 + k01 * s1 + k02 * s2);
    sg[1] = real(k01 * s0 + k11 * s1 + k12 * s2);
    sg[2] = real(k02 * s0 + k12 * s1 + k22 * s2);
}

// pass 2 for free vertex v: y_v += sum over its row of sigma_t[slot] n_t, in CSR order, double accumulators
__device__ __forceinline__ void wall_vertex_gather(const WallSpmvView& V, int v, real3* __restrict__ y) {
    const int b = V.vt_ptr[v], e = V.vt_ptr[v + 1];
    if (b == e) return;
    double ax = 0.0, ay = 0.0, az = 0.0;
    for (int k = b; k < e; ++k) {
        const int t = V.vt_tri[k];
        const double s = double(V.sigma[3 * t + V.vt_slot[k]]);
        const real3 nt = V.normal[t];
        ax += s * double(nt.x);
        ay += s * double(nt.y);
        az += s * double(nt.z);
    }
    y[v] = wall_detail::add3(y[v], make_real3(real(ax), real(ay), real(az)));
}

}  // namespace cs

#endif  // CS_WALL_SPMV_VIEW_CUH
