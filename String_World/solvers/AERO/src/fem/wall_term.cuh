#pragma once
// The per-triangle wall term of the coupled step (S3 §3.1, P4; CM §6.1, §6.2). For every wall
// triangle t with vertices (i_1, i_2, i_3), unit normal n_t (frozen per step), the symmetric PSD
// 3x3 matrix K_t over its vertex slots (frozen per step) and the targets g_t (per sweep):
//
//     W = sum_t 1/2 s_t^T K_t s_t - h g_t^T s_t,      s_{t,j} = n_t . (x_hat[i_j] - x^n[i_j]),
//
// gradient (K_t s_t - h g_t)_j n_t on vertex i_j, Hessian block (j, l) = (K_t)_jl n_t n_t^T, i.e.
// K_t (x) n_t n_t^T: PSD, rank <= 3, no projection needed. W is in the solver's units already
// (kg m^2, CM §6.1), so nothing here is scaled by h^2, unlike the elastic and bending terms. It is
// applied matrix-free like BendingSystem: a per-triangle pass and a per-vertex gather over a
// vertex -> (triangle, slot) CSR of the free vertices; only the 3x3 diagonal blocks enter the
// block-Jacobi preconditioner, and the mu estimate does not see the term (CM §6.2).
//
// Prescribed vertices (id >= n_free) enter s_t with their displacement but have no CSR row: no
// gradient row, and s(p)_j = 0 in the product. Held vertices are free and have rows, which the
// stepper masks as it does for every term (k_mask_held on the gradient; the CG keeps p = 0 and
// zeroes r, z on held rows).
//
// Deterministic: the CSR is built on the device as ContactSystem::build_incidence builds the
// contact incidence (count, scan, fill with integer atomics, then every row sorted by (triangle,
// slot), so the gather order is canonical); every accumulation is a gather in CSR order with
// double accumulators; the energy is a fixed-order reduction; no float atomics.
//
// Disabled (enable(false), or no walls), every kernel still launches, with n = 0: the energy is 0
// and nothing reaches the gradient, the product or the diagonal, and the CG graph's topology is the
// same as when the term is on.
#include "core/typedef.cuh"
#include "fem/wall_spmv_view.cuh"

namespace cs {

class DeviceArena;   // core/device_arena.cuh

class WallTerm {
public:
    // n_free: the free vertices [0, n_free) (the CG's rows); n_vertices: every vertex id is below it.
    WallTerm(int n_free, int n_vertices);
    ~WallTerm();
    WallTerm(const WallTerm&) = delete;
    WallTerm& operator=(const WallTerm&) = delete;

    // The walls of a step, from device arrays copied device to device on the default stream:
    // n_tri triangles with global vertex ids in [0, n_vertices), unit normals, and K_t as 6 reals
    // per triangle (xx xy xz yy yz zz: the upper triangle over the three vertex slots). Builds the
    // CSR; the targets are zero until set_targets. Throws std::invalid_argument on a negative
    // n_tri or a null array. A vertex id outside [0, n_vertices) is NOT refused here (S7 S8: the check would cost a host
    // synchronisation): the fill skips such a triangle, the count of them stays on the device (d_bad()), and throw_if_bad()
    // refuses it. The term's other kernels read x[id] per triangle, so a bad id that is used reads out of range during the
    // solve, before any check: a caller that cannot vouch for its ids calls throw_if_bad() before the term is used (P-R24).
    // The coupled driver's ids are the shell mesh's own triangles; for those the stepper's step-end readback carries the
    // count as a diagnostic (Stepper::commit throws throw_if_bad()'s message when it is non-zero, which it reaches only if the
    // out-of-range reads did not fault first, or the term was disabled), not as a refusal before use.
    void set_walls(int n_tri, const int3* d_ids, const real3* d_normals, const real* d_K);
    // The deferred vertex-id check of set_walls: reads the bad count (a synchronisation); with some, throws the
    // std::invalid_argument set_walls threw at 83a5db6 (same message) and leaves the term without walls. Returns at once
    // without walls.
    void throw_if_bad();
    // The bad count of the last set_walls (a device int), for a packed readback.
    const int* d_bad() const;
    // S7 S8, S9, P1: the stepper's arena (core/device_arena.cuh) for the scan of set_walls; without one the scan is the
    // synchronous thrust::device one.
    void set_arena(DeviceArena* arena);
    // g_t of the current walls: 3 reals per triangle in the walls' order (device, copied device to device).
    void set_targets(const real* d_g);
    // On (the default) or off (CM §6.1: sweep 0 has no wall term). Data and CSR are kept.
    void enable(bool on);
    bool enabled() const;   // S7 phase 2 Task 6: the switch enable() set (the factor's sample takes the walls only while it is on)
    // The step size of the -h g_t terms (s).
    void set_h(double h);

    // sum_t 1/2 s_t^T K_t s_t - h g_t^T s_t, written to the device double d_out (no host sync;
    // per-triangle doubles folded in a fixed order). 0 when disabled or without walls.
    void energy_to(const real3* d_x_hat, const real3* d_x_prev, double* d_out, cudaStream_t stream) const;
    // sigma_t = K_t s_t - h g_t per triangle; G[v] += sum over v's row of sigma_t[slot] n_t (free v).
    void add_gradient(const real3* d_x_hat, const real3* d_x_prev, real3* d_G, cudaStream_t stream) const;
    // y[v] += sum over v's row of (K_t s(p))_slot n_t, s(p)_j = n_t . p[i_j] for i_j < n_free, else 0.
    // Kernels on `stream`, each returning at once while *d_skip != 0 (the CG graph's early exit); no
    // allocation and no host synchronisation.
    void spmv_add(const real3* d_p, real3* d_y, cudaStream_t stream, const int* d_skip) const;
    // S7 phase 2 Task 9 (folds-t9.md M6): spmv_add's two kernels loaded now (cudaFuncGetAttributes; the factor path's preload site)
    static void preload_spmv_kernels();
    // The same product as POD data and device functions for the fused CG kernel (wall_spmv_view.cuh).
    WallSpmvView spmv_view() const;
    // diag[9v ..] (row-major 3x3 per free vertex) += sum over v's row of K_t[slot][slot] n_t n_t^T.
    void add_diagonal_blocks(real* d_diag9, cudaStream_t stream) const;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace cs
