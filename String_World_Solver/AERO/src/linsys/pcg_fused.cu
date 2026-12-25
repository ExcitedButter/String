// pcg_fused.cu - the fused cooperative CG solve for small systems (IS §12.3 item 14). See
// pcg_fused.cuh. Every reduction is a fixed-order block fold written to per-block partials that
// every block then folds in the same order, so all blocks hold the same alpha, beta and
// decisions and the result is bitwise reproducible; there are no atomics.
//
// Two kernels (S7 S3, doc/aero-s7-performance-spec.md section 6.2): k_pcg_fused, the classic recurrence (four grid barriers an
// iteration; both profiles' and cs_run's), and k_pcg_fused_pipelined, Chronopoulos-Gear's (three; PcgOptions::pipelined, chosen by
// acceleration.cg "pipelined" only: built, measured 2.9 % slower an iteration on E4's systems and not adopted, the controller's
// ruling of 2026-10-23). Both call the same device functions for the operator's parts (the classic's statements moved unchanged,
// so its bits stay), and each writes which kernel ran into its state (PcgDeviceState::pipelined). Every branch around a grid
// barrier is uniform: every thread decides on the same folded doubles, so no barrier waits for a thread that took another branch
// (the cooperative launch has already guaranteed the grid co-resident, fused_blocks' occupancy test).
#include "linsys/pcg.cuh"
#include "linsys/pcg_crosscheck.h"
#include "linsys/linsys_detail.cuh"
#include "core/cuda_check.h"
#include "core/log.h"

#include <cooperative_groups.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <string>

namespace cg = cooperative_groups;

namespace cs {

using linsys_detail::block_apply;
using linsys_detail::block_mul_acc;

namespace {

constexpr int kBlock = 256;
constexpr int kLanes = 16;           // as the BSR SpMV kernel (bsr.cu)
constexpr int kReplaceEvery = 50;    // S7 S3: the pipelined kernel recomputes s = A p every 50 iterations

__device__ __forceinline__ double block_fold_sum(double acc, double* sh)
{
    sh[threadIdx.x] = acc;
    __syncthreads();
#pragma unroll
    for (int w = kBlock / 2; w > 0; w >>= 1) {
        if (threadIdx.x < w) sh[threadIdx.x] += sh[threadIdx.x + w];
        __syncthreads();
    }
    const double v = sh[0];
    __syncthreads();
    return v;
}

// Every block folds the m per-block partials in the same order: the same double everywhere.
__device__ __forceinline__ double fold_all(const double* __restrict__ part, int m, double* sh)
{
    double acc = 0.0;
    for (int i = threadIdx.x; i < m; i += kBlock) acc += part[i];
    return block_fold_sum(acc, sh);
}

__device__ __forceinline__ double dot3d(const real3& a, const real3& b)
{
    return static_cast<double>(a.x) * static_cast<double>(b.x) + static_cast<double>(a.y) * static_cast<double>(b.y) +
           static_cast<double>(a.z) * static_cast<double>(b.z);
}

// ---- the operator's parts and the update, shared by both kernels (S7 S3: the classic kernel's statements, moved unchanged) ----

// out = the BSR rows applied to in: one 16-lane group a row, its partial sums folded by shuffles; lane 0 writes the row
__device__ __forceinline__ void bsr_rows(const FusedViews& V, const real3* __restrict__ in, real3* __restrict__ out, int tid,
                                         int nt)
{
    const int n = V.n_rows;
    const unsigned lane_mask = (threadIdx.x & kLanes) ? 0xffff0000u : 0x0000ffffu;   // this 16-lane group
    for (int g = tid / kLanes; g < n; g += nt / kLanes) {
        const int lane = tid % kLanes;
        const int begin = V.row_ptr[g], end = V.row_ptr[g + 1];
        double sx = 0.0, sy = 0.0, sz = 0.0;
        for (int s = begin + lane; s < end; s += kLanes) {
            const real3 xv = in[V.col_idx[s]];
            block_mul_acc(V.blocks + 9 * static_cast<std::size_t>(s), static_cast<double>(xv.x),
                          static_cast<double>(xv.y), static_cast<double>(xv.z), sx, sy, sz);
        }
#pragma unroll
        for (int off = kLanes / 2; off > 0; off >>= 1) {
            sx += __shfl_down_sync(lane_mask, sx, off, kLanes);
            sy += __shfl_down_sync(lane_mask, sy, off, kLanes);
            sz += __shfl_down_sync(lane_mask, sz, off, kLanes);
        }
        if (lane == 0) out[g] = make_real3(static_cast<real>(sx), static_cast<real>(sy), static_cast<real>(sz));
    }
}

// the pair-side passes of contact, friction, bending (and the wall's) on in: each writes its own per-pair arrays
template <bool WithWall>
__device__ __forceinline__ void pair_side_passes(const FusedViews& V, const real3* __restrict__ in, int tid, int nt)
{
    if (V.has_contact) {
        for (int i = tid; i < V.contact.n_pairs; i += nt) contact_pair_sigma(V.contact, i, in);
        for (int i = tid; i < V.contact.n_fr; i += nt) friction_pair_scalar(V.contact, i, in);
    }
    if (V.has_bending) {
        for (int h = tid; h < V.bending.n; h += nt) bending_hinge_sigma(V.bending, h, in);
    }
    if constexpr (WithWall) {
        for (int t = tid; t < V.wall.n; t += nt) wall_tri_sigma(V.wall, t, in);
    }
}

// vertex v's gathers of the pair-side passes into out, in the kernel path's order
template <bool WithWall>
__device__ __forceinline__ void vertex_gathers(const FusedViews& V, int v, real3* __restrict__ out)
{
    if (V.has_contact) {
        if (V.contact.n_pairs) contact_vertex_gather(V.contact, v, out);
        if (V.contact.n_fr) friction_vertex_gather(V.contact, v, out);
    }
    if (V.has_bending && V.bending.n) bending_vertex_gather(V.bending, v, out);
    if constexpr (WithWall) {
        if (V.wall.n) wall_vertex_gather(V.wall, v, out);
    }
}

// a + s b, each component in double and rounded to real once (the x, r and p updates)
__device__ __forceinline__ real3 axpy3(const real3& a, double s, const real3& b)
{
    return make_real3(static_cast<real>(static_cast<double>(a.x) + s * static_cast<double>(b.x)),
                      static_cast<real>(static_cast<double>(a.y) + s * static_cast<double>(b.y)),
                      static_cast<real>(static_cast<double>(a.z) + s * static_cast<double>(b.z)));
}

// WithWall = false is the kernel without the wall term, statement for statement; true adds the
// wall term's two passes (S3 §3.1), each after the bending pass of its phase. Pcg::solve_fused
// picks the instantiation by FusedViews::has_wall.
template <bool WithWall>
__global__ void __launch_bounds__(kBlock) k_pcg_fused(FusedViews V, const real* __restrict__ diag_inv,
                                                      const real3* __restrict__ b, real3* __restrict__ x,
                                                      real3* __restrict__ r, real3* __restrict__ z,
                                                      real3* __restrict__ p, real3* __restrict__ Ap,
                                                      PcgDeviceState* __restrict__ S, double* __restrict__ part_a,
                                                      double* __restrict__ part_b, double* __restrict__ part_c,
                                                      double* __restrict__ alpha_hist,
                                                      double* __restrict__ beta_hist, double rel, int use_rz,
                                                      int max_iters, const int* __restrict__ held)
{
    cg::grid_group grid = cg::this_grid();
    __shared__ double sh[kBlock];
    const int n = V.n_rows;
    const int tid = static_cast<int>(grid.thread_rank());
    const int nt = static_cast<int>(grid.num_threads());
    const int nb = static_cast<int>(gridDim.x);
    const bool leader = (blockIdx.x == 0 && threadIdx.x == 0);

    // ---- phase 0: x = 0, r = b, z = M^-1 r, p = z; rz0 and bb ------------------------------
    double acc_a = 0.0, acc_b = 0.0;
    for (int i = tid; i < n; i += nt) {
        const real3 bi = b[i];
        x[i] = make_real3(real(0), real(0), real(0));
        r[i] = bi;
        const bool h = (held != nullptr && held[i] != 0);
        const real3 zi = h ? make_real3(real(0), real(0), real(0)) : block_apply(diag_inv + 9 * static_cast<std::size_t>(i), bi);
        z[i] = zi;
        p[i] = zi;
        acc_a += dot3d(bi, zi);
        acc_b += dot3d(bi, bi);
    }
    {
        const double va = block_fold_sum(acc_a, sh);
        if (threadIdx.x == 0) part_a[blockIdx.x] = va;
        const double vb = block_fold_sum(acc_b, sh);
        if (threadIdx.x == 0) part_b[blockIdx.x] = vb;
    }
    grid.sync();
    const double rz0 = fold_all(part_a, nb, sh);
    const double bb = fold_all(part_b, nb, sh);
    double rz = rz0, rr = bb;
    int iter = 0;
    bool done = false, converged = false, breakdown = false;
    if (!isfinite(bb)) { done = true; breakdown = true; }
    else if (bb == 0.0) { done = true; converged = true; }
    else if (!(rz0 > 0.0) || !isfinite(rz0)) { done = true; breakdown = true; }
    const double rz_tol = rel * rz0;
    const double tol2 = rel * rel * bb;
    grid.sync();   // the partials are free again

    while (!done) {
        // ---- phase 1: Ap = A p: BSR rows, then the pair-side passes of contact, friction, bending
        bsr_rows(V, p, Ap, tid, nt);
        pair_side_passes<WithWall>(V, p, tid, nt);
        grid.sync();
        // ---- phase 2: the vertex-side gathers into Ap in the kernel path's order; p . Ap
        acc_a = 0.0;
        for (int v = tid; v < n; v += nt) {
            vertex_gathers<WithWall>(V, v, Ap);
            acc_a += dot3d(p[v], Ap[v]);
        }
        // p . Ap goes to its own partial array: a block that has folded the phase-2 partials
        // and moved on must not overwrite an entry another block is still reading; with three
        // arrays every array is read and rewritten with two barriers in between.
        {
            const double vc = block_fold_sum(acc_a, sh);
            if (threadIdx.x == 0) part_c[blockIdx.x] = vc;
        }
        grid.sync();
        const double pAp = fold_all(part_c, nb, sh);
        if (!(pAp > 0.0) || !isfinite(pAp)) {
            done = true;
            breakdown = true;
        } else {
            const double alpha = rz / pAp;
            if (leader) alpha_hist[iter] = alpha;
            // ---- phase 3: x += alpha p, r -= alpha Ap, z = M^-1 r; r . z and r . r
            acc_a = 0.0;
            acc_b = 0.0;
            for (int i = tid; i < n; i += nt) {
                if (held != nullptr && held[i] != 0) {
                    r[i] = make_real3(real(0), real(0), real(0));
                    z[i] = make_real3(real(0), real(0), real(0));
                    continue;
                }
                const real3 xi = x[i], pi = p[i], ri = r[i], api = Ap[i];
                x[i] = axpy3(xi, alpha, pi);
                const real3 rn = axpy3(ri, -alpha, api);
                r[i] = rn;
                const real3 zn = block_apply(diag_inv + 9 * static_cast<std::size_t>(i), rn);
                z[i] = zn;
                acc_a += dot3d(rn, zn);
                acc_b += dot3d(rn, rn);
            }
            const double va = block_fold_sum(acc_a, sh);
            if (threadIdx.x == 0) part_a[blockIdx.x] = va;
            const double vb = block_fold_sum(acc_b, sh);
            if (threadIdx.x == 0) part_b[blockIdx.x] = vb;
        }
        grid.sync();
        if (done) break;   // uniform: every thread folded the same pAp
        const double rz_new = fold_all(part_a, nb, sh);
        rr = fold_all(part_b, nb, sh);
        iter += 1;
        if (!(rz_new > 0.0) || !isfinite(rz_new)) {   // r = 0 or breakdown: keep x
            if (rz_new == 0.0) { rz = 0.0; converged = true; }
            else breakdown = true;
            done = true;
        } else {
            const bool conv = use_rz ? (rz_new <= rz_tol) : (rr <= tol2);
            const double beta = rz_new / rz;
            rz = rz_new;
            if (leader) beta_hist[iter - 1] = beta;
            if (conv) { converged = true; done = true; }
            else if (iter >= max_iters) done = true;
            else {
                // ---- phase 4: p = z + beta p
                for (int i = tid; i < n; i += nt) {
                    const real3 zi = z[i], pi = p[i];
                    p[i] = axpy3(zi, beta, pi);
                }
            }
        }
        grid.sync();   // p complete, partials free
    }
    if (leader) {
        S->iter = iter;
        S->done = 1;
        S->converged = converged ? 1 : 0;
        S->breakdown = breakdown ? 1 : 0;
        S->rz = rz;
        S->rz0 = rz0;
        S->bb = bb;
        S->rr = rr;
        S->use_rz = use_rz;
        S->max_iters = max_iters;
        S->replacements = 0;   // S7 S3: the classic kernel ran
        S->pipelined = 0;
    }
}

// S7 S3: Chronopoulos-Gear's pipelined CG, the classic's arguments but Ap (its w = A z takes Ap_'s storage; two __restrict__
// arguments may not alias) plus s = A p, w = A z and the replacement period. With w = A z, the three inner products gamma = (r, z),
// delta = (w, z) and rr = (r, r) are reduced in one phase, and s = A p is carried by s = w + beta s:
//   phase 1  w = A z's BSR rows and pair-side passes                                        barrier 1
//   phase 2  the gathers into w; the partials of gamma, delta, rr                           barrier 2
//   phase 3  the fold; the stop on gamma (or rr); beta = gamma / gamma_old,
//            alpha = gamma / (delta - beta gamma / alpha_old); p = z + beta p, s = w + beta s,
//            x += alpha p, r -= alpha s, z = M^-1 r                                         barrier 3 (z complete, partials free)
// The stop reads gamma one operator application after the classic reads it, so a converged solve runs one more w = A z than the
// classic's (its iterate and its count are the classic's in exact arithmetic). In floating point s drifts from A p: every
// replace_every iterations s is computed as A p instead (residual replacement, Ghysels-Vanroose's remedy), two barriers more.
// The p and s updates, the replacement's gathers and the x, r, z update visit row i from the same thread (i = tid; i += nt), so no
// barrier separates them. __launch_bounds__' second argument (2 blocks an SM, so at most 128 registers a thread) keeps it as
// co-resident as the classic (106 registers, 2 blocks an SM: 256 on the RTX 4090's 128 SMs, E4's grid 186 blocks), so that the
// pipelined kernel never takes a solve off the fused path for its registers (section 3.3: pcg_unfused_solves 0).
template <bool WithWall>
__global__ void __launch_bounds__(kBlock, 2) k_pcg_fused_pipelined(
    FusedViews V, const real* __restrict__ diag_inv, const real3* __restrict__ b, real3* __restrict__ x, real3* __restrict__ r,
    real3* __restrict__ z, real3* __restrict__ p, PcgDeviceState* __restrict__ S, double* __restrict__ part_a,
    double* __restrict__ part_b, double* __restrict__ part_c, double* __restrict__ alpha_hist, double* __restrict__ beta_hist,
    double rel, int use_rz, int max_iters, const int* __restrict__ held, real3* __restrict__ s, real3* __restrict__ w,
    int replace_every)
{
    cg::grid_group grid = cg::this_grid();
    __shared__ double sh[kBlock];
    const int n = V.n_rows;
    const int tid = static_cast<int>(grid.thread_rank());
    const int nt = static_cast<int>(grid.num_threads());
    const int nb = static_cast<int>(gridDim.x);
    const bool leader = (blockIdx.x == 0 && threadIdx.x == 0);

    // ---- phase 0: the classic's without p = z: x = 0, r = b, z = M^-1 r; rz0 and bb -----------
    double acc_a = 0.0, acc_b = 0.0, acc_c = 0.0;
    for (int i = tid; i < n; i += nt) {
        const real3 bi = b[i];
        x[i] = make_real3(real(0), real(0), real(0));
        r[i] = bi;
        const bool h = (held != nullptr && held[i] != 0);
        const real3 zi = h ? make_real3(real(0), real(0), real(0)) : block_apply(diag_inv + 9 * static_cast<std::size_t>(i), bi);
        z[i] = zi;
        acc_a += dot3d(bi, zi);
        acc_b += dot3d(bi, bi);
    }
    {
        const double va = block_fold_sum(acc_a, sh);
        if (threadIdx.x == 0) part_a[blockIdx.x] = va;
        const double vb = block_fold_sum(acc_b, sh);
        if (threadIdx.x == 0) part_b[blockIdx.x] = vb;
    }
    grid.sync();   // z complete before phase 1 reads it; the partials of rz0 and bb written
    const double rz0 = fold_all(part_a, nb, sh);
    const double bb = fold_all(part_b, nb, sh);
    double rz = rz0, rr = bb;
    int iter = 0;
    bool done = false, converged = false, breakdown = false;
    if (!isfinite(bb)) { done = true; breakdown = true; }
    else if (bb == 0.0) { done = true; converged = true; }
    else if (!(rz0 > 0.0) || !isfinite(rz0)) { done = true; breakdown = true; }
    const double rz_tol = rel * rz0;
    const double tol2 = rel * rel * bb;
    // no barrier here (the classic has one): phase 2 rewrites the partials only after barrier 1, which every block reaches after
    // its fold above

    double gamma_old = 0.0, alpha_old = 0.0, gamma = rz0, delta = 0.0;
    int replacements = 0;
    while (!done) {
        // ---- phase 1: w = A z (the BSR rows and the pair-side passes on z)
        bsr_rows(V, z, w, tid, nt);
        pair_side_passes<WithWall>(V, z, tid, nt);
        grid.sync();                                                                          // barrier 1
        // ---- phase 2: the vertex-side gathers into w; the partials of gamma = (r, z), delta = (w, z) and rr = (r, r)
        acc_a = 0.0;
        acc_b = 0.0;
        acc_c = 0.0;
        for (int v = tid; v < n; v += nt) {
            vertex_gathers<WithWall>(V, v, w);
            acc_a += dot3d(r[v], z[v]);
            acc_b += dot3d(w[v], z[v]);
            acc_c += dot3d(r[v], r[v]);
        }
        {
            const double va = block_fold_sum(acc_a, sh);
            if (threadIdx.x == 0) part_a[blockIdx.x] = va;
            const double vb = block_fold_sum(acc_b, sh);
            if (threadIdx.x == 0) part_b[blockIdx.x] = vb;
            const double vc = block_fold_sum(acc_c, sh);
            if (threadIdx.x == 0) part_c[blockIdx.x] = vc;
        }
        grid.sync();                                                                          // barrier 2
        gamma = fold_all(part_a, nb, sh);
        delta = fold_all(part_b, nb, sh);
        rr = fold_all(part_c, nb, sh);
        // ---- phase 3: the stop on gamma (or rr) one operator application after the classic reads it; then beta, alpha, p, s, x,
        // r, z. Every branch is uniform (each thread folded the same partials), so the barriers inside it are reached by all.
        if (!(gamma > 0.0) || !isfinite(gamma)) {   // r = 0 or a breakdown: keep x (the classic's rz_new test)
            if (gamma == 0.0) { rz = 0.0; converged = true; }
            else breakdown = true;
            done = true;
        } else {
            rz = gamma;   // the classic's rz here: (r, z) of the current iterate
            if (iter > 0 && (use_rz ? (gamma <= rz_tol) : (rr <= tol2))) {
                converged = true;
                done = true;
            } else if (iter >= max_iters) {
                done = true;
            } else {
                const double beta = iter == 0 ? 0.0 : gamma / gamma_old;
                const double denom = iter == 0 ? delta : delta - beta * gamma / alpha_old;   // (p, A p) by the recurrence
                if (!(denom > 0.0) || !isfinite(denom)) {   // the classic's pAp test
                    breakdown = true;
                    done = true;
                } else {
                    const double alpha = gamma / denom;
                    if (leader) {
                        alpha_hist[iter] = alpha;
                        if (iter > 0) beta_hist[iter - 1] = beta;   // the classic's indexing
                    }
                    const bool replace = replace_every > 0 && iter > 0 && iter % replace_every == 0;
                    for (int i = tid; i < n; i += nt) {   // p = z + beta p; s = w + beta s (the first iteration: p = z, s = w)
                        p[i] = iter == 0 ? z[i] : axpy3(z[i], beta, p[i]);
                        if (!replace) s[i] = iter == 0 ? w[i] : axpy3(w[i], beta, s[i]);
                    }
                    if (replace) {   // residual replacement: s = A p computed, not carried
                        grid.sync();   // p complete; the pair-side arrays of phase 1 gathered (barrier 2)
                        bsr_rows(V, p, s, tid, nt);
                        pair_side_passes<WithWall>(V, p, tid, nt);
                        grid.sync();
                        for (int v = tid; v < n; v += nt) vertex_gathers<WithWall>(V, v, s);
                        ++replacements;
                    }
                    for (int i = tid; i < n; i += nt) {   // x += alpha p; r -= alpha s; z = M^-1 r (held rows 0, as the classic)
                        if (held != nullptr && held[i] != 0) {
                            r[i] = make_real3(real(0), real(0), real(0));
                            z[i] = make_real3(real(0), real(0), real(0));
                            continue;
                        }
                        x[i] = axpy3(x[i], alpha, p[i]);
                        const real3 rn = axpy3(r[i], -alpha, s[i]);
                        r[i] = rn;
                        z[i] = block_apply(diag_inv + 9 * static_cast<std::size_t>(i), rn);
                    }
                    gamma_old = gamma;
                    alpha_old = alpha;
                    iter += 1;
                }
            }
        }
        grid.sync();                                                                          // barrier 3: z complete, partials free
    }
    if (leader) {   // the classic's words, plus the pipelined ones
        S->iter = iter;
        S->done = 1;
        S->converged = converged ? 1 : 0;
        S->breakdown = breakdown ? 1 : 0;
        S->rz = rz;
        S->rz0 = rz0;
        S->bb = bb;
        S->rr = rr;
        S->use_rz = use_rz;
        S->max_iters = max_iters;
        S->gamma = gamma;
        S->delta = delta;
        S->replacements = replacements;
        S->pipelined = 1;
    }
}

// ---- CS_PCG_CROSSCHECK (S7 S3, P-R10): the process-wide tally of the solves both kernels ran ----
struct CrosscheckTally {
    std::mutex m;
    long long solves = 0, equal = 0, nonfinite = 0;
    int max_iter_diff = 0;
    double max_rel = 0.0;
    long long it_classic = 0, it_pipelined = 0;   // the iterations of each kernel in all
    double ms_classic = 0.0, ms_pipelined = 0.0;  // each kernel's GPU time in all (CUDA events around each launch on the PCG's stream)
};
CrosscheckTally& crosscheck_tally()
{
    static CrosscheckTally t;
    return t;
}
bool crosscheck_on()
{
    static const bool on = [] {
        const char* e = std::getenv("CS_PCG_CROSSCHECK");
        return e != nullptr && e[0] != '\0' && !(e[0] == '0' && e[1] == '\0');
    }();
    return on;
}

}  // namespace

std::string pcg_crosscheck_summary()
{
    CrosscheckTally& t = crosscheck_tally();
    std::lock_guard<std::mutex> lock(t.m);
    if (t.solves == 0) return std::string();
    std::string s = fmt::format("pcg crosscheck summary: {} solves, the largest iteration difference {}, the largest relative "
                                "difference {:.3e} (the iteration counts equal on {} of {})",
                                t.solves, t.max_iter_diff, t.max_rel, t.equal, t.solves);
    if (t.nonfinite) s += fmt::format("; {} non-finite relative differences", t.nonfinite);
    s += fmt::format("; the kernels in all: classic {} iterations in {:.3f} ms, pipelined {} iterations in {:.3f} ms (CUDA events)",
                     t.it_classic, t.ms_classic, t.it_pipelined, t.ms_pipelined);
    return s;
}

bool BsrOperator::fused_views(FusedViews& v) const
{
    v = FusedViews{};
    v.n_rows = A->n_rows();
    v.row_ptr = A->pattern->row_ptr.data();
    v.col_idx = A->pattern->col_idx.data();
    v.blocks = A->blocks.data();
    return true;
}

// The grid of the fused solve at V's counts: the largest of kLanes x n, the pair and friction counts, the hinges and the wall
// triangles, in blocks of kBlock; 0 when it would not be co-resident (the graph path's case). The co-residency is the chosen
// kernel's (S7 S3: `pipelined`)
int Pcg::fused_blocks(const FusedViews& V, bool pipelined)
{
    const int n = V.n_rows;
    long long work = static_cast<long long>(kLanes) * n;
    if (V.has_contact) work = std::max(work, static_cast<long long>(std::max(V.contact.n_pairs, V.contact.n_fr)));
    if (V.has_bending) work = std::max(work, static_cast<long long>(V.bending.n));
    if (V.has_wall) work = std::max(work, static_cast<long long>(V.wall.n));
    int blocks = static_cast<int>((work + kBlock - 1) / kBlock);
    blocks = std::max(blocks, 1);
    // S7 S4: the occupancy and the SM count are properties of the kernel variant and the device: queried once; S7 S3: four
    // variants, indexed 2 * pipelined + has_wall
    static int per_sm_cache[4] = {-1, -1, -1, -1}, sms_cache = -1;
    int& per_sm = per_sm_cache[2 * (pipelined ? 1 : 0) + (V.has_wall ? 1 : 0)];
    if (per_sm < 0) {
        if (pipelined) {
            if (V.has_wall) CS_CUDA_CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&per_sm, k_pcg_fused_pipelined<true>, kBlock, 0));
            else CS_CUDA_CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&per_sm, k_pcg_fused_pipelined<false>, kBlock, 0));
        } else {
            if (V.has_wall) CS_CUDA_CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&per_sm, k_pcg_fused<true>, kBlock, 0));
            else CS_CUDA_CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&per_sm, k_pcg_fused<false>, kBlock, 0));
        }
    }
    if (sms_cache < 0) {
        int device = 0;
        CS_CUDA_CHECK(cudaGetDevice(&device));
        CS_CUDA_CHECK(cudaDeviceGetAttribute(&sms_cache, cudaDevAttrMultiProcessorCount, device));
    }
    const int max_blocks = per_sm * sms_cache;
    if (blocks > max_blocks) return 0;   // the grid would not be co-resident: graph path
    return blocks;
}

// The arrays the fused launch writes, sized for `blocks` and max_iters (outside any capture: they may grow)
void Pcg::reserve_fused(int blocks, int max_iters_opt)
{
    const int max_iters = std::max(max_iters_opt, 1);
    if (alpha_hist_.size() < static_cast<std::size_t>(max_iters) + 1) {
        alpha_hist_.resize(static_cast<std::size_t>(max_iters) + 1);
        beta_hist_.resize(static_cast<std::size_t>(max_iters) + 1);
    }
    if (part_a_.size() < static_cast<std::size_t>(blocks)) {
        part_a_.resize(static_cast<std::size_t>(blocks));
        part_b_.resize(static_cast<std::size_t>(blocks));
    }
    if (part_c_.size() < static_cast<std::size_t>(blocks)) part_c_.resize(static_cast<std::size_t>(blocks));
}

void Pcg::debug_grow_partials() { part_c_.resize(part_c_.capacity() + 256); }   // Task 14's review M-1 (test-only)

// The cooperative launch on stream_ (the kernel's phase 0 zeroes x); nothing is read back here. S7 S3: the kernel opt.pipelined
// chooses, the pipelined one with s_, Ap_ (its w) and the replacement period appended
void Pcg::launch_fused(const FusedViews& V, int blocks, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt)
{
    const int max_iters = std::max(opt.max_iters, 1);
    double rel = static_cast<double>(opt.rel_tol);
    int use_rz = (opt.criterion == PcgCriterion::PreconditionedResidual) ? 1 : 0;
    int max_it = max_iters;
    const int* held = opt.held;
    FusedViews Vv = V;
    const real* d_inv = diag_inv;
    const real3* bp = b;
    real3* xp = x;
    real3* rp = r_.data();
    real3* zp = z_.data();
    real3* pp = p_.data();
    real3* app = Ap_.data();
    PcgDeviceState* sp = d_state_;
    double* pa = part_a_.data();
    double* pb = part_b_.data();
    double* pc = part_c_.data();
    double* ah = alpha_hist_.data();
    double* bh = beta_hist_.data();
    if (opt.pipelined) {
        real3* s3 = s_.data();
        real3* wp = Ap_.data();
        int every = kReplaceEvery;
        void* args[] = {&Vv, &d_inv, &bp, &xp, &rp, &zp, &pp, &sp, &pa, &pb, &pc, &ah, &bh, &rel, &use_rz, &max_it, &held,
                        &s3, &wp, &every};
        const void* kernel = V.has_wall ? reinterpret_cast<const void*>(k_pcg_fused_pipelined<true>)
                                        : reinterpret_cast<const void*>(k_pcg_fused_pipelined<false>);
        CS_CUDA_CHECK(cudaLaunchCooperativeKernel(kernel, dim3(blocks), dim3(kBlock), args, 0, stream_));
        CS_CUDA_KERNEL_CHECK();
        return;
    }
    void* args[] = {&Vv, &d_inv, &bp, &xp, &rp, &zp, &pp, &app, &sp, &pa, &pb, &pc, &ah, &bh, &rel, &use_rz, &max_it, &held};
    const void* kernel = V.has_wall ? reinterpret_cast<const void*>(k_pcg_fused<true>)
                                    : reinterpret_cast<const void*>(k_pcg_fused<false>);
    CS_CUDA_CHECK(cudaLaunchCooperativeKernel(kernel, dim3(blocks), dim3(kBlock), args, 0, stream_));
    CS_CUDA_KERNEL_CHECK();
}

bool Pcg::solve_fused(const FusedViews& V, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt,
                      PcgStats& st)
{
    const int blocks = fused_blocks(V, opt.pipelined);
    if (blocks == 0) return false;   // the grid would not be co-resident: graph path
    reserve_fused(blocks, opt.max_iters);
    const bool xc = crosscheck_on();   // S7 S3: the crosscheck also times the run's own launch (events on stream_)
    cudaEvent_t ev[2] = {nullptr, nullptr};
    if (xc) {
        CS_CUDA_CHECK(cudaEventCreate(&ev[0]));
        CS_CUDA_CHECK(cudaEventCreate(&ev[1]));
        CS_CUDA_CHECK(cudaEventRecord(ev[0], stream_));
    }
    launch_fused(V, blocks, diag_inv, b, x, opt);
    if (xc) CS_CUDA_CHECK(cudaEventRecord(ev[1], stream_));
    CS_CUDA_CHECK(cudaMemcpyAsync(h_state_, d_state_, sizeof(PcgDeviceState), cudaMemcpyDeviceToHost, stream_));
    CS_CUDA_CHECK(cudaStreamSynchronize(stream_));
    const PcgDeviceState& S = *h_state_;
    st = PcgStats{};
    st.iterations = S.iter;
    st.converged = S.converged != 0;
    st.breakdown = S.breakdown != 0;
    st.initial_residual = std::sqrt(S.bb);
    st.final_residual = std::sqrt(S.rr);
    st.preconditioned_ratio = (S.rz0 > 0.0 && S.rz >= 0.0) ? std::sqrt(S.rz / S.rz0) : 0.0;
    st.fused = true;
    st.pipelined = S.pipelined != 0;   // S7 S3: the kernel's own word
    st.replacements = S.replacements;
    if (opt.estimate_spectrum && S.iter >= 2) {
        std::vector<double> alphas(static_cast<std::size_t>(S.iter)), betas(static_cast<std::size_t>(S.iter));
        alpha_hist_.download(alphas.data(), alphas.size());
        beta_hist_.download(betas.data(), betas.size());
        lanczos_extremes_public(alphas, betas, st);
    }
    if (xc) {   // after everything that reads this solve's arrays
        float own_ms = 0.0f;
        CS_CUDA_CHECK(cudaEventElapsedTime(&own_ms, ev[0], ev[1]));
        CS_CUDA_CHECK(cudaEventDestroy(ev[0]));
        CS_CUDA_CHECK(cudaEventDestroy(ev[1]));
        crosscheck_fused(V, diag_inv, b, x, opt, st, own_ms);
    }
    return true;
}

// S7 S3's in-process crosscheck (CS_PCG_CROSSCHECK=1): the other kernel on the same system, after the run's own solve, into
// xcheck_; the run keeps its own x and stats (the other kernel overwrites only the work arrays and the state, read above)
void Pcg::crosscheck_fused(const FusedViews& V, const real* diag_inv, const real3* b, const real3* x, const PcgOptions& opt,
                           const PcgStats& st, float own_ms)
{
    PcgOptions other = opt;
    other.pipelined = !opt.pipelined;
    other.estimate_spectrum = false;
    const int n = V.n_rows;
    const int blocks = fused_blocks(V, other.pipelined);
    if (blocks == 0) {
        log().warn("pcg crosscheck: the {} kernel would not be co-resident at {} rows; this solve is not crosschecked",
                   other.pipelined ? "pipelined" : "classic", n);
        return;
    }
    reserve_fused(blocks, other.max_iters);
    xcheck_.resize(static_cast<std::size_t>(n));
    cudaEvent_t ev[2] = {nullptr, nullptr};
    CS_CUDA_CHECK(cudaEventCreate(&ev[0]));
    CS_CUDA_CHECK(cudaEventCreate(&ev[1]));
    CS_CUDA_CHECK(cudaEventRecord(ev[0], stream_));
    launch_fused(V, blocks, diag_inv, b, xcheck_.data(), other);
    CS_CUDA_CHECK(cudaEventRecord(ev[1], stream_));
    CS_CUDA_CHECK(cudaMemcpyAsync(h_state_, d_state_, sizeof(PcgDeviceState), cudaMemcpyDeviceToHost, stream_));
    CS_CUDA_CHECK(cudaStreamSynchronize(stream_));
    float other_ms = 0.0f;
    CS_CUDA_CHECK(cudaEventElapsedTime(&other_ms, ev[0], ev[1]));
    CS_CUDA_CHECK(cudaEventDestroy(ev[0]));
    CS_CUDA_CHECK(cudaEventDestroy(ev[1]));
    const int it_other = h_state_->iter;
    const double rel = relative_difference(xcheck_.data(), x, n);
    const int it_classic = opt.pipelined ? it_other : st.iterations;
    const int it_pipelined = opt.pipelined ? st.iterations : it_other;
    const double ms_classic = opt.pipelined ? other_ms : own_ms;
    const double ms_pipelined = opt.pipelined ? own_ms : other_ms;
    log().warn("pcg crosscheck: classic {} pipelined {} iterations, |dx|/|x| {:.3e} (n {}, the run's x the {} kernel's; classic "
               "{:.3f} ms, pipelined {:.3f} ms)",
               it_classic, it_pipelined, rel, n, opt.pipelined ? "pipelined" : "classic", ms_classic, ms_pipelined);
    CrosscheckTally& t = crosscheck_tally();
    std::lock_guard<std::mutex> lock(t.m);
    ++t.solves;
    if (it_classic == it_pipelined) ++t.equal;
    t.max_iter_diff = std::max(t.max_iter_diff, std::abs(it_classic - it_pipelined));
    if (std::isfinite(rel)) t.max_rel = std::max(t.max_rel, rel);
    else ++t.nonfinite;
    t.it_classic += it_classic;
    t.it_pipelined += it_pipelined;
    t.ms_classic += ms_classic;
    t.ms_pipelined += ms_pipelined;
}

bool Pcg::prepare_async(const LinearOperator& A, const PcgOptions& opt)
{
    async_ready_ = false;
    if (opt.factor != nullptr) return false;   // S7 phase 2 Task 7: the factor preconditioner never runs fused (prepare_factor_async)
    // Task 14's review M-3: the host-path diagnostics (CS_PCG_VERIFY's plain-loop check in Pcg::solve, CS_PCG_CROSSCHECK's second
    // kernel in solve_fused) cannot run inside the Newton step's graph; rather than being silently inert under the device
    // decisions, they send every Newton step to the host decisions (the caller's false branch: the same systems and bits, Task 14),
    // where they run, said once at warn
    static const bool host_checks = std::getenv("CS_PCG_VERIFY") != nullptr || crosscheck_on();
    if (host_checks) {
        static bool said = false;
        if (!said) {
            said = true;
            log().warn("CS_PCG_VERIFY or CS_PCG_CROSSCHECK is set: the Newton steps take the host decisions, where the PCG's checks run "
                       "(the device decisions' graph cannot run them)");
        }
        return false;
    }
    const int n = A.rows();
    if (!opt.use_fused || n <= 0 || n > opt.fused_max_rows || !A.fused_views(async_views_)) return false;   // solve_dispatch's tests
    const int blocks = fused_blocks(async_views_, opt.pipelined);   // S7 S3: the chosen kernel's co-residency
    if (blocks == 0) return false;
    if (n != n_) resize(n);
    reserve_fused(blocks, opt.max_iters);
    async_blocks_ = blocks;
    async_ready_ = true;
    return true;
}

void Pcg::solve_async(const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt)
{
    if (!async_ready_) throw std::logic_error("Pcg::solve_async without a successful prepare_async");
    launch_fused(async_views_, async_blocks_, diag_inv, b, x, opt);   // the kernel zeroes x itself (phase 0); opt.pipelined chooses it
}

}  // namespace cs
