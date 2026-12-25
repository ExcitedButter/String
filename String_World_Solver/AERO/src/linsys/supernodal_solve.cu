// src/linsys/supernodal_solve.cu - S7 phase 2 Task 9 (spec 7.2's (b2); P2-RA22): the supernodal layout from the nested dissection's tree
// and L's pattern (host), its device form, and the two triangular solves (one cooperative kernel each, grid barriers between the levels;
// or, the refused form, ordinary launches in the same order). Deterministic: every value is computed by one thread (or one warp's fixed
// butterfly) in a fixed order of operations, every sum in a fixed order, no atomics; the same bits whichever block or warp takes a node
// or an item and whichever form runs.
// As built (Task 9's Step 3, profiled on the plane: 255 nodes, 9 levels, the largest node 258 columns; the per-level launches timed by
// SupernodalDevice::debug_level_times; the record in doc/aero-s7-measurements.md section 3.1.4): the contract's one block a node, one
// barrier a level and a dense triangle tile by tile took a pair of solves 580 us, the upper levels' few large nodes doing their
// rectangles L[R_s, s] at one SM's double-precision rate (2 multiply-adds a clock on the RTX 4090) and their triangles as chains of
// dependent L2 round trips and multiply-adds. Three changes took it to about 250 us:
//  - a level with fewer than kSplitNodes nodes is split in two phases with a grid barrier between them: its rectangles' products are
//    spread over every block's warps as items (forward: 32 rows of R_s a warp, a lane a row, the node's columns in order; backward: 32
//    columns a warp, a lane a column, a chunk of kRowChunk rows of R_s in order, into a partial that the node's block sums in chunk
//    order); a level with more nodes keeps its rectangles in the node's block;
//  - the triangle by tiles of 32 columns, each tile by its inverse (k_sn_invert_tiles, once a factor at use_values: the swap) staged in
//    shared memory by asynchronous copies one tile ahead, a 32 x 32 product by one warp; the rows below the tile (above, backward)
//    updated from global memory by every thread, a row a thread;
//  - the long sums load eight terms at once into four accumulators (rect_row_dot, tri_row_dot, dot_contig).
#include "linsys/supernodal_solve.cuh"

#include "core/cuda_check.h"
#include "core/device_buffer.cuh"
#include "linsys/shell_factor.h"   // DissectionTree

#include <cooperative_groups.h>
#include <cuda_pipeline.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>

namespace cg = cooperative_groups;

namespace cs {

namespace {

constexpr int kThreads = 256;              // a block
constexpr int kWarps = kThreads / 32;
constexpr int kW = 32;                     // the diagonal tile's width (one warp solves a tile)
constexpr int kTile = kW * (kW + 1);       // a staged diagonal tile, column-major with the leading dimension kW + 1
constexpr int kSplitNodes = 64;            // a level with fewer nodes spreads its rectangles over every warp (a second phase)
constexpr int kRowChunk = 128;             // the backward's rectangle items: rows of R_s a partial

// The device layout as the kernels take it (by value)
struct SnView {
    const int* col0;
    const int* ncols;
    const long long* panel_off;
    const int* rows_ptr;
    const int* rows;
    const int* level_ptr;
    const int* level_nodes;
    const int* split;         // per level: 1 when its rectangles are a second phase of items
    const int* gptr;          // per scalar column: its gathered contributions [gptr[c], gptr[c + 1]) in the layout's order
    const int* gidx;          // their positions in upd
    double* upd;              // the nodes' updates u_s = L[R_s, s] y_s at rows_ptr[s] (forward)
    const int* fi_ptr;        // per level: the forward's rectangle items [fi_ptr[l], fi_ptr[l + 1]): (node, first row)
    const int* fi_node;
    const int* fi_r0;
    const int* bi_ptr;        // per level: the backward's items (node, first column, row chunk)
    const int* bi_node;
    const int* bi_j0;
    const int* bi_c;
    const long long* bp_off;  // per node: its partials' first value (row chunk c, column j at bp_off[s] + c n_s + j)
    double* bpart;
    const double* const* cell;   // the panels in use
    const double* tinv;          // the diagonal tiles' inverses (k_sn_invert_tiles, at use_values)
    const long long* tinv_off;   // per node: its first tile's inverse
    int n_max;                   // the largest node's columns (backward_node's x at R_s after the node's vector in shared memory)
    // (T9-M1, S7 phase 2 Task 11: the dead m_max removed; the shared memory is sized from m_max_unsplit on the host, smem_bwd)
};

__device__ __forceinline__ long long col_start(int j, int n, int m) { return (long long)j * (n + m) - (long long)j * (j - 1) / 2; }

struct NodeRef {
    int c, n, m, rp;
    const double* P;
};

// A long sum's terms read the panel from L2: each dependent batch of loads costs a round trip, and its multiply-adds a double-precision
// latency (the profile of Task 9's Step 3). So the sums below load eight terms at once and run four accumulators over the terms' indices
// modulo 4 (the tail's terms into the first), added as (a0 + a1) + (a2 + a3): a fixed order, the same bits every run.
// Row r of node nd's rectangle times v: sum_j L(R_r, j) v_j (column j's rectangle at col_start(j) + n - j, the next column's
// n + m - j - 1 values further)
__device__ __forceinline__ double rect_row_dot(const NodeRef& nd, int r, const double* v) {
    const int n = nd.n, m = nd.m;
    const double* P = nd.P + r;
    double a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
    long long c = n;
    int j = 0;
    for (; j + 7 < n; j += 8) {
        long long o[8];
        o[0] = c;
#pragma unroll
        for (int t = 1; t < 8; ++t) o[t] = o[t - 1] + (n + m - (j + t - 1)) - 1;
        double p[8], q[8];
#pragma unroll
        for (int t = 0; t < 8; ++t) p[t] = P[o[t]], q[t] = v[j + t];
        a0 = fma(p[0], q[0], a0), a1 = fma(p[1], q[1], a1), a2 = fma(p[2], q[2], a2), a3 = fma(p[3], q[3], a3);
        a0 = fma(p[4], q[4], a0), a1 = fma(p[5], q[5], a1), a2 = fma(p[6], q[6], a2), a3 = fma(p[7], q[7], a3);
        c = o[7] + (n + m - (j + 7)) - 1;
    }
    for (; j < n; ++j) {
        a0 = fma(P[c], v[j], a0);
        c += (n + m - j) - 1;
    }
    return (a0 + a1) + (a2 + a3);
}
// sum_{k < len} a[k] b[k] (a contiguous in global memory, b in shared)
__device__ __forceinline__ double dot_contig(const double* a, const double* b, int len) {
    double a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
    int k = 0;
    for (; k + 7 < len; k += 8) {
        double p[8];
#pragma unroll
        for (int t = 0; t < 8; ++t) p[t] = a[k + t];
        a0 = fma(p[0], b[k], a0), a1 = fma(p[1], b[k + 1], a1), a2 = fma(p[2], b[k + 2], a2), a3 = fma(p[3], b[k + 3], a3);
        a0 = fma(p[4], b[k + 4], a0), a1 = fma(p[5], b[k + 5], a1), a2 = fma(p[6], b[k + 6], a2), a3 = fma(p[7], b[k + 7], a3);
    }
    for (; k < len; ++k) a0 = fma(a[k], b[k], a0);
    return (a0 + a1) + (a2 + a3);
}
// sum_{jj < w} L(i, j0 + jj) v[jj], row i below the tile [j0, j0 + w) of node nd's triangle (entry (i, j) at col_start(j) + i - j, the
// next column's n + m - j - 1 values further)
__device__ __forceinline__ double tri_row_dot(const NodeRef& nd, int i, int j0, int w, const double* v) {
    const int n = nd.n, m = nd.m;
    double a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
    const double* p0 = nd.P + col_start(j0, n, m) + (i - j0);
    int jj = 0;
    for (; jj + 7 < w; jj += 8) {
        const double* o[8];
        o[0] = p0;
#pragma unroll
        for (int t = 1; t < 8; ++t) o[t] = o[t - 1] + (n + m - (j0 + jj + t - 1)) - 1;
        double p[8];
#pragma unroll
        for (int t = 0; t < 8; ++t) p[t] = *o[t];
        a0 = fma(p[0], v[jj], a0), a1 = fma(p[1], v[jj + 1], a1), a2 = fma(p[2], v[jj + 2], a2), a3 = fma(p[3], v[jj + 3], a3);
        a0 = fma(p[4], v[jj + 4], a0), a1 = fma(p[5], v[jj + 5], a1), a2 = fma(p[6], v[jj + 6], a2), a3 = fma(p[7], v[jj + 7], a3);
        p0 = o[7] + (n + m - (j0 + jj + 7)) - 1;
    }
    for (; jj < w; ++jj) {
        a0 = fma(*p0, v[jj], a0);
        p0 += (n + m - (j0 + jj)) - 1;
    }
    return (a0 + a1) + (a2 + a3);
}


__device__ __forceinline__ NodeRef node_ref(const SnView& v, const double* V, int s) {
    NodeRef nd;
    nd.c = v.col0[s];
    nd.n = v.ncols[s];
    nd.rp = v.rows_ptr[s];
    nd.m = v.rows_ptr[s + 1] - nd.rp;
    nd.P = V + v.panel_off[s];
    return nd;
}

// The diagonal tiles' inverses (Task 9's Step 3: the tile's 32-step chain of shuffles and double-precision multiply-adds was the upper
// levels' critical path): computed once a factor by k_sn_invert_tiles when SupernodalDevice::use_values names its panels (the swap,
// on the solves' stream), each tile's inverse X = L_tile^-1 by forward substitution in a fixed order, column-major with the leading
// dimension kW, zero outside the tile's lower triangle; a solve then takes a tile by a 32 x 32 product. One warp a tile.
__global__ void __launch_bounds__(kW) k_sn_invert_tiles(SnView v, const double* V, double* tinv, const int* tile_node, const int* tile_t) {
    __shared__ double Lt[kW][kW + 1];   // Lt[col][row] = L(j0 + row, j0 + col)
    __shared__ double X[kW][kW + 1];    // X[col][row] = X(row, col): lane col's column
    __shared__ double rinv[kW];
    const int s = tile_node[blockIdx.x], t = tile_t[blockIdx.x], lane = int(threadIdx.x);
    const NodeRef nd = node_ref(v, V, s);
    const int j0 = t * kW, w = min(kW, nd.n - j0);
    for (int col = 0; col < kW; ++col)
        Lt[col][lane] = (col < w && lane >= col && lane < w) ? nd.P[col_start(j0 + col, nd.n, nd.m) + (lane - col)] : 0.0;
    __syncwarp();
    rinv[lane] = lane < w ? 1.0 / Lt[lane][lane] : 0.0;
    __syncwarp();
    const int c = lane;   // X(i, c) = -(sum_{k = c}^{i - 1} L(i, k) X(k, c)) / L(i, i), X(c, c) = 1 / L(c, c)
    for (int i = 0; i < kW; ++i) {
        double val = 0.0;
        if (c < w && i < w && i >= c) {
            if (i == c) {
                val = rinv[i];
            } else {
                double sum = 0.0;
                for (int k = c; k < i; ++k) sum = fma(Lt[k][i], X[c][k], sum);
                val = -sum * rinv[i];
            }
        }
        X[c][i] = val;
    }
    __syncwarp();
    double* out = tinv + v.tinv_off[s] + (long long)t * kW * kW;
    for (int col = 0; col < kW; ++col) out[col * kW + lane] = X[col][lane];
}

// tile t's inverse (global, column-major, ld kW) into sd (shared, ld kW + 1) by asynchronous copies, committed as one group
__device__ __forceinline__ void prefetch_tile(const double* T, double* sd) {
    for (int e = threadIdx.x; e < kW * kW; e += kThreads) __pipeline_memcpy_async(sd + (e / kW) * (kW + 1) + (e % kW), T + e, sizeof(double));
    __pipeline_commit();
}

// Forward, phase A, node s: y_s = L_ss^-1 (b_s - the descendants' updates on s's columns, in the layout's order), tile by tile (the
// tile's inverse times its right-hand side, then the rows below it); with rect, also u_s = L[R_s, s] y_s (a level not split)
__device__ void forward_node(const SnView& v, const double* V, int s, const double* __restrict__ b, double* y, double* sm, bool rect) {
    const NodeRef nd = node_ref(v, V, s);
    const int n = nd.n, m = nd.m, tid = threadIdx.x, nt = (n + kW - 1) / kW;
    double* sdb[2] = {sm, sm + kTile};    // the tiles' inverses, double-buffered
    double* sy = sm + 2 * kTile;          // the right-hand side, then the solution
    const double* T = v.tinv + v.tinv_off[s];
    prefetch_tile(T, sdb[0]);
    for (int j = tid; j < n; j += kThreads) {
        const int col = nd.c + j;
        double acc = b[col];
        const int q1 = v.gptr[col + 1];
        int q = v.gptr[col];
        for (; q + 3 < q1; q += 4) {   // four loads at once; the subtractions in the layout's order
            const int g0 = v.gidx[q], g1 = v.gidx[q + 1], g2 = v.gidx[q + 2], g3 = v.gidx[q + 3];
            const double u0 = v.upd[g0], u1 = v.upd[g1], u2 = v.upd[g2], u3 = v.upd[g3];
            acc -= u0, acc -= u1, acc -= u2, acc -= u3;
        }
        for (; q < q1; ++q) acc -= v.upd[v.gidx[q]];
        sy[j] = acc;
    }
    for (int t = 0; t < nt; ++t) {
        const int j0 = t * kW, w = min(kW, n - j0);
        const double* sd = sdb[t & 1];
        __pipeline_wait_prior(0);
        __syncthreads();   // tile t's inverse in shared memory; sy's right-hand side complete (the gather, the previous tile's rows)
        if (t + 1 < nt) prefetch_tile(T + (long long)(t + 1) * kW * kW, sdb[(t + 1) & 1]);
        if (tid < 32) {   // warp 0: y_l = sum_{k <= l} X(l, k) r_k, k ascending in four accumulators
            const int l = tid;
            double a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
#pragma unroll
            for (int k = 0; k < kW; k += 4) {
                if (k < w && k <= l) a0 = fma(sd[k * (kW + 1) + l], sy[j0 + k], a0);
                if (k + 1 < w && k + 1 <= l) a1 = fma(sd[(k + 1) * (kW + 1) + l], sy[j0 + k + 1], a1);
                if (k + 2 < w && k + 2 <= l) a2 = fma(sd[(k + 2) * (kW + 1) + l], sy[j0 + k + 2], a2);
                if (k + 3 < w && k + 3 <= l) a3 = fma(sd[(k + 3) * (kW + 1) + l], sy[j0 + k + 3], a3);
            }
            const double yl = (a0 + a1) + (a2 + a3);
            __syncwarp();   // every lane has read the tile's right-hand side
            if (l < w) sy[j0 + l] = yl;
        }
        __syncthreads();
        for (int i = j0 + w + tid; i < n; i += kThreads) sy[i] -= tri_row_dot(nd, i, j0, w, sy + j0);   // the rows below the tile
    }
    __syncthreads();
    for (int j = tid; j < n; j += kThreads) y[nd.c + j] = sy[j];
    if (rect)
        for (int r = tid; r < m; r += kThreads) v.upd[nd.rp + r] = rect_row_dot(nd, r, sy);   // the rectangle (forward_item's expression)
    __syncthreads();   // the shared memory is the block's next node's
}

// Forward, phase B, one item a warp: the rows r0 .. r0 + 31 of node s's update, a lane a row (forward_node's rectangle expression:
// the same bits)
__device__ __forceinline__ void forward_item(const SnView& v, const double* V, int s, int r0, const double* y) {
    const NodeRef nd = node_ref(v, V, s);
    const int r = r0 + (threadIdx.x & 31);
    if (r >= nd.m) return;
    v.upd[nd.rp + r] = rect_row_dot(nd, r, y + nd.c);
}

// Backward, phase B', one item a warp: columns j0 .. j0 + 31 of node s, a lane a column: the partial over R_s's rows of chunk c,
// sum_r L(R_r, j) x_{R_r} (x at the chunk's rows staged in the warp's shared memory)
__device__ __forceinline__ void backward_item(const SnView& v, const double* V, int s, int j0, int c, const double* x, double* wsx) {
    const NodeRef nd = node_ref(v, V, s);
    const int lane = threadIdx.x & 31, j = j0 + lane, n = nd.n, m = nd.m;
    const int r0 = c * kRowChunk, r1 = min(m, r0 + kRowChunk);
    __syncwarp();   // the warp's previous item has read wsx
    for (int k = lane; k < r1 - r0; k += 32) wsx[k] = x[v.rows[nd.rp + r0 + k]];
    __syncwarp();
    if (j >= n) return;
    v.bpart[v.bp_off[s] + (long long)c * n + j] = dot_contig(nd.P + col_start(j, n, m) + (n - j) + r0, wsx, r1 - r0);
}

// Backward, phase A', node s: x_s = L_ss^-T (y_s - L[R_s, s]^T x_{R_s}); split: the rectangle's term the sum of the partials in chunk
// order; else computed here (a warp a column, its lanes over R_s, a fixed butterfly); the tiles from the last (the transpose of the
// tile's inverse times its right-hand side, then the rows above it)
__device__ void backward_node(const SnView& v, const double* V, int s, const double* __restrict__ yv, double* x, double* sm, bool split) {
    const NodeRef nd = node_ref(v, V, s);
    const int n = nd.n, m = nd.m, tid = threadIdx.x, lane = tid & 31, nt = (n + kW - 1) / kW;
    double* sdb[2] = {sm, sm + kTile};
    double* st = sm + 2 * kTile;          // the right-hand side, then the solution
    double* sx = st + v.n_max;            // x at R_s (a level not split)
    const double* T = v.tinv + v.tinv_off[s];
    prefetch_tile(T + (long long)(nt - 1) * kW * kW, sdb[0]);
    if (split) {
        const int chunks = (m + kRowChunk - 1) / kRowChunk;
        const double* part = v.bpart + v.bp_off[s];
        for (int j = tid; j < n; j += kThreads) {
            double acc = 0.0;
            for (int c = 0; c < chunks; ++c) acc += part[(long long)c * n + j];
            st[j] = yv[nd.c + j] - acc;
        }
    } else if (m == 0) {   // no rectangle (a root)
        for (int j = tid; j < n; j += kThreads) st[j] = yv[nd.c + j];
    } else {
        for (int r = tid; r < m; r += kThreads) sx[r] = x[v.rows[nd.rp + r]];
        __syncthreads();
        for (int j = tid >> 5; j < n; j += kWarps) {
            const double* colr = nd.P + col_start(j, n, m) + (n - j);
            double acc = 0.0;
            for (int r = lane; r < m; r += 32) acc = fma(colr[r], sx[r], acc);
            for (int o = 16; o > 0; o >>= 1) acc += __shfl_xor_sync(0xffffffffu, acc, o);
            if (lane == 0) st[j] = yv[nd.c + j] - acc;
        }
    }
    for (int t = nt - 1; t >= 0; --t) {   // the tiles from the last
        const int j0 = t * kW, w = min(kW, n - j0), buf = (nt - 1 - t) & 1;
        const double* sd = sdb[buf];
        __pipeline_wait_prior(0);
        __syncthreads();   // tile t's inverse in shared memory; st complete (the rectangle's term, the previous tile's rows)
        if (t > 0) prefetch_tile(T + (long long)(t - 1) * kW * kW, sdb[buf ^ 1]);
        if (tid < 32) {   // warp 0: x_l = sum_{k >= l} X(k, l) t_k, k ascending in four accumulators
            const int l = tid;
            double a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
#pragma unroll
            for (int k = 0; k < kW; k += 4) {
                if (k < w && k >= l) a0 = fma(sd[l * (kW + 1) + k], st[j0 + k], a0);
                if (k + 1 < w && k + 1 >= l) a1 = fma(sd[l * (kW + 1) + k + 1], st[j0 + k + 1], a1);
                if (k + 2 < w && k + 2 >= l) a2 = fma(sd[l * (kW + 1) + k + 2], st[j0 + k + 2], a2);
                if (k + 3 < w && k + 3 >= l) a3 = fma(sd[l * (kW + 1) + k + 3], st[j0 + k + 3], a3);
            }
            const double xl = (a0 + a1) + (a2 + a3);
            __syncwarp();
            if (l < w) st[j0 + l] = xl;
        }
        __syncthreads();
        for (int i = tid; i < j0; i += kThreads)   // the rows above the tile: L(j0 + jj, i) x_{j0 + jj} (column i's entries, contiguous)
            st[i] -= dot_contig(nd.P + col_start(i, n, m) + (j0 - i), st + j0, w);
    }
    __syncthreads();
    for (int j = tid; j < n; j += kThreads) x[nd.c + j] = st[j];
    __syncthreads();
}


__device__ __forceinline__ void level_barrier(bool coop) {
    if (coop) cg::this_grid().sync();
}

// The forward over levels [lev0, lev1); phase: 0 both (the cooperative kernel: a grid barrier after each phase but the last), 1 phase A
// only, 2 phase B only (the per-level form's launches)
template <bool kCoop>
__global__ void __launch_bounds__(kThreads, 2) k_sn_forward(SnView v, const double* __restrict__ b, double* y, int lev0, int lev1, int phase) {
    extern __shared__ double sm[];
    const double* V = *v.cell;
    const int warp = int(threadIdx.x) >> 5, nwarps = int(gridDim.x) * kWarps;
    const int gw = warp * int(gridDim.x) + int(blockIdx.x);   // consecutive items on consecutive blocks
    for (int lev = lev0; lev < lev1; ++lev) {
        const bool split = v.split[lev] != 0;
        if (phase != 2) {
            const int k1 = v.level_ptr[lev + 1];
            for (int k = v.level_ptr[lev] + int(blockIdx.x); k < k1; k += int(gridDim.x)) forward_node(v, V, v.level_nodes[k], b, y, sm, !split);
            if (kCoop && split) level_barrier(true);   // y_s complete before the items read it
        }
        if (split && phase != 1) {
            const int i1 = v.fi_ptr[lev + 1];
            for (int i = v.fi_ptr[lev] + gw; i < i1; i += nwarps) forward_item(v, V, v.fi_node[i], v.fi_r0[i], y);
        }
        if (kCoop && lev + 1 < lev1) level_barrier(true);   // the level's updates complete before the next level gathers them
    }
}

template <bool kCoop>
__global__ void __launch_bounds__(kThreads, 2) k_sn_backward(SnView v, const double* __restrict__ yv, double* x, int lev0, int lev1, int phase) {
    extern __shared__ double sm[];
    const double* V = *v.cell;
    const int warp = int(threadIdx.x) >> 5, nwarps = int(gridDim.x) * kWarps;
    const int gw = warp * int(gridDim.x) + int(blockIdx.x);
    for (int lev = lev1 - 1; lev >= lev0; --lev) {
        const bool split = v.split[lev] != 0;
        if (split && phase != 1) {
            const int i1 = v.bi_ptr[lev + 1];
            for (int i = v.bi_ptr[lev] + gw; i < i1; i += nwarps) backward_item(v, V, v.bi_node[i], v.bi_j0[i], v.bi_c[i], x, sm + warp * kRowChunk);
            if (kCoop) level_barrier(true);   // the partials complete before the nodes sum them
        }
        if (phase != 2) {
            const int k1 = v.level_ptr[lev + 1];
            for (int k = v.level_ptr[lev] + int(blockIdx.x); k < k1; k += int(gridDim.x)) backward_node(v, V, v.level_nodes[k], yv, x, sm, split);
        }
        if (kCoop && lev > lev0) level_barrier(true);   // the level's solved values complete before the level below reads them
    }
}

__global__ void k_sn_set_cell(const double** cell, const double* values) { *cell = values; }

std::string grouped(long long v) {
    std::string d = std::to_string(v < 0 ? -v : v), s;
    for (size_t i = 0; i < d.size(); ++i) {
        if (i && (d.size() - i) % 3 == 0) s += ',';
        s += d[i];
    }
    return v < 0 ? "-" + s : s;
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------------------
SupernodalLayout build_supernodal_layout(const DissectionTree& tree, const std::vector<int>& lp, const std::vector<int>& li) {
    const auto bad = [](const std::string& what) { throw std::logic_error("build_supernodal_layout: " + what); };
    const int nn = int(tree.first.size());
    if (int(tree.count.size()) != nn || int(tree.parent.size()) != nn) bad("the tree's arrays disagree");
    if (lp.empty()) bad("no column pointer");
    const int N = int(lp.size()) - 1;
    if ((long long)li.size() != (long long)lp[size_t(N)]) bad("the row indices disagree with the column pointer");
    SupernodalLayout L;
    L.n_nodes = nn;
    L.col0.resize(size_t(nn));
    L.ncols.resize(size_t(nn));
    L.parent = tree.parent;
    int next = 0;
    std::vector<int> owner(static_cast<size_t>(N), -1), lo(static_cast<size_t>(nn));
    for (int s = 0; s < nn; ++s) {
        if (tree.count[size_t(s)] <= 0) bad("node " + std::to_string(s) + " has no vertex");
        L.col0[size_t(s)] = 3 * tree.first[size_t(s)];
        L.ncols[size_t(s)] = 3 * tree.count[size_t(s)];
        if (L.col0[size_t(s)] != next) bad("node " + std::to_string(s) + "'s columns are not the next in the tree's order");
        next += L.ncols[size_t(s)];
        if (next > N) bad("the tree covers more columns than L has");
        for (int k = L.col0[size_t(s)]; k < next; ++k) owner[size_t(k)] = s;
        const int p = tree.parent[size_t(s)];
        if (p != -1 && (p <= s || p >= nn)) bad("node " + std::to_string(s) + "'s parent is not after it (postorder)");
        lo[size_t(s)] = s;
    }
    if (next != N) bad("the tree covers " + std::to_string(next) + " of L's " + std::to_string(N) + " columns");
    for (int s = 0; s < nn; ++s)   // lo[a]: the first node of a's subtree (postorder: the subtree is [lo[a], a])
        if (tree.parent[size_t(s)] >= 0) lo[size_t(tree.parent[size_t(s)])] = std::min(lo[size_t(tree.parent[size_t(s)])], lo[size_t(s)]);
    // R_s: the rows below the node's columns, ascending; each in an ancestor's columns
    L.rows_ptr.assign(size_t(nn) + 1, 0);
    std::vector<int> stamp(size_t(N), -1);
    std::vector<int> rs;
    for (int s = 0; s < nn; ++s) {
        const int c = L.col0[size_t(s)], e = c + L.ncols[size_t(s)];
        rs.clear();
        for (int k = c; k < e; ++k) {
            if (lp[size_t(k) + 1] <= lp[size_t(k)] || li[size_t(lp[size_t(k)])] != k) bad("column " + std::to_string(k) + " does not start at its diagonal");
            for (int q = lp[size_t(k)]; q < lp[size_t(k) + 1]; ++q) {
                const int i = li[size_t(q)];
                if (i < k || i >= N || (q > lp[size_t(k)] && i <= li[size_t(q) - 1])) bad("column " + std::to_string(k) + "'s rows are not ascending below it");
                if (i < e || stamp[size_t(i)] == s) continue;
                const int a = owner[size_t(i)];
                if (!(a > s && lo[size_t(a)] <= s)) bad("row " + std::to_string(i) + " of node " + std::to_string(s) + " is not in an ancestor's columns");
                stamp[size_t(i)] = s;
                rs.push_back(i);
            }
        }
        std::sort(rs.begin(), rs.end());
        L.rows.insert(L.rows.end(), rs.begin(), rs.end());
        L.rows_ptr[size_t(s) + 1] = int(L.rows.size());
    }
    // the levels: a leaf 0, a node one above its highest child (postorder: the children first)
    L.level.assign(size_t(nn), 0);
    for (int s = 0; s < nn; ++s) {
        const int p = tree.parent[size_t(s)];
        if (p >= 0) L.level[size_t(p)] = std::max(L.level[size_t(p)], L.level[size_t(s)] + 1);
    }
    L.n_levels = nn ? 1 + *std::max_element(L.level.begin(), L.level.end()) : 0;
    L.level_ptr.assign(size_t(L.n_levels) + 1, 0);
    for (int s = 0; s < nn; ++s) ++L.level_ptr[size_t(L.level[size_t(s)]) + 1];
    for (int l = 0; l < L.n_levels; ++l) L.level_ptr[size_t(l) + 1] += L.level_ptr[size_t(l)];
    L.level_nodes.assign(size_t(nn), 0);
    {
        std::vector<int> at(L.level_ptr.begin(), L.level_ptr.end() - 1);
        for (int s = 0; s < nn; ++s) L.level_nodes[size_t(at[size_t(L.level[size_t(s)])]++)] = s;   // ascending within a level
    }
    // the panels
    L.panel_off.assign(size_t(nn), 0);
    long long off = 0;
    for (int s = 0; s < nn; ++s) {
        const long long n = L.ncols[size_t(s)], m = L.rows_ptr[size_t(s) + 1] - L.rows_ptr[size_t(s)];
        L.panel_off[size_t(s)] = off;
        off += n * (n + 1) / 2 + n * m;
    }
    L.panel_values = off;
    // the scatter: L's entry q (column k, row i) to its panel position
    L.scatter.assign(size_t(lp[size_t(N)]), -1);
    for (int k = 0; k < N; ++k) {
        const int s = owner[size_t(k)], c = L.col0[size_t(s)], n = L.ncols[size_t(s)], j = k - c;
        const int r0 = L.rows_ptr[size_t(s)], r1 = L.rows_ptr[size_t(s) + 1], m = r1 - r0;
        const long long base = L.panel_off[size_t(s)] + sn_column_start(j, n, m);
        for (int q = lp[size_t(k)]; q < lp[size_t(k) + 1]; ++q) {
            const int i = li[size_t(q)];
            if (i < c + n) {
                L.scatter[size_t(q)] = base + (i - c - j);
            } else {
                const int* it = std::lower_bound(L.rows.data() + r0, L.rows.data() + r1, i);
                if (it == L.rows.data() + r1 || *it != i) bad("a row missing from R_s");
                L.scatter[size_t(q)] = base + (n - j) + int(it - (L.rows.data() + r0));
            }
        }
    }
    // the gathers: for each descendant d in postorder, R_d's rows by owner, in runs of consecutive columns
    std::vector<std::vector<int>> g(static_cast<size_t>(nn));   // per owner: (d, rpos, count, col) quadruples
    for (int d = 0; d < nn; ++d) {
        const int r0 = L.rows_ptr[size_t(d)], r1 = L.rows_ptr[size_t(d) + 1];
        int r = r0;
        while (r < r1) {
            const int a = owner[size_t(L.rows[size_t(r)])];
            int e = r + 1;
            while (e < r1 && owner[size_t(L.rows[size_t(e)])] == a && L.rows[size_t(e)] == L.rows[size_t(e) - 1] + 1) ++e;
            std::vector<int>& ga = g[size_t(a)];
            ga.push_back(d);
            ga.push_back(r - r0);
            ga.push_back(e - r);
            ga.push_back(L.rows[size_t(r)] - L.col0[size_t(a)]);
            r = e;
        }
    }
    L.gather_ptr.assign(size_t(nn) + 1, 0);
    for (int a = 0; a < nn; ++a) {
        const std::vector<int>& ga = g[size_t(a)];
        for (size_t t = 0; t < ga.size(); t += 4) {
            L.gather_d.push_back(ga[t]);
            L.gather_rpos.push_back(ga[t + 1]);
            L.gather_count.push_back(ga[t + 2]);
            L.gather_col.push_back(ga[t + 3]);
        }
        L.gather_ptr[size_t(a) + 1] = int(L.gather_d.size());
    }
    return L;
}

std::string supernodal_text(const SupernodalLayout& lay, long long nnz_l) {
    int widest = 0, max_n = 0, max_m = 0;
    for (int l = 0; l < lay.n_levels; ++l) widest = std::max(widest, lay.level_ptr[size_t(l) + 1] - lay.level_ptr[size_t(l)]);
    for (int s = 0; s < lay.n_nodes; ++s) {
        max_n = std::max(max_n, lay.ncols[size_t(s)]);
        max_m = std::max(max_m, lay.rows_ptr[size_t(s) + 1] - lay.rows_ptr[size_t(s)]);
    }
    char b[320];
    std::snprintf(b, sizeof b, "supernodal (b2): %d nodes, %d levels (the widest %d nodes), the largest node %d columns, the most rows "
                  "|R_s| %d; panels %s values for nnz(L) %s (padding %.3f)", lay.n_nodes, lay.n_levels, widest, max_n, max_m,
                  grouped(lay.panel_values).c_str(), grouped(nnz_l).c_str(), nnz_l > 0 ? double(lay.panel_values) / double(nnz_l) : 0.0);
    return b;
}

void scatter_panels(const SupernodalLayout& lay, const double* l_values, double* panels) {
    const long long* sc = lay.scatter.data();
    const size_t nnz = lay.scatter.size();
    for (size_t q = 0; q < nnz; ++q) panels[sc[q]] = l_values[q];
}

// ---------------------------------------------------------------------------------------------------------------------------------
struct SupernodalDevice::Impl {
    int N = 0, n_nodes = 0, n_levels = 0;
    long long panel_values = 0;
    Form form = Form::Cooperative;
    int grid = 0, co_resident = 0;
    std::size_t smem_fwd = 0, smem_bwd = 0;
    std::vector<int> width, split, f_items, b_items;   // per level: its node count, split, its items (the per-level form's grids)
    DeviceArray<int> col0, ncols, rows_ptr, rows, level_ptr, level_nodes, split_d, gptr, gidx;
    DeviceArray<int> fi_ptr, fi_node, fi_r0, bi_ptr, bi_node, bi_j0, bi_c;
    DeviceArray<long long> panel_off, bp_off, tinv_off;
    DeviceArray<int> tile_node, tile_t;
    int n_tiles = 0;
    DeviceArray<double> upd, bpart, tinv, values[2];
    DeviceArray<const double*> cell;
    int in_use = 0;
    SnView view{};
};

namespace {
std::atomic<int> g_debug_fail_next{0};   // T9-M3's test hook (SupernodalDevice::debug_fail_next): 0 none, 1 SupernodalUnsupported, 2 cuda_error
}  // namespace

void SupernodalDevice::debug_fail_next(int kind) {
    if (kind < 0 || kind > 2) throw std::invalid_argument("SupernodalDevice::debug_fail_next: kind 0, 1 or 2");
    g_debug_fail_next.store(kind);
}

SupernodalDevice::SupernodalDevice(const SupernodalLayout& lay, Form form) : impl_(std::make_unique<Impl>()) {
    if (const int kind = g_debug_fail_next.exchange(0)) {   // T9-M3's test hook: the next construction refused, before any allocation
        if (kind == 1) throw SupernodalUnsupported("SupernodalDevice: refused by the test hook (debug_fail_next(1))");
        CS_CUDA_CHECK(cudaErrorMemoryAllocation);   // kind 2: a CUDA failure of the construction (a cuda_error), by the test hook
    }
    Impl& I = *impl_;
    I.form = form;
    I.n_nodes = lay.n_nodes;
    I.n_levels = lay.n_levels;
    I.panel_values = lay.panel_values;
    I.N = lay.n_nodes ? lay.col0.back() + lay.ncols.back() : 0;
    const auto rows_of = [&](int s) { return lay.rows_ptr[size_t(s) + 1] - lay.rows_ptr[size_t(s)]; };
    // the levels' split (a property of the layout alone: the same bits on every device and in both forms) and the items
    I.width.assign(size_t(lay.n_levels), 0);
    I.split.assign(size_t(lay.n_levels), 0);
    int widest = 0, n_max = 0, m_max_unsplit = 0;
    std::vector<int> fi_ptr(size_t(lay.n_levels) + 1, 0), fi_node, fi_r0, bi_ptr(size_t(lay.n_levels) + 1, 0), bi_node, bi_j0, bi_c;
    std::vector<long long> bp_off(size_t(std::max(lay.n_nodes, 1)), 0);
    long long bp_total = 0;
    for (int l = 0; l < lay.n_levels; ++l) {
        const int k0 = lay.level_ptr[size_t(l)], k1 = lay.level_ptr[size_t(l) + 1];
        I.width[size_t(l)] = k1 - k0;
        widest = std::max(widest, k1 - k0);
        bool rect = false;
        for (int k = k0; k < k1; ++k) rect = rect || rows_of(lay.level_nodes[size_t(k)]) > 0;
        I.split[size_t(l)] = (k1 - k0 < kSplitNodes && rect) ? 1 : 0;
        for (int k = k0; k < k1; ++k) {
            const int s = lay.level_nodes[size_t(k)], n = lay.ncols[size_t(s)], m = rows_of(s);
            n_max = std::max(n_max, n);
            if (!I.split[size_t(l)]) {
                m_max_unsplit = std::max(m_max_unsplit, m);
                continue;
            }
            for (int r0 = 0; r0 < m; r0 += 32) fi_node.push_back(s), fi_r0.push_back(r0);
            const int chunks = (m + kRowChunk - 1) / kRowChunk;
            bp_off[size_t(s)] = bp_total;
            bp_total += (long long)chunks * n;
            for (int c = 0; c < chunks; ++c)
                for (int j0 = 0; j0 < n; j0 += 32) bi_node.push_back(s), bi_j0.push_back(j0), bi_c.push_back(c);
        }
        fi_ptr[size_t(l) + 1] = int(fi_node.size());
        bi_ptr[size_t(l) + 1] = int(bi_node.size());
    }
    I.f_items.assign(size_t(lay.n_levels), 0);
    I.b_items.assign(size_t(lay.n_levels), 0);
    for (int l = 0; l < lay.n_levels; ++l) {
        I.f_items[size_t(l)] = fi_ptr[size_t(l) + 1] - fi_ptr[size_t(l)];
        I.b_items[size_t(l)] = bi_ptr[size_t(l) + 1] - bi_ptr[size_t(l)];
    }
    // per scalar column: the positions in upd of its contributions, in the layout's order (the gathers' order: d ascending)
    std::vector<int> gptr(size_t(I.N) + 1, 0), gidx;
    for (int a = 0; a < lay.n_nodes; ++a)
        for (int g = lay.gather_ptr[size_t(a)]; g < lay.gather_ptr[size_t(a) + 1]; ++g)
            for (int t = 0; t < lay.gather_count[size_t(g)]; ++t) ++gptr[size_t(lay.col0[size_t(a)] + lay.gather_col[size_t(g)] + t) + 1];
    for (int c = 0; c < I.N; ++c) gptr[size_t(c) + 1] += gptr[size_t(c)];
    gidx.assign(size_t(gptr[size_t(I.N)]), 0);
    {
        std::vector<int> at(gptr.begin(), gptr.end() - 1);
        for (int a = 0; a < lay.n_nodes; ++a)
            for (int g = lay.gather_ptr[size_t(a)]; g < lay.gather_ptr[size_t(a) + 1]; ++g) {
                const int d = lay.gather_d[size_t(g)];
                for (int t = 0; t < lay.gather_count[size_t(g)]; ++t)
                    gidx[size_t(at[size_t(lay.col0[size_t(a)] + lay.gather_col[size_t(g)] + t)]++)] =
                        lay.rows_ptr[size_t(d)] + lay.gather_rpos[size_t(g)] + t;
            }
    }
    const auto up = [](auto& dst, const auto& src) {
        if (src.empty()) dst.resize(1);
        else dst.upload(src);
    };
    up(I.col0, lay.col0);
    up(I.ncols, lay.ncols);
    up(I.rows_ptr, lay.rows_ptr);
    up(I.rows, lay.rows);
    up(I.level_ptr, lay.level_ptr);
    up(I.level_nodes, lay.level_nodes);
    up(I.split_d, I.split);
    up(I.gptr, gptr);
    up(I.gidx, gidx);
    up(I.panel_off, lay.panel_off);
    up(I.fi_ptr, fi_ptr);
    up(I.fi_node, fi_node);
    up(I.fi_r0, fi_r0);
    up(I.bi_ptr, bi_ptr);
    up(I.bi_node, bi_node);
    up(I.bi_j0, bi_j0);
    up(I.bi_c, bi_c);
    up(I.bp_off, bp_off);
    {   // the diagonal tiles: a node's ceil(n_s / kW), each kW x kW doubles of inverse
        std::vector<long long> toff(size_t(std::max(lay.n_nodes, 1)), 0);
        std::vector<int> tnode, tt;
        long long total = 0;
        for (int s = 0; s < lay.n_nodes; ++s) {
            const int nt = (lay.ncols[size_t(s)] + kW - 1) / kW;
            toff[size_t(s)] = total;
            total += (long long)nt * kW * kW;
            for (int t = 0; t < nt; ++t) tnode.push_back(s), tt.push_back(t);
        }
        I.n_tiles = int(tnode.size());
        up(I.tinv_off, toff);
        up(I.tile_node, tnode);
        up(I.tile_t, tt);
        I.tinv.resize(size_t(std::max<long long>(total, 1)));
        I.tinv.zero();
    }
    I.upd.resize(size_t(std::max(lay.rows_ptr.empty() ? 0 : lay.rows_ptr.back(), 1)));
    I.upd.zero();
    I.bpart.resize(size_t(std::max<long long>(bp_total, 1)));
    I.bpart.zero();
    for (int b = 0; b < 2; ++b) {
        I.values[b].resize(size_t(std::max<long long>(lay.panel_values, 1)));
        I.values[b].zero();
    }
    I.cell.resize(1);
    const double* first = I.values[0].data();
    CS_CUDA_CHECK(cudaMemcpy(I.cell.data(), &first, sizeof first, cudaMemcpyHostToDevice));
    // the shared memory a block: two tiles' inverses (double-buffered), the node's vector; backward also x at R_s (the levels not split),
    // and at least the items' staging (kRowChunk values a warp)
    I.smem_fwd = sizeof(double) * std::size_t(2 * kTile + n_max);
    I.smem_bwd = std::max(I.smem_fwd + sizeof(double) * std::size_t(m_max_unsplit), sizeof(double) * std::size_t(kWarps * kRowChunk));
    I.view.col0 = I.col0.data();
    I.view.ncols = I.ncols.data();
    I.view.panel_off = I.panel_off.data();
    I.view.rows_ptr = I.rows_ptr.data();
    I.view.rows = I.rows.data();
    I.view.level_ptr = I.level_ptr.data();
    I.view.level_nodes = I.level_nodes.data();
    I.view.split = I.split_d.data();
    I.view.gptr = I.gptr.data();
    I.view.gidx = I.gidx.data();
    I.view.upd = I.upd.data();
    I.view.fi_ptr = I.fi_ptr.data();
    I.view.fi_node = I.fi_node.data();
    I.view.fi_r0 = I.fi_r0.data();
    I.view.bi_ptr = I.bi_ptr.data();
    I.view.bi_node = I.bi_node.data();
    I.view.bi_j0 = I.bi_j0.data();
    I.view.bi_c = I.bi_c.data();
    I.view.bp_off = I.bp_off.data();
    I.view.bpart = I.bpart.data();
    I.view.cell = I.cell.data();
    I.view.tinv = I.tinv.data();
    I.view.tinv_off = I.tinv_off.data();
    I.view.n_max = n_max;
    // the kernels loaded now (Task 6's lazy-loading finding: a kernel's first launch waits for the running work), their shared memory
    // allowed, the co-residency of the cooperative grid. T9-M3 (S7 phase 2 Task 11): what the device cannot run throws
    // SupernodalUnsupported (the shared memory a block, the cooperative launch's support queried, no co-resident block); a CUDA failure
    // stays a cuda_error
    int dev = 0, sms = 0, optin = 0, coop = 0;
    CS_CUDA_CHECK(cudaGetDevice(&dev));
    CS_CUDA_CHECK(cudaDeviceGetAttribute(&sms, cudaDevAttrMultiProcessorCount, dev));
    CS_CUDA_CHECK(cudaDeviceGetAttribute(&optin, cudaDevAttrMaxSharedMemoryPerBlockOptin, dev));
    CS_CUDA_CHECK(cudaDeviceGetAttribute(&coop, cudaDevAttrCooperativeLaunch, dev));
    if (I.smem_bwd > std::size_t(optin))
        throw SupernodalUnsupported("SupernodalDevice: the layout needs " + std::to_string(I.smem_bwd) + " bytes of shared memory a block, "
                                    "the device allows " + std::to_string(optin));
    if (form == Form::Cooperative && coop == 0)
        throw SupernodalUnsupported("SupernodalDevice: the device does not support the cooperative launch (cudaDevAttrCooperativeLaunch 0)");
    const void* kernels[4] = {(const void*)k_sn_forward<true>, (const void*)k_sn_forward<false>, (const void*)k_sn_backward<true>,
                              (const void*)k_sn_backward<false>};
    for (int k = 0; k < 4; ++k) {
        cudaFuncAttributes a{};
        CS_CUDA_CHECK(cudaFuncGetAttributes(&a, kernels[k]));
        CS_CUDA_CHECK(cudaFuncSetAttribute(kernels[k], cudaFuncAttributeMaxDynamicSharedMemorySize, int(k < 2 ? I.smem_fwd : I.smem_bwd)));
    }
    {
        cudaFuncAttributes a{};
        CS_CUDA_CHECK(cudaFuncGetAttributes(&a, k_sn_set_cell));
        CS_CUDA_CHECK(cudaFuncGetAttributes(&a, k_sn_invert_tiles));
    }
    int per_f = 0, per_b = 0;
    CS_CUDA_CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&per_f, k_sn_forward<true>, kThreads, I.smem_fwd));
    CS_CUDA_CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&per_b, k_sn_backward<true>, kThreads, I.smem_bwd));
    I.co_resident = std::min(per_f, per_b) * sms;
    if (form == Form::Cooperative && I.co_resident < 1)
        throw SupernodalUnsupported("SupernodalDevice: no block of the cooperative kernels can be resident");
    // the grid: the widest level's nodes, and at least a block an SM for the split levels' items; at most the co-resident blocks (a
    // wider level: the block-strided loop the contract names)
    I.grid = std::max(1, std::min(std::max(widest, sms), std::max(I.co_resident, 1)));
    CS_CUDA_CHECK(cudaDeviceSynchronize());
}

SupernodalDevice::~SupernodalDevice() = default;

int SupernodalDevice::rows() const { return impl_->N; }
int SupernodalDevice::nodes() const { return impl_->n_nodes; }
int SupernodalDevice::levels() const { return impl_->n_levels; }
long long SupernodalDevice::panel_values() const { return impl_->panel_values; }
int SupernodalDevice::grid() const { return impl_->grid; }
int SupernodalDevice::co_resident() const { return impl_->co_resident; }
SupernodalDevice::Form SupernodalDevice::form() const { return impl_->form; }
double* SupernodalDevice::values(int b) const { return const_cast<double*>(impl_->values[b & 1].data()); }
int SupernodalDevice::buffer() const { return impl_->in_use; }

void SupernodalDevice::debug_cap_grid(int blocks) {
    if (blocks < 1) throw std::invalid_argument("SupernodalDevice::debug_cap_grid: blocks >= 1");
    impl_->grid = std::min(impl_->grid, blocks);
}

void SupernodalDevice::use_values(int b, cudaStream_t s) {
    if (b < 0 || b > 1) throw std::invalid_argument("SupernodalDevice::use_values: buffer " + std::to_string(b) + " (0 or 1)");
    Impl& I = *impl_;
    k_sn_set_cell<<<1, 1, 0, s>>>(const_cast<const double**>(I.cell.data()), I.values[b].data());
    CS_CUDA_CHECK(cudaGetLastError());
    if (I.n_tiles > 0) {   // the new panels' diagonal tiles inverted, on s before the solves that read them
        k_sn_invert_tiles<<<unsigned(I.n_tiles), kW, 0, s>>>(I.view, I.values[b].data(), I.tinv.data(), I.tile_node.data(), I.tile_t.data());
        CS_CUDA_CHECK(cudaGetLastError());
    }
    I.in_use = b;
}

namespace {
unsigned item_grid(int items) { return unsigned(std::max(1, (items + kWarps - 1) / kWarps)); }
}  // namespace

void supernodal_forward(const SupernodalDevice& d, const double* b, double* y, cudaStream_t s) {
    const SupernodalDevice::Impl& I = d.impl();
    if (I.n_levels == 0) return;
    SnView v = I.view;
    if (I.form == SupernodalDevice::Form::Cooperative) {
        int lev0 = 0, lev1 = I.n_levels, phase = 0;
        void* args[] = {&v, (void*)&b, &y, &lev0, &lev1, &phase};
        CS_CUDA_CHECK(cudaLaunchCooperativeKernel((const void*)k_sn_forward<true>, dim3(unsigned(I.grid)), dim3(kThreads), args, I.smem_fwd, s));
        return;
    }
    for (int lev = 0; lev < I.n_levels; ++lev) {   // the refused form: phase A, then (a split level) phase B, each its own launch
        k_sn_forward<false><<<unsigned(I.width[size_t(lev)]), kThreads, I.smem_fwd, s>>>(v, b, y, lev, lev + 1, 1);
        CS_CUDA_CHECK(cudaGetLastError());
        if (I.split[size_t(lev)]) {
            k_sn_forward<false><<<item_grid(I.f_items[size_t(lev)]), kThreads, I.smem_fwd, s>>>(v, b, y, lev, lev + 1, 2);
            CS_CUDA_CHECK(cudaGetLastError());
        }
    }
}

void supernodal_backward(const SupernodalDevice& d, const double* y, double* x, cudaStream_t s) {
    const SupernodalDevice::Impl& I = d.impl();
    if (I.n_levels == 0) return;
    SnView v = I.view;
    if (I.form == SupernodalDevice::Form::Cooperative) {
        int lev0 = 0, lev1 = I.n_levels, phase = 0;
        void* args[] = {&v, (void*)&y, &x, &lev0, &lev1, &phase};
        CS_CUDA_CHECK(cudaLaunchCooperativeKernel((const void*)k_sn_backward<true>, dim3(unsigned(I.grid)), dim3(kThreads), args, I.smem_bwd, s));
        return;
    }
    for (int lev = I.n_levels - 1; lev >= 0; --lev) {   // the refused form: (a split level) phase B', then phase A'
        if (I.split[size_t(lev)]) {
            k_sn_backward<false><<<item_grid(I.b_items[size_t(lev)]), kThreads, I.smem_bwd, s>>>(v, y, x, lev, lev + 1, 2);
            CS_CUDA_CHECK(cudaGetLastError());
        }
        k_sn_backward<false><<<unsigned(I.width[size_t(lev)]), kThreads, I.smem_bwd, s>>>(v, y, x, lev, lev + 1, 1);
        CS_CUDA_CHECK(cudaGetLastError());
    }
}

std::vector<std::pair<std::string, double>> SupernodalDevice::debug_level_times(const double* b, double* y, double* x, cudaStream_t s,
                                                                                 int reps) const {
    const Impl& I = *impl_;
    SnView v = I.view;
    std::vector<std::pair<std::string, std::function<void()>>> launches;
    for (int lev = 0; lev < I.n_levels; ++lev) {
        launches.emplace_back("forward level " + std::to_string(lev) + " A (" + std::to_string(I.width[size_t(lev)]) + " nodes)", [&, lev] {
            k_sn_forward<false><<<unsigned(I.width[size_t(lev)]), kThreads, I.smem_fwd, s>>>(v, b, y, lev, lev + 1, 1);
        });
        if (I.split[size_t(lev)])
            launches.emplace_back("forward level " + std::to_string(lev) + " B (" + std::to_string(I.f_items[size_t(lev)]) + " items)", [&, lev] {
                k_sn_forward<false><<<item_grid(I.f_items[size_t(lev)]), kThreads, I.smem_fwd, s>>>(v, b, y, lev, lev + 1, 2);
            });
    }
    for (int lev = I.n_levels - 1; lev >= 0; --lev) {
        if (I.split[size_t(lev)])
            launches.emplace_back("backward level " + std::to_string(lev) + " B' (" + std::to_string(I.b_items[size_t(lev)]) + " items)", [&, lev] {
                k_sn_backward<false><<<item_grid(I.b_items[size_t(lev)]), kThreads, I.smem_bwd, s>>>(v, y, x, lev, lev + 1, 2);
            });
        launches.emplace_back("backward level " + std::to_string(lev) + " A' (" + std::to_string(I.width[size_t(lev)]) + " nodes)", [&, lev] {
            k_sn_backward<false><<<unsigned(I.width[size_t(lev)]), kThreads, I.smem_bwd, s>>>(v, y, x, lev, lev + 1, 1);
        });
    }
    std::vector<cudaEvent_t> ev(launches.size() + 1);
    for (cudaEvent_t& e : ev) CS_CUDA_CHECK(cudaEventCreate(&e));
    std::vector<std::vector<float>> t(launches.size());
    for (int r = 0; r < reps + 5; ++r) {
        CS_CUDA_CHECK(cudaEventRecord(ev[0], s));
        for (size_t k = 0; k < launches.size(); ++k) {
            launches[k].second();
            CS_CUDA_CHECK(cudaEventRecord(ev[k + 1], s));
        }
        CS_CUDA_CHECK(cudaEventSynchronize(ev.back()));
        if (r < 5) continue;   // warm-up rounds
        for (size_t k = 0; k < launches.size(); ++k) {
            float ms = 0.f;
            CS_CUDA_CHECK(cudaEventElapsedTime(&ms, ev[k], ev[k + 1]));
            t[k].push_back(ms);
        }
    }
    std::vector<std::pair<std::string, double>> out;
    for (size_t k = 0; k < launches.size(); ++k) {
        std::sort(t[k].begin(), t[k].end());
        out.emplace_back(launches[k].first, t[k].empty() ? 0.0 : double(t[k][t[k].size() / 2]));
    }
    for (cudaEvent_t& e : ev) CS_CUDA_CHECK(cudaEventDestroy(e));
    return out;
}

}  // namespace cs
