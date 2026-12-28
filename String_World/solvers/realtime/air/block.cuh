#pragma once
#include <cooperative_groups.h>
// The 504 active coordinates occupy a padded 512 x 512 matrix. A
// cooperative grid of 16 x 17 tiles eliminates one 32-column panel
// at a time, including its right-hand side in the last column of tiles.
// The positive mass term and PSD elastic/contact blocks provide pivots.
// An independent residual test in the caller rejects any failed solve.
namespace direct {
template <int W> __device__ __forceinline__ void invert(double (&x)[32 / W], double *scratch) {
    int t = threadIdx.x % 32, j = threadIdx.x / 32;
#pragma unroll
    for (int k = 0; k < 32; k++) {
        double *q = scratch + 32 * (k % 2);
        if (j == k % W) q[t] = x[k / W];
        __syncthreads();
        double inv = 1. / q[k], r = -inv * q[t];
#pragma unroll
        for (int p = 0; p < 32 / W; p++) {
            double a = __shfl_sync(0xffffffff, x[p], k);
            if (p * W + j == k)
                x[p] = t == k ? inv : r;
            else
                x[p] = t == k ? a * inv : fma(r, a, x[p]);
        }
    }
}
template <int W>
__device__ __forceinline__ void mm(double (&x)[32 / W], const double *g, const double *y, double *tmp, bool diag) {
    int t = threadIdx.x % 32, j = threadIdx.x / 32;
#pragma unroll
    for (int k = threadIdx.x; k < 1024; k += 32 * W)
        tmp[k] = g[k];
    __syncthreads();
#pragma unroll
    for (int p = 0; p < 32 / W; p++) {
        double b = y[t + 32 * (p * W + j)], a = 0.;
#pragma unroll
        for (int k = 0; k < 32; k++)
            a = fma(tmp[t + k * 32], __shfl_sync(0xffffffff, b, k), a);
        x[p] = diag ? a : x[p] - a;
    }
}
template <int W>
static __global__ __launch_bounds__(32 * W, 3) void eliminate(const double *A, double *b, double *L, double *U) {
    int i = blockIdx.x, j = blockIdx.y;
    int t = threadIdx.x % 32, c = threadIdx.x / 32;
    auto grid = cooperative_groups::this_grid();
    __shared__ double m[1024];
    double x[32 / W];
#pragma unroll
    for (int p = 0; p < 32 / W; p++) {
        int row = i * 32 + t, col = 32 * j + p * W + c;
        x[p] = j < 16 ? A[row + 512 * col] : (col == 512 ? b[row] : 0.);
    }
#pragma unroll 1
    for (int k = 0; k < 16; k++) {
        double *d = L + (k * 16 + k) * 1024;
        if (i == k && j == k) {
            invert<W>(x, m);
#pragma unroll
            for (int p = 0; p < 32 / W; p++)
                d[t + 32 * (p * W + c)] = x[p];
        }
        if (i == k && j > k) {
#pragma unroll
            for (int p = 0; p < 32 / W; p++)
                U[(k * 17 + j) * 1024 + t + 32 * (p * W + c)] = x[p];
        }
        grid.sync();
        if (j == k && i != k) {
#pragma unroll
            for (int p = 0; p < 32 / W; p++)
                m[t + 32 * (p * W + c)] = x[p];
            __syncthreads();
#pragma unroll
            for (int p = 0; p < 32 / W; p++) {
                int off = t + 32 * (p * W + c);
                double b = d[off], q = 0.;
#pragma unroll
                for (int l = 0; l < 32; l++)
                    q = fma(m[t + 32 * l], __shfl_sync(0xffffffff, b, l), q);
                L[(k * 16 + i) * 1024 + off] = q;
            }
        }
        grid.sync();
        if (j > k) mm<W>(x, L + (k * 16 + i) * 1024, U + (k * 17 + j) * 1024, m, i == k);
        __syncthreads();
    }
    if (j == 16 && c == 0) b[i * 32 + t] = x[0];
}
} // namespace direct

namespace rt {
// Apply the tile factorization as a PCG preconditioner. Reconstruct the
// matrix product directly from the assembled blocks before accepting.

__global__ void prepare_factor(Matrix m, int n, double *a, double *rhs) {
    int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k >= n * n) return;
    int row = k % n, col = k / n;

    double x = double(row == col);
    int j = col / 3, i = row / 3;
    if (i < m.n && j < m.n) {
        bool present = m.links[i / m.group] & (1ull << (j / m.group));
        x = present ? m.a[m.index(i, j) + 32 * (row % 3) + col % 3] : 0.;
    }
    if (!col) rhs[row] = i < m.n && !m.held[i] ? -at(m.g[i], row % 3) : 0.;
    a[k] = x;
}
__global__ void residual_factor(Matrix m, State st, const double *z) {
    int i = blockIdx.x * blockDim.x / 32 + threadIdx.x / 32, j = threadIdx.x % 32;
    int v = i / 3;
    if (v >= m.n) return;

    int b = v / m.group;
    double y = 0.;
    for (Bits links = m.links[b]; links; links &= links - 1) {
        int k = __ffsll(links) - 1, c = k * 3 * m.group + j;
        if (j < 3 * m.group && c < 3 * m.n)
            y += m.a[(b * m.nb + k) * TILE + 32 * (3 * (v % m.group) + i % 3) + j] * z[c];
    }
    y = warp_sum(y);
    if (!j) reinterpret_cast<double *>(m.step)[i] = y;
}
__global__ void factor_step(Matrix m, State st, const double *z) {
    int i = threadIdx.x;
    bool valid = i < 3 * m.n;
    double b = valid && !m.held[i / 3] ? -at(m.g[i / 3], i % 3) : 0.;
    double y = valid ? reinterpret_cast<double *>(m.step)[i] : 0.;
    double x = valid ? z[i] : 0.;
    __shared__ double t0[32], t1[32];
    auto sum = [&](double a, double *tmp) {
        a = warp_sum(a);
        if (i % 32 == 0) tmp[i / 32] = a;
        __syncthreads();
        a = warp_sum(i % 32 < blockDim.x / 32 ? tmp[i % 32] : 0.);
        __syncthreads();
        return a;
    };
    double bz = sum(b * x, t0), zz = sum(x * y, t1);
    double alpha = bz > 0. ? bz / zz : 0.;
    x *= alpha;
    double r = b - alpha * y;
    double norm = sum(x * x, t0), bb = sum(b * b, t1), rr = sum(r * r, t0);
    if (valid) reinterpret_cast<double *>(m.step)[i] = x;
    if (!i) {
        Report &o = *st.out;
        o.p2 = norm;
        o.inner++;
        o.its += bb > 0.;
        if ((bb > 0 && (!(bz > 0.) || !(zz > 0.))) || !isfinite(rr) || !isfinite(norm) || !isfinite(bb))
            o.failed = 30;
        if (rr > st.rtol * st.rtol * bb) o.unconverged++;
        o.maxResidual = fmax(o.maxResidual, bb > 0. ? sqrt(rr / bb) : 0.);
    }
}

} // namespace rt
