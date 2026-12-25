// anderson_device.cu - S7 section 7.4 (phase 2 Task 2): Anderson acceleration of the consensus sweeps on the device; see
// anderson_device.cuh. Every per-wall statement in one rounding each (__d*_rn: no contraction), the maxima order-free (atomicMax on the
// bits of non-negative doubles), the sums one block's fixed-order tree (k_ledger_sums's form, admm_device.cu): deterministic.
#include "couple/anderson_device.cuh"
#include "core/cuda_check.h"
#include <cuda_runtime.h>
#include <algorithm>
#include <stdexcept>

// the driver's launches go to the legacy default stream (aero_simulator.cu's rule: the air-to-shell ordering of Task 14's review M-2)
#if defined(CUDA_API_PER_THREAD_DEFAULT_STREAM) || defined(__CUDART_API_PER_THREAD_DEFAULT_STREAM)
#error "anderson_device.cu must use the legacy default stream (the driver's stream, aero_simulator.cu)"
#endif

namespace couple {

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }

__global__ void k_aa_reset(AndersonState* st, int m) {
    AndersonState s;
    s.m = m;
    *st = s;
}

// per wall: f = (nu, J / beta), z = (nu_in, J_in / beta), g = f - z; with a previous sweep the new column dF = f - f_prev,
// dG = g - g_prev into slot s = (count == 0 ? 0 : (head + 1) % m) (k_aa_solve commits or ignores it); then f_prev = f, g_prev = g;
// |g|_inf over both parts by atomicMax on the bits (order-free; a NaN skipped, as k_residual_maxima does)
__global__ void k_aa_stage(int n, const double* __restrict__ nu_in, const double* __restrict__ J_in, const double* __restrict__ nu,
                           const double* __restrict__ J, const double* __restrict__ beta, AndersonState* st, double* f_prev,
                           double* g_prev, double* dF, double* dG) {
    __shared__ unsigned long long smax[kBlock];
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    const size_t n2 = 2 * size_t(n);
    unsigned long long mx = 0;
    if (w < n) {
        const double f0 = nu[w], f1 = __ddiv_rn(J[w], beta[w]);
        const double g0 = __dsub_rn(f0, nu_in[w]), g1 = __dsub_rn(f1, __ddiv_rn(J_in[w], beta[w]));
        if (st->have_prev) {
            const size_t s = size_t(st->count == 0 ? 0 : (st->head + 1) % st->m) * n2;
            dF[s + w] = __dsub_rn(f0, f_prev[w]), dF[s + n + w] = __dsub_rn(f1, f_prev[n + w]);
            dG[s + w] = __dsub_rn(g0, g_prev[w]), dG[s + n + w] = __dsub_rn(g1, g_prev[n + w]);
        }
        f_prev[w] = f0, f_prev[n + w] = f1, g_prev[w] = g0, g_prev[n + w] = g1;
        const double a = fmax(fabs(g0), fabs(g1));
        mx = isnan(a) ? 0ull : static_cast<unsigned long long>(__double_as_longlong(a));
    }
    smax[threadIdx.x] = mx;
    __syncthreads();
    for (int s = blockDim.x / 2; s > 0; s >>= 1) {
        if (threadIdx.x < s) smax[threadIdx.x] = max(smax[threadIdx.x], smax[threadIdx.x + s]);
        __syncthreads();
    }
    if (threadIdx.x == 0) atomicMax(&st->g_cur_bits, smax[0]);
}

// one block: thread 0 decides (the first sweep of an attempt: no column; |g^k| > |g^{k-1}|: the history cleared, P2-RC2; else the
// staged column kept, head = its slot, count = min(count + 1, m)); then, when kept, the Gram's six entries and dG^T g's three over the
// 2n entries (each thread a fixed stride, then a fixed tree), thread 0 solves (aa_solve_small) and records theta, used, mixed and the
// count; g_prev_bits = g_cur_bits, g_cur_bits = 0 in every case
__global__ void k_aa_solve(int n, AndersonState* st, const double* __restrict__ g, const double* __restrict__ dG, int* accepted) {
    __shared__ int s_keep, s_c, s_head, s_m;
    __shared__ double sh[9][kBlock];
    if (threadIdx.x == 0) {
        const double cur = __longlong_as_double(static_cast<long long>(st->g_cur_bits));
        const double prev = __longlong_as_double(static_cast<long long>(st->g_prev_bits));
        int keep = 0;
        if (!st->have_prev || cur > prev) st->count = 0, st->head = 0;
        else st->head = st->count == 0 ? 0 : (st->head + 1) % st->m, st->count = min(st->count + 1, st->m), keep = 1;
        st->have_prev = 1, st->g_prev_bits = st->g_cur_bits, st->g_cur_bits = 0, st->mixed = 0, st->used = 0;
        s_keep = keep, s_c = st->count, s_head = st->head, s_m = st->m;
    }
    __syncthreads();
    if (!s_keep) return;
    const int c = s_c, m = s_m;
    const size_t n2 = 2 * size_t(n);
    double acc[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};   // H00 H01 H02 H11 H12 H22 b0 b1 b2
    const int pos[3][3] = {{0, 1, 2}, {1, 3, 4}, {2, 4, 5}};
    for (size_t i = threadIdx.x; i < n2; i += kBlock) {
        double col[3] = {0, 0, 0};
        for (int j = 0; j < c; ++j) col[j] = dG[size_t((s_head - c + 1 + j + m) % m) * n2 + i];
        for (int a = 0; a < c; ++a) {
            for (int b = a; b < c; ++b) acc[pos[a][b]] = __dadd_rn(acc[pos[a][b]], __dmul_rn(col[a], col[b]));
            acc[6 + a] = __dadd_rn(acc[6 + a], __dmul_rn(col[a], g[i]));
        }
    }
    for (int e = 0; e < 9; ++e) sh[e][threadIdx.x] = acc[e];
    __syncthreads();
    for (int s = kBlock / 2; s > 0; s >>= 1) {
        if (threadIdx.x < s)
            for (int e = 0; e < 9; ++e) sh[e][threadIdx.x] = __dadd_rn(sh[e][threadIdx.x], sh[e][threadIdx.x + s]);
        __syncthreads();
    }
    if (threadIdx.x == 0) {
        double H[9], b[3], theta[3];
        for (int a = 0; a < 3; ++a) {
            for (int bb = 0; bb < 3; ++bb) H[3 * a + bb] = sh[pos[a][bb]][0];
            b[a] = sh[6 + a][0];
        }
        for (int e = 0; e < 9; ++e) st->gram[e] = sh[e][0];
        const int used = aa_solve_small(H, b, c, theta);
        for (int j = 0; j < kAndersonMaxM; ++j) st->theta[j] = j < used ? theta[j] : 0.0;
        st->used = used, st->mixed = used > 0 ? 1 : 0;
        if (used > 0) *accepted += 1;
    }
}

// per wall, when mixed: z = f - sum_j theta_j dF_j over the used (newest) columns, oldest first; nu = z_nu, J = beta z_J
__global__ void k_aa_mix(int n, const AndersonState* st, const double* __restrict__ f, const double* __restrict__ dF,
                         const double* __restrict__ beta, double* nu, double* J) {
    if (!st->mixed) return;
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const size_t n2 = 2 * size_t(n);
    const int u = st->used, m = st->m, h = st->head;
    double z0 = f[w], z1 = f[n + w];
    for (int j = 0; j < u; ++j) {
        const double* F = dF + size_t((h - u + 1 + j + m) % m) * n2;
        z0 = __dsub_rn(z0, __dmul_rn(st->theta[j], F[w]));
        z1 = __dsub_rn(z1, __dmul_rn(st->theta[j], F[n + w]));
    }
    nu[w] = z0, J[w] = __dmul_rn(beta[w], z1);
}

}  // namespace

void AndersonDevice::init(int m) {
    if (m < 1 || m > kAndersonMaxM) throw std::invalid_argument("AndersonDevice: m must be 1, 2 or 3");
    m_ = m;
    state_.resize(1);
    reset();
}

void AndersonDevice::ensure(size_t n_walls) {
    n2_ = 2 * n_walls;
    f_prev_.loose_resize(n2_);
    g_prev_.loose_resize(n2_);
    dF_.loose_resize(size_t(m_) * n2_);
    dG_.loose_resize(size_t(m_) * n2_);
}

void AndersonDevice::reset() {
    k_aa_reset<<<1, 1>>>(state_.data(), m_);
    CS_CUDA_KERNEL_CHECK();
}

void AndersonDevice::step(int n, const double* nu_in, const double* J_in, double* nu, double* J, const double* beta, int* accepted) {
    if (n <= 0) return;
    if (size_t(2 * size_t(n)) > f_prev_.size() || size_t(m_) * 2 * size_t(n) > dF_.size())
        throw std::logic_error("AndersonDevice::step: the history holds fewer walls than the step's (ensure first)");
    AndersonState* st = state_.data();
    k_aa_stage<<<grid_for(n), kBlock>>>(n, nu_in, J_in, nu, J, beta, st, f_prev_.data(), g_prev_.data(), dF_.data(), dG_.data());
    CS_CUDA_KERNEL_CHECK();
    k_aa_solve<<<1, kBlock>>>(n, st, g_prev_.data(), dG_.data(), accepted);   // g_prev_ holds g^k after the stage
    CS_CUDA_KERNEL_CHECK();
    k_aa_mix<<<grid_for(n), kBlock>>>(n, st, f_prev_.data(), dF_.data(), beta, nu, J);
    CS_CUDA_KERNEL_CHECK();
}

}  // namespace couple
