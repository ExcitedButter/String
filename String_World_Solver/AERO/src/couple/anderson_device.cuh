#pragma once
// S7 section 7.4 (phase 2 Task 2): Anderson acceleration, type II, memory m <= 3, of the consensus sweeps on z = (nu, J / beta) in
// R^{2 n_walls} (the nu part in [0, n), the J / beta part in [n, 2n)). T is the (relaxed) sweep map, g = T(z) - z; z^{k+1} =
// T(z^k) - dF theta with dF = [T(z^{j+1}) - T(z^j)] and theta = argmin |g^k - dG theta|_2 (dG = [g^{j+1} - g^j]); the drop rule
// (P2-RC2): a sweep whose |g^k|_inf exceeds the previous sweep's clears the history and takes T(z^k); the history restarts at each
// attempt. Deterministic: per-wall kernels, the Gram by one block's fixed-order tree, the small system by one thread (P2-RC4).
// C++20 and CUDA (aero_couple); nothing of src/air; every launch on the legacy default stream (the driver's), nothing synchronises.
#include "core/device_buffer.cuh"
#include <cmath>
#include <cstddef>

namespace couple {

constexpr int kAndersonMaxM = 3;

struct AndersonState {                 // the device's bookkeeping, one per driver
    int m = 0;                         // the memory (acceleration.anderson)
    int count = 0;                     // difference columns in the history, 0..m
    int head = 0;                      // the newest column's slot; the columns oldest to newest: slot (head - count + 1 + j + m) % m
    int have_prev = 0;                 // f_prev, g_prev hold the previous sweep's T(z) and g
    int mixed = 0;                     // this sweep's decision: 1 when nu, J now hold the mixed iterate
    int used = 0;                      // the newest columns the solve used (<= count)
    unsigned long long g_cur_bits = 0, g_prev_bits = 0;   // |g^k|_inf, |g^{k-1}|_inf: bits of non-negative doubles (atomicMax)
    double theta[kAndersonMaxM] = {0, 0, 0};              // oldest to newest of the used columns
    // the last solve's sums (tests: test_couple_anderson (b)): H00 H01 H02 H11 H12 H22 of dG^T dG and b0 b1 b2 of dG^T g, the columns
    // oldest first; written only when a column was kept
    double gram[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
};

// the small solve's operations, each rounded once on the host and on the device alike (no contraction): the host's and the device's
// solves of the same system agree bit for bit
__host__ __device__ inline double aa_mul(double a, double b) {
#ifdef __CUDA_ARCH__
    return __dmul_rn(a, b);
#else
    return a * b;
#endif
}
__host__ __device__ inline double aa_sub(double a, double b) {
#ifdef __CUDA_ARCH__
    return __dsub_rn(a, b);
#else
    return a - b;
#endif
}
__host__ __device__ inline double aa_div(double a, double b) {
#ifdef __CUDA_ARCH__
    return __ddiv_rn(a, b);
#else
    return a / b;
#endif
}
__host__ __device__ inline bool aa_finite(double x) {
#ifdef __CUDA_ARCH__
    return isfinite(x);
#else
    return std::isfinite(x);
#endif
}

// The c x c (c <= 3) symmetric system H theta = b, H row-major in a 3 x 3 array, the columns oldest first: LDL^T with every pivot
// d_i > 1e-12 H_ii (H_ii > 0, finite); a failed pivot or a non-finite theta drops the oldest column and solves on the newest c - 1;
// returns the columns used (0: theta all 0); theta[0 .. used-1] oldest first of the used (the rest 0). The same statements on the
// device's one thread and in the tests.
__host__ __device__ inline int aa_solve_small(const double* H, const double* b, int c, double* theta) {
    for (int j = 0; j < kAndersonMaxM; ++j) theta[j] = 0.0;
    if (c > kAndersonMaxM) c = kAndersonMaxM;
    for (int used = c; used >= 1; --used) {
        const int o = c - used;   // the oldest o columns skipped
        double L[kAndersonMaxM][kAndersonMaxM] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
        double d[kAndersonMaxM] = {0, 0, 0};
        bool ok = true;
        for (int i = 0; i < used && ok; ++i) {
            const int ii = o + i;
            const double hii = H[3 * ii + ii];
            double s = hii;
            for (int k = 0; k < i; ++k) s = aa_sub(s, aa_mul(aa_mul(L[i][k], L[i][k]), d[k]));
            if (!(hii > 0.0 && aa_finite(hii) && aa_finite(s) && s > aa_mul(1e-12, hii))) {
                ok = false;
                break;
            }
            d[i] = s;
            for (int j = i + 1; j < used; ++j) {
                double t = H[3 * (o + j) + ii];
                for (int k = 0; k < i; ++k) t = aa_sub(t, aa_mul(aa_mul(L[j][k], L[i][k]), d[k]));
                L[j][i] = aa_div(t, s);
            }
        }
        if (!ok) continue;
        double x[kAndersonMaxM] = {0, 0, 0};
        for (int i = 0; i < used; ++i) {   // L y = b
            double y = b[o + i];
            for (int k = 0; k < i; ++k) y = aa_sub(y, aa_mul(L[i][k], x[k]));
            x[i] = y;
        }
        for (int i = 0; i < used; ++i) x[i] = aa_div(x[i], d[i]);   // D z = y
        for (int i = used - 1; i >= 0; --i) {                         // L^T theta = z
            double y = x[i];
            for (int k = i + 1; k < used; ++k) y = aa_sub(y, aa_mul(L[k][i], x[k]));
            x[i] = y;
        }
        bool finite = true;
        for (int i = 0; i < used; ++i) finite = finite && aa_finite(x[i]);
        if (!finite) continue;
        for (int i = 0; i < used; ++i) theta[i] = x[i];
        return used;
    }
    return 0;
}

class AndersonDevice {
public:
    void init(int m);                  // 1 <= m <= kAndersonMaxM, else std::invalid_argument("AndersonDevice: m must be 1, 2 or 3")
    void ensure(size_t n_walls);       // f_prev, g_prev and the m dF, dG columns to 2 n (loose_resize: x1.5, never shrinks)
    void reset();                      // k_aa_reset<<<1, 1>>>: everything 0 but m
    // after a regular sweep whose stop test failed, k < k_max: z = (nu_in, J_in / beta) the iterate the shell was given, f = (nu,
    // J / beta) = T(z) the sweep's output. k_aa_stage, k_aa_solve, k_aa_mix: when the solve mixes, nu and J are overwritten with
    // z^{k+1} (J = beta z_J) and *accepted += 1; no synchronisation
    void step(int n, const double* nu_in, const double* J_in, double* nu, double* J, const double* beta, int* accepted);
    const AndersonState* d_state() const { return state_.data(); }   // tests
    // tests (test_couple_anderson (b)): the history as the last step left it, on the device: T(z^k) and g^k (2n each), and the m
    // columns of dF and dG (2n each, slot s at s * 2n)
    const double* d_f_prev() const { return f_prev_.data(); }
    const double* d_g_prev() const { return g_prev_.data(); }
    const double* d_dF() const { return dF_.data(); }
    const double* d_dG() const { return dG_.data(); }
    int m() const { return m_; }

private:
    int m_ = 0;
    size_t n2_ = 0;
    cs::DeviceArray<AndersonState> state_;
    cs::DeviceArray<double> f_prev_, g_prev_, dF_, dG_;   // dF_, dG_: m columns of 2n each
};

}  // namespace couple
