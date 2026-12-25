// admm_device.cu - S7 D1, D4, D5 (the plan's Task 16): the coupled step's algebra on the device; see admm_device.cuh. The line
// numbers below are aero_simulator.cu's at 83a5db6 (the reference algebra, AeroSimulator::set_reference_algebra, keeps those statements).
#include "couple/admm_device.cuh"
#include "core/cuda_check.h"
#include <cuda_runtime.h>
#include <algorithm>
#include <limits>

// the driver's launches go to the legacy default stream (aero_simulator.cu's rule: the air-to-shell ordering of Task 14's review M-2)
#if defined(CUDA_API_PER_THREAD_DEFAULT_STREAM) || defined(__CUDART_API_PER_THREAD_DEFAULT_STREAM)
#error "admm_device.cu must use the legacy default stream (the driver's stream, aero_simulator.cu)"
#endif

namespace couple {

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }

// sweep 0's datum (:616): sigma = Nv - J0 / beta; a regular sweep's (:635): sigma = Nv - J / beta
__global__ void k_sigma(int n, const double* __restrict__ Nv, const double* __restrict__ J, const double* __restrict__ beta,
                        double* __restrict__ sigma) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f < n) sigma[f] = __dsub_rn(Nv[f], __ddiv_rn(J[f], beta[f]));
}

// a regular sweep's relaxed datum (S7 7.4, P2-RC1): sigma = (nu + alpha (Nv - nu)) - J / beta, exact at the fixed point (Nv == nu
// gives xi == nu to the bit); alpha == 1 goes through k_sigma (phase 1's bits)
__global__ void k_sigma_relaxed(int n, const double* __restrict__ Nv, const double* __restrict__ nu, const double* __restrict__ J,
                                const double* __restrict__ beta, double alpha, double* __restrict__ sigma) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= n) return;
    const double xi = __dadd_rn(nu[f], __dmul_rn(alpha, __dsub_rn(Nv[f], nu[f])));
    sigma[f] = __dsub_rn(xi, __ddiv_rn(J[f], beta[f]));
}

// the targets' nu_hat (:629): nu + J / beta
__global__ void k_nu_hat(int n, const double* __restrict__ nu, const double* __restrict__ J, const double* __restrict__ beta,
                         double* __restrict__ nu_hat) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f < n) nu_hat[f] = __dadd_rn(nu[f], __ddiv_rn(J[f], beta[f]));
}

// the commit's w_c = tau Nv (:663) and the felt impulse (:665): K == 0 ? J0 : J_in - beta (Nv - nu_in)
__global__ void k_commit_inputs(int n, const Wall* __restrict__ walls, const double* __restrict__ Nv, const double* __restrict__ J0,
                                const double* __restrict__ J_in, const double* __restrict__ nu_in, const double* __restrict__ beta, int K,
                                double* __restrict__ w_c, double* __restrict__ J_felt) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= n) return;
    w_c[f] = __dmul_rn(walls[f].tau, Nv[f]);
    J_felt[f] = K == 0 ? J0[f] : __dsub_rn(J_in[f], __dmul_rn(beta[f], __dsub_rn(Nv[f], nu_in[f])));
}

// the warm start's scaling (:584): J0 *= h / hp, the quotient formed on the host as there
__global__ void k_scale(int n, double s, double* __restrict__ x) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f < n) x[f] = __dmul_rn(x[f], s);
}

// r_p = max |Nv - nu_next| and r_d = max |nu_next - nu| (:637-638); nu null: r_p alone (sweep 0, :618). max_bits[0], [1] are the
// device SweepReadback's r_p and r_d, zeroed before the launch: a non-negative double orders as its bits, so atomicMax on the bits is
// the maximum in any order; a NaN difference is skipped, as max_abs_diff's std::max(r, NaN) keeps r (:183-187)
__global__ void k_residual_maxima(int n, const double* __restrict__ Nv, const double* __restrict__ nu_next, const double* __restrict__ nu,
                                  unsigned long long* __restrict__ max_bits) {
    __shared__ unsigned long long sp[kBlock], sd[kBlock];
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    unsigned long long p = 0, d = 0;
    if (f < n) {
        const double a = fabs(__dsub_rn(Nv[f], nu_next[f]));
        p = isnan(a) ? 0ull : static_cast<unsigned long long>(__double_as_longlong(a));
        if (nu) {
            const double b = fabs(__dsub_rn(nu_next[f], nu[f]));
            d = isnan(b) ? 0ull : static_cast<unsigned long long>(__double_as_longlong(b));
        }
    }
    sp[threadIdx.x] = p, sd[threadIdx.x] = d;
    __syncthreads();
    for (int w = blockDim.x / 2; w > 0; w >>= 1) {   // launched with kBlock threads a block
        if (threadIdx.x < w) {
            sp[threadIdx.x] = max(sp[threadIdx.x], sp[threadIdx.x + w]);
            sd[threadIdx.x] = max(sd[threadIdx.x], sd[threadIdx.x + w]);
        }
        __syncthreads();
    }
    if (threadIdx.x == 0) {
        atomicMax(&max_bits[0], sp[0]);
        if (nu) atomicMax(&max_bits[1], sd[0]);
    }
}

// sweep_velocity's tail (:323-327): dv = max(dv_max, h |g|) as std::max picks
__global__ void k_dv_final(const double* __restrict__ dv_max, double hg, SweepReadback* __restrict__ d) {
    d->dv = (*dv_max < hg) ? hg : *dv_max;
}

// the sweep's Robin words (Task 10's RobinSweepWords of the solve just made, the air's record) into the driver's SweepReadback: the
// solve's SolveInfo values, and the step's first failing nu check so far, so that sweep 0's (no copy of its own when regular sweeps
// follow) reaches the host with the first regular sweep's copy, before the commit
__global__ void k_take_robin(const RobinSweepWords* __restrict__ w, SweepReadback* __restrict__ d) {
    d->robin.solve = w->solve;
    if (w->nu_bad_wall < d->robin.nu_bad_wall) {
        d->robin.nu_bad_wall = w->nu_bad_wall;
        d->robin.nu_bad[0] = w->nu_bad[0], d->robin.nu_bad[1] = w->nu_bad[1];
    }
}

__global__ void k_sweep_reset(SweepReadback* __restrict__ d) {   // at each attempt's start
    d->r_p = d->r_d = d->dv = d->move = 0.0;
    d->robin.solve.iters = 0, d->robin.solve.converged = 0, d->robin.solve.residual = 0.0;
    d->robin.nu_bad_wall = kNoWall;
    d->robin.pad = 0;
    d->robin.nu_bad[0] = d->robin.nu_bad[1] = 0.0;
    d->tol = d->S_sigma = d->calib_dnu = 0.0;   // S7 phase 2 Task 3
    d->tol_ok = 0, d->calib_ref_iters = 0;
}

// S7 phase 2 Task 3 (spec 7.3 (ii), P-RB1): max_f |a_f - b_f| (b null: max_f |a_f|) into max_bits (zeroed before the launch), the bits'
// atomicMax of non-negative doubles (order-free), a NaN skipped (k_residual_maxima's rule)
__global__ void k_abs_max(int n, const double* __restrict__ a, const double* __restrict__ b, unsigned long long* __restrict__ max_bits) {
    __shared__ unsigned long long sm[kBlock];
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    unsigned long long m = 0;
    if (f < n) {
        const double v = fabs(b ? __dsub_rn(a[f], b[f]) : a[f]);
        m = isnan(v) ? 0ull : static_cast<unsigned long long>(__double_as_longlong(v));
    }
    sm[threadIdx.x] = m;
    __syncthreads();
    for (int w = blockDim.x / 2; w > 0; w >>= 1) {   // launched with kBlock threads a block
        if (threadIdx.x < w) sm[threadIdx.x] = max(sm[threadIdx.x], sm[threadIdx.x + w]);
        __syncthreads();
    }
    if (threadIdx.x == 0) atomicMax(max_bits, sm[0]);
}

// one thread: robin_tol_host's arithmetic (its operand order, std::max's and std::min's picks) on the sweep's words
__global__ void k_robin_tol(const unsigned long long* __restrict__ s_bits, SweepReadback* __restrict__ d, RobinTolRule R, int refused_prev,
                            double* __restrict__ d_tol) {
    const double S = __longlong_as_double(static_cast<long long>(*s_bits));
    const double inf = __longlong_as_double(0x7FF0000000000000ll);
    const double r = (d->r_p < d->r_d) ? d->r_d : d->r_p;                                         // std::max(r_p, r_d)
    const double q = S > 0 ? __ddiv_rn(__dmul_rn(R.eta, r), S) : (r > 0 ? inf : 0.0);
    const double lo = (R.floor < q) ? q : R.floor;                                                // std::max(floor, q)
    double tol = (lo < R.ceil) ? lo : R.ceil;                                                     // std::min(ceil, lo)
    const double b = S > 0 ? __ddiv_rn(__dmul_rn(R.eta, __dadd_rn(R.eps_a, __dmul_rn(R.eps_r, d->dv))), S) : inf;
    if (refused_prev) {
        const double bc = (b < R.ceil) ? b : R.ceil;                                              // std::min(ceil, b)
        const double bf = (R.floor < bc) ? bc : R.floor;                                          // std::max(floor, bc)
        tol = (bf < tol) ? bf : tol;                                                              // std::min(tol, bf)
    }
    const double guard = (R.floor < b) ? b : R.floor;                                             // std::max(floor, b)
    *d_tol = tol;
    d->tol = tol;
    d->S_sigma = S;
    d->tol_ok = tol <= guard ? 1 : 0;
}

__global__ void k_step_reset(StepReadback* __restrict__ d) {
    *d = StepReadback{};
    d->sums.build_error_wall = kNoWall;
    d->sums.sheet_mass_error_wall = kNoWall;
}

// S3 P6 (:568-571): known = prescribed (i >= n_free) or held at t^n + h
__global__ void k_known(int nv, int n_free, const int* __restrict__ held, uint8_t* __restrict__ known) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= nv) return;
    known[i] = (i >= n_free || (held != nullptr && held[i] != 0)) ? 1 : 0;
}

// R4 (:624-637): a vertex of an active contact pair (the four of a PT or EE pair, the point of a PH or PS pair) is flagged as the known
// ones are; then a triangle with a flagged vertex
__global__ void k_pair_vertices(int n_pairs, int nv, const unsigned char* __restrict__ type, const int4* __restrict__ idx,
                                uint8_t* __restrict__ flag) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_pairs) return;
    const int4 id = idx[i];
    const int v[4] = {id.x, id.y, id.z, id.w};
    const int m = type[i] < 2 ? 4 : 1;   // ContactSystem's kPT 0, kEE 1: four vertices; kPH, kPS: the point
    for (int j = 0; j < m; ++j)
        if (v[j] >= 0 && v[j] < nv) flag[v[j]] = 1;
}

__global__ void k_triangle_flags(int n_tri, const int3* __restrict__ tris, const uint8_t* __restrict__ flag, uint8_t* __restrict__ out) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n_tri) return;
    const int3 id = tris[t];
    out[t] = (flag[id.x] || flag[id.y] || flag[id.z]) ? 1 : 0;
}

__global__ void k_diff(int n, const double* __restrict__ a, const double* __restrict__ b, double* __restrict__ out) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f < n) out[f] = __dsub_rn(a[f], b[f]);
}

// D5 (:680-714): the ledger's sums over the walls, one block of kBlock threads, each thread's walls f = t, t + kBlock, ... in order,
// then a fixed tree: the host's sequential sums to n eps (spec section 3.4 row D1-D5: 1e-12 relative to J_norm). Per wall the host's
// statements: bound_mass += beta + (has_m_a ? m_a : 0); J_norm += |J_c|; tan += J_c n_f; tan[axis] -= J_c / clamped_tau(tau, tau_min);
// m_a_trace += m_a (:622). Thread 0 copies the counts.
__global__ void k_ledger_sums(int n, const Wall* __restrict__ walls, const double* __restrict__ beta, const double* __restrict__ m_a,
                              const uint8_t* __restrict__ has_m_a, const double* __restrict__ J_c, const double3* __restrict__ normals,
                              double tau_min, const int* __restrict__ counts, StepReadback* __restrict__ out) {
    constexpr int kSums = 6;   // m_a_trace, bound_mass, J_norm, tan[3]
    __shared__ double sh[kSums][kBlock];
    double acc[kSums] = {0, 0, 0, 0, 0, 0};
    for (int f = threadIdx.x; f < n; f += kBlock) {
        const double ma = m_a[f];
        acc[0] = __dadd_rn(acc[0], ma);
        acc[1] = __dadd_rn(acc[1], __dadd_rn(beta[f], has_m_a[f] ? ma : 0.0));
        const double jc = J_c[f];
        acc[2] = __dadd_rn(acc[2], fabs(jc));
        const double3 nf = normals[f];
        acc[3] = __dadd_rn(acc[3], __dmul_rn(jc, nf.x));
        acc[4] = __dadd_rn(acc[4], __dmul_rn(jc, nf.y));
        acc[5] = __dadd_rn(acc[5], __dmul_rn(jc, nf.z));
        const Wall& w = walls[f];
        if (w.axis >= 0 && w.axis < 3) {
            const double a = fabs(w.tau), cat = (a < tau_min) ? tau_min : a;   // clamped_abs_tau
            const double ct = w.tau < 0.0 ? -cat : cat;                         // clamped_tau
            acc[3 + w.axis] = __dsub_rn(acc[3 + w.axis], __ddiv_rn(jc, ct));
        }
    }
    for (int k = 0; k < kSums; ++k) sh[k][threadIdx.x] = acc[k];
    __syncthreads();
    for (int w = kBlock / 2; w > 0; w >>= 1) {
        if (threadIdx.x < w)
            for (int k = 0; k < kSums; ++k) sh[k][threadIdx.x] = __dadd_rn(sh[k][threadIdx.x], sh[k][threadIdx.x + w]);
        __syncthreads();
    }
    if (threadIdx.x == 0) {
        LedgerSums& s = out->sums;
        s.m_a_trace = sh[0][0];
        s.bound_mass = sh[1][0];
        s.J_norm = sh[2][0];
        s.tan[0] = sh[3][0], s.tan[1] = sh[4][0], s.tan[2] = sh[5][0];
        if (counts) s.n_wall_triangles = counts[0], s.n_interface = counts[1], s.build_error_wall = counts[2];
    }
}

}  // namespace

void DeviceStepArrays::ensure(size_t n) {
    for (cs::DeviceArray<double>* a : {&m_f, &m_a, &beta, &J0, &J_felt, &w_c, &J_c}) a->loose_resize(n);
    has_m_a.loose_resize(n);
    normals.loose_resize(n);
}

void DeviceAdmm::ensure(size_t n) {
    for (cs::DeviceArray<double>* a : {&sigma, &nu_hat, &Nv, &m_a_probe, &diff}) a->loose_resize(n);
    for (int k = 0; k < 3; ++k) J[k].loose_resize(n), nu[k].loose_resize(n);
}

RobinTolOut robin_tol_host(double r_p, double r_d, double dv, double S, const RobinTolRule& R, int refused_prev) {
    const double inf = std::numeric_limits<double>::infinity();
    const double r = std::max(r_p, r_d);
    const double q = S > 0 ? R.eta * r / S : (r > 0 ? inf : 0.0);
    double tol = std::min(R.ceil, std::max(R.floor, q));
    const double b = S > 0 ? R.eta * (R.eps_a + R.eps_r * dv) / S : inf;
    if (refused_prev) tol = std::min(tol, std::max(R.floor, std::min(R.ceil, b)));
    return RobinTolOut{tol, S, tol <= std::max(R.floor, b) ? 1 : 0};
}

void launch_robin_tol(int n, const double* sigma, SweepReadback* d_sweep, const RobinTolRule& R, int refused_prev, unsigned long long* scratch,
                      double* d_tol) {
    CS_CUDA_CHECK(cudaMemsetAsync(scratch, 0, sizeof(unsigned long long), 0));
    if (n > 0) {
        k_abs_max<<<grid_for(n), kBlock>>>(n, sigma, nullptr, scratch);
        CS_CUDA_KERNEL_CHECK();
    }
    k_robin_tol<<<1, 1>>>(scratch, d_sweep, R, refused_prev, d_tol);
    CS_CUDA_KERNEL_CHECK();
}

void launch_calib_dnu(int n, const double* nu, const double* nu_ref, SweepReadback* d_sweep) {
    CS_CUDA_CHECK(cudaMemsetAsync(&d_sweep->calib_dnu, 0, sizeof(double), 0));
    if (n <= 0) return;
    k_abs_max<<<grid_for(n), kBlock>>>(n, nu, nu_ref, reinterpret_cast<unsigned long long*>(&d_sweep->calib_dnu));
    CS_CUDA_KERNEL_CHECK();
}

void launch_sigma(int n, const double* Nv, const double* J, const double* beta, double* sigma) {
    if (n <= 0) return;
    k_sigma<<<grid_for(n), kBlock>>>(n, Nv, J, beta, sigma);
    CS_CUDA_KERNEL_CHECK();
}

void launch_sigma_relaxed(int n, const double* Nv, const double* nu, const double* J, const double* beta, double alpha, double* sigma) {
    if (n <= 0) return;
    k_sigma_relaxed<<<grid_for(n), kBlock>>>(n, Nv, nu, J, beta, alpha, sigma);
    CS_CUDA_KERNEL_CHECK();
}

void launch_nu_hat(int n, const double* nu, const double* J, const double* beta, double* nu_hat) {
    if (n <= 0) return;
    k_nu_hat<<<grid_for(n), kBlock>>>(n, nu, J, beta, nu_hat);
    CS_CUDA_KERNEL_CHECK();
}

void launch_commit_inputs(int n, const Wall* walls, const double* Nv, const double* J0, const double* J_in, const double* nu_in,
                          const double* beta, int K, double* w_c, double* J_felt) {
    if (n <= 0) return;
    k_commit_inputs<<<grid_for(n), kBlock>>>(n, walls, Nv, J0, J_in, nu_in, beta, K, w_c, J_felt);
    CS_CUDA_KERNEL_CHECK();
}

void launch_scale(int n, double s, double* x) {
    if (n <= 0) return;
    k_scale<<<grid_for(n), kBlock>>>(n, s, x);
    CS_CUDA_KERNEL_CHECK();
}

void launch_residual_maxima(int n, const double* Nv, const double* nu_next, const double* nu, SweepReadback* d_sweep) {
    static_assert(offsetof(SweepReadback, r_d) == offsetof(SweepReadback, r_p) + sizeof(double), "r_p and r_d adjacent");
    CS_CUDA_CHECK(cudaMemsetAsync(&d_sweep->r_p, 0, 2 * sizeof(double), 0));
    if (n <= 0) return;
    k_residual_maxima<<<grid_for(n), kBlock>>>(n, Nv, nu_next, nu, reinterpret_cast<unsigned long long*>(&d_sweep->r_p));
    CS_CUDA_KERNEL_CHECK();
}

void launch_dv_final(const double* dv_max, double hg, SweepReadback* d_sweep) {
    k_dv_final<<<1, 1>>>(dv_max, hg, d_sweep);
    CS_CUDA_KERNEL_CHECK();
}

void launch_take_robin(const RobinSweepWords* w, SweepReadback* d_sweep) {
    k_take_robin<<<1, 1>>>(w, d_sweep);
    CS_CUDA_KERNEL_CHECK();
}

void launch_sweep_reset(SweepReadback* d_sweep) {
    k_sweep_reset<<<1, 1>>>(d_sweep);
    CS_CUDA_KERNEL_CHECK();
}

void launch_step_reset(StepReadback* d_step) {
    k_step_reset<<<1, 1>>>(d_step);
    CS_CUDA_KERNEL_CHECK();
}

void launch_known(int nv, int n_free, const int* held, uint8_t* known) {
    if (nv <= 0) return;
    k_known<<<grid_for(nv), kBlock>>>(nv, n_free, held, known);
    CS_CUDA_KERNEL_CHECK();
}

void launch_contact_flags(int nv, const uint8_t* known, int n_pairs, const unsigned char* pair_type, const int4* pair_idx, int n_tri,
                          const int3* tris, uint8_t* vertex_flag, uint8_t* contact_tri) {
    if (nv > 0) CS_CUDA_CHECK(cudaMemcpyAsync(vertex_flag, known, size_t(nv), cudaMemcpyDeviceToDevice, 0));
    if (n_pairs > 0) {
        k_pair_vertices<<<grid_for(n_pairs), kBlock>>>(n_pairs, nv, pair_type, pair_idx, vertex_flag);
        CS_CUDA_KERNEL_CHECK();
    }
    if (n_tri > 0) {
        k_triangle_flags<<<grid_for(n_tri), kBlock>>>(n_tri, tris, vertex_flag, contact_tri);
        CS_CUDA_KERNEL_CHECK();
    }
}

void launch_diff(int n, const double* a, const double* b, double* out) {
    if (n <= 0) return;
    k_diff<<<grid_for(n), kBlock>>>(n, a, b, out);
    CS_CUDA_KERNEL_CHECK();
}

void launch_ledger_sums(int n, const Wall* walls, const double* beta, const double* m_a, const uint8_t* has_m_a, const double* J_c,
                        const double3* normals, double tau_min, const int* counts, StepReadback* d_step) {
    k_ledger_sums<<<1, kBlock>>>(n, walls, beta, m_a, has_m_a, J_c, normals, tau_min, counts, d_step);
    CS_CUDA_KERNEL_CHECK();
}

}  // namespace couple
