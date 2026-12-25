#pragma once
// admm_device.cuh - S7 D1, D4, D5 (the plan's Task 16): the coupled step's algebra on the device. The per-wall arrays of a step
// (DeviceAdmm: grown by half again over the walls' count, never shrunk: no allocation after the first steps), the kernels of
// aero_simulator.cu's host loops, each the host's statement on one wall in the host's operand order (the products and the sums with
// __dmul_rn / __dadd_rn / __dsub_rn wherever they meet, so that no contraction changes a bit), the fused maxima of the stop test (r_p,
// r_d: atomicMax on the bits of non-negative doubles, order-free), and the ledger's sums (one block, a fixed-order tree: the host's
// sequential sums to n eps). Every launch is on the legacy default stream (the driver's), nothing synchronises.
// C++20 and CUDA (aero_couple); nothing of src/air (air_model.h's mirror of the air's words).
#include "core/device_buffer.cuh"
#include "core/typedef.cuh"
#include "couple/air_model.h"
#include "couple/step_readback.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace couple {

// the arrays of the committed step that last_step() reads on demand: two sets, the step n's in set n % 2, so that a step that is being
// taken (or that threw) never overwrites the last committed step's
struct DeviceStepArrays {
    cs::DeviceArray<double> m_f, m_a, beta, J0, J_felt, w_c, J_c;
    cs::DeviceArray<uint8_t> has_m_a;
    cs::DeviceArray<double3> normals;
    void ensure(size_t n);   // loose_resize of every array to n walls (x1.5, never shrinks)
};

struct DeviceAdmm {
    DeviceStepArrays kept[2];
    // the step's scratch: sigma~, nu_hat, N v, the probe's m_a, J_felt - J_c, and the sweeps' J and nu (three rotating buffers each:
    // J_in, J, J_next as the host's swaps)
    cs::DeviceArray<double> sigma, nu_hat, Nv, m_a_probe, diff;
    cs::DeviceArray<double> J[3], nu[3];
    // the attempts' J^0 (last_attempts(), downloaded on demand): one array per attempt of the step, n_redo + 1 at most
    std::vector<cs::DeviceArray<double>> attempt_J0;
    // the added-mass carry per sheet triangle and its copy for a redo's put back (S3 section 4.6)
    cs::DeviceArray<double> m_a_tri, m_a_tri_saved;
    cs::DeviceArray<uint8_t> has_tri, has_tri_saved;
    cs::DeviceArray<double> sigma_tri;              // the sheet's sigma_s per triangle (uploaded once)
    cs::DeviceArray<uint8_t> vertex_flag, contact_tri;   // R4's flags: per vertex, per sheet triangle
    cs::DeviceArray<double> dv_max;                 // 1: the sweep's interface maximum of |v - v^n| before k_dv_final
    // S7 phase 2 Task 3 (spec 7.3 (ii), P-RB1): the per-sweep Robin tolerance the solve's start reads (1), launch_robin_tol's maximum's
    // scratch (1, the bits of S_sigma), and the calibration's reference nu (n walls)
    cs::DeviceArray<double> tol;
    cs::DeviceArray<unsigned long long> tol_scratch;
    cs::DeviceArray<double> nu_ref;
    void ensure(size_t n);   // the scratch to n walls (x1.5, never shrinks)
};

// ---- the kernels' launches (admm_device.cu) ----
// sweep 0's datum (aero_simulator.cu's sigma = Nv - J0 / beta) and a regular sweep's (Nv - J / beta)
void launch_sigma(int n, const double* Nv, const double* J, const double* beta, double* sigma);
// S7 7.4 (phase 2 Task 2): a regular sweep's relaxed datum, sigma = (nu + alpha (Nv - nu)) - J / beta, each operation __d*_rn (P2-RC1);
// the driver calls launch_sigma (k_sigma, phase 1's bits) when alpha == 1.0
void launch_sigma_relaxed(int n, const double* Nv, const double* nu, const double* J, const double* beta, double alpha, double* sigma);
// the targets' nu_hat = nu + J / beta
void launch_nu_hat(int n, const double* nu, const double* J, const double* beta, double* nu_hat);
// the commit's w_c = tau Nv and the felt impulse K == 0 ? J0 : J_in - beta (Nv - nu_in)
void launch_commit_inputs(int n, const Wall* walls, const double* Nv, const double* J0, const double* J_in, const double* nu_in,
                          const double* beta, int K, double* w_c, double* J_felt);
// the warm start's scaling J0 *= s (s = h / hp, formed on the host as there)
void launch_scale(int n, double s, double* x);
// r_p = max |Nv - nu_next| and r_d = max |nu_next - nu| into d_sweep's r_p, r_d (zeroed first, asynchronously); nu null: r_p alone
void launch_residual_maxima(int n, const double* Nv, const double* nu_next, const double* nu, SweepReadback* d_sweep);
// sweep_velocity's tail: d_sweep->dv = max(*dv_max, hg) as std::max picks
void launch_dv_final(const double* dv_max, double hg, SweepReadback* d_sweep);
// the Robin solve's words (the air's record) into d_sweep: its SolveInfo values and the step's first failing nu check so far
void launch_take_robin(const RobinSweepWords* w, SweepReadback* d_sweep);
// at each attempt's start: no nu check failed yet (nu_bad_wall none), r_p, r_d, dv, move 0
void launch_sweep_reset(SweepReadback* d_sweep);
// at each attempt's start: the step's readback zeroed, its error words none
void launch_step_reset(StepReadback* d_step);
// the known flags of the sheet state (S3 P6): 1 on the prescribed vertices (i >= n_free) and the held ones (held: n_free ints, or null)
void launch_known(int nv, int n_free, const int* held, uint8_t* known);
// R4's flags: the vertices known or in an active contact pair (pairs: n_pairs, type < 2 a four-vertex pair (PT, EE), else its point),
// then each sheet triangle's: 1 when one of its vertices is
void launch_contact_flags(int nv, const uint8_t* known, int n_pairs, const unsigned char* pair_type, const int4* pair_idx, int n_tri,
                          const int3* tris, uint8_t* vertex_flag, uint8_t* contact_tri);
// out = a - b (J_felt - J_c, the momentum error's impulse)
void launch_diff(int n, const double* a, const double* b, double* out);
// D5: the ledger's per-wall sums into d_step->sums (bound_mass, J_norm, tan, m_a_trace), one block in a fixed order, and the counts
// (WallOps::d_counts(): the wall triangles, the interface vertices, build's first refused wall) copied beside them
void launch_ledger_sums(int n, const Wall* walls, const double* beta, const double* m_a, const uint8_t* has_m_a, const double* J_c,
                        const double3* normals, double tau_min, const int* counts, StepReadback* d_step);

// ---- S7 phase 2 Task 3 (spec 7.3 (ii); the plan's P-RB1, P-RB3): the regular sweeps' Robin tolerance on the device ----
// the rule's constants: eta, the stop test's eps_a and eps_r (the coupling section's), the floor and the ceiling
struct RobinTolRule {
    double eta = 0.1, eps_a = 0, eps_r = 0, floor = 1e-6, ceil = 1e-3;
};
struct RobinTolOut {
    double tol, S_sigma;
    int tol_ok;
};
// the reference (the host's arithmetic, which the device's reproduces bit for bit): r = max(r_p, r_d) (the previous sweep's), q = S > 0 ? eta
// r / S : (r > 0 ? inf : 0), tol = min(ceil, max(floor, q)); the guard's bound b = S > 0 ? eta (eps_a + eps_r dv) / S : inf (dv this
// sweep's); after a refusal (refused_prev) tol = min(tol, max(floor, min(ceil, b))): the stop-compatible tolerance of this sweep's own
// bound; tol_ok = tol <= max(floor, b) (P-RB3's guard with its floor). std::max / std::min's picks (a NaN never arises: S ignores NaN)
RobinTolOut robin_tol_host(double r_p, double r_d, double dv, double S_sigma, const RobinTolRule& R, int refused_prev);
// S = max_f |sigma_f| (NaN ignored, as k_residual_maxima's: the bits' atomicMax into scratch, zeroed first), then one thread: robin_tol_host's
// arithmetic on d_sweep's r_p, r_d (still the previous sweep's: launch_residual_maxima overwrites them after the solve) and dv (this
// sweep's), every product and quotient __dmul_rn / __ddiv_rn / __dadd_rn; tol into *d_tol and d_sweep->tol, S into d_sweep->S_sigma, the
// verdict into d_sweep->tol_ok. On the legacy default stream, no synchronisation
void launch_robin_tol(int n, const double* sigma, SweepReadback* d_sweep, const RobinTolRule& R, int refused_prev, unsigned long long* scratch,
                      double* d_tol);
// the calibration (AERO_ROBIN_CALIBRATE): d_sweep->calib_dnu = max_f |nu_f - nu_ref_f| (the bits' atomicMax, zeroed first; NaN ignored)
void launch_calib_dnu(int n, const double* nu, const double* nu_ref, SweepReadback* d_sweep);

}  // namespace couple
