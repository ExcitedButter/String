#pragma once
// Preconditioned conjugate gradient on the coupled 3·n_free vector
// (doc/al-ipc-implementation-spec.md §6.6). The operator is abstract so the contact and
// friction terms can be applied matrix-free on top of the BSR matrix (§6.5).
//
// Two paths. The graph path (default) keeps the whole recurrence on the device: the CG scalars
// live in a device state struct, every kernel returns at once when the state's `done` flag is
// set, and `check_interval` iterations are captured into a CUDA graph that is replayed until
// the flag is set, with one readback per replay (§6.6 as built). The plain path is the M1
// launch loop with host reductions, kept for comparison (`graph: false`).
#include "core/typedef.cuh"
#include "core/device_buffer.cuh"
#include "linsys/bsr.cuh"
#include "linsys/pcg_fused.cuh"

#include <cuda_runtime.h>
#include <functional>
#include <vector>

namespace cs {

class FactorDevice;   // linsys/factor_device.h (S7 phase 2 Task 7: the factor preconditioner's device side)

// S7 phase 2 Task 7: the SpSV capture probe's answers (Task 6, test_spsv_capture; doc/aero-s7-measurements.md section 3.1.4 and Task 6's
// report, the implementer's run of 2026-10-27 19:19; not the JSON on disk, folds-t7.md M10): the two solves are legal in a conditional
// WHILE node's body (the factor PCG's iterations run in one); cusparseSpSV_updateMatrix takes effect in an instantiated graph without a
// re-capture (the Newton generation mixes the factor's serial anyway, so nothing relies on it); the solves are bitwise reproducible run
// to run (test_shell_factor_pcg (f) compares bit for bit)
inline constexpr bool kSpsvInWhileBody = true;
inline constexpr bool kSpsvUpdateKeepsGraph = true;
inline constexpr bool kSpsvDeterministic = true;
// P2-RA13's refused branch: inside a capture without a WHILE node, K_f passes unrolled (done-guarded; the caller continues the solve)
inline constexpr int kFactorUnrolledPasses = 12;

// S7 phase 2 Task 7 (P2-RA13): a WHILE node inside an enclosing capture. NewtonSequence implements it (linsys does not depend on
// solver/): with the stream capturing, start's kernel sets the handle's condition and a conditional WHILE node follows, whose body is
// captured once the enclosing capture ends; false when it records nothing (not capturing, or the node refused)
struct GraphWhileHost {
    virtual ~GraphWhileHost() = default;
    using CondRecorder = std::function<void(cudaStream_t, cudaGraphConditionalHandle)>;
    virtual bool capture_while(cudaStream_t s, const CondRecorder& start, const CondRecorder& body) = 0;
};

struct LinearOperator {
    virtual ~LinearOperator() = default;
    // y = A x (overwrite), x and y have n_rows entries. Every kernel of the apply must launch on
    // `stream` (the graph path captures it) and must return at once when `skip` is non-null and
    // *skip != 0 (the graph's early exit); no host synchronisation of any kind inside.
    virtual void apply(const real3* x, real3* y, cudaStream_t stream, const int* skip) const = 0;
    virtual int rows() const = 0;
    // The operator's data as POD views for the fused solve (§12.3 item 14); false when the
    // operator has no fused form, in which case the graph path is used.
    virtual bool fused_views(FusedViews&) const { return false; }
};

// The static BSR matrix alone.
struct BsrOperator final : LinearOperator {
    const BsrMatrix* A = nullptr;
    explicit BsrOperator(const BsrMatrix& m) : A(&m) {}
    void apply(const real3* x, real3* y, cudaStream_t stream, const int* skip) const override;
    int rows() const override { return A->n_rows(); }
    bool fused_views(FusedViews& v) const override;
};

// Which residual the relative tolerance applies to.
enum class PcgCriterion {
    // r^T M^-1 r <= rel_tol * r0^T M^-1 r0. This is what [Z25] and [UIPC-AL] use ("CG relative
    // error tolerance"), and it is free: the quantity is already formed every iteration for
    // beta, so no extra reduction or host readback is needed. Default, so that iteration counts
    // are comparable with the paper's.
    PreconditionedResidual = 0,
    // ||r|| <= rel_tol * ||b||. Roughly rel_tol^2 in the preconditioned metric, so it costs
    // about twice as many iterations; kept for tests that want a tightly solved system.
    AbsoluteResidual = 1,
};

struct PcgOptions {
    real rel_tol = real(1e-4);
    int max_iters = 2000;
    // Graph path: iterations per captured replay (one host readback each). Plain path: host
    // reads ||r||^2 every k iterations (AbsoluteResidual only).
    int check_interval = 8;
    PcgCriterion criterion = PcgCriterion::PreconditionedResidual;
    bool use_graph = true;
    // Fused single-kernel solve (§12.3 item 14) for systems of at most fused_max_rows rows whose
    // operator provides views; falls back to the graph path when the grid cannot be co-resident.
    bool use_fused = true;
    int fused_max_rows = 65536;
    // S7 S3 (acceleration.cg): the fused kernel's recurrence. true: Chronopoulos-Gear's pipelined CG (k_pcg_fused_pipelined,
    // pcg_fused.cu: three grid barriers an iteration, its three inner products in one reduction phase, s = A p carried and
    // recomputed every 50 iterations), built and measured and not adopted (2.9 % slower an iteration on E4's systems), selected
    // only by acceleration.cg "pipelined"; false: the classic kernel (k_pcg_fused, four barriers), both profiles' and cs_run's.
    // The fused path only: the graph and the plain paths ignore it.
    bool pipelined = false;
    // IS §5.x held free vertices: when non-null (n rows), the preconditioned residual z and the
    // residual r are zeroed at rows with held[i] != 0, so the solve is the projected system and
    // the increment there is exactly zero (the right-hand side must be zeroed there too).
    const int* held = nullptr;
    // Diagnostic: estimate the extreme eigenvalues of the preconditioned operator M^-1 A from the
    // CG coefficients (the Lanczos tridiagonal built from alpha_k, beta_k; Saad, Iterative
    // Methods, §6.7.3). Plain path: two host doubles per iteration; graph path: two device
    // histories read once at the end. The Ritz values lie inside the true spectrum, so the
    // reported kappa is a lower bound that tightens with the iteration count.
    bool estimate_spectrum = false;
    // Test-only (S7 phase 2 Task 1, the sweep crosscheck's perturbed start, P2-RA3). The plain path only (the graph and fused paths
    // ignore it): > 0 starts the solve at x0_i = debug_x0_rel * max_j |(D b)_j| * xi(i), xi(i) in [-1, 1] from a fixed hash of the
    // scalar index (splitmix64 of i, its top 53 bits), 0 on held rows; then r0 = b - A x0, z0 = D r0, the criterion relative to
    // r0'z0 as for any start. 0 (the default): x0 = 0, the plain path's iterations and residuals unchanged.
    double debug_x0_rel = 0.0;
    // S7 phase 2 Task 7 (spec 7.2's "PCG with P"): non-null, z = P_F (L L^T)^-1 P_F r by the device factor's two triangular solves, on
    // the factor's own path (never fused: prepare_async refuses it; Pcg::solve sends it to solve_factor), the stop in the block-Jacobi
    // norm whatever P (P2-RA12, R5): r'(D r) <= rel_tol r0'(D r0), D = diag_inv. The graph and fused flags do not apply.
    const FactorDevice* factor = nullptr;
};

struct PcgStats {
    int iterations = 0;
    double initial_residual = 0.0;
    double final_residual = 0.0;
    bool converged = false;
    // The solve stopped because the operator was not SPD on the vector it saw (p^T A p <= 0 or
    // r^T M^-1 r <= 0). x is the last iterate.
    bool breakdown = false;
    // sqrt(r^T M^-1 r / r0^T M^-1 r0) at exit: the quantity the PreconditionedResidual criterion
    // actually tests, and the inexact-Newton forcing term eta achieved by this solve. The
    // Euclidean initial/final_residual above are a different norm and differ from it by a
    // geometry-dependent factor, so a cap hit can only be judged by this number.
    double preconditioned_ratio = 0.0;
    bool fused = false;   // solved by the fused cooperative kernel (§12.3 item 14)
    // S7 S3: the fused kernel that ran, from its own word (PcgDeviceState::pipelined), and the residual replacements it made
    bool pipelined = false;
    int replacements = 0;
    // S7 phase 2 Task 7: solved on the factor path (preconditioned_ratio then sqrt(r'Dr / r0'Dr0), the block-Jacobi-weighted ratio),
    // and the pairs of triangular solves it ran (the passes: one an iteration, the controller's ruling of 2026-10-27 on F3)
    bool factor = false;
    int factor_pairs = 0;
    // Filled only with PcgOptions::estimate_spectrum: extreme Ritz values of M^-1 A and their
    // ratio (0 when not estimated or when fewer than two iterations ran).
    double lambda_min = 0.0, lambda_max = 0.0, kappa = 0.0;
};

// Device-resident CG state of the graph path (one struct in device memory, mirrored to pinned
// host memory once per replay).
struct PcgDeviceState {
    double rz, rz0, rz_tol, tol2, bb, pAp, alpha, beta, rr;
    int iter, done, converged, breakdown, use_rz, max_iters;
    // S7 S3, written by both fused kernels' leader: the pipelined kernel's last gamma = (r, z) and delta = (A z, z), its residual
    // replacements, and which kernel ran (1 pipelined, 0 classic; the classic writes 0 to both ints)
    double gamma, delta;
    int replacements, pipelined;
    // S7 phase 2 Task 7 (P2-RA12): the factor PCG's stop in the block-Jacobi norm, rd = r'(D r) <= rd_tol = rel_tol rd0 (use_rd 1; 0:
    // the absolute criterion rr <= tol2); the passes (pairs of triangular solves) the solve ran
    double rd, rd0, rd_tol;
    int use_rd, passes;
};

// CG coefficients -> extreme Ritz values of M^-1 A (pcg.cu); shared with the fused path.
void lanczos_extremes_public(const std::vector<double>& alphas, const std::vector<double>& betas, PcgStats& st);

class Pcg {
public:
    Pcg();
    ~Pcg();
    Pcg(const Pcg&) = delete;
    Pcg& operator=(const Pcg&) = delete;

    void resize(int n_rows);
    // Solves A x = b with the block-Jacobi preconditioner diag_inv (9 per row, row-major).
    // x is overwritten (initial guess 0). All reductions are fixed-order double sums, so a
    // given input solves to a bitwise identical x on every run (on either path; the two paths
    // differ from each other in the last bits because their partial sums fold differently).
    PcgStats solve(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt);

    // ---- S7 S2 (the S7 phase-1 plan's Task 14): the fused solve as one launch inside the Newton step's graph ----
    // The blocking stream every solve's own work runs on (created with cudaStreamDefault: it orders with the legacy default
    // stream both ways); under s7's device decisions the Newton step's launches join it (P3) and its capture starts there.
    // Load-bearing (Task 14's review M-2): its blocking flag is what orders the air's writes, which reach the shell through
    // legacy-stream operations, before the Newton step (the argument at stepper.cu's Newton step wait); do not make it
    // cudaStreamNonBlocking.
    cudaStream_t stream() const;
    // Outside any capture: true when a solve at A's counts takes the fused path (solve_dispatch's tests and the co-residency
    // test), with every array the launch needs sized; false otherwise (the caller takes the host path, which takes the graph or
    // the plain path). Remembers A's views and the grid for solve_async. Also false while CS_PCG_VERIFY or CS_PCG_CROSSCHECK is
    // set (Task 14's review M-3: the host path runs those checks; the graph cannot), said once at warn.
    bool prepare_async(const LinearOperator& A, const PcgOptions& opt);
    // The prepared fused launch on stream(): no readback, no allocation, no API call but the launch (the kernel zeroes x itself).
    // Throws std::logic_error without a successful prepare_async. The outcome is in device_state() once the launch has run.
    void solve_async(const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt);
    const PcgDeviceState* device_state() const;
    int async_blocks() const { return async_blocks_; }
    const FusedViews& async_views() const { return async_views_; }
    // Test-only (Task 14's review M-1, Stepper::debug_grow_between_replays): reallocates the fused kernels' third partial array
    // 256 entries larger than its capacity, outside any capture: its pointer moves and DeviceArray's allocation epoch with it
    void debug_grow_partials();

    // ---- S7 phase 2 Task 7 (spec 7.2; P2-RA12, P2-RA13; the controller's ruling of 2026-10-27 on F3): the factor PCG ----
    // One pass is one iteration with one pair of triangular solves: solve_permuted (y_in holds P r, scattered by the previous pass's
    // update or the prologue), z = P^T y_out with r.z, beta (0 on the first pass), p = z + beta p, A p and p.Ap, alpha, x += alpha p,
    // r -= alpha A p with r.(D r), r.r and the scatter of r, then the tests: converged when r'(D r) <= rel_tol r0'(D r0), done at
    // max_iters, the breakdown tests; the WHILE node's condition written by the last kernel on every pass. The prologue: x = 0, r = b,
    // r0'(D r0), r0.r0, the scatter, the trivial exits (b = 0: converged with no pass; a non-finite b: stopped, not converged): no solve.
    // The same double expressions as the graph path's kernels (pcg.cu). Every kernel returns at once when the state's done is set but
    // the two cuSPARSE solves, which run on (and ignore) a done pass.
    // Outside any capture: every array the factor PCG launches with sized (the graph path's, the partials, alpha's history), A's views
    // remembered (the Newton generation's counts); false without opt.factor. Throws std::invalid_argument when the factor's rows are
    // not 3 A.rows().
    bool prepare_factor_async(const LinearOperator& A, const PcgOptions& opt);
    // The factor PCG on stream() (the prologue, then the passes): inside a capture with host->capture_while true, a WHILE node of single
    // passes whose last kernel sets the condition to !done on every pass; inside a capture otherwise (kSpsvInWhileBody false, or the node
    // refused), kFactorUnrolledPasses passes unrolled, the solve possibly not done (counted in factor_unrolled(), logged once: the caller
    // continues it); outside a capture (a direct run) the passes launched one at a time, the state read back after the prologue and after
    // each pass (a cudaStreamSynchronize: legal outside a capture). The outcome in device_state(). Requires prepare_factor_async.
    void solve_factor_async(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt,
                            GraphWhileHost* host);
    // The host path (solve_dispatch with opt.factor): the same kernels as its own WHILE graph, captured every call and refreshed by
    // cudaGraphExecUpdate or re-instantiated, launched once, one readback (P2-RA13); PcgStats as solve_graph's with factor true and
    // preconditioned_ratio sqrt(rd / rd0).
    PcgStats solve_factor(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt);
    // folds-t7.md F1: the factor PCG's kernels loaded (cudaFuncGetAttributes) before any capture and before the first Newton step that
    // uses them (CUDA's lazy module loading serialises a kernel's first launch behind the running work); the stepper calls it when it
    // builds the factor. The operator's apply kernels are loaded by their own first launch.
    static void preload_factor_kernels();
    int factor_unrolled() const { return factor_unrolled_; }
    // S7 phase 2 Task 9 (test-only, folds-t9.md M2): r, z and p as the last solve left them (the system's rows each; a synchronisation)
    void debug_vectors(std::vector<real3>& r, std::vector<real3>& z, std::vector<real3>& p) const;

private:
    // The path selection (fused -> graph -> plain). solve() wraps it with the optional
    // CS_PCG_VERIFY cross-check against the plain loop.
    PcgStats solve_dispatch(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x,
                            const PcgOptions& opt);
    PcgStats solve_plain(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x,
                         const PcgOptions& opt);
    PcgStats solve_graph(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x,
                         const PcgOptions& opt);
    // Returns false (without touching x) when the cooperative grid cannot be resident.
    bool solve_fused(const FusedViews& V, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt,
                     PcgStats& st);
    // solve_fused's three parts (S7 S2), which it calls in turn: the grid (0 when it would not be co-resident), the arrays sized
    // for it, and the cooperative launch on stream_. S7 S3: the grid is the chosen kernel's (`pipelined`: its occupancy), and
    // launch_fused launches the kernel opt.pipelined chooses, so that solve_fused and solve_async both take the choice.
    int fused_blocks(const FusedViews& V, bool pipelined);
    void reserve_fused(int blocks, int max_iters);
    void launch_fused(const FusedViews& V, int blocks, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt);
    // S7 S3 (CS_PCG_CROSSCHECK=1, P-R10): the other fused kernel on the same system into xcheck_, its iteration count, the
    // relative difference of the two iterates and both kernels' GPU times (own_ms: the run's own launch, events) logged and added
    // to the process-wide tally (pcg_crosscheck.h); x and st untouched
    void crosscheck_fused(const FusedViews& V, const real* diag_inv, const real3* b, const real3* x, const PcgOptions& opt,
                          const PcgStats& st, float own_ms);
    // |a - ref| / |ref| (|a - ref| when ref = 0) over n rows: CS_PCG_VERIFY's k_diff3 and reduce_sum_sq (pcg.cu), into xcheck_d_
    double relative_difference(const real3* a, const real3* ref, int n);
    void capture_block(const LinearOperator& A, const real* diag_inv, real3* x, int n, int k_iters);

    int n_ = 0;
    DeviceArray<real3> r_, z_, p_, Ap_;
    DeviceArray<real3> s_;   // S7 S3: the pipelined kernel's s = A p (its w = A z is Ap_, which it uses for nothing else)
    DeviceArray<real3> verify_x_, verify_d_;   // CS_PCG_VERIFY scratch
    DeviceArray<real3> xcheck_, xcheck_d_;     // CS_PCG_CROSSCHECK scratch: the other kernel's x and the difference
    DeviceArray<double> scratch_;
    // graph path
    cudaStream_t stream_ = nullptr;
    cudaGraphExec_t exec_ = nullptr;
    PcgDeviceState* d_state_ = nullptr;
    PcgDeviceState* h_state_ = nullptr;   // pinned
    DeviceArray<double> part_a_, part_b_, part_c_;  // block partials (the fused kernel needs a third: see pcg_fused.cu)
    DeviceArray<double> alpha_hist_, beta_hist_;
    int part_blocks_ = 0, part_chunk_ = 0;
    const int* held_ = nullptr;   // the held mask of the solve being captured
    // S7 S2: what prepare_async found for solve_async
    FusedViews async_views_;
    int async_blocks_ = 0;
    bool async_ready_ = false;
    // S7 phase 2 Task 7: the factor PCG's launch parameters (by value: a WHILE node's body is captured after the enclosing capture
    // ends, when the caller's frame is gone), its partials, the host path's graph, the refused branch's count
    struct FactorLaunch {
        const LinearOperator* A = nullptr;
        const FactorDevice* F = nullptr;
        const real* D = nullptr;
        const real3* b = nullptr;
        real3* x = nullptr;
        const int* held = nullptr;
        double rel = 0.0;
        int use_rd = 1, max_iters = 1, n = 0;
    };
    FactorLaunch factor_launch(const LinearOperator& A, const real* diag_inv, const real3* b, real3* x, const PcgOptions& opt) const;
    void factor_prologue(const FactorLaunch& L, cudaStream_t s);
    void factor_pass(const FactorLaunch& L, cudaStream_t s, cudaGraphConditionalHandle h, int use_handle);
    DeviceArray<double> part_rd_, part_rz_;
    cudaGraphExec_t factor_exec_ = nullptr;
    bool factor_ready_ = false;
    int factor_unrolled_ = 0;
};

}  // namespace cs
