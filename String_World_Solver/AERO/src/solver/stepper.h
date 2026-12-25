#pragma once
// The time stepper: math spec §6 (outer loop), §7 (subproblem), §15 (termination).
// M1 runs the elastic-only path (no contact system attached); M2+ attach the contact stage.
#include "scene/scene.h"
#include <vector_types.h>   // double3 / float3 for the device accessors, without the CUDA API wrappers
#include <Eigen/Core>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace cs {

// The precision policy of core/typedef.cuh, restated so that host-only consumers of this header
// do not pull in the CUDA API wrappers; identical aliases are allowed.
#ifdef CS_USE_DOUBLE
using real = double;
using real3 = double3;
#else
using real = float;
using real3 = float3;
#endif

struct StepStats {
    int frame = 0;
    int outer_iters = 0;        // k at termination
    int inner_newton = 0;       // Newton steps summed over the outer iterations
    int line_search_halvings = 0;
    int pcg_iters_total = 0;
    int pcg_fused_solves = 0;    // S7 9.4: PCG solves on the fused kernel acceleration.cg chose (S7 S3: the kernel's own word)
    int pcg_unfused_solves = 0;  // ... and those meant for it that took the graph path (the occupancy check failed) or another kernel;
                                 // S7 phase 2 Task 7 (P2-RA16): also a Newton step meant for the factor that ran without one (a swap
                                 // point reached with a failed job: "the factor absent when expected", section 3.3)
    int pcg_factor_solves = 0;   // S7 phase 2 Task 7 (P2-RA16): the PCG solves on the factor path (not a stats.csv or ledger column)
    double pcg_iters_avg = 0.0;
    int pairs_pt = 0, pairs_ee = 0, pairs_ph = 0;   // |C| by type at the end of the step
    // candidates is summed over the outer iterations of a step and reaches 7.6e8 on the animal
    // well and 5.8e8 on the teaser probe, so it needs 64 bits; the other three are bounded by |C|.
    long long candidates = 0;
    int hits = 0, kept = 0, removed = 0;
    int ccd_filtered = 0;
    long long prescribed_hits = 0; // CCD hits between prescribed-only primitives, summed over the step (IS §5.x diagnostic)
    int outer_continued = 0;    // outer iterations continued past β ≤ ε by the increment-velocity rule (MS §15.4)       // CCD passes repeated with the tie filter at report time (hit storage cap, IS §12.3 item 15)
    double alpha_min = 1.0, alpha_mean = 1.0;
    double beta_final = 0.0;
    double mu = 0.0;
    int stall_adaptations = 0;
    double gpu_mem_mb = 0.0;    // device memory in use at the end of the step (cudaMemGetInfo, device-wide)
    // energy and time_ms are filled by commit()'s step-end readback (S7 S1): NaN and 0 between a solve() and the commit, and
    // step() commits at its end
    double energy = 0.0;        // final incremental potential value (free DOFs) of the step's last solve
    double max_penetration = 0.0; // debug sweep, 0 when disabled
    double time_ms = 0.0;       // GPU-event milliseconds: the last solve's plus the commit's own
    std::map<std::string, double> stage_ms; // per-stage timings for the CSV
    bool hit_iteration_cap = false;
};

class ContactSystem;
class WallTerm;
class NewtonSequence;   // solver/newton_device.cuh (nvcc translation units)
struct FactorSources;   // linsys/shell_factor.h (S7 phase 2 Task 6)
class ShellFactor;      // linsys/shell_factor.h (S7 phase 2 Task 7)
class RefactorRule;     // linsys/shell_factor.h (S7 phase 2 Task 7)

// S7 phase 2 Task 7 (spec 7.2, section 9.3's shell_preconditioner, P2-RA15): the shell's PCG preconditioner
enum class ShellPreconditioner { BlockJacobi, Factor };

class Stepper {
public:
    explicit Stepper(const Scene& scene);
    ~Stepper();
    Stepper(const Stepper&) = delete;
    Stepper& operator=(const Stepper&) = delete;

    // Advance one time step of h (MS §6; simulation.dt unless set_step changed it). Prescribed
    // targets, the held mask and the sphere radii are evaluated on the stepper's path
    // (set_time_based): by the frame counter for a scene given in frames, at t + h for one given in
    // seconds. Saves nothing; throws std::logic_error while a step is open (see solve()).
    void step();

    // ---- the re-solvable step (S3 §3.3, P2; CM §6.3) ----
    // step() == solve() + commit(), bit for bit, on either path. A step is open from its first
    // solve() to commit() or discard().
    // solve(): MS §6 without §14. The solved state is left in the anchor (device_x_solved(),
    // positions()); x^n, v^n, the frame counter and the time are unchanged. The first solve() of a
    // step estimates μ and then saves the contact set (pairs, multipliers, inactivity counters),
    // d_hat, the stall adaptation count, this μ and the sphere anchor radii, takes the friction
    // snapshot and builds the trees' structure. A later solve() of the open step restores d_hat,
    // the stall count and μ (no re-estimate: μ is a function of x^n, h, the masses and the
    // materials), keeps the contact set the previous solve left (resolve_warm) or restores the
    // saved one, restarts the anchor and x̂ at x^n (x̂ at the previous solve's anchor under
    // resolve_from_iterate), refits the trees and keeps the friction snapshot: every solve of a
    // step sees the same friction problem. The step is open as soon as solve() is entered, so
    // discard() works after a solve() that threw.
    void solve();
    // Closes the step with the last solve: x^n and v^n advance (k_finish, MS §14), the frame
    // counter and the time advance; the contact set stays as the last solve left it. Throws
    // std::logic_error when there is no completed solve to commit.
    void commit();
    // S7 D1, P2 (the plan's Task 16): commit() split around its one synchronisation, so that the coupled driver's step readback
    // completes the shell's too: commit_enqueue() is commit() up to and including the copies of its step-end readback into the
    // stepper's pinned buffer (the step is closed on the host: the frame, the time and the open flag have moved; nothing
    // synchronises); the caller then synchronises the legacy default stream (cudaStreamSynchronize(0)) and calls commit_finish():
    // the wall term's deferred check, the step's energy, the debug sweep's line and the event times. commit() is the two with the
    // synchronisation between them, the same statements in the same order. commit_finish() without a commit_enqueue() before it
    // throws std::logic_error.
    void commit_enqueue();
    void commit_finish();
    // Closes the step without committing: everything the first solve() saved is put back,
    // x_anchor = x̂ = x^n (positions() returns x^n), the spheres sit at their x^n radius and the
    // restored set is relinearized at x^n. The next solve() is the first of a step again (it
    // re-estimates μ and retakes the friction snapshot). Throws std::logic_error when no step is
    // open.
    void discard();
    bool step_open() const;
    // How a later solve() of the open step starts. true (default): from the contact set and the
    // multipliers the previous solve left (their inactivity counters advance with every solve);
    // false: from the set saved at the first solve. discard() restores the saved set either way.
    void set_resolve_warm(bool warm);
    // true: a later solve() starts x̂ at the previous solve's anchor on the free, not held rows
    // (CM §6.3's option; S7 section 7.1, acceleration.sweep_start "iterate"); false (default): at x^n.
    void set_resolve_from_iterate(bool on);
    bool resolve_from_iterate() const;

    // ---- test-only (S7 phase 2 Task 1: the sweep crosscheck, spec section 3.4's 7.1 row, and test_couple_warm_sweeps) ----
    // Within an open step after a completed solve(): the anchor (the completed solve's state, which the next later solve reads as
    // its start under resolve_from_iterate) into a member buffer, and the contact set into ContactSystem slot 1 (slot 0, the step's
    // saved set, untouched); with them the solve's final energy parts, its statistics and its event count. restore puts them all
    // back, so that the next solve() starts from the same inputs bit for bit (d_hat, the stall count and mu come from the step's
    // first solve anyway; the friction snapshot and the trees' structure are not changed by a later solve) and the step's shell
    // time counts the restored solves only. Both throw std::logic_error without an open step with a completed solve (restore:
    // without a save in the open step).
    void debug_save_solve_state();
    void debug_restore_solve_state();
    enum class ColdVariant { None, InnerPlusOne, PlainZero, PerturbedPcg };
    // The next solve() only: InnerPlusOne runs newton.inner_max_iters + 1; PlainZero runs every Newton step on the host decisions
    // with the plain PCG loop (use_graph, use_fused false) started at zero; PerturbedPcg the same path started at x0 = 1e-3 ||D b||_inf
    // xi (PcgOptions::debug_x0_rel, P2-RA3), so that PlainZero and PerturbedPcg differ by the start alone (P2-RA2). Reset to None by
    // that solve (also when it throws).
    void debug_cold_variant(ColdVariant v);
    // The last solve's final energy (the parts solve() launched into its final slot), read now (one synchronisation) and combined as
    // the commit combines them; NaN without a completed solve.
    double debug_solve_energy();

    // ---- test-only (S7 phase 2 Task 6: test_shell_factor; spec 7.2's factor sources) ----
    // The first part of a Newton step at the current x-hat (newton_step_host's statements to assemble_matrix, stepper.cu:592-616, on
    // the legacy stream) and the factor's sources then (valid until the next solve or call); the double build only. And the bending
    // system's hinge vertices (4 a hinge; empty without bending).
    FactorSources debug_factor_sources();
    std::vector<int> debug_hinge_vertices() const;

    // ---- S7 phase 2 Task 7 (spec 7.2: the factor preconditioner's path; P2-RA7 to P2-RA9, P2-RA13, P2-RA15 to P2-RA18, P2-RA24) ----
    // Before the first solve (std::logic_error after it): Factor builds the ShellFactor (the P pattern, the symbolic phase, its line
    // logged; over the cap: logged, block-Jacobi for the run) and loads the factor PCG's kernels; BlockJacobi (the default) builds
    // nothing. Throws std::logic_error in a float build (CS_USE_DOUBLE off). Under the factor every solve asks the refactor rule
    // (RefactorRule, deterministic) for its plan: a swap at a step's first solve only (the job sampled lag = 3 steps before, the host
    // waiting for a late worker), the solve's Newton steps on the factor (one in use at this h), a sample at the solve's first Newton
    // step (run directly, not captured: its D2H copies on the PCG's stream after the matrix's assembly). With a wall term (P2-RA24's
    // option, adopted by S7 phase 2 Task 8 and hard-wired; CS_FACTOR_SWEEP0=0, read once, turns it off for tests): a second factor of
    // the first's ordering without K_wall, sampled at the first wall-off solve after a request, swapped with the first; the solves with
    // the wall term off use it. The factor's PCG: Pcg's factor path, the stop in the block-Jacobi norm (R5).
    void set_shell_preconditioner(ShellPreconditioner p);
    // s7 (the driver sets it): linear_solver.graph, fused, check_interval and fused_max_rows superseded (P2-RA15): the fused kernel under
    // block-Jacobi, the factor's graph path under the factor, check_interval 8, fused_max_rows 65536, whatever the scene says
    void set_solver_selectors_superseded(bool on);
    int factor_age() const;                    // the committed attempt's (P2-RA17): its step minus the factor's sampled step; -1 when
                                               // no Newton step of the attempt used a factor
    const ShellFactor* shell_factor() const;   // null without the factor path; its stats and report
    const RefactorRule* refactor_rule() const; // null without the factor path
    // test-only: no request is served while frozen (triggers still counted; a job in flight still swaps); a request made now (counted
    // under RefactorRule::First); block-Jacobi for the next solves while on (on their intended path)
    void debug_factor_freeze(bool on);
    void debug_factor_request();
    void debug_force_block_jacobi(bool on);
    // CS_FACTOR_CROSSCHECK=1 (read once) or debug_factor_crosscheck(true): every Newton step takes the host path and its system is also
    // solved by the classic fused block-Jacobi kernel into scratch; each solve between CUDA events on the PCG's stream; the two solves'
    // order alternates Newton step by Newton step (the run's first on even crosschecked Newton steps, block-Jacobi's first on odd ones:
    // Task 15's launch-order effect, P2-RA14), the run's solution the one kept; for each, r = b - A x by the operator and rd / rd0 on the
    // host (rd = r'(D r) over the free, not held rows). The rows since the last take (cleared by the call): solve (its index in the
    // step), newton (its index in the solve), on_factor, factor_age (-1 off the factor), stale (on a factor that the rule has asked to
    // replace: a request pending or a job in flight), the iterations, converged flags, ms and rd / rd0 of each side.
    // S7 phase 2 Task 9 (folds-t9.md M3 (iv)): order, the two solves' order read from their events (0: the run's ended before
    // block-Jacobi's began; 1: block-Jacobi's first); not a column of factor_crosscheck.csv
    struct FactorCrosscheckRow { int solve, newton, on_factor, factor_age, stale, iters_run, iters_bj, conv_run, conv_bj;
                                 double ms_run, ms_bj, rd_ratio_run, rd_ratio_bj; int order; };
    std::vector<FactorCrosscheckRow> take_factor_crosscheck_rows();
    void debug_factor_crosscheck(bool on);
    std::string factor_crosscheck_text() const;   // "factor crosscheck summary: N Newton steps (F on the factor); the run I_r iterations in
                                                  //  T_r ms, block-Jacobi I_j in T_j ms; T_r / T_j = R" ("" without rows)
    std::string factor_stats_text() const;        // "shell factor: J jobs, F failures, W waits (T ms); the worker's factorize min / median
                                                  //  / max ms; R refactor requests by reason (first f, held h, iterations i, age a)" ("":
                                                  //  without the factor path)

    // ---- S7 phase 2 Task 9 (test-only; spec 7.2's (b2) and folds-t9.md M2, M3) ----
    // The factors' triangular solve for the next set_shell_preconditioner(Factor): ShellFactor::Config::trsv (-1 the run's: (b2) unless
    // CS_FACTOR_TRSV=spsv; 0 (b1) SpSV; 1 (b2) supernodal)
    void debug_factor_trsv(int trsv);
    // The first factor's next job fails as ShellFactor::debug_fail_next(kind) makes it (1 numerical, 2 std::bad_alloc)
    void debug_factor_fail_next(int kind);
    const ShellFactor* sweep0_factor() const;     // P2-RA24's second factor (null without it)
    int debug_last_solve_factor() const;          // the factor the last solve's Newton steps used: 0 none, 1 the first, 2 the sweep-0 factor
    // The PCG's r, z and p as its last solve left them (n_free rows each; a synchronisation)
    void debug_pcg_vectors(std::vector<real3>& r, std::vector<real3>& z, std::vector<real3>& p) const;

    // ---- time (S3 §3.4, P1; the coupled runner owns the clock) ----
    // The step size h of every later solve() and step(): h, h², the step the friction smoothing
    // eps_v·dt reads (SceneBuffers::dt) and the wall term's h; simulation.dt until the first call.
    // commit() and step() advance time() by it. Throws std::logic_error while a step is open and
    // std::invalid_argument unless h is finite and > 0. On the frame-indexed path an h other than
    // simulation.dt is refused (std::logic_error from the next solve() or step(), before the step
    // opens) when the scene has moving or held regions or sphere radius keyframes: the frame
    // counter would evaluate them at frames of simulation.dt, out of step with the clock.
    void set_step(double h);
    // true: every later solve() and step() evaluates the prescribed targets and the held mask at the
    // end of the step, t + h with t = time(), through Scene::evaluate_targets_at and held_mask_at,
    // and the sphere radii at t and t + h, so that a step of any length moves them by the time it
    // covers; false: by the frame counter, Scene::evaluate_targets(frame) and held_mask(frame), the
    // radii at frame·h and (frame + 1)·h. The default is the scene's own mode,
    // Scene::time_based(): a scene given in seconds runs on the time-based path (under cs_run too),
    // a scene given in frames on the frame-indexed one as before. Throws std::logic_error while a
    // step is open.
    void set_time_based(bool on);

    // ---- the carried impulse (S3 §3.2, P3; CM §5.1 sweep 0, §6.2) ----
    // d_I: n_free() impulses (kg m/s) in device memory, copied device to device on the default
    // stream; the stepper keeps no reference to d_I. Every later solve() and step() adds
    // h I_i / m_i to the inertia target x̃_i of each free, not held vertex with m_i > 0 (a vertex in
    // no triangle has m_i = 0 and gets none; held rows are predicted onto their targets as
    // before), the f_ext path of MS §2, until the impulse is changed or cleared; commit() and
    // discard() keep it. nullptr clears it: the buffer is zeroed and the prediction is the
    // uncoupled one again, which does not read the buffer at all.
    void set_impulse(const real3* d_I);

    // ---- the wall term (S3 §3.1, P4; CM §6.1, §6.2) ----
    // Creates the term (src/fem/wall_term.cuh) for a coupled run (the driver calls this when the scene
    // has an air section); a second call does nothing. Without it the stepper has no wall term and
    // every solve is the uncoupled one, the fused CG included (its no-wall instantiation). The
    // term enters every later solve's energy, gradient, Hessian product and preconditioner, not
    // the mu estimate; its step size is set to the stepper's h at every solve. Its walls, targets
    // and on/off switch are the driver's: set_walls, set_targets, enable through wall_term().
    void enable_wall_term();
    WallTerm* wall_term();   // null until enable_wall_term()

    int frame() const;
    double time() const;   // t (s), advanced by h by commit() (and by step())
    // Of the last solve (step() or solve()). The counts are the solve's from its end; `energy` and `time_ms` are the step's
    // end readback's (S7 S1), filled by commit() (step() commits): NaN and 0 after a solve() until then. `time_ms` is GPU-event
    // time (the last solve's interval plus the commit's own), no longer the host clock.
    const StepStats& last_stats() const;
    // The shell time of the step just committed, GPU-event milliseconds: every solve of the step and the commit (the commit's
    // own time starts at its first statement, so the driver's air work between the last solve and the commit is not counted).
    // Set by commit().
    double step_time_ms() const;
    // The contact system (null on the elastic-only path); for tests and debug hooks.
    ContactSystem* contact_system();
    const Scene& scene() const;

    // Exported state (the anchor: x^n between steps, the solved state after a solve()), all vertices.
    void positions(Eigen::Matrix3Xd& X) const;
    void velocities(Eigen::Matrix3Xd& V) const;

    // ---- device accessors (S3 §3.5, P5): read only, valid until the next call that changes the state ----
    const real3* device_x_prev() const;    // x^n (n_vertices)
    const real3* device_x_solved() const;  // the anchor after a completed solve() of the open step; x^n otherwise
    const real3* device_v() const;         // v^n (n_vertices; rewritten only by commit())
    const real* device_mass() const;       // lumped masses (n_vertices), 0 for prescribed vertices
    const int* device_held() const;        // n_free: the held mask the last solve uploaded; null without held regions
    // S7 S7: the targets and the held mask of the open step, at t + h on the time-based path (by the frame counter on
    // the frame-indexed one), evaluated and uploaded once for (t, h): a second call, a later solve()
    // of the step and the coupled driver's sheet state share them. solve() and step() call it; the driver calls it before its
    // sheet state, so that its evaluation is the stepper's. The key (t + h or the frame, h) is cleared by commit(), set_step() and
    // set_time_based(); discard() keeps it (the next solve re-reads the same step). The sphere anchor radii are not part of it:
    // a solve blends them toward the targets, so every solve starts them again.
    void prepare_targets();
    const real3* device_targets() const;   // the uploaded targets (n_vertices), valid after prepare_targets()
    const std::vector<int>& held_host() const;   // n_free: the held mask of the last prepare_targets(); empty without held regions
    int n_free() const;
    int n_vertices() const;

    // Testing hooks: total incremental potential at the current x_hat, and the elastic energy.
    double incremental_potential() const;
    double elastic_energy() const;

    // ---- the debug sweep (S7 S6; logging.debug_check_penetration) ----
    // commit() launches ContactSystem::debug_sweep_async at x^{n+1} and reads its two words with the step-end readback:
    // last_stats().max_penetration is minus the minimum distance (-1e30 without a candidate pair), and a violation logs
    // "frame F (step S): N pairs violate the minimum separation" (R8), S the 0-based index of the step just committed (the
    // coupled ledger's `step` column, cs_run's stats.csv `frame` row; equal to F, the frame counter before the commit).
    // Test-only: the asynchronous sweep at d_x and its readback (two copies, one synchronisation): returns the violations and
    // sets min_distance (1e30 without a candidate). Throws std::logic_error without a contact system or before any CCD.
    int debug_sweep_now(const real3* d_x, double& min_distance);
    // Test-only: the next commit's sweep words raised after its sweep by a one-thread kernel: `count` violations added and the
    // minimum lowered to `distance` (the step-end readback's path for a violation). Nothing happens without the sweep.
    void debug_inject_violation(int count, double distance);
    // The step (0-based, as the line names it) of the last violation line; -1 before any.
    long long last_violation_step() const;

    // ---- S7 S2 (acceleration.newton_on_device: s7 true, legacy false; the coupled driver sets it, cs_run never) ----
    // true: every later Newton step takes its decisions on the device (the acceptance test, the batched choice and its restore, the
    // halving fallback, the inversion guard's bound, the velocity test, the PCG's outcome), in the host's order with the same bits,
    // one packed readback a Newton step, its launches on the PCG's blocking stream as a graph per generation
    // (solver/newton_device.cuh's NewtonSequence); a Newton step not on the fused PCG path takes the host's decisions. false
    // (default): the host's decisions of 83a5db6, every launch on the legacy default stream.
    void set_newton_on_device(bool on);
    bool newton_on_device() const;
    // S7 S3 (acceleration.cg: "classic" false under both profiles, "pipelined" true by the key, built and not adopted; the coupled
    // driver sets it, cs_run never): the fused PCG's kernel, Chronopoulos-Gear's pipelined recurrence (true) or the classic (false,
    // the default: 83a5db6's bits), on the host path and inside the device path's graph alike (PcgOptions::pipelined)
    void set_cg_pipelined(bool on);
    bool cg_pipelined() const;
    // Test-only (Task 14's review M-1, the shell's analogue of S7 section 11.2 mode 1): before the next Newton step that is not the
    // first of its outer iteration, the PCG's partial array is reallocated larger (a pointer the captured graph holds moves, the
    // allocation epoch moves); debug_grows() counts the growths made, debug_grow_recaptures() the captures the grown Newton steps
    // made (1 each on the device path: a re-capture where an unchanged generation would have replayed; 0 on the host path)
    void debug_grow_between_replays();
    int debug_grows() const;
    int debug_grow_recaptures() const;
    NewtonSequence& newton_sequence();   // the device path's graphs: its branch switches and its counts (tests, the measurement)
    // The RMS velocity of the last accepted full increment the velocity test evaluated (MS section 7; both paths); NaN before the
    // first evaluation.
    double last_rms_v() const;
    // Test-only (S7 section 11.2 mode 2): every positional energy evaluation of the line search writes a quiet NaN into its
    // inertia part, on both paths, so that no trial is accepted and the line search runs to its halving cap.
    void debug_poison_energy(bool on);

    struct Impl;
    Impl& impl() { return *impl_; }

private:
    std::unique_ptr<Impl> impl_;
};

// Static column names of the per-step statistics CSV (io::CsvWriter), in row order.
const std::vector<std::string>& step_stats_columns();
std::vector<double> step_stats_row(const StepStats& s);

}  // namespace cs
