#pragma once
// The coupled step (S3 §4, P7-P9, P12; CM §5.8): AeroSimulator owns the shell solver (cs::Stepper) and an AirModel and runs, per
// step, the consensus ADMM on the walls' normal speed (CM §5.1):
//
//   1 h by the step policy in force (S7 section 5; cs::AccelerationSettings::step_policy, step_policy.h):
//       cfl (the s7 profile's): one h for the run, computed at construction from the scene's speeds and the air's band,
//           h = dt / ceil(dt / h_raw), h_raw = min(C dx_b / u_ref, dx_b / (c_s U_s)) (section 5.1; the banner of section 5.7);
//       h0: h = dt / ceil(dt / coupling.h0) fixed (section 5.6, the splitting runs at a forced step);
//       legacy (the two-argument constructor's, cs_run's): S3's per-step rule, h = min(coupling.h0, the air's CFL step from the
//           previous commit (initial_dt_cfl() at the first step), dx_band / (c_s max |v^n| over the previous step's interface
//           set))   (S3 §4.2 step 1; CM §9.1; the last term from the second step on, when dx_band is known);
//     then capped by the frame boundary t_stop when the caller gives one (step(t_stop), below). h must be > 0 and finite and must
//     advance the clock (t^n + h != t^n): an h below the clock's resolution, as when the air's CFL step collapses in a runaway,
//     is refused with std::runtime_error (naming the step, h and t) before anything below happens;
//     the air's snapshot (S3 §4.6), before its begin_step, when coupling.snapshot asks for one: "always" every step,
//     "when_needed" when the a-priori bound c_s h max |v^n| > dx_band / 2 fires (the max over the previous step's interface set,
//     dx_band the previous step's, 0 before the first step: a moving sheet's first step is snapshotted), "never" none; and only
//     once the air can take it: the facade's flow-map ring is full after scene.flowmap_stride + 1 steps (the scene's air
//     section, Cirrus's default stride 5; a scene without one waits for nothing), and a refusal (std::logic_error) is caught
//     and logged once, the step going on without a snapshot
//   2 the sheet at t^n: x^n, the committed v^n on the free vertices and the scripted (x*(t^n + h) - x^n) / h on the known ones
//     (prescribed, and held at t^n + h: Scene::held_mask_at)                       (S3 P6)
//   3 air.begin_step; the walls; the added-mass probe when due (the first step, every probe_stride steps, the step after a release)
//   4 the operators N, N^T and K_t on the walls (WallOps); beta by the rule (beta.h)
//   5 J^0 = (h / h_prev) air.warm_start_J, h_prev the previous step's (at the first step, the step's first attempt's h: the
//     air's own J^0 is over it), so that a redo at h / 2 halves J^0
//   6 sweep 0: the impulse N^T J^0 in the shell's inertia target, no wall term; v^0; sigma^0 = N v^0 - J^0 / beta; Robin -> J^1, nu^1
//   7 regular sweeps k = 1..k_max: the wall term toward nu_hat = nu^k + J^k / beta; v^k; sigma = N v^k - J^k / beta; Robin ->
//     J^{k+1}, nu^{k+1}; r_p = max |N v^k - nu^{k+1}|, r_d = max |nu^{k+1} - nu^k|; stop when both <= eps_a + eps_r dv and
//     k >= min_sweeps, dv = max(max over the interface of |v^k - v^n|, h |g|)
//     (S7 7.4, phase 2 Task 2: under relax alpha the datum is sigma = nu^k + alpha (N v^k - nu^k) - J^k / beta, alpha exactly 1 phase
//     1's kernel; Anderson's mixing, when on (acceleration.anderson m >= 1), replaces (nu^{k+1}, J^{k+1}) by the mixed iterate before
//     the next sweep, after a failed stop test of a sweep k < k_max (anderson_device.cuh); r_p keeps N v)
//   8 the wall check max over the interface of |x^K - x^n|_inf <= dx_band (CM §9.2). On failure with a snapshot and fewer than
//     coupling.n_redo redos so far, the redo (S3 §4.6): stepper.discard(), air.discard(), the driver's own run state that an
//     attempt changes (the probe schedule and the added-mass carry, values and flags) put back as before the first attempt,
//     h <- h / 2 (Stepper::set_step), and steps 2-8 again (step 1 is not re-run and no new snapshot is taken; a probe that is
//     due runs again). Without a snapshot, or after n_redo redos, the step is committed and flagged
//   9 commit: v^{n+1} = v^K read before the shell commits; w_c = tau (N v^{n+1}); shell commit; air.commit(w_c) -> J_c; the
//     ledger row (ledger.h), with the step's measured CFL number cfl = air.driver.cfl h / dt_cfl (S7 section 5.4, every policy);
//     under the cfl and h0 policies the monitors of section 5.4 (monitors()): a cfl above C < 1 counted, a cfl above 0.5 at
//     flowmap_stride > 1 counted with the gauge's trace counts, and a cfl above 1 sets StepResult::cfl_stop with section 5.4's
//     message (the step is committed; the runner stops before the next one, coupled_run.h's kCflStop)
//
// The ledger's row of a redone step is its committed attempt's, with the redo count (ledger.h); last_attempts() has every attempt.
// A step without walls is the shell's own step (sweep 0, no Robin solve) and the air's commit. If anything throws during a step
// before the shell's commit, the shell's open step is discarded, its impulse cleared and the exception rethrown; with a snapshot
// the air's step is discarded too and the driver's run state put back, so that the step can be taken again; without one the air's
// step is left open (the facade refuses the next begin_step). A step taken again after an exception computes step 1's a-priori
// bound over the interface set of the walls built last: the failed attempt's when it got as far as building them (S3 §4.2 step
// 4), the previous step's otherwise. An exception after the shell's commit (from the air's commit, the CFL check or the ledger)
// rolls nothing back: the shell has advanced to t^n + h, and discarding the air's step alone would leave the two at different
// times; the run cannot go on. The air's CFL step must be > 0 or +inf (std::runtime_error otherwise), and a step size that cannot
// advance the clock is refused (step 1), also with std::runtime_error and before anything changes.
//
// S7 D1-D5, D7, P2 (the plan's Task 16): the algebra of steps 2-9 runs on the device under both profiles (src/couple/admm_device.cuh:
// every per-wall array a device array, the host loops as kernels in the host's operand order, the operators built from the air's device
// wall list, the ledger's sums and the next step's speed on the device). A step synchronises with the host once per regular sweep (one
// pinned copy: r_p, r_d, dv, the wall check's measure, the Robin solve's words; a failing nu check is thrown there with the air's
// message) and once at its end (one copy of the ledger's sums and counts, the air's record and the shell's step-end words); sweep 0 has
// a copy of its own only when no regular sweep follows (k_max 0, no walls). The wall check reads the last sweep's copy, so that a
// failing check discards before the shell's commit as before (P-R23). wall_sheet_mass's and WallOps::build's refusals are deferred to
// the step's end (thrown after the commit: the run cannot go on), with 83a5db6's messages. The ledger's times are GPU-event intervals at
// the host clocks' boundaries (total_ms stays the step's host clock). The values are the host algebra's bit for bit (h, the sweeps, r_p,
// r_d, dv, J, nu, w_c, J_felt, mom_err), but for the ledger's fixed-order sums (J_norm, mom_tan, m_a_trace, mom_err_bound: within n eps;
// spec section 3.4 row D1-D5). set_reference_algebra(true), test-only (S7 P-R11), runs 83a5db6's host statements instead.
//
// S7 D6 (the plan's Task 17): the committed state's sheet record (coupled_run.h's SheetRecord, sheet.csv's row) is computed on the
// device after the shell's commit (sheet_record_device.cuh) and read with the step's one readback: last_sheet_record(); the reference
// algebra forms it on the host from the downloaded state (coupled_run's sheet_record, as the runner did at 83a5db6).
#include "couple/air_model.h"
#include "couple/ledger.h"
#include "scene/acceleration.h"
#include "scene/scene_desc.h"
#include "solver/stepper.h"
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace couple {

struct SheetRecord;   // coupled_run.h: sheet.csv's record (last_sheet_record())

struct StepResult {
    int sweeps = 0;                          // regular sweeps run
    bool capped = false;                     // committed without passing the stop test (always with k_max 0)
    bool flagged = false;                    // the wall check failed; the step was committed anyway (no snapshot, or n_redo redos)
    int redo = 0;                            // redos: attempts at half the previous h after a failed wall check (S3 §4.6)
    bool snapshot = false;                   // the air's snapshot was taken before the step (the policy, S3 §4.6)
    double r_p = 0, r_d = 0, dv = 0;         // CM §5.2 at exit (k_max 0: r_p = max |N v^0 - nu^1|, r_d = 0)
    double mom_err = 0, mom_err_bound = 0;   // S3 §4.7 (the bound: 2 sum_f (beta_f + m_a,f)(eps_a + eps_r dv), as amended)
    double h = 0;                            // the step's size (the committed attempt's)
    double cfl = 0;                          // S7 5.4: the step's measured CFL number air.driver.cfl h / dt_cfl (0 in still air)
    bool cfl_stop = false;                   // S7 5.4: cfl > 1 under the cfl or h0 policy: the run stops before the next step
    std::string stop_message;                // its message (section 5.4's text)
};

// One attempt of the last step (S3 §4.6): the first at step 1's h, each redo at half the one before; the last is the one
// committed. The shell's mu as its first solve estimated it (a function of x^n and h: a redo's first solve is a first solve),
// the wall check's measure and outcome, whether it ran the added-mass probe, and the warm start J^0 it used after the h / h_prev
// rescale (host, walls() order).
struct AttemptRecord {
    double h = 0;
    double mu = 0;
    double wall_move_cells = 0;
    bool wall_check_failed = false;
    int probe = 0;
    std::vector<double> J0;
};

// One sweep of the last step, kept while set_record_sweeps(true): N v^k of sweep k's shell solve and the Robin solve's J^{k+1},
// nu^{k+1} (host, walls() order), with r_p, r_d and dv as in StepResult (sweep 0: r_d = 0).
// S7 phase 2 Task 3 (spec 7.3 (ii)): the sweep's Robin tolerance and the stop guard's verdict (sweep 0: its host tolerance, tol_ok 1; a
// fixed acceleration.robin_tol: that value, tol_ok 1), and S_sigma = max_f |sigma~_f| of the per-sweep rule (0 when the rule did not run)
struct SweepRecord {
    int k = 0;
    double r_p = 0, r_d = 0, dv = 0;
    std::vector<double> Nv, J, nu;
    double tol = 0;
    int tol_ok = 0;
    double S_sigma = 0;
};

// S7 7.4 (phase 2 Task 2, P2-RC10): one sweep's stop-test inputs, from the host's per-sweep copy (no download of its own)
struct SweepStat {
    int k = 0;
    double r_p = 0, r_d = 0, dv = 0;
};

// The last committed step's per-wall data (host, walls() order).
struct StepDetail {
    std::vector<Wall> walls;
    std::vector<double> normals;          // n_f at x^n, 3 per wall
    std::vector<double> m_f, m_a, beta;   // the sheet mass, the added mass in force (0 without an estimate), the penalty
    std::vector<uint8_t> has_m_a;         // 1 where the wall has an added-mass estimate (the probe's or carried)
    std::vector<double> J0;               // the warm start the step used, after the h / h_prev rescale
    std::vector<double> J_felt, w_c, J_c;
    int n_interface = 0;
};

// S7 phase 2 Task 1 (P2-RA2): the sweep crosscheck's summary over the later solves compared (AeroSimulator::set_sweep_crosscheck):
// the rows over the state tolerance (d_warm_cold > tol_state) and over the energy tolerance (|e_warm - e_cold| > tol_energy), the
// largest d_warm_cold / tol_state with its step and sweep, and the largest |e_warm - e_cold| / tol_energy
struct SweepCrosscheckSummary {
    long long solves = 0, over_state = 0, over_energy = 0;
    double worst_ratio = 0, worst_energy_ratio = 0;
    long long worst_step = -1;
    int worst_sweep = -1;
};
// "sweep crosscheck summary: N later solves compared, S over the state tolerance, E over the energy tolerance; the largest d / tol R
// (step s, sweep k), the largest dE / tol_E Q"; "" when nothing was compared (the coupled runner logs it at warn at every exit of
// run_coupled, its fatal handler's included, as aero_run logs cs::pcg_crosscheck_summary)
std::string sweep_crosscheck_text(const SweepCrosscheckSummary& s);
// sweep_crosscheck.csv's columns: step, t, h, sweep, d_warm_cold, d_cold_inner, d_cold_pcg, d_cold_path, tol_state, e_warm, e_cold,
// de, tol_energy, newton_warm, newton_cold, pcg_warm, pcg_cold. d is the infinity norm over every vertex of the solved positions'
// difference (m, device_x_solved()): d_warm_cold = |x(warm) - x(cold)|, d_cold_inner = |x(InnerPlusOne) - x(cold)|, d_cold_pcg =
// |x(PerturbedPcg) - x(PlainZero)| (the PCG's start alone, one path), d_cold_path = |x(PlainZero) - x(cold)| (the path's own
// difference, reported beside, not in delta_cold); tol_state = max(4 h increment_velocity_tol, 3 max(d_cold_inner, d_cold_pcg));
// e the solves' final energies (Stepper::debug_solve_energy), de = |e_warm - e_cold|, tol_energy = energy_tolerance max(1, |e_cold|)
// (the line search's acceptance scale); the Newton steps and PCG iterations of the warm and the cold solve
const std::vector<std::string>& sweep_crosscheck_columns();
// S7 phase 2 Task 7 (CS_FACTOR_CROSSCHECK=1, P2-RA14): factor_crosscheck.csv's columns beside the ledger: step, solve, newton, on_factor,
// factor_age, stale, iters_run, iters_bj, conv_run, conv_bj, ms_run, ms_bj, rd_ratio_run, rd_ratio_bj (the stepper's
// Stepper::FactorCrosscheckRow of every Newton step of the committed step's attempts; tool/aero_s7.py factorcheck reads it)
const std::vector<std::string>& factor_crosscheck_columns();

class AeroSimulator {
public:
    // Builds the scene and the stepper: time-based (Stepper::set_time_based), with the wall term (Stepper::enable_wall_term) and
    // the coupling's resolve options; hands the air the sheet (Scene::cloth_triangles over the shell's global vertex numbering,
    // those of Scene::cloth_triangle_air_mask 1: a cloth body's air_triangles, S4 Task 7; every one without the key), and logs
    // "air sheet: N of M cloth triangles coupled". Reads desc.coupling, or the defaults of S3 §5 when the scene has no coupling
    // section.
    AeroSimulator(const cs::SceneDesc& desc, std::unique_ptr<AirModel> air);
    // The same with the acceleration settings in force (S7 section 9.3: cs::resolve_acceleration of the scene against the runner's
    // profile; the coupled runner's). The two-argument form resolves the scene against the legacy profile, so that a scene without
    // an acceleration section steps as S3 built it (the tests' MockAir runs keep S3's step).
    AeroSimulator(const cs::SceneDesc& desc, std::unique_ptr<AirModel> air, const cs::AccelerationSettings& acceleration);
    ~AeroSimulator();
    AeroSimulator(const AeroSimulator&) = delete;
    AeroSimulator& operator=(const AeroSimulator&) = delete;

    // One coupled step; throws std::logic_error while the shell has a step open. t_stop, a runner's frame end (S3 §4.2 step 1:
    // the step is "capped by the frame boundary"), caps step 1's h with the rule of Cirrus's Driver: when h >= t_stop - t (up to a
    // relative 1e-6, the summed clock's round-off, which grows with t) the step ends at t_stop (h = t_stop - t, so t + h is t_stop exactly whenever
    // t >= t_stop / 2), and when 2 h >= t_stop - t it is half of what is left, so that a frame ends in two equal steps and not in a
    // full one and a sliver (whose velocities (x - x^n) / h would magnify the positions' round-off). t the stepper's time(); the
    // ledger shows such a step in its h. A t_stop that is not after time() throws std::invalid_argument before anything changes;
    // a step size that is not > 0 and finite, or that cannot advance the clock (t + h == t), throws std::runtime_error, also
    // before anything changes.
    StepResult step(std::optional<double> t_stop = std::nullopt);

    const Ledger& ledger() const;
    // S7 9.4: called once per committed step, after the ledger row is complete and before it is appended (aero_run --api-counts
    // fills the api_* columns here)
    void set_step_end_hook(std::function<void(LedgerRow&)> hook);
    void write_ledger(const std::string& csv_path);   // the ledger's rows go to this CSV from now on (and the ones kept so far)
    cs::Stepper& stepper();
    AirModel& air();
    // the shell's statistics of the last step's committed attempt: counts and times summed over its solves and the commit, the
    // contact set, mu, the stall count and the energy of its last solve (the 34-column stats.csv, one row per step); a redone
    // step's discarded attempts are not in it (the ledger's total_ms covers them, ledger.h)
    const cs::StepStats& shell_stats() const;

    void set_record_sweeps(bool on);
    const std::vector<SweepRecord>& last_sweeps() const;   // the committed attempt's sweeps
    // S7 7.4 (phase 2 Task 2, P2-RC10): the committed attempt's sweeps' stop-test inputs (sweep 0 only when it was read: k_max 0, no
    // walls, or set_record_sweeps); always kept (a few doubles a sweep); the coupled runner's sweeps.csv under CS_SWEEP_LOG=1
    const std::vector<SweepStat>& last_sweep_stats() const;
    // the last committed step's per-wall data and the last step's attempts; on the device algebra their device arrays are downloaded
    // at the first call after the step (a synchronisation; nothing in the step itself copies them)
    const StepDetail& last_step() const;
    const std::vector<AttemptRecord>& last_attempts() const;
    // S7 P-R11 (the plan's Task 16), test-only: true runs 83a5db6's host algebra of steps 2-9 (the host arrays, walls(), WallOps' host
    // calls, the air's host calls, the host clocks), false (the default) the device algebra above; the tests compare the two in one
    // process. Throws std::logic_error once a step has been taken, and (S7 7.4, P2-RC6) for true on a simulator with relax != 1 or
    // anderson != 0 (the reference algebra is 83a5db6's; the relaxed and Anderson paths are checked against the oracles' host replay);
    // (phase 2 Task 5b, Task 3; P-RB20) with probe_stream, robin_warm, robin_tol "adaptive" or a robin_tol other than 1e-6
    void set_reference_algebra(bool on);
    // S7 phase 2 Task 1 (spec section 3.4's 7.1 row, P2-RA2), test-only: from t >= t_from on (seconds, the stepper's time(); negative:
    // off, the default), every later shell solve of an attempt (its sweeps k >= 1) is solved five times from the same inputs: cold,
    // cold InnerPlusOne, cold PlainZero, cold PerturbedPcg (cs::Stepper::ColdVariant, each from debug_save_solve_state's snapshot),
    // then warm, the production solve (resolve_from_iterate as the settings give it), whose statistics and state the step keeps; the
    // four cold solves are not in the step's shell statistics. Each comparison is a row of <the ledger's directory>/
    // sweep_crosscheck.csv (sweep_crosscheck_columns(); opened at write_ledger, flushed with the ledger) and goes into the summary.
    // The constructor reads CS_SWEEP_CROSSCHECK=<t_from> once (unset: off).
    void set_sweep_crosscheck(double t_from);
    const SweepCrosscheckSummary& sweep_crosscheck_summary() const;
    // S7 phase 2 Task 3 (spec 7.3 (ii)'s calibration; the coupled runner under AERO_ROBIN_CALIBRATE = 1 or 2), test-only and untimed (its
    // downloads synchronise): on every regular sweep the air's reference solve of the sweep's Robin problem at 1e-6 first
    // (AirModel::robin_reference_device), then the solve, then max_f |nu - nu_ref|; a row of <dir>/robin_calibration.csv a regular sweep
    // (step, k, tol, tol_ok, iters, ref_iters, r_p_prev, r_d_prev, S_sigma, dv, dnu, ratio = dnu / max(r_p_prev, r_d_prev)) and of
    // <dir>/robin_calibration_steps.csv a committed step (step, sweeps, capped, J_norm, I_x, I_y, I_z = sum_f J_c,f n_f, sweep0_iters,
    // robin_iters, commit_iters); mode 2 also appends each step's walls to <dir>/robin_calibration_jc.bin (int32 step, int32 n, then n x
    // {int32 triangle, tile, cell, axis; double J_c}). mode 0 is off (the default). Throws std::invalid_argument for another mode, and
    // std::runtime_error when a file cannot be opened
    void set_robin_calibration(const std::string& dir, int mode);
    const cs::AccelerationSettings& acceleration() const;   // the settings the simulator was built with
    // S7 section 5.4's run monitors over the steps committed so far, under the cfl and h0 policies (cfl_max under every policy):
    // the largest cfl and its step; the steps above C when C < 1; the steps above 0.5 at flowmap_stride > 1 (the gauge's half-cell
    // assumption) with the trace's clamp and shared-face counts summed over them. S7 A15 (the plan's Task 11): the step limit's counts
    // (AirModel::step_limit_counts) summed over the committed steps (sums) and each field's largest single-step value (max_per_step)
    struct StepMonitors {
        double cfl_max = 0;
        long long cfl_max_step = -1;
        long long steps_over_C = 0;
        long long steps_over_half_at_stride = 0;
        long long trace_no_predecessor = 0, trace_shared_face = 0;
        StepLimitCounts sums, max_per_step;
    };
    const StepMonitors& monitors() const;
    double fixed_step() const;   // the run's h under the cfl and h0 policies; 0 under the legacy policy
    // S7 D6, A14 (the plan's Task 17): the ledger's CSV rows are buffered (Ledger::append writes without a flush); the runner flushes
    // them once a frame, at a stop, at exit and in its fatal handler
    void ledger_flush();
    // S7 D6 (the plan's Task 17): the sheet record of the last committed step's state x^{n+1}, v^{n+1} over the free vertices (the
    // device record of the step's readback: the centre and velocity within 1e-12 relative of sheet_record's, speed_max and finite
    // exactly its values); before the first step a default SheetRecord (zeros, finite)
    const SheetRecord& last_sheet_record() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace couple
