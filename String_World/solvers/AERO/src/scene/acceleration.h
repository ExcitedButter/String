#pragma once
// S7 section 9.3 and section 3.6: the two profiles and the acceleration settings a coupled run uses. The scene's "acceleration"
// section (cs::AccelerationDesc, every key optional) is resolved against the runner's profile: s7 is aero_run's default
// (couple::CoupledRunOptions::profile), legacy cs_run's and every key's meaning at 83a5db6; the scene's "profile" key (or aero_run's
// --profile, which sets it) wins over the runner's. Each key the scene leaves out takes its profile's default:
//
//   key           s7       legacy   (section 9.3)
//   profile       "s7"     "legacy"
//   step_policy   "cfl"    "legacy"  ("h0": h = dt / ceil(dt / coupling.h0) fixed, section 5.6)
//   overshoot     1.25     1.25      (f_o of section 5.1; read by the CFL policy only)
//   cfl           0.5      0.5       (C of section 5.1, the fallback section 5.8's gate adopted: 1.0 and 0.75 failed it; read by the
//                                     CFL policy only: the legacy policy steps at air.driver.cfl)
//   substeps      1        1         (N_sub; 1 until phase 3b's window is built)
//   air_cg_graph  true     false     (section 6.1 A4: the air's CG as a captured graph with the stop on the device, x and the
//                                     iterations the loop's bit for bit; legacy: the loop CG of 83a5db6; S7 plan Task 7)
//   newton_on_device true  false     (section 6.2 S2: the Newton step's decisions on the device and its launches as a graph, the
//                                     states and energies the host decisions' bit for bit; legacy: 83a5db6's host decisions;
//                                     S7 plan Task 14)
//   cg            "classic" "classic" (section 6.2 S3: the fused PCG's kernel, the classic recurrence, 83a5db6's, or "pipelined",
//                                     Chronopoulos-Gear's, built and measured in S7 plan Task 15 and not adopted (2.9 % slower an
//                                     iteration on E4's systems; the controller's ruling of 2026-10-23), selectable by the key; any
//                                     other value refused naming the two)
//   sweep_start   "iterate" (*)      (section 7.1, R13: where a later shell solve of a step starts: "iterate", x-hat at the previous
//                                     solve's anchor, the anchor restarting at x^n, mu, d-hat, the friction snapshot and the stall
//                                     state frozen per step; "cold", at x^n, 83a5db6's; sweep 0's solve is cold either way; any other
//                                     value refused naming the two. (*) legacy: the scene's coupling.resolve_from_iterate, "cold"
//                                     without a coupling section. S7 phase-2 plan Task 1, P2-RA1)
//   relax         1.0      1.0       (section 7.4, R12: the consensus's over-relaxation alpha in (0, 2), the regular sweeps' datum
//                                     from xi = nu + alpha (N v - nu); 1.0 runs phase 1's kernel, its bits. Measured by phase 2
//                                     Task 2's matrix, doc/aero-s7-measurements.md section 3.1.1: R12's fallback to the measured best,
//                                     1.0 - alpha 1.3, 1.5, 1.7 took more sweeps on E4, and 1.5 and 1.7 capped most of its steps)
//   anderson      3        0         (section 7.4: Anderson acceleration's memory m, 0 (off) to 3, of the sweeps on z = (nu, J / beta);
//                                     3 under s7 as measured by phase 2 Task 2's matrix, section 3.1.1: the fewest sweeps on E4)
//   probe_tol     1e-4     1e-6      (section 7.5: the probe's three solves' relative tolerance; S7 plan phase 2 Task 5)
//   probe_stream  false    false     (section 7.5's measured option, P-RB13: under R0 (beta.rule sheet_mass) with air_cg_graph, the
//                                     probe on the air's own non-blocking stream beside sweep 0's shell solve, joined before the
//                                     carry's fold and sweep 0's Robin solve; s7's default the measurement's decision, S7 plan phase 2
//                                     Task 5b; the reference algebra refuses it, P-RB20)
//   robin_tol     1e-6     1e-6      (section 7.3 (ii): a number in (0, 1e-2] for every Robin solve, or "adaptive", the per-sweep rule on
//                                     the device (sweep 0 at 1e-4; a regular sweep at min(1e-3, max(1e-6, 0.1 r / S_sigma)); the stop test
//                                     ends a step only on a sweep whose tolerance met the guard, P-RB3), kept as the measured option; s7's
//                                     1e-6 the calibration's decision, S7 plan phase 2 Task 3, the measurements' section 3.1.2; the
//                                     reference algebra refuses anything but 1e-6)
//   robin_warm    true     false     (section 7.3 (i): the Robin solves warm-started (x0 the previous solve's, sweep 0's the previous
//                                     commit's x sampled) and the commit from the last Robin solve's x; the reference algebra refuses it)
//   mg_level_iters 2       1         (section 7.3 (iii): the air's multigrid preconditioner for every solve, P-RB10 - the red-black
//   mg_cycle      "V"      "V"        pairs a level (>= 1), the cycle "V" only ("W", P-RB11's, refused: not symmetric on the composite grid,
//                                     its PCG can fail; the measured option through the test hooks, S7 plan phase 2 Task 4), the coarsest
//   mg_coarsest_iters 10   10         level's sweeps (even, >= 2); s7's (2, "V", 10) S7 plan phase 2 Task 4's measurement (the
//                                     measurements' section 3.1.3: robin_ms + commit_ms 14 % below (1, V, 10) on E4), legacy 83a5db6's
//                                     (1, "V", 10); the banner's "mg 2V10")
//   shell_preconditioner "auto" "block_jacobi" (section 7.2, R5; S7 plan phase 2 Task 7, P2-RA15: "auto" resolves through
//                                     kShellFactorAdopted below, the gate's decision (true since Task 9's commit); "factor", the factorization
//                                     preconditioner's path (the double build only); "block_jacobi", 83a5db6's; under s7 the key
//                                     supersedes linear_solver.graph, fused, check_interval, fused_max_rows and preconditioner: the s7
//                                     Newton step takes the fused kernel under block-Jacobi and the factor's path under the factor,
//                                     whatever the scene says; the banner's ", shell_preconditioner block_jacobi (auto)")
//
// Under the CFL policy coupling.h0 and air.driver.cfl (as the step's CFL number) are superseded (section 5.7, R5), under the h0
// policy air.driver.cfl alone (coupling.h0 is the step there), under the legacy policy nothing; coupling.resolve_from_iterate is
// superseded under s7 and wherever acceleration.sweep_start is given (R5, R13; P2-RA1); the run's banner and
// resolved_config.json name them, and the step policy's own banner line (couple::step_banner, src/couple/step_policy.h) says how.
// Under s7 linear_solver.graph, fused, check_interval, fused_max_rows and preconditioner are superseded too (section 9.3's list, R5; S7
// phase 2 Task 7, P2-RA15). The step policies themselves are the coupled driver's (src/couple); this header only resolves the settings.
// Host only, C++20 (cs_host); it includes no Cirrus header.
#include "scene/scene_desc.h"
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

namespace cs {

// S7 section 7.2's gate (spec 7.2: "The factor path becomes the s7 default (acceleration.shell_preconditioner "auto") when ..."): the
// decision, set by S7 phase 2 Task 9's commit (Task 7 built the path off by default, P2-RA23; Task 8 left it off; Task 9 adopted it, P2-RA14).
// Task 8, 2026-10-28: not adopted. E4's first 0.2 s, paired in process under the protocol (P2-RA14): R = 3.821, 3.817 against 0.67
// (T_r 10.09, 10.07 ms against T_j 2.640, 2.639 ms a Newton step: 3.22 iterations at 3.13 ms, (b1)'s pair of SpSV, against 110.0 at
// 24.0 us); nnz(L) 1,571,061 (ND by height); the worker 103 ms a factorization (factorize 93), 0 waits in 40 swaps; 1.4 % of the
// Newton steps on a stale factor, 0.2 % absent. With the sweep-0 factor (P2-RA24, adopted): T_r 8.860, 8.855 ms, R 3.365, 3.358. One
// pass alone exceeds 0.67 T_j, so (b1) cannot pass on E4; Task 9's (b2) may set it.
// Task 9, 2026-10-28: adopted with (b2), the supernodal triangular solve (spec 7.2; ND, P2-RA22). E4's first 0.2 s, paired in process
// under the protocol: R = 0.3415, 0.3410 against 0.67 (T_r 0.901, 0.898 ms against T_j 2.637, 2.633 ms a Newton step: 2.86 iterations
// at 315 and 314 us, (b2)'s pair of solves 249 us, against 109.8 and 109.7 at 24.0 us; the window's block-Jacobi 194.5 iterations, T_r
// / 4.67 ms = 0.193, 0.192); the sweep-0 factor in; 0 waits in 16 swaps a run (both factors); 1.4 % of the Newton steps on a stale
// factor, 0.2 % absent. E4's window: the shell 27.0 ms a step on the factor against 95.0 on block-Jacobi (p2/t9/e4_40f_factor, _jacobi).
inline constexpr bool kShellFactorAdopted = true;

enum class Profile { S7, Legacy };
enum class StepPolicyKind : int { Legacy = 0, Cfl = 1, H0 = 2 };   // the ledger's step_policy code (section 9.4)

struct AccelerationSettings {
    Profile profile = Profile::Legacy;
    StepPolicyKind step_policy = StepPolicyKind::Legacy;
    double overshoot = 1.25;
    double cfl = 1.0;   // the profile (resolve_acceleration: 0.5) is the source of truth; this initializer is kept because a default-built
                        // settings reads it: test_couple_step_policy's (b), (c) and (d) step at C = 1.0 with it (S7 phase 1's final review)
    int substeps = 1;
    bool air_cg_graph = false;   // section 6.1 A4 (s7 true)
    bool newton_on_device = false;   // section 6.2 S2 (s7 true)
    bool cg_pipelined = false;       // section 6.2 S3: acceleration.cg "pipelined" true, "classic" false (both profiles' default)
    // section 7.1: every later shell solve of a step starts x-hat at the previous solve's anchor (true) or at x^n (false). Resolved:
    // the key when given; absent, s7 true, legacy the scene's coupling.resolve_from_iterate (false without a coupling section). Under
    // s7, and whenever the key is given, "coupling.resolve_from_iterate" joins `superseded` (S7 phase-2 plan Task 1, P2-RA1)
    bool sweep_iterate = false;
    // section 7.4, R12 (S7 phase-2 plan Task 2, P2-RC1, P2-RC5): the regular sweeps' relaxed datum xi = nu + alpha (N v - nu) (alpha
    // exactly 1.0: phase 1's kernel and bits) and Anderson's memory (0: off). Resolved: the key when given; absent, relax 1.0 under
    // both profiles, anderson s7 3, legacy 0 (measured by phase 2 Task 2's matrix, doc/aero-s7-measurements.md section 3.1.1)
    double relax = 1.0;
    int anderson = 0;
    double probe_tol = 1e-6;   // section 7.5 (s7 1e-4; legacy 1e-6, 83a5db6's)
    bool probe_stream = false;   // section 7.5's measured option (S7 phase 2 Task 5b; both profiles false until its measurement decides)
    // section 7.3 (S7 phase 2 Task 3): the Robin solves' tolerance, the per-sweep rule (robin_tol_adaptive: sweep 0 at 1e-4, a regular sweep
    // at min(1e-3, max(1e-6, eta r / S_sigma)), the stop guard) or the fixed robin_tol on every Robin solve; robin_warm, the Robin solves
    // and the commit warm-started. The legacy values: a default-built settings (test_couple_step_policy's) behaves as 83a5db6
    bool robin_tol_adaptive = false;
    double robin_tol = 1e-6;
    bool robin_warm = false;
    // section 7.3 (iii) (S7 phase 2 Task 4): the air's multigrid for every solve (P-RB10), the level smoothing's red-black pairs, the W-cycle
    // or the V-cycle, the coarsest level's sweeps; resolved s7 2, V, 10, legacy 1, V, 10, mg_cycle_w never true ("W" refused by the parser
    // and resolve_acceleration); the initializers 83a5db6's 1, V, 10 (a default-built settings behaves as 83a5db6)
    int mg_level_iters = 1;
    bool mg_cycle_w = false;
    int mg_coarsest_iters = 10;
    // section 7.2 (S7 phase 2 Task 7, P2-RA15): the shell's preconditioner resolved, true the factor ("factor"; "auto" with
    // kShellFactorAdopted), false block-Jacobi ("block_jacobi"; "auto" without it; absent under legacy); the key as given ("" absent)
    bool shell_factor = false;
    std::string shell_preconditioner_given;
    std::vector<std::string> superseded;                       // the scene keys this run supersedes (section 9.3, R5), names only
    std::vector<std::pair<std::string, std::string>> overrides;  // the --set pairs in force, for the banner and resolved_config.json
};

Profile profile_from_name(const std::string& name);     // "s7" | "legacy"; std::invalid_argument otherwise
const char* profile_name(Profile p);
const char* step_policy_name(StepPolicyKind k);         // "legacy" | "cfl" | "h0"

// The settings in force: the scene's acceleration section (desc.acceleration, absent from every committed config) over the
// profile's defaults, the profile being the scene's "profile" key when it has one and runner_default otherwise. `overrides` is left
// empty (the runner sets it to its --set pairs). Throws std::invalid_argument for a profile, step_policy or cg name, or a relax or
// anderson value, the parser would have refused.
AccelerationSettings resolve_acceleration(const SceneDesc& desc, Profile runner_default);

// resolved_config.json's "acceleration" block: profile, step_policy, cfl, overshoot, substeps, air_cg_graph, newton_on_device, cg ("pipelined" | "classic"),
// shell_preconditioner (the resolved "factor" | "block_jacobi", phase 2 Task 7),
// sweep_start ("iterate" | "cold"), relax, anderson (phase 2 Task 2), probe_tol (Task 5), probe_stream (Task 5b), robin_tol ("adaptive" | the
// number) and robin_warm (Task 3), mg_level_iters, mg_cycle ("V") and mg_coarsest_iters (Task 4), and two bookkeeping keys, _superseded
// (an array of the superseded keys' names) and _overrides (an array of [key, value] pairs, the values as given on the command line).
// The bookkeeping keys start with '_', which the scene's parser skips as comments, so that the file re-parses as a scene: the run's
// settings come back as an acceleration section of the block's keys (the profile written out, and the --set values already applied to
// the rest of the file). A later key added to the block keeps the rule: a section key as the parser reads it, or '_' in front.
nlohmann::json acceleration_to_json(const AccelerationSettings& s);

// the run's banner line: "acceleration: profile s7, step_policy cfl, cfl 0.5, overshoot 1.25, substeps 1, air_cg_graph true, newton_on_device true, cg classic,
// sweep_start iterate, relax 1, anderson 3; superseded: coupling.h0, air.driver.cfl, coupling.resolve_from_iterate", then "; --set <key>=<value>" for each override (section 9.3: it names every superseded key; the step policy's
// line, section 5.7's, gives the values and what supersedes them)
std::string acceleration_banner(const AccelerationSettings& s);

}  // namespace cs
