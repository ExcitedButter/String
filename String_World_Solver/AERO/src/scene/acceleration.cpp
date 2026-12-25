// acceleration.cpp - S7 section 9.3: the profiles' defaults. See acceleration.h.
#include "scene/acceleration.h"
#include <cstdio>
#include <stdexcept>

namespace cs {

Profile profile_from_name(const std::string& name) {
    if (name == "s7") return Profile::S7;
    if (name == "legacy") return Profile::Legacy;
    throw std::invalid_argument("acceleration: profile '" + name + "' (s7, legacy)");
}

const char* profile_name(Profile p) { return p == Profile::S7 ? "s7" : "legacy"; }

const char* step_policy_name(StepPolicyKind k) {
    switch (k) {
        case StepPolicyKind::Cfl: return "cfl";
        case StepPolicyKind::H0: return "h0";
        default: return "legacy";
    }
}

static StepPolicyKind step_policy_from_name(const std::string& n) {
    if (n == "cfl") return StepPolicyKind::Cfl;
    if (n == "h0") return StepPolicyKind::H0;
    if (n == "legacy") return StepPolicyKind::Legacy;
    throw std::invalid_argument("acceleration: step_policy '" + n + "' (cfl, legacy, h0)");
}

AccelerationSettings resolve_acceleration(const SceneDesc& desc, Profile runner_default) {
    const AccelerationDesc a = desc.acceleration.value_or(AccelerationDesc{});
    AccelerationSettings s;
    s.profile = a.profile ? profile_from_name(*a.profile) : runner_default;
    const bool s7 = s.profile == Profile::S7;
    s.step_policy = a.step_policy ? step_policy_from_name(*a.step_policy) : (s7 ? StepPolicyKind::Cfl : StepPolicyKind::Legacy);
    s.overshoot = a.overshoot.value_or(1.25);
    // C: 0.5, the fallback S7's gate adopted (section 5.8 item 4): C = 1.0 and 0.75 failed it, cause (b) (the glide's landing and, at
    // 1.0, V4's splitting order; no section 5.4 stop), doc/aero-s7-measurements.md section 2.1
    s.cfl = a.cfl.value_or(0.5);
    s.substeps = a.substeps.value_or(1);
    s.air_cg_graph = a.air_cg_graph.value_or(s7);   // section 6.1 A4: the CG graph under s7, the loop under legacy (P-R4)
    s.newton_on_device = a.newton_on_device.value_or(s7);   // section 6.2 S2: the device decisions under s7, the host's under legacy (P-R4)
    if (a.cg && *a.cg != "pipelined" && *a.cg != "classic")
        throw std::invalid_argument("acceleration: cg '" + *a.cg + "' (expected \"pipelined\" or \"classic\")");
    // section 6.2 S3: the classic fused CG under both profiles — the controller's ruling of 2026-10-23 on Task 15's measurement: the
    // pipelined kernel was built and measured and not adopted (2.9 % slower an iteration on E4's systems, doc/aero-s7-measurements.md
    // section 2.2); it stays selectable by the key
    s.cg_pipelined = a.cg ? *a.cg == "pipelined" : false;
    // S7 section 7.1, R13 (phase 2 Task 1): the warm-started sweeps under s7; under legacy the scene's coupling.resolve_from_iterate
    // (83a5db6's algorithm selector), unless the key is given
    if (a.sweep_start && *a.sweep_start != "iterate" && *a.sweep_start != "cold")
        throw std::invalid_argument("acceleration: sweep_start '" + *a.sweep_start + "' (expected \"iterate\" or \"cold\")");
    const bool from_config = desc.coupling ? desc.coupling->resolve_from_iterate : false;
    s.sweep_iterate = a.sweep_start ? *a.sweep_start == "iterate" : (s7 ? true : from_config);
    // section 7.4, R12 (phase 2 Task 2): measured by phase 2 Task 2's matrix, doc/aero-s7-measurements.md section 3.1.1 - relax 1.0
    // under both profiles (R12's fallback to the measured best: alpha 1.3, 1.5 and 1.7 took more sweeps on E4, 1.5 and 1.7 capped most of
    // its steps; 1.0 is phase 1's kernel, 83a5db6's datum), Anderson's memory 3 under s7 (the fewest mean sweeps on E4, admissible at
    // every V4 sigma_s), off under legacy
    s.relax = a.relax.value_or(1.0);
    s.anderson = a.anderson.value_or(s7 ? 3 : 0);
    s.probe_tol = a.probe_tol.value_or(s7 ? 1e-4 : 1e-6);   // section 7.5, R20
    // section 7.5's measured option (phase 2 Task 5b, P-RB13): off under both profiles until the measurement decides (Step 7)
    s.probe_stream = a.probe_stream.value_or(false);
    // section 7.3 (phase 2 Task 3, section 9.3): robin_tol 1e-6 under both profiles, as section 7.3's calibration fixed it (the measurements'
    // section 3.1.2: C = {1e-6}; "adaptive" took 6.91 sweeps a step on E4 against 1e-6's 4.05, 181 steps capped; 1e-5 an inexactness ratio up
    // to 0.40 > 0.1); the key's word or number over either profile; robin_warm true under s7, false under legacy (83a5db6's)
    if (a.robin_tol_rule && *a.robin_tol_rule != "adaptive")
        throw std::invalid_argument("acceleration: robin_tol '" + *a.robin_tol_rule + "' (expected \"adaptive\" or a number in (0, 1e-2])");
    s.robin_tol_adaptive = a.robin_tol_rule.has_value();
    s.robin_tol = a.robin_tol_value.value_or(1e-6);
    s.robin_warm = a.robin_warm.value_or(s7);
    // section 7.3 (iii) (phase 2 Task 4, section 9.3): the multigrid (2, "V", 10) under s7 - the variants' measurement, the measurements'
    // section 3.1.3: two red-black pairs a level took robin_ms + commit_ms on E4's first 0.2 s from 39.01 to 33.55 ms a step (14.0 % below
    // (1, V, 10) on the same binary, both windows idle; 5.97 Poisson iterations a Robin solve against 11.01 at 1.35x the time an iteration);
    // (1, V, 20) and the W-cycles screened out - and 83a5db6's (1, "V", 10) under legacy; the keys over either profile
    // mg_cycle "V" only (the controller's ruling on Task 4's hand-back, as the parser): the W-cycle of P-RB11 is not symmetric on the
    // composite grid and its PCG can fail to converge; it stays the measured option through the test hooks (AirSolver::set_multigrid)
    if (a.mg_cycle && *a.mg_cycle != "V")
        throw std::invalid_argument("acceleration: mg_cycle '" + *a.mg_cycle + "' (expected \"V\"; W is not accepted, S7 phase 2 Task 4)");
    s.mg_level_iters = a.mg_level_iters.value_or(s7 ? 2 : 1);
    s.mg_cycle_w = false;   // the field and the driver's `mg_cycle_w ? 1 : 0` kept: a resolved setting is never the W-cycle
    s.mg_coarsest_iters = a.mg_coarsest_iters.value_or(10);
    if (s.mg_level_iters < 1)
        throw std::invalid_argument("acceleration: mg_level_iters " + std::to_string(s.mg_level_iters) + " (expected >= 1)");
    if (s.mg_coarsest_iters < 2 || s.mg_coarsest_iters % 2 != 0)
        throw std::invalid_argument("acceleration: mg_coarsest_iters " + std::to_string(s.mg_coarsest_iters) + " (expected an even integer >= 2)");
    if (!(s.relax > 0.0 && s.relax < 2.0)) throw std::invalid_argument("acceleration: relax " + std::to_string(s.relax) + " (expected (0, 2))");
    if (s.anderson < 0 || s.anderson > 3)
        throw std::invalid_argument("acceleration: anderson " + std::to_string(s.anderson) + " (expected 0, 1, 2 or 3)");
    // section 7.2 (phase 2 Task 7, P2-RA15): the key over either profile; absent, "auto" under s7, block-Jacobi under legacy; "auto"
    // resolves through kShellFactorAdopted (the gate's decision, Task 8)
    if (a.shell_preconditioner && *a.shell_preconditioner != "auto" && *a.shell_preconditioner != "block_jacobi" &&
        *a.shell_preconditioner != "factor")
        throw std::invalid_argument("acceleration: shell_preconditioner '" + *a.shell_preconditioner +
                                    "' (expected \"auto\", \"block_jacobi\" or \"factor\")");
    s.shell_preconditioner_given = a.shell_preconditioner.value_or("");
    const std::string sp = a.shell_preconditioner ? *a.shell_preconditioner : (s7 ? "auto" : "block_jacobi");
    s.shell_factor = sp == "factor" || (sp == "auto" && kShellFactorAdopted);
    // R2, section 5.7: under the CFL policy coupling.h0 is the step only of a scene without a CFL scale, and air.driver.cfl keeps its
    // role in the air (dt_cfl, the cfl column's normalization) and in the legacy rule but no longer sets the step; under the h0 policy
    // (section 5.6) coupling.h0 is the step, and air.driver.cfl is superseded as under cfl; the legacy policy supersedes nothing. The
    // algorithm selectors of R5 (linear_solver.graph, fused, check_interval, fused_max_rows, preconditioner;
    // coupling.resolve_from_iterate) were in force in phase 1 and join the list under s7 in the task that builds the key
    // superseding them (shell_preconditioner, phase 2's Task 7; sweep_start, its Task 1, below; S7 plan P-R4). cg (Task 15)
    // supersedes none of them: it chooses the fused path's kernel only, and linear_solver.fused, fused_max_rows, graph and
    // check_interval still decide the path a solve takes.
    if (s.step_policy == StepPolicyKind::Cfl) s.superseded = {"coupling.h0", "air.driver.cfl"};
    else if (s.step_policy == StepPolicyKind::H0) s.superseded = {"air.driver.cfl"};
    // sweep_start (phase 2 Task 1, P2-RA1) supersedes coupling.resolve_from_iterate under s7, and under either profile when given
    if (s7 || a.sweep_start) s.superseded.push_back("coupling.resolve_from_iterate");
    // shell_preconditioner (phase 2 Task 7, P2-RA15) supersedes the linear solver's algorithm selectors under s7 (section 9.3's list)
    if (s7)
        for (const char* k : {"linear_solver.graph", "linear_solver.fused", "linear_solver.check_interval", "linear_solver.fused_max_rows",
                              "linear_solver.preconditioner"})
            s.superseded.push_back(k);
    return s;
}

// the record's two bookkeeping keys start with '_', which the scene's parser skips as comments at every level, so that
// resolved_config.json re-parses as a scene (its other keys are the acceleration section's own; Task 14's review M-4: no count here,
// so that a key added by another task does not make it stale)
nlohmann::json acceleration_to_json(const AccelerationSettings& s) {
    nlohmann::json j = {{"profile", profile_name(s.profile)}, {"step_policy", step_policy_name(s.step_policy)}, {"cfl", s.cfl},
                        {"overshoot", s.overshoot}, {"substeps", s.substeps}, {"air_cg_graph", s.air_cg_graph}, {"newton_on_device", s.newton_on_device},
                        {"cg", s.cg_pipelined ? "pipelined" : "classic"},
                        {"probe_tol", s.probe_tol},                              // phase 2 Task 5
                        {"probe_stream", s.probe_stream},                        // phase 2 Task 5b
                        {"robin_warm", s.robin_warm},                            // phase 2 Task 3
                        {"sweep_start", s.sweep_iterate ? "iterate" : "cold"},   // phase 2 Task 1
                        {"relax", s.relax}, {"anderson", s.anderson},            // phase 2 Task 2
                        {"mg_level_iters", s.mg_level_iters}, {"mg_cycle", s.mg_cycle_w ? "W" : "V"},
                        {"mg_coarsest_iters", s.mg_coarsest_iters},              // phase 2 Task 4
                        {"shell_preconditioner", s.shell_factor ? "factor" : "block_jacobi"},   // phase 2 Task 7: the resolved value
                        {"_superseded", s.superseded}};
    // phase 2 Task 3: robin_tol as the scene gives it, the word "adaptive" or the number
    j["robin_tol"] = s.robin_tol_adaptive ? nlohmann::json("adaptive") : nlohmann::json(s.robin_tol);
    nlohmann::json o = nlohmann::json::array();
    for (const auto& [k, v] : s.overrides) o.push_back(nlohmann::json::array({k, v}));
    j["_overrides"] = std::move(o);
    return j;
}

std::string acceleration_banner(const AccelerationSettings& s) {
    std::string b = std::string("acceleration: profile ") + profile_name(s.profile) + ", step_policy " + step_policy_name(s.step_policy);
    if (s.step_policy == StepPolicyKind::Cfl) {
        char buf[96];
        std::snprintf(buf, sizeof buf, ", cfl %g, overshoot %g, substeps %d", s.cfl, s.overshoot, s.substeps);
        b += buf;
    }
    b += std::string(", air_cg_graph ") + (s.air_cg_graph ? "true" : "false");   // S7 A4 (Task 7)
    b += std::string(", newton_on_device ") + (s.newton_on_device ? "true" : "false");   // S7 S2 (Task 14)
    b += std::string(", cg ") + (s.cg_pipelined ? "pipelined" : "classic");             // S7 S3 (Task 15)
    b += std::string(", sweep_start ") + (s.sweep_iterate ? "iterate" : "cold");        // section 7.1 (phase 2 Task 1)
    {   // section 7.4 (phase 2 Task 2)
        char buf[64];
        std::snprintf(buf, sizeof buf, ", relax %g, anderson %d", s.relax, s.anderson);
        b += buf;
    }
    {
        char pb[48];
        std::snprintf(pb, sizeof pb, ", probe_tol %g", s.probe_tol);   // S7 phase 2 Task 5
        b += pb;
    }
    b += std::string(", probe_stream ") + (s.probe_stream ? "true" : "false");   // S7 phase 2 Task 5b
    {   // S7 phase 2 Task 3: robin_tol adaptive|<g>, robin_warm true|false
        char rb[64];
        if (s.robin_tol_adaptive) std::snprintf(rb, sizeof rb, ", robin_tol adaptive");
        else std::snprintf(rb, sizeof rb, ", robin_tol %g", s.robin_tol);
        b += rb;
        b += std::string(", robin_warm ") + (s.robin_warm ? "true" : "false");
    }
    {   // S7 phase 2 Task 4: the multigrid as (level_iters, cycle, coarsest_iters), "mg 1V10"
        char mb[48];
        std::snprintf(mb, sizeof mb, ", mg %d%c%d", s.mg_level_iters, s.mg_cycle_w ? 'W' : 'V', s.mg_coarsest_iters);
        b += mb;
    }
    {   // S7 phase 2 Task 7 (P2-RA15): the resolved preconditioner, " (auto)" when resolved from "auto" (given, or absent under s7)
        const bool from_auto = s.shell_preconditioner_given == "auto" || (s.shell_preconditioner_given.empty() && s.profile == Profile::S7);
        b += std::string(", shell_preconditioner ") + (s.shell_factor ? "factor" : "block_jacobi") + (from_auto ? " (auto)" : "");
    }
    if (!s.superseded.empty()) {   // section 9.3: the banner names every superseded key (the step policy's own line says how)
        b += "; superseded:";
        for (size_t i = 0; i < s.superseded.size(); ++i) b += (i ? ", " : " ") + s.superseded[i];
    }
    for (const auto& [k, v] : s.overrides) b += "; --set " + k + "=" + v;
    return b;
}

}  // namespace cs
