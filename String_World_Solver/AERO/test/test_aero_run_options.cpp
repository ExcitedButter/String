// D8 and S7 section 9.3: aero_run's --profile and --set (couple::parse_run_args), the overrides applied to the parsed scene under the
// strict parser (cs::load_scene_desc with overrides: a number, a string, a nested key, a key under an {"scene": path} air section; an
// unknown key and a value of the wrong type refused with the parser's message), the profiles' defaults (cs::resolve_acceleration), and
// resolved_config.json's acceleration block written by the coupled runner (a run of 0 frames), which re-parses as a scene.
#undef NDEBUG
#include <couple/coupled_run.h>
#include <scene/acceleration.h>
#include <scene/scene_desc.h>
#include <solver/run.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using Sets = std::vector<std::pair<std::string, std::string>>;

// the scene file's air section (S2's box scene, inline in sheet_in_box.json)
static nlohmann::json j_air_of(const std::string& path) {
    return nlohmann::json::parse(std::ifstream(path), nullptr, true, true)["air"];
}

static std::string error_of(const std::string& path, const Sets& sets) {
    try {
        (void)cs::load_scene_desc(path, sets);
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

int main() {
    const std::string scene = std::string(CS_TEST_CONFIG_DIR) + "aero/sheet_in_box.json";
    // (a) the options
    {
        const char* argv[] = {"--frames", "3", "--set", "coupling.h0=2.5e-4", "--profile", "legacy", "--set", "acceleration.step_policy=h0"};
        cs::RunOptions o;
        couple::CoupledRunOptions c;
        std::string err;
        assert(couple::parse_run_args(8, argv, o, c, err) == 0);
        assert(o.frames && *o.frames == 3);
        assert(c.overrides == (Sets{{"coupling.h0", "2.5e-4"}, {"acceleration.profile", "legacy"}, {"acceleration.step_policy", "h0"}}));
        const char* bad1[] = {"--set", "nokey"};
        assert(couple::parse_run_args(2, bad1, o, c, err) == 2 && err == "--set: expected <section.key>=<value>, got nokey");
        const char* bad2[] = {"--profile", "fast"};
        assert(couple::parse_run_args(2, bad2, o, c, err) == 2 && err == "--profile: expected s7 or legacy, got fast");
        // final review, item 10: a comment key, a null value and a trailing --set are refused, each naming what is wrong
        const char* bad3[] = {"--set", "_overrides=1"};
        assert(couple::parse_run_args(2, bad3, o, c, err) == 2 && err.find("_overrides") != std::string::npos && err.find("comment key") != std::string::npos);
        const char* bad3b[] = {"--set", "air._note=1"};
        assert(couple::parse_run_args(2, bad3b, o, c, err) == 2 && err.find("_note") != std::string::npos);
        const char* bad4[] = {"--set", "acceleration.cfl=null"};
        assert(couple::parse_run_args(2, bad4, o, c, err) == 2 && err.find("acceleration.cfl") != std::string::npos && err.find("null") != std::string::npos);
        const char* bad5[] = {"--frames", "3", "--set"};
        assert(couple::parse_run_args(3, bad5, o, c, err) == 2 && err.find("--set") != std::string::npos && err.find("missing argument") != std::string::npos);
    }
    // (b) a number, a string, a nested key
    {
        const cs::SceneDesc d = cs::load_scene_desc(scene, {{"coupling.h0", "2.5e-4"}, {"acceleration.step_policy", "h0"},
                                                            {"newton.line_search.max_halvings", "12"}, {"air.scene.box.ledger", "false"}});
        assert(d.coupling && d.coupling->h0 == 2.5e-4);
        assert(d.acceleration && d.acceleration->step_policy && *d.acceleration->step_policy == "h0");
        assert(d.newton.line_search.max_halvings == 12);
        assert(nlohmann::json::parse(d.air->json_text)["scene"]["box"]["ledger"] == false);
        const cs::SceneDesc plain = cs::load_scene_desc(scene);
        assert(!plain.acceleration);   // absent from every committed config
    }
    // (c) refusals, with the strict parser's messages
    {
        const std::string e1 = error_of(scene, {{"acceleration.typo", "1"}});
        assert(e1.find("acceleration.typo") != std::string::npos && e1.find("unknown key") != std::string::npos);
        const std::string e2 = error_of(scene, {{"coupling.h0", "abc"}});
        assert(e2.find("coupling.h0") != std::string::npos && e2.find("expected a number") != std::string::npos);
        const std::string e3 = error_of(scene, {{"acceleration.cfl", "1.5"}});
        assert(e3.find("acceleration.cfl") != std::string::npos && e3.find("(0, 1]") != std::string::npos);
        const std::string e4 = error_of(scene, {{"acceleration.substeps", "2"}});
        assert(e4.find("acceleration.substeps") != std::string::npos);
        const std::string e5 = error_of(scene, {{"coupling.h0.x", "1"}});
        assert(e5.find("coupling.h0") != std::string::npos && e5.find("not an object") != std::string::npos);
        // a number beyond a double's range is not JSON nlohmann can hold (out_of_range): taken as a string, which the parser refuses
        const std::string e6 = error_of(scene, {{"coupling.h0", "1e400"}});
        assert(e6.find("coupling.h0") != std::string::npos && e6.find("expected a number") != std::string::npos);
    }
    // (d) an air section given as {"scene": path} is inlined before a key under air. is set
    {
        const fs::path dir = fs::path(CS_TEST_OUTPUT_DIR) / "s7_options";
        fs::create_directories(dir);
        nlohmann::json j = nlohmann::json::parse(std::ifstream(scene), nullptr, true, true);
        const fs::path air_file = dir / "air.json";
        std::ofstream(air_file) << j["air"].dump(1);
        j["air"] = {{"scene", air_file.generic_string()}};   // the bodies' "asset/..." files resolve through CS_ASSET_PATH from here too
        const fs::path s2 = dir / "scene.json";
        std::ofstream(s2) << j.dump(1);
        const cs::SceneDesc d = cs::load_scene_desc(s2.string(), {{"air.scene.box.ledger", "true"}});
        assert(nlohmann::json::parse(d.air->json_text)["scene"]["box"]["ledger"] == true);
        // air.scene set to a string is a new path: nothing is inlined, and the air is the other file's
        nlohmann::json other = j_air_of(scene);
        other["scene"]["box"]["ledger"] = false;
        const fs::path air2 = dir / "air2.json";
        std::ofstream(air2) << other.dump(1);
        const cs::SceneDesc d2 = cs::load_scene_desc(s2.string(), {{"air.scene", air2.generic_string()}});
        assert(fs::equivalent(d2.air->scene_file, air2));
        assert(nlohmann::json::parse(d2.air->json_text)["scene"]["box"]["ledger"] == false);
    }
    // (e) the profiles
    {
        const cs::SceneDesc d = cs::load_scene_desc(scene);
        const cs::AccelerationSettings s7 = cs::resolve_acceleration(d, cs::Profile::S7);
        assert(s7.profile == cs::Profile::S7 && s7.step_policy == cs::StepPolicyKind::Cfl && s7.cfl == 0.5 && s7.overshoot == 1.25 &&
               s7.substeps == 1 && s7.air_cg_graph && s7.newton_on_device);   // S7 A4 (Task 7): the CG graph; S7 S2 (Task 14): the device decisions under s7
        assert(std::find(s7.superseded.begin(), s7.superseded.end(), "coupling.h0") != s7.superseded.end());
        const std::string banner = cs::acceleration_banner(s7);   // section 9.3: the banner names every superseded key
        for (const std::string& k : s7.superseded) assert(banner.find(k) != std::string::npos);
        const cs::AccelerationSettings leg = cs::resolve_acceleration(d, cs::Profile::Legacy);
        // section 7.4, R12 (S7 phase 2 Task 2, P2-RC5): as the matrix measured (doc/aero-s7-measurements.md section 3.1.1) relax 1 under
        // both profiles (R12's fallback), anderson 3 under s7 and 0 under legacy; the banner names both; the key over each profile; relax
        // outside (0, 2) refused with the parser's message
        assert(s7.relax == 1.0 && s7.anderson == 3 && leg.relax == 1.0 && leg.anderson == 0);
        assert(cs::acceleration_banner(s7).find("relax 1, anderson 3") != std::string::npos &&
               cs::acceleration_banner(leg).find("relax 1, anderson 0") != std::string::npos);
        {
            const cs::SceneDesc dr = cs::load_scene_desc(scene, {{"acceleration.relax", "1.3"}});
            assert(dr.acceleration && dr.acceleration->relax && *dr.acceleration->relax == 1.3);
            assert(cs::resolve_acceleration(dr, cs::Profile::S7).relax == 1.3 && cs::resolve_acceleration(dr, cs::Profile::Legacy).relax == 1.3);
            const cs::SceneDesc da = cs::load_scene_desc(scene, {{"acceleration.anderson", "3"}});
            assert(da.acceleration && da.acceleration->anderson && *da.acceleration->anderson == 3);
            assert(cs::resolve_acceleration(da, cs::Profile::S7).anderson == 3 && cs::resolve_acceleration(da, cs::Profile::Legacy).anderson == 3);
            const std::string er = error_of(scene, {{"acceleration.relax", "2.5"}});
            assert(er.find("acceleration.relax") != std::string::npos && er.find("(0, 2)") != std::string::npos);
        }
        // section 7.5 (S7 phase 2 Task 5, R20): probe_tol 1e-4 under s7, 1e-6 under legacy; the banner names it; the key over each profile
        assert(s7.probe_tol == 1e-4 && leg.probe_tol == 1e-6);
        assert(cs::acceleration_banner(s7).find("probe_tol 0.0001") != std::string::npos &&
               cs::acceleration_banner(leg).find("probe_tol 1e-06") != std::string::npos);
        {
            const cs::SceneDesc dp = cs::load_scene_desc(scene, {{"acceleration.probe_tol", "1e-5"}});
            assert(dp.acceleration && dp.acceleration->probe_tol && *dp.acceleration->probe_tol == 1e-5);
            assert(cs::resolve_acceleration(dp, cs::Profile::S7).probe_tol == 1e-5 && cs::resolve_acceleration(dp, cs::Profile::Legacy).probe_tol == 1e-5);
        }
        // section 7.5's measured option (S7 phase 2 Task 5b, P-RB13): probe_stream false under both profiles until the measurement
        // decides; the banner names it; the key over each profile; a value that is not a boolean refused with the parser's message
        assert(!s7.probe_stream && !leg.probe_stream);
        assert(cs::acceleration_banner(s7).find("probe_stream false") != std::string::npos &&
               cs::acceleration_banner(leg).find("probe_stream false") != std::string::npos);
        {
            const cs::SceneDesc dq = cs::load_scene_desc(scene, {{"acceleration.probe_stream", "true"}});
            assert(dq.acceleration && dq.acceleration->probe_stream && *dq.acceleration->probe_stream);
            const cs::AccelerationSettings qs = cs::resolve_acceleration(dq, cs::Profile::S7);
            assert(qs.probe_stream && cs::resolve_acceleration(dq, cs::Profile::Legacy).probe_stream);
            assert(cs::acceleration_banner(qs).find("probe_stream true") != std::string::npos);
            const cs::SceneDesc dqf = cs::load_scene_desc(scene, {{"acceleration.probe_stream", "false"}});
            assert(!cs::resolve_acceleration(dqf, cs::Profile::S7).probe_stream && !cs::resolve_acceleration(dqf, cs::Profile::Legacy).probe_stream);
            const std::string eq = error_of(scene, {{"acceleration.probe_stream", "1"}});
            assert(eq.find("acceleration.probe_stream") != std::string::npos && eq.find("boolean") != std::string::npos);
        }
        // section 7.3 (S7 phase 2 Task 3, section 9.3): robin_tol 1e-6 and robin_warm true under s7 (the calibration's decision: the
        // measurements' section 3.1.2), 1e-6 and false under legacy (83a5db6's); the banner names both; --set acceleration.robin_tol=1e-4
        // and =adaptive over either profile, robin_warm over either; a robin_tol outside (0, 1e-2] or another word refused with the parser's
        // message
        assert(!s7.robin_tol_adaptive && s7.robin_tol == 1e-6 && s7.robin_warm && !leg.robin_tol_adaptive && leg.robin_tol == 1e-6 &&
               !leg.robin_warm);
        assert(cs::acceleration_banner(s7).find("robin_tol 1e-06, robin_warm true") != std::string::npos &&
               cs::acceleration_banner(leg).find("robin_tol 1e-06, robin_warm false") != std::string::npos);
        {
            const cs::SceneDesc dt = cs::load_scene_desc(scene, {{"acceleration.robin_tol", "1e-4"}});
            assert(dt.acceleration && dt.acceleration->robin_tol_value && *dt.acceleration->robin_tol_value == 1e-4);
            for (const cs::Profile p : {cs::Profile::S7, cs::Profile::Legacy}) {
                const cs::AccelerationSettings a = cs::resolve_acceleration(dt, p);
                assert(!a.robin_tol_adaptive && a.robin_tol == 1e-4 && a.robin_warm == (p == cs::Profile::S7));
            }
            assert(cs::acceleration_banner(cs::resolve_acceleration(dt, cs::Profile::S7)).find("robin_tol 0.0001") != std::string::npos);
            const cs::SceneDesc da = cs::load_scene_desc(scene, {{"acceleration.robin_tol", "adaptive"}});
            assert(da.acceleration && da.acceleration->robin_tol_rule && *da.acceleration->robin_tol_rule == "adaptive");
            assert(cs::resolve_acceleration(da, cs::Profile::Legacy).robin_tol_adaptive && cs::resolve_acceleration(da, cs::Profile::S7).robin_tol_adaptive);
            const cs::SceneDesc dw = cs::load_scene_desc(scene, {{"acceleration.robin_warm", "false"}});
            assert(!cs::resolve_acceleration(dw, cs::Profile::S7).robin_warm);
            const cs::SceneDesc dwl = cs::load_scene_desc(scene, {{"acceleration.robin_warm", "true"}});
            assert(cs::resolve_acceleration(dwl, cs::Profile::Legacy).robin_warm);
            const std::string e0 = error_of(scene, {{"acceleration.robin_tol", "0.1"}});
            assert(e0.find("acceleration.robin_tol") != std::string::npos && e0.find("(0, 1e-2]") != std::string::npos);
            const std::string ew = error_of(scene, {{"acceleration.robin_tol", "fixed"}});
            assert(ew.find("acceleration.robin_tol") != std::string::npos && ew.find("\"adaptive\"") != std::string::npos);
            const std::string eb = error_of(scene, {{"acceleration.robin_warm", "1"}});
            assert(eb.find("acceleration.robin_warm") != std::string::npos && eb.find("boolean") != std::string::npos);
        }
        // section 7.3 (iii) (S7 phase 2 Task 4, section 9.3): the multigrid (2, "V", 10) under s7 (the variants' measurement: the
        // measurements' section 3.1.3), 83a5db6's (1, "V", 10) under legacy; the banner names it ("mg 2V10", "mg 1V10"); the keys over either
        // profile (mg_level_iters 1 back to 83a5db6's under s7); a level_iters below 1, a cycle other than "V" ("W" included: the controller's
        // ruling on Task 4's hand-back, P-RB11's W-cycle not symmetric on the composite grid) and an odd coarsest_iters refused with the
        // parser's message
        assert(s7.mg_level_iters == 2 && !s7.mg_cycle_w && s7.mg_coarsest_iters == 10 && leg.mg_level_iters == 1 && !leg.mg_cycle_w &&
               leg.mg_coarsest_iters == 10);
        assert(cs::acceleration_banner(s7).find(", mg 2V10") != std::string::npos &&
               cs::acceleration_banner(leg).find(", mg 1V10") != std::string::npos);
        {
            const cs::SceneDesc d1 = cs::load_scene_desc(scene, {{"acceleration.mg_level_iters", "1"}});
            assert(cs::resolve_acceleration(d1, cs::Profile::S7).mg_level_iters == 1 && cs::resolve_acceleration(d1, cs::Profile::Legacy).mg_level_iters == 1);
            assert(cs::acceleration_banner(cs::resolve_acceleration(d1, cs::Profile::S7)).find(", mg 1V10") != std::string::npos);
        }
        {
            const cs::SceneDesc dm = cs::load_scene_desc(scene, {{"acceleration.mg_level_iters", "3"}, {"acceleration.mg_cycle", "V"},
                                                                 {"acceleration.mg_coarsest_iters", "20"}});
            assert(dm.acceleration && dm.acceleration->mg_level_iters == 3 && dm.acceleration->mg_cycle == "V" &&
                   dm.acceleration->mg_coarsest_iters == 20);
            for (const cs::Profile p : {cs::Profile::S7, cs::Profile::Legacy}) {
                const cs::AccelerationSettings a = cs::resolve_acceleration(dm, p);
                assert(a.mg_level_iters == 3 && !a.mg_cycle_w && a.mg_coarsest_iters == 20);
                assert(cs::acceleration_banner(a).find(", mg 3V20") != std::string::npos);
            }
            const std::string ew = error_of(scene, {{"acceleration.mg_cycle", "W"}});
            assert(ew.find("acceleration.mg_cycle") != std::string::npos && ew.find("W is not accepted") != std::string::npos &&
                   ew.find("P-RB11") != std::string::npos);
            const cs::SceneDesc dv = cs::load_scene_desc(scene, {{"acceleration.mg_cycle", "V"}});
            assert(!cs::resolve_acceleration(dv, cs::Profile::S7).mg_cycle_w && !cs::resolve_acceleration(dv, cs::Profile::Legacy).mg_cycle_w);
            const std::string el = error_of(scene, {{"acceleration.mg_level_iters", "0"}});
            assert(el.find("acceleration.mg_level_iters") != std::string::npos && el.find(">= 1") != std::string::npos);
            const std::string ec = error_of(scene, {{"acceleration.mg_cycle", "F"}});
            assert(ec.find("acceleration.mg_cycle") != std::string::npos && ec.find("expected \"V\"") != std::string::npos);
            const std::string eo = error_of(scene, {{"acceleration.mg_coarsest_iters", "9"}});
            assert(eo.find("acceleration.mg_coarsest_iters") != std::string::npos && eo.find("even") != std::string::npos);
        }
        assert(leg.profile == cs::Profile::Legacy && leg.step_policy == cs::StepPolicyKind::Legacy && leg.superseded.empty());
        assert(!leg.air_cg_graph);   // the loop under legacy (83a5db6's)
        assert(cs::acceleration_banner(s7).find("air_cg_graph true") != std::string::npos);
        assert(cs::acceleration_banner(leg).find("air_cg_graph false") != std::string::npos);
        // the key over the profile, both ways; a value that is not a boolean refused with the parser's message
        const cs::SceneDesc dg = cs::load_scene_desc(scene, {{"acceleration.air_cg_graph", "false"}});
        assert(dg.acceleration && dg.acceleration->air_cg_graph && !*dg.acceleration->air_cg_graph);
        assert(!cs::resolve_acceleration(dg, cs::Profile::S7).air_cg_graph);
        const cs::SceneDesc dl = cs::load_scene_desc(scene, {{"acceleration.air_cg_graph", "true"}});
        assert(cs::resolve_acceleration(dl, cs::Profile::Legacy).air_cg_graph);
        const std::string eg = error_of(scene, {{"acceleration.air_cg_graph", "1"}});
        assert(eg.find("acceleration.air_cg_graph") != std::string::npos && eg.find("boolean") != std::string::npos);
        assert(!leg.newton_on_device);   // the host decisions under legacy (83a5db6's)
        assert(cs::acceleration_banner(s7).find("newton_on_device true") != std::string::npos);
        assert(cs::acceleration_banner(leg).find("newton_on_device false") != std::string::npos);
        // the key over the profile, both ways; a value that is not a boolean refused with the parser's message
        const cs::SceneDesc dn = cs::load_scene_desc(scene, {{"acceleration.newton_on_device", "false"}});
        assert(dn.acceleration && dn.acceleration->newton_on_device && !*dn.acceleration->newton_on_device);
        assert(!cs::resolve_acceleration(dn, cs::Profile::S7).newton_on_device);
        const cs::SceneDesc dnl = cs::load_scene_desc(scene, {{"acceleration.newton_on_device", "true"}});
        assert(cs::resolve_acceleration(dnl, cs::Profile::Legacy).newton_on_device);
        const std::string en = error_of(scene, {{"acceleration.newton_on_device", "1"}});
        assert(en.find("acceleration.newton_on_device") != std::string::npos && en.find("boolean") != std::string::npos);
        // S7 S3 (Task 15): acceleration.cg, "classic" under both profiles (the controller's ruling of 2026-10-23: the pipelined
        // kernel built, measured and not adopted); "pipelined" by the key over either profile; any other value refused naming the two
        assert(!s7.cg_pipelined && !leg.cg_pipelined);
        assert(cs::acceleration_banner(s7).find("cg classic") != std::string::npos);
        assert(cs::acceleration_banner(leg).find("cg classic") != std::string::npos);
        const cs::SceneDesc dc = cs::load_scene_desc(scene, {{"acceleration.cg", "classic"}});
        assert(dc.acceleration && dc.acceleration->cg && *dc.acceleration->cg == "classic");
        assert(!cs::resolve_acceleration(dc, cs::Profile::S7).cg_pipelined);
        const cs::SceneDesc dcl = cs::load_scene_desc(scene, {{"acceleration.cg", "pipelined"}});
        assert(cs::resolve_acceleration(dcl, cs::Profile::Legacy).cg_pipelined);
        assert(cs::resolve_acceleration(dcl, cs::Profile::S7).cg_pipelined);
        assert(cs::acceleration_banner(cs::resolve_acceleration(dcl, cs::Profile::S7)).find("cg pipelined") != std::string::npos);
        const std::string ec = error_of(scene, {{"acceleration.cg", "fast"}});
        assert(ec.find("acceleration.cg") != std::string::npos && ec.find("expected \"pipelined\" or \"classic\"") != std::string::npos);
        // the h0 policy (section 5.6): coupling.h0 is the step, air.driver.cfl alone superseded (S7 phase-1 plan, Task 3)
        const cs::SceneDesc dh = cs::load_scene_desc(scene, {{"acceleration.step_policy", "h0"}});
        const cs::AccelerationSettings h0 = cs::resolve_acceleration(dh, cs::Profile::S7);
        assert(h0.step_policy == cs::StepPolicyKind::H0 &&
               h0.superseded == (std::vector<std::string>{"air.driver.cfl", "coupling.resolve_from_iterate", "linear_solver.graph",
                                                          "linear_solver.fused", "linear_solver.check_interval",
                                                          "linear_solver.fused_max_rows", "linear_solver.preconditioner"}));   // + 7.1's, 7.2's
        assert(cs::acceleration_banner(h0).find("superseded: air.driver.cfl") != std::string::npos);
        assert(cs::acceleration_banner(s7).find("superseded: coupling.h0, air.driver.cfl, coupling.resolve_from_iterate") != std::string::npos);
        // section 7.2 (S7 phase 2 Task 7, P2-RA15): shell_preconditioner, absent "auto" under s7 (resolved through kShellFactorAdopted: block-
        // Jacobi under legacy, the factor path under s7 since Task 9); under s7 the five linear_solver selectors superseded (section
        // 9.3's list, R5), under legacy none; the banner's resolved value with " (auto)" when resolved from "auto"; the three values over
        // either profile; another word and a boolean refused naming the three
        assert(s7.shell_factor == cs::kShellFactorAdopted && !leg.shell_factor && s7.shell_preconditioner_given.empty() &&
               leg.shell_preconditioner_given.empty());
        // Task 8: not adopted (the gate missed with (b1), R = 3.82); Task 9: adopted with (b2) (R = 0.342, 0.341): s7's "auto" is the factor
        assert(cs::kShellFactorAdopted && s7.shell_factor);
        for (const char* k : {"linear_solver.graph", "linear_solver.fused", "linear_solver.check_interval", "linear_solver.fused_max_rows",
                              "linear_solver.preconditioner"}) {
            assert(std::find(s7.superseded.begin(), s7.superseded.end(), k) != s7.superseded.end());
            assert(std::find(leg.superseded.begin(), leg.superseded.end(), k) == leg.superseded.end());
            assert(cs::acceleration_banner(s7).find(k) != std::string::npos);
        }
        assert(cs::acceleration_banner(s7).find(std::string(", shell_preconditioner ") + (cs::kShellFactorAdopted ? "factor" : "block_jacobi") +
                                                " (auto)") != std::string::npos);
        assert(cs::acceleration_banner(leg).find(", shell_preconditioner block_jacobi") != std::string::npos &&
               cs::acceleration_banner(leg).find("(auto)") == std::string::npos);
        for (const char* v : {"auto", "block_jacobi", "factor"}) {
            const cs::SceneDesc dsp = cs::load_scene_desc(scene, {{"acceleration.shell_preconditioner", v}});
            assert(dsp.acceleration && dsp.acceleration->shell_preconditioner == v);
            const bool want = std::string(v) == "factor" || (std::string(v) == "auto" && cs::kShellFactorAdopted);
            for (const cs::Profile p : {cs::Profile::S7, cs::Profile::Legacy}) {
                const cs::AccelerationSettings a = cs::resolve_acceleration(dsp, p);
                assert(a.shell_factor == want && a.shell_preconditioner_given == v);
                const std::string b = cs::acceleration_banner(a);
                assert(b.find(std::string(", shell_preconditioner ") + (want ? "factor" : "block_jacobi") +
                              (std::string(v) == "auto" ? " (auto)" : "")) != std::string::npos);
            }
        }
        {
            const std::string ej = error_of(scene, {{"acceleration.shell_preconditioner", "jacobi"}});
            assert(ej.find("acceleration.shell_preconditioner") != std::string::npos &&
                   ej.find("expected \"auto\", \"block_jacobi\" or \"factor\"") != std::string::npos);
            const std::string et = error_of(scene, {{"acceleration.shell_preconditioner", "true"}});
            assert(et.find("acceleration.shell_preconditioner") != std::string::npos &&
                   et.find("expected \"auto\", \"block_jacobi\" or \"factor\"") != std::string::npos);
        }
        // section 7.1 (S7 phase 2 Task 1, P2-RA1): sweep_start, "iterate" under s7 with coupling.resolve_from_iterate superseded; under
        // legacy the scene's coupling.resolve_from_iterate (sheet_in_box.json's false) and nothing superseded; the key over either
        // profile, superseding the scene's key wherever it is given; any other value refused naming the two
        assert(s7.sweep_iterate && !leg.sweep_iterate);
        assert(std::find(s7.superseded.begin(), s7.superseded.end(), "coupling.resolve_from_iterate") != s7.superseded.end());
        assert(std::find(leg.superseded.begin(), leg.superseded.end(), "coupling.resolve_from_iterate") == leg.superseded.end());
        assert(cs::acceleration_banner(s7).find("sweep_start iterate") != std::string::npos);
        assert(cs::acceleration_banner(leg).find("sweep_start cold") != std::string::npos);
        const cs::SceneDesc dsc = cs::load_scene_desc(scene, {{"acceleration.sweep_start", "cold"}});
        assert(dsc.acceleration && dsc.acceleration->sweep_start && *dsc.acceleration->sweep_start == "cold");
        const cs::AccelerationSettings s7c = cs::resolve_acceleration(dsc, cs::Profile::S7);
        assert(!s7c.sweep_iterate && cs::acceleration_banner(s7c).find("sweep_start cold") != std::string::npos);
        assert(std::find(s7c.superseded.begin(), s7c.superseded.end(), "coupling.resolve_from_iterate") != s7c.superseded.end());
        const cs::SceneDesc dsi = cs::load_scene_desc(scene, {{"acceleration.sweep_start", "iterate"}});
        const cs::AccelerationSettings legi = cs::resolve_acceleration(dsi, cs::Profile::Legacy);
        assert(legi.sweep_iterate && legi.superseded == std::vector<std::string>{"coupling.resolve_from_iterate"});
        {   // legacy follows the scene's selector when the key is absent
            cs::SceneDesc dtrue = cs::load_scene_desc(scene, {{"coupling.resolve_from_iterate", "true"}});
            assert(cs::resolve_acceleration(dtrue, cs::Profile::Legacy).sweep_iterate);
            assert(cs::resolve_acceleration(dtrue, cs::Profile::S7).sweep_iterate);
            dtrue.coupling.reset();   // no coupling section: cold under legacy
            assert(!cs::resolve_acceleration(dtrue, cs::Profile::Legacy).sweep_iterate);
        }
        const std::string esw = error_of(scene, {{"acceleration.sweep_start", "warm"}});
        assert(esw.find("acceleration.sweep_start") != std::string::npos && esw.find("expected \"iterate\" or \"cold\"") != std::string::npos);
        const cs::SceneDesc d2 = cs::load_scene_desc(scene, {{"acceleration.profile", "legacy"}});
        assert(cs::resolve_acceleration(d2, cs::Profile::S7).profile == cs::Profile::Legacy);   // the scene's (or --profile's) wins
    }
    // (f) resolved_config.json's acceleration block, from a run of 0 frames
    {
        const fs::path out = fs::path(CS_TEST_OUTPUT_DIR) / "s7_options" / "run";
        cs::RunOptions o;
        o.frames = 0;
        o.output_dir = out.string();
        o.quiet = true;
        couple::CoupledRunOptions c;
        c.overrides = {{"acceleration.cfl", "0.75"}};
        const cs::SceneDesc d = cs::load_scene_desc(scene, c.overrides);
        assert(couple::run_coupled(d, o, c) == 0);
        const nlohmann::json r = nlohmann::json::parse(std::ifstream(out / "resolved_config.json"));
        assert(r["acceleration"]["profile"] == "s7" && r["acceleration"]["cfl"] == 0.75 && r["acceleration"]["step_policy"] == "cfl");
        assert(r["acceleration"]["_overrides"][0][0] == "acceleration.cfl");
        assert(r["acceleration"]["_superseded"] ==
               nlohmann::json::array({"coupling.h0", "air.driver.cfl", "coupling.resolve_from_iterate", "linear_solver.graph",
                                      "linear_solver.fused", "linear_solver.check_interval", "linear_solver.fused_max_rows",
                                      "linear_solver.preconditioner"}));   // key names only (phase 2 Task 7: the five selectors)
        // section 7.2 (phase 2 Task 7): the resolved preconditioner written ("auto" resolves to factor since Task 9, kShellFactorAdopted true; block_jacobi under legacy)
        assert(r["acceleration"]["shell_preconditioner"] == (cs::kShellFactorAdopted ? "factor" : "block_jacobi"));
        assert(r["acceleration"]["sweep_start"] == "iterate");   // section 7.1 (phase 2 Task 1): s7's default written
        assert(r["acceleration"]["relax"] == 1.0 && r["acceleration"]["anderson"] == 3);   // section 7.4 (phase 2 Task 2): s7's defaults
        // the written file re-parses as a scene (the bookkeeping keys are comment keys): the settings come back as the section's
        // keys, the profile among them, and the rest of the file as written (Task 14's review M-4: no count)
        const cs::SceneDesc again = cs::load_scene_desc((out / "resolved_config.json").string());
        assert(again.acceleration && again.acceleration->profile == "s7" && again.acceleration->step_policy == "cfl" &&
               again.acceleration->cfl == 0.75 && again.acceleration->overshoot == 1.25 && again.acceleration->substeps == 1 &&
               again.acceleration->air_cg_graph == true && again.acceleration->newton_on_device == true &&
               again.acceleration->relax == 1.0 && again.acceleration->anderson == 3);
        assert(r["acceleration"]["air_cg_graph"] == true);   // S7 A4 (Task 7): the setting in force written
        assert(r["acceleration"]["newton_on_device"] == true);   // S7 S2 (Task 14): the setting in force written
        assert(r["acceleration"]["cg"] == "classic" && again.acceleration->cg == "classic");   // S7 S3 (Task 15): s7's default written
        assert(again.acceleration->sweep_start == "iterate");   // section 7.1: the re-parsed key (the run's setting comes back)
        // section 7.5's measured option (phase 2 Task 5b): s7's default written, and re-parsed
        assert(r["acceleration"]["probe_stream"] == false && again.acceleration->probe_stream == false);
        // section 7.3 (phase 2 Task 3): s7's defaults written, and re-parsed (robin_tol as "adaptive" or the number)
        assert(r["acceleration"]["robin_tol"] == 1e-6 && r["acceleration"]["robin_warm"] == true);
        assert(!again.acceleration->robin_tol_rule && again.acceleration->robin_tol_value == 1e-6 && again.acceleration->robin_warm == true);
        // section 7.3 (iii) (phase 2 Task 4): s7's multigrid settings written, and re-parsed
        assert(r["acceleration"]["mg_level_iters"] == 2 && r["acceleration"]["mg_cycle"] == "V" && r["acceleration"]["mg_coarsest_iters"] == 10);
        assert(again.acceleration->mg_level_iters == 2 && again.acceleration->mg_cycle == "V" && again.acceleration->mg_coarsest_iters == 10);
        const cs::AccelerationSettings acc = cs::resolve_acceleration(again, cs::Profile::Legacy);
        assert(acc.profile == cs::Profile::S7 && acc.step_policy == cs::StepPolicyKind::Cfl && acc.cfl == 0.75 && !acc.cg_pipelined &&
               acc.sweep_iterate);
        nlohmann::json written = r;
        written["acceleration"].erase("_overrides");
        written["acceleration"].erase("_superseded");
        assert(cs::scene_desc_to_json(again) == written);
        assert(again.acceleration->shell_preconditioner == (cs::kShellFactorAdopted ? "factor" : "block_jacobi"));   // phase 2 Task 7
    }
    // (g) S7 phase 2 Task 7: --set acceleration.shell_preconditioner=factor, a run of 0 frames: the banner and resolved_config.json name
    // the factor (not "(auto)": given), the overrides list it, and the written file re-parses with the key as written
    {
        const fs::path out = fs::path(CS_TEST_OUTPUT_DIR) / "s7_options" / "run_factor";
        cs::RunOptions o;
        o.frames = 0;
        o.output_dir = out.string();
        o.quiet = true;
        couple::CoupledRunOptions c;
        c.overrides = {{"acceleration.shell_preconditioner", "factor"}};
        const cs::SceneDesc d = cs::load_scene_desc(scene, c.overrides);
        const cs::AccelerationSettings a = cs::resolve_acceleration(d, cs::Profile::S7);
        assert(a.shell_factor && cs::acceleration_banner(a).find(", shell_preconditioner factor;") != std::string::npos);
        assert(couple::run_coupled(d, o, c) == 0);
        const nlohmann::json r = nlohmann::json::parse(std::ifstream(out / "resolved_config.json"));
        assert(r["acceleration"]["shell_preconditioner"] == "factor");
        assert(r["acceleration"]["_overrides"][0][0] == "acceleration.shell_preconditioner" && r["acceleration"]["_overrides"][0][1] == "factor");
        const cs::SceneDesc again = cs::load_scene_desc((out / "resolved_config.json").string());
        assert(again.acceleration && again.acceleration->shell_preconditioner == "factor");
        assert(cs::resolve_acceleration(again, cs::Profile::Legacy).shell_factor);
    }
    std::printf("test_aero_run_options: OK\n");
    return 0;
}
