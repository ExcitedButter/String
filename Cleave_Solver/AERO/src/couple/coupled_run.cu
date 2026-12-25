// coupled_run.cu - the headless coupled runner; see coupled_run.h. Its writers and its error handling are cs_run's
// (src/solver/run.cu), with the coupled step's frame loop.
#include "couple/coupled_run.h"
#include "couple/aero_simulator.h"
#include "couple/facade_air.h"
#include "air/air_nvtx.h"
#include "core/log.h"
#include "core/timer.h"
#include "io/mesh_io.h"
#include "scene/scene.h"
#include "solver/stepper.h"
#include <nlohmann/json.hpp>
#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

namespace couple {

namespace fs = std::filesystem;

namespace {

// what the runner reads of the air's box scene (src/air/README.md, Run a scene and The box scene): scene.dump_stride, a dump every
// that many frames (default 1, 0 for none, as Cirrus's FluidParams reads it), and scene.box.ledger (default false). The facade
// has checked both when it was built from the same text.
struct AirOutput {
    int dump_stride = 1;
    bool ledger = false;
};

AirOutput air_output(const std::string& json_text) {
    const nlohmann::json j = nlohmann::json::parse(json_text);
    AirOutput out;
    const auto scene = j.find("scene");
    if (scene == j.end() || !scene->is_object()) return out;
    out.dump_stride = scene->value("dump_stride", out.dump_stride);
    const auto box = scene->find("box");
    if (box != scene->end() && box->is_object()) out.ledger = box->value("ledger", out.ledger);
    return out;
}

// the air facade over the box scene; its errors with "air: " in front, as the scene's own errors name their section
std::unique_ptr<FacadeAir> make_air(const std::string& json_text) {
    try {
        return std::make_unique<FacadeAir>(json_text);
    } catch (const std::invalid_argument& e) {
        throw std::invalid_argument(std::string("air: ") + e.what());
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("air: ") + e.what());
    }
}

// cs_run's surface and tets (src/solver/run.cu): the bodies' boundary triangles and the colliders as one triangle soup, and the
// tetrahedra, over the global vertex numbering
Eigen::Matrix3Xi surface_faces(const cs::Scene& scene) {
    Eigen::Matrix3Xi F(3, int(scene.surf_tris.size()));
    for (size_t i = 0; i < scene.surf_tris.size(); ++i)
        for (int k = 0; k < 3; ++k) F(k, int(i)) = scene.surf_tris[i][size_t(k)];
    return F;
}

Eigen::Matrix4Xi tets(const cs::Scene& scene) {
    Eigen::Matrix4Xi T(4, int(scene.tets.size()));
    for (size_t i = 0; i < scene.tets.size(); ++i)
        for (int k = 0; k < 4; ++k) T(k, int(i)) = scene.tets[i][size_t(k)];
    return T;
}

// sheet.csv's columns (coupled_run.h)
const std::vector<std::string>& sheet_columns() {
    static const std::vector<std::string> cols = {"step", "t", "h", "x_c", "y_c", "z_c", "vx_c", "vy_c", "vz_c", "speed_max", "finite"};
    return cols;
}

// the stepper's committed state as sheet.csv records it (sheet_record over the free vertices): the initial row's (S7 D6, the plan's Task
// 17: a step's row is AeroSimulator::last_sheet_record(), the device record read with the step's readback)
SheetRecord sheet_state(const cs::Stepper& stepper, Eigen::Matrix3Xd& X, Eigen::Matrix3Xd& V) {
    stepper.positions(X);
    stepper.velocities(V);
    return sheet_record(X.data(), V.data(), stepper.scene().mass.data(), stepper.n_free());
}

// S7 phase 2 Task 1 (CS_SWEEP_CROSSCHECK, P2-RA2): the sweep crosscheck's summary over the run's later solves, at warn; nothing
// without the variable (as aero_run logs cs::pcg_crosscheck_summary; here, where the simulator lives: every exit of the run, the
// fatal handler's included)
void log_sweep_crosscheck(const AeroSimulator& sim) {
    if (const std::string xs = sweep_crosscheck_text(sim.sweep_crosscheck_summary()); !xs.empty()) cs::log().warn("{}", xs);
}

// S7 phase 2 Task 7 (spec 7.2): the shell factor's statistics (jobs, failures, waits, the factorize's min / median / max, the refactor
// requests by reason) at info and the factor crosscheck's summary (CS_FACTOR_CROSSCHECK=1, P2-RA14) at warn; nothing without the factor
// path and the crosscheck. Here, where the simulator lives, at every exit of the run (the fatal handler's included), as the sweep
// crosscheck's summary (aero_run's main has no simulator)
void log_shell_factor(AeroSimulator& sim) {
    if (const std::string fs = sim.stepper().factor_stats_text(); !fs.empty()) cs::log().info("{}", fs);
    if (const std::string xs = sim.stepper().factor_crosscheck_text(); !xs.empty()) cs::log().warn("{}", xs);
}

// S7 section 5.4: the run's summary of the step policy's monitors; S7 A15 (the plan's Task 11): the step limit's counters beside them (the
// sums, the largest a step, per simulated second over the run's last committed time); the sweep crosscheck's summary after them
void log_monitors(AeroSimulator& sim) {   // (not const: stepper() is the simulator's non-const accessor)
    const AeroSimulator::StepMonitors& m = sim.monitors();
    cs::log().info("step policy monitors: cfl max {:.4g} at step {}; above C: {} steps; above 0.5 at flowmap_stride > 1: {} steps "
                   "(trace_no_predecessor {}, trace_shared_face {})",
                   m.cfl_max, m.cfl_max_step, m.steps_over_C, m.steps_over_half_at_stride, m.trace_no_predecessor, m.trace_shared_face);
    const StepLimitCounts& s = m.sums;
    const double t_end = sim.stepper().time();   // the run's last committed time
    const double sim_s = std::max(t_end, 1e-12);
    cs::log().info("step limit (S7 A15): particles erased at a level mismatch {} ({:.4g}/s, most in a step {}), outside the fluid {} ({:.4g}/s), "
                   "at walls {}; NFM samples {}, unresolved {} ({:.3g} of the samples), coarser than the face {} ({:.3g})",
                   s.particles_erased_level, s.particles_erased_level / sim_s, m.max_per_step.particles_erased_level, s.particles_erased_outside,
                   s.particles_erased_outside / sim_s, s.particles_removed_at_walls, s.nfm_samples, s.nfm_samples_unresolved,
                   double(s.nfm_samples_unresolved) / std::max<double>(double(s.nfm_samples), 1.0), s.nfm_samples_coarser,
                   double(s.nfm_samples_coarser) / std::max<double>(double(s.nfm_samples), 1.0));
    log_sweep_crosscheck(sim);
    log_shell_factor(sim);   // S7 phase 2 Task 7
}

std::vector<double> sheet_row(double step, double t, double h, const SheetRecord& s) {
    return {step, t, h, s.x[0], s.x[1], s.x[2], s.v[0], s.v[1], s.v[2], s.speed_max, s.finite ? 1.0 : 0.0};
}

}  // namespace

int run_coupled(const cs::SceneDesc& desc_in, const cs::RunOptions& options, const CoupledRunOptions& coupled) {
    cs::SceneDesc desc = desc_in;
    if (!desc.air) throw std::invalid_argument("couple::run_coupled: the scene has no \"air\" section (an uncoupled scene runs under cs_run)");
    if (options.frames) desc.simulation.frames = *options.frames;
    if (options.output_dir) desc.simulation.output_dir = *options.output_dir;
    // S7 section 9.3: the acceleration settings in force, the scene's section (with aero_run's --set and --profile) over the runner's
    // profile (section 3.6: aero_run's s7, cs_run's legacy)
    cs::AccelerationSettings acc = cs::resolve_acceleration(desc, coupled.profile);
    acc.overrides = coupled.overrides;
    if (!options.quiet) cs::set_log_level(desc.logging.level);
    cs::TimerRegistry::set_sync_device(desc.logging.timing);   // as cs_run: the stage timings follow logging.timing

    const fs::path out_dir = fs::path(desc.simulation.output_dir).is_absolute() ? fs::path(desc.simulation.output_dir)
                                                                                 : fs::path(CS_OUTPUT_PATH) / desc.simulation.output_dir;
    fs::create_directories(out_dir);
    {
        std::ofstream f(out_dir / "resolved_config.json");
        nlohmann::json rc = cs::scene_desc_to_json(desc);
        rc["acceleration"] = cs::acceleration_to_json(acc);   // the block in force (the scene's section as given is in acc)
        f << rc.dump(2) << "\n";
    }

    // the facade checks the box scene; a test's air from CoupledRunOptions::make_air
    std::unique_ptr<AirModel> air_model;
    if (coupled.make_air) air_model = coupled.make_air(desc.air->json_text);
    else air_model = make_air(desc.air->json_text);
    AeroSimulator sim(desc, std::move(air_model), acc);
    sim.air().set_sync_timers(desc.logging.timing);   // S7 P5: the air's event timers synchronise under logging.timing, as the shell's
    const AirOutput air_out = air_output(desc.air->json_text);
    const cs::Scene& scene = sim.stepper().scene();
    cs::log().info("{}", cs::scene_summary(scene));
    cs::log().info("{}", cs::acceleration_banner(acc));   // S7 section 9.3: the settings in force, every superseded key named
    const cs::CouplingDesc coupling = desc.coupling ? *desc.coupling : cs::CouplingDesc{};
    // k_max 0 is the explicitly staggered scheme, which the scene's parser admits for V4's ablation (with min_sweeps 0, S3 §4.3):
    // said once at the start of the run (S3 final review), since nothing else tells a run that cannot converge
    if (coupling.k_max == 0)
        cs::log().warn("coupling.k_max is 0, the staggered scheme (V4's ablation): no regular sweep runs, so the sweeps cannot converge, "
                       "and the scheme blows up above an added-mass ratio m_a/m of about 0.9 (use k_max >= 1 for a coupled run)");
    sim.write_ledger((out_dir / coupling.ledger_csv).string());
    if (coupled.step_end_hook) sim.set_step_end_hook(coupled.step_end_hook);
    cs::CsvWriter stats;
    stats.open((out_dir / desc.logging.stats_csv).string(), cs::step_stats_columns());
    const fs::path air_ledger = out_dir / "air_ledger.csv";
    if (air_out.ledger) fs::remove(air_ledger);   // air::Air::ledger_row appends: a run's ledger starts with its first step
    cs::CsvWriter sheet;
    sheet.open((out_dir / "sheet.csv").string(), sheet_columns());
    Eigen::Matrix3Xd SX, SV;
    sheet.row(sheet_row(-1.0, sim.stepper().time(), 0.0, sheet_state(sim.stepper(), SX, SV)));
    sheet.flush();
    // S7 7.4 (phase 2 Task 2, P2-RC10): CS_SWEEP_LOG=1: sweeps.csv, each regular sweep's stop-test inputs (S7 phase 2 Task 2's matrix;
    // host values, no synchronisation): the step, the sweep k, r_p, r_d, dv and the stop test's tolerance eps_a + eps_r dv (sweep 0's
    // row only when the step read it: k_max 0 or no walls)
    cs::CsvWriter sweeps_csv;
    const bool sweep_log = std::getenv("CS_SWEEP_LOG") != nullptr;
    if (sweep_log) sweeps_csv.open((out_dir / "sweeps.csv").string(), {"step", "k", "r_p", "r_d", "dv", "tol"});
    // S7 phase 2 Task 3 (spec 7.3 (ii)'s calibration, test-only): AERO_ROBIN_CALIBRATE=1 or 2, read once: the reference solve at 1e-6 on
    // every regular sweep and its rows beside the ledger (AeroSimulator::set_robin_calibration; 2 also the walls' J_c). Untimed: its
    // downloads synchronise
    if (const char* e = std::getenv("AERO_ROBIN_CALIBRATE"); e != nullptr && *e != '\0') {
        const std::string v(e);
        if (v != "0" && v != "1" && v != "2") throw std::invalid_argument("AERO_ROBIN_CALIBRATE='" + v + "': expected 0, 1 or 2");
        const int mode = v[0] - '0';
        if (mode > 0) {
            sim.set_robin_calibration(out_dir.string(), mode);
            cs::log().warn("Robin calibration (AERO_ROBIN_CALIBRATE={}): every regular sweep's Robin problem solved at 1e-6 too, its rows in "
                           "robin_calibration*.csv (test-only: the run's times are not a measurement)", mode);
        }
    }

    const Eigen::Matrix3Xi F = surface_faces(scene);
    const Eigen::Matrix4Xi T = tets(scene);
    Eigen::Matrix3Xd X;
    auto export_frame = [&](int frame) {   // cs_run's
        if (!desc.simulation.save_bgeo) return;
        if (desc.simulation.save_every <= 0 || frame % desc.simulation.save_every != 0) return;
        sim.stepper().positions(X);
        if (options.export_surfaces) cs::write_bgeo_tris((out_dir / ("surface_" + std::to_string(frame) + ".bgeo")).string(), X, F);
        if (options.export_tets && T.cols() > 0) cs::write_bgeo_tets((out_dir / ("tets_" + std::to_string(frame) + ".bgeo")).string(), X, T);
    };
    auto dump_air = [&](int frame) {   // a dump that cannot be written is reported and the run goes on, as in air_run
        if (air_out.dump_stride <= 0 || frame % air_out.dump_stride != 0) return;
        char name[64];
        std::snprintf(name, sizeof name, "fluid%04d.airdump", frame);
        try {
            sim.air().dump((out_dir / name).string().c_str());
        } catch (const std::exception& e) {
            cs::log().error("frame {}: the air's dump {} failed: {}", frame, name, e.what());
        }
    };

    // S7 A14: the air ledger's buffered rows written out at a frame's end, at a stop and at exit; a write failure outside the step's
    // try is logged here and the run goes on (the next flush, or the solver's destruction, writes what it can), as the fatal handler
    // does with its own flush (the review's M-4)
    auto flush_air_ledger = [&](int frame) {
        try {
            sim.air().flush_ledger();
        } catch (const std::exception& e) {
            cs::log().error("frame {}: the air ledger's flush failed: {}", frame, e.what());
        }
    };
    // S7 D6, A14 (the plan's Task 17): every CSV of the run (stats.csv, sheet.csv, the coupled ledger, the air's ledger) is buffered and
    // written out once a frame, at a stop, at exit and in the fatal handler (host I/O only); a crash loses at most a frame of rows
    auto flush_csvs = [&](int frame) {
        stats.flush();
        sheet.flush();
        if (sweeps_csv.is_open()) sweeps_csv.flush();   // S7 7.4 (phase 2 Task 2): CS_SWEEP_LOG's rows
        sim.ledger_flush();
        flush_air_ledger(frame);
    };
    export_frame(0);
    dump_air(0);
    const double dt = desc.simulation.dt;
    long long step = 0;
    int frames_done = 0;   // the last frame ended (the exit flush's label: on_step may end the run early)
    for (int frame = 0; frame < desc.simulation.frames; ++frame) {
        // the frame's end, a multiple of dt (not a sum of frames); AeroSimulator::step(t_stop) lands the frame's last step on it
        // exactly when that step starts past half of it (always after the first frame), and the relative 1e-12 is left for the
        // subtraction's round-off in a first frame of one or two steps
        const double t_stop = double(frame + 1) * dt;
        const auto t_frame = std::chrono::steady_clock::now();
        int steps = 0, sweeps_max = 0, capped = 0, flagged = 0, redo = 0;
        long long sweeps_sum = 0;
        bool stopped = false;
        while (t_stop - sim.stepper().time() > 1e-12 * t_stop) {
            StepResult r;
            try {
                r = sim.step(t_stop);
            } catch (const std::exception& e) {
                // as cs_run: log before anything is destroyed, and skip the destructors after a CUDA error (the device state is
                // unusable, and Thrust's vectors throw from their destructors when cudaFree fails)
                cs::log().error("fatal in frame {} (coupled step {}, t = {:.9g} s): {}", frame + 1, step, sim.stepper().time(), e.what());
                flush_csvs(frame + 1);   // S7 D6, A14: every CSV's buffered rows out before the process may exit (_Exit skips the destructors)
                log_sweep_crosscheck(sim);   // S7 phase 2 Task 1: the solves compared before the failure
                log_shell_factor(sim);       // S7 phase 2 Task 7: the factor's statistics and crosscheck before the failure
                spdlog::default_logger()->flush();
                const std::string what = e.what();
                if (what.find("CUDA") != std::string::npos || what.find("cuda") != std::string::npos) std::_Exit(3);
                throw;
            }
            std::optional<air::NvtxRange> io_range(std::in_place, "io");   // S7 section 4.4: the step's rows (to the sheet's row)
            stats.row(cs::step_stats_row(sim.shell_stats()));   // S7 D6: buffered, flushed once a frame (flush_csvs)
            if (air_out.ledger) sim.air().ledger_row(air_ledger.string().c_str());
            const LedgerRow& row = sim.ledger().back();
            cs::log().debug("step {:6d}  t {:.9g}  h {:.4g}{}  walls {:6d}  sweeps {}{}  r_p {:.3e}  r_d {:.3e}  mom_err {:.3e} of {:.3e}  "
                            "{:.1f} ms",
                            row.step, row.t, row.h, r.redo > 0 ? " (redo " + std::to_string(r.redo) + ")" : std::string(), row.n_walls,
                            row.sweeps, r.capped ? " (capped)" : "", r.r_p, r.r_d, r.mom_err, r.mom_err_bound, row.total_ms);
            ++step;
            ++steps;
            sweeps_sum += r.sweeps;
            sweeps_max = std::max(sweeps_max, r.sweeps);
            capped += r.capped ? 1 : 0;
            flagged += r.flagged ? 1 : 0;
            redo += r.redo;
            const SheetRecord s = sim.last_sheet_record();   // S7 D6: the device record of the step's readback
            sheet.row(sheet_row(double(row.step), sim.stepper().time(), row.h, s));
            if (sweep_log)   // S7 7.4 (phase 2 Task 2, P2-RC10): the committed attempt's sweeps, host values
                for (const SweepStat& st : sim.last_sweep_stats())
                    sweeps_csv.row({double(row.step), double(st.k), st.r_p, st.r_d, st.dv, coupling.eps_a + coupling.eps_r * st.dv});
            io_range.reset();
            if (r.cfl_stop) {   // S7 section 5.4: the step is committed and its rows are written; the run ends before the next
                cs::log().error("frame {} (coupled step {}): {}", frame + 1, row.step, r.stop_message);
                flush_csvs(frame + 1);   // S7 D6, A14
                log_monitors(sim);
                spdlog::default_logger()->flush();
                return kCflStop;
            }
            if (stops_run(s, coupled.stop_speed)) {
                if (s.finite)
                    cs::log().error("frame {} (coupled step {}, t = {:.9g} s): the sheet's largest speed {:.6g} m/s exceeds the stop speed "
                                    "{:.6g} m/s: the run is stopped (the last complete frame is {})",
                                    frame + 1, row.step, sim.stepper().time(), s.speed_max, coupled.stop_speed, frame);
                else
                    cs::log().error("frame {} (coupled step {}, t = {:.9g} s): the sheet's state is not finite: the run is stopped (the "
                                    "last complete frame is {})",
                                    frame + 1, row.step, sim.stepper().time(), frame);
                stopped = true;
                break;
            }
        }
        if (stopped) {
            flush_csvs(frame + 1);   // S7 D6, A14
            log_monitors(sim);
            spdlog::default_logger()->flush();
            return kRunStopped;
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_frame).count();
        const int walls = sim.ledger().empty() ? 0 : sim.ledger().back().n_walls;
        cs::log().info("frame {:4d}  t {:.6f}  steps {:4d}  sweeps mean {:.2f} max {}  capped {}  flagged {}  redo {}  walls {}  {:9.1f} ms",
                       frame + 1, sim.stepper().time(), steps, steps ? double(sweeps_sum) / steps : 0.0, sweeps_max, capped, flagged, redo,
                       walls, ms);
        flush_csvs(frame + 1);   // S7 D6, A14: the frame's rows of every CSV written out
        frames_done = frame + 1;
        export_frame(frame + 1);
        dump_air(frame + 1);
        if (options.on_step && !options.on_step(frame + 1)) break;
    }
    flush_csvs(frames_done);   // S7 D6, A14: at exit (nothing left when the last frame's flush wrote everything)
    log_monitors(sim);
    return 0;
}

SheetRecord sheet_record(const double* x, const double* v, const double* mass, int n_free) {
    SheetRecord s;
    double m_sum = 0.0;
    for (int i = 0; i < n_free; ++i) {
        const double m = mass[i];
        const double* xi = x + 3 * size_t(i);
        const double* vi = v + 3 * size_t(i);
        m_sum += m;
        for (int c = 0; c < 3; ++c) {
            s.finite = s.finite && std::isfinite(xi[c]) && std::isfinite(vi[c]);
            s.x[c] += m * xi[c];
            s.v[c] += m * vi[c];
        }
        const double speed = std::sqrt(vi[0] * vi[0] + vi[1] * vi[1] + vi[2] * vi[2]);
        if (std::isfinite(speed)) s.speed_max = std::max(s.speed_max, speed);
    }
    for (int c = 0; c < 3; ++c) {
        s.x[c] = m_sum > 0.0 ? s.x[c] / m_sum : 0.0;
        s.v[c] = m_sum > 0.0 ? s.v[c] / m_sum : 0.0;
    }
    return s;
}

bool stops_run(const SheetRecord& s, double stop_speed) {
    return !s.finite || (stop_speed > 0.0 && s.speed_max > stop_speed);
}

int parse_run_args(int argc, const char* const* argv, cs::RunOptions& options, CoupledRunOptions& coupled, std::string& error) {
    for (int i = 0; i < argc; ++i) {
        const std::string a = argv[i];
        const bool has_value = i + 1 < argc;
        if (a == "--frames" && has_value) {
            options.frames = std::atoi(argv[++i]);
        } else if (a == "--stop-speed" && has_value) {
            const char* text = argv[++i];
            char* end = nullptr;
            const double v = std::strtod(text, &end);
            if (end == text || *end != '\0' || !(v > 0.0)) {
                error = std::string("--stop-speed: expected a speed > 0 (m/s), got ") + text;
                return 2;
            }
            coupled.stop_speed = v;
        } else if (a == "--profile" && has_value) {
            const std::string p = argv[++i];
            if (p != "s7" && p != "legacy") {
                error = "--profile: expected s7 or legacy, got " + p;
                return 2;
            }
            coupled.overrides.emplace_back("acceleration.profile", p);
        } else if (a == "--set" && !has_value) {   // final review, item 10: the missing argument named, not "unknown argument"
            error = "--set: missing argument, expected <section.key>=<value>";
            return 2;
        } else if (a == "--set") {
            const std::string kv = argv[++i];
            const size_t eq = kv.find('=');
            if (eq == std::string::npos || eq == 0) {
                error = "--set: expected <section.key>=<value>, got " + kv;
                return 2;
            }
            const std::string key = kv.substr(0, eq), value = kv.substr(eq + 1);
            // a comment key (a name starting with '_', as the scenes' _superseded and _overrides) is no setting, and null is no value
            // the strict parser would take for one: both refused here, naming the key (the parser would pass them silently)
            for (size_t b = 0; b <= key.size();) {
                const size_t e = std::min(key.find('.', b), key.size());
                if (e > b && key[b] == '_') {
                    error = "--set " + key + ": '" + key.substr(b, e - b) + "' is a comment key (a name starting with '_'), not a setting";
                    return 2;
                }
                b = e + 1;
            }
            if (value == "null") {
                error = "--set " + key + ": null is not a value (omit the key to leave the setting unset)";
                return 2;
            }
            coupled.overrides.emplace_back(key, value);
        } else if (a == "--output" && has_value) {
            options.output_dir = argv[++i];
        } else if (a == "--tets") {
            options.export_tets = true;
        } else if (a == "--quiet") {
            options.quiet = true;
        } else {
            error = "unknown argument " + a;
            return 2;
        }
    }
    return 0;
}

}  // namespace couple
