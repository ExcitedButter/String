// S3 Task 6 (S3 §3.6, §4.1, §5; P7, P11): the coupled step on the real air, through the facade's adapter FacadeAir, on the
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// smoke scene app/config/aero/sheet_in_box.json: a 10 x 10 cm paper sheet (80 g/m^2) falling from rest under gravity -z in still
// air (an open 1 m box at fine_level 5; the scene's comment has the rest).
// (a) the scene's "air" key at load: the inline box scene's text, the coupled scene's fixed numbers, resolved_config.json's air
//     (inline, loads back to the same text; none without the section), the form {"scene": path} (relative to the scene file's
//     directory, comments allowed: the same text), and the refusals, each naming its key: an object expected, a "scene" member
//     that is neither a path nor an object (inline and in a file), another key beside a path, a path that cannot be opened,
//     scene.box.sheets inline and in a file; FacadeAir passes the facade's exceptions on
//     (scene.box.sheets: std::invalid_argument; an unknown key of scene.box, Cirrus's error: std::runtime_error), and the runner
//     run_coupled puts "air: " in front of them (the same exception types);
// (b) 10 coupled steps (AeroSimulator over FacadeAir, the scene's coupling section): every StepResult finite, sweeps <= k_max
//     (and >= min_sweeps: every step has walls), no pocket and no leak (leak_sum_m3 == 0: an open box), no wall-check flag, the
//     ledger's air_phase the facade's flow-map phase (step n mod flowmap_stride), the probe at step 0 with the plate's heave
//     added mass, the warm start through the adapter (from step 1 on J^0, at h / h_prev = 1, is the previous step's J_c on the
//     same walls, matched by triangle, axis and barycentric weights, to 1e-5 of max |J_c|: the facade reads it back from a float
//     channel), and the sheet's centre of mass falling at every step. mom_err / mom_err_bound is printed per step. With the
//     real air the bound is an estimate (S3 §4.7: the off-diagonals of the air's added-mass operator are not measured); the
//     assertion is mom_err <= mom_err_bound on the converged steps, and the margin measured here is a factor of about 300: at most
//     3.1e-3 of the bound (step 0, three sweeps; 4e-5 to 1.3e-4 on the one-sweep steps after it);
// (c) the same scene without its air (the shell alone, the same 10 step sizes): the coupled sheet has fallen less (added mass
//     and drag); the vacuum's fall is the implicit Euler free fall g h^2 n (n + 1) / 2 (1e-6; 3.1e-9 measured, the shell's
//     solve tolerances). Beyond the brief: a sheet started from rest feels its added mass before any drag, so the coupled fall
//     over the vacuum's is m / (m + m_a) with m_a the probe's (the plate's heave added mass, sum_f m_a,f = 1^T A 1): within 5 %
//     of it (0.5947 against 0.5840 measured, 1.8 % faster: m / (m + 1^T A 1) is the rigid plate's, and a free sheet's centre
//     falls at least as fast, since its response is not rigid; the gap is not the stop test's tolerance, whose residuals were
//     20 times below it from the second step on);
// (d) the adapter's other calls after the 10 steps: components (the first open; a null output with max > 0 refused), dump
//     (AIRDUMP2), ledger_row (the air's ledger), snapshot (the ring is full after flowmap_stride + 1 steps), discard outside a
//     step refused with std::logic_error (restore would not be: the snapshot exists), restore, and an 11th coupled step;
// (e) the runner couple::run_coupled (aero_run's and cs_run's) on the scene with simulation.dt = 2.5 h0, 2 frames: each frame is
//     h0, then half of what is left twice (the frame cap's rule), and lands exactly on its end (the ledger's t and h, written
//     by std::to_chars, read back exactly); stats.csv and the ledger have a row per coupled step, the air's ledger too,
//     surface_<n>.bgeo and fluid<NNNN>.airdump after frames 0, 1 and 2, resolved_config.json with the air; sheet.csv has the
//     state before the first step (step -1) and after each (t the ledger's t + h exactly, h the ledger's), finite, the centre of
//     mass falling at every step; and the stop rule (CoupledRunOptions::stop_speed, aero_run --stop-speed) with a stop speed below
//     the first step's largest speed ends the run after that step with kRunStopped (one ledger row, two sheet rows, no frame
//     written after frame 0);
// (f) cs_run's dispatch (the build's cs_run, CS_RUN_EXE; skipped without the apps, and off Windows: the command line is
//     cmd.exe's): the scene of (e) for one frame runs coupled
//     (the ledger's three rows, the air's dump and ledger), and the same scene without "air" runs uncoupled (one step in
//     stats.csv, no ledger) with a warning for its coupling section;
// (g) the pass-through: air::Air and FacadeAir built from the same text and driven by the same calls (the sheet of the scene,
//     falling and tilting, with a corner of known vertices whose triangles make solid faces at the sheet state's velocity; 3
//     steps: begin_step, walls, components, flowmap_phase, warm_start_J, the probe at the first step, two Robin solves, commit,
//     and snapshot refused before the ring is full) return the same values, every member of every struct and every per-wall
//     value bit for bit. This file includes air_facade.h for it (and air_types.h through it: no Cirrus header);
// (h) the runner's stop rule and aero_run's options, on the host: sheet_record over three vertices (the centre of mass and its
//     velocity with the lumped masses, the largest speed, finite) and stops_run (a speed above the stop speed stops, below does
//     not, a finite record at stop speed 0 never); with a NaN velocity or an infinite position injected the record is not finite
//     (the NaN left out of the largest speed) and the run stops at any stop speed, 0 included (S3 final review: a state that is
//     not finite ends a run whatever --stop-speed is; the speed threshold stays the scene's choice); parse_run_args takes
//     --stop-speed 50 and the other options, and refuses a stop speed of 0, -1, "abc", "50x", "nan" and a --stop-speed without its
//     value (2, the message naming it); kRunStopped is 4, aero_run's exit code for a stopped run, and (e) asserts that run_coupled
//     returns it.
// (i) S3 follow-up F3 (S3 final review): with logging.debug_check_penetration on, the shell's statistics of a coupled step
//     (AeroSimulator::shell_stats(), stats.csv) carry the debug sweep that Stepper::commit runs after the last solve: their
//     max_penetration is the stepper's own after the commit (it was the solves' 0 before), at each of three steps.
#include <air/air_facade.h>
#include <couple/aero_simulator.h>
#include <couple/coupled_run.h>
#include <couple/facade_air.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/run.h>
#include <solver/stepper.h>
#include <Eigen/Core>
#include <cuda_runtime.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using json = nlohmann::json;
namespace fs = std::filesystem;

const std::string kScene = std::string(CS_TEST_CONFIG_DIR) + "aero/sheet_in_box.json";
const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "couple_facade_smoke";
const std::string kCsRun = CS_RUN_EXE;   // "" when the build has no cs_run (CS_BUILD_APPS off)
constexpr int kSteps = 10;

bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }
bool finite(double x) { return std::isfinite(x); }

json read_json(const fs::path& path) {
    std::ifstream in(path);
    assert(in.good());
    return json::parse(in, nullptr, true, true);
}

// the parser's message for a scene, "" when it loads
std::string load_error(const json& scene, const std::string& base_dir) {
    try {
        (void)cs::parse_scene_desc(scene, base_dir);
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

// the sheet's centre of mass along z: the lumped masses of the free vertices (the whole sheet) over the stepper's positions
double centre_z(const cs::Stepper& st) {
    Eigen::Matrix3Xd X;
    st.positions(X);
    const std::vector<double>& m = st.scene().mass;
    double mz = 0.0, ms = 0.0;
    for (int i = 0; i < st.n_free(); ++i) {
        mz += m[size_t(i)] * X(2, i);
        ms += m[size_t(i)];
    }
    return mz / ms;
}

double sheet_mass(const cs::Stepper& st) {
    double ms = 0.0;
    for (int i = 0; i < st.n_free(); ++i) ms += st.scene().mass[size_t(i)];
    return ms;
}

// (a)
void test_schema() {
    const cs::SceneDesc desc = cs::load_scene_desc(kScene);
    const json file = read_json(kScene);
    assert(desc.air && desc.air->scene_file.empty());
    const json air = json::parse(desc.air->json_text);
    assert(desc.air->json_text == file.at("air").dump());
    assert(air.at("scene").at("test") == "box" && !air.at("scene").at("box").contains("sheets"));
    // the coupled scene's numbers (S3 §5's defaults; the plan's Global Constraints for the shell)
    assert(desc.coupling && desc.coupling->h0 == 4.9e-5 && desc.coupling->k_max == 8 && desc.coupling->min_sweeps == 1);
    assert(desc.coupling->eps_r == 1e-2 && desc.coupling->eps_a == 1e-6 && desc.coupling->beta.rule == "sheet_mass");
    assert(desc.newton.increment_velocity_tol == 3e-6 && desc.linear_solver.rel_tol == 1e-8 && desc.contact.K_min == 6);
    // resolved_config.json: the air inline, which loads back to the same text; a scene without the section writes none
    const json resolved = cs::scene_desc_to_json(desc);
    assert(resolved.at("air") == air);
    const cs::SceneDesc again = cs::parse_scene_desc(resolved, desc.base_dir);
    assert(again.air && again.air->json_text == desc.air->json_text && again.air->scene_file.empty());
    json plain = file;
    plain.erase("air");
    const cs::SceneDesc no_air = cs::parse_scene_desc(plain, desc.base_dir);
    assert(!no_air.air && !cs::scene_desc_to_json(no_air).contains("air"));

    // the form {"scene": path}, relative to the scene file's directory (here kOut), a comment key beside it
    fs::create_directories(kOut);
    {
        std::ofstream out(kOut / "air_box.json");
        out << "// S2's box scene of sheet_in_box.json (test_couple_facade_smoke), with a comment as a scene file may have\n"
            << file.at("air").dump(2) << "\n";
    }
    json by_path = file;
    by_path["air"] = {{"scene", "air_box.json"}, {"_note", "a comment key"}};
    const cs::SceneDesc from_file = cs::parse_scene_desc(by_path, kOut.string());
    assert(from_file.air && from_file.air->json_text == desc.air->json_text);
    assert(fs::path(from_file.air->scene_file).is_absolute() && fs::equivalent(from_file.air->scene_file, kOut / "air_box.json"));
    assert(cs::scene_desc_to_json(from_file).at("air") == air);   // resolved: the file's content inline

    // refusals, each naming its key
    std::vector<std::string> messages;
    auto refused = [&](const json& scene, std::initializer_list<const char*> parts) {
        const std::string e = load_error(scene, kOut.string());
        bool ok = !e.empty();
        for (const char* p : parts) ok = ok && contains(e, p);
        if (!ok) std::fprintf(stderr, "unexpected parser message: '%s'\n", e.c_str());
        assert(ok);
        messages.push_back(e);
    };
    json bad = file;
    bad["air"] = 3;
    refused(bad, {"air:", "expected an object"});
    bad["air"] = {{"simulator", "euler"}};
    refused(bad, {"air.scene", "expected a path (a string) or the \"scene\" object"});
    bad["air"] = {{"scene", 3}};
    refused(bad, {"air.scene", "expected a path (a string) or the \"scene\" object"});
    {
        std::ofstream out(kOut / "air_no_scene.json");
        out << json{{"simulator", "euler"}}.dump() << "\n";
    }
    bad = by_path;
    bad["air"]["scene"] = "air_no_scene.json";
    refused(bad, {"air.scene", "air_no_scene.json", "expected S2's box scene, with a \"scene\" object"});
    bad = by_path;
    bad["air"]["dump_stride"] = 1;
    refused(bad, {"air.dump_stride", "unknown key"});
    bad = by_path;
    bad["air"]["scene"] = "no_such_air_scene.json";
    refused(bad, {"air.scene", "cannot open", "no_such_air_scene.json"});
    bad = file;
    bad["air"]["scene"]["box"]["sheets"] = json::array();
    refused(bad, {"air.scene.box.sheets", "not allowed"});
    {
        json with_sheets = file.at("air");
        with_sheets["scene"]["box"]["sheets"] = json::array();
        std::ofstream out(kOut / "air_box_sheets.json");
        out << with_sheets.dump(2) << "\n";
    }
    bad = by_path;
    bad["air"]["scene"] = "air_box_sheets.json";
    refused(bad, {"air.scene", "air_box_sheets.json", "scene.box.sheets", "not allowed"});

    // FacadeAir passes the facade's exceptions on unchanged: its refusal of scene.box.sheets (std::invalid_argument) and Cirrus's
    // error for an unknown key of scene.box, a std::string the facade rethrows as std::runtime_error
    json sheets = air;
    sheets["scene"]["box"]["sheets"] = json::array();
    bool threw = false;
    try {
        couple::FacadeAir a(sheets.dump());
    } catch (const std::invalid_argument& e) {
        threw = contains(e.what(), "sheets");
        messages.push_back(e.what());
    }
    assert(threw);
    json unknown = air;
    unknown["scene"]["box"]["domain_tilez"] = json::array({1, 1, 1});
    threw = false;
    try {
        couple::FacadeAir a(unknown.dump());
    } catch (const std::runtime_error& e) {
        threw = contains(e.what(), "domain_tilez");
        messages.push_back(e.what());
    }
    assert(threw);
    // the runner names the section: "air: " in front of the facade's messages, the exception types kept
    auto runner_error = [&](const json& box_scene, bool invalid_argument) {
        cs::SceneDesc bad_air = desc;
        bad_air.air->json_text = box_scene.dump();
        bad_air.simulation.output_dir = (kOut / "bad_air").generic_string();
        cs::RunOptions opt;
        opt.quiet = true;
        std::string what;
        bool typed = false;
        try {
            (void)couple::run_coupled(bad_air, opt);
        } catch (const std::invalid_argument& e) {
            what = e.what();
            typed = invalid_argument;
        } catch (const std::runtime_error& e) {
            what = e.what();
            typed = !invalid_argument;
        }
        assert(typed && what.rfind("air: ", 0) == 0);
        messages.push_back(what);
        return what;
    };
    assert(contains(runner_error(sheets, true), "sheets") && contains(runner_error(unknown, false), "domain_tilez"));
    std::printf("(a) air: inline (%zu characters of JSON), resolved inline and loaded back, by path relative to the scene's directory "
                "the same text; refused:\n", desc.air->json_text.size());
    for (const std::string& m : messages) std::printf("      %s\n", m.c_str());
}

struct CoupledRun {
    std::vector<double> z, h;   // the centre after each step (z[0] the initial one) and the steps' sizes
    double mass = 0.0, m_a = 0.0;
};

// (b) and (d)
CoupledRun test_coupled_steps(const cs::SceneDesc& desc) {
    const cs::CouplingDesc& c = *desc.coupling;
    const int flowmap_stride = json::parse(desc.air->json_text).at("scene").at("flowmap_stride").get<int>();
    couple::AeroSimulator sim(desc, std::make_unique<couple::FacadeAir>(desc.air->json_text));
    CoupledRun run;
    run.mass = sheet_mass(sim.stepper());
    run.z.push_back(centre_z(sim.stepper()));
    std::printf("(b) %d coupled steps of sheet_in_box (sheet mass %.4e kg, %d vertices):\n", kSteps, run.mass, sim.stepper().n_vertices());
    std::printf("    step          h  walls iface sweeps capped       r_p       r_d       tol   mom_err     bound     ratio  probe  m_a_trace  phase      fall (m)\n");
    double worst_ratio = 0.0, worst_warm = 0.0;
    int converged = 0;
    std::vector<couple::Wall> prev_walls;
    std::vector<double> prev_Jc;
    for (int n = 0; n < kSteps; ++n) {
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const couple::StepDetail& d = sim.last_step();
        if (n > 0) {   // the warm start: the previous step's J_c on the same walls (h / h_prev = 1)
            double jc_max = 0.0, err = 0.0;
            for (double x : prev_Jc) jc_max = std::max(jc_max, std::fabs(x));
            for (size_t f = 0; f < d.walls.size(); ++f) {
                const couple::Wall& w = d.walls[f];
                size_t g = 0;
                while (g < prev_walls.size() &&
                       !(prev_walls[g].triangle == w.triangle && prev_walls[g].axis == w.axis && std::fabs(prev_walls[g].b[0] - w.b[0]) <= 1e-6 &&
                         std::fabs(prev_walls[g].b[1] - w.b[1]) <= 1e-6 && std::fabs(prev_walls[g].b[2] - w.b[2]) <= 1e-6))
                    ++g;
                assert(g < prev_walls.size());   // the sheet has moved a micrometre: the same walls
                err = std::max(err, std::fabs(d.J0[f] - prev_Jc[g]));
            }
            assert(jc_max > 0.0 && err <= 1e-5 * jc_max);
            worst_warm = std::max(worst_warm, err / jc_max);
        }
        prev_walls = d.walls;
        prev_Jc = d.J_c;
        assert(finite(r.h) && r.h > 0.0 && finite(r.r_p) && finite(r.r_d) && finite(r.dv) && finite(r.mom_err) && finite(r.mom_err_bound));
        assert(finite(row.J_norm) && finite(row.mom_tan) && finite(row.m_a_trace) && finite(row.wall_move_cells));
        assert(r.sweeps == row.sweeps && r.h == row.h && row.step == n);
        assert(r.sweeps <= c.k_max);
        assert(row.n_walls > 0 && row.n_interface > 0 && r.sweeps >= c.min_sweeps);   // the sheet is in the air at every step
        assert(row.leak_sum_m3 == 0.0 && row.leak_max_m3 == 0.0 && row.n_pockets == 0);   // an open box: no pocket, no leak
        assert(!r.flagged && row.flagged == 0);
        assert(row.air_phase == n % flowmap_stride);
        assert(row.probe == (n == 0 ? 1 : 0) && (n > 0 || row.m_a_trace > 0.0));
        if (n == 0) run.m_a = row.m_a_trace;
        run.h.push_back(r.h);
        run.z.push_back(centre_z(sim.stepper()));
        assert(run.z.back() < run.z[run.z.size() - 2]);   // the sheet falls at every step
        const double tol = c.eps_a + c.eps_r * r.dv;
        const double ratio = r.mom_err / r.mom_err_bound;
        if (!r.capped) {
            ++converged;
            worst_ratio = std::max(worst_ratio, ratio);
        }
        std::printf("    %4d  %.3e  %5d %5d %6d %6d  %.2e  %.2e  %.2e  %.2e  %.2e  %.2e  %5d  %.3e  %5d  %.4e\n", n, r.h, row.n_walls,
                    row.n_interface, r.sweeps, r.capped ? 1 : 0, r.r_p, r.r_d, tol, r.mom_err, r.mom_err_bound, ratio, row.probe,
                    row.m_a_trace, row.air_phase, run.z[0] - run.z.back());
    }
    std::printf("    %d of %d steps converged; mom_err / mom_err_bound on them up to %.2e (the bound an estimate with the real air, "
                "S3 §4.7; asserted at the bound; measured margin %.0fx); the warm start J^0 against the previous J_c: up to %.2e of "
                "max |J_c|\n", converged, kSteps, worst_ratio, 1.0 / worst_ratio, worst_warm);
    assert(converged > 0 && worst_ratio <= 1.0);

    // (d) the adapter's other calls, on the run's air
    couple::AirModel& air = sim.air();
    std::vector<couple::Component> comps(8);
    const int n_comp = air.components(comps.data(), int(comps.size()));
    assert(n_comp >= 1 && comps[0].open == 1 && comps[0].cells > 0);
    bool threw = false;
    try {
        (void)air.components(nullptr, 1);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);
    const fs::path dump = kOut / "after_10_steps.airdump", air_ledger = kOut / "air_ledger_row.csv";
    fs::remove(dump);
    fs::remove(air_ledger);
    air.dump(dump.string().c_str());
    {
        std::ifstream in(dump, std::ios::binary);
        char magic[8] = {};
        in.read(magic, 8);
        assert(in.good() && std::string(magic, 8) == "AIRDUMP2");
    }
    air.ledger_row(air_ledger.string().c_str());
    air.flush_ledger();   // S7 A14: the rows are buffered until a flush
    int air_lines = 0, air_comment_lines = 0;
    {
        std::ifstream in(air_ledger);
        std::string line;
        while (std::getline(in, line)) {
            ++air_lines;
            air_comment_lines += (!line.empty() && line[0] == '#') ? 1 : 0;
        }
    }
    assert(air_lines == air_comment_lines + 2);   // the header lines, the column names, one row
    air.snapshot();   // the ring is full after flowmap_stride + 1 steps
    threw = false;
    try {
        air.discard();   // outside a step: refused, the snapshot notwithstanding (restore() would not be)
    } catch (const std::logic_error&) {
        threw = true;
    }
    assert(threw);
    air.restore();    // back to the snapshot, no step in between
    const couple::StepResult r = sim.step();
    assert(finite(r.mom_err) && r.sweeps >= 1 && r.sweeps <= c.k_max && centre_z(sim.stepper()) < run.z.back());
    std::printf("(d) components %d (the first open, %d cells), the dump AIRDUMP2 (%lld bytes), the air's ledger row (%d header lines), "
                "snapshot after %d steps, discard outside a step refused, restore, then step %d: %d sweeps\n", n_comp, comps[0].cells,
                (long long)fs::file_size(dump), air_comment_lines, kSteps, kSteps, r.sweeps);
    return run;
}

// (c)
void test_vacuum(const cs::SceneDesc& desc, const CoupledRun& run) {
    cs::SceneDesc vacuum = desc;
    vacuum.air.reset();
    vacuum.coupling.reset();
    cs::Stepper st(cs::build_scene(vacuum));
    st.set_time_based(true);   // as the coupled run's shell
    assert(centre_z(st) == run.z[0]);
    for (double h : run.h) {
        st.set_step(h);
        st.step();
    }
    const double g = 9.81, n = double(run.h.size());
    const double fall_vac = run.z[0] - centre_z(st), fall_air = run.z[0] - run.z.back();
    double expect = 0.0, v = 0.0;   // implicit Euler from rest: v += g h, z -= v h
    for (double h : run.h) {
        v += g * h;
        expect += v * h;
    }
    std::printf("(c) after %d steps the sheet has fallen %.6e m in air and %.9e m in vacuum (implicit Euler %.9e m, relative %.2e; "
                "g h^2 n (n + 1) / 2 with h = %.3e s: %.9e m); air / vacuum = %.4f, the added-mass prediction m / (m + m_a) = "
                "%.4e / (%.4e + %.4e) = %.4f\n",
                int(n), fall_air, fall_vac, expect, std::fabs(fall_vac - expect) / expect, run.h[0], g * run.h[0] * run.h[0] * n * (n + 1) / 2,
                fall_air / fall_vac, run.mass, run.mass, run.m_a, run.mass / (run.mass + run.m_a));
    assert(std::fabs(fall_vac - expect) <= 1e-6 * expect);
    assert(fall_air > 0.0 && fall_air < fall_vac);
    const double predicted = run.mass / (run.mass + run.m_a);
    assert(std::fabs(fall_air / fall_vac / predicted - 1.0) <= 0.05);
}

std::vector<std::vector<double>> read_csv_rows(const fs::path& path, std::vector<std::string>& header) {
    std::ifstream in(path);
    assert(in.good());
    std::string line;
    std::vector<std::vector<double>> rows;
    header.clear();
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::stringstream s(line);
        std::string cell;
        if (header.empty()) {
            while (std::getline(s, cell, ',')) header.push_back(cell);
            continue;
        }
        std::vector<double> row;
        while (std::getline(s, cell, ',')) row.push_back(std::stod(cell));
        assert(row.size() == header.size());
        rows.push_back(std::move(row));
    }
    return rows;
}

size_t column(const std::vector<std::string>& header, const std::string& name) {
    const auto it = std::find(header.begin(), header.end(), name);
    assert(it != header.end());
    return size_t(it - header.begin());
}

// (e)
void test_runner(cs::SceneDesc desc) {
    const double h0 = desc.coupling->h0, dt = 2.5 * h0;
    desc.simulation.dt = dt;
    const fs::path dir = kOut / "run";
    fs::remove_all(dir);
    cs::RunOptions opt;
    opt.frames = 2;
    opt.output_dir = dir.string();
    opt.quiet = true;
    couple::CoupledRunOptions legacy;   // S3's step rule, which (e) checks: the legacy profile (S7's fixed step: test_couple_step_policy)
    legacy.profile = cs::Profile::Legacy;
    assert(couple::run_coupled(desc, opt, legacy) == 0);
    std::vector<std::string> header;
    const auto ledger = read_csv_rows(dir / "ledger.csv", header);
    const size_t ct = column(header, "t"), ch = column(header, "h");
    std::vector<std::string> stats_header;
    const auto stats = read_csv_rows(dir / "stats.csv", stats_header);
    std::vector<std::string> air_header;
    const auto air_rows = read_csv_rows(dir / "air_ledger.csv", air_header);
    assert(ledger.size() == 6 && stats.size() == 6 && air_rows.size() == 6);
    for (int frame = 0; frame < 2; ++frame) {
        const auto& a = ledger[size_t(3 * frame)];
        const auto& b = ledger[size_t(3 * frame + 1)];
        const auto& e = ledger[size_t(3 * frame + 2)];
        const double t0 = double(frame) * dt, t1 = double(frame + 1) * dt;
        assert(a[ct] == t0);                                  // the frame starts on its start, exactly
        assert(a[ch] == h0);                                  // a full step: 2 h0 < 2.5 h0
        assert(b[ch] == 0.5 * (t1 - b[ct]));                  // 2 h0 >= what is left: half of it
        assert(e[ch] == t1 - e[ct] && e[ct] + e[ch] == t1);   // the last step lands on the frame's end, exactly
        std::printf("(e) frame %d: steps of %.6e, %.6e, %.6e s from t = %.9g s, ending at %.17g s = %d dt\n", frame + 1, a[ch], b[ch],
                    e[ch], a[ct], e[ct] + e[ch], frame + 1);
    }
    for (const char* f : {"resolved_config.json", "surface_0.bgeo", "surface_1.bgeo", "surface_2.bgeo", "fluid0000.airdump",
                          "fluid0001.airdump", "fluid0002.airdump"})
        assert(fs::exists(dir / f));
    assert(read_json(dir / "resolved_config.json").contains("air"));
    std::printf("(e) the runner wrote %zu ledger rows of %zu columns, %zu stats rows, %zu air ledger rows, surface_0-2.bgeo, "
                "fluid0000-0002.airdump and resolved_config.json with the air\n", ledger.size(), header.size(), stats.size(), air_rows.size());

    // sheet.csv: the state before the first step and after each coupled step
    std::vector<std::string> sheet_header;
    const auto sheet = read_csv_rows(dir / "sheet.csv", sheet_header);
    const size_t s_step = column(sheet_header, "step"), s_t = column(sheet_header, "t"), s_h = column(sheet_header, "h"),
                 s_z = column(sheet_header, "z_c"), s_vz = column(sheet_header, "vz_c"), s_vmax = column(sheet_header, "speed_max"),
                 s_fin = column(sheet_header, "finite");
    assert(sheet_header.size() == 11 && sheet.size() == ledger.size() + 1);
    assert(sheet[0][s_step] == -1.0 && sheet[0][s_t] == 0.0 && sheet[0][s_h] == 0.0 && sheet[0][s_vmax] == 0.0 && sheet[0][s_fin] == 1.0);
    for (size_t k = 0; k < ledger.size(); ++k) {
        const std::vector<double>& s = sheet[k + 1];
        assert(s[s_step] == double(k) && s[s_t] == ledger[k][ct] + ledger[k][ch] && s[s_h] == ledger[k][ch]);
        assert(s[s_fin] == 1.0 && s[s_z] < sheet[k][s_z] && s[s_vz] < 0.0 && s[s_vmax] >= -s[s_vz]);
    }
    std::printf("(e) sheet.csv: %zu rows (step -1, then one per coupled step, t = the ledger's t + h); the centre of mass from z = "
                "%.9f m to %.9f m, falling at %.4e m/s after the last step, the largest speed %.4e m/s\n", sheet.size(),
                sheet.front()[s_z], sheet.back()[s_z], sheet.back()[s_vz], sheet.back()[s_vmax]);

    // the stop rule: a stop speed below the first step's largest speed ends the run after that step
    const fs::path sdir = kOut / "run_stopped";
    fs::remove_all(sdir);
    cs::RunOptions sopt = opt;
    sopt.output_dir = sdir.string();
    couple::CoupledRunOptions stop = legacy;
    stop.stop_speed = 1e-9;
    assert(couple::run_coupled(desc, sopt, stop) == couple::kRunStopped);
    std::vector<std::string> sh, lh;
    const auto stopped_sheet = read_csv_rows(sdir / "sheet.csv", sh);
    const auto stopped_ledger = read_csv_rows(sdir / "ledger.csv", lh);
    assert(stopped_ledger.size() == 1 && stopped_sheet.size() == 2 && stopped_sheet[1][s_vmax] > stop.stop_speed);
    assert(stopped_sheet[1][s_t] == sheet[1][s_t] && stopped_sheet[1][s_z] == sheet[1][s_z]);   // the same first step
    assert(fs::exists(sdir / "surface_0.bgeo") && !fs::exists(sdir / "surface_1.bgeo"));
    std::printf("(e) the stop speed %.0e m/s ends the run after its first step (largest speed %.4e m/s): run_coupled returned %d, "
                "1 ledger row, 2 sheet rows, no surface after frame 0\n", stop.stop_speed, stopped_sheet[1][s_vmax], couple::kRunStopped);
}

// (f)
void test_cs_run_dispatch(const cs::SceneDesc& desc) {
#ifndef _WIN32
    (void)desc;
    std::printf("(f) skipped: its command line is cmd.exe's (Windows only)\n");
#else
    if (kCsRun.empty()) {
        std::printf("(f) skipped: the build has no cs_run\n");
        return;
    }
    json scene = read_json(kScene);
    scene["simulation"]["dt"] = 2.5 * desc.coupling->h0;
    scene["simulation"]["frames"] = 1;
    auto run = [&](const json& sc, const std::string& name) {
        const fs::path dir = kOut / name, file = kOut / (name + ".json"), log = kOut / (name + ".log");
        fs::remove_all(dir);
        json s = sc;
        s["simulation"]["output_dir"] = dir.generic_string();
        {
            std::ofstream out(file);
            out << s.dump(2) << "\n";
        }
        // cmd.exe strips the outer pair of quotes
        const std::string cmd = "\"\"" + kCsRun + "\" \"" + file.string() + "\" > \"" + log.string() + "\" 2>&1\"";
        const int rc = std::system(cmd.c_str());
        std::ifstream in(log);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        if (rc != 0) std::fprintf(stderr, "%s exited with %d:\n%s\n", cmd.c_str(), rc, text.c_str());
        assert(rc == 0);
        return std::make_pair(dir, text);
    };
    [[maybe_unused]] const auto [coupled, coupled_log] = run(scene, "cs_run_coupled");
    std::vector<std::string> header;
    assert(read_csv_rows(coupled / "ledger.csv", header).size() == 3 && read_csv_rows(coupled / "stats.csv", header).size() == 3);
    assert(fs::exists(coupled / "air_ledger.csv") && fs::exists(coupled / "fluid0001.airdump") && fs::exists(coupled / "surface_1.bgeo"));
    json no_air = scene;
    no_air.erase("air");
    [[maybe_unused]] const auto [plain, plain_log] = run(no_air, "cs_run_uncoupled");
    assert(read_csv_rows(plain / "stats.csv", header).size() == 1 && !fs::exists(plain / "ledger.csv") && fs::exists(plain / "surface_1.bgeo"));
    assert(contains(plain_log, "a coupling section without an air section"));
    std::printf("(f) cs_run: the scene with \"air\" ran coupled (3 coupled steps in the ledger and stats.csv, the air's dump and ledger); "
                "without \"air\" it ran uncoupled (1 step, no ledger) and warned about its coupling section\n");
#endif
}

// (g)
template <class T> T* to_device(const std::vector<T>& host) {
    T* d = nullptr;
    assert(cudaMalloc(&d, host.size() * sizeof(T)) == cudaSuccess);
    assert(cudaMemcpy(d, host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice) == cudaSuccess);
    return d;
}

bool same_bits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }

bool same_values(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (!same_bits(a[i], b[i])) return false;
    return true;
}

bool same(const air::SolveInfo& a, const couple::SolveInfo& c) { return a.iters == c.iters && same_bits(a.residual, c.residual) && a.converged == c.converged; }

void test_pass_through(const cs::SceneDesc& desc) {
    const cs::Scene scene = cs::build_scene(desc);
    const std::vector<int3> tris = scene.cloth_triangles();
    std::vector<int> flat;
    for (const int3& t : tris) flat.insert(flat.end(), {t.x, t.y, t.z});
    const int nv = scene.n_vertices, nt = int(tris.size());
    std::vector<double> x(size_t(3 * nv)), v(size_t(3 * nv), 0.0);
    for (int i = 0; i < nv; ++i) {
        for (int k = 0; k < 3; ++k) x[size_t(3 * i + k)] = scene.x0(k, i);
        v[size_t(3 * i + 2)] = -0.02 - 0.1 * (scene.x0(0, i) - 0.5);   // falling at 2 cm/s and tilting about y
    }
    std::vector<uint8_t> known(size_t(nv), 0);   // a corner of the sheet known (held or prescribed), at the velocities above
    for (int i = 0; i < nv; ++i) known[size_t(i)] = (scene.x0(0, i) < 0.4675 && scene.x0(1, i) < 0.4675) ? 1 : 0;
    double* d_x = to_device(x);
    double* d_v = to_device(v);
    uint8_t* d_known = to_device(known);

    air::SceneDesc text;
    text.json_text = desc.air->json_text.c_str();
    air::Air direct(text);
    couple::FacadeAir adapter(desc.air->json_text);
    direct.set_sheet(air::SheetMesh{nv, nt, flat.data()});
    adapter.set_sheet(couple::SheetMesh{nv, nt, flat.data()});
    assert(direct.initial_dt_cfl() == adapter.initial_dt_cfl());
    const double h = desc.coupling->h0;
    int walls_total = 0, solid_faces = 0;
    for (int n = 0; n < 3; ++n) {
        const double t = n * h;
        const air::StepInfo a = direct.begin_step(t, h, air::SheetState{d_x, d_v, d_known});
        const couple::StepInfo c = adapter.begin_step(t, h, couple::SheetState{d_x, d_v, d_known});
        assert(same_bits(a.dx_band, c.dx_band) && a.n_leaf_cells == c.n_leaf_cells && a.n_particles == c.n_particles);
        assert(a.n_band_tiles == c.n_band_tiles && a.n_walls == c.n_walls && a.n_components == c.n_components && a.n_pockets == c.n_pockets);
        assert(a.n_solid_faces == c.n_solid_faces && a.n_solid_faces > 0 && a.particles_removed_at_walls == c.particles_removed_at_walls);
        solid_faces = a.n_solid_faces;
        assert(a.faces_replaced_sl == c.faces_replaced_sl && a.scatter_skips == c.scatter_skips);
        assert(same_bits(a.snapshot_ms, 0.0) && same_bits(c.snapshot_ms, 0.0) && same_bits(a.restore_ms, 0.0) && same_bits(c.restore_ms, 0.0));
        const air::WallList wa = direct.walls();
        const couple::WallList wc = adapter.walls();
        assert(wa.n == wc.n && wa.n == a.n_walls && wa.n > 0);
        const size_t nw = size_t(wa.n);
        walls_total += wa.n;
        std::vector<double> sigma(nw), beta(nw), w_c(nw);
        for (size_t f = 0; f < nw; ++f) {
            const air::Wall& p = wa.host_walls[f];
            const couple::Wall& q = wc.host_walls[f];
            assert(p.tile == q.tile && p.cell == q.cell && p.axis == q.axis && p.triangle == q.triangle && p.pocket_side == q.pocket_side);
            assert(same_bits(p.b[0], q.b[0]) && same_bits(p.b[1], q.b[1]) && same_bits(p.b[2], q.b[2]));
            assert(same_bits(p.tau, q.tau) && same_bits(p.area, q.area));
            beta[f] = 0.08 * p.area * std::max(std::fabs(p.tau), 1e-3);
            sigma[f] = -0.02 * p.tau;
            w_c[f] = -0.021 * p.tau;
        }
        std::vector<air::Component> ca(4);
        std::vector<couple::Component> cc(4);
        const int na = direct.components(ca.data(), 4), nc = adapter.components(cc.data(), 4);
        assert(na == nc && na >= 1);
        for (int k = 0; k < std::min(na, 4); ++k)
            assert(ca[size_t(k)].cells == cc[size_t(k)].cells && ca[size_t(k)].open == cc[size_t(k)].open && same_bits(ca[size_t(k)].area_W, cc[size_t(k)].area_W) &&
                   same_bits(ca[size_t(k)].area_internal, cc[size_t(k)].area_internal) && same_bits(ca[size_t(k)].Q, cc[size_t(k)].Q) &&
                   same_bits(ca[size_t(k)].mean_x, cc[size_t(k)].mean_x));
        assert(direct.flowmap_phase() == adapter.flowmap_phase());
        std::vector<double> ja(nw), jc(nw), nua(nw), nuc(nw);
        direct.warm_start_J(ja.data());
        adapter.warm_start_J(jc.data());
        assert(same_values(ja, jc));
        if (n == 0) {
            direct.probe(ja.data());
            adapter.probe(jc.data());
            assert(same_values(ja, jc));
        }
        for (int k = 0; k < 2; ++k) {
            air::SolveInfo sa;
            couple::SolveInfo sc;
            direct.robin_solve(sigma.data(), beta.data(), ja.data(), nua.data(), &sa);
            adapter.robin_solve(sigma.data(), beta.data(), jc.data(), nuc.data(), &sc);
            assert(same(sa, sc) && same_values(ja, jc) && same_values(nua, nuc));
            for (size_t f = 0; f < nw; ++f) sigma[f] += 0.5 * (nua[f] - sigma[f]);
        }
        const air::CommitInfo ka = direct.commit(w_c.data(), ja.data());
        const couple::CommitInfo kc = adapter.commit(w_c.data(), jc.data());
        assert(same(ka.solve, kc.solve) && same_bits(ka.dt_cfl, kc.dt_cfl) && same_bits(ka.leak_sum_m3, kc.leak_sum_m3) &&
               same_bits(ka.leak_max_m3, kc.leak_max_m3) && same_values(ja, jc));
    }
    // the ring holds 4 of its 7 grids after 3 steps: both refuse a snapshot alike
    std::string ea, ec;
    try {
        direct.snapshot();
    } catch (const std::logic_error& e) {
        ea = e.what();
    }
    try {
        adapter.snapshot();
    } catch (const std::logic_error& e) {
        ec = e.what();
    }
    assert(!ea.empty() && ea == ec);
    cudaFree(d_x);
    cudaFree(d_v);
    cudaFree(d_known);
    std::printf("(g) air::Air and FacadeAir from the same text, 3 steps of a falling, tilting sheet with a known corner (%d walls in all, "
                "%d solid faces at the last step): StepInfo, the walls, the components, the phase, the warm start, the probe, 2 Robin "
                "solves and the commit equal bit for bit; snapshot refused alike (%s)\n", walls_total, solid_faces, ea.c_str());
}

// (h)
void test_stop_rule_and_options() {
    static_assert(couple::kRunStopped == 4, "aero_run's exit code for a stopped run");
    // three vertices: x column-major 3 x n (as Eigen::Matrix3Xd), masses 1, 1, 2
    std::vector<double> x = {0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 1.0, 1.0};
    std::vector<double> v = {0.0, 0.0, -1.0, 0.0, 0.0, -2.0, 0.0, 3.0, -3.0};
    const std::vector<double> m = {1.0, 1.0, 2.0};
    couple::SheetRecord s = couple::sheet_record(x.data(), v.data(), m.data(), 3);
    assert(s.finite && s.x[0] == 0.25 && s.x[1] == 0.5 && s.x[2] == 1.0);
    assert(s.v[0] == 0.0 && s.v[1] == 1.5 && s.v[2] == -2.25);
    assert(std::fabs(s.speed_max - std::sqrt(18.0)) <= 1e-15);
    assert(couple::stops_run(s, 4.0) && !couple::stops_run(s, 5.0) && !couple::stops_run(s, 0.0));
    // a NaN velocity: not finite, the NaN left out of the largest speed; the run stops at any stop speed, 0 (none given) included
    v[4] = std::nan("");
    s = couple::sheet_record(x.data(), v.data(), m.data(), 3);
    assert(!s.finite && std::fabs(s.speed_max - std::sqrt(18.0)) <= 1e-15);
    assert(couple::stops_run(s, 50.0) && couple::stops_run(s, 1e300) && couple::stops_run(s, 0.0));
    // an infinite position (the velocities finite again)
    v[4] = 0.0;
    x[6] = std::numeric_limits<double>::infinity();
    s = couple::sheet_record(x.data(), v.data(), m.data(), 3);
    assert(!s.finite && couple::stops_run(s, 50.0) && couple::stops_run(s, 0.0));
    // only the first n_free vertices count
    s = couple::sheet_record(x.data(), v.data(), m.data(), 2);
    assert(s.finite && s.speed_max == 2.0 && s.v[2] == -1.5);

    // aero_run's options after the scene
    auto parse = [](std::vector<const char*> args, cs::RunOptions& o, couple::CoupledRunOptions& c, std::string& error) {
        return couple::parse_run_args(int(args.size()), args.data(), o, c, error);
    };
    {
        cs::RunOptions o;
        couple::CoupledRunOptions c;
        std::string error;
        assert(parse({"--stop-speed", "50", "--frames", "3", "--output", "dir", "--tets", "--quiet"}, o, c, error) == 0);
        assert(c.stop_speed == 50.0 && o.frames && *o.frames == 3 && o.output_dir && *o.output_dir == "dir" && o.export_tets && o.quiet);
        assert(error.empty());
    }
    for (const char* bad : {"0", "-1", "abc", "50x", "nan", ""}) {
        cs::RunOptions o;
        couple::CoupledRunOptions c;
        std::string error;
        assert(parse({"--stop-speed", bad}, o, c, error) == 2);
        assert(contains(error, "--stop-speed") && c.stop_speed == 0.0);
    }
    {
        cs::RunOptions o;
        couple::CoupledRunOptions c;
        std::string error;
        assert(parse({"--quiet", "--stop-speed"}, o, c, error) == 2 && contains(error, "unknown argument --stop-speed"));
        assert(parse({"--speed", "5"}, o, c, error) == 2 && contains(error, "unknown argument --speed"));
    }
    std::printf("(h) the stop rule: a record of three vertices (centre (0.25, 0.5, 1), velocity (0, 1.5, -2.25), largest speed "
                "%.6f) stops above its speed only, never at stop speed 0; a NaN velocity or an infinite position makes it not finite "
                "and stops the run at any stop speed, 0 included; aero_run's options parsed, --stop-speed 0, -1, abc, 50x, nan, \"\" "
                "and a missing value refused (2); kRunStopped = %d\n", std::sqrt(18.0), couple::kRunStopped);
}

// (i) F3: the shell's statistics of a coupled step hold the commit's debug sweep
void test_shell_stats_penetration(cs::SceneDesc desc) {
    desc.logging.debug_check_penetration = true;   // the sweep runs in Stepper::commit, after the last solve's statistics were copied
    couple::AeroSimulator sim(desc, std::make_unique<couple::FacadeAir>(desc.air->json_text));
    double value = 0.0;
    for (int n = 0; n < 3; ++n) {
        (void)sim.step();
        value = sim.stepper().last_stats().max_penetration;
        // the sweep's value, not the solves' 0 (-1e30 on a step whose last CCD has no candidate pair, as cs_run's stats.csv)
        assert(value != 0.0 && sim.shell_stats().max_penetration == value);
    }
    std::printf("(i) logging.debug_check_penetration on: shell_stats().max_penetration is the stepper's own after the commit at each "
                "of 3 steps (%.6g)\n", value);
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // this file's lines in order with the air's own output
    try {
        test_stop_rule_and_options();
        test_schema();
        const cs::SceneDesc desc = cs::load_scene_desc(kScene);
        const CoupledRun run = test_coupled_steps(desc);
        test_vacuum(desc, run);
        test_shell_stats_penetration(desc);
        test_runner(desc);
        test_cs_run_dispatch(desc);
        test_pass_through(desc);
        std::printf("test_couple_facade_smoke: PASS\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_facade_smoke: exception: %s\n", e.what());
        return 1;
    }
}
