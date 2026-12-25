// S7 section 5.8 item 1: the fixed CFL step. (a) the rule on every committed coupled config (app/config/aero/*.json with an air
// section: n = ceil(dt / h_raw), h = dt / n <= h_raw; at C = 1.0, 0.75 and 0.5), and section 5.2's table where it gives the steps
// a frame; (b) the frame landing: n equal steps a frame, each frame ending at (f + 1) dt to 1e-12 relative; (b') the policy in use is
// the ledger's: step_policy 1 with the fixed h, 0 with the legacy rule's h (the two-argument constructor), 2 with h0's, and the cfl
// column air.driver.cfl h / dt_cfl under each; (c) a held vertex released exactly at t_r, and the glide's own held strip released at
// t_r = 1.05 s = 210 frames x 20 steps; (d) the monitors: a synthetic dryer at 1.6 x U_bc stops the step (cfl_stop, section 5.4's
// message), a CFL number above C < 1 is counted, one above 0.5 at flowmap_stride 5 is counted with the trace's counts; (e) a redo
// under the fixed step: h / 2 once, the next step back at h, the frame still ending at (f + 1) dt; (f) the h0 policy keeps S3M's
// forced steps bit for bit; (g) run_coupled returns exit code 6 on (d)'s dryer.
#undef NDEBUG
#include <couple/aero_simulator.h>
#include <couple/facade_air.h>
#include <couple/mock_air.h>
#include <couple/step_policy.h>
#include <scene/acceleration.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <couple/coupled_run.h>
#include <nlohmann/json.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;
const std::string kAero = std::string(CS_TEST_CONFIG_DIR) + "aero/";

// the policy's inputs of a committed coupled config, as AeroSimulator computes them (couple::policy_inputs, step_policy.h)
couple::StepPolicyInputs inputs_of(const std::string& name, double C) {
    const cs::SceneDesc desc = cs::load_scene_desc(kAero + name);
    couple::FacadeAir air(desc.air->json_text);
    cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::S7);
    acc.cfl = C;
    return couple::policy_inputs(desc, cs::build_scene(desc), air, acc);
}

// a box scene of the air alone (the V4 matrix's {"scene": path} targets, app/config/aero/v4_air_*.json): not a scene of the shell's
// parser, and not a coupled config
bool is_air_scene(const std::filesystem::path& path) {
    const json j = json::parse(std::ifstream(path), nullptr, true, true);
    return j.is_object() && j.contains("driver") && j.contains("scene") && !j.contains("bodies");
}

void table() {
    // section 5.2's steps a frame at C = 1.0, 0.75, 0.5 (0: not given there). launch_e1 and launch_e2: 14, not the table's 15 — the
    // table's dz for them is an estimate ([E], "which the code computes at the start": about 1.2 m, launch_e4's height), while their
    // sheet starts 0.25 m lower (translation z 0.967 m against e4's 1.217 m): dz 0.952 m, U_s 5.15 m/s, dx_b / (c_s U_s) 3.79e-4 s
    struct Row { const char* config; int c1, c075, c05; };
    const Row rows[] = {{"teaser_glide3.json", 20, 26, 39}, {"launch_e4.json", 20, 26, 39}, {"teaser.json", 10, 13, 20},
                        {"teaser_glide.json", 20, 0, 0},    {"teaser_glide2.json", 20, 0, 0}, {"launch_e1.json", 14, 0, 0},
                        {"launch_e2.json", 14, 0, 0},       {"v6b_folded_jet.json", 20, 0, 0}, {"v4_sigma_55_k8.json", 8, 0, 0},
                        {"v4_stream_sigma_300_k8.json", 10, 0, 0}};
    // every committed coupled config, grouped by its air section so that one facade serves a group (the V4 family shares a few)
    std::map<std::string, std::vector<std::filesystem::path>> groups;
    for (const auto& e : std::filesystem::directory_iterator(kAero)) {
        if (e.path().extension() != ".json" || is_air_scene(e.path())) continue;
        const cs::SceneDesc desc = cs::load_scene_desc(e.path().string());
        if (desc.air) groups[desc.air->json_text].push_back(e.path());   // the shell-only demos have none
    }
    int configs = 0, checked_rows = 0;
    for (const auto& [air_json, paths] : groups) {
        couple::FacadeAir air(air_json);   // one at a time: destroyed before the next group's
        for (const std::filesystem::path& path : paths) {
            const cs::SceneDesc desc = cs::load_scene_desc(path.string());
            const cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::S7);
            couple::StepPolicyInputs in = couple::policy_inputs(desc, cs::build_scene(desc), air, acc);
            const std::string name = path.filename().string();
            const Row* row = nullptr;
            for (const Row& r : rows) if (name == r.config) row = &r;
            const double Cs[3] = {1.0, 0.75, 0.5};
            for (int k = 0; k < 3; ++k) {
                in.C = Cs[k];
                const couple::StepPolicyResult s = couple::cfl_step(in);
                assert(s.h <= s.h_raw * (1 + 1e-12));                                                      // h within the rule
                assert(s.steps_per_frame == 1 || in.dt / (s.steps_per_frame - 1) > s.h_raw * (1 - 1e-12));   // n the least such
                assert(s.steps_per_frame >= 1 && std::fabs(s.h * s.steps_per_frame - in.dt) <= 1e-15 * in.dt);
                assert(s.steps_per_frame == couple::frame_steps(in.dt, s.h_raw));
                const int want = row ? (k == 0 ? row->c1 : k == 1 ? row->c075 : row->c05) : 0;
                if (k == 0)
                    std::printf("%-34s C 1.00: U_bc %.3g U_s %.3g (V_0 %.3g, dz %.3g) u_ref %.3g h_raw %.4g -> %d steps a frame, h %.6g%s\n",
                                name.c_str(), in.u_bc, s.u_s, in.v0, in.dz, s.u_ref, s.h_raw, s.steps_per_frame, s.h,
                                s.sheet_binds ? " (the sheet bound)" : "");
                if (want) {
                    if (s.steps_per_frame != want)
                        std::printf("%s C %.2f: %d steps a frame, section 5.2 says %d\n", name.c_str(), Cs[k], s.steps_per_frame, want);
                    assert(s.steps_per_frame == want);
                    ++checked_rows;
                }
            }
            ++configs;
        }
    }
    std::printf("(a) %d committed coupled configs, %d of section 5.2's entries\n", configs, checked_rows);
    assert(configs >= 80 && checked_rows == 16);
    // the banner of section 5.7 for the glide
    const couple::StepPolicyInputs g = inputs_of("teaser_glide3.json", 1.0);
    const std::string b = couple::step_banner(g, couple::cfl_step(g), 0.5);
    std::printf("(a) the glide's banner: %s\n", b.c_str());
    assert(b.find("coupling.h0 = 9.8e-05 s and air.driver.cfl = 0.5 superseded by the CFL step 2.5e-04 s (C 1") != std::string::npos);
}

// the patch of test_couple_sweeps (a 4 x 3 grid 2 cm apart at z = 0, 12 triangles, mass-only sheet), ten walls, a mock air: copied
// verbatim from test_couple_sweeps.cu:105-194 (kNx, kNy, kWalls, kL, kH, kSigma, kG, write_obj, body, scene_json and air_config, with
// scene_desc and patch_triangles between them; its using-declarations V3, MatrixXd, VectorXd with them), then:
using Eigen::MatrixXd;
using Eigen::VectorXd;
using V3 = Eigen::Vector3d;

constexpr int kNx = 4, kNy = 3, kWalls = 10;
constexpr double kL = 0.02, kH = 5e-4, kSigma = 0.2, kG = -9.81;

std::string write_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "couple_sweeps_patch.obj";
    std::ofstream f(path);
    f << "# test_couple_sweeps: a 4 x 3 grid in z = 0, 2 cm apart, normal +z\n";
    for (int j = 0; j < kNy; ++j)
        for (int i = 0; i < kNx; ++i) f << "v " << i * kL << " " << j * kL << " 0\n";
    for (int j = 0; j + 1 < kNy; ++j)
        for (int i = 0; i + 1 < kNx; ++i) {
            const int a = j * kNx + i + 1, b = a + 1, c = a + kNx, d = c + 1;   // 1-based
            f << "f " << a << " " << b << " " << d << "\nf " << a << " " << d << " " << c << "\n";
        }
    f.close();
    assert(f.good());
    return path;
}

json body(const std::string& obj, bool hold_corner) {
    json b = {{"name", "patch"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"}};
    if (hold_corner) b["dirichlet"] = json::array({json{{"select", json::array({0})}, {"release_time", 10.5 * kH}}});
    return b;
}

json scene_json(const std::string& obj, const json& coupling, bool hold_corner = false) {
    return {
        {"simulation", {{"dt", kH}, {"gravity", json::array({0.0, 0.0, kG})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"linear_solver", {{"rel_tol", 1e-12}}},
        {"materials",
         {{"sheet", {{"model", "cloth_stvk"}, {"mu_mem", 1e-9}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({body(obj, hold_corner)})},
        {"coupling", coupling},
    };
}

cs::SceneDesc scene_desc(const std::string& obj, const json& coupling, bool hold_corner = false) {
    return cs::parse_scene_desc(scene_json(obj, coupling, hold_corner), CS_TEST_OUTPUT_DIR);
}

std::vector<int3> patch_triangles() {
    std::vector<int3> tris;
    for (int j = 0; j + 1 < kNy; ++j)
        for (int i = 0; i + 1 < kNx; ++i) {
            const int a = j * kNx + i, b = a + 1, c = a + kNx, d = c + 1;
            tris.push_back(int3{a, b, d});
            tris.push_back(int3{a, d, c});
        }
    return tris;
}

couple::MockAirConfig air_config(std::uint64_t seed, double lam_lo = 0.5, double lam_hi = 2.0) {
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    const double At = 0.5 * kL * kL;
    couple::MockAirConfig c;
    std::vector<double> beta;
    for (int f = 0; f < kWalls; ++f) {
        couple::Wall w;
        w.triangle = f;
        double b[3] = {0.15 + 0.85 * u01(rng), 0.15 + 0.85 * u01(rng), 0.15 + 0.85 * u01(rng)};
        const double sb = b[0] + b[1] + b[2];
        for (int j = 0; j < 3; ++j) w.b[j] = b[j] / sb;
        w.axis = 2;
        w.tau = (0.3 + 0.7 * u01(rng)) * (u01(rng) < 0.5 ? -1.0 : 1.0);
        w.area = (0.6 + 0.4 * u01(rng)) * At / std::fabs(w.tau);
        c.walls.push_back(w);
        beta.push_back(kSigma * w.area * std::fabs(w.tau));
    }
    MatrixXd G(kWalls, kWalls);
    for (int r = 0; r < kWalls; ++r)
        for (int col = 0; col < kWalls; ++col) G(r, col) = u01(rng) - 0.5;
    const Eigen::HouseholderQR<MatrixXd> qr(G);
    const MatrixXd Q = qr.householderQ();
    VectorXd lam(kWalls), bh(kWalls);
    for (int f = 0; f < kWalls; ++f) {
        lam(f) = lam_lo + (lam_hi - lam_lo) * u01(rng);
        bh(f) = std::sqrt(beta[size_t(f)]);
    }
    MatrixXd A = bh.asDiagonal() * Q * lam.asDiagonal() * Q.transpose() * bh.asDiagonal();
    A = 0.5 * (A + A.transpose());
    c.A.resize(size_t(kWalls) * size_t(kWalls));
    for (int r = 0; r < kWalls; ++r)
        for (int col = 0; col < kWalls; ++col) c.A[size_t(r) * kWalls + size_t(col)] = A(r, col);
    c.carry_s = true;
    c.dt_cfl = 1.0;
    return c;
}

cs::SceneDesc patch_desc(const json& coupling, bool hold_corner = false, double release_time = 0.0) {
    json j = scene_json(write_obj(), coupling, hold_corner);
    j["simulation"]["dt"] = 5e-3;   // the frame, the policy's dt
    j["simulation"]["frames"] = 3;
    if (hold_corner) j["bodies"][0]["dirichlet"][0]["release_time"] = release_time;   // body()'s 10.5 kH replaced
    return cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR);
}

couple::MockAirConfig mock_config(double u_bc, double dt_cfl) {
    couple::MockAirConfig c = air_config(21);
    c.max_boundary_speed = u_bc;
    c.dx_band = 3.90625e-3;
    c.floor_z = 0.0;
    c.driver_cfl = 0.5;
    c.dt_cfl = dt_cfl;
    return c;
}

double run_frames(couple::AeroSimulator& sim, int frames, double dt, std::vector<int>& steps_per_frame) {
    for (int f = 0; f < frames; ++f) {
        const double t_stop = double(f + 1) * dt;
        int n = 0;
        while (t_stop - sim.stepper().time() > 1e-12 * t_stop) {
            (void)sim.step(t_stop);
            ++n;
        }
        assert(std::fabs(sim.stepper().time() - t_stop) <= 1e-12 * t_stop);
        steps_per_frame.push_back(n);
    }
    return sim.stepper().time();
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before an assert's abort
    table();   // (a)
    const double dt = 5e-3;
    cs::AccelerationSettings s7;
    s7.profile = cs::Profile::S7;
    s7.step_policy = cs::StepPolicyKind::Cfl;
    // (b) the frame landing: U_bc 12 m/s, dx_b 3.90625 mm, the patch at the floor (U_s = 0): u_ref 15 m/s, at C = 1.0 20 steps of
    // 2.5e-4 s a frame, and the ledger reads the policy; then the settings the s7 profile resolves for a scene without an acceleration
    // section (aero_run's): C = 0.5, the fallback section 5.8's gate adopted, 39 steps of dt / 39 a frame
    {
        couple::AeroSimulator sim(patch_desc(json{{"h0", 9.8e-5}}), std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), s7);
        assert(std::fabs(sim.fixed_step() - 2.5e-4) <= 1e-18);
        std::vector<int> spf;
        run_frames(sim, 3, dt, spf);
        assert(spf == (std::vector<int>{20, 20, 20}));
        for (const couple::LedgerRow& r : sim.ledger().rows()) {
            assert(std::fabs(r.h - 2.5e-4) <= 1e-12 * 2.5e-4);
            assert(r.step_policy == 1 && r.window == r.h);
            assert(std::fabs(r.cfl - 0.5 * r.h / 1.0) <= 1e-15);   // section 5.4: air.driver.cfl h / dt_cfl
        }
        assert(sim.monitors().cfl_max > 0.0 && sim.monitors().steps_over_C == 0 && sim.monitors().steps_over_half_at_stride == 0);
        std::printf("(b) 3 frames of 20 steps of h = %.9g s, step_policy 1 in every row\n", sim.fixed_step());
        const cs::AccelerationSettings s7r = cs::resolve_acceleration(patch_desc(json{{"h0", 9.8e-5}}), cs::Profile::S7);
        assert(s7r.step_policy == cs::StepPolicyKind::Cfl && s7r.cfl == 0.5 && s7r.overshoot == 1.25 && s7r.substeps == 1);
        couple::AeroSimulator sim05(patch_desc(json{{"h0", 9.8e-5}}), std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), s7r);
        assert(sim05.fixed_step() == dt / 39.0);
        spf.clear();
        run_frames(sim05, 1, dt, spf);
        assert(spf == (std::vector<int>{39}));
        for (const couple::LedgerRow& r : sim05.ledger().rows()) assert(r.step_policy == 1 && std::fabs(r.h - dt / 39.0) <= 1e-12 * dt);
        std::printf("(b) the s7 default C = %g: 39 steps of h = %.9g s a frame\n", s7r.cfl, sim05.fixed_step());
    }
    // (b') the policy in use is the ledger's (the reviews of S7 phase-1 Tasks 1 and 2): the legacy profile's settings (cs_run's; the
    // two-argument constructor resolves the same) step by S3's rule, h = min(h0, dt_cfl, ...) with the frame landing: 50 steps of
    // h0 = 9.8e-5 s and two of 5e-5 s a frame, step_policy 0 in every row; the h0 policy (h = dt / ceil(dt / h0) fixed, step_policy 2)
    {
        const cs::AccelerationSettings legacy = cs::resolve_acceleration(patch_desc(json{{"h0", 9.8e-5}}), cs::Profile::Legacy);
        assert(legacy.step_policy == cs::StepPolicyKind::Legacy && legacy.superseded.empty());
        for (int form = 0; form < 2; ++form) {   // the legacy profile's settings, and the two-argument constructor
            std::unique_ptr<couple::AeroSimulator> sim =
                form == 0 ? std::make_unique<couple::AeroSimulator>(patch_desc(json{{"h0", 9.8e-5}}),
                                                                    std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), legacy)
                          : std::make_unique<couple::AeroSimulator>(patch_desc(json{{"h0", 9.8e-5}}),
                                                                    std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)));
            couple::AeroSimulator& leg = *sim;
            assert(leg.fixed_step() == 0.0 && leg.acceleration().step_policy == cs::StepPolicyKind::Legacy);
            std::vector<int> spf;
            run_frames(leg, 1, dt, spf);
            assert(spf == (std::vector<int>{52}));
            const auto& rows = leg.ledger().rows();
            for (size_t k = 0; k < rows.size(); ++k) {
                assert(rows[k].step_policy == 0 && rows[k].window == rows[k].h);
                assert(k >= 50 ? std::fabs(rows[k].h - 5e-5) <= 1e-12 : rows[k].h == 9.8e-5);
                assert(std::fabs(rows[k].cfl - 0.5 * rows[k].h / 1.0) <= 1e-15);
            }
        }
        std::vector<int> spf;
        cs::AccelerationSettings h0 = s7;
        h0.step_policy = cs::StepPolicyKind::H0;
        couple::AeroSimulator fixed(patch_desc(json{{"h0", 2.5e-4}}), std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), h0);
        assert(fixed.fixed_step() == 2.5e-4);
        spf.clear();
        run_frames(fixed, 1, dt, spf);
        assert(spf == (std::vector<int>{20}));
        for (const couple::LedgerRow& r : fixed.ledger().rows()) assert(r.step_policy == 2 && std::fabs(r.h - 2.5e-4) <= 1e-12 * 2.5e-4);
        std::printf("(b') legacy (the profile's settings and the two-argument form): 52 steps a frame, h = h0 = 9.8e-5 s but the frame's "
                    "landing, step_policy 0; h0 2.5e-4 s: 20 steps a frame, step_policy 2\n");
    }
    // (c) a held corner released at t_r = 2 dt: held at the step that ends there, free at the next
    {
        couple::AeroSimulator sim(patch_desc(json{{"h0", 9.8e-5}}, true, 2 * dt), std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), s7);
        std::vector<int> spf;
        run_frames(sim, 3, dt, spf);
        const auto& rows = sim.ledger().rows();
        assert(rows[39].n_interface + 1 == rows[40].n_interface);   // vertex 0 joins the interface set at step 40 (t = 2 dt)
        assert(std::fabs(rows[39].t + rows[39].h - 2 * dt) <= 1e-12 * dt);
        std::printf("(c) the corner held to step 39 (ends at %.12g s), free from step 40\n", rows[39].t + rows[39].h);
    }
    // (c') the glide's own held strip: released at exactly t_r = 1.05 s = 210 frames of the policy's 20 steps (section 5.8 item 1)
    {
        const cs::SceneDesc g = cs::load_scene_desc(kAero + "teaser_glide3.json");
        const cs::Scene scene = cs::build_scene(g);
        const couple::StepPolicyResult s = couple::cfl_step(inputs_of("teaser_glide3.json", 1.0));
        const double dt_g = g.simulation.dt;
        double t = 0.0;   // the runner's clock: steps of h, each frame's last step landed on (f + 1) dt (AeroSimulator::step's rule)
        for (int f = 0; f < 210; ++f)
            for (int k = 0; k < s.steps_per_frame; ++k) t = (k + 1 == s.steps_per_frame) ? double(f + 1) * dt_g : t + s.h;
        assert(s.steps_per_frame == 20 && std::fabs(t - 1.05) <= 1e-12);
        std::vector<int> held_at, held_after;
        (void)scene.held_mask_at(t, held_at);
        (void)scene.held_mask_at(t + s.h, held_after);
        int released = 0;
        for (size_t i = 0; i < held_at.size() && i < held_after.size(); ++i) released += (held_at[i] && !held_after[i]) ? 1 : 0;
        std::printf("(c') the glide's held strip: %d vertices held at t = %.9g s and free at the next step\n", released, t);
        assert(released > 0);
    }
    // (d) the monitors. The policy believes U_bc = 12 m/s; the dryer blows at 1.6 x 12 = 19.2 m/s (section 5.8 item 1: 1.6 x its speed):
    // the air's CFL step 0.5 dx_b / 19.2, so cfl = 0.5 h / dt_cfl = 19.2 h / dx_b = 1.2288 > 1
    {
        const double dx_b = 3.90625e-3, h = 2.5e-4;
        couple::AeroSimulator sim(patch_desc(json{{"h0", 9.8e-5}}), std::make_unique<couple::MockAir>(mock_config(12.0, 0.5 * dx_b / 19.2)), s7);
        const couple::StepResult r = sim.step(dt);
        std::printf("(d) %s\n", r.stop_message.c_str());
        assert(r.cfl_stop && std::fabs(r.cfl - 0.5 * h / (0.5 * dx_b / 19.2)) <= 1e-12);
        assert(r.stop_message.find("the fixed step's CFL assumption failed at step 0, t = 0") != std::string::npos);
        // the final review's fix round B: the options that remain (this settings' C is the field initializer's 1)
        assert(r.stop_message.find("rerun with --set acceleration.step_policy=legacy, or with a C below this run's 1 (--set acceleration.cfl=<C>)") !=
               std::string::npos);
        assert(sim.ledger().rows().size() == 1 && sim.ledger().back().cfl == r.cfl);   // the step is committed, its row written
        // C = 0.75 and an air at 0.9 of dx_b / h: counted above C, not stopped
        cs::AccelerationSettings c75 = s7;
        c75.cfl = 0.75;
        couple::AeroSimulator sim2(patch_desc(json{{"h0", 9.8e-5}}), std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), c75);
        const double h2 = sim2.fixed_step();
        couple::MockAirConfig c = mock_config(12.0, 0.5 * h2 / 0.9);   // cfl = 0.5 h2 / dt_cfl = 0.9
        couple::AeroSimulator sim3(patch_desc(json{{"h0", 9.8e-5}}), std::make_unique<couple::MockAir>(c), c75);
        const couple::StepResult r3 = sim3.step(dt);
        assert(!r3.cfl_stop && std::fabs(r3.cfl - 0.9) <= 1e-12 && sim3.monitors().steps_over_C == 1);
        // flowmap_stride 5 and a CFL number of 0.6: the gauge's half-cell assumption counted with the trace's counts
        cs::SceneDesc d5 = patch_desc(json{{"h0", 9.8e-5}});
        d5.air = cs::AirDesc{R"({"scene":{"flowmap_stride":5}})", ""};
        couple::MockAirConfig c5 = mock_config(12.0, 0.5 * 2.5e-4 / 0.6);
        c5.trace_no_predecessor = 3;
        c5.trace_shared_face = 1;
        couple::AeroSimulator sim5(d5, std::make_unique<couple::MockAir>(c5), s7);
        (void)sim5.step(dt);
        assert(sim5.monitors().steps_over_half_at_stride == 1 && sim5.monitors().trace_no_predecessor == 3 &&
               sim5.monitors().trace_shared_face == 1);
        assert(sim5.monitors().steps_over_C == 0);   // C = 1: nothing is counted above C
        std::printf("(d) C 0.75: cfl %.3g counted above C; stride 5: cfl 0.6 counted with the trace counts 3 and 1\n", r3.cfl);
    }
    // (e) a redo under the fixed step: the wall check of step 3 fails at h and passes at h / 2 (its band 0.75 of step 3's motion)
    {
        const double d = 3.90625e-3;
        double move3 = 0.0;
        {
            couple::AeroSimulator sim(patch_desc(json{{"h0", 9.8e-5}, {"snapshot", "always"}}), std::make_unique<couple::MockAir>(mock_config(12.0, 1.0)), s7);
            for (int k = 0; k < 4; ++k) (void)sim.step(dt);
            move3 = sim.ledger().rows()[3].wall_move_cells * d;   // step 3's motion |x^K - x^n|_inf over the interface, m
        }
        couple::MockAirConfig c = mock_config(12.0, 1.0);
        c.dx_band_by_step = {d, d, d, 0.75 * move3};   // the policy's dx_b stays dx_band (MockAir::dx_band() is the config's, not a step's)
        couple::AeroSimulator sim(patch_desc(json{{"h0", 9.8e-5}, {"snapshot", "always"}}), std::make_unique<couple::MockAir>(c), s7);
        std::vector<int> spf;
        run_frames(sim, 2, dt, spf);
        const auto& rows = sim.ledger().rows();
        assert(rows[3].redo == 1 && std::fabs(rows[3].h - 1.25e-4) <= 1e-15);
        assert(std::fabs(rows[4].h - 2.5e-4) <= 1e-15);            // back to h
        assert(spf[0] == 21 && spf[1] == 20);                       // the frame with the redo ends in two shortened steps
        std::printf("(e) the redo at step 3: h %.6g s, step 4 back at %.6g s; frames of %d and %d steps\n", rows[3].h, rows[4].h, spf[0], spf[1]);
    }
    // (f) the h0 policy: dt / ceil(dt / h0), S3M's 100, 50, 25 us kept bit for bit
    for (double h0 : {1e-4, 5e-5, 2.5e-5}) assert(couple::fixed_h0_step(dt, h0).h == h0);
    // (g) the runner's exit code 6 on (d)'s dryer (Review Focus 3), through run_coupled with the test-only air hook
    {
        const double dx_b = 3.90625e-3;
        cs::SceneDesc d = patch_desc(json{{"h0", 9.8e-5}});
        d.air = cs::AirDesc{R"({"scene":{"flowmap_stride":1}})", ""};   // run_coupled requires an air section; the hook builds the air
        // section 5.8 item 1's stop is at C = 1.0 (the s7 default is the adopted 0.5, where this dryer reads 0.63): the scene's own
        // acceleration section sets it, as a config or aero_run --set acceleration.cfl=1 would
        d.acceleration = cs::AccelerationDesc{};
        d.acceleration->cfl = 1.0;
        d.simulation.output_dir = (std::filesystem::path(CS_TEST_OUTPUT_DIR) / "s7_step_policy_g").string();
        cs::RunOptions options;
        options.quiet = true;
        couple::CoupledRunOptions coupled;
        coupled.make_air = [&](const std::string&) -> std::unique_ptr<couple::AirModel> {
            return std::make_unique<couple::MockAir>(mock_config(12.0, 0.5 * dx_b / 19.2));
        };
        const int rc = couple::run_coupled(d, options, coupled);
        std::printf("(g) run_coupled returned %d\n", rc);
        assert(rc == couple::kCflStop);
    }
    std::printf("test_couple_step_policy: OK\n");
    return 0;
}
