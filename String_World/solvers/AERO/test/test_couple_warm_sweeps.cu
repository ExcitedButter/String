// S7 phase 2 Task 1 (spec section 7.1, R13; section 3.4's 7.1 row): the warm-started sweeps and their in-process comparison.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a) the solve snapshot is complete: on sphere_drop_plane.json (contact from its first steps) and cloth_hang.json (held corners: its
//     two corner regions on the held mask until frame 20, then released; and its self-contact pairs), 40
//     steps each with resolve_from_iterate on: after the step's first solve, a later solve is solved, its state and statistics kept,
//     debug_restore_solve_state(), solved again: the second solve's x (every vertex), inner_newton, pcg_iters_total, outer_iters and
//     pairs equal the first's bit for bit; then the step commits. Beyond the plan's lines: on the host decisions and on the device
//     decisions (newton_on_device, s7's path, its Newton graph replayed across the restore), and the step's energy after the commit
//     equal to a stepper's that never saved nor restored (bit for bit: the restore leaves nothing of the discarded solve behind).
//     Fix round 1 (the review's Important 2 (ii), the spec's effect): at every step the same later solve is first solved cold from
//     the same inputs (resolve_from_iterate off, then restored away); on cloth_hang the warm later solves' Newton steps summed over
//     the 40 steps are strictly fewer than the cold ones' (both sums printed for every case).
// (b) the cold variants: the V4 sheet's shell (v4_sigma_55_k8.json's bodies, no air) at its coupled step h0 = 4.9e-5 s on the device
//     decisions, with a wall term on all its triangles (K_t = the sheet mass m_t I over the slots, the normals at x^n, targets 0), off
//     in the step's first solve and on in the later ones (sweep 0 and the regular sweeps of CM section 5.1), 20 steps; at each step
//     after the first solve: cold, InnerPlusOne, PlainZero, PerturbedPcg, warm; d_cold_pcg = |x(PerturbedPcg) - x(PlainZero)| > 0
//     (the perturbed start moved the plain loop's path), d_cold_path printed, every d <= 1e-6 m, the warm solve within
//     max(4 h vtol, 3 delta_cold) of the cold one and its energy within energy_tolerance max(1, |E|); the warm solve's inner_newton
//     <= the cold one's. Fix round 1: d_warm_cold > 0 on at least one step (the review's Important 2 (i), exact: an ignored warm start
//     reproduces the cold solve bit for bit); (b') 3 steps at inner_max_iters 1, where the cold solve meets the cap: d_cold_inner > 0
//     on at least one step (the review's Minor 2, InnerPlusOne's effect).
// (c) the driver's crosscheck: test_couple_sweeps.cu's patch and mock air (its write_obj, body, scene_json, scene_desc,
//     air_config and mock, copied verbatim, P-R11; the OBJ's file name this test's), at the coupled configs'
//     increment_velocity_tol 3e-6 m/s (the patch's 0 leaves the state tolerance round-off against round-off), under an
//     AccelerationSettings with sweep_iterate true and set_sweep_crosscheck(0): 10 steps; the summary's solves equal the regular sweeps run (the
//     ledger's sweeps summed), 0 over either tolerance; sweep_crosscheck.csv has that many rows and its header; the step's ledger
//     row equals the same run's without the crosscheck (a second simulator) bit for bit in its non-clock columns.
// (d) the setting reaches the stepper: AeroSimulator with resolve_acceleration(desc, S7) has stepper().resolve_from_iterate() true,
//     with Legacy the scene's false; --set acceleration.sweep_start=cold under s7 gives false.
// The cases to run may be named in argv[1] ("abcd" by default).
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <couple/aero_simulator.h>
#include <couple/mock_air.h>
#include <fem/wall_term.cuh>
#include <scene/acceleration.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using cs::real;
using cs::real3;

std::vector<real3> download(const real3* d, int n) {
    std::vector<real3> h(static_cast<size_t>(n));
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(real3) * h.size(), cudaMemcpyDeviceToHost));
    return h;
}
bool same_bits(const std::vector<real3>& a, const std::vector<real3>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), sizeof(real3) * a.size()) == 0);
}
bool same_double(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }
double max_abs_diff(const std::vector<real3>& a, const std::vector<real3>& b) {
    double d = 0.0;
    for (size_t i = 0; i < a.size(); ++i)
        d = std::max({d, std::fabs(double(a[i].x) - double(b[i].x)), std::fabs(double(a[i].y) - double(b[i].y)),
                      std::fabs(double(a[i].z) - double(b[i].z))});
    return d;
}

// ---- (a) -------------------------------------------------------------------------------------------------------------------------
// cloth_hang.json with its two corner regions held (free vertices on the held mask, test_stepper_solve_commit.cu's (f)) until frame 20:
// the held rows for 20 steps, then their release
cs::SceneDesc cloth_hang() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    d.simulation.save_bgeo = false;
    for (cs::DirichletDesc& r : d.bodies[0].dirichlet) r.release_frame = 20;
    return d;
}
// sphere_drop_plane.json brought into contact with friction (test_stepper_solve_commit.cu's): the sphere 0.5 mm above the plane with
// the velocity (0.5, -0.2, 0) m/s, friction 0.5 on the sphere and the plane
cs::SceneDesc sphere_on_plane() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "sphere_drop_plane.json");
    d.simulation.save_bgeo = false;
    const cs::Scene probe = cs::build_scene(d);
    double y_min = 1e30;
    for (int v = 0; v < probe.n_body_vertices; ++v) y_min = std::min(y_min, probe.x0(1, v));
    d.bodies[0].placement.translation.y() -= y_min - 0.5e-3;
    d.bodies[0].initial_velocity = cs::Vec3(0.5, -0.2, 0.0);
    d.bodies[0].friction = 0.5;
    d.planes[0].friction = 0.5;
    d.contact.friction.enable = true;
    return d;
}

struct SolveRecord {
    std::vector<real3> x;
    int inner_newton = 0, pcg = 0, outer = 0, pt = 0, ee = 0, ph = 0;
};
SolveRecord record(cs::Stepper& S) {
    SolveRecord r;
    r.x = download(S.device_x_solved(), S.n_vertices());
    const cs::StepStats& s = S.last_stats();
    r.inner_newton = s.inner_newton, r.pcg = s.pcg_iters_total, r.outer = s.outer_iters;
    r.pt = s.pairs_pt, r.ee = s.pairs_ee, r.ph = s.pairs_ph;
    return r;
}

void test_snapshot(const char* name, const cs::SceneDesc& desc, bool on_device, bool expect_pairs, bool expect_fewer) {
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper S(scene), R(scene);   // R: the same steps without the save and the restore
    for (cs::Stepper* s : {&S, &R}) {
        s->set_resolve_from_iterate(true);
        s->set_newton_on_device(on_device);
    }
    assert(S.resolve_from_iterate());
    int max_pairs = 0, held_steps = 0;
    long long newton_later = 0, newton_first = 0, newton_cold = 0;
    for (int k = 0; k < 40; ++k) {
        S.solve();
        newton_first += S.last_stats().inner_newton;
        S.debug_save_solve_state();
        // fix round 1 (the review's Important 2): the same later solve cold, from the same inputs, then restored away
        S.set_resolve_from_iterate(false);
        S.solve();
        newton_cold += S.last_stats().inner_newton;
        S.debug_restore_solve_state();
        S.set_resolve_from_iterate(true);
        S.solve();   // a later solve, warm, kept
        const SolveRecord a = record(S);
        S.debug_restore_solve_state();
        S.solve();   // the same later solve again, from the restored inputs
        const SolveRecord b = record(S);
        assert(same_bits(a.x, b.x));
        assert(a.inner_newton == b.inner_newton && a.pcg == b.pcg && a.outer == b.outer);
        assert(a.pt == b.pt && a.ee == b.ee && a.ph == b.ph);
        S.commit();
        newton_later += a.inner_newton;
        max_pairs = std::max(max_pairs, a.pt + a.ee + a.ph);
        const std::vector<int>& held = S.held_host();
        if (std::any_of(held.begin(), held.end(), [](int v) { return v != 0; })) ++held_steps;
        // the reference: the first solve and one later solve, no snapshot
        R.solve();
        R.solve();
        R.commit();
        assert(same_double(S.last_stats().energy, R.last_stats().energy));
        assert(same_bits(download(S.device_x_prev(), S.n_vertices()), download(R.device_x_prev(), R.n_vertices())));
    }
    std::printf("(a) %s, %s: 40 steps, a later solve restored and re-solved bit for bit (x, Newton steps, PCG iterations, outer "
                "iterations, pairs) at every step; the committed states equal a stepper's without the snapshot; up to %d pairs, %d steps "
                "with a held mask; Newton steps %lld in the first solves; the later solves from the same inputs: %lld warm, %lld cold\n",
                name, on_device ? "the device decisions" : "the host decisions", max_pairs, held_steps, newton_first, newton_later,
                newton_cold);
    if (expect_pairs) assert(max_pairs > 0);
    else assert(held_steps > 0);
    // fix round 1 (the review's Important 2, the spec's effect, section 7.1): the warm start saves Newton steps over the same later
    // solves started cold (a stepper that ignores resolve_from_iterate gives equal sums)
    if (expect_fewer) assert(newton_later < newton_cold);
}

// ---- (b) -------------------------------------------------------------------------------------------------------------------------
// inner_max_iters > 0: (b'), newton.inner_max_iters set to it (fix round 1, the review's Minor 2: InnerPlusOne's effect asserted)
void test_cold_variants(int inner_max_iters, int steps) {
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "aero/v4_sigma_55_k8.json");
    desc.air.reset();   // the shell alone (the coupled config's bodies)
    desc.simulation.save_bgeo = false;
    const bool capped = inner_max_iters > 0;   // (b'): the Newton loop's cap lowered, so that the cold solve meets it
    if (capped) desc.newton.inner_max_iters = inner_max_iters;
    const char* label = capped ? "(b')" : "(b)";
    const double h = desc.coupling ? desc.coupling->h0 : 4.9e-5;
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper S(scene);
    S.set_time_based(true);   // as the coupled driver: h is not simulation.dt
    S.set_step(h);
    S.set_newton_on_device(true);
    S.enable_wall_term();
    cs::WallTerm& wall = *S.wall_term();
    // the walls: every cloth triangle, K_t = m_t I (the triangle's sheet mass at rest), the normal at x^n, targets 0
    const std::vector<int3> tris = scene.cloth_triangles();
    const std::vector<double> sigma = scene.cloth_triangle_areal_density();
    const int nt = int(tris.size());
    std::vector<real> K(6 * size_t(nt), real(0));
    for (int t = 0; t < nt; ++t) {
        const Eigen::Vector3d a = scene.x0.col(tris[size_t(t)].x), b = scene.x0.col(tris[size_t(t)].y), c = scene.x0.col(tris[size_t(t)].z);
        const double m = sigma[size_t(t)] * 0.5 * (b - a).cross(c - a).norm();
        K[6 * size_t(t) + 0] = K[6 * size_t(t) + 3] = K[6 * size_t(t) + 5] = real(m);
    }
    cs::DeviceArray<int3> d_ids;
    cs::DeviceArray<real3> d_normals;
    cs::DeviceArray<real> d_K;
    d_ids.upload(tris);
    d_K.upload(K);
    std::vector<real3> normals(static_cast<size_t>(nt));
    const double vtol = desc.newton.increment_velocity_tol, etol = desc.newton.line_search.energy_tolerance;
    using V = cs::Stepper::ColdVariant;
    std::vector<real3> xc, xi, x0, xp;
    double worst_ratio = 0.0, worst_e_ratio = 0.0, d_pcg_min = 1e300, d_pcg_max = 0.0, d_path_max = 0.0, d_inner_max = 0.0, d_wc_max = 0.0;
    long long newton_warm = 0, newton_cold = 0;
    std::printf("%s the V4 sheet's shell, %d vertices, %d wall triangles, h %.3g s, vtol %g m/s, energy_tolerance %g, inner_max_iters %d:\n"
                "    step  d_warm_cold   d_cold_inner d_cold_pcg   d_cold_path  tol_state    dE         tol_E      Newton w/c  PCG w/c\n",
                label, S.n_vertices(), nt, h, vtol, etol, desc.newton.inner_max_iters);
    for (int k = 0; k < steps; ++k) {
        wall.enable(false);   // sweep 0: no wall term (CM section 6.1)
        S.solve();
        const std::vector<real3> xn = download(S.device_x_prev(), S.n_vertices());   // x^n: the walls' normals frozen per step
        for (int t = 0; t < nt; ++t) {
            const real3 a = xn[size_t(tris[size_t(t)].x)], b = xn[size_t(tris[size_t(t)].y)], c = xn[size_t(tris[size_t(t)].z)];
            const Eigen::Vector3d e1(b.x - a.x, b.y - a.y, b.z - a.z), e2(c.x - a.x, c.y - a.y, c.z - a.z);
            const Eigen::Vector3d n = e1.cross(e2).normalized();
            normals[size_t(t)] = cs::make_real3(real(n.x()), real(n.y()), real(n.z()));
        }
        d_normals.upload(normals);
        wall.set_walls(nt, d_ids.data(), d_normals.data(), d_K.data());
        wall.enable(true);   // the later solves: the wall term toward the targets 0
        S.debug_save_solve_state();
        double e_cold = 0.0;
        int n_cold = 0, p_cold = 0;
        auto cold = [&](V v, std::vector<real3>& x) {
            S.set_resolve_from_iterate(false);
            S.debug_cold_variant(v);
            S.solve();
            x = download(S.device_x_solved(), S.n_vertices());
            if (v == V::None) e_cold = S.debug_solve_energy(), n_cold = S.last_stats().inner_newton, p_cold = S.last_stats().pcg_iters_total;
            // the path each variant took: the fused device path for the cold solves, the plain loop (no fused solve) for the others
            const cs::StepStats& st = S.last_stats();
            if (v == V::PlainZero || v == V::PerturbedPcg) assert(st.inner_newton > 0 && st.pcg_fused_solves == 0);
            else assert(st.pcg_fused_solves == st.inner_newton);
            S.debug_restore_solve_state();
        };
        cold(V::None, xc);
        cold(V::InnerPlusOne, xi);
        cold(V::PlainZero, x0);
        cold(V::PerturbedPcg, xp);
        S.set_resolve_from_iterate(true);
        S.solve();   // warm
        const std::vector<real3> xw = download(S.device_x_solved(), S.n_vertices());
        const double e_warm = S.debug_solve_energy();
        const int n_warm = S.last_stats().inner_newton, p_warm = S.last_stats().pcg_iters_total;
        const double d_wc = max_abs_diff(xw, xc), d_inner = max_abs_diff(xi, xc), d_pcg = max_abs_diff(xp, x0), d_path = max_abs_diff(x0, xc);
        const double tol_state = std::max(4.0 * h * vtol, 3.0 * std::max(d_inner, d_pcg));
        const double de = std::fabs(e_warm - e_cold), tol_e = etol * std::max(1.0, std::fabs(e_cold));
        std::printf("    %4d  %.4e  %.4e  %.4e  %.4e  %.4e  %.3e  %.3e  %4d/%-4d  %5d/%-5d\n", k, d_wc, d_inner, d_pcg, d_path, tol_state, de,
                    tol_e, n_warm, n_cold, p_warm, p_cold);
        assert(d_pcg > 0.0);   // the perturbed start moved the plain loop's path
        if (!capped) {   // (b'), whose solves stop at the lowered cap, is read for d_cold_inner only (below)
            assert(d_wc <= 1e-6 && d_inner <= 1e-6 && d_pcg <= 1e-6 && d_path <= 1e-6);
            assert(d_wc <= tol_state);
            assert(de <= tol_e);
            assert(n_warm <= n_cold);
        }
        worst_ratio = std::max(worst_ratio, d_wc / tol_state);
        worst_e_ratio = std::max(worst_e_ratio, de / tol_e);
        d_pcg_min = std::min(d_pcg_min, d_pcg), d_pcg_max = std::max(d_pcg_max, d_pcg);
        d_path_max = std::max(d_path_max, d_path), d_inner_max = std::max(d_inner_max, d_inner), d_wc_max = std::max(d_wc_max, d_wc);
        newton_warm += n_warm, newton_cold += n_cold;
        S.commit();
    }
    std::printf("%s %d steps: d_warm_cold up to %.3e m (d / tol up to %.3g), d_cold_inner up to %.3e, d_cold_pcg %.3e to %.3e, d_cold_path "
                "(the plain loop against the fused device path, beside) up to %.3e; dE / tol_E up to %.3g; Newton steps warm %lld, cold %lld\n",
                label, steps, d_wc_max, worst_ratio, d_inner_max, d_pcg_min, d_pcg_max, d_path_max, worst_e_ratio, newton_warm, newton_cold);
    if (capped) {
        // the review's Minor 2: where the cold solve meets the cap, one Newton step more moves it (InnerPlusOne's effect)
        assert(d_inner_max > 0.0);
    } else {
        // the review's Important 2 (i), exact: the warm solve is not the cold one; a warm start that is ignored reproduces the cold
        // solve from the same inputs bit for bit (d_warm_cold 0 at every step)
        assert(d_wc_max > 0.0);
    }
}

// ---- (c), (d): test_couple_sweeps.cu's patch and mock air, verbatim (P-R11) but for the OBJ's name -------------------------------
constexpr int kNx = 4, kNy = 3, kWalls = 10;
constexpr double kL = 0.02, kH = 5e-4, kSigma = 0.2, kG = -9.81;

std::string write_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "couple_warm_sweeps_patch.obj";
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

std::unique_ptr<couple::MockAir> mock(couple::MockAirConfig c = air_config(21)) { return std::make_unique<couple::MockAir>(std::move(c)); }

// (c)
void test_driver_crosscheck(const std::string& obj) {
    cs::SceneDesc desc = scene_desc(obj, json{{"h0", kH}});
    // the coupled configs' Newton tolerance (3e-6 m/s, every committed aero config's): the patch's own 0 makes the state tolerance's
    // first term 4 h vtol 0, and the comparison one of round-off against round-off (d_warm_cold 5e-19 m against 3 delta_cold 6e-20 m
    // on this mass-only patch at rel_tol 1e-12)
    desc.newton.increment_velocity_tol = 3e-6;
    cs::AccelerationSettings acc;   // the legacy profile's settings (the two-argument constructor's) with the warm sweeps
    acc.sweep_iterate = true;
    couple::AeroSimulator sim(desc, mock(), acc), ref(desc, mock(), acc);
    assert(sim.stepper().resolve_from_iterate() && ref.stepper().resolve_from_iterate());
    sim.set_sweep_crosscheck(0.0);
    const std::filesystem::path dir = std::filesystem::path(CS_TEST_OUTPUT_DIR) / "couple_warm_sweeps";
    std::filesystem::create_directories(dir);
    std::filesystem::remove(dir / "sweep_crosscheck.csv");
    sim.write_ledger((dir / "ledger.csv").string());
    long long sweeps = 0;
    for (int n = 0; n < 10; ++n) {
        (void)sim.step();
        (void)ref.step();
        sweeps += sim.ledger().back().sweeps;
    }
    sim.ledger_flush();
    const couple::SweepCrosscheckSummary& s = sim.sweep_crosscheck_summary();
    const std::string text = couple::sweep_crosscheck_text(s);
    std::printf("(c) the patch, 10 steps, %lld regular sweeps: %s\n", sweeps, text.c_str());
    assert(s.solves == sweeps && sweeps > 0);
    assert(s.over_state == 0 && s.over_energy == 0);
    assert(text.find("sweep crosscheck summary: " + std::to_string(sweeps) + " later solves compared, 0 over the state tolerance, 0 over "
                     "the energy tolerance") == 0);
    assert(couple::sweep_crosscheck_text(couple::SweepCrosscheckSummary{}).empty());
    // the CSV: the header and a row per later solve
    std::ifstream in(dir / "sweep_crosscheck.csv");
    std::string line, header;
    const std::vector<std::string>& cols = couple::sweep_crosscheck_columns();
    for (size_t c = 0; c < cols.size(); ++c) header += (c ? "," : "") + cols[c];
    assert(header == "step,t,h,sweep,d_warm_cold,d_cold_inner,d_cold_pcg,d_cold_path,tol_state,e_warm,e_cold,de,tol_energy,newton_warm,"
                     "newton_cold,pcg_warm,pcg_cold");
    std::getline(in, line);
    assert(line == header);
    long long rows = 0;
    while (std::getline(in, line)) {
        assert(size_t(std::count(line.begin(), line.end(), ',')) + 1 == cols.size());
        ++rows;
    }
    assert(rows == sweeps);
    // the ledger rows equal the run's without the crosscheck in every column but the clocks and the noted growths
    const std::vector<std::string>& lc = couple::Ledger::columns();
    const std::vector<std::string> skip = {"shell_ms", "air_ms", "robin_ms", "commit_ms", "total_ms", "growth_calls"};
    assert(sim.ledger().rows().size() == ref.ledger().rows().size());
    int compared = 0;
    for (size_t r = 0; r < sim.ledger().rows().size(); ++r) {
        const std::vector<double> a = couple::Ledger::values(sim.ledger().rows()[r]), b = couple::Ledger::values(ref.ledger().rows()[r]);
        for (size_t c = 0; c < lc.size(); ++c) {
            if (std::find(skip.begin(), skip.end(), lc[c]) != skip.end()) continue;
            if (!same_double(a[c], b[c]))
                std::printf("    step %zu column %s: %.17g with the crosscheck, %.17g without\n", r, lc[c].c_str(), a[c], b[c]);
            assert(same_double(a[c], b[c]));
            ++compared;
        }
    }
    assert(same_bits(download(sim.stepper().device_x_prev(), sim.stepper().n_vertices()),
                     download(ref.stepper().device_x_prev(), ref.stepper().n_vertices())));
    std::printf("(c) %s: the header and %lld rows; the ledger's %d non-clock cells bit for bit the run's without the crosscheck, x^n too\n",
                (dir / "sweep_crosscheck.csv").string().c_str(), rows, compared);
}

// (d)
void test_setting(const std::string& obj) {
    const json j = scene_json(obj, json{{"h0", kH}});
    const std::filesystem::path path = std::filesystem::path(CS_TEST_OUTPUT_DIR) / "couple_warm_sweeps_scene.json";
    std::ofstream(path) << j.dump(1);
    const cs::SceneDesc desc = cs::load_scene_desc(path.string());
    assert(desc.coupling && !desc.coupling->resolve_from_iterate);
    {
        couple::AeroSimulator s7(desc, mock(), cs::resolve_acceleration(desc, cs::Profile::S7));
        assert(s7.stepper().resolve_from_iterate());
    }
    {
        couple::AeroSimulator leg(desc, mock(), cs::resolve_acceleration(desc, cs::Profile::Legacy));
        assert(!leg.stepper().resolve_from_iterate());
        couple::AeroSimulator two(desc, mock());   // the two-argument form resolves against legacy: the scene's false
        assert(!two.stepper().resolve_from_iterate());
    }
    {
        const cs::SceneDesc cold = cs::load_scene_desc(path.string(), {{"acceleration.sweep_start", "cold"}});
        couple::AeroSimulator s7c(cold, mock(), cs::resolve_acceleration(cold, cs::Profile::S7));
        assert(!s7c.stepper().resolve_from_iterate());
    }
    std::printf("(d) resolve_from_iterate: s7 true, legacy the scene's false (both constructors), --set acceleration.sweep_start=cold "
                "under s7 false\n");
}

}  // namespace

// argv[1], optional: the cases to run, a subset of "abcd" (default all; ctest runs all): a failing assertion ends the process, so a
// later case's assertion is shown failing by running that case alone (fix round 1's mutation check)
int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before a failure
    const std::string cases = argc > 1 ? argv[1] : "abcd";
    const auto run = [&cases](char c) { return cases.find(c) != std::string::npos; };
    if (run('a')) {
        // the warm start's saving asserted on cloth_hang (fix round 1); the sphere's printed
        test_snapshot("sphere_drop_plane in contact", sphere_on_plane(), /*on_device=*/false, /*expect_pairs=*/true, /*expect_fewer=*/false);
        test_snapshot("sphere_drop_plane in contact", sphere_on_plane(), /*on_device=*/true, /*expect_pairs=*/true, /*expect_fewer=*/false);
        test_snapshot("cloth_hang", cloth_hang(), /*on_device=*/false, /*expect_pairs=*/false, /*expect_fewer=*/true);
        test_snapshot("cloth_hang", cloth_hang(), /*on_device=*/true, /*expect_pairs=*/false, /*expect_fewer=*/true);
    }
    if (run('b')) {
        test_cold_variants(/*inner_max_iters=*/0, /*steps=*/20);
        test_cold_variants(/*inner_max_iters=*/1, /*steps=*/3);   // (b')
    }
    const std::string obj = write_obj();
    if (run('c')) test_driver_crosscheck(obj);
    if (run('d')) test_setting(obj);
    std::printf("test_couple_warm_sweeps: OK (cases %s)\n", cases.c_str());
    return 0;
}
