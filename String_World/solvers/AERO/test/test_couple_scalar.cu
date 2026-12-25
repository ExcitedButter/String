// S3 Task 5 (S3 §7 test 1; CM §14.1, App. B): the scalar model of the coupled step on the real cs::Stepper, through
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// couple::AeroSimulator and couple::MockAir.
// The sheet: one triangle (0,0,0), (1,0,0), (0,1,0) (normal +z) of three free vertices, cloth_stvk with mu_mem 1e-6 N/m, k_bend 0,
// density 200 kg/m^3, thickness 1 mm (m_t = 0.1 kg, m_t / 3 per vertex), gravity off, contact off, linear_solver.rel_tol 1e-14,
// initial velocity (0.3, -0.2, 1) m/s, h = coupling.h0 = 1 ms. One wall on it, at the barycentric weights b = (0.2, 0.3, 0.5),
// tau = 1. The shell-side effective mass of the wall's normal speed is a = 1 / (N M^-1 N^T) = m_t / (3 sum b_i^2) (S3 §7 test 1);
// the wall's area is chosen as A_t / (3 sum b_i^2), so the sheet_mass rule gives beta = m_f = sigma_s A_f |tau| = a. The mock air:
// e_a = 1/2 b_air (nu - s)^2 with b_air = 0.05 kg, s = -0.4 m/s, and the warm start J^0 = 0.02 kg m/s. With p = N v^n = 1 m/s the
// coupled solution is v* = (a p + b_air s) / (a + b_air), J* = -b_air (v* - s), each vertex at v^n_i + (b_i J* / m_i) n (CM App. B).
// (a) beta = a (sheet_mass), the default stop test: sweep 0 gives N v^0 = p + J^0 / a and (nu^1, J^1) = (v*, J*); the step stops
//     after one regular sweep, whose N v^1 = v*; the committed vertex velocities are v*_i and the commit's J_c = J*: all to 1e-9
//     relative (CM App. B.3);
// (b) beta = 0.3 a and 3 a (the scaled rule), the stop test off (eps 0), k_max 6: the error |J^k - J*| of the Robin solves
//     contracts per sweep by (a b_air + beta^2) / ((a + beta)(b_air + beta)) (CM §5.3): measured over the 5 sweeps from J^2 to J^7
//     within 5 %;
// (c) beyond the brief's list: with eps_r 1e-3 the step stops at the first sweep where both r_p and r_d pass (from a run with the
//     stop test off), at beta = 3a, where r_d is the larger residual, and at beta = 0.3a, where r_p is.
// (d) S7 7.4 (phase 2 Task 2): over-relaxation's contraction in the scalar model. beta = 0.3 a and 3 a (the scaled beta rule, whose own
//     "alpha" is beta's factor, not the relaxation's), the stop test off, k_max 6, relax in {1.0, 1.3, 1.5, 1.7}: the Robin solves'
//     differences d_k = J^{k+1} - J^k contract per sweep by rho = 1 - relax gamma, gamma = beta (a + b) / ((a + beta)(b + beta))
//     (section 7.4), signed, to 1e-10, over the first three ratios (the error far above round-off; differences, so that J*'s own
//     rounding does not enter); every regular sweep's r_p is |N v^k - nu^{k+1}| of its record bit for bit (the true primal residual,
//     not xi's); the ledger's relax. beta = 0.3 a: gamma 0.4164, rho 0.5836 / 0.4586 / 0.3753 / 0.2920; beta = 3 a: gamma 0.3298,
//     rho 0.6702 / 0.5712 / 0.5053 / 0.4393.
// (e) the stiff mode with little added mass: b_air = 1e-3 kg, beta = 0.1 a: gamma 0.8254, rho 0.1746 / -0.0730 / -0.2381 / -0.4031 -
//     over-relaxation oscillates where alpha = 1 did not (section 7.4's risk), each ratio signed to 1e-10.
#include <core/cuda_check.h>
#include <core/typedef.cuh>
#include <couple/aero_simulator.h>
#include <couple/mock_air.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;
using V3 = Eigen::Vector3d;

constexpr double kH = 1e-3;                   // s
constexpr double kB[3] = {0.2, 0.3, 0.5};     // the wall's barycentric weights
constexpr double kBAir = 0.05;                // kg
constexpr double kS = -0.4;                   // m/s
constexpr double kJ0 = 0.02;                  // kg m/s
const V3 kV0(0.3, -0.2, 1.0);                 // m/s
constexpr double kAt = 0.5;                   // m^2: the triangle's area (sigma_s = 0.2 kg/m^2)

std::string write_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "couple_scalar_triangle.obj";
    std::ofstream f(path);
    f << "# test_couple_scalar: one triangle in z = 0, normal +z\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    f.close();
    assert(f.good());
    return path;
}

double sum_b2() { return kB[0] * kB[0] + kB[1] * kB[1] + kB[2] * kB[2]; }

cs::SceneDesc scene_desc(const std::string& obj, const json& coupling) {
    const json j = {
        {"simulation", {{"dt", kH}, {"gravity", json::array({0.0, 0.0, 0.0})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"linear_solver", {{"rel_tol", 1e-14}}},
        {"materials",
         {{"sheet", {{"model", "cloth_stvk"}, {"mu_mem", 1e-6}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({json{{"name", "tri"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"},
                                     {"initial_velocity", json::array({kV0[0], kV0[1], kV0[2]})}}})},
        {"coupling", coupling},
    };
    return cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR);
}

std::unique_ptr<couple::MockAir> mock(double b_air = kBAir) {
    couple::MockAirConfig c;
    couple::Wall w;
    w.axis = 2;
    w.triangle = 0;
    for (int j = 0; j < 3; ++j) w.b[j] = kB[j];
    w.tau = 1.0;
    w.area = kAt / (3.0 * sum_b2());   // m_f = sigma_s A_f = m_t / (3 sum b^2) = a
    c.walls = {w};
    c.b_air = {b_air};
    c.s = {kS};
    c.J0 = {kJ0};
    c.dt_cfl = 1.0;   // h = h0
    return std::make_unique<couple::MockAir>(c);
}

struct Model {
    double m[3];   // the lumped masses
    double a, p, v_star, J_star;
};

Model scalar_model(cs::Stepper& S) {
    Model M;
    std::vector<cs::real> m(static_cast<size_t>(S.n_vertices()));
    CS_CUDA_CHECK(cudaMemcpy(m.data(), S.device_mass(), sizeof(cs::real) * m.size(), cudaMemcpyDeviceToHost));
    assert(m.size() == 3);
    double inv_a = 0.0;
    for (int i = 0; i < 3; ++i) {
        M.m[i] = double(m[size_t(i)]);
        inv_a += kB[i] * kB[i] / M.m[i];
    }
    M.a = 1.0 / inv_a;
    M.p = kV0[2];   // n . sum_i b_i v^n_i with n = e_z and sum b = 1
    M.v_star = (M.a * M.p + kBAir * kS) / (M.a + kBAir);
    M.J_star = -kBAir * (M.v_star - kS);
    return M;
}

double rel(double x, double ref) { return std::fabs(x - ref) / std::fabs(ref); }

// (a)
void test_exact(const std::string& obj) {
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"beta", {{"rule", "sheet_mass"}}}}), mock());
    sim.set_record_sweeps(true);
    const Model M = scalar_model(sim.stepper());
    std::printf("(a) m_t = %.6g kg, a = m_t / (3 sum b^2) = %.9g kg (from the lumped masses: %.9g), b_air = %g kg, p = %g m/s, "
                "v* = %.12g m/s, J* = %.12g kg m/s\n", M.m[0] + M.m[1] + M.m[2], (M.m[0] + M.m[1] + M.m[2]) / (3.0 * sum_b2()), M.a,
                kBAir, M.p, M.v_star, M.J_star);
    const couple::StepResult r = sim.step();
    const auto& sw = sim.last_sweeps();
    const couple::StepDetail& d = sim.last_step();
    assert(d.beta.size() == 1);
    std::printf("    beta = %.12g kg (beta / a - 1 = %.3e), h = %g s, sweeps %d, capped %d\n", d.beta[0], d.beta[0] / M.a - 1.0, r.h,
                r.sweeps, int(r.capped));
    assert(std::fabs(d.beta[0] / M.a - 1.0) <= 1e-12);
    assert(r.h == kH && r.sweeps == 1 && !r.capped && sw.size() == 2);
    const double e_v0 = rel(sw[0].Nv[0], M.p + kJ0 / M.a), e_nu1 = rel(sw[0].nu[0], M.v_star), e_J1 = rel(sw[0].J[0], M.J_star);
    const double e_v1 = rel(sw[1].Nv[0], M.v_star), e_J2 = rel(sw[1].J[0], M.J_star), e_Jc = rel(d.J_c[0], M.J_star);
    std::printf("    sweep 0: N v^0 = %.15g (p + J^0/a: rel %.3e), nu^1 rel %.3e, J^1 rel %.3e; sweep 1: N v^1 rel %.3e, J^2 rel %.3e, "
                "r_p %.3e, r_d %.3e; J_c rel %.3e\n", sw[0].Nv[0], e_v0, e_nu1, e_J1, e_v1, e_J2, sw[1].r_p, sw[1].r_d, e_Jc);
    Eigen::Matrix3Xd V;
    sim.stepper().velocities(V);
    double e_vert = 0.0, v_scale = 0.0;
    for (int i = 0; i < 3; ++i) {
        const V3 v_star = kV0 + (kB[i] * M.J_star / M.m[i]) * V3(0, 0, 1);
        e_vert = std::max(e_vert, (V.col(i) - v_star).cwiseAbs().maxCoeff());
        v_scale = std::max(v_scale, v_star.cwiseAbs().maxCoeff());
    }
    std::printf("    committed vertex velocities against v^n_i + (b_i J* / m_i) n: max error %.3e m/s, relative %.3e (tolerance 1e-9)\n",
                e_vert, e_vert / v_scale);
    for (double e : {e_v0, e_nu1, e_J1, e_v1, e_J2, e_Jc}) assert(e <= 1e-9);
    assert(e_vert <= 1e-9 * v_scale);
    // the ledger agrees, and the mock saw the sheet at t^n with the committed v^n
    const couple::LedgerRow& row = sim.ledger().back();
    assert(row.step == 0 && row.sweeps == 1 && row.n_walls == 1 && row.n_interface == 3 && row.probe == 1 && row.shell_solves == 2);
    const auto& mk = static_cast<const couple::MockAir&>(sim.air());
    assert(mk.last_t() == 0.0 && mk.last_h() == kH && mk.robin_solves() == 2 && mk.committed_steps() == 1);
    for (int i = 0; i < 3; ++i)
        for (int c = 0; c < 3; ++c) assert(mk.last_v()[3 * size_t(i) + size_t(c)] == kV0[c] && mk.last_known()[size_t(i)] == 0);
    assert(sim.stepper().time() == kH);
}

// (b)
void test_contraction(const std::string& obj, double factor) {
    const json c = {{"h0", kH}, {"beta", {{"rule", "scaled"}, {"alpha", factor}}}, {"k_max", 6}, {"eps_r", 0.0}, {"eps_a", 0.0}};
    couple::AeroSimulator sim(scene_desc(obj, c), mock());
    sim.set_record_sweeps(true);
    const Model M = scalar_model(sim.stepper());
    const couple::StepResult r = sim.step();
    const auto& sw = sim.last_sweeps();
    const double beta = sim.last_step().beta[0];
    assert(std::fabs(beta / (factor * M.a) - 1.0) <= 1e-12);
    assert(r.sweeps == 6 && r.capped && sw.size() == 7);
    std::vector<double> e;   // |J^k - J*| for k = 1..7
    for (const couple::SweepRecord& s : sw) e.push_back(std::fabs(s.J[0] - M.J_star));
    const double rho = (M.a * kBAir + beta * beta) / ((M.a + beta) * (kBAir + beta));
    const double measured = std::pow(e[6] / e[1], 1.0 / 5.0);
    std::printf("(b) beta = %.2f a: |J^k - J*| =", factor);
    for (double x : e) std::printf(" %.3e", x);
    std::printf("\n    per sweep:");
    for (size_t k = 1; k < e.size(); ++k) std::printf(" %.6f", e[k] / e[k - 1]);
    std::printf("\n    contraction over the 5 sweeps J^2 -> J^7: %.6f, (a b + beta^2) / ((a + beta)(b + beta)) = %.6f: off by %.3e "
                "(tolerance 5 %%)\n", measured, rho, std::fabs(measured / rho - 1.0));
    assert(std::fabs(measured / rho - 1.0) <= 0.05);
}

// (c) the stop test needs both residuals: the step stops at the first sweep k >= min_sweeps with r_p <= eps_a + eps_r dv and
// r_d <= eps_a + eps_r dv, read off a run with the stop test off; at beta = 3a r_d is the larger residual (r_d / r_p = 5.3 per
// sweep in the scalar model), at beta = 0.3a r_p (0.53), so a rule that read one residual only would stop earlier in one case
void test_stop_rule(const std::string& obj, double factor) {
    constexpr double kEps = 1e-3;
    const json beta = {{"rule", "scaled"}, {"alpha", factor}};
    couple::AeroSimulator off(scene_desc(obj, json{{"h0", kH}, {"beta", beta}, {"k_max", 30}, {"eps_r", 0.0}, {"eps_a", 0.0}}), mock());
    off.set_record_sweeps(true);
    (void)off.step();
    const auto& sw = off.last_sweeps();
    int k_both = -1, k_p = -1, k_d = -1;
    for (size_t k = 1; k < sw.size(); ++k) {
        const double tol = kEps * sw[k].dv;
        if (k_both < 0 && sw[k].r_p <= tol && sw[k].r_d <= tol) k_both = int(k);
        if (k_p < 0 && sw[k].r_p <= tol) k_p = int(k);
        if (k_d < 0 && sw[k].r_d <= tol) k_d = int(k);
    }
    couple::AeroSimulator on(scene_desc(obj, json{{"h0", kH}, {"beta", beta}, {"k_max", 30}, {"eps_r", kEps}, {"eps_a", 0.0}}), mock());
    const couple::StepResult r = on.step();
    std::printf("(c) beta = %.1f a, eps_r %g: r_p alone passes at sweep %d, r_d alone at %d, both at %d; the step stopped after %d "
                "sweeps (capped %d)\n", factor, kEps, k_p, k_d, k_both, r.sweeps, int(r.capped));
    assert(k_both > 0 && r.sweeps == k_both && !r.capped);
    assert(factor > 1.0 ? k_p < k_both : k_d < k_both);   // the case tells the full rule from a one-residual rule
}

// (d), (e) S7 7.4 (phase 2 Task 2): the relaxed sweep's signed per-sweep ratio 1 - alpha gamma; r_p on N v, not xi; the ledger's relax
void test_relaxed(const std::string& obj, double factor, double b_air, double alpha) {
    const json c = {{"h0", kH}, {"beta", {{"rule", "scaled"}, {"alpha", factor}}}, {"k_max", 6}, {"eps_r", 0.0}, {"eps_a", 0.0}};
    const cs::SceneDesc desc = scene_desc(obj, c);
    cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
    acc.relax = alpha;
    couple::AeroSimulator sim(desc, mock(b_air), acc);
    sim.set_record_sweeps(true);
    const Model M = scalar_model(sim.stepper());
    const couple::StepResult r = sim.step();
    const auto& sw = sim.last_sweeps();   // sw[0] sweep 0 (J^1), sw[k] sweep k (J^{k+1})
    assert(r.sweeps == 6 && r.capped && sw.size() == 7);
    const double beta = sim.last_step().beta[0];
    const double gamma = beta * (M.a + b_air) / ((M.a + beta) * (b_air + beta));
    const double rho = 1.0 - alpha * gamma;
    std::printf("(%s) beta = %.1f a, b_air = %g kg, relax %.1f: gamma %.6f, rho %.6f; per sweep", b_air == kBAir ? "d" : "e", factor,
                b_air, alpha, gamma, rho);
    double worst = 0.0;
    for (int k = 1; k <= 3; ++k) {
        const double q = (sw[k + 1].J[0] - sw[k].J[0]) / (sw[k].J[0] - sw[k - 1].J[0]);
        std::printf(" %.12f", q);
        worst = std::max(worst, std::fabs(q - rho));
    }
    std::printf(" (|q - rho| up to %.3e, tolerance 1e-10)\n", worst);
    assert(worst <= 1e-10);
    for (size_t k = 1; k < sw.size(); ++k) assert(sw[k].r_p == std::fabs(sw[k].Nv[0] - sw[k].nu[0]));
    assert(sim.ledger().back().relax == alpha);
}

}  // namespace

int main() {
    try {
        static_assert(sizeof(cs::real) == sizeof(double), "the scalar model's tolerances are for the double build");
        const std::string obj = write_obj();
        test_exact(obj);
        test_contraction(obj, 0.3);
        test_contraction(obj, 3.0);
        test_stop_rule(obj, 3.0);
        test_stop_rule(obj, 0.3);
        for (double f : {0.3, 3.0})
            for (double a : {1.0, 1.3, 1.5, 1.7}) test_relaxed(obj, f, kBAir, a);
        for (double a : {1.0, 1.3, 1.5, 1.7}) test_relaxed(obj, 0.1, 1e-3, a);
        std::printf("test_couple_scalar: PASS\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_scalar: exception: %s\n", e.what());
        return 1;
    }
}
