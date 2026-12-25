// V2's beta tests (S2 section 7 test 11, last bullet; CM sections 5.2, 7.1, 8.1, 8.2)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The Robin solve's wall velocity nu against the sheet's prescribed normal speed N v as the penalty beta grows.
// The scene is V2's impulsive plate, app/config/air/v2_plate_impulsive.json as committed (its mesh path made absolute, its output
// below output/test/air_v2_beta): the 10 x 10 cm plate (sigma_s 0.08 kg/m^2) normal to z at the centre of the 1 m box with all six
// sides open, fine_level 6 (2704 walls), rho 1.2 kg/m^3, still air, the plate starting at v0 = 0.2 m/s along its normal. One step,
// the Driver's first (t = h = 1/fps), by begin_prescribed; sigma~ = N v, per wall n_f . v at the crossing (step_prescribed's
// datum, air::PrescribedNormalSpeeds): v0 on every wall. The probe of the same step gives each wall's added mass m_a,f (CM
// section 7.6: the row sum of the added-mass matrix, the heave's added mass distributed over the walls).
// robin_solve(sigma~, beta = k m) for k = 1, 10, 100 and 1e6, m_f = sigma_s A_f |tau_f| (CM section 8.1's default beta), each from
// the same u*: converged, J and nu finite; r(k) = max_f |nu_f - sigma~_f| (CM section 5.2's r_p for a shell at N v; nu_f =
// sigma~_f + J_f / beta_f):
// (a) nu -> N v as beta grows: r(1) > r(10) > r(100) > r(1e6) > 0;
// (b) r(1) / r(10) within 10 % of CM section 8.2's per-wall model, a wall of sheet mass m_f against an air of mass b_f = m_a,f:
//     nu_f - sigma~_f = -sigma~_f b_f / (beta_f + b_f), so r(k) = max_f sigma~_f b_f / (k m_f + b_f) and the factor is
//     (10 + b/m) / (1 + b/m) at the wall where b/m = m_a,f / m_f is largest (the plate's centre, 1.05 here: the plate's m_a / A =
//     0.055 kg/m^2 against sigma_s 0.08 kg/m^2, about 1.5 times that at the centre); r(1) and r(10) are each within 10 % of the
//     model's too. The plan asked for a factor between 8 and 12 between m and 10 m, which assumes J independent of beta (b << m):
//     here b and m are of one size, and the factor tends to 10 only once beta >> b;
// (c) r(10) / r(100) between 8 and 12 (beta >> b);
// (d) reported, not asserted (the measurements document): r(1e6), "the floor" of the plan, and k r(k) at k = 1e6 against the
//     model's limit sigma~ max_f (m_a,f / m_f) (every wall has the same m_f here). nu = sigma~ + J / beta is formed in double, so
//     this check cannot see a float floor: r keeps J's relative error at every beta, and the floor lives in J (test_air_robin (h),
//     max |dJ| / max |J| about 1.2e-7).
#include "Common.h"   // json
#include "air_solver.h"
#include "air_test_hooks.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kScene = fs::path(CS_TEST_CONFIG_DIR) / "air" / "v2_plate_impulsive.json";
static const fs::path kPlate = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_v2_beta";

// one Robin solve at beta = k m: r = max_f |nu_f - sigma~_f|, the per-wall model's max_f sigma~_f b_f / (k m_f + b_f), the
// iterations and the largest |J_f|
struct Sweep {
    double r = 0, model = 0, max_J = 0;
    int iters = 0;
};

static Sweep Solve(air::AirSolver& solver, const std::vector<double>& nv, const std::vector<double>& m, const std::vector<double>& m_a, double k) {
    const int n = int(nv.size());
    std::vector<double> beta(n), J(n, std::nan("")), nu(n, std::nan(""));
    for (int f = 0; f < n; ++f) beta[f] = k * m[f];
    air::SolveInfo info;
    solver.robin_solve(nv.data(), beta.data(), J.data(), nu.data(), &info);
    assert(info.converged == 1 && info.residual <= 1e-6);
    Sweep s;
    s.iters = info.iters;
    for (int f = 0; f < n; ++f) {
        assert(std::isfinite(J[f]) && std::isfinite(nu[f]));
        s.r = std::max(s.r, std::abs(nu[f] - nv[f]));
        s.model = std::max(s.model, nv[f] * m_a[f] / (beta[f] + m_a[f]));
        s.max_J = std::max(s.max_J, std::abs(J[f]));
    }
    return s;
}

int main() {
    fs::remove_all(kOut);
    fs::create_directories(kOut);
    json scene;
    {
        std::ifstream in(kScene);
        assert(in);
        in >> scene;
    }
    scene["driver"]["output_base_dir"] = kOut.string();
    json& sheet = scene["scene"]["box"]["sheets"][0];
    sheet["mesh"] = kPlate.string();
    const double sigma_s = sheet["sigma_s"].get<double>(), v0 = sheet["motion"]["velocity"][2].get<double>();
    const double h = 1 / scene["driver"]["fps"].get<double>();
    assert(sigma_s == 0.08 && v0 == 0.2 && scene["scene"]["fine_level"].get<int>() == 6);

    air::AirSolver solver(scene);
    const air::StepInfo step = solver.begin_prescribed(h, h);   // the Driver's first step: frame 1 runs from t = 1/fps
    const air::WallList walls = solver.walls();
    assert(walls.n == 2704 && step.n_walls == walls.n && step.n_pockets == 0);   // 52 x 52 cells of level 6 under the plate
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    assert(int(nv.size()) == walls.n);
    std::vector<double> m(walls.n), m_a(walls.n);
    for (int f = 0; f < walls.n; ++f) {
        assert(std::abs(nv[f] - v0) <= 1e-12);   // a rigid translation along the normal: N v = v0 on every wall
        m[f] = sigma_s * walls.host_walls[f].area * std::abs(walls.host_walls[f].tau);
        assert(m[f] == m[0]);   // every wall a z face of level 6 with tau 1
    }
    const air::ProbeInfo probe = solver.probe(m_a.data());   // leaves the step as it found it (test_air_probe (b))
    assert(probe.probed == 1 && probe.solve[2].converged == 1);
    double ratio_max = 0;   // max_f m_a,f / m_f
    for (int f = 0; f < walls.n; ++f) ratio_max = std::max(ratio_max, m_a[f] / m[f]);

    const Sweep s1 = Solve(solver, nv, m, m_a, 1), s10 = Solve(solver, nv, m, m_a, 10), s100 = Solve(solver, nv, m, m_a, 100);
    const Sweep s6 = Solve(solver, nv, m, m_a, 1e6);
    // (a)
    assert(s1.r > s10.r && s10.r > s100.r && s100.r > s6.r && s6.r > 0);
    // (b)
    const double factor = s1.r / s10.r, model_factor = s1.model / s10.model;
    if (!(std::abs(factor / model_factor - 1) <= 0.1 && std::abs(s1.r / s1.model - 1) <= 0.1 && std::abs(s10.r / s10.model - 1) <= 0.1)) {
        std::fprintf(stderr, "(b) r(1) %.6e (model %.6e), r(10) %.6e (model %.6e): factor %.4f, the model's %.4f\n", s1.r, s1.model, s10.r, s10.model, factor,
                     model_factor);
        assert(false);
    }
    // (c)
    const double factor_100 = s10.r / s100.r;
    if (!(factor_100 >= 8 && factor_100 <= 12)) std::fprintf(stderr, "(c) r(10) / r(100) = %.4f\n", factor_100), assert(false);
    // (d)
    const double limit = 1e6 * s6.r, model_limit = v0 * ratio_max;

    std::printf("test_air_v2_beta: OK (V2's plate at fine_level 6, %d walls, sigma~ = N v = %.1f m/s; the probe's M_zz %.6e kg, max m_a,f / m_f "
                "%.4f; max |nu - N v| = %.6e m/s at beta = m (%d iterations; the per-wall model %.6e), %.6e at 10 m (%d; %.6e), %.6e at 100 m "
                "(%d), %.6e at 1e6 m (%d): (b) r(m) / r(10 m) = %.4f against the model's %.4f (the plan's 8 to 12 needs m_a,f << m_f); "
                "(c) r(10 m) / r(100 m) = %.4f; (d) the floor %.4e m/s at 1e6 m, 1e6 r there %.7f m/s against sigma~ max(m_a,f / m_f) = %.7f "
                "(%.1e apart): 1 / beta (nu is formed in double: (d) cannot see a float floor, which lives in J); max |J_f| %.4e kg m/s "
                "at beta = m)\n",
                walls.n, v0, probe.M[2], ratio_max, s1.r, s1.iters, s1.model, s10.r, s10.iters, s10.model, s100.r, s100.iters, s6.r, s6.iters, factor,
                model_factor, factor_100, s6.r, limit, model_limit, std::abs(limit / model_limit - 1), s1.max_J);
    return 0;
}
