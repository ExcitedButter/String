// S3 Task 5 (S3 §7 test 7; CM §4, §5.3, §14.3, §14.5): the converged coupled step against the monolithic solution, on the real
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// cs::Stepper through couple::AeroSimulator, with couple::MockAir's dense added-mass matrix.
// The patch: a 4 x 3 grid of vertices 2 cm apart in z = 0 (normal +z), 12 triangles, a mass-only sheet (cloth_stvk with mu_mem
// 1e-9 N/m, k_bend 0; sigma_s = 0.2 kg/m^2), gravity -9.81 z, contact off, linear_solver.rel_tol 1e-14, initial velocity -0.5 z,
// h = 1 ms. Ten walls on triangles 0-9 (random barycentric weights, tau = +-[0.3, 1], A_f |tau_f| = [0.6, 1] A_t), beta = m_f
// (sheet_mass). The mock air's added mass is a random SPD matrix A = B^1/2 Q diag(lambda) Q^T B^1/2 (B = diag(beta)), its free wall
// speeds s random in [-0.5, 0.5] m/s, its warm start J^0 random.
// The reference is CM §4's KKT system in double, M (v - v~) - N^T J = 0, A (nu - s) + J = 0, N v - nu = 0 (v~ = v^n + h g, M the
// stepper's lumped masses), solved densely; the sweeps are also replayed on the host (CM §5.1 with exact solves), sweep by sweep.
// (a) lambda in [0.5, 2] (an added mass on both sides of beta), k_max 50, eps_r = eps_a = 1e-10: every sweep's J^k matches the
//     host replay to 1e-9 |J*|; the step converges (the stop test passes) and its last J, the commit's J_c and the committed
//     velocities match the KKT solution to 1e-8 relative;
// (b) the mass-only sheet at beta = m_f with lambda in [0.1, 0.9] (A below B), the stop test off, k_max 12: |J^k - J*| contracts by
//     at most 0.5 + 1e-3 per sweep (CM §14.5), and every sweep matches the host replay to 1e-9 |J*|.
//     CM §5.3's per-mode factor (a b + beta^2) / ((a + beta)(b + beta)) is at most 1/2 exactly when (a - beta)(b - beta) <= 0. The
//     test checks its matrix form on this patch: the shell's effective mass on the walls, S = (N M^-1 N^T)^-1, is above B (every
//     eigenvalue of B^-1/2 S B^-1/2 >= 1) and A below it; case (a), whose A straddles B, contracts more slowly (its rate is printed).
// (c) S7 7.4 (phase 2 Task 2): the fixed point is unchanged. Case (a)'s air (A straddling beta), k_max 50, eps 1e-10, for relax in
//     {1.0, 1.3, 1.5, 1.7} x anderson in {0, 3}, and once with the s7 profile's resolved relax and anderson (the adopted defaults): the
//     step converges (not capped, under 50 sweeps); its last J, the commit's J_c and the committed velocities match the KKT solution to
//     1e-8 relative; anderson 0: every sweep's J^k matches the relaxed host replay to 1e-9 |J*|; anderson 3: sweeps 0-2 (before any
//     mixing can act) match it to 1e-9 |J*|, the step mixed at least once, and a second simulator on the same air gives every sweep's
//     J bit for bit (the device's Gram and solve are deterministic). The sweeps of each cell are printed (relax's gain on this patch).
#include <core/cuda_check.h>
#include <core/typedef.cuh>
#include <couple/aero_simulator.h>
#include <couple/mock_air.h>
#include <scene/scene.h>
#include <scene/acceleration.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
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

constexpr int kNx = 4, kNy = 3, kWalls = 10;
constexpr double kL = 0.02, kH = 1e-3, kSigma = 0.2, kG = -9.81, kVz = -0.5;

std::string write_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "couple_oracle_patch.obj";
    std::ofstream f(path);
    f << "# test_couple_oracles: a 4 x 3 grid in z = 0, 2 cm apart, normal +z\n";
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

cs::SceneDesc scene_desc(const std::string& obj, const json& coupling) {
    const json j = {
        {"simulation", {{"dt", kH}, {"gravity", json::array({0.0, 0.0, kG})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"linear_solver", {{"rel_tol", 1e-14}}},
        {"materials",
         {{"sheet", {{"model", "cloth_stvk"}, {"mu_mem", 1e-9}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({json{{"name", "patch"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"},
                                     {"initial_velocity", json::array({0.0, 0.0, kVz})}}})},
        {"coupling", coupling},
    };
    return cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR);
}

// the walls and the air, from a seed; lambda: the range of A's generalized eigenvalues against B
struct Air {
    std::vector<couple::Wall> walls;
    std::vector<double> beta, s, J0;
    MatrixXd A;
};

Air make_air(std::uint64_t seed, double lam_lo, double lam_hi) {
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    const double At = 0.5 * kL * kL;
    Air air;
    for (int f = 0; f < kWalls; ++f) {
        couple::Wall w;
        w.triangle = f;
        double b[3] = {0.15 + 0.85 * u01(rng), 0.15 + 0.85 * u01(rng), 0.15 + 0.85 * u01(rng)};
        const double sb = b[0] + b[1] + b[2];
        for (int j = 0; j < 3; ++j) w.b[j] = b[j] / sb;
        w.axis = 2;
        w.tau = (0.3 + 0.7 * u01(rng)) * (u01(rng) < 0.5 ? -1.0 : 1.0);
        w.area = (0.6 + 0.4 * u01(rng)) * At / std::fabs(w.tau);
        air.walls.push_back(w);
        air.beta.push_back(kSigma * w.area * std::fabs(w.tau));   // sheet_mass: m_f = sigma_s A_f |tau_f| (|tau_f| > tau_min)
        air.s.push_back(u01(rng) - 0.5);
        air.J0.push_back(2e-5 * (u01(rng) - 0.5));
    }
    MatrixXd G(kWalls, kWalls);
    for (int r = 0; r < kWalls; ++r)
        for (int c = 0; c < kWalls; ++c) G(r, c) = u01(rng) - 0.5;
    const Eigen::HouseholderQR<MatrixXd> qr(G);
    const MatrixXd Q = qr.householderQ();
    VectorXd lam(kWalls);
    for (int f = 0; f < kWalls; ++f) lam(f) = lam_lo + (lam_hi - lam_lo) * u01(rng);
    VectorXd bh(kWalls);
    for (int f = 0; f < kWalls; ++f) bh(f) = std::sqrt(air.beta[size_t(f)]);
    air.A = bh.asDiagonal() * Q * lam.asDiagonal() * Q.transpose() * bh.asDiagonal();
    air.A = 0.5 * (air.A + air.A.transpose());
    return air;
}

std::unique_ptr<couple::MockAir> mock(const Air& air) {
    couple::MockAirConfig c;
    c.walls = air.walls;
    c.s = air.s;
    c.J0 = air.J0;
    c.A.resize(size_t(kWalls) * size_t(kWalls));
    for (int r = 0; r < kWalls; ++r)
        for (int col = 0; col < kWalls; ++col) c.A[size_t(r) * kWalls + size_t(col)] = air.A(r, col);
    c.dt_cfl = 1.0;
    return std::make_unique<couple::MockAir>(c);
}

// the host model: M (3n x 3n), N (walls x 3n) with n = +z, v~
struct Host {
    int n = 0;
    MatrixXd M, N;
    VectorXd vt;
};

Host host_model(cs::Stepper& S, const std::vector<int3>& tris, const Air& air) {
    Host H;
    H.n = S.n_vertices();
    std::vector<cs::real> m(static_cast<size_t>(H.n));
    CS_CUDA_CHECK(cudaMemcpy(m.data(), S.device_mass(), sizeof(cs::real) * m.size(), cudaMemcpyDeviceToHost));
    H.M = MatrixXd::Zero(3 * H.n, 3 * H.n);
    for (int i = 0; i < H.n; ++i)
        for (int c = 0; c < 3; ++c) H.M(3 * i + c, 3 * i + c) = double(m[size_t(i)]);
    H.N = MatrixXd::Zero(kWalls, 3 * H.n);
    for (int f = 0; f < kWalls; ++f) {
        const int3 id = tris[size_t(air.walls[size_t(f)].triangle)];
        const int v[3] = {id.x, id.y, id.z};
        for (int j = 0; j < 3; ++j) H.N(f, 3 * v[j] + 2) += air.walls[size_t(f)].b[j];   // n_f = +z
    }
    H.vt = VectorXd::Zero(3 * H.n);
    for (int i = 0; i < H.n; ++i) H.vt(3 * i + 2) = kVz + kH * kG;
    return H;
}

// CM §4's KKT system in (v, nu, J)
void kkt(const Host& H, const Air& air, VectorXd& v, VectorXd& J) {
    const int n3 = 3 * H.n, w = kWalls;
    MatrixXd K = MatrixXd::Zero(n3 + 2 * w, n3 + 2 * w);
    VectorXd r = VectorXd::Zero(n3 + 2 * w);
    const VectorXd s = Eigen::Map<const VectorXd>(air.s.data(), w);
    K.block(0, 0, n3, n3) = H.M;
    K.block(0, n3 + w, n3, w) = -H.N.transpose();
    K.block(n3, n3, w, w) = air.A;
    K.block(n3, n3 + w, w, w) = MatrixXd::Identity(w, w);
    K.block(n3 + w, 0, w, n3) = H.N;
    K.block(n3 + w, n3, w, w) = -MatrixXd::Identity(w, w);
    r.head(n3) = H.M * H.vt;
    r.segment(n3, w) = air.A * s;
    const VectorXd x = K.fullPivLu().solve(r);
    v = x.head(n3);
    J = x.tail(w);
}

// CM §5.1 with exact solves: J^1 .. J^{1 + sweeps}; S7 7.4: the regular sweeps' datum from xi = nu + alpha (N v - nu) (sweep 0 unchanged)
std::vector<VectorXd> replay(const Host& H, const Air& air, int sweeps, double alpha = 1.0) {
    const int w = kWalls;
    const VectorXd beta = Eigen::Map<const VectorXd>(air.beta.data(), w), s = Eigen::Map<const VectorXd>(air.s.data(), w);
    const MatrixXd B = beta.asDiagonal(), AB = air.A + B;
    const VectorXd ib = beta.cwiseInverse();
    VectorXd J = Eigen::Map<const VectorXd>(air.J0.data(), w);
    VectorXd v = H.vt + H.M.diagonal().cwiseInverse().cwiseProduct(H.N.transpose() * J);
    VectorXd sig = H.N * v - ib.cwiseProduct(J);
    VectorXd nu = AB.ldlt().solve(air.A * s + B * sig);
    J = beta.cwiseProduct(nu - sig);
    std::vector<VectorXd> out{J};
    const MatrixXd S = H.M + H.N.transpose() * B * H.N;
    for (int k = 1; k <= sweeps; ++k) {
        const VectorXd nu_hat = nu + ib.cwiseProduct(J);
        v = S.ldlt().solve(H.M * H.vt + H.N.transpose() * B * nu_hat);
        const VectorXd xi = alpha == 1.0 ? VectorXd(H.N * v) : VectorXd(nu + alpha * (H.N * v - nu));   // alpha 1: as before (P2-RC1)
        sig = xi - ib.cwiseProduct(J);
        nu = AB.ldlt().solve(air.A * s + B * sig);
        J = beta.cwiseProduct(nu - sig);
        out.push_back(J);
    }
    return out;
}

VectorXd vec(const std::vector<double>& x) { return Eigen::Map<const VectorXd>(x.data(), Eigen::Index(x.size())); }

struct Run {
    std::vector<double> err;    // |J^k - J*| / |J*|, k = 1 ..
    double replay_max = 0.0;    // max over the sweeps of |J^k - host J^k| / |J*|
    double replay_max_first3 = 0.0;   // the same over sweeps 0-2 (J^1 .. J^3: before Anderson's first mixed iterate can act)
    couple::StepResult res;
    double J_last = 0, J_c = 0, v = 0;   // the converged step against the KKT solution, relative
    long long anderson_accepted = 0;     // the ledger's (S7 7.4)
    std::vector<std::vector<double>> J;  // every sweep's J (S7 7.4: the determinism check)
};

// alpha, m: S7 7.4's acceleration.relax and acceleration.anderson (phase 2 Task 2) over the legacy profile's resolved settings
Run run(const std::string& obj, const json& coupling, const Air& air, const char* tag, double alpha = 1.0, int m = 0) {
    const cs::SceneDesc desc = scene_desc(obj, coupling);
    cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
    acc.relax = alpha;
    acc.anderson = m;
    couple::AeroSimulator sim(desc, mock(air), acc);
    sim.set_record_sweeps(true);
    const cs::Scene& scene = sim.stepper().scene();
    const std::vector<int3> tris = scene.cloth_triangles();
    assert(int(tris.size()) == 2 * (kNx - 1) * (kNy - 1) && scene.n_free == kNx * kNy);
    for (int k = 0; k < scene.n_vertices; ++k) assert(scene.bodies[0].local_to_global[size_t(k)] == k);
    const Host H = host_model(sim.stepper(), tris, air);
    VectorXd v_star, J_star;
    kkt(H, air, v_star, J_star);
    Run R;
    R.res = sim.step();
    const auto& sw = sim.last_sweeps();
    const std::vector<VectorXd> ref = replay(H, air, int(sw.size()) - 1, alpha);
    const double jn = J_star.norm();
    for (size_t k = 0; k < sw.size(); ++k) {
        R.err.push_back((vec(sw[k].J) - J_star).norm() / jn);
        const double e = (vec(sw[k].J) - ref[k]).norm() / jn;
        R.replay_max = std::max(R.replay_max, e);
        if (k <= 2) R.replay_max_first3 = std::max(R.replay_max_first3, e);
        R.J.push_back(sw[k].J);
    }
    for (const couple::LedgerRow& row : sim.ledger().rows()) R.anderson_accepted += row.anderson_accepted;
    assert(sim.ledger().back().relax == alpha);
    R.J_last = R.err.back();
    R.J_c = (vec(sim.last_step().J_c) - J_star).norm() / jn;
    Eigen::Matrix3Xd V;
    sim.stepper().velocities(V);
    const VectorXd vv = Eigen::Map<const VectorXd>(V.data(), V.size());
    R.v = (vv - v_star).norm() / v_star.norm();
    std::printf("%s |J*| = %.6e kg m/s, |v*| = %.6e m/s; %d regular sweeps (capped %d), r_p %.3e, r_d %.3e m/s\n", tag, jn, v_star.norm(),
                R.res.sweeps, int(R.res.capped), R.res.r_p, R.res.r_d);
    std::printf("    |J^k - J*| / |J*|, k = 1..:");
    for (size_t k = 0; k < R.err.size(); ++k) std::printf("%s%.3e", k % 10 == 0 ? "\n     " : " ", R.err[k]);
    std::printf("\n    sweeps against the host replay: max |J^k - J^k_host| / |J*| = %.3e (tolerance 1e-9)\n", R.replay_max);
    return R;
}

// the smallest eigenvalue of B^-1/2 S B^-1/2 with S = (N M^-1 N^T)^-1: >= 1 when the shell's effective mass is above beta
double shell_over_beta(const Host& H, const Air& air) {
    const MatrixXd P = H.N * H.M.diagonal().cwiseInverse().asDiagonal() * H.N.transpose();
    VectorXd bh(kWalls);
    for (int f = 0; f < kWalls; ++f) bh(f) = std::sqrt(air.beta[size_t(f)]);
    const MatrixXd T = bh.asDiagonal() * P * bh.asDiagonal();   // B^1/2 P B^1/2 = (B^-1/2 S B^-1/2)^-1
    const Eigen::SelfAdjointEigenSolver<MatrixXd> es(T);
    return 1.0 / es.eigenvalues().maxCoeff();
}

}  // namespace

int main() {
    try {
        static_assert(sizeof(cs::real) == sizeof(double), "the oracles' tolerances are for the double build");
        const std::string obj = write_obj();
        std::vector<int3> tris;   // the patch's triangles, as the OBJ numbers them (one body, no prescribed vertex)
        for (int j = 0; j + 1 < kNy; ++j)
            for (int i = 0; i + 1 < kNx; ++i) {
                const int a = j * kNx + i, b = a + 1, c = a + kNx, d = c + 1;
                tris.push_back(int3{a, b, d});
                tris.push_back(int3{a, d, c});
            }

        // (a) the KKT solution
        {
            const Air air = make_air(11, 0.5, 2.0);
            const json c = {{"h0", kH}, {"beta", {{"rule", "sheet_mass"}}}, {"k_max", 50}, {"eps_r", 1e-10}, {"eps_a", 1e-10}};
            const Run R = run(obj, c, air, "(a) A with generalized eigenvalues in [0.5, 2] x beta:");
            double worst = 0.0;
            for (size_t k = 1; k < R.err.size(); ++k) worst = std::max(worst, R.err[k] / R.err[k - 1]);
            std::printf("    the converged step against the KKT solution: last J %.3e, J_c %.3e, committed velocities %.3e (tolerance "
                        "1e-8); per-sweep contraction up to %.4f (above 1/2: A straddles beta)\n", R.J_last, R.J_c, R.v, worst);
            assert(R.replay_max <= 1e-9);
            assert(!R.res.capped && R.res.sweeps < 50);
            assert(R.J_last <= 1e-8 && R.J_c <= 1e-8 && R.v <= 1e-8);
        }

        // (b) the mass-only sheet at beta = m_f contracts by at most 1/2 per sweep
        {
            const Air air = make_air(12, 0.1, 0.9);
            const json c = {{"h0", kH}, {"beta", {{"rule", "sheet_mass"}}}, {"k_max", 12}, {"eps_r", 0.0}, {"eps_a", 0.0}};
            {
                couple::AeroSimulator probe_sim(scene_desc(obj, c), mock(air));
                const Host H = host_model(probe_sim.stepper(), tris, air);
                const double lo = shell_over_beta(H, air);
                std::printf("(b) the shell's effective mass over beta: smallest eigenvalue of B^-1/2 S B^-1/2 = %.4f (>= 1: S above B; A's "
                            "generalized eigenvalues in [0.1, 0.9]: A below B)\n", lo);
                assert(lo >= 1.0);
            }
            const Run R = run(obj, c, air, "(b) A with generalized eigenvalues in [0.1, 0.9] x beta:");
            double worst = 0.0;
            std::printf("    per sweep:");
            for (size_t k = 1; k < R.err.size(); ++k) {
                const double q = R.err[k] / R.err[k - 1];
                worst = std::max(worst, q);
                std::printf(" %.4f", q);
            }
            std::printf("\n    the largest contraction per sweep %.6f (tolerance 0.5 + 1e-3)\n", worst);
            assert(R.replay_max <= 1e-9);
            assert(R.res.sweeps == 12 && R.res.capped);
            assert(worst <= 0.5 + 1e-3);
        }

        // (c) S7 7.4 (phase 2 Task 2): the relaxed and the Anderson-mixed sweeps keep the fixed point (KKT), the relaxed host replay,
        // and the device's mixing is deterministic
        {
            const Air air = make_air(11, 0.5, 2.0);
            const json c = {{"h0", kH}, {"beta", {{"rule", "sheet_mass"}}}, {"k_max", 50}, {"eps_r", 1e-10}, {"eps_a", 1e-10}};
            const cs::AccelerationSettings s7 = cs::resolve_acceleration(scene_desc(obj, c), cs::Profile::S7);
            std::vector<std::pair<double, int>> cells;
            for (double a : {1.0, 1.3, 1.5, 1.7})
                for (int m : {0, 3}) cells.push_back({a, m});
            cells.push_back({s7.relax, s7.anderson});   // the s7 profile's resolved values (the adopted defaults)
            std::printf("(c) case (a)'s air, k_max 50, eps 1e-10: relax x anderson (the last cell the s7 profile's: relax %g, anderson %d)\n",
                        s7.relax, s7.anderson);
            for (size_t i = 0; i < cells.size(); ++i) {
                const auto [a, m] = cells[i];
                char tag[96];
                std::snprintf(tag, sizeof tag, "(c) relax %.1f, anderson %d%s:", a, m, i + 1 == cells.size() ? " (the s7 profile's)" : "");
                const Run R = run(obj, c, air, tag, a, m);
                std::printf("    relax %.1f, anderson %d: %d sweeps, %lld mixed; against the KKT solution last J %.3e, J_c %.3e, velocities "
                            "%.3e (tolerance 1e-8); against the relaxed replay %.3e over every sweep, %.3e over sweeps 0-2 (tolerance 1e-9)\n",
                            a, m, R.res.sweeps, R.anderson_accepted, R.J_last, R.J_c, R.v, R.replay_max, R.replay_max_first3);
                assert(!R.res.capped && R.res.sweeps < 50);
                assert(R.J_last <= 1e-8 && R.J_c <= 1e-8 && R.v <= 1e-8);
                if (m == 0) {
                    assert(R.replay_max <= 1e-9 && R.anderson_accepted == 0);
                } else {
                    assert(R.replay_max_first3 <= 1e-9 && R.anderson_accepted >= 1);
                    const Run R2 = run(obj, c, air, "    (the same cell again, a second simulator)", a, m);
                    assert(R2.J.size() == R.J.size() && R2.res.sweeps == R.res.sweeps && R2.anderson_accepted == R.anderson_accepted);
                    for (size_t k = 0; k < R.J.size(); ++k)
                        assert(R2.J[k].size() == R.J[k].size() &&
                               std::memcmp(R2.J[k].data(), R.J[k].data(), sizeof(double) * R.J[k].size()) == 0);
                    std::printf("    the second simulator: every sweep's J bit for bit (%zu sweeps)\n", R.J.size());
                }
            }
        }
        std::printf("test_couple_oracles: PASS\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_oracles: exception: %s\n", e.what());
        return 1;
    }
}
