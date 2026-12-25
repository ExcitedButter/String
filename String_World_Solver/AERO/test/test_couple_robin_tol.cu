// S7 phase 2 Task 3 (spec 7.3 (ii); the plan's P-RB1, P-RB3, P-RB4, P-RB19): the Robin solve's per-sweep tolerance computed on the device in
// the driver's sweep path, its stop guard, and the ledger's robin_tol_max and poisson_warm. C++20, links aero_couple.
// (a) launch_robin_tol against robin_tol_host on 2,000 cases (n 1 to 4,000 walls; sigma~ normal with a scale log-uniform in [1e-3, 10]; 1 % of
//     the cases one NaN sigma~, 1 % all sigma~ 0; r_p, r_d log-uniform in [1e-9, 1e-1]; dv in [1.26e-3, 1]; refused 0 or 1): tol, S_sigma
//     (max |sigma~|, the NaN ignored), tol_ok and *d_tol bit for bit; the cases at the floor, the ceiling and between printed;
// (b) the stop guard (P-RB3) on couple::MockAir (test_couple_sweeps.cu's patch and mock air), the legacy step with the phase-2 keys of the s7
//     profile (anderson 3, robin_tol "adaptive", robin_warm true), set_record_sweeps(true), 30 steps: every regular sweep's tol and tol_ok
//     those of robin_tol_host on the previous sweep's r_p, r_d, the sweep's dv and S_sigma and the refusal before it, bit for bit; no step
//     converges on a sweep whose tol_ok is 0; after a refusal the next sweep runs at tol <= max(1e-6, eta (eps_a + eps_r dv) / S_sigma) of its
//     own (the refusing sweep's bound printed beside) with tol_ok 1; the refusals counted. With the sheet and the mock's air moving at 500 m/s
//     along the normal without gravity (sigma~ some 1e4 times the first run's; the guard's bound some 2e-10) every regular sweep runs at 1e-6
//     (the floor) with tol_ok 1 and every step converges (without the floor in tol_ok none would);
// (c) the row (P-RB19) on the real air (FacadeAir, app/config/aero/sheet_in_box.json, its legacy step with the CG graph): under robin_tol
//     "adaptive" robin_tol_max = max(1e-4, the regular sweeps' tol) and poisson_warm = K + 2 with robin_warm (sweep 0's solve, the K regular
//     sweeps' and the commit), 0 without; under a fixed robin_tol 1e-5 robin_tol_max 1e-5.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// test_couple_sweeps.cu's patch, scene and mock air (its kNx ... kG, write_obj, body, scene_json, scene_desc, air_config and mock, lines
// 127-218 at 7a2343a) copied verbatim (P-R11), with that file's includes.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <couple/admm_device.cuh>
#include <couple/aero_simulator.h>
#include <couple/beta.h>
#include <couple/coupled_run.h>
#include <couple/facade_air.h>
#include <couple/mock_air.h>
#include <couple/wall_ops.h>
#include <scene/acceleration.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <cuda_runtime.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <limits>
#include <fstream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;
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

// ------------------------------------------------------------------------------------------------ this test's helpers

bool same_bits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }

// (a)
void test_kernel_against_host() {
    std::mt19937_64 rng(2026);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::normal_distribution<double> normal(0.0, 1.0);
    const couple::RobinTolRule R{0.1, 1e-6, 1e-2};
    double *d_sigma = nullptr, *d_tol = nullptr;
    unsigned long long* d_scratch = nullptr;
    couple::SweepReadback* d_sweep = nullptr;
    CS_CUDA_CHECK(cudaMalloc(&d_sigma, 4000 * sizeof(double)));
    CS_CUDA_CHECK(cudaMalloc(&d_tol, sizeof(double)));
    CS_CUDA_CHECK(cudaMalloc(&d_scratch, sizeof(unsigned long long)));
    CS_CUDA_CHECK(cudaMalloc(&d_sweep, sizeof(couple::SweepReadback)));
    int at_floor = 0, at_ceil = 0, between = 0, ok = 0, refused_cases = 0, nan_cases = 0, zero_cases = 0;
    for (int c = 0; c < 2000; ++c) {
        const int n = 1 + int(u01(rng) * 4000.0) % 4000;
        const double scale = std::pow(10.0, -3.0 + 4.0 * u01(rng));
        std::vector<double> sigma(static_cast<size_t>(n));
        for (double& s : sigma) s = scale * normal(rng);
        const double kind = u01(rng);
        if (kind < 0.01) {
            sigma[size_t(int(u01(rng) * n) % n)] = std::numeric_limits<double>::quiet_NaN();
            ++nan_cases;
        } else if (kind < 0.02) {
            std::fill(sigma.begin(), sigma.end(), 0.0);
            ++zero_cases;
        }
        couple::SweepReadback w{};
        w.r_p = std::pow(10.0, -9.0 + 8.0 * u01(rng));
        w.r_d = std::pow(10.0, -9.0 + 8.0 * u01(rng));
        w.dv = 1.26e-3 + (1.0 - 1.26e-3) * u01(rng);
        w.tol = -1.0, w.S_sigma = -1.0, w.tol_ok = -1;
        const int refused = int(u01(rng) < 0.5);
        refused_cases += refused;
        CS_CUDA_CHECK(cudaMemcpy(d_sigma, sigma.data(), sizeof(double) * size_t(n), cudaMemcpyHostToDevice));
        CS_CUDA_CHECK(cudaMemcpy(d_sweep, &w, sizeof w, cudaMemcpyHostToDevice));
        couple::launch_robin_tol(n, d_sigma, d_sweep, R, refused, d_scratch, d_tol);
        couple::SweepReadback got{};
        double tol_word = 0;
        CS_CUDA_CHECK(cudaMemcpy(&got, d_sweep, sizeof got, cudaMemcpyDeviceToHost));
        CS_CUDA_CHECK(cudaMemcpy(&tol_word, d_tol, sizeof tol_word, cudaMemcpyDeviceToHost));
        double S = 0.0;   // the host's maximum, the NaN ignored (k_residual_maxima's rule)
        for (double s : sigma)
            if (!std::isnan(s)) S = std::max(S, std::fabs(s));
        const couple::RobinTolOut ref = couple::robin_tol_host(w.r_p, w.r_d, w.dv, S, R, refused);
        const bool same = same_bits(got.tol, ref.tol) && same_bits(got.S_sigma, ref.S_sigma) && got.tol_ok == ref.tol_ok && same_bits(tol_word, ref.tol) &&
                          same_bits(ref.S_sigma, S) && got.r_p == w.r_p && got.r_d == w.r_d && got.dv == w.dv;
        if (!same)
            std::fprintf(stderr, "(a) case %d (n %d): the device tol %.17g S %.17g ok %d word %.17g; the host tol %.17g S %.17g ok %d\n", c, n, got.tol,
                         got.S_sigma, got.tol_ok, tol_word, ref.tol, ref.S_sigma, ref.tol_ok);
        assert(same);
        ok += ref.tol_ok;
        if (ref.tol == R.floor) ++at_floor;
        else if (ref.tol == R.ceil) ++at_ceil;
        else ++between;
    }
    for (void* p : {static_cast<void*>(d_sigma), static_cast<void*>(d_tol), static_cast<void*>(d_scratch), static_cast<void*>(d_sweep)})
        CS_CUDA_CHECK(cudaFree(p));
    std::printf("(a) launch_robin_tol against robin_tol_host: 2000 cases bit for bit (tol, S_sigma, tol_ok, *d_tol): %d at the floor, %d at the "
                "ceiling, %d between; %d with tol_ok; %d after a refusal; %d with a NaN sigma~, %d with sigma~ 0\n",
                at_floor, at_ceil, between, ok, refused_cases, nan_cases, zero_cases);
    assert(at_floor > 0 && at_ceil > 0 && between > 0 && nan_cases > 0 && zero_cases > 0);
}

// (b): one run of 30 steps; returns the refusals; floor_only asserts that every regular sweep ran at the floor
struct GuardRun {
    int steps = 0, sweeps = 0, refusals = 0, converged = 0, off_floor = 0;
    double S_mean = 0, S_n = 0, worst_next = 0, worst_refusing = 0;
};

GuardRun guard_run(const cs::SceneDesc& desc, couple::MockAirConfig cfg, bool floor_only, const char* what) {
    cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
    acc.anderson = 3;                 // the s7 profile's phase-2 keys (Task 2's adopted anderson; this task's two)
    acc.robin_tol_adaptive = true;
    acc.robin_warm = true;
    couple::AeroSimulator sim(desc, mock(std::move(cfg)), acc);
    sim.set_record_sweeps(true);
    const cs::CouplingDesc& c = *desc.coupling;
    const couple::RobinTolRule R{0.1, c.eps_a, c.eps_r};
    GuardRun g;
    for (int n = 0; n < 30; ++n) {
        const couple::StepResult r = sim.step();
        const auto& sw = sim.last_sweeps();
        assert(int(sw.size()) == r.sweeps + 1);
        ++g.steps, g.sweeps += r.sweeps;
        int refused_prev = 0;
        for (size_t k = 1; k < sw.size(); ++k) {
            const couple::SweepRecord& s = sw[k];
            // the device rule on the record's inputs: the previous sweep's r_p, r_d; this sweep's dv and S_sigma
            const couple::RobinTolOut ref = couple::robin_tol_host(sw[k - 1].r_p, sw[k - 1].r_d, s.dv, s.S_sigma, R, refused_prev);
            assert(same_bits(ref.tol, s.tol) && ref.tol_ok == s.tol_ok);
            g.S_mean += s.S_sigma, g.S_n += 1;
            const double bound = s.S_sigma > 0 ? R.eta * (R.eps_a + R.eps_r * s.dv) / s.S_sigma : std::numeric_limits<double>::infinity();
            if (refused_prev) {   // the sweep after a refusal: at the stop-compatible tolerance of its own bound
                const couple::SweepRecord& p = sw[k - 1];
                const double refusing = R.eta * (R.eps_a + R.eps_r * p.dv) / p.S_sigma;
                g.worst_next = std::max(g.worst_next, s.tol / std::max(1e-6, bound));
                g.worst_refusing = std::max(g.worst_refusing, s.tol / std::max(1e-6, refusing));
                assert(s.tol <= std::max(1e-6, bound) && s.tol_ok == 1);
            }
            if (floor_only && !(s.tol == 1e-6 && s.tol_ok == 1)) {
                std::printf("(b) %s: step %d sweep %zu: tol %.6e, tol_ok %d, S_sigma %.6e, dv %.6e, the previous sweep's r_p %.6e r_d %.6e\n", what, n, k,
                            s.tol, s.tol_ok, s.S_sigma, s.dv, sw[k - 1].r_p, sw[k - 1].r_d);
                ++g.off_floor;
            }
            const double stop = c.eps_a + c.eps_r * s.dv;
            const bool passes = s.r_p <= stop && s.r_d <= stop && int(k) >= c.min_sweeps;
            const bool last = k + 1 == sw.size();
            if (last && !r.capped) assert(passes && s.tol_ok == 1);   // a step converges only on a sweep whose tolerance met the guard
            if (passes && !s.tol_ok) {
                assert(!last || r.capped);   // a refusal: not the step's end unless the step is capped
                ++g.refusals;
            }
            refused_prev = passes && !s.tol_ok ? 1 : 0;
        }
        g.converged += r.capped ? 0 : 1;
    }
    g.S_mean /= std::max(g.S_n, 1.0);
    std::printf("(b) %s: 30 steps, %d regular sweeps, %d converged, %d refusals; mean S_sigma %.4g m/s; after a refusal tol / max(1e-6, its own bound) "
                "at most %.3g, against the refusing sweep's bound %.3g\n",
                what, g.sweeps, g.converged, g.refusals, g.S_mean, g.worst_next, g.worst_refusing);
    return g;
}

void test_stop_guard(const std::string& obj) {
    const GuardRun plain = guard_run(scene_desc(obj, json{{"h0", kH}}), air_config(21), false, "the patch falling in the mock air");
    assert(plain.converged == 30 && plain.refusals > 0);
    // the sheet and the air at 500 m/s along the patch's normal: sigma~ some 1e4 times the run above's, the guard's bound below the floor
    constexpr double kV = 500.0;
    json j = scene_json(obj, json{{"h0", kH}});
    j["bodies"][0]["initial_velocity"] = json::array({0.0, 0.0, kV});
    // without gravity: the sheet and the air in equilibrium (r near 0, dv = |v - v^n| near 0), so that the guard's bound
    // eta (eps_a + eps_r dv) / S_sigma is some 2e-10, far below the floor: only the floor in tol_ok lets a step end (under gravity the patch and
    // the mock air at 500 m/s drift apart step by step, and the late steps' r^{k-1} lifts the rule's tolerance off the floor)
    j["simulation"]["gravity"] = json::array({0.0, 0.0, 0.0});
    couple::MockAirConfig cfg = air_config(21);
    cfg.s.assign(size_t(kWalls), kV);   // N v = n . v, n = +z on every wall of the patch
    const GuardRun fast = guard_run(cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR), cfg, true, "the patch and the air at 500 m/s");
    std::printf("(b) mean S_sigma %.4g against %.4g: %.3g times\n", fast.S_mean, plain.S_mean, fast.S_mean / plain.S_mean);
    assert(fast.converged == 30 && fast.refusals == 0 && fast.off_floor == 0 && fast.S_mean > 1e3 * plain.S_mean);
}

// (c)
void test_row() {
    const cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "aero/sheet_in_box.json");
    for (int variant = 0; variant < 3; ++variant) {   // adaptive with robin_warm, adaptive without, a fixed 1e-5 with robin_warm
        cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
        acc.air_cg_graph = true;
        acc.robin_tol_adaptive = variant < 2;
        acc.robin_tol = variant < 2 ? 1e-6 : 1e-5;
        acc.robin_warm = variant != 1;
        couple::AeroSimulator sim(desc, std::make_unique<couple::FacadeAir>(desc.air->json_text), acc);
        sim.set_record_sweeps(true);
        int sweeps = 0;
        double tol_max_seen = 0;
        for (int n = 0; n < 4; ++n) {
            const couple::StepResult r = sim.step();
            const couple::LedgerRow& row = sim.ledger().back();
            const auto& sw = sim.last_sweeps();
            double expect = variant < 2 ? 1e-4 : 1e-5;
            for (size_t k = 1; k < sw.size(); ++k) expect = std::max(expect, variant < 2 ? sw[k].tol : 1e-5);
            if (!same_bits(row.robin_tol_max, expect) || row.poisson_warm != (variant != 1 ? r.sweeps + 2 : 0))
                std::fprintf(stderr, "(c) variant %d step %d: robin_tol_max %.17g (expected %.17g), poisson_warm %d, sweeps %d\n", variant, n,
                             row.robin_tol_max, expect, row.poisson_warm, r.sweeps);
            assert(row.n_walls > 0 && same_bits(row.robin_tol_max, expect));
            assert(row.poisson_warm == (variant != 1 ? r.sweeps + 2 : 0));
            sweeps += r.sweeps;
            tol_max_seen = std::max(tol_max_seen, row.robin_tol_max);
        }
        std::printf("(c) sheet_in_box on the real air, %s: 4 steps, %d regular sweeps; robin_tol_max the largest of the step's tolerances (up to "
                    "%.3g), poisson_warm %s\n",
                    variant == 0 ? "robin_tol adaptive, robin_warm" : variant == 1 ? "robin_tol adaptive, cold" : "robin_tol 1e-5, robin_warm", sweeps,
                    tol_max_seen, variant != 1 ? "K + 2 on every row" : "0 on every row");
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before an assert's abort
    const std::string cases = argc > 1 ? argv[1] : "abc";
    const auto run = [&cases](char c) { return cases.find(c) != std::string::npos; };
    try {
        if (run('a')) test_kernel_against_host();
        if (run('b')) test_stop_guard(write_obj());
        if (run('c')) test_row();
        std::printf("test_couple_robin_tol: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_robin_tol: exception: %s\n", e.what());
        return 1;
    }
}
