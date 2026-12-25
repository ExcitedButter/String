// S3 Task 5 (S3 §7 test 8, §4.3, §4.5, §4.7; CM §10, §14.6; the plan's Review Focus 2 and 3): the ledger of the coupled step
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// over a run, the staggered scheme k_max 0, the coupling section's check at load, a release, and the warm start's h / h_prev.
// The patch: a 4 x 3 grid of vertices 2 cm apart in z = 0 (normal +z), 12 triangles, a mass-only sheet (cloth_stvk with mu_mem
// 1e-9 N/m, k_bend 0; sigma_s = 0.2 kg/m^2) falling from rest under gravity -9.81 z, contact off, linear_solver.rel_tol 1e-12,
// h = coupling.h0 = 0.5 ms. Ten walls on triangles 0-9 (as test_couple_oracles: random barycentric weights, tau = +-[0.3, 1],
// A_f |tau_f| = [0.6, 1] A_t), beta = m_f. The mock air: a dense SPD added mass with generalized eigenvalues in [0.5, 2] against
// beta, the walls' free speed s = 0 at first and then the committed wall speed (carry_s: the air moves with the sheet, so the air
// is an added inertia), its warm start the previous commit's J_c.
// (a) 20 steps with the default stop test (eps_r 1e-2, eps_a 1e-6, k_max 8, min_sweeps 1): mom_err <= mom_err_bound on every
//     converged step (and every step converges); the last step's ledger row against a host recomputation from the step's walls,
//     normals and impulses: J_felt = J^K - beta (N v^K - nu^K) from the sweeps, mom_err = |N^T (J_felt - J_c)| over the interface,
//     mom_err_bound = 2 sum_f (beta_f + m_a,f)(eps_a + eps_r dv) (S3 §4.7 as amended), J_norm = sum_f |J_c,f|, mom_tan, all to
//     1e-12 relative;
// (b) the first step with exactly K = 1 .. 5 regular sweeps (stop test off): mom_err decreases with K;
// (c) k_max 0 with min_sweeps 0 (the staggered scheme) runs 3 steps: no regular sweep, capped, J_felt = J^0 bit for bit,
//     r_p = max |N v^0 - nu^1|, r_d = 0, mom_err = |N^T (J^0 - J_c)| (host, 1e-12), and the shell commits v^0: the committed
//     velocities are v^n + h g + M^-1 N^T J^0 (host, 1e-9 relative);
// (d) the coupling section at load: k_max 0 with min_sweeps 1 is refused (std::runtime_error naming coupling.min_sweeps), so are
//     min_sweeps 0 with k_max 3 and min_sweeps 3 with k_max 2; every key of the section round-trips through resolved_config's
//     form, the defaults are S3 §5's, an unknown key is refused, a scene without the section writes none;
// (e) a release: the corner vertex 0 (in triangles 0 and 1, which carry walls) held at rest by a dirichlet region with
//     release_time 10.5 h, 20 steps: held (known, its scripted velocity 0 in the air's sheet state, outside the interface set) up
//     to step 9, free from step 10 on (one more interface vertex, a probe at step 10); |J_norm(10) - J_norm(9)| <= 10 % of
//     J_norm(9);
// (f) the warm start is an impulse over the previous step: when the air's CFL step halves h at step 5 and gives it back at step 6,
//     J^0 = (h / h_prev) J_c of the previous step: one half of it at step 5, twice it at step 6, bit for bit;
// beyond the brief's list, for the parts of S3 §4.2 and §4.4 the cases above do not reach:
// (a') the shell's statistics summed per step equal the ledger's shell columns; the ledger's CSV (write_ledger) has the column
//     table's header and every row, the ones after it was opened too;
// (g) dx_band 1 um: the first step (h = h0 from rest) moves the sheet more than a cell (h g h = 2.5 um without the air) and is
//     flagged (and committed without a redo: from rest the default snapshot policy, when_needed, takes no snapshot, since
//     c_s h max |v^n| = 0 is not above dx_band / 2); the second step's h is the a-priori bound dx_band / (c_s max |v^n|)
//     over the previous interface set (1e-12), which keeps it under a cell;
// (h) the beta rules R2-R4 and the per-triangle carry of the added mass (two walls on one triangle; two walls alone on their
//     triangles and on a pocket side, so without an estimate): R2 beta = m_f + m_a with the probe's m_a at step 0 and
//     m_a,t m_f / sum m_f at step 1 (1e-14); R3 sqrt(m_f m_a) floored at tau_min m_f; R4 m_f + m_a on the walls of the
//     triangles with a known vertex only; on a wall without an estimate each rule's value at m_a = m_f (2 m_f, m_f, 2 m_f), and
//     the carry gives no estimate to a triangle new since the last probe either;
// (i) a heavy air, A's generalized eigenvalues 5-20 x beta (S3 §4.7 as amended): J_felt - J_c = (A - beta)(N v^K - nu^K) is r_p
//     plus r_d through A - beta, so the beta-only bound 2 sum_f beta_f (...) is not one; per sweep of 40 single steps with the
//     stop test off, as if each step committed there (the host's J_c = -A (N v^k - s)) and with that sweep's max(r_p, r_d) for
//     the tolerance: the amended 2 sum_f (beta_f + m_a,f) holds at every sweep and the beta-only one fails at some; the step with
//     eps_a set to the residual of the sweep that exceeds it most (eps_r 0) stops at that sweep, and its ledger row has mom_err
//     above the beta-only formula and within mom_err_bound.
// (j) the air's CFL step: +inf (still air) gives h = h0; a NaN after a commit is refused with std::runtime_error naming the step.
// (k) the frame cap (S3 §4.2 step 1, S3 Task 6): step(t_stop) from t = 0 with t_stop = 2.5 h0 takes h0, then half of what is left
//     (2 h0 >= 1.5 h0), then the rest, and the clock lands on t_stop exactly; a t_stop more than two steps away leaves h = h0, as
//     step() does; a t_stop that is not after the time (or NaN) is refused with std::invalid_argument and nothing changes; and
//     with h0 = 0.1 ms and t_stop = 5 ms (V4's fixed step, 50 per frame) the 49 steps of h0 leave 0.1 ms + 2.6e-19 s, which the
//     50th step lands (a rest above h by a relative 1e-6 or less), not halved into two.
// (l) the sheet the air couples to (S4 Task 7, a cloth body's air_triangles): the patch with air_triangles [[0, 4], [5, 7]] (its
//     triangle 4 = (2, 3, 7) out, the only one with vertex 3) and a second patch 10 cm aside, whole and twice as heavy. The air's
//     sheet is the 23 cloth triangles of mask 1 in their order: a wall on sheet triangle 23 is refused by the air (taken without
//     the mask); with a wall on each of the 23 the driver's step has every free vertex but 3 in its interface set (all 24 without
//     the mask) and each wall's sheet mass m_f has its own body's sigma_s (the per-triangle arrays filtered together): these
//     three fail with the driver's filter off. The WallOps half mirrors the driver's filter in the test (the driver's operators
//     are private): on the sheet, 23 wall triangles, none of them triangle 4, and N^T J exactly 0 on vertex 3 and > 0 on every
//     other free vertex; on the unfiltered cloth triangles the same 23 walls (sheet indices 0-22) also make 23 wall triangles,
//     but (2, 3, 7) among them, and reach vertex 3.
// (m) the clock guard (S3 final review): an air whose CFL step collapses below the clock's resolution (a commit returning 1e-30 s
//     at t = 2 h0, where an ulp is 2.2e-19 s) makes the next step() throw std::runtime_error naming the step, h and t, before the
//     snapshot (the policy "always" would take one) and before the air's begin_step: the shell's step is not open, the clock, the
//     ledger and the air's counts are as they were, and the next call throws alike; the steps before it, at h0, are taken, and a
//     frame landing of 1 ns, far above the resolution of t = 0, is not refused.
// (n) the paper clip (S5 Task 2, a cloth body's mass_scale): the patch with mass_scale [[0, 4, 3], [8, 4, 0.5]] (its triangles 0-3 three
//     times the material's mass, 8-11 half of it, 4-7 as they were) and a wall at the centre of each of the 12 triangles: the step's wall
//     mass m_f has each triangle's own sigma_s x factor (0.6, 0.2, 0.1), beta = m_f (the sheet-mass rule), m_f against the unscaled
//     patch's the factor; the shell's inertia takes the same factors (the lumped masses sum to the areal densities x areas, and vertex 0
//     and vertex 11 are the hand values), the single source of truth of the key.
// (o) S7 D1-D5 (the plan's Task 16, its case (k): this file's (k) was taken): (a)'s 20 steps run twice in one process on identical mock
//     airs, the device algebra and the reference host algebra (set_reference_algebra(true), 83a5db6's run_step): every step's h,
//     sweeps and stop values and every sweep's r_p, r_d, dv, J and nu bit for bit (last_sweeps()), every step's J_felt and w_c bit for
//     bit (last_step()), the ledger rows' mom_err, mom_err_bound, J_norm and mom_tan within 1e-12 relative to J_norm; the same with the
//     contact-aware beta rule and (e)'s held corner, released at step 10 (a probe step and carried steps). S7 D6 (the plan's Task 17):
//     every step's sheet record of the device algebra (last_sheet_record(), the device record read with the step's readback) against
//     the reference's host record of the same states (sheet_record over the downloaded x^{n+1}, v^{n+1}): the centre and velocity within
//     1e-12 relative to their largest component, speed_max and finite exact.
// (p) S7 D5 beyond 256 walls (the plan's Task 17, folded from Task 16's review, M-2): launch_ledger_sums (one block of 256 threads, each
//     thread's walls in order, then a fixed tree) on random walls, n = 257, 3,600 and 12,000 (1 to 47 terms a thread), against the
//     reference algebra's sequential loop (run_step_reference's statements): m_a_trace and bound_mass within 1e-12 relative of
//     themselves, J_norm and the three tan sums within 1e-12 relative to J_norm (spec section 3.4 row D1-D5), the counts copied beside
//     them, and a second launch on the same inputs bit for bit the first.
// (q) S7 7.4 (phase 2 Task 2): (a)'s 20 steps (the default stop test, the carry-s air) at relax 1.5 with anderson 0 and 3: every step
//     converges and mom_err <= mom_err_bound (a relaxed or mixed iterate lies on the air's response J = -A (nu - s), P2-RC3); the
//     ledger's relax 1.5 on every row, anderson_accepted <= max(0, sweeps - 2) on every row (no mixing before the second sweep's end nor
//     after the last; the history restarts each step) and, with anderson 3, a positive sum over the rows; with anderson 0, J_felt =
//     J^K - beta (N v^K - nu^K) recomputed from the record (J^K, nu^K = sweep K-1's output, N v^K = sweep K's) to 1e-12 relative; and
//     set_reference_algebra(true) on a relaxed simulator throws std::logic_error naming "relax" (P2-RC6), and (phase 2 Task 5b,
//     P-RB20) on one with acceleration.probe_stream, naming "probe_stream".
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <couple/admm_device.cuh>
#include <couple/aero_simulator.h>
#include <couple/beta.h>
#include <couple/coupled_run.h>
#include <couple/mock_air.h>
#include <couple/wall_ops.h>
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

std::unique_ptr<couple::MockAir> mock(couple::MockAirConfig c = air_config(21)) { return std::make_unique<couple::MockAir>(std::move(c)); }

// |N^T x| over the interface set (free, not known vertices of wall triangles), from the step's walls and normals
double host_norm_NT(const couple::StepDetail& d, const std::vector<int3>& tris, const std::vector<double>& x, const std::vector<uint8_t>& known) {
    std::vector<V3> out(size_t(kNx * kNy), V3::Zero());
    for (size_t f = 0; f < d.walls.size(); ++f) {
        const int3 id = tris[size_t(d.walls[f].triangle)];
        const int v[3] = {id.x, id.y, id.z};
        const V3 n(d.normals[3 * f], d.normals[3 * f + 1], d.normals[3 * f + 2]);
        for (int j = 0; j < 3; ++j)
            if (!known[size_t(v[j])]) out[size_t(v[j])] += d.walls[f].b[j] * x[f] * n;
    }
    double s = 0.0;
    for (const V3& o : out) s += o.squaredNorm();
    return std::sqrt(s);
}

double rel(double x, double ref) { return std::fabs(x - ref) / std::max(std::fabs(ref), 1e-300); }

// (a)
void test_run(const std::string& obj, const std::vector<int3>& tris) {
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}}), mock());
    sim.set_record_sweeps(true);
    int converged = 0;
    double worst = 0.0;
    std::printf("(a) 20 steps, the default stop test:\n    step sweeps capped        r_p        r_d         dv    mom_err  mom_err_bound   J_norm\n");
    for (int n = 0; n < 20; ++n) {
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        std::printf("    %4d %6d %6d %10.3e %10.3e %10.3e %10.3e %14.3e %10.3e\n", n, r.sweeps, int(r.capped), r.r_p, r.r_d, r.dv, r.mom_err,
                    r.mom_err_bound, row.J_norm);
        assert(row.step == n && row.mom_err == r.mom_err && row.mom_err_bound == r.mom_err_bound && row.sweeps == r.sweeps);
        if (!r.capped) {
            ++converged;
            worst = std::max(worst, r.mom_err / r.mom_err_bound);
            assert(r.mom_err <= r.mom_err_bound);
        }
    }
    std::printf("    %d of 20 steps converged; mom_err / mom_err_bound up to %.3e on them\n", converged, worst);
    assert(converged == 20);

    // the last step's ledger row against a host recomputation
    const couple::StepDetail& d = sim.last_step();
    const auto& sw = sim.last_sweeps();
    const couple::LedgerRow& row = sim.ledger().back();
    const int K = row.sweeps;
    assert(K >= 1 && int(sw.size()) == K + 1);
    double felt_err = 0.0, J_norm = 0.0, bound_mass = 0.0;
    std::vector<double> diff(static_cast<size_t>(kWalls));
    V3 tan = V3::Zero();
    for (int f = 0; f < kWalls; ++f) {
        // J^K and nu^K are the outputs of sweep K - 1; N v^K is sweep K's
        const double felt = sw[size_t(K - 1)].J[size_t(f)] - d.beta[size_t(f)] * (sw[size_t(K)].Nv[size_t(f)] - sw[size_t(K - 1)].nu[size_t(f)]);
        felt_err = std::max(felt_err, rel(d.J_felt[size_t(f)], felt));
        diff[size_t(f)] = d.J_felt[size_t(f)] - d.J_c[size_t(f)];
        J_norm += std::fabs(d.J_c[size_t(f)]);
        assert(d.has_m_a[size_t(f)] == 1);   // every wall has the probe's estimate, carried since step 0
        bound_mass += d.beta[size_t(f)] + d.m_a[size_t(f)];
        const V3 n(d.normals[3 * size_t(f)], d.normals[3 * size_t(f) + 1], d.normals[3 * size_t(f) + 2]);
        tan += d.J_c[size_t(f)] * n;
        const double tau = d.walls[size_t(f)].tau;
        tan[d.walls[size_t(f)].axis] -= d.J_c[size_t(f)] / (tau < 0 ? -std::max(-tau, 1e-3) : std::max(tau, 1e-3));
    }
    const std::vector<uint8_t> known(size_t(kNx * kNy), 0);
    const double mom_err = host_norm_NT(d, tris, diff, known), J_c_norm = host_norm_NT(d, tris, d.J_c, known);
    const double bound = 2.0 * bound_mass * (1e-6 + 1e-2 * row.dv);
    std::printf("    the last step's row against the host: J_felt %.3e, mom_err %.3e, mom_err_rel %.3e, mom_err_bound %.3e, J_norm %.3e, "
                "mom_tan %.3e vs %.3e (tolerance 1e-12)\n", felt_err, rel(row.mom_err, mom_err), rel(row.mom_err_rel, mom_err / J_c_norm),
                rel(row.mom_err_bound, bound), rel(row.J_norm, J_norm), row.mom_tan, tan.norm());
    assert(felt_err <= 1e-12 && rel(row.mom_err, mom_err) <= 1e-12 && rel(row.mom_err_rel, mom_err / J_c_norm) <= 1e-12);
    assert(rel(row.mom_err_bound, bound) <= 1e-12 && rel(row.J_norm, J_norm) <= 1e-12);
    assert(std::fabs(row.mom_tan - tan.norm()) <= 1e-12 * std::max(J_norm, 1e-300));
    assert(row.n_walls == kWalls && row.n_interface == 11 && row.beta_rule == 0 && row.shell_solves == K + 1);

    // the shell's statistics of the step are the ledger's sums; the ledger's CSV holds every row, the later ones too
    const cs::StepStats& st = sim.shell_stats();
    assert(st.outer_iters == row.shell_outer_iters && st.inner_newton == row.shell_newton && st.pcg_iters_total == row.shell_pcg_iters);
    const std::string csv = std::string(CS_TEST_OUTPUT_DIR) + "couple_sweeps_ledger.csv";
    sim.write_ledger(csv);
    (void)sim.step();
    sim.ledger_flush();   // S7 D6, A14 (the plan's Task 17): Ledger::append buffers its rows; the runner flushes once a frame
    std::ifstream in(csv);
    std::string line, header;
    for (size_t c = 0; c < couple::Ledger::columns().size(); ++c) header += (c ? "," : "") + couple::Ledger::columns()[c];
    std::getline(in, line);
    assert(line == header);
    int rows = 0;
    while (std::getline(in, line)) {
        assert(size_t(std::count(line.begin(), line.end(), ',')) + 1 == couple::Ledger::columns().size());
        assert(line.rfind(std::to_string(rows) + ",", 0) == 0);   // the step column
        ++rows;
    }
    std::printf("    %s: the header and %d rows of %zu columns\n", csv.c_str(), rows, couple::Ledger::columns().size());
    assert(rows == 21);

    // S7 section 9.4: the columns after K_min, in the spec's order, and their phase-1 values (plan ruling P-R5)
    {
        const std::vector<std::string>& cols = couple::Ledger::columns();
        const std::vector<std::string> added = {"step_policy", "cfl", "sheet_cells", "n_sub", "window", "relax", "anderson_accepted",
                                                "robin_tol_max", "poisson_warm", "factor_age", "pcg_fused_solves", "pcg_unfused_solves",
                                                "mom_err_mr", "graphs", "api_launches", "api_graph_launches", "api_syncs", "api_allocs",
                                                "growth_calls"};   // S7 P1 (Task 16): the coupled side's noted growths
        assert(cols.size() == 44 + added.size());
        assert(cols[43] == "K_min");
        for (size_t i = 0; i < added.size(); ++i) assert(cols[44 + i] == added[i]);
        for (const couple::LedgerRow& r : sim.ledger().rows()) {
            assert(r.step_policy == 0 && r.n_sub == 1 && r.window == r.h && r.relax == 1.0 && r.anderson_accepted == 0);
            assert(r.robin_tol_max == 1e-6 && r.poisson_warm == 0 && r.factor_age == -1 && r.mom_err_mr == 0.0 && r.graphs == 0);
            assert(r.api_launches == -1 && r.api_graph_launches == -1 && r.api_syncs == -1 && r.api_allocs == -1);
            assert(r.pcg_unfused_solves == 0 && r.pcg_fused_solves == r.shell_newton);   // every Newton step's PCG ran fused
        }
        // sheet_cells = c_s h max |v^n| / dx_band over the previous interface set (0 at the first step: at rest)
        assert(sim.ledger().rows()[0].sheet_cells == 0.0);
        assert(sim.ledger().rows()[5].sheet_cells > 0.0);
    }
}

// (g) the wall check flags a step whose sheet moved more than dx_band; from the second step on, the a-priori bound keeps the step
// at dx_band / (c_s max |v^n|) over the previous interface set
void test_wall_check(const std::string& obj) {
    couple::MockAirConfig c = air_config(21);
    c.dx_band = 1e-6;   // 1 um: the first step from rest moves the sheet about h g h = 2.5 um
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}}), mock(c));
    const couple::StepResult r0 = sim.step();
    const couple::LedgerRow row0 = sim.ledger().back();
    Eigen::Matrix3Xd V;
    sim.stepper().velocities(V);
    double v_max = 0.0;
    for (int i = 0; i < 11; ++i) v_max = std::max(v_max, V.col(i).norm());   // the interface: every vertex but 11
    const couple::StepResult r1 = sim.step();
    const couple::LedgerRow row1 = sim.ledger().back();
    const double h1 = 1e-6 / (2.0 * v_max);
    std::printf("(g) dx_band 1 um: step 0 h = %.3e s, %.3f cells, flagged %d; step 1 h = %.6e s (dx_band / (c_s max|v^n|) = %.6e), "
                "%.3f cells, flagged %d\n", r0.h, row0.wall_move_cells, row0.flagged, r1.h, h1, row1.wall_move_cells, row1.flagged);
    assert(r0.h == kH && r0.flagged && row0.flagged == 1 && row0.wall_move_cells > 1.0 && row0.redo == 0);
    assert(rel(r1.h, h1) <= 1e-12 && !r1.flagged && row1.flagged == 0 && row1.wall_move_cells < 1.0);
}

// (h) the beta rules R2-R4 and the added mass carried per triangle (S3 §4.4): two walls on triangle 8, wall 3 on a pocket side
void test_beta_rules(const std::string& obj) {
    couple::MockAirConfig c = air_config(21);
    c.walls[9].triangle = 8;
    c.walls[0].pocket_side = 1;   // walls 0 and 3 are alone on their triangles and on a pocket side: the air masks their probe
    c.walls[3].pocket_side = 1;   // values, so they have no estimate (nothing to carry before the first probe)
    std::vector<double> probe(static_cast<size_t>(kWalls)), m_f(static_cast<size_t>(kWalls));
    for (int f = 0; f < kWalls; ++f) {
        double s = 0.0;
        for (int g = 0; g < kWalls; ++g) s += c.A[size_t(f) * kWalls + size_t(g)];
        probe[size_t(f)] = std::max(0.0, s);
        m_f[size_t(f)] = kSigma * c.walls[size_t(f)].area * std::max(std::fabs(c.walls[size_t(f)].tau), 1e-3);
    }
    const auto no_estimate = [](int f) { return f == 0 || f == 3; };
    // the rule's value at m_a = m_f where a wall has no estimate (the fallback), at the estimate where it has one
    const auto m_a_used = [&](const couple::StepDetail& d, int f) { return d.has_m_a[size_t(f)] ? d.m_a[size_t(f)] : d.m_f[size_t(f)]; };
    {   // R2 sum: beta = m_f + m_a; the probe's values at step 0, spread by m_f within each triangle at step 1
        couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"beta", {{"rule", "sum"}}}}), mock(c));
        (void)sim.step();
        const couple::StepDetail d0 = sim.last_step();
        const couple::LedgerRow row0 = sim.ledger().back();
        assert(row0.probe == 1 && row0.beta_rule == 2);
        double trace = 0.0;
        for (int f = 0; f < kWalls; ++f) {
            assert(rel(d0.m_f[size_t(f)], m_f[size_t(f)]) <= 1e-15);
            assert(d0.has_m_a[size_t(f)] == (no_estimate(f) ? 0 : 1));
            assert(d0.m_a[size_t(f)] == (no_estimate(f) ? 0.0 : probe[size_t(f)]));
            assert(d0.beta[size_t(f)] == d0.m_f[size_t(f)] + m_a_used(d0, f));
            trace += d0.m_a[size_t(f)];
        }
        assert(d0.beta[0] == 2.0 * d0.m_f[0] && d0.beta[3] == 2.0 * d0.m_f[3]);   // R2 at m_a = m_f
        assert(rel(row0.m_a_trace, trace) <= 1e-15);
        (void)sim.step();
        const couple::StepDetail& d1 = sim.last_step();
        assert(sim.ledger().back().probe == 0);
        double carry_err = 0.0;
        for (int f = 0; f < kWalls; ++f) {
            const int t = c.walls[size_t(f)].triangle;
            double m_at = 0.0, m_ft = 0.0;
            for (int g = 0; g < kWalls; ++g)
                if (c.walls[size_t(g)].triangle == t) {
                    m_at += d0.m_a[size_t(g)];
                    m_ft += d0.m_f[size_t(g)];
                }
            assert(d1.has_m_a[size_t(f)] == (no_estimate(f) ? 0 : 1));
            if (!no_estimate(f)) carry_err = std::max(carry_err, rel(d1.m_a[size_t(f)], m_at * d0.m_f[size_t(f)] / m_ft));
            assert(d1.beta[size_t(f)] == d1.m_f[size_t(f)] + m_a_used(d1, f));
        }
        std::printf("(h) R2: step 0 m_a = the probe, beta = m_f + m_a, and walls 0 and 3 (pocket sides, no estimate) beta = 2 m_f; "
                    "step 1 m_a = m_a,t m_f / sum m_f per triangle within %.3e (walls 8 and 9 share triangle 8: %.4e and %.4e of "
                    "%.4e), walls 0 and 3 still without an estimate\n", carry_err, d1.m_a[8], d1.m_a[9], d0.m_a[8] + d0.m_a[9]);
        assert(carry_err <= 1e-14 && d1.m_a[0] == 0.0 && d1.m_a[3] == 0.0);
    }
    {   // R3 geometric: sqrt(m_f m_a), not below tau_min m_f; m_f on the walls without an estimate (not the floor)
        couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"beta", {{"rule", "geometric"}}}}), mock(c));
        (void)sim.step();
        const couple::StepDetail& d = sim.last_step();
        for (int f = 0; f < kWalls; ++f)
            assert(d.beta[size_t(f)] == std::max(std::sqrt(d.m_f[size_t(f)] * m_a_used(d, f)), 1e-3 * d.m_f[size_t(f)]));
        assert(rel(d.beta[3], d.m_f[3]) <= 1e-15 && rel(d.beta[0], d.m_f[0]) <= 1e-15 && sim.ledger().back().beta_rule == 3);
        std::printf("(h) R3: beta = sqrt(m_f m_a) (floored at tau_min m_f), and m_f on walls 0 and 3 without an estimate (%.3e kg)\n",
                    d.beta[3]);
    }
    {   // R4 contact_aware: m_f + m_a on the walls of triangles 0 and 1, which hold the known vertex 0 (wall 0 without an estimate:
        // 2 m_f); m_f elsewhere (no contact)
        couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"beta", {{"rule", "contact_aware"}}}}, /*hold_corner=*/true), mock(c));
        (void)sim.step();
        const couple::StepDetail& d = sim.last_step();
        int raised = 0;
        for (int f = 0; f < kWalls; ++f) {
            const bool known_vertex = c.walls[size_t(f)].triangle <= 1;
            assert(d.beta[size_t(f)] == (known_vertex ? d.m_f[size_t(f)] + m_a_used(d, f) : d.m_f[size_t(f)]));
            raised += known_vertex ? 1 : 0;
        }
        assert(raised == 2 && d.beta[0] == 2.0 * d.m_f[0] && sim.ledger().back().beta_rule == 4);
        std::printf("(h) R4: m_f + m_a on the %d walls of the triangles with the held vertex (2 m_f on wall 0, without an estimate), m_f "
                    "on the other %d\n", raised, kWalls - raised);
    }
    {   // the carry itself: walls new since the last probe have no estimate, nor have pocket-only triangles; the others share
        // their triangle's m_a,t by m_f
        couple::AddedMassCarry carry(4);
        couple::Wall w[4];
        w[0].triangle = 0;
        w[1].triangle = 1;
        w[2].triangle = 1;
        w[3].triangle = 2;
        w[3].pocket_side = 1;
        const double mf0[4] = {1, 2, 3, 4}, probe0[4] = {10, 20, 30, 40};
        double ma[5];
        uint8_t has[5];
        carry.fold(w, 4, mf0, probe0, ma, has);
        assert(ma[0] == 10 && ma[1] == 20 && ma[2] == 30 && ma[3] == 0 && has[0] && has[1] && has[2] && !has[3]);
        assert(carry.has_estimate()[0] && carry.has_estimate()[1] && !carry.has_estimate()[2] && !carry.has_estimate()[3]);
        couple::Wall v[5];   // the next step's walls: triangle 1 rebuilt, triangle 3 new
        v[0].triangle = 0;
        v[1].triangle = 1;
        v[2].triangle = 1;
        v[3].triangle = 2;
        v[4].triangle = 3;
        const double mf1[5] = {2, 1, 4, 5, 6};
        carry.spread(v, 5, mf1, ma, has);
        assert(ma[0] == 10 && ma[1] == 10 && ma[2] == 40 && has[0] && has[1] && has[2]);
        assert(ma[3] == 0 && !has[3] && ma[4] == 0 && !has[4]);
        double beta[5];
        const std::vector<uint8_t> none;
        couple::wall_beta(couple::BetaRule::Sum, 1.0, 1e-3, v, 5, mf1, ma, has, none, beta);
        assert(beta[0] == 12 && beta[1] == 11 && beta[2] == 44 && beta[3] == 10 && beta[4] == 12);
        std::printf("(h) the carry: a pocket-only triangle and a triangle new since the probe have no estimate (R2: 2 m_f); the "
                    "rebuilt triangle shares its m_a,t by m_f\n");
    }
}

// (o) (the plan's Task 16 case (k)): called from main after test_beta_rules(obj)
void test_device_algebra(const std::string& obj) {
    auto same_bits = [](double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; };
    auto same_values = [](const std::vector<double>& a, const std::vector<double>& b) {
        return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), sizeof(double) * a.size()) == 0);
    };
    for (const char* rule : {"sheet_mass", "contact_aware"}) {
        double sheet_worst = 0.0;   // S7 D6: the sheet records' largest relative difference
        const couple::MockAirConfig c = air_config(21);
        const bool hold = std::string(rule) == "contact_aware";
        couple::AeroSimulator dev(scene_desc(obj, json{{"h0", kH}, {"beta", {{"rule", rule}}}}, hold), mock(c));
        couple::AeroSimulator ref(scene_desc(obj, json{{"h0", kH}, {"beta", {{"rule", rule}}}}, hold), mock(c));
        ref.set_reference_algebra(true);
        dev.set_record_sweeps(true), ref.set_record_sweeps(true);
        int probes = 0;
        for (int k = 0; k < 20; ++k) {
            const couple::StepResult a = dev.step(std::nullopt), b = ref.step(std::nullopt);
            assert(a.sweeps == b.sweeps && a.capped == b.capped && same_bits(a.h, b.h) && same_bits(a.r_p, b.r_p) && same_bits(a.r_d, b.r_d) &&
                   same_bits(a.dv, b.dv));
            const auto &sa = dev.last_sweeps(), &sb = ref.last_sweeps();
            assert(sa.size() == sb.size());
            for (size_t s = 0; s < sa.size(); ++s)
                assert(same_bits(sa[s].r_p, sb[s].r_p) && same_bits(sa[s].r_d, sb[s].r_d) && same_bits(sa[s].dv, sb[s].dv) &&
                       same_values(sa[s].J, sb[s].J) && same_values(sa[s].nu, sb[s].nu) && same_values(sa[s].Nv, sb[s].Nv));
            const couple::LedgerRow &ra = dev.ledger().back(), &rb = ref.ledger().back();
            const double scale = std::max(rb.J_norm, 1e-300);
            for (double d : {ra.mom_err - rb.mom_err, ra.mom_err_bound - rb.mom_err_bound, ra.J_norm - rb.J_norm, ra.mom_tan - rb.mom_tan})
                assert(std::fabs(d) <= 1e-12 * scale);
            assert(ra.probe == rb.probe && ra.n_interface == rb.n_interface && ra.n_walls == rb.n_walls);
            probes += ra.probe;
            assert(same_values(dev.last_step().J_felt, ref.last_step().J_felt) && same_values(dev.last_step().w_c, ref.last_step().w_c));
            assert(same_values(dev.last_step().beta, ref.last_step().beta) && same_values(dev.last_step().m_a, ref.last_step().m_a) &&
                   same_values(dev.last_step().J0, ref.last_step().J0) && same_values(dev.last_step().J_c, ref.last_step().J_c));
            // S7 D6 (the plan's Task 17): the device record of the readback against the reference's host record of the same states
            const couple::SheetRecord &sa_rec = dev.last_sheet_record(), &sb_rec = ref.last_sheet_record();
            double sx = 1e-300, sv = 1e-300;
            for (int c = 0; c < 3; ++c) sx = std::max(sx, std::fabs(sb_rec.x[c])), sv = std::max(sv, std::fabs(sb_rec.v[c]));
            for (int c = 0; c < 3; ++c) {
                assert(std::fabs(sa_rec.x[c] - sb_rec.x[c]) <= 1e-12 * sx && std::fabs(sa_rec.v[c] - sb_rec.v[c]) <= 1e-12 * sv);
                sheet_worst = std::max({sheet_worst, std::fabs(sa_rec.x[c] - sb_rec.x[c]) / sx, std::fabs(sa_rec.v[c] - sb_rec.v[c]) / sv});
            }
            assert(sa_rec.speed_max == sb_rec.speed_max && sa_rec.finite == sb_rec.finite && sb_rec.finite && sb_rec.speed_max > 0.0);
        }
        std::printf("(o) %s: 20 steps (%d probe steps), the device algebra bit for bit the reference's (sums within 1e-12 of J_norm); the "
                    "sheet record within %.2e of the host's, speed_max and finite exact\n", rule, probes, sheet_worst);
    }
}

// (q) S7 7.4 (phase 2 Task 2): called from main after test_device_algebra(obj)
void test_relaxed_sweeps(const std::string& obj) {
    for (int m : {0, 3}) {
        const cs::SceneDesc desc = scene_desc(obj, json{{"h0", kH}});
        cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
        acc.relax = 1.5;
        acc.anderson = m;
        couple::AeroSimulator sim(desc, mock(), acc);
        sim.set_record_sweeps(true);
        long long mixed = 0;
        int sweeps = 0;
        double felt_worst = 0.0, worst = 0.0;
        for (int n = 0; n < 20; ++n) {
            const couple::StepResult r = sim.step();
            const couple::LedgerRow& row = sim.ledger().back();
            assert(!r.capped && r.mom_err <= r.mom_err_bound);
            worst = std::max(worst, r.mom_err / r.mom_err_bound);
            assert(row.relax == 1.5 && row.anderson_accepted <= std::max(0, row.sweeps - 2) && row.anderson_accepted >= 0);
            mixed += row.anderson_accepted;
            sweeps += row.sweeps;
            if (m == 0) {   // J_felt from the record: J^K and nu^K are sweep K-1's outputs, N v^K sweep K's (as (a))
                const couple::StepDetail& d = sim.last_step();
                const auto& sw = sim.last_sweeps();
                const int K = row.sweeps;
                assert(K >= 1 && int(sw.size()) == K + 1);
                for (int f = 0; f < kWalls; ++f) {
                    const double felt =
                        sw[size_t(K - 1)].J[size_t(f)] - d.beta[size_t(f)] * (sw[size_t(K)].Nv[size_t(f)] - sw[size_t(K - 1)].nu[size_t(f)]);
                    felt_worst = std::max(felt_worst, rel(d.J_felt[size_t(f)], felt));
                }
            }
        }
        char felt[96] = "";
        if (m == 0) std::snprintf(felt, sizeof felt, ", J_felt from the record within %.3e relative (tolerance 1e-12)", felt_worst);
        std::printf("(q) relax 1.5, anderson %d: 20 steps, %d sweeps, %lld mixed; every step converged, mom_err / mom_err_bound up to %.3e%s\n",
                    m, sweeps, mixed, worst, felt);
        if (m == 0) assert(felt_worst <= 1e-12 && mixed == 0);
        else assert(mixed > 0);
    }
    // P2-RC6: the reference algebra is 83a5db6's (relax 1, anderson 0)
    for (const auto& [a, m] : {std::pair<double, int>{1.5, 0}, std::pair<double, int>{1.0, 3}}) {
        const cs::SceneDesc desc = scene_desc(obj, json{{"h0", kH}});
        cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
        acc.relax = a;
        acc.anderson = m;
        couple::AeroSimulator sim(desc, mock(), acc);
        bool threw = false;
        try {
            sim.set_reference_algebra(true);
        } catch (const std::logic_error& e) {
            threw = std::string(e.what()).find("relax") != std::string::npos && std::string(e.what()).find("anderson") != std::string::npos;
        }
        assert(threw);
        sim.set_reference_algebra(false);   // off is always allowed before a step
    }
    {   // S7 phase 2 Task 5b (P-RB20): the reference algebra's probe is 83a5db6's, in place: acceleration.probe_stream refused
        const cs::SceneDesc desc = scene_desc(obj, json{{"h0", kH}});
        cs::AccelerationSettings acc = cs::resolve_acceleration(desc, cs::Profile::Legacy);
        acc.probe_stream = true;
        couple::AeroSimulator sim(desc, mock(), acc);
        bool threw = false;
        try {
            sim.set_reference_algebra(true);
        } catch (const std::logic_error& e) {
            threw = std::string(e.what()).find("probe_stream") != std::string::npos;
        }
        assert(threw);
        sim.set_reference_algebra(false);
    }
    std::printf("(q) set_reference_algebra(true) refused on a relaxed, an Anderson and a probe_stream simulator, the message naming relax and "
                "anderson, and probe_stream\n");
}

// (p) (the plan's Task 17, Task 16's review M-2)
void test_ledger_sums_at_scale() {
    std::mt19937_64 rng(77);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    const double tau_min = 1e-3;
    for (const int n : {257, 3600, 12000}) {
        std::vector<couple::Wall> walls(static_cast<size_t>(n));
        std::vector<double> beta(static_cast<size_t>(n)), m_a(static_cast<size_t>(n)), J_c(static_cast<size_t>(n)), normals(3 * size_t(n));
        std::vector<uint8_t> has_m_a(static_cast<size_t>(n));
        std::vector<double3> normals_d(static_cast<size_t>(n));
        for (int f = 0; f < n; ++f) {
            couple::Wall& w = walls[size_t(f)];
            w.triangle = f % 12;
            w.axis = int(rng() % 3);
            const double mag = u01(rng) < 0.1 ? 1e-4 + 9e-4 * u01(rng) : 0.3 + 0.7 * u01(rng);   // a tenth below tau_min: the clamp
            w.tau = u01(rng) < 0.5 ? -mag : mag;
            beta[size_t(f)] = 1e-6 + 1e-4 * u01(rng);
            m_a[size_t(f)] = 1e-4 * u01(rng);
            has_m_a[size_t(f)] = uint8_t(rng() % 2);
            J_c[size_t(f)] = 1e-6 * (2.0 * u01(rng) - 1.0);
            V3 nf(2.0 * u01(rng) - 1.0, 2.0 * u01(rng) - 1.0, 2.0 * u01(rng) - 1.0);
            nf.normalize();
            for (int c = 0; c < 3; ++c) normals[3 * size_t(f) + size_t(c)] = nf(c);
            normals_d[size_t(f)] = make_double3(nf(0), nf(1), nf(2));
        }
        // the reference algebra's statements (aero_simulator.cu, run_step_reference: m_a_trace's loop and the ledger's loop)
        double m_a_trace = 0.0, bound_mass = 0.0, J_norm = 0.0;
        double tan[3] = {0, 0, 0};
        for (double x : m_a) m_a_trace += x;
        for (int f = 0; f < n; ++f) {
            bound_mass += beta[size_t(f)] + (has_m_a[size_t(f)] ? m_a[size_t(f)] : 0.0);
            const double jc = J_c[size_t(f)];
            J_norm += std::fabs(jc);
            for (int c = 0; c < 3; ++c) tan[c] += jc * normals[3 * size_t(f) + size_t(c)];
            const int axis = walls[size_t(f)].axis;
            if (axis >= 0 && axis < 3) tan[axis] -= jc / couple::clamped_tau(walls[size_t(f)].tau, tau_min);
        }
        cs::DeviceArray<couple::Wall> d_walls(walls);
        cs::DeviceArray<double> d_beta(beta), d_m_a(m_a), d_J_c(J_c);
        cs::DeviceArray<uint8_t> d_has(has_m_a);
        cs::DeviceArray<double3> d_normals(normals_d);
        cs::DeviceArray<int> d_counts(std::vector<int>{7, 11, couple::kNoWall});
        cs::DeviceArray<couple::StepReadback> d_step(1);
        couple::StepReadback first{}, second{};
        for (couple::StepReadback* out : {&first, &second}) {
            couple::launch_step_reset(d_step.data());
            couple::launch_ledger_sums(n, d_walls.data(), d_beta.data(), d_m_a.data(), d_has.data(), d_J_c.data(), d_normals.data(), tau_min,
                                       d_counts.data(), d_step.data());
            CS_CUDA_CHECK(cudaMemcpy(out, d_step.data(), sizeof(couple::StepReadback), cudaMemcpyDeviceToHost));
        }
        const couple::LedgerSums& s = first.sums;
        const double e_trace = rel(s.m_a_trace, m_a_trace), e_bound = rel(s.bound_mass, bound_mass), e_J = std::fabs(s.J_norm - J_norm) / J_norm;
        double e_tan = 0.0;
        for (int c = 0; c < 3; ++c) e_tan = std::max(e_tan, std::fabs(s.tan[c] - tan[c]) / J_norm);
        std::printf("(p) n = %5d walls (%d to %d a thread): m_a_trace %.2e, bound_mass %.2e relative; J_norm %.2e, tan %.2e of J_norm\n", n,
                    n / 256, (n + 255) / 256, e_trace, e_bound, e_J, e_tan);
        assert(e_trace <= 1e-12 && e_bound <= 1e-12 && e_J <= 1e-12 && e_tan <= 1e-12);
        assert(s.n_wall_triangles == 7 && s.n_interface == 11 && s.build_error_wall == couple::kNoWall);
        assert(std::memcmp(&first.sums, &second.sums, sizeof(couple::LedgerSums)) == 0);
    }
}

// (b)
void test_mom_err_with_sweeps(const std::string& obj) {
    std::printf("(b) the first step with K regular sweeps:");
    double prev = 1e300;
    for (int K = 1; K <= 5; ++K) {
        couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"k_max", K}, {"eps_r", 0.0}, {"eps_a", 0.0}}), mock());
        const couple::StepResult r = sim.step();
        assert(r.sweeps == K && r.capped);
        std::printf(" K = %d: %.3e%s", K, r.mom_err, K < 5 ? "," : "\n");
        assert(r.mom_err < prev);
        prev = r.mom_err;
    }
}

// (c)
void test_staggered(const std::string& obj, const std::vector<int3>& tris) {
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"k_max", 0}, {"min_sweeps", 0}}), mock());
    sim.set_record_sweeps(true);
    std::vector<cs::real> m(static_cast<size_t>(sim.stepper().n_vertices()));
    CS_CUDA_CHECK(cudaMemcpy(m.data(), sim.stepper().device_mass(), sizeof(cs::real) * m.size(), cudaMemcpyDeviceToHost));
    const std::vector<uint8_t> known(size_t(kNx * kNy), 0);
    std::printf("(c) k_max 0, min_sweeps 0:");
    for (int n = 0; n < 3; ++n) {
        Eigen::Matrix3Xd Vn;
        sim.stepper().velocities(Vn);
        const couple::StepResult r = sim.step();
        const couple::StepDetail& d = sim.last_step();
        const auto& sw = sim.last_sweeps();
        const couple::LedgerRow& row = sim.ledger().back();
        assert(r.sweeps == 0 && r.capped && row.sweeps == 0 && row.capped == 1 && row.shell_solves == 1 && sw.size() == 1);
        assert(std::memcmp(d.J_felt.data(), d.J0.data(), sizeof(double) * d.J0.size()) == 0);
        double rp = 0.0;
        for (int f = 0; f < kWalls; ++f) rp = std::max(rp, std::fabs(sw[0].Nv[size_t(f)] - sw[0].nu[size_t(f)]));
        assert(row.r_p == rp && r.r_p == rp && row.r_d == 0.0);
        std::vector<double> diff(static_cast<size_t>(kWalls));
        for (int f = 0; f < kWalls; ++f) diff[size_t(f)] = d.J0[size_t(f)] - d.J_c[size_t(f)];
        const double mom_err = host_norm_NT(d, tris, diff, known);
        // the shell committed v^0 = v^n + h g + M^-1 N^T J^0
        std::vector<V3> I(size_t(kNx * kNy), V3::Zero());
        for (int f = 0; f < kWalls; ++f) {
            const int3 id = tris[size_t(d.walls[size_t(f)].triangle)];
            const int v[3] = {id.x, id.y, id.z};
            const V3 nf(d.normals[3 * size_t(f)], d.normals[3 * size_t(f) + 1], d.normals[3 * size_t(f) + 2]);
            for (int j = 0; j < 3; ++j) I[size_t(v[j])] += d.walls[size_t(f)].b[j] * d.J0[size_t(f)] * nf;
        }
        Eigen::Matrix3Xd V;
        sim.stepper().velocities(V);
        double v_err = 0.0, v_scale = 0.0;
        for (int i = 0; i < kNx * kNy; ++i) {
            const V3 v0 = Vn.col(i) + V3(0, 0, kH * kG) + I[size_t(i)] / double(m[size_t(i)]);
            v_err = std::max(v_err, (V.col(i) - v0).norm());
            v_scale = std::max(v_scale, v0.norm());
        }
        std::printf(" step %d: r_p = |N v^0 - nu^1| = %.3e, mom_err %.3e (host rel %.3e), v^{n+1} - v^0 %.3e rel;", n, rp, row.mom_err,
                    rel(row.mom_err, mom_err), v_err / v_scale);
        assert(rel(row.mom_err, mom_err) <= 1e-12 && v_err <= 1e-9 * v_scale);
    }
    std::printf("\n");
}

// (d)
void test_load_check(const std::string& obj) {
    struct Case {
        json coupling;
    };
    const Case cases[] = {{json{{"k_max", 0}, {"min_sweeps", 1}}}, {json{{"k_max", 3}, {"min_sweeps", 0}}}, {json{{"k_max", 2}, {"min_sweeps", 3}}}};
    for (const Case& c : cases) {
        bool threw = false;
        try {
            (void)scene_desc(obj, c.coupling);
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("coupling.min_sweeps") != std::string::npos;
            std::printf("(d) k_max %d, min_sweeps %d refused at load: %s\n", c.coupling["k_max"].get<int>(), c.coupling["min_sweeps"].get<int>(),
                        e.what());
        }
        assert(threw);
    }
    (void)scene_desc(obj, json{{"k_max", 0}, {"min_sweeps", 0}});   // the staggered scheme loads

    // every key of the section is read and written back; the resolved config parses to itself; an unknown key is refused; a
    // scene without the section has none and writes none
    const json full = {{"h0", 2e-5}, {"beta", {{"rule", "geometric"}, {"alpha", 0.5}}}, {"tau_min", 2e-3}, {"eps_r", 3e-2},
                       {"eps_a", 4e-6}, {"k_max", 5}, {"min_sweeps", 2}, {"snapshot", "always"}, {"n_redo", 2}, {"c_s", 3.0},
                       {"probe_stride", 7}, {"resolve_warm", false}, {"resolve_from_iterate", true}, {"ledger_csv", "l.csv"}};
    const cs::SceneDesc d = scene_desc(obj, full);
    assert(d.coupling && d.coupling->h0 == 2e-5 && d.coupling->beta.rule == "geometric" && d.coupling->beta.alpha == 0.5);
    assert(d.coupling->tau_min == 2e-3 && d.coupling->eps_r == 3e-2 && d.coupling->eps_a == 4e-6 && d.coupling->k_max == 5);
    assert(d.coupling->min_sweeps == 2 && d.coupling->snapshot == "always" && d.coupling->n_redo == 2 && d.coupling->c_s == 3.0);
    assert(d.coupling->probe_stride == 7 && !d.coupling->resolve_warm && d.coupling->resolve_from_iterate && d.coupling->ledger_csv == "l.csv");
    const json resolved = cs::scene_desc_to_json(d);
    assert(resolved.at("coupling") == full);
    assert(cs::scene_desc_to_json(cs::parse_scene_desc(resolved, CS_TEST_OUTPUT_DIR)) == resolved);
    const cs::CouplingDesc defaults = *scene_desc(obj, json::object()).coupling;
    assert(defaults.h0 == 4.9e-5 && defaults.beta.rule == "sheet_mass" && defaults.k_max == 8 && defaults.min_sweeps == 1 &&
           defaults.eps_r == 1e-2 && defaults.eps_a == 1e-6 && defaults.tau_min == 1e-3 && defaults.probe_stride == 20);
    bool threw = false;
    try {
        (void)scene_desc(obj, json{{"k_maxx", 3}});
    } catch (const std::runtime_error& e) {
        threw = std::string(e.what()).find("k_maxx") != std::string::npos;
    }
    assert(threw);
    json plain = scene_json(obj, json::object());
    plain.erase("coupling");
    const cs::SceneDesc p = cs::parse_scene_desc(plain, CS_TEST_OUTPUT_DIR);
    const json pr = cs::scene_desc_to_json(p);
    assert(!p.coupling && pr.find("coupling") == pr.end());
    std::printf("(d) every coupling key read and written back, the resolved config parses to itself, the defaults are S3 §5's, an "
                "unknown key is refused, a scene without the section writes none\n");
}

// (e)
void test_release(const std::string& obj) {
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}}, /*hold_corner=*/true), mock());
    const auto& mk = static_cast<const couple::MockAir&>(sim.air());
    std::vector<double> J_norm;
    std::printf("(e) vertex 0 held until release_time 10.5 h:\n    step held n_interface probe sweeps   J_norm\n");
    for (int n = 0; n < 20; ++n) {
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const bool held = mk.last_known()[0] != 0;
        std::printf("    %4d %4d %11d %5d %6d %10.4e\n", n, int(held), row.n_interface, row.probe, r.sweeps, row.J_norm);
        assert(held == (n < 10));
        if (held) assert(mk.last_v()[0] == 0.0 && mk.last_v()[1] == 0.0 && mk.last_v()[2] == 0.0);   // scripted: at rest
        assert(row.n_interface == (n < 10 ? 10 : 11));
        assert(row.probe == ((n == 0 || n == 10) ? 1 : 0));
        assert(!r.capped);
        J_norm.push_back(row.J_norm);
    }
    const double jump = std::fabs(J_norm[10] - J_norm[9]) / J_norm[9];
    std::printf("    |J_norm(10) - J_norm(9)| / J_norm(9) = %.4f (tolerance 0.10); the steps before: %.4f, after: %.4f\n", jump,
                std::fabs(J_norm[9] - J_norm[8]) / J_norm[8], std::fabs(J_norm[11] - J_norm[10]) / J_norm[10]);
    assert(jump <= 0.10);
}

// (f)
void test_rescale(const std::string& obj) {
    couple::MockAirConfig c = air_config(21);
    c.dt_cfl_by_step = {1.0, 1.0, 1.0, 1.0, 0.5 * kH, 1.0};   // the commit of step 4 halves step 5; step 6 is back at h0
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}}), mock(c));
    std::vector<double> J_c_prev;
    for (int n = 0; n < 7; ++n) {
        const couple::StepResult r = sim.step();
        const couple::StepDetail& d = sim.last_step();
        const couple::LedgerRow& row = sim.ledger().back();
        const double expect_h = n == 5 ? 0.5 * kH : kH;
        assert(r.h == expect_h && row.h == expect_h && row.h_prev == (n == 0 ? kH : (n == 6 ? 0.5 * kH : kH)));
        if (n == 5 || n == 6) {
            const double factor = n == 5 ? 0.5 : 2.0;
            for (int f = 0; f < kWalls; ++f) assert(d.J0[size_t(f)] == J_c_prev[size_t(f)] * factor);
            std::printf("(f) step %d: h = %.3e s, h_prev = %.3e s: J^0 = %.1f x the previous J_c, bit for bit (wall 0: %.6e = %.1f x %.6e)\n", n,
                        row.h, row.h_prev, factor, d.J0[0], factor, J_c_prev[0]);
        } else if (n > 0) {
            for (int f = 0; f < kWalls; ++f) assert(d.J0[size_t(f)] == J_c_prev[size_t(f)]);
        }
        J_c_prev = d.J_c;
    }
}

// (j) the air's CFL step where it is received: +inf (Cirrus's value for still air) leaves h = h0; NaN after a commit is refused,
// naming the step, rather than hidden by std::min
void test_cfl_check(const std::string& obj) {
    couple::MockAirConfig c = air_config(21);
    c.dt_cfl = std::numeric_limits<double>::infinity();
    c.dt_cfl_by_step = {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()};
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}}), mock(c));
    const couple::StepResult r0 = sim.step();
    assert(r0.h == kH);
    bool threw = false;
    try {
        (void)sim.step();
    } catch (const std::runtime_error& e) {
        threw = std::string(e.what()).find("step 1") != std::string::npos;
        std::printf("(j) the air's CFL step +inf: h = h0 = %g s; NaN after step 1's commit refused: %s\n", r0.h, e.what());
    }
    assert(threw && !sim.stepper().step_open());
}

// (k) the frame cap
void test_frame_cap(const std::string& obj) {
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}}), mock());
    const double t_stop = 2.5 * kH;
    std::vector<double> h;
    while (sim.stepper().time() < t_stop) h.push_back(sim.step(t_stop).h);
    assert(h.size() == 3 && h[0] == kH && h[1] == 0.5 * (t_stop - kH) && h[2] == t_stop - (kH + h[1]));
    const double landed = sim.stepper().time();
    assert(landed == t_stop);
    for (size_t n = 0; n < h.size(); ++n) assert(sim.ledger().rows()[n].h == h[n]);
    assert(sim.step(t_stop + 10.0 * kH).h == kH && sim.step().h == kH);
    const double t = sim.stepper().time();
    for (const double bad : {t, t - kH, std::numeric_limits<double>::quiet_NaN()}) {
        bool threw = false;
        try {
            (void)sim.step(bad);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        assert(threw && !sim.stepper().step_open() && sim.stepper().time() == t && sim.ledger().rows().size() == 5);
    }
    std::printf("(k) t_stop = 2.5 h0 = %.17g s: steps of %.4e, %.4e, %.4e s, the clock then at %.17g s, t_stop exactly; a far t_stop "
                "and none leave h0; t_stop at or before the time, or NaN, refused\n", t_stop, h[0], h[1], h[2], landed);

    // 50 steps of 0.1 ms to the end of a 5 ms frame: the round-off of the summed clock is landed, not halved
    const double h0 = 1e-4, frame = 5e-3;
    couple::AeroSimulator fixed(scene_desc(obj, json{{"h0", h0}}), mock());
    int n = 0;
    double rest_last = 0.0, h_last = 0.0;
    while (fixed.stepper().time() < frame) {
        rest_last = frame - fixed.stepper().time();
        h_last = fixed.step(frame).h;
        ++n;
        assert(n == 50 || h_last == h0);
    }
    assert(n == 50 && fixed.stepper().time() == frame && h_last == rest_last && rest_last > h0 && rest_last <= h0 * (1.0 + 1e-6));
    std::printf("(k) h0 = 0.1 ms, t_stop = 5 ms: 50 steps, the last of %.17g s (h0 + %.2e s of the summed clock's round-off), landed "
                "on %.17g s\n", h_last, h_last - h0, fixed.stepper().time());
}

// (l) the clock guard: h below the clock's resolution is refused where it is computed, before anything changes
void test_clock_guard(const std::string& obj) {
    couple::MockAirConfig c = air_config(21);
    c.dt_cfl_by_step = {1.0, 1e-30};   // the commit of step 1 gives 1e-30 s: step 2 would start at t = 2 h0 with h = 1e-30 s
    // "always": a snapshot before every begin_step, so that a step taken (or half taken) would show in the air's counts
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"snapshot", "always"}}), mock(c));
    const auto& mk = static_cast<const couple::MockAir&>(sim.air());
    assert(sim.step().h == kH && sim.step().h == kH);
    const double t = sim.stepper().time();
    assert(t == kH + kH && t + 1e-30 == t);   // the guard's condition: h cannot advance the clock
    const int committed = mk.committed_steps(), snapshots = mk.snapshots(), robin = mk.robin_solves(), probes = mk.probes();
    const double last_t = mk.last_t(), last_h = mk.last_h();
    assert(committed == 2 && snapshots == 2 && sim.ledger().rows().size() == 2);
    std::string first;
    for (int attempt = 0; attempt < 2; ++attempt) {   // refused alike the second time: nothing was changed by the first
        bool threw = false;
        std::string what;
        try {
            (void)sim.step();
        } catch (const std::runtime_error& e) {
            threw = true;
            what = e.what();
        }
        assert(threw);
        assert(what.find("step 2") != std::string::npos && what.find("e-30") != std::string::npos &&
               what.find("clock") != std::string::npos);
        if (attempt == 0) first = what;
        assert(what == first);
        assert(!sim.stepper().step_open() && sim.stepper().time() == t && sim.ledger().rows().size() == 2);
        assert(mk.committed_steps() == committed && mk.snapshots() == snapshots && mk.robin_solves() == robin && mk.probes() == probes);
        assert(mk.last_t() == last_t && mk.last_h() == last_h);   // begin_step was not called
    }
    // a frame landing of 1 ns from t = 0 (far above the clock's resolution there) is not touched by the guard
    couple::AeroSimulator ok(scene_desc(obj, json{{"h0", kH}}), mock());
    const double t_stop = 1e-9;
    assert(ok.step(t_stop).h == t_stop && ok.stepper().time() == t_stop);
    std::printf("(l) the air's CFL step 1e-30 s after step 1's commit, the clock at t = %.17g s: step 2 refused (%s); nothing "
                "changed (no snapshot, no begin_step, the shell's step closed), refused again alike; a landing of 1 ns taken\n", t,
                first.c_str());
}

// (i) the heavy air: the amended bound holds where the beta-only one fails
void test_heavy_air(const std::string& obj, const std::vector<int3>& tris) {
    constexpr int kTrials = 40;
    const std::vector<uint8_t> known(size_t(kNx * kNy), 0);
    const auto config = [](int trial) {
        couple::MockAirConfig c = air_config(22, 5.0, 20.0);   // of seeds 21-36 the clearest counterexample (1.17 x)
        c.carry_s = false;
        std::mt19937_64 rng(std::uint64_t(100 + trial));
        std::uniform_real_distribution<double> u01(0.0, 1.0);
        c.s.resize(size_t(kWalls));
        c.J0.resize(size_t(kWalls));
        for (int f = 0; f < kWalls; ++f) {
            c.s[size_t(f)] = 0.02 * (u01(rng) - 0.5);
            c.J0[size_t(f)] = 2e-6 * (u01(rng) - 0.5);
        }
        return c;
    };
    int total = 0, exceeded = 0, worst_trial = -1, worst_k = -1;
    double worst_old = 0.0, worst_new = 0.0, worst_r = 0.0, lam_check = 0.0;
    for (int trial = 0; trial < kTrials; ++trial) {
        const couple::MockAirConfig c = config(trial);
        couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"k_max", 30}, {"eps_r", 0.0}, {"eps_a", 0.0}}), mock(c));
        sim.set_record_sweeps(true);
        (void)sim.step();
        const auto& sw = sim.last_sweeps();
        const couple::StepDetail& d = sim.last_step();
        double sum_beta = 0.0, sum_new = 0.0;
        for (int f = 0; f < kWalls; ++f) {
            assert(d.has_m_a[size_t(f)] == 1);
            sum_beta += d.beta[size_t(f)];
            sum_new += d.beta[size_t(f)] + d.m_a[size_t(f)];
        }
        lam_check = sum_new / sum_beta;
        for (size_t k = 1; k < sw.size(); ++k) {
            // as if the step committed after sweep k: J_felt = J^k - beta (N v^k - nu^k) (J^k, nu^k from sweep k - 1), J_c = -A (N v^k - s)
            std::vector<double> diff(static_cast<size_t>(kWalls));
            for (int f = 0; f < kWalls; ++f) {
                double Ax = 0.0;
                for (int g = 0; g < kWalls; ++g) Ax += c.A[size_t(f) * kWalls + size_t(g)] * (sw[k].Nv[size_t(g)] - c.s[size_t(g)]);
                const double felt = sw[k - 1].J[size_t(f)] - d.beta[size_t(f)] * (sw[k].Nv[size_t(f)] - sw[k - 1].nu[size_t(f)]);
                diff[size_t(f)] = felt + Ax;
            }
            const double mom = host_norm_NT(d, tris, diff, known);
            const double r = std::max(sw[k].r_p, sw[k].r_d);
            const double old_bound = 2.0 * sum_beta * r, new_bound = 2.0 * sum_new * r;
            ++total;
            exceeded += mom > old_bound ? 1 : 0;
            worst_new = std::max(worst_new, mom / new_bound);
            if (mom / old_bound > worst_old) {
                worst_old = mom / old_bound;
                worst_trial = trial;
                worst_k = int(k);
                worst_r = r;
            }
            assert(mom <= new_bound);
        }
    }
    std::printf("(i) A at 5-20 x beta (sum (beta + m_a) / sum beta = %.2f on the last trial): %d sweeps of %d single steps; the "
                "beta-only formula exceeded at %d (up to %.3f x), the amended bound at none (up to %.3f of it)\n", lam_check, total,
                kTrials, exceeded, worst_old, worst_new);
    assert(exceeded > 0);
    // the step that stops where the beta-only formula fails most: eps_a = that sweep's max(r_p, r_d), eps_r 0
    couple::AeroSimulator sim(scene_desc(obj, json{{"h0", kH}, {"k_max", 30}, {"eps_r", 0.0}, {"eps_a", worst_r}}), mock(config(worst_trial)));
    const couple::StepResult r = sim.step();
    const couple::StepDetail& d = sim.last_step();
    double sum_beta = 0.0;
    for (int f = 0; f < kWalls; ++f) sum_beta += d.beta[size_t(f)];
    const double beta_only = 2.0 * sum_beta * worst_r;
    std::printf("    trial %d stopped by the stop test after %d sweeps (eps_a %.3e m/s): mom_err %.4e, the beta-only formula %.4e (x %.3f), "
                "mom_err_bound %.4e (%.3f of it)\n", worst_trial, r.sweeps, worst_r, r.mom_err, beta_only, r.mom_err / beta_only,
                r.mom_err_bound, r.mom_err / r.mom_err_bound);
    assert(!r.capped && r.sweeps == worst_k);
    assert(r.mom_err > beta_only && r.mom_err <= r.mom_err_bound);
}

// (l) the sheet the air couples to (S4 Task 7)
void test_air_mask(const std::string& obj) {
    constexpr int kSheet = 23;   // of the 24 cloth triangles: the first patch's 11 of mask 1, then the second's 12
    const double At = 0.5 * kL * kL;
    const auto two_patches = [&](bool mask) {
        json j = scene_json(obj, json{{"h0", kH}});
        j["materials"]["heavy"] = j["materials"]["sheet"];
        j["materials"]["heavy"]["density"] = 400.0;   // sigma_s 0.4 kg/m^2
        if (mask) j["bodies"][0]["air_triangles"] = json::array({json::array({0, 4}), json::array({5, 7})});
        json second = body(obj, false);
        second["name"] = "patch2";
        second["material"] = "heavy";
        second["translation"] = json::array({0.1, 0.0, 0.0});
        j["bodies"].push_back(second);
        return cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR);
    };
    // a wall at the centre of each of the first n sheet triangles (tau 1: the patches' normal is +z), the scalar model's air
    const auto walls_on = [&](int n) {
        couple::MockAirConfig c;
        for (int t = 0; t < n; ++t) {
            couple::Wall w;
            w.triangle = t;
            w.b[0] = w.b[1] = w.b[2] = 1.0 / 3.0;
            w.axis = 2;
            w.tau = 1.0;
            w.area = At;
            w.tile = t;
            c.walls.push_back(w);
            c.b_air.push_back(1e-4);
        }
        return c;
    };
    {   // the air's sheet has 23 triangles: a wall on sheet triangle 23 is refused; without the mask (24) it is taken
        bool threw = false;
        try {
            couple::AeroSimulator sim(two_patches(true), mock(walls_on(kSheet + 1)));
            (void)sim;
        } catch (const std::invalid_argument& e) {
            threw = std::string(e.what()).find("not in the sheet's 23") != std::string::npos;
            std::printf("(l) a wall on sheet triangle 23 of the masked scene: %s\n", e.what());
        }
        assert(threw);
        couple::AeroSimulator whole(two_patches(false), mock(walls_on(kSheet + 1)));
        (void)whole;
    }
    couple::AeroSimulator sim(two_patches(true), mock(walls_on(kSheet)));
    const auto& mk = static_cast<const couple::MockAir&>(sim.air());
    (void)sim.step();
    const couple::LedgerRow& row = sim.ledger().back();
    const couple::StepDetail& d = sim.last_step();
    const int nv = sim.stepper().n_vertices(), nf = sim.stepper().n_free();
    assert(nv == 24 && nf == 24 && mk.last_known().size() == 24);   // the sheet's vertices are the shell's
    assert(row.n_walls == kSheet && d.walls.size() == size_t(kSheet) && row.n_interface == 23);   // every free vertex but 3
    double mf_err = 0.0;
    for (int f = 0; f < kSheet; ++f) {   // sheet triangles 0-10 are the first patch's, 11-22 the second's
        const double sigma = (f < 11 ? 200.0 : 400.0) * 1e-3;
        mf_err = std::max(mf_err, rel(d.m_f[size_t(f)], sigma * At * 1.0));
    }
    assert(mf_err <= 1e-15);
    int n_interface_whole = 0;
    {
        couple::AeroSimulator whole(two_patches(false), mock(walls_on(kSheet)));
        (void)whole.step();
        n_interface_whole = whole.ledger().back().n_interface;
    }
    assert(n_interface_whole == 24);

    // WallOps on the sheet filtered here as the driver filters it (this half mirrors the driver's filter, whose operators are
    // private; the checks above are the driver's): the cloth triangles of mask 1, in their order, against the unfiltered list
    const cs::Scene& scene = sim.stepper().scene();
    const std::vector<int3> cloth = scene.cloth_triangles();
    const std::vector<uint8_t> mask = scene.cloth_triangle_air_mask();
    assert(cloth.size() == 24 && mask.size() == 24);
    std::vector<int3> sheet;
    for (size_t t = 0; t < cloth.size(); ++t) {
        assert(mask[t] == (t == 4 ? 0 : 1));
        if (mask[t]) sheet.push_back(cloth[t]);
    }
    const couple::MockAirConfig c = walls_on(kSheet);
    cs::DeviceArray<uint8_t> known;
    known.upload(std::vector<uint8_t>(size_t(nv), 0));
    const std::vector<double> J(size_t(kSheet), 1.0);
    struct Ops {
        int n_wall_triangles = 0;
        std::vector<int3> ids;
        std::vector<double3> NT;
    };
    const auto build = [&](const std::vector<int3>& list) {
        couple::WallOps ops(nv, nf, list);
        ops.build(c.walls.data(), kSheet, sim.stepper().device_x_prev(), known.data());
        Ops o;
        o.n_wall_triangles = ops.n_wall_triangles();
        o.ids.resize(size_t(o.n_wall_triangles));
        CS_CUDA_CHECK(cudaMemcpy(o.ids.data(), ops.d_wall_triangle_ids(), sizeof(int3) * o.ids.size(), cudaMemcpyDeviceToHost));
        cs::DeviceArray<double3> out(static_cast<size_t>(nf));
        ops.apply_NT(J.data(), out.data());
        o.NT.resize(size_t(nf));
        CS_CUDA_CHECK(cudaMemcpy(o.NT.data(), out.data(), sizeof(double3) * o.NT.size(), cudaMemcpyDeviceToHost));
        return o;
    };
    const Ops masked = build(sheet), unfiltered = build(cloth);
    // the count is 23 either way (walls on sheet indices 0-22); what the filter changes is which triangles carry them
    assert(masked.n_wall_triangles == kSheet && unfiltered.n_wall_triangles == kSheet);
    const auto has_237 = [](const Ops& o) {
        return std::any_of(o.ids.begin(), o.ids.end(), [](const int3& id) { return id.x == 2 && id.y == 3 && id.z == 7; });
    };
    assert(!has_237(masked) && has_237(unfiltered));
    assert(masked.NT[3].x == 0.0 && masked.NT[3].y == 0.0 && masked.NT[3].z == 0.0);
    int nonzero = 0;
    for (int i = 0; i < nf; ++i) nonzero += (i != 3 && masked.NT[size_t(i)].z > 0.0) ? 1 : 0;
    assert(nonzero == nf - 1);
    assert(unfiltered.NT[3].z > 0.0);
    std::printf("(l) air_triangles [[0, 4], [5, 7]] on the first of two patches: the air's sheet %d of %zu cloth triangles; a step "
                "with %d walls: %d interface vertices (%d without the mask), m_f by each wall's own sigma_s within %.1e; WallOps on "
                "the sheet: %d wall triangles, (2, 3, 7) not among them, N^T J on vertex 3 = (%g, %g, %g), on the %d others > 0 "
                "(on the unfiltered triangles: %d wall triangles, (2, 3, 7) among them, %.4g on vertex 3)\n", kSheet, cloth.size(),
                row.n_walls, row.n_interface, n_interface_whole, mf_err, masked.n_wall_triangles, masked.NT[3].x, masked.NT[3].y,
                masked.NT[3].z, nonzero, unfiltered.n_wall_triangles, unfiltered.NT[3].z);
}

// (n) the paper clip (S5 Task 2, a cloth body's mass_scale)
void test_mass_scale(const std::string& obj) {
    constexpr int kTri = 12;   // the patch's triangles: 0-3 three times the material's mass, 4-7 as it is, 8-11 half of it
    const double At = 0.5 * kL * kL;
    const auto factor_of = [](int t) { return t < 4 ? 3.0 : (t < 8 ? 1.0 : 0.5); };
    const auto sim_of = [&](bool scaled) {
        json j = scene_json(obj, json{{"h0", kH}});
        if (scaled) j["bodies"][0]["mass_scale"] = json::array({json::array({0, 4, 3.0}), json::array({8, 4, 0.5})});
        couple::MockAirConfig c;
        for (int t = 0; t < kTri; ++t) {   // a wall at the centre of each triangle (tau 1: the patch's normal is +z), the scalar model's air
            couple::Wall w;
            w.triangle = t;
            w.b[0] = w.b[1] = w.b[2] = 1.0 / 3.0;
            w.axis = 2;
            w.tau = 1.0;
            w.area = At;
            w.tile = t;
            c.walls.push_back(w);
            c.b_air.push_back(1e-4);
        }
        return std::make_unique<couple::AeroSimulator>(cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR), mock(std::move(c)));
    };
    const auto plain = sim_of(false), scaled = sim_of(true);
    (void)plain->step();
    (void)scaled->step();
    const couple::StepDetail &dp = plain->last_step(), &ds = scaled->last_step();
    assert(dp.m_f.size() == size_t(kTri) && ds.m_f.size() == size_t(kTri) && ds.beta.size() == size_t(kTri));
    double mf_err = 0.0, ratio_err = 0.0, beta_err = 0.0, plain_err = 0.0;
    for (int f = 0; f < kTri; ++f) {   // walls on triangles 0-11 in order
        mf_err = std::max(mf_err, rel(ds.m_f[size_t(f)], kSigma * factor_of(f) * At * 1.0));
        plain_err = std::max(plain_err, rel(dp.m_f[size_t(f)], kSigma * At * 1.0));
        ratio_err = std::max(ratio_err, rel(ds.m_f[size_t(f)] / dp.m_f[size_t(f)], factor_of(f)));
        beta_err = std::max(beta_err, rel(ds.beta[size_t(f)], ds.m_f[size_t(f)]));   // the sheet-mass rule R0: beta = m_f
    }
    assert(mf_err <= 1e-15 && plain_err <= 1e-15 && ratio_err <= 1e-14 && beta_err <= 1e-15);
    // the shell's inertia takes the same factors: the lumped masses sum to At x the sum of the triangles' sigma_s (the sheet's whole
    // mass is free), and by hand vertex 0 (triangles 0 and 1, both x 3) is 2 x 0.6 At / 3, vertex 11 (triangles 10 and 11, both x 0.5)
    // 2 x 0.1 At / 3
    const cs::Scene& s = scaled->stepper().scene();
    const cs::Scene& p = plain->stepper().scene();
    assert(s.n_free == kNx * kNy && p.n_free == kNx * kNy);
    double m_scaled = 0.0, m_plain = 0.0, m_sigma = 0.0;
    for (int v = 0; v < s.n_free; ++v) {
        m_scaled += s.mass[size_t(v)];
        m_plain += p.mass[size_t(v)];
    }
    const std::vector<double> sigma = s.cloth_triangle_areal_density();
    assert(sigma.size() == size_t(kTri));
    for (int t = 0; t < kTri; ++t) m_sigma += sigma[size_t(t)] * At;
    const double v0_err = rel(s.mass[0], 2.0 * 0.6 * At / 3.0), v11_err = rel(s.mass[11], 2.0 * 0.1 * At / 3.0);
    std::printf("(n) mass_scale [[0, 4, 3], [8, 4, 0.5]] on the patch: the walls' m_f = sigma_s x factor x A within %.1e (unscaled %.1e), "
                "m_f scaled / unscaled = the factor within %.1e, beta = m_f within %.1e; the lumped masses sum to %.6e kg (%.6e "
                "unscaled; by hand %.6e), the areal densities x areas to %.6e, vertex 0 within %.1e of 2 x 0.6 At / 3, vertex 11 within "
                "%.1e of 2 x 0.1 At / 3\n", mf_err, plain_err, ratio_err, beta_err, m_scaled, m_plain, 3.6 * At, m_sigma, v0_err, v11_err);
    assert(rel(m_scaled, 3.6 * At) <= 1e-12 && rel(m_plain, 12 * kSigma * At) <= 1e-12 && rel(m_sigma, m_scaled) <= 1e-12);
    assert(v0_err <= 1e-12 && v11_err <= 1e-12);
}

}  // namespace

int main() {
    try {
        static_assert(sizeof(cs::real) == sizeof(double), "the ledger's tolerances are for the double build");
        const std::string obj = write_obj();
        const std::vector<int3> tris = patch_triangles();
        test_run(obj, tris);
        test_mom_err_with_sweeps(obj);
        test_staggered(obj, tris);
        test_load_check(obj);
        test_release(obj);
        test_rescale(obj);
        test_wall_check(obj);
        test_beta_rules(obj);
        test_device_algebra(obj);
        test_relaxed_sweeps(obj);
        test_ledger_sums_at_scale();
        test_heavy_air(obj, tris);
        test_cfl_check(obj);
        test_frame_cap(obj);
        test_air_mask(obj);
        test_clock_guard(obj);
        test_mass_scale(obj);
        std::printf("test_couple_sweeps: PASS\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_sweeps: exception: %s\n", e.what());
        return 1;
    }
}
