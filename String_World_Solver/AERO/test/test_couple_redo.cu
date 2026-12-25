// S3 Task 7 (S3 §4.6, §4.2 steps 1 and 5, §4.7; P10; CM §5.7, §9.2; the plan's Review Focus 1 and 5): the snapshot policy,
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// the wall check and the redo at h / 2, on the mock air and, once, on the real air.
// The patch of test_couple_sweeps: a 4 x 3 grid of vertices 2 cm apart in z = 0 (normal +z), 12 triangles, sigma_s = 0.2 kg/m^2
// (cloth_stvk, k_bend 0), contact off, linear_solver.rel_tol 1e-12, coupling.h0 = 0.5 ms; here with mu_mem 100 N/m, so that the
// shell's mu (mu_scale times the largest diagonal entry of M + h^2 K, a function of x^n and h) visibly changes with h, and an
// initial velocity of 20 m/s along x, in the sheet's plane: the ten walls (triangles 0-9, axis z) do not see it, the wall check
// does (|x^K - x^n|_inf over the interface set, the 11 vertices of the wall triangles). The mock air: test_couple_sweeps's dense
// added mass (seed 21; the air moves with the committed walls), a nonzero warm start J^0 at the first step, dx_band 2 mm (the
// mock's dx_band_by_step where a case says otherwise). A step of h0 moves the sheet 10 mm, 5 cells; the a-priori bound's step
// dx_band / (c_s |v|) = 50 us moves it 1 mm (c_s 2).
// (a) snapshot "always", n_redo 3: the first step (h = h0: the bound needs the previous step's dx_band) fails the wall check at
//     5, 2.5 and 1.25 cells and commits its fourth attempt at h0 / 8 (0.625 cells): the ledger's redo 3, flagged 0, h = h0 / 2^redo,
//     h_prev h0, wall_move_cells the committed attempt's; each attempt's J^0 is the previous attempt's times 1/2, bit for bit (at
//     the first step the air's own J^0 is over the first attempt's h); each attempt's mu is the shell's estimate at its h, equal bit
//     for bit to a fresh run's first solve at that h, and differs from the discarded attempt's; the probe, due at the first step,
//     runs in every attempt, and the committed added mass is the committed attempt's probe (the mock scales each probe call's
//     values differently); one snapshot and three discards; the next step's h is the bound, with J^0 = (h / h_prev) J_c and the
//     added mass carried from the committed probe;
// (b) n_redo 2: the third attempt (1.25 cells) is committed and flagged, redo 2, h = h0 / 4;
// (c) snapshot "never": the first step commits at h0 with flagged 1 and redo 0, and the air is never asked for a snapshot;
// (d) snapshot "when_needed", 10 steps, the air's CFL step holding some steps' h below the bound: the snapshot is taken exactly at
//     the steps where c_s h max |v^n| > dx_band / 2 (h the step's first attempt's, the max over the previous step's interface set,
//     dx_band the previous step's, 0 at the first step), recomputed on the host, and the count of the air's snapshot() calls is
//     the count of those steps; a step that fails the wall check without one (dx_band shrunk under it) is committed and flagged;
// (e) the air's flow-map ring (S2 §4.9): with an air section whose box scene has flowmap_stride 2 (the ring of 4 grids is full
//     after 3 steps) and the mock refusing a snapshot before 3 steps as the facade would, "always" asks for none before step 3,
//     so the failing steps 0 and 2 commit flagged (redo 0) without a snapshot() call; from step 3 every step has one, and the
//     failing step 4 redoes twice (its attempts' J^0 halving, the first (h / h_prev) J_c of step 3);
// (f) the refusal caught: without an air section (no wait) the same mock refuses steps 0-2's snapshots (std::logic_error, its
//     message the facade's); the run goes on, those steps without a snapshot (0 and 2 flagged), the later ones with (4 redone);
// (g) the run state a redo puts back (the probe schedule and the added-mass carry): the corner vertex 0 held until a release that
//     only the first attempt of a redone step reaches; probe_stride 2. That attempt sees the release and probes (the probe's
//     values doubled), the redos end before the release and do not probe, and the committed added mass is the one carried from
//     before the step, not the discarded probe's; the scheduled probe comes two steps after the last committed one, and the
//     release's probe when a step reaches it. And a probe left pending: a release inside a step without walls (the mock's
//     no_walls_at, as for a sheet whose triangles are all held) leaves its probe pending, and the next step, with walls, fails
//     the wall check: every attempt probes (the pending request put back for each redo), and the committed added mass is the
//     committed attempt's probe;
// (h) an exception inside a step (the mock's Robin solve throws): with a snapshot, step() rethrows with the shell and the air back
//     at t^n (no step open, one discard) and the driver's run state too, so the step is taken again, its probe included; without
//     one the air's step stays open, and the air refuses the next step's begin_step. After the shell's commit (the mock's commit
//     throws, with a snapshot) nothing is rolled back: the shell stays at t^n + h, the air's step is not discarded (no discard: it
//     would put the air back at t^n alone) and stays open, and the air refuses the next step's begin_step;
// (i) the real air (FacadeAir over S2's facade): the smoke scene app/config/aero/sheet_in_box.json (a 10 cm paper sheet in an open
//     1 m box of still air, dx_band = 1/256 m, flowmap_stride 5) with the sheet sliding at 5 m/s in its own plane, h0 1 ms and
//     c_s 0.5 (so that the a-priori bound lets a step of h0 move it 1.28 cells), snapshot "always": the first six steps, while
//     the facade's flow-map ring fills (flowmap_stride + 1 steps), have no snapshot (the driver does not ask) and are committed
//     flagged; steps 6 and 7 are snapshotted, fail the wall check, and are redone once at h / 2 (0.64 cells), the redo's J^0 half
//     the first attempt's bit for bit, value for value without relying on the facade's wall order (the facade's discard puts its
//     last committed impulse back, which its warm start reads), and the shell's mu re-estimated.
// (j) S7 D1-D5 (the plan's Task 16): (a)'s two steps with the device algebra and with the reference host algebra
//     (set_reference_algebra(true)): the same attempts (h, the wall check's measure and verdict, mu, J^0 bit for bit), the same
//     redos, and the committed attempt's sweeps bit for bit: the wall check's move, read with the last sweep's readback, decides
//     every redo before the shell's commit as the host's reduce did (P-R23).
// (k) S7 (the plan's Task 17, folded from Task 16's review, M-3): the deferred refusals and a discard that throws. RefusingAir is the
//     mock air with one wall of its walls() list changed (its own solves keep the mock's walls): a wall on a triangle outside the sheet,
//     and a wall of area 0 (m_f = 0). With the beta rule "sum" (beta = m_f + the probe's added mass, > 0 on the refused wall, so that
//     the mock's Robin solve takes the step to its end) the device algebra throws 83a5db6's message at the step's end, after the shell's
//     commit (the stepper at t^n + h, no ledger row: Task 16's ruling 7), and the reference algebra the same message at the build,
//     before anything committed (WallOps::build's, then wall_sheet_mass's). Task 5's re-review N2: a discard that throws after the
//     air's restore (as the facade throws its deferred words after its restore), in the exception's catch ((h)'s failing Robin solve,
//     with a snapshot) and in the redo loop ((a)'s first step): the original error, resp. the discard's, is rethrown and the driver's
//     run state is put back all the same, so that the step taken again probes again, and in the redo case equals a clean run's first
//     step bit for bit (its attempts' h, mu, J^0 and wall checks, the committed m_a and J_c).
#include <core/cuda_check.h>
#include <core/typedef.cuh>
#include <couple/aero_simulator.h>
#include <couple/facade_air.h>
#include <couple/mock_air.h>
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
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;
using Eigen::MatrixXd;
using Eigen::VectorXd;

constexpr int kNx = 4, kNy = 3, kWalls = 10, kIface = 11;
constexpr double kL = 0.02, kH0 = 5e-4, kSigma = 0.2, kG = -9.81, kV0 = 20.0, kDxb = 2e-3, kCs = 2.0;

std::string write_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "couple_redo_patch.obj";
    std::ofstream f(path);
    f << "# test_couple_redo: a 4 x 3 grid in z = 0, 2 cm apart, normal +z\n";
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

struct Patch {
    double mu_mem = 100.0;        // N/m
    double v0 = kV0;              // m/s along x
    double release_time = 0.0;    // > 0: vertex 0 held (at rest) until then
};

json scene_json(const std::string& obj, const json& coupling, const Patch& p = Patch{}) {
    json body = {{"name", "patch"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"},
                 {"initial_velocity", json::array({p.v0, 0.0, 0.0})}};
    if (p.release_time > 0.0) body["dirichlet"] = json::array({json{{"select", json::array({0})}, {"release_time", p.release_time}}});
    return {
        {"simulation", {{"dt", kH0}, {"gravity", json::array({0.0, 0.0, kG})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"linear_solver", {{"rel_tol", 1e-12}}},
        {"materials",
         {{"sheet", {{"model", "cloth_stvk"}, {"mu_mem", p.mu_mem}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({body})},
        {"coupling", coupling},
    };
}

cs::SceneDesc scene_desc(const json& j) { return cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR); }

// test_couple_sweeps's walls and added mass (generalized eigenvalues 0.5-2 against beta = m_f), the air moving with the committed
// walls, a warm start of about the impulse of a step at the first step, and dx_band 2 mm
couple::MockAirConfig air_config(std::uint64_t seed = 21) {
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
        lam(f) = 0.5 + 1.5 * u01(rng);
        bh(f) = std::sqrt(beta[size_t(f)]);
    }
    MatrixXd A = bh.asDiagonal() * Q * lam.asDiagonal() * Q.transpose() * bh.asDiagonal();
    A = 0.5 * (A + A.transpose());
    c.A.resize(size_t(kWalls) * size_t(kWalls));
    for (int r = 0; r < kWalls; ++r)
        for (int col = 0; col < kWalls; ++col) c.A[size_t(r) * kWalls + size_t(col)] = A(r, col);
    for (int f = 0; f < kWalls; ++f) c.J0.push_back(1e-7 * (2.0 * u01(rng) - 1.0));
    c.carry_s = true;
    c.dt_cfl = 1.0;
    c.dx_band = kDxb;
    return c;
}

std::unique_ptr<couple::MockAir> mock(couple::MockAirConfig c) { return std::make_unique<couple::MockAir>(std::move(c)); }

const couple::MockAir& mock_of(couple::AeroSimulator& sim) { return static_cast<const couple::MockAir&>(sim.air()); }

// the mock's probe before its per-call scale: the row sums of A clamped at 0
std::vector<double> probe_values(const couple::MockAirConfig& c) {
    std::vector<double> m(static_cast<size_t>(kWalls), 0.0);
    for (int f = 0; f < kWalls; ++f) {
        double s = 0.0;
        for (int g = 0; g < kWalls; ++g) s += c.A[size_t(f) * kWalls + size_t(g)];
        m[size_t(f)] = std::max(0.0, s);
    }
    return m;
}

double rel(double x, double ref) { return std::fabs(x - ref) / std::max(std::fabs(ref), 1e-300); }

// the committed added mass against scale x the probe's values (the carry's spread of a fold reproduces a value to rounding)
void assert_m_a(const couple::StepDetail& d, const std::vector<double>& probe, double scale) {
    for (int f = 0; f < kWalls; ++f) assert(d.has_m_a[size_t(f)] == 1 && rel(d.m_a[size_t(f)], scale * probe[size_t(f)]) <= 1e-14);
}

// max |v| over vertices [first, last) of the stepper's committed velocities
double v_max(const cs::Stepper& st, int first, int last) {
    Eigen::Matrix3Xd V;
    st.velocities(V);
    double m = 0.0;
    for (int i = first; i < last; ++i) m = std::max(m, V.col(i).norm());
    return m;
}

void print_attempts(const couple::AeroSimulator& sim) {
    std::printf("      attempt          h   cells failed probe                  mu       J0[0]\n");
    const auto& at = sim.last_attempts();
    for (size_t k = 0; k < at.size(); ++k)
        std::printf("      %7zu  %.3e  %6.3f %6d %5d  %.12e  %+.6e\n", k, at[k].h, at[k].wall_move_cells, int(at[k].wall_check_failed),
                    at[k].probe, at[k].mu, at[k].J0.empty() ? 0.0 : at[k].J0[0]);
}

// a fresh run's first attempt at h: the shell's mu of a first solve at x^0 and h
double fresh_mu(const std::string& obj, double h) {
    couple::AeroSimulator ref(scene_desc(scene_json(obj, json{{"h0", h}, {"snapshot", "never"}})), mock(air_config()));
    (void)ref.step();
    return ref.last_attempts().at(0).mu;
}

// (a)
void test_always(const std::string& obj) {
    couple::MockAirConfig c = air_config();
    c.probe_scale = {1.0, 1.5, 2.0, 2.5};   // the probe of each attempt differs: the committed added mass is the last's
    couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}})), mock(c));
    const couple::MockAir& mk = mock_of(sim);
    const couple::StepResult r = sim.step();
    const couple::LedgerRow row = sim.ledger().back();
    const auto& at = sim.last_attempts();
    std::printf("(a) snapshot always, n_redo 3: step 0 (h0 = %.1e s, dx_band %.0e m): redo %d, committed h %.4e s = h0 / %.0f, flagged %d\n",
                kH0, kDxb, r.redo, r.h, kH0 / r.h, int(r.flagged));
    print_attempts(sim);
    assert(r.snapshot && r.redo == 3 && !r.flagged && at.size() == 4);
    assert(row.step == 0 && row.redo == 3 && row.flagged == 0 && sim.ledger().rows().size() == 1);
    assert(r.h == kH0 / 8.0 && row.h == r.h && row.h_prev == kH0 && row.wall_move_cells == at.back().wall_move_cells);
    for (size_t k = 0; k < at.size(); ++k) {
        const double expect_h = std::ldexp(kH0, -int(k));
        const double expect_cells = std::ldexp(5.0, -int(k));   // 20 m/s x h / 2 mm
        assert(at[k].h == expect_h && rel(at[k].wall_move_cells, expect_cells) <= 1e-3 && at[k].wall_check_failed == (k < 3));
        assert(at[k].probe == 1);
    }
    // J^0: the air's own at the first attempt (h / h_prev = 1), then halved with h, bit for bit
    for (int f = 0; f < kWalls; ++f) assert(at[0].J0[size_t(f)] == c.J0[size_t(f)]);
    for (size_t k = 1; k < at.size(); ++k)
        for (int f = 0; f < kWalls; ++f) assert(at[k].J0[size_t(f)] == 0.5 * at[k - 1].J0[size_t(f)]);
    // mu: re-estimated by each attempt's first solve, as a fresh run's at that h, and different from the discarded attempt's
    for (size_t k = 0; k < at.size(); ++k) {
        const double ref = fresh_mu(obj, at[k].h);
        assert(at[k].mu == ref);
        if (k > 0) assert(at[k].mu != at[k - 1].mu);
    }
    std::printf("    J^0 of each attempt = 1/2 x the previous attempt's, bit for bit (the first = the air's J^0); mu of each attempt = a "
                "fresh run's first solve at its h, bit for bit (%.6e -> %.6e kg, x %.4f over the three halvings)\n", at[0].mu,
                at.back().mu, at.back().mu / at[0].mu);
    // the probe ran in every attempt; the committed added mass is the committed attempt's probe (scale 2.5)
    const std::vector<double> probe = probe_values(c);
    assert(mk.probes() == 4 && row.probe == 1);
    assert_m_a(sim.last_step(), probe, 2.5);
    assert(mk.snapshots() == 1 && mk.discards() == 3 && mk.snapshot_refusals() == 0 && mk.committed_steps() == 1);
    std::printf("    the probe in every attempt (4 calls), the committed m_a the last call's (x 2.5 the row sums of A); the air: 1 snapshot, "
                "3 discards\n");

    // the next step: h from the a-priori bound over the interface set, J^0 = (h / h_prev) J_c, the carried added mass
    const std::vector<double> Jc0 = sim.last_step().J_c;
    const double vmax = v_max(sim.stepper(), 0, kIface);
    const couple::StepResult r1 = sim.step();
    const couple::LedgerRow row1 = sim.ledger().back();
    const double h1 = kDxb / (kCs * vmax);
    assert(r1.snapshot && r1.redo == 0 && !r1.flagged && rel(r1.h, h1) <= 1e-12 && row1.h_prev == r.h && row1.probe == 0);
    for (int f = 0; f < kWalls; ++f) assert(sim.last_step().J0[size_t(f)] == Jc0[size_t(f)] * (r1.h / r.h));
    assert_m_a(sim.last_step(), probe, 2.5);
    assert(mk.snapshots() == 2 && mk.discards() == 3 && mk.probes() == 4);
    std::printf("    step 1: h = %.6e s = dx_band / (c_s max|v^n|) (%.6e), %.3f cells, J^0 = (h / h_prev) J_c(0) bit for bit, m_a carried "
                "(x 2.5)\n", r1.h, h1, row1.wall_move_cells);
}

// (b) and (c)
void test_cap_and_never(const std::string& obj) {
    {
        couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}, {"n_redo", 2}})), mock(air_config()));
        const couple::MockAir& mk = mock_of(sim);
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const auto& at = sim.last_attempts();
        std::printf("(b) n_redo 2: redo %d, committed h = h0 / %.0f, %.3f cells, flagged %d\n", r.redo, kH0 / r.h, row.wall_move_cells,
                    int(r.flagged));
        assert(r.snapshot && r.redo == 2 && r.flagged && row.redo == 2 && row.flagged == 1 && r.h == kH0 / 4.0 && at.size() == 3);
        assert(at.back().wall_check_failed && rel(row.wall_move_cells, 1.25) <= 1e-3 && mk.snapshots() == 1 && mk.discards() == 2);
    }
    {
        couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "never"}})), mock(air_config()));
        const couple::MockAir& mk = mock_of(sim);
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        std::printf("(c) snapshot never: redo %d, h = %.3e s = h0, %.3f cells, flagged %d; snapshot() calls %d\n", r.redo, r.h,
                    row.wall_move_cells, int(r.flagged), mk.snapshots() + mk.snapshot_refusals());
        assert(!r.snapshot && r.redo == 0 && r.flagged && row.redo == 0 && row.flagged == 1 && r.h == kH0);
        assert(rel(row.wall_move_cells, 5.0) <= 1e-3 && sim.last_attempts().size() == 1);
        assert(mk.snapshots() == 0 && mk.snapshot_refusals() == 0 && mk.discards() == 0);
    }
}

// (d)
void test_when_needed(const std::string& obj) {
    couple::MockAirConfig c = air_config();
    // the CFL step from the commit of step n bounds step n + 1: 20 us at steps 2, 4 and 5 (below the bound's 50 us, so
    // c_s h |v| = 0.8 mm < dx_band / 2), none elsewhere; dx_band 0.1 mm at step 5, which its 0.4 mm move fails without a snapshot
    c.dt_cfl_by_step = {1.0, 2e-5, 1.0, 2e-5, 2e-5, 1.0, 1.0, 1.0, 1.0, 1.0};
    c.dx_band_by_step = {kDxb, kDxb, kDxb, kDxb, kDxb, 1e-4};
    auto dx_band = [&](int n) { return size_t(n) < c.dx_band_by_step.size() ? c.dx_band_by_step[size_t(n)] : c.dx_band; };
    auto cfl = [&](int n) { return n == 0 ? c.dt_cfl : c.dt_cfl_by_step[size_t(n - 1)]; };
    couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "when_needed"}})), mock(c));
    const couple::MockAir& mk = mock_of(sim);
    std::printf("(d) snapshot when_needed, 10 steps:\n    step    h (first)    max|v^n|  c_s h |v|  dx_band/2  fires  snapshot  redo  flagged   cells\n");
    int fired = 0, flagged = 0;
    for (int n = 0; n < 10; ++n) {
        // the bound on the host: the previous step's interface set (every free vertex before the first step's walls), its dx_band
        const double vmax = v_max(sim.stepper(), 0, n == 0 ? kNx * kNy : kIface);
        const double dxb_prev = n == 0 ? 0.0 : dx_band(n - 1);
        const int snaps_before = mk.snapshots();
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const double h = sim.last_attempts().at(0).h;
        double h_host = std::min(kH0, cfl(n));
        if (dxb_prev > 0.0) h_host = std::min(h_host, dxb_prev / (kCs * vmax));
        assert(rel(h, h_host) <= 1e-12);
        const bool fires = kCs * h * vmax > 0.5 * dxb_prev;
        const bool took = mk.snapshots() - snaps_before == 1;
        std::printf("    %4d  %.4e  %.6e  %.3e  %.3e  %5d  %8d  %4d  %7d  %6.3f\n", n, h, vmax, kCs * h * vmax, 0.5 * dxb_prev, int(fires),
                    int(took), r.redo, int(r.flagged), row.wall_move_cells);
        assert(took == fires && r.snapshot == fires && mk.snapshots() - snaps_before <= 1);
        fired += fires ? 1 : 0;
        flagged += r.flagged ? 1 : 0;
        if (n == 0) assert(r.redo == 3 && !r.flagged);              // a moving sheet's first step: the bound fires (dx_band 0)
        if (n == 5) assert(!fires && r.redo == 0 && r.flagged);     // the failure without a snapshot is committed and flagged
        if (n != 0 && n != 5) assert(r.redo == 0 && !r.flagged);
    }
    std::printf("    the bound fired at %d of 10 steps; the air's snapshot() was called %d times; %d step flagged\n", fired, mk.snapshots(),
                flagged);
    assert(fired == 7 && mk.snapshots() == fired && mk.snapshot_refusals() == 0 && flagged == 1);
}

// (e) and (f): steps 0 and 2 fail the wall check before the ring is full, step 4 after it
couple::MockAirConfig ring_config() {
    couple::MockAirConfig c = air_config();
    c.snapshot_after = 3;
    c.dx_band_by_step = {kDxb, kDxb, 4e-4, kDxb, 4e-4, kDxb};
    return c;
}

void run_ring_case(couple::AeroSimulator& sim, const char* label, bool driver_waits) {
    const couple::MockAir& mk = mock_of(sim);
    std::printf("%s\n    step  snapshot() calls  refused  snapshot  redo  flagged          h   cells\n", label);
    std::vector<double> Jc_prev;
    double h_prev = 0.0;
    for (int n = 0; n < 6; ++n) {
        const int calls_before = mk.snapshots() + mk.snapshot_refusals(), refused_before = mk.snapshot_refusals();
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const int calls = mk.snapshots() + mk.snapshot_refusals() - calls_before, refused = mk.snapshot_refusals() - refused_before;
        std::printf("    %4d  %16d  %7d  %8d  %4d  %7d  %.3e  %6.3f\n", n, calls, refused, int(r.snapshot), r.redo, int(r.flagged), r.h,
                    row.wall_move_cells);
        assert(r.snapshot == (n >= 3) && calls == (driver_waits ? (n >= 3 ? 1 : 0) : 1) && refused == (driver_waits || n >= 3 ? 0 : 1));
        assert(r.flagged == (n == 0 || n == 2) && row.flagged == int(r.flagged) && r.redo == (n == 4 ? 2 : 0) && row.redo == r.redo);
        if (n == 4) {   // the redo's J^0: (h / h_prev) J_c of step 3 at the first attempt, then halved with h
            const auto& at = sim.last_attempts();
            assert(at.size() == 3);
            for (int f = 0; f < kWalls; ++f) {
                assert(at[0].J0[size_t(f)] == Jc_prev[size_t(f)] * (at[0].h / h_prev));
                assert(at[1].J0[size_t(f)] == 0.5 * at[0].J0[size_t(f)] && at[2].J0[size_t(f)] == 0.5 * at[1].J0[size_t(f)]);
            }
        }
        Jc_prev = sim.last_step().J_c;
        h_prev = r.h;
    }
    assert(mk.snapshots() == 3 && mk.discards() == 2 && mk.snapshot_refusals() == (driver_waits ? 0 : 3));
}

void test_ring(const std::string& obj) {
    json j = scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}});
    j["air"] = {{"scene", {{"test", "box"}, {"flowmap_stride", 2}}}};   // read by the driver only (the mock ignores it)
    couple::AeroSimulator sim(scene_desc(j), mock(ring_config()));
    run_ring_case(sim, "(e) an air section with flowmap_stride 2 (the ring full after 3 steps), the mock refusing before 3 steps, "
                       "snapshot always:", true);
    // the mock's refusal, as the facade words it
    couple::MockAir early(ring_config());
    bool threw = false;
    try {
        early.snapshot();
    } catch (const std::logic_error& e) {
        threw = std::string(e.what()).find("flow-map ring holds 1 of its 4 grids") != std::string::npos;
        std::printf("    the mock's refusal at step 0: %s\n", e.what());
    }
    assert(threw && early.snapshots() == 0 && early.snapshot_refusals() == 1);
}

void test_refusal_caught(const std::string& obj) {
    couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}})), mock(ring_config()));
    run_ring_case(sim, "(f) no air section (the driver does not wait), the same mock: its refusals caught, snapshot always:", false);
}

// (g)
void test_release_in_redo(const std::string& obj) {
    couple::MockAirConfig c = air_config();
    c.dx_band_by_step = {2e-2};                  // step 0 at h0 moves 0.5 of its 20 mm cells; step 1 at h0 moves 5 cells of 2 mm
    c.probe_scale = {1.0, 2.0, 3.0, 4.0, 5.0};   // the probe calls' values: each call scaled differently
    Patch p;
    p.mu_mem = 1e-9;          // the held corner stays put while the rest moves: no stiffness to drag it
    p.release_time = 8e-4;    // after step 1's first attempt (t_end 1e-3), before its redos' (7.5e-4, 6.25e-4, 5.625e-4)
    couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}, {"probe_stride", 2}}, p)), mock(c));
    const couple::MockAir& mk = mock_of(sim);
    const std::vector<double> probe = probe_values(c);
    const int expect_probe[7] = {1, 0, 1, 0, 1, 0, 1};
    const double expect_scale[7] = {1.0, 1.0, 3.0, 3.0, 4.0, 4.0, 5.0};
    std::printf("(g) vertex 0 held until %.1e s, probe_stride 2, snapshot always:\n    step          t      t + h  redo  probe  m_a / "
                "probe  held  n_interface  attempts' probes\n", p.release_time);
    for (int n = 0; n < 7; ++n) {
        const double t = sim.stepper().time();
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const auto& at = sim.last_attempts();
        const bool held = mk.last_known()[0] != 0;
        std::string probes;
        for (const auto& a : at) probes += std::to_string(a.probe);
        std::printf("    %4d  %.4e  %.4e  %4d  %5d  %11.2f  %4d  %11d  %s\n", n, t, t + r.h, r.redo, row.probe,
                    sim.last_step().m_a[0] / probe[0], int(held), row.n_interface, probes.c_str());
        assert(row.probe == expect_probe[n] && !r.flagged);
        assert_m_a(sim.last_step(), probe, expect_scale[n]);
        assert(held == (n < 6) && row.n_interface == (n < 6 ? kIface - 1 : kIface));
        if (n == 1) {   // the first attempt reached the release and probed (x 2); the redos did not
            assert(r.redo == 3 && at.size() == 4 && at[0].probe == 1 && at[1].probe == 0 && at[2].probe == 0 && at[3].probe == 0);
        } else {
            assert(r.redo == 0);
        }
    }
    assert(mk.probes() == 5);
    std::printf("    step 1's discarded attempt probed (x 2) at the release; its committed attempt carries the added mass of step 0's probe "
                "(x 1), and the scheduled probe follows at step 2, two steps after step 0's\n");
}

// (g), the pending probe
void test_pending_probe(const std::string& obj) {
    couple::MockAirConfig c = air_config();
    c.dx_band_by_step = {2e-2, 2e-2, 2e-2};      // steps 0-2 at h0 move 0.5 of their 20 mm cells; step 3 moves 5 cells of 2 mm
    c.no_walls_at = {2};
    c.probe_scale = {1.0, 2.0, 3.0, 4.0, 5.0};
    Patch p;
    p.mu_mem = 1e-9;
    p.release_time = 1.2e-3;   // inside step 2 (1 ms to 1.5 ms), which has no walls
    couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}, {"probe_stride", 100}}, p)), mock(c));
    const couple::MockAir& mk = mock_of(sim);
    const std::vector<double> probe = probe_values(c);
    std::printf("(g) a probe left pending: vertex 0 held until %.1e s, released inside step 2, which has no walls; probe_stride 100:\n"
                "    step          t      t + h  walls  held  redo  probe  m_a / probe  attempts' probes\n", p.release_time);
    for (int n = 0; n < 4; ++n) {
        const double t = sim.stepper().time();
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const auto& at = sim.last_attempts();
        std::string probes;
        for (const auto& a : at) probes += std::to_string(a.probe);
        const double ratio = row.n_walls > 0 ? sim.last_step().m_a[0] / probe[0] : 0.0;
        std::printf("    %4d  %.4e  %.4e  %5d  %4d  %4d  %5d  %11.2f  %s\n", n, t, t + r.h, row.n_walls, int(mk.last_known()[0] != 0),
                    r.redo, row.probe, ratio, probes.c_str());
        assert(!r.flagged && (mk.last_known()[0] != 0) == (n < 2));
        if (n == 0) {
            assert(row.probe == 1 && r.redo == 0 && row.n_walls == kWalls);
            assert_m_a(sim.last_step(), probe, 1.0);
        } else if (n == 1) {
            assert(row.probe == 0 && r.redo == 0);
            assert_m_a(sim.last_step(), probe, 1.0);
        } else if (n == 2) {   // released, but no walls to probe: the request stays pending
            assert(row.n_walls == 0 && row.probe == 0 && r.redo == 0);
        } else {               // the pending probe in every attempt; the committed one's values (x 5, the fifth call)
            assert(r.redo == 3 && row.probe == 1 && probes == "1111");
            assert_m_a(sim.last_step(), probe, 5.0);
        }
    }
    assert(mk.probes() == 5);
}

// (h)
void test_exception(const std::string& obj) {
    Patch rest;
    rest.v0 = 0.0;
    couple::MockAirConfig c = air_config();
    c.fail_robin_solve = 1;   // the second Robin solve of the run: sweep 1 of step 0
    {
        couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}}, rest)), mock(c));
        const couple::MockAir& mk = mock_of(sim);
        bool threw = false;
        try {
            (void)sim.step();
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("injected") != std::string::npos;
            std::printf("(h) with a snapshot: step 0 threw (%s);", e.what());
        }
        assert(threw && !sim.stepper().step_open() && sim.ledger().empty() && sim.stepper().time() == 0.0);
        assert(mk.discards() == 1 && mk.probes() == 1 && mk.committed_steps() == 0);
        const couple::StepResult r = sim.step();   // the same step again: the probe re-runs, as it was due before the failure
        assert(sim.ledger().rows().size() == 1 && sim.ledger().back().step == 0 && sim.ledger().back().probe == 1 && mk.probes() == 2);
        assert(r.sweeps >= 1 && !r.capped && sim.stepper().time() == r.h && mk.committed_steps() == 1);
        std::printf(" the shell and the air back at t^n (1 discard), the step taken again: %d sweeps, the probe re-run\n", r.sweeps);
    }
    {
        couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "never"}}, rest)), mock(c));
        bool threw = false;
        try {
            (void)sim.step();
        } catch (const std::runtime_error&) {
            threw = true;
        }
        assert(threw && !sim.stepper().step_open());
        threw = false;
        try {
            (void)sim.step();
        } catch (const std::logic_error& e) {
            threw = std::string(e.what()).find("a step is open") != std::string::npos;
            std::printf("(h) without a snapshot: the air's step stays open, and the next step is refused: %s\n", e.what());
        }
        assert(threw && sim.ledger().empty());
    }
    {
        // after the shell's commit: the air's commit throws (the mock's first commit call, step 0's), with a snapshot taken
        couple::MockAirConfig cc = air_config();
        cc.fail_commit = 0;
        couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}}, rest)), mock(cc));
        const couple::MockAir& mk = mock_of(sim);
        bool threw = false;
        try {
            (void)sim.step();
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("injected") != std::string::npos;
        }
        const double t = sim.stepper().time();
        assert(threw && !sim.stepper().step_open() && t == kH0 && sim.ledger().empty());   // the shell has committed step 0
        assert(mk.snapshots() == 1 && mk.discards() == 0 && mk.committed_steps() == 0);    // the air's step not taken back alone
        bool refused = false;
        try {
            (void)sim.step();
        } catch (const std::logic_error& e) {
            refused = std::string(e.what()).find("a step is open") != std::string::npos;
            std::printf("(h) after the shell's commit (the air's commit threw): the shell at t = %.3e s, the air's step not discarded "
                        "(%d discards) and still open; the next step is refused: %s\n", t, mk.discards(), e.what());
        }
        assert(refused && mk.discards() == 0 && sim.ledger().empty());
    }
}

// (k) (the plan's Task 17, Task 16's review M-3): the mock air with one wall of walls() changed, and a discard that throws after its
// restore; every other call is the mock's
class RefusingAir final : public couple::AirModel {
public:
    enum class Bad { None, OutsideSheet, ZeroArea };
    RefusingAir(couple::MockAirConfig c, Bad bad, int wall, int throw_discard_call = -1)
        : inner_(std::move(c)), bad_(bad), wall_(wall), throw_discard_call_(throw_discard_call) {}
    void set_sheet(const couple::SheetMesh& mesh) override {
        n_tri_ = mesh.n_triangles;
        inner_.set_sheet(mesh);
    }
    double initial_dt_cfl() const override { return inner_.initial_dt_cfl(); }
    using AirModel::begin_step;
    couple::StepInfo begin_step(double t, double h, const couple::SheetState& at_tn, double h_band) override {
        begin_step_hook();   // this model's default record_solves (its default robin_solve_device's SolveInfos)
        return inner_.begin_step(t, h, at_tn, h_band);
    }
    couple::WallList walls() const override {
        couple::WallList w = inner_.walls();
        if (bad_ == Bad::None || w.n <= wall_) return w;
        changed_.assign(w.host_walls, w.host_walls + w.n);
        if (bad_ == Bad::OutsideSheet) changed_[size_t(wall_)].triangle = n_tri_;   // one past the sheet's last triangle
        else changed_[size_t(wall_)].area = 0.0;                                     // m_f = 0
        w.host_walls = changed_.data();
        return w;
    }
    int components(couple::Component* out, int max) const override { return inner_.components(out, max); }
    void robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, couple::SolveInfo* info) override {
        inner_.robin_solve(sigma_tilde, beta, J_out, nu_out, info);
    }
    void probe(double* m_a_out) override { inner_.probe(m_a_out); }
    void warm_start_J(double* J0_out) const override { inner_.warm_start_J(J0_out); }
    int flowmap_phase() const override { return inner_.flowmap_phase(); }
    couple::CommitInfo commit(const double* w_c, double* J_c_out) override { return inner_.commit(w_c, J_c_out); }
    void snapshot() override { inner_.snapshot(); }
    void restore() override { inner_.restore(); }
    void discard() override {   // the restore first, then the injected failure
        inner_.discard();
        if (discard_calls_++ == throw_discard_call_)
            throw std::runtime_error("RefusingAir::discard: the injected failure after the restore");
    }
    void dump(const char* path) const override { inner_.dump(path); }
    void ledger_row(const char* csv_path) const override { inner_.ledger_row(csv_path); }
    double max_boundary_speed() const override { return inner_.max_boundary_speed(); }
    double floor_z() const override { return inner_.floor_z(); }
    double dx_band() const override { return inner_.dx_band(); }
    double driver_cfl() const override { return inner_.driver_cfl(); }
    const couple::MockAir& inner() const { return inner_; }

private:
    couple::MockAir inner_;
    Bad bad_;
    int wall_;
    int throw_discard_call_;
    int discard_calls_ = 0;
    int n_tri_ = 0;
    mutable std::vector<couple::Wall> changed_;
};

void test_deferred_refusals(const std::string& obj) {
    Patch rest;
    rest.v0 = 0.0;
    couple::MockAirConfig diag = air_config();   // the scalar model on A's diagonal: the probe's added mass b_air > 0 on every wall
    for (int f = 0; f < kWalls; ++f) diag.b_air.push_back(diag.A[size_t(f) * kWalls + size_t(f)]);
    diag.A.clear();
    const json sum_rule = json{{"h0", kH0}, {"beta", {{"rule", "sum"}}}};
    for (const RefusingAir::Bad bad : {RefusingAir::Bad::OutsideSheet, RefusingAir::Bad::ZeroArea}) {
        std::string what[2];
        double t_after[2] = {-1.0, -1.0};
        for (int reference = 0; reference < 2; ++reference) {
            couple::AeroSimulator sim(scene_desc(scene_json(obj, sum_rule, rest)), std::make_unique<RefusingAir>(diag, bad, 3));
            if (reference) sim.set_reference_algebra(true);
            try {
                (void)sim.step();
            } catch (const std::invalid_argument& e) {
                what[reference] = e.what();
            }
            t_after[reference] = sim.stepper().time();
            assert(!what[reference].empty() && !sim.stepper().step_open() && sim.ledger().empty());
        }
        const bool outside = bad == RefusingAir::Bad::OutsideSheet;
        assert(what[0] == what[1]);
        assert(what[0].find(outside ? "WallOps::build: wall 3 crosses triangle 12, not one of the sheet's 12" : "wall_sheet_mass: wall 3 has m_f = 0") == 0);
        assert(t_after[0] == kH0 && t_after[1] == 0.0);
        std::printf("(k) %s: the device algebra throws at the step's end, after the shell's commit (t = %.1e s), the reference algebra at "
                    "its build (t = 0), the same message: \"%s\"\n", outside ? "a wall outside the sheet" : "a wall of m_f 0", t_after[0],
                    what[0].c_str());
    }
    {   // N2 in the exception's catch: the mock's Robin solve throws at sweep 1 of step 0, with a snapshot ((h)'s first case)
        couple::MockAirConfig c = air_config();
        c.fail_robin_solve = 1;
        couple::AeroSimulator sim(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}}, rest)),
                                  std::make_unique<RefusingAir>(c, RefusingAir::Bad::None, 0, 0));
        const couple::MockAir& mk = static_cast<const RefusingAir&>(sim.air()).inner();
        bool threw = false;
        try {
            (void)sim.step();
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("MockAir::robin_solve: the injected failure") != std::string::npos;   // the original error
        }
        assert(threw && !sim.stepper().step_open() && sim.stepper().time() == 0.0 && sim.ledger().empty());
        assert(mk.discards() == 1 && mk.probes() == 1 && mk.committed_steps() == 0);
        (void)sim.step();   // the run state put back although the discard threw: the probe, due before the failure, runs again
        assert(sim.ledger().rows().size() == 1 && sim.ledger().back().probe == 1 && mk.probes() == 2 && mk.committed_steps() == 1);
        std::printf("(k) a discard that throws after its restore, in the exception's catch: the Robin solve's error rethrown, the run state "
                    "put back (the step taken again probes again: %d probe calls)\n", mk.probes());
    }
    {   // N2 in the redo loop: (a)'s first step fails its wall check, and the redo's discard throws
        const couple::MockAirConfig c = air_config();
        const json always = json{{"h0", kH0}, {"snapshot", "always"}};
        couple::AeroSimulator sim(scene_desc(scene_json(obj, always)), std::make_unique<RefusingAir>(c, RefusingAir::Bad::None, 0, 0));
        couple::AeroSimulator clean(scene_desc(scene_json(obj, always)), mock(c));
        const couple::MockAir& mk = static_cast<const RefusingAir&>(sim.air()).inner();
        bool threw = false;
        try {
            (void)sim.step();
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("RefusingAir::discard: the injected failure") != std::string::npos;
        }
        assert(threw && !sim.stepper().step_open() && sim.stepper().time() == 0.0 && sim.ledger().empty());
        assert(mk.discards() == 1 && mk.probes() == 1);
        const couple::StepResult a = sim.step(), b = clean.step();
        const auto &ta = sim.last_attempts(), &tb = clean.last_attempts();
        assert(a.redo == 3 && b.redo == 3 && a.h == b.h && ta.size() == 4 && tb.size() == 4 && mk.probes() == 5);
        for (size_t k = 0; k < ta.size(); ++k)
            assert(ta[k].probe == 1 && ta[k].h == tb[k].h && ta[k].mu == tb[k].mu && ta[k].J0 == tb[k].J0 &&
                   ta[k].wall_move_cells == tb[k].wall_move_cells && ta[k].wall_check_failed == tb[k].wall_check_failed);
        assert(sim.last_step().m_a == clean.last_step().m_a && sim.last_step().J_c == clean.last_step().J_c);
        std::printf("(k) a discard that throws after its restore, in the redo loop: its error rethrown, the run state put back (the step "
                    "taken again: %zu attempts, each probing, bit for bit a clean run's)\n", ta.size());
    }
}

// (j) (the plan's Task 16)
void test_device_algebra_redo(const std::string& obj) {
    auto same_bits = [](double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; };
    auto same_values = [](const std::vector<double>& a, const std::vector<double>& b) {
        return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), sizeof(double) * a.size()) == 0);
    };
    couple::MockAirConfig c = air_config();
    c.probe_scale = {1.0, 1.5, 2.0, 2.5};
    couple::AeroSimulator dev(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}})), mock(c));
    couple::AeroSimulator ref(scene_desc(scene_json(obj, json{{"h0", kH0}, {"snapshot", "always"}})), mock(c));
    ref.set_reference_algebra(true);
    dev.set_record_sweeps(true), ref.set_record_sweeps(true);
    for (int step = 0; step < 2; ++step) {
        const couple::StepResult a = dev.step(), b = ref.step();
        assert(a.redo == b.redo && a.flagged == b.flagged && a.sweeps == b.sweeps && same_bits(a.h, b.h));
        const auto &ta = dev.last_attempts(), &tb = ref.last_attempts();
        assert(ta.size() == tb.size());
        for (size_t k = 0; k < ta.size(); ++k)
            assert(same_bits(ta[k].h, tb[k].h) && same_bits(ta[k].wall_move_cells, tb[k].wall_move_cells) &&
                   ta[k].wall_check_failed == tb[k].wall_check_failed && same_bits(ta[k].mu, tb[k].mu) && same_values(ta[k].J0, tb[k].J0));
        const auto &sa = dev.last_sweeps(), &sb = ref.last_sweeps();
        assert(sa.size() == sb.size());
        for (size_t s = 0; s < sa.size(); ++s)
            assert(same_bits(sa[s].r_p, sb[s].r_p) && same_bits(sa[s].r_d, sb[s].r_d) && same_bits(sa[s].dv, sb[s].dv) &&
                   same_values(sa[s].J, sb[s].J) && same_values(sa[s].nu, sb[s].nu) && same_values(sa[s].Nv, sb[s].Nv));
        assert(same_values(dev.last_step().m_a, ref.last_step().m_a) && same_values(dev.last_step().J_c, ref.last_step().J_c));
        std::printf("(j) step %d: %zu attempts (redo %d), the device algebra's attempts and sweeps bit for bit the reference's\n", step,
                    ta.size(), a.redo);
    }
}

// (i)
void test_real_air() {
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "aero/sheet_in_box.json");
    assert(desc.coupling && desc.air && json::parse(desc.air->json_text).at("scene").at("flowmap_stride") == 5);
    desc.coupling->snapshot = "always";
    desc.coupling->h0 = 1e-3;
    desc.coupling->c_s = 0.5;
    desc.bodies.at(0).initial_velocity = cs::Vec3(5.0, 0.0, 0.0);   // in the sheet's plane (z = 0.5 m, normal +z)
    couple::AeroSimulator sim(desc, std::make_unique<couple::FacadeAir>(desc.air->json_text));
    std::vector<std::string> lines;   // printed after the run: the air's own output is interleaved with the steps
    for (int n = 0; n < 8; ++n) {
        const couple::StepResult r = sim.step();
        const couple::LedgerRow& row = sim.ledger().back();
        const auto& at = sim.last_attempts();
        double ratio_min = 0.0, ratio_max = 0.0, J0_max = 0.0;
        if (at.size() == 2) {
            ratio_min = std::numeric_limits<double>::infinity();
            for (size_t f = 0; f < at[0].J0.size(); ++f)
                if (at[0].J0[f] != 0.0) {
                    ratio_min = std::min(ratio_min, at[1].J0[f] / at[0].J0[f]);
                    ratio_max = std::max(ratio_max, at[1].J0[f] / at[0].J0[f]);
                    J0_max = std::max(J0_max, std::fabs(at[0].J0[f]));
                }
        }
        const couple::AttemptRecord& last = at.back();
        char line[256];
        std::snprintf(line, sizeof line, "    %4d  %8d  %4d  %7d  %.3e  %.3e  %6.3f  %6.3f  %5d  %.6f  %.6f  %.6e  %.6e", n, int(r.snapshot),
                      r.redo, int(r.flagged), at[0].h, last.h, at[0].wall_move_cells, last.wall_move_cells, row.n_walls, ratio_min,
                      ratio_max, at[0].mu, last.mu);
        lines.push_back(line);
        assert(at[0].h == 1e-3);   // h0: the bound's dx_band / (c_s |v|) = (1/256) / (0.5 x 5) = 1.56 ms is above it
        assert(rel(at[0].wall_move_cells, 1.28) <= 2e-2 && at[0].wall_check_failed);
        if (n < 6) {   // the ring is filling: no snapshot asked for, the step committed and flagged
            assert(!r.snapshot && r.redo == 0 && r.flagged && row.flagged == 1 && at.size() == 1 && r.h == at[0].h);
        } else {       // snapshotted, redone once at h / 2, committed
            assert(r.snapshot && r.redo == 1 && !r.flagged && row.redo == 1 && at.size() == 2 && r.h == 0.5 * at[0].h);
            assert(!at[1].wall_check_failed && rel(at[1].wall_move_cells, 0.64) <= 2e-2);
            assert(at[1].J0.size() == at[0].J0.size() && int(at[1].J0.size()) == row.n_walls && J0_max > 0.0);
            // the redo's walls are the first attempt's (the same x^n; the printout's ratios show them in the same order here), and
            // its J^0 is the first attempt's halved, value for value: compared without relying on the facade's order
            std::vector<double> first = at[0].J0, again = at[1].J0;
            std::sort(first.begin(), first.end());
            std::sort(again.begin(), again.end());
            for (size_t f = 0; f < first.size(); ++f) assert(again[f] == 0.5 * first[f]);
            assert(at[1].mu != at[0].mu);
        }
    }
    std::printf("(i) the real air: sheet_in_box sliding at 5 m/s in its plane, h0 1 ms, c_s 0.5, snapshot always (first attempt, "
                "committed attempt):\n    step  snapshot  redo  flagged   h first   h commit  cells    cells  walls  J0 redo/first min, max"
                "       mu first      mu commit\n");
    for (const std::string& l : lines) std::printf("%s\n", l.c_str());
}

}  // namespace

int main() {
    try {
        static_assert(sizeof(cs::real) == sizeof(double), "the bit-for-bit checks are for the double build");
        const std::string obj = write_obj();
        test_always(obj);
        test_cap_and_never(obj);
        test_when_needed(obj);
        test_ring(obj);
        test_refusal_caught(obj);
        test_release_in_redo(obj);
        test_pending_probe(obj);
        test_exception(obj);
        test_device_algebra_redo(obj);
        test_deferred_refusals(obj);
        test_real_air();
        std::printf("test_couple_redo: PASS\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_redo: exception: %s\n", e.what());
        return 1;
    }
}
