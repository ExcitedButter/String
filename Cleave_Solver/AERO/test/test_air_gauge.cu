// The flow-map gauge: the step's pressure impulse (CM section 7.7; S2 section 4.3 v0.4, P16; src/air/robin.h, The gauge)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// Cirrus's projection removes the flow map's gauge accumulated over the flow-map cycle, so the solve reads J_x, the gauge's jump; the
// solver returns the step's pressure impulse J = J_x - J_prev,mat - K per wall (the previous commit's x traced back to the wall's
// cells, the kinetic term h rho tau A [|u*|^2 / 2]), keeps P = (x - xp) - h k per cell in channel 5 for the warm start, and exposes
// the flow-map phase (AirSolver::flowmap_phase, the ledger's phase) and the last commit's J (AirSolver::last_commit_J).
// (a) V2's impulsive plate, app/config/air/v2_plate_impulsive.json as committed (its mesh path made absolute, its output below
//     output/test/air_gauge): the 10 x 10 cm plate normal to z at fine_level 6 (2704 walls), the air at rest, the plate at
//     v0 = 0.2 m/s along +z from t = 0. Six steps, begin_prescribed, warm_start_J and commit(w_c = tau N v) as step_prescribed
//     commits: the first the Driver's (t = h = 5 ms), the next five of min(1 ms, the CFL step size), so that the plate keeps its
//     face layer through step 6 (it reaches the next row of cell centres, z = 257.5 / 512 m, at t = 14.65 ms; the Driver's steps
//     change layers at step 6, where no wall of step 5 is a wall of step 6). Asserted:
//     - step 1 (phase 0, from rest: J_prev,mat = 0 and K = 0 on every wall, exactly) commits Task 13's sum_f J_f n_f . e_z =
//       -1.140144968e-4 kg m/s to 1e-9 relative, J_c = J_x bit for bit;
//     - steps 2 to 4 (phases 1 to 3, the plate at constant velocity) commit |sum_f J_f n_f . e_z| <= 2 % of |J_1| (their J_x, the
//       cycle's cumulative gauge, repeats J_1: measurements section 2.2);
//     - the ledger's phase 0, 1, 2, 3, 4, 0 at steps 1 to 6, flowmap_phase() the step's between begin_step and the commit and the
//       next step's after it, last_commit_J() the commit's J_c bit for bit;
//     - warm_start_J at step 2 equals step 1's J_c on the same walls (the walls of the two steps, matched by their owner's level,
//       global index and axis, are the same) to 1e-6 of max |J_c|, and at step 6 (phase 0, a new cycle) step 5's J_c to 1e-6 of
//       max |J_c of step 5| (the previous step's pressure impulse, not the cycle's cumulative gauge, which was J_1 again);
//     - at step 3 a robin_solve (sigma~ = N v, beta = sigma_s A |tau|) before the commit: converged, J and nu finite, nu = sigma~ +
//       J / beta to 1e-12 (the solver checks the solve's own nu against it to round-off and throws otherwise);
//     - a layer change at a phase above 0: the first two steps of app/config/air/v2_plate_impulsive_l5.json (fine_level 5, the
//       Driver's steps, t = h = 5 ms, then t = 10 ms with h = min(2.5 ms, the CFL step size)). The plate passes the row of cell
//       centres z = 128.5 / 256 m at t = 9.77 ms, so step 2 (phase 1) builds its walls one face layer above step 1's (no wall in
//       common) and the cells between the two layers changed sides; each cell's trace is one-sided relative to the current walls, so a
//       flipped cell takes its new side's x. |J_2| <= 0.10 m_a v0 (m_a = 0.579 rho (pi/4) c^3, the square plate's): Task 13's increment
//       of the gauge there was 6.4 %, the trace one-sided relative to the previous grid's walls alone committed 104 %.
// (b) the kinetic term on a lifting plate: V3's geometry (S2 section 7 test 12; Task 14's v3_plate_aoa10.json) at fine_level 5 for
//     0.3 s, a short coarse run: the 20 x 20 cm plate (asset/air/plate_20x20_x.obj's 1 cm quads with the coordinates cycled to normal z,
//     then turned by alpha = 10 degrees about y, leading edge up: normal (sin alpha, 0, cos alpha)) centred at (0.5, 0.5, 0.5) m in the
//     2 x 1 x 1 m box, x- neumann with inflow_velocity [6, 0, 0] (U = 6 m/s, the initial velocity everywhere), the other five sides
//     open, rho 1.2, band_cells 2, an interface sheet (sigma_s 0.08) held static, no particles (every face velocity from the flow
//     map: two runs give the same bits), step_prescribed at the CFL step size (1237 steps). Per step the impulses along e_z, sum_f
//     (.)_f n_f . e_z, of the step's J, of the gauge's step increment J + K = J_x - J_prev,mat (J_x itself at phase 0: the pressure
//     impulse with the kinetic term left in, CM section 7.7 item 2), of K and of the readout J_x (the cycle's cumulative gauge), and
//     C_L = impulse / h / (rho U^2 c^2 / 2), c = 0.2 m; over the last 0.1 s (t >= 0.2 s, a periodic state of the flow-map cycle) a C_L
//     is the window's impulse over its time. Asserted:
//     - C_L(J) in [0.15, 0.55] (Polhamus 0.34, S2 section 7 test 12, with the inviscid coarse grid's error);
//     - the kinetic term lowers the lift, C_L(K) > 0 (the upper side is the faster), and is the committed flow's kinetic jump at the
//       walls' cells (|u^{n+1}|^2 / 2 at c- and c+ from the leaf cells' faces, over the last 10 ms) within a factor 2;
//     - each flow-map cycle of the window (phases 0 to 4 in a row) closes: its steps' J sum to its phase-4 readout J_x less its K within
//       5 % (the material increments telescope: J_prev,mat at phase k is the previous commit's jump carried along the sheet; with
//       Cirrus's InterpolateCellValue in the trace, whose node values mix the two sides' x at the walls' cells, the gap was 40 %).
//     Reported, not asserted: the plan's C_L(J) / C_L(J + K) in [0.35, 0.7] (Bernoulli, [p] = -rho [|u|^2 / 2] in the irrotational flow
//     outside the sheet, would make the gauge's increment twice the pressure's). The walls' cells lie in a slow layer of a few cells
//     along the staircase (u about 1 m/s at c- and c+, 6 m/s outside it), where |u|^2 / 2 is small: K is about a tenth of J and the
//     ratio about 0.9 (doc/aero-s2-measurements.md section 2.2). Also reported: the ratio at the phase-0 steps with the readout J_x,
//     C_L(J) per flow-map phase, the faces replaced, and the gauge passes' cost. The run writes lift.csv (per step) and the last
//     step's AIRDUMP2 (final.airdump) below output/test/air_gauge/b.
// The summary line gives (a)'s J per step and the warm-start agreements, (b)'s C_L, ratios and closure, and the gauge's cost per step at
// the walls and for the cells. "test_air_gauge a" or "b" runs one part (about 2 s and 100 s).
#include "Common.h"   // json
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"   // ReadObj
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_gauge";
static const fs::path kV2Scene = fs::path(CS_TEST_CONFIG_DIR) / "air" / "v2_plate_impulsive.json";
static const fs::path kV2L5Scene = fs::path(CS_TEST_CONFIG_DIR) / "air" / "v2_plate_impulsive_l5.json";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kPlate20X = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_20x20_x.obj";
constexpr double kJ1 = -1.140144968e-4;   // Task 13's step 1, sum_f J_f n_f . e_z (doc/aero-s2-measurements.md section 2.3)
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

static double MaxAbs(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m = std::max(m, std::abs(x));
    return m;
}

// each wall of the solver's step by its owner's level, global index and axis
using WallKey = std::tuple<int, int, int, int, int>;
static std::vector<WallKey> WallKeys(air::AirSolver& solver) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
    const air::WallList walls = solver.walls();
    std::vector<WallKey> keys;
    for (int w = 0; w < walls.n; ++w) {
        const air::LeafCell& c = cells[sides[w].second];
        keys.emplace_back(c.level, c.ijk[0], c.ijk[1], c.ijk[2], walls.host_walls[w].axis);
    }
    return keys;
}

// max_f |a_f - b_g(f)| over the walls f of keys_a, g(f) the wall of keys_b with f's key; matched gets how many have one
static double MaxDiffOnSameWalls(const std::vector<double>& a, const std::vector<WallKey>& keys_a, const std::vector<double>& b,
                                 const std::vector<WallKey>& keys_b, int& matched) {
    std::vector<std::pair<WallKey, int>> sorted_b;
    for (size_t w = 0; w < keys_b.size(); ++w) sorted_b.emplace_back(keys_b[w], int(w));
    std::sort(sorted_b.begin(), sorted_b.end());
    matched = 0;
    double diff = 0;
    for (size_t w = 0; w < keys_a.size(); ++w) {
        const auto it = std::lower_bound(sorted_b.begin(), sorted_b.end(), std::make_pair(keys_a[w], -1));
        if (it == sorted_b.end() || it->first != keys_a[w]) continue;
        ++matched;
        diff = std::max(diff, std::abs(a[w] - b[it->second]));
    }
    return diff;
}

// sum_f J_f (n_f . e_z) over the step's walls, n_f the unit normal of the wall's triangle (normals: per triangle, 3 doubles)
static double SumJz(air::AirSolver& solver, const std::vector<double>& J, const std::vector<double>& normals) {
    const air::WallList walls = solver.walls();
    assert(int(J.size()) == walls.n);
    double s = 0;
    for (int w = 0; w < walls.n; ++w) s += J[w] * normals[3 * size_t(walls.host_walls[w].triangle) + 2];
    return s;
}

// the unit normals of a mesh's triangles, (B - A) x (C - A) normalised, 3 per triangle
static std::vector<double> TriangleNormals(const air::ObjMesh& m) {
    std::vector<double> n(3 * size_t(m.n_triangles()));
    for (int t = 0; t < m.n_triangles(); ++t) {
        const double* A = &m.x[3 * size_t(m.tris[3 * t])];
        const double* B = &m.x[3 * size_t(m.tris[3 * t + 1])];
        const double* C = &m.x[3 * size_t(m.tris[3 * t + 2])];
        const double e1[3] = {B[0] - A[0], B[1] - A[1], B[2] - A[2]}, e2[3] = {C[0] - A[0], C[1] - A[1], C[2] - A[2]};
        const double c[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
        const double len = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
        for (int a = 0; a < 3; ++a) n[3 * size_t(t) + a] = c[a] / len;
    }
    return n;
}

// ------------------------------------------------------------------------------------------------------------ (a)

struct V2Result {
    double J[6] = {0, 0, 0, 0, 0, 0};   // sum_f J_f n_f . e_z per step
    double h[6] = {0, 0, 0, 0, 0, 0};
    double warm2 = 0, warm6 = 0;         // max |J0 - J_c of the step before| / max |J_c of the step before| on the same walls
    double warm6_sum = 0;                // sum_f J0_f n_f . e_z at step 6
    int walls = 0;
    long long cells = 0;                 // the leaf cells of step 6
    double wall_ms = 0, cell_ms = 0;     // the gauge passes of steps 2 to 5 (phases 1 to 4: with the trace), their means (ms)
};

static V2Result TestV2Plate() {
    json scene;
    {
        std::ifstream in(kV2Scene);
        assert(in);
        in >> scene;
    }
    scene["driver"]["output_base_dir"] = (kOut / "a").string();
    json& sheet = scene["scene"]["box"]["sheets"][0];
    sheet["mesh"] = kPlate10.string();
    const double sigma_s = sheet["sigma_s"].get<double>();
    const double fps = scene["driver"]["fps"].get<double>();
    assert(scene["scene"]["fine_level"].get<int>() == 6 && scene["scene"]["flowmap_stride"].get<int>() == 5);
    const std::vector<double> normals = TriangleNormals(air::ReadObj(kPlate10.string()));

    air::AirSolver solver(scene);
    V2Result r;
    std::vector<double> J_prev;        // the step before's J_c
    std::vector<WallKey> keys_prev;    // and its walls
    double t = 1 / fps, h = 1 / fps;   // the Driver's first step: frame 1 runs from t = 1/fps, the air at rest (an infinite CFL step)
    const int phases[6] = {0, 1, 2, 3, 4, 0};
    for (int s = 0; s < 6; ++s) {
        assert(solver.flowmap_phase() == phases[s]);   // before begin_step: the step being built
        solver.begin_prescribed(t, h);
        assert(solver.flowmap_phase() == phases[s]);
        const air::WallList walls = solver.walls();
        assert(walls.n == 2704);   // 52 x 52 cells of level 6 under the plate, the same layer at every step
        const std::vector<WallKey> keys = WallKeys(solver);
        std::vector<double> J0(walls.n, kNaN);
        solver.warm_start_J(J0.data());
        for (double j : J0) assert(std::isfinite(j));
        const air::GaugeReadouts gauge = air::LastGauge(solver);
        assert(int(gauge.J_prev_mat.size()) == walls.n && int(gauge.K.size()) == walls.n);
        if (s == 0) {   // phase 0 from rest: no trace, and u* = 0 off the walls, whose datum both cells see alike
            for (int w = 0; w < walls.n; ++w) assert(gauge.J_prev_mat[w] == 0 && gauge.K[w] == 0 && J0[w] == 0);
        } else {
            int matched = 0;
            const double diff = MaxDiffOnSameWalls(J0, keys, J_prev, keys_prev, matched);
            assert(matched == walls.n && int(keys_prev.size()) == walls.n);   // the same walls
            if (s == 1) r.warm2 = diff / MaxAbs(J_prev);
            if (s == 5) r.warm6 = diff / MaxAbs(J_prev), r.warm6_sum = SumJz(solver, J0, normals);
        }
        const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
        if (s == 2) {   // a Robin solve at a phase above 0, where the datum is shifted by the gauge terms
            std::vector<double> beta(walls.n), J(walls.n, kNaN), nu(walls.n, kNaN);
            for (int w = 0; w < walls.n; ++w) beta[w] = sigma_s * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
            air::SolveInfo info;
            solver.robin_solve(nv.data(), beta.data(), J.data(), nu.data(), &info);
            assert(info.converged == 1);
            for (int w = 0; w < walls.n; ++w) {
                assert(std::isfinite(J[w]) && std::isfinite(nu[w]));
                const double expect = nv[w] + J[w] / beta[w];
                assert(std::abs(nu[w] - expect) <= 1e-12 * std::max(std::abs(nv[w]), std::abs(J[w] / beta[w])));
            }
        }
        std::vector<double> w_c(walls.n), J_c(walls.n, kNaN);
        for (int w = 0; w < walls.n; ++w) w_c[w] = walls.host_walls[w].tau * nv[w];
        const air::CommitInfo c = solver.commit(w_c.data(), J_c.data());
        assert(c.solve.converged == 1);
        if (s >= 1 && s <= 4) {
            const air::GaugeReadouts gt = air::LastGauge(solver);
            r.wall_ms += gt.wall_ms / 4, r.cell_ms += gt.cell_ms / 4;
        }
        assert(solver.last_commit_J() == J_c);   // bit for bit
        assert(solver.ledger_values().phase == phases[s] && solver.flowmap_phase() == (phases[s] + 1) % 5);
        if (s == 0) {
            const air::GaugeReadouts g1 = air::LastGauge(solver);
            assert(g1.J_x == J_c);   // J_c = J_x - 0 - 0
        }
        r.J[s] = SumJz(solver, J_c, normals);
        r.h[s] = h;
        J_prev = J_c;
        keys_prev = keys;
        t += h;
        h = std::min(1e-3, c.dt_cfl);
    }
    r.walls = 2704;
    r.cells = solver.ledger_values().n_leaf_cells;
    std::printf("(a) V2 plate, %lld leaf cells, the gauge per step at phases 1 to 4: walls %.3f ms, cells %.3f ms\n", r.cells, r.wall_ms, r.cell_ms);
    std::printf("(a) V2 plate: sum_f J_f n_f . e_z per step:");
    for (int s = 0; s < 6; ++s) std::printf(" %.10e (h %.4g ms, %.4f of |J_1|)", r.J[s], 1e3 * r.h[s], r.J[s] / std::abs(r.J[0]));
    std::printf("\n(a) warm start: step 2 against step 1's J_c %.3e of max |J_c|, step 6 against step 5's %.3e (sum %.4e)\n", r.warm2, r.warm6, r.warm6_sum);
    std::fflush(stdout);
    if (!(std::abs(r.J[0] / kJ1 - 1) <= 1e-9)) std::fprintf(stderr, "(a) step 1: %.12e against Task 13's %.12e\n", r.J[0], kJ1);
    assert(std::abs(r.J[0] / kJ1 - 1) <= 1e-9);
    for (int s = 1; s <= 3; ++s) {
        if (!(std::abs(r.J[s]) <= 0.02 * std::abs(r.J[0]))) std::fprintf(stderr, "(a) step %d: %.6e, %.4f of |J_1|\n", s + 1, r.J[s], r.J[s] / std::abs(r.J[0]));
        assert(std::abs(r.J[s]) <= 0.02 * std::abs(r.J[0]));
    }
    assert(r.warm2 <= 1e-6 && r.warm6 <= 1e-6);
    assert(std::abs(r.warm6_sum) <= 0.02 * std::abs(r.J[0]));   // the previous step's impulse, not the cumulative J_1
    return r;
}

// k = |u|^2 / 2 at each wall's two cells (c-, c+) from the newest grid's face velocities (u^{n+1} after a commit): per axis the mean
// of the cell's lower face and of the next cell's of the same level along the axis (its own face when there is none), squared,
// summed, halved; and sum_f rho tau_f A_f (k+ - k-) n_f . e_z (kg m^2/s^2: the kinetic term's lift times h, over h)
static double KineticLift(air::AirSolver& solver, const std::vector<double>& normals, double rho) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    std::vector<float> u[3];
    for (int a = 0; a < 3; ++a) u[a] = air::ReadLeafChannel(solver, 6 + a);
    auto key = [](int level, long long i, long long j, long long k) { return (((long long)level * 4096 + i) * 4096 + j) * 4096 + k; };
    std::unordered_map<long long, int> index;
    index.reserve(cells.size());
    for (size_t c = 0; c < cells.size(); ++c) index[key(cells[c].level, cells[c].ijk[0], cells[c].ijk[1], cells[c].ijk[2])] = int(c);
    auto kinetic = [&](int c) {
        double k = 0;
        for (int a = 0; a < 3; ++a) {
            int g[3] = {cells[c].ijk[0], cells[c].ijk[1], cells[c].ijk[2]};
            ++g[a];
            const auto it = index.find(key(cells[c].level, g[0], g[1], g[2]));
            const double lo = u[a][c], up = it == index.end() ? lo : u[a][it->second];
            k += 0.25 * (lo + up) * (lo + up);
        }
        return 0.5 * k;
    };
    const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
    const air::WallList walls = solver.walls();
    double lift = 0;
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        lift += rho * f.tau * f.area * (kinetic(sides[w].second) - kinetic(sides[w].first)) * normals[3 * size_t(f.triangle) + 2];
    }
    return lift;
}

// (a) also: the level-5 plate's layer change at step 2 (phase 1)
struct LayerResult {
    double J1 = 0, J2 = 0, ma_v0 = 0, h2 = 0;   // sum_f J_f n_f . e_z of steps 1 and 2; m_a v0 of the square plate; step 2's size
    int walls1 = 0, walls2 = 0, shared = 0;      // the steps' walls, and those of step 2 that are walls of step 1 too
};

static LayerResult TestLayerChange() {
    json scene;
    {
        std::ifstream in(kV2L5Scene);
        assert(in);
        in >> scene;
    }
    scene["driver"]["output_base_dir"] = (kOut / "a_l5").string();
    scene["scene"]["box"]["sheets"][0]["mesh"] = kPlate10.string();
    assert(scene["scene"]["fine_level"].get<int>() == 5 && scene["scene"]["flowmap_stride"].get<int>() == 5);
    const double fps = scene["driver"]["fps"].get<double>(), v0 = scene["scene"]["box"]["sheets"][0]["motion"]["velocity"][2].get<double>();
    const std::vector<double> normals = TriangleNormals(air::ReadObj(kPlate10.string()));
    air::AirSolver solver(scene);
    LayerResult r;
    double t = 1 / fps, h = 1 / fps;   // the Driver's first step
    const auto s1 = solver.step_prescribed(t, h);
    const std::vector<WallKey> keys1 = WallKeys(solver);
    r.J1 = SumJz(solver, solver.last_commit_J(), normals);
    r.walls1 = int(keys1.size());
    t += h;
    h = std::min(0.0025, s1.second.dt_cfl);   // the Driver's second step: half of frame 2
    assert(solver.flowmap_phase() == 1);
    solver.step_prescribed(t, h);
    const std::vector<WallKey> keys2 = WallKeys(solver);
    r.J2 = SumJz(solver, solver.last_commit_J(), normals);
    r.walls2 = int(keys2.size());
    r.h2 = h;
    std::vector<WallKey> sorted1 = keys1;
    std::sort(sorted1.begin(), sorted1.end());
    for (const WallKey& k : keys2) r.shared += std::binary_search(sorted1.begin(), sorted1.end(), k) ? 1 : 0;
    r.ma_v0 = 0.579 * scene["scene"]["box"]["rho"].get<double>() * 3.14159265358979323846 / 4 * 0.1 * 0.1 * 0.1 * v0;
    std::printf("(a) the level-5 plate: step 1 %d walls, J_1 %.6e kg m/s; step 2 (phase 1, h %.4g ms) %d walls, %d of them step 1's: J_2 %.6e kg "
                "m/s, %.4f of m_a v0 = %.6e\n",
                r.walls1, r.J1, 1e3 * r.h2, r.walls2, r.shared, r.J2, r.J2 / r.ma_v0, r.ma_v0);
    std::fflush(stdout);
    assert(r.walls1 == 676 && r.walls2 == 676 && r.shared == 0);   // the walls moved one face layer up
    assert(std::abs(r.J2) <= 0.10 * r.ma_v0);
    return r;
}

// ------------------------------------------------------------------------------------------------------------ (b)

constexpr double kAlpha = 10.0 * 3.14159265358979323846 / 180.0;
constexpr double kU = 6.0, kChord = 0.2, kRho = 1.2, kTEnd = 0.3, kAverageFrom = 0.2;

// plate_20x20_x.obj (normal +x at (0.5, 0.5, 0.5)) with its coordinates cycled to normal +z, turned by kAlpha about the y axis through
// its centre, leading edge (x-) up, and moved to the centre (cx, 0.5, 0.5)
static fs::path WriteLiftingPlate(double cx) {
    const air::ObjMesh mesh = air::ReadObj(kPlate20X.string());
    const fs::path dir = kOut / "b";
    fs::create_directories(dir);
    const fs::path path = dir / "plate_20x20_aoa10.obj";
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    const double ca = std::cos(kAlpha), sa = std::sin(kAlpha);
    for (int v = 0; v < mesh.n_vertices(); ++v) {
        const double dx = mesh.x[3 * v + 1] - 0.5, dy = mesh.x[3 * v + 2] - 0.5, dz = mesh.x[3 * v] - 0.5;   // cycled: normal +z
        const double x = dx * ca + dz * sa, z = -dx * sa + dz * ca;                                           // about y: x- end up
        std::fprintf(f, "v %.17g %.17g %.17g\n", cx + x, 0.5 + dy, 0.5 + z);
    }
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

static json LiftingScene(const fs::path& mesh) {
    const json boundary = {{"x-", "neumann"}, {"x+", "open"}, {"y-", "open"}, {"y+", "open"}, {"z-", "open"}, {"z+", "open"}};
    const json box = {{"domain_tiles", {2, 1, 1}}, {"boundary", boundary}, {"inflow_velocity", {kU, 0.0, 0.0}}, {"rho", kRho}, {"band_cells", 2},
                      {"sheets", json::array({{{"mesh", mesh.string()}, {"sigma_s", 0.08}, {"motion", {{"type", "static"}}}}})}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", 5}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 0},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 60}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / "b").string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

struct LiftStep {
    double t = 0, h = 0;
    int phase = 0;
    double J = 0, JK = 0, Jx = 0, K = 0;   // sum_f (.)_f n_f . e_z of the step's J, J + K, J_x and K (kg m/s)
};

struct LiftResult {
    int steps = 0, walls = 0, window_steps = 0, cycles = 0, bern_steps = 0;
    long long cells = 0, replaced = 0;   // the last step's leaf cells; faces_replaced_sl over the window
    // over the window (t >= kAverageFrom), each the window's impulse over its time (sum of the steps' impulses / (q sum of h)):
    double cl_J = 0, cl_JK = 0, cl_Jx = 0, cl_K = 0, ratio = 0;
    double cl_phase[5] = {0, 0, 0, 0, 0};     // C_L(J) per flow-map phase over the window
    double cl_Jx0 = 0, ratio0 = 0;            // at the window's phase-0 steps: C_L(J_x) (= C_L(J + K) there) and C_L(J) / C_L(J_x)
    double cycle_gap = 0;                     // max over the window's cycles of |sum J - (J_x at phase 4 - sum K)| / |sum J|
    double bern = 0, bern_K = 0;              // over the last 10 ms: the kinetic term's C_L from u^{n+1} at the walls' cells, and K's
    double seconds = 0, wall_ms = 0, cell_ms = 0;
};

static LiftResult TestLiftingPlate() {
    const fs::path mesh = WriteLiftingPlate(0.5);
    const std::vector<double> normals = TriangleNormals(air::ReadObj(mesh.string()));
    air::AirSolver solver(LiftingScene(mesh));
    const double q = 0.5 * kRho * kU * kU * kChord * kChord;   // the dynamic pressure times the plate's area (N)
    LiftResult r;
    std::vector<LiftStep> run;
    std::FILE* csv = std::fopen((kOut / "b" / "lift.csv").string().c_str(), "w");
    assert(csv);
    std::fprintf(csv, "step,t,h,phase,n_walls,CL_J,CL_JK,CL_Jx,CL_K,faces_replaced_sl\n");
    const auto start = std::chrono::steady_clock::now();
    double t = 0, h = solver.initial_dt_cfl();
    while (t < kTEnd - 1e-12) {
        h = std::min(h, kTEnd - t);
        const auto steps = solver.step_prescribed(t, h);
        assert(steps.second.solve.converged == 1);
        const std::vector<double>& J = solver.last_commit_J();
        const air::GaugeReadouts g = air::LastGauge(solver);
        const int n = int(J.size());
        assert(n > 0 && int(g.J_x.size()) == n && int(g.J_prev_mat.size()) == n && int(g.K.size()) == n);
        std::vector<double> JK(n);
        for (int w = 0; w < n; ++w) JK[w] = J[w] + g.K[w];   // = J_x - J_prev,mat, the gauge's step increment
        LiftStep s;
        s.t = t, s.h = h, s.phase = solver.ledger_values().phase;
        s.J = SumJz(solver, J, normals), s.JK = SumJz(solver, JK, normals), s.Jx = SumJz(solver, g.J_x, normals), s.K = SumJz(solver, g.K, normals);
        for (double v : {s.J, s.JK, s.Jx, s.K}) assert(std::isfinite(v));
        std::fprintf(csv, "%d,%.10g,%.10g,%d,%d,%.10g,%.10g,%.10g,%.10g,%lld\n", r.steps + 1, t, h, s.phase, n, s.J / h / q, s.JK / h / q, s.Jx / h / q,
                     s.K / h / q, steps.first.faces_replaced_sl);
        if (t >= kAverageFrom) r.replaced += steps.first.faces_replaced_sl;
        if (t >= kTEnd - 0.01) {   // the last 10 ms: the kinetic term of the committed flow at the walls' cells, against K's (from u*)
            r.bern += KineticLift(solver, normals, kRho) / q;
            r.bern_K += s.K / h / q;
            ++r.bern_steps;
        }
        run.push_back(s);
        r.wall_ms += g.wall_ms, r.cell_ms += g.cell_ms;
        r.walls = n;
        r.cells = solver.ledger_values().n_leaf_cells;
        ++r.steps;
        t += h;
        h = steps.second.dt_cfl;
    }
    std::fclose(csv);
    solver.dump((kOut / "b" / "final.airdump").string(), 2);   // the last step's grid: u, v, w, vor, dye, xc and pc
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    r.wall_ms /= r.steps, r.cell_ms /= r.steps;
    assert(r.bern_steps > 0);
    r.bern /= r.bern_steps, r.bern_K /= r.bern_steps;
    // the window's means, its per-phase means, and its cycles (phases 0 to 4 in a row)
    double sum_h = 0, sum_J = 0, sum_JK = 0, sum_Jx = 0, sum_K = 0, h0 = 0, J0 = 0, Jx0 = 0, hp[5] = {0, 0, 0, 0, 0}, Jp[5] = {0, 0, 0, 0, 0};
    for (size_t i = 0; i < run.size(); ++i) {
        const LiftStep& s = run[i];
        if (s.t < kAverageFrom) continue;
        ++r.window_steps;
        sum_h += s.h, sum_J += s.J, sum_JK += s.JK, sum_Jx += s.Jx, sum_K += s.K;
        hp[s.phase] += s.h, Jp[s.phase] += s.J;
        if (s.phase == 0) h0 += s.h, J0 += s.J, Jx0 += s.Jx;
        if (s.phase == 0 && i + 4 < run.size()) {
            double cycle_J = 0, cycle_K = 0;
            for (int k = 0; k < 5; ++k) {
                assert(run[i + k].phase == k);
                cycle_J += run[i + k].J, cycle_K += run[i + k].K;
            }
            r.cycle_gap = std::max(r.cycle_gap, std::abs(cycle_J - (run[i + 4].Jx - cycle_K)) / std::abs(cycle_J));
            ++r.cycles;
        }
    }
    assert(r.window_steps > 0 && h0 > 0 && r.cycles > 0);
    r.cl_J = sum_J / sum_h / q, r.cl_JK = sum_JK / sum_h / q, r.cl_Jx = sum_Jx / sum_h / q, r.cl_K = sum_K / sum_h / q;
    r.ratio = r.cl_J / r.cl_JK;
    r.cl_Jx0 = Jx0 / h0 / q, r.ratio0 = J0 / Jx0;
    for (int p = 0; p < 5; ++p) r.cl_phase[p] = hp[p] > 0 ? Jp[p] / hp[p] / q : 0;
    std::printf("(b) lifting plate, fine_level 5, %d steps to %.2f s (%.0f s), %d walls, %lld leaf cells; over t >= %.2f s (%d steps, %d cycles): "
                "C_L(J) %.4f, C_L(J + K) %.4f, C_L(K) %.4f, C_L(J) / C_L(J + K) %.4f, the readout's C_L(J_x) %.4f; at phase 0 C_L(J) / C_L(J_x) %.4f "
                "(C_L(J_x) %.4f); C_L(J) per phase %.4f %.4f %.4f %.4f %.4f; a cycle's sum of J against J_x at phase 4 less its K: %.2e at most; "
                "the last 10 ms: the kinetic term's C_L from u^{n+1} at the walls' cells %.4f, K's %.4f; %lld faces replaced in the window; the "
                "gauge per step: walls %.3f ms, cells %.3f ms\n",
                r.steps, kTEnd, r.seconds, r.walls, r.cells, kAverageFrom, r.window_steps, r.cycles, r.cl_J, r.cl_JK, r.cl_K, r.ratio, r.cl_Jx, r.ratio0,
                r.cl_Jx0, r.cl_phase[0], r.cl_phase[1], r.cl_phase[2], r.cl_phase[3], r.cl_phase[4], r.cycle_gap, r.bern, r.bern_K, r.replaced, r.wall_ms,
                r.cell_ms);
    std::fflush(stdout);
    assert(r.cl_J >= 0.15 && r.cl_J <= 0.55);
    assert(r.cl_K > 0 && r.bern_K > 0 && r.bern > 0);
    assert(r.bern_K / r.bern >= 0.5 && r.bern_K / r.bern <= 2);
    assert(r.cycle_gap <= 0.05);
    return r;
}

int main(int argc, char** argv) {
    const std::string only = argc > 1 ? argv[1] : "";
    auto run = [&](const char* part) { return only.empty() || only == part; };
    fs::create_directories(kOut);
    V2Result a;
    LayerResult a5;
    if (run("a")) a = TestV2Plate(), a5 = TestLayerChange();
    LiftResult b;
    if (run("b")) b = TestLiftingPlate();
    char part_a[768] = "", part_b[1024] = "";
    if (run("a"))
        std::snprintf(part_a, sizeof part_a, "(a) V2 plate, %d walls: J_1 %.10e kg m/s (Task 13's), J_2..J_4 %.2e %.2e %.2e of |J_1|, warm start against "
                      "the previous J_c %.1e (step 2) and %.1e (step 6, phase 0) of max |J_c|; the level-5 plate's layer change at step 2 (phase 1): "
                      "J_2 %.4f of m_a v0", a.walls, a.J[0], a.J[1] / std::abs(a.J[0]), a.J[2] / std::abs(a.J[0]), a.J[3] / std::abs(a.J[0]), a.warm2,
                      a.warm6, a5.J2 / a5.ma_v0);
    if (run("b"))
        std::snprintf(part_b, sizeof part_b, "%s(b) lifting plate at fine_level 5, %d steps to 0.3 s: C_L(J) %.4f, C_L(J + K) %.4f, ratio %.4f (phase 0 with "
                      "J_x: %.4f), the readout's C_L(J_x) %.4f, cycles closed to %.1e, the kinetic term from u^{n+1} %.4f against K's %.4f; the gauge "
                      "%.3f ms per step at the walls, %.3f ms per step for the %lld cells", run("a") ? "; " : "", b.steps, b.cl_J, b.cl_JK, b.ratio,
                      b.ratio0, b.cl_Jx, b.cycle_gap, b.bern, b.bern_K, b.wall_ms, b.cell_ms, b.cells);
    std::printf("test_air_gauge: OK%s (%s%s)\n", only.empty() ? "" : (" [" + only + " only]").c_str(), part_a, part_b);
    return 0;
}
