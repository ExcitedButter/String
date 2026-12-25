// The Robin solve, the commit, the readouts, the pocket level and the warm start (S2 4.3, 4.4, 7 tests 2, 6; src/air/robin.h)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The scenes are 1 m boxes without flow (coarse_level 1: the NEUMANN layers are 6.25 cm thick; the plan's
// 0.5 m box: a box scene's domain is whole metres), closed unless said, with an interface plate as the scene's sheet
// (sigma_s 0.08 kg/m^2, rho 1.2 kg/m^3), stepped by AirSolver::begin_prescribed (step_prescribed's first half) or
// step_prescribed. The main scene: fine_level 5 (dx_5 = 1/256 m), the 10 x 10 cm plate (asset/air/plate_10x10.obj, normal
// +z) at the box's centre, 676 walls whose two cells are both in the one component (the air connects around the plate).
// Signs (S2 section 4.3): x = -q / rho is Cirrus's unknown, c+ a wall's owner (the cell whose lower face it is), c- the
// cell below it, J_f = rho tau_f A_f (x+ - x-), beta_f > 0 in kg, the default beta_f = sigma_s A_f |tau_f|.
// (a) adjointness (CM section 14.2): b = D of the datum-only field (every face velocity 0, the walls' tau_f nu_f for a
//     random nu per wall: AirSolver's datum write) is C nu, (C nu)_c = sum_f s_{c,f} A_f tau_f nu_f (checked per cell to
//     1e-6 of max |b|); J of a random x is the readout rho tau A (x+ - x-), which is C^T q at q = -rho x (CM section 3.4:
//     J = C^T q, J_f = tau_f A_f (q(c-) - q(c+))). Hence <C nu, q> = <nu, C^T q> reads -rho sum_c b_c x_c = sum_f nu_f J_f,
//     i.e. sum_c b_c x_c = -sum_f nu_f J_f / rho, checked to 1e-5 of the sum of |b_c x_c| (a readout of x- - x+ instead
//     breaks it by twice the sum, about 1/50 of the absolute terms here);
// (b) the Robin operator against an assembly in double (S2 section 7 test 2, CM section 7.1): a closed box at fine_level 3
//     (dx_3 = 1/64 m) with a plate of 4 x 4 cells (the 10 cm plate scaled to 6.25 cm, centred at (0.5625, 0.5625, 0.5625) m);
//     after robin_solve at the default beta the slots hold gamma_f = rho kappa_f delta_f / A_f, and the device operator
//     (air::ApplyNegativeLaplacian) applied to 10 random x equals A x with A = rho L + rho C beta^-1 C^T assembled from
//     the leaf cells: per face of two leaf cells of one level A_f / delta_f = dx times 0 (a NEUMANN side), gamma_f (a wall)
//     or 1, per face of a leaf cell and a coarser one (Cirrus's ghost cell, delta = 1.5 dx of the fine cell) dx / 1.5 or
//     0, to 1e-5 of max |A x| (the rows of the INTERIOR cells; the other rows are 0 on the device too). The matrix is
//     sparse (some 10^4 cells: a dense one would not fit), its entries those of a dense assembly;
// (c) the sign: on the main scene, robin_solve with sigma~ = 1 m/s on every wall (the plate pushed along +n = +z) and
//     beta = 10^4 times the default (nearly closed walls): sum_f J_f n_f . n < 0 (the air resists: the pressure above the
//     plate is the higher one, x+ < x-); also |sum_f J_f| above a tenth of the added mass m_a = C_A rho (pi / 4) c^3 =
//     5.46e-4 kg times 1 m/s (C_A 0.579, Brennen 1982), so that the sign is not noise; the ratio is reported;
// (d) repeatability (S2 section 7 test 6): two robin_solve calls with the same inputs on the main scene give the same x
//     (channel 0, to 1e-6 of max |x|; bit for bit in fact) and the same J and nu, bit for bit; on the box with z+ open
//     and the plate rising at 0.1 m/s (no pocket: the one component reaches the open side), commit(w_c = tau N v) after
//     three robin_solve calls (sigma~ = N v, the default beta) equals commit with the same w_c and no sweep, on a second
//     solver run the same way: the same leaf cells, u^{n+1} (channels 6 to 8) to 1e-6 of max |u|, J_c bit for bit;
// (e) the pocket level (CM section 5.5): the 90 x 90 cm plate (asset/air/plate_90x90.obj, which reaches into the NEUMANN
//     layers, test_air_components (b)) at z = 0.3 m rising at 0.1 m/s seals the air below it: with z+ open a pocket below
//     and the open component above, closed a sealed group of two pockets. commit before robin_solve throws ("pocket level
//     undefined"); robin_solve (sigma~ = N v, the default beta) saves each component's mean of x (components().mean_x
//     equal to the mean of channel 0 over its cells, to 1e-9); commit(w_c = tau N v) removes the pockets' net flux (Q_P
//     to 0 after the correction, the leak h |Q_P| = h A v per pocket in CommitInfo) and leaves each pocket's mean of the
//     committed x (channel 4) at the saved mean, to 1e-5 of it. The recentring groups (S2 section 4.4, CM section 7.3's
//     amendment): the plate's Robin walls join its two components into one group; closed, the group holds no open
//     component and is recentred as one unit, so its mean of x over both components' cells is 0 after the Robin solve
//     (to 1e-6 of max |x|, the saved levels with it) while the two levels differ; with z+ open it holds the open
//     component and is not recentred: rising, the pocket's level is the sheet's inertia sigma_s v / rho (to 1e-3), where
//     J = -beta sigma~ keeps the pocket's volume. The plate rising uniformly leaves a corrected datum of
//     exactly 0 (the commit's solve takes no iteration); hinged about the line y = 0, z = 0.3 m at 0.2 rad/s (normal speed
//     0.2 y, 0.1 m/s on average) it leaves a linear one, and the commit's solve and its level shift do the work. The
//     solids' term of Q: a known (solid) 90 cm plate at z = 0.2 m rising at 0.1 m/s under the interface plate at 0.3 m
//     (z- and z+ open: the air between them is the one pocket) pumps A v into it, which the correction passes through
//     the interface's walls (the leak h A v); in a closed box the solid plate alone seals the air below it, a pocket
//     without a wall into which it pumps: "scene error: sealed group with net inflow";
// (f) a sheet without sigma_s (an interface sheet: the default beta needs it) is refused when the scene loads, the message
//     naming sigma_s;
// (g) the warm start (CM section 5.6): after a first begin_prescribed, warm_start_J gives zeros (no commit before); after
//     one step_prescribed of the main scene with the plate rising at 0.1 m/s (0.5 mm per step: every wall stays on its
//     face), warm_start_J on the next step's walls is finite and equals the J_c of the step before on the walls whose two
//     cells are the same, to 1e-6 of max |J_c|;
// (h) the float floor (S2 section 4.3, DS R7): on (b)'s scene with sigma~ = 1 m/s and the default beta, the device's J
//     against J of A x = b solved in double (b = C sigma~, conjugate gradients to 1e-13 with the constant removed: the box
//     is closed): max |dJ| / max |J| is reported in the summary line (no assertion; measurements document);
// (i) a near-zero right-hand side (GMGSolver::solve scales b by the power of two that brings max |b| into [0.5, 1)): on the
//     main scene with z+ open and the plate at rest, robin_solve with sigma~ = 1e-17 m/s on every wall (uniform, and with
//     a random sign per wall) and commit with w_c = 1e-17 tau m/s converge in the iterations of their 1 m/s counterparts
//     (to 2), with finite J at 1e-17 of theirs (1e-9 at most; linear to 1e-5). Without the scaling the dot products' float
//     products went subnormal and the PCG stopped after 2 to 4 iterations at a residual of 0, J off by 1.4e-2 to 8e-2. On
//     the closed main scene a random b of order 1e-3 and 1e3 (scaled by 2^10 and 2^-10) gives the same x, bit for bit, as
//     upstream's PCG alone (GMGSolver::solvePcg), and b of order 1e-20 an x 1e-20 times that of order 1 (to 1e-5), where
//     upstream's PCG alone is reported.
#include "Common.h"   // json
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_robin";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kPlate90 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_90x90.obj";
constexpr uint8_t kInterior = 0x2, kNeumann = 0x4;   // PoissonTile.h
constexpr double kStep = 1.0 / 200;
constexpr double kRho = 1.2, kSigma = 0.08;
constexpr double kPi = 3.14159265358979323846;

static double CellSize(int level) { return 0.125 / double(1 << level); }

static bool Contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

// ------------------------------------------------------------------------------------------------ meshes and scenes

// the plate `asset` (centred at (0.5, 0.5, 0.5), normal +z) scaled about its centre by `scale` and moved to the centre c,
// written as kOut / name; returns its path
static fs::path WritePlate(const fs::path& asset, double scale, const double c[3], const std::string& name) {
    const air::ObjMesh mesh = air::ReadObj(asset.string());
    fs::create_directories(kOut);
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v)
        std::fprintf(f, "v %.17g %.17g %.17g\n", c[0] + scale * (mesh.x[3 * v] - 0.5), c[1] + scale * (mesh.x[3 * v + 1] - 0.5),
                     c[2] + scale * (mesh.x[3 * v + 2] - 0.5));
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

static json Sides(bool z_plus_open) {
    return {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", z_plus_open ? "open" : "neumann"}};
}

static json Static() { return {{"type", "static"}}; }
static json Rising(double v) { return {{"type", "impulsive"}, {"velocity", {0.0, 0.0, v}}}; }

// a 1 m box scene at fine_level with one plate sheet: `asset` scaled by `scale` and centred at c, the motion, sigma_s
// 0.08 unless without_sigma
static json PlateScene(const fs::path& asset, double scale, const double c[3], int fine_level, bool z_plus_open, const json& motion, const std::string& tag,
                       bool without_sigma = false) {
    json sheet = {{"mesh", WritePlate(asset, scale, c, tag + ".obj").string()}, {"motion", motion}};
    if (!without_sigma) sheet["sigma_s"] = kSigma;
    const json box = {{"domain_tiles", {1, 1, 1}}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"boundary", Sides(z_plus_open)}, {"rho", kRho},
                      {"band_cells", 2}, {"sheets", json::array({sheet})}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

static const double kCentre[3] = {0.5, 0.5, 0.5};
// the main scene: the 10 cm plate at the centre of the box, fine_level 5
static json MainScene(const json& motion, bool z_plus_open, const std::string& tag) { return PlateScene(kPlate10, 1.0, kCentre, 5, z_plus_open, motion, tag); }

// the walls' default beta, sigma_s A_f |tau_f|, times factor
static std::vector<double> DefaultBeta(const air::WallList& walls, double factor = 1.0) {
    std::vector<double> beta(walls.n);
    for (int w = 0; w < walls.n; ++w) beta[w] = factor * kSigma * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
    return beta;
}

static std::vector<air::Component> Components(air::AirSolver& solver) {
    std::vector<air::Component> comp(16);
    const int n = solver.components(comp.data(), int(comp.size()));
    assert(n <= int(comp.size()));
    comp.resize(n);
    return comp;
}

// per component, the mean of values over its INTERIOR leaf cells (in double, on the host) and the largest |value|
static std::vector<double> HostMeans(air::AirSolver& solver, const std::vector<float>& values, int n, std::vector<double>* max_abs = nullptr) {
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    assert(labels.size() == values.size());
    std::vector<double> sum(n, 0.0), count(n, 0.0), largest(n, 0.0);
    for (size_t i = 0; i < labels.size(); ++i) {
        if (labels[i] == air::kNoComponentLabel) continue;
        assert(int(labels[i]) < n);
        sum[labels[i]] += values[i], count[labels[i]] += 1, largest[labels[i]] = std::max(largest[labels[i]], double(std::abs(values[i])));
    }
    for (int k = 0; k < n; ++k) sum[k] /= count[k];
    if (max_abs) *max_abs = largest;
    return sum;
}

static double MaxAbs(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m = std::max(m, std::abs(x));
    return m;
}

// a fixed sequence of uniform numbers in [-1, 1)
struct Lcg {
    uint64_t s;
    explicit Lcg(uint64_t seed) : s(seed) {}
    double next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return double(s >> 11) / double(1ull << 53) * 2.0 - 1.0;
    }
};

// ------------------------------------------------------------------------------------------------------------ (a)

static double TestAdjoint() {
    air::AirSolver solver(MainScene(Static(), false, "a"));
    const air::StepInfo step = solver.begin_prescribed(0.0, kStep);
    const air::WallList walls = solver.walls();
    assert(walls.n == 676 && step.n_walls == walls.n);   // 26 x 26 cells of level 5 under the 10 cm plate
    Lcg rng(20261005);
    std::vector<double> nu(walls.n);
    for (double& v : nu) v = rng.next();
    const std::vector<float> b = air::DatumDivergence(solver, nu);
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    assert(b.size() == cells.size());

    // b = C nu, cell by cell: the walls' outflow, + A tau nu out of c- and - into c+
    const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
    std::vector<double> c_nu(cells.size(), 0.0);
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        c_nu[sides[w].first] += f.area * f.tau * nu[w];
        c_nu[sides[w].second] -= f.area * f.tau * nu[w];
    }
    double max_b = 0, max_diff = 0;
    for (size_t i = 0; i < cells.size(); ++i) max_b = std::max(max_b, std::abs(c_nu[i])), max_diff = std::max(max_diff, std::abs(b[i] - c_nu[i]));
    if (!(max_diff <= 1e-6 * max_b)) std::fflush(stdout), std::fprintf(stderr, "(a) b against C nu: max |diff| %.3e, max |C nu| %.3e\n", max_diff, max_b);
    assert(max_b > 0 && max_diff <= 1e-6 * max_b);

    // <C nu, q> = <nu, C^T q> with q = -rho x
    std::vector<float> x(cells.size(), 0.f);
    for (size_t i = 0; i < cells.size(); ++i)
        if (cells[i].type & kInterior) x[i] = float(rng.next());
    const std::vector<double> J = air::WallJ(solver, x);
    assert(int(J.size()) == walls.n);
    double lhs = 0, terms = 0, rhs = 0;
    for (size_t i = 0; i < cells.size(); ++i) lhs += double(b[i]) * double(x[i]), terms += std::abs(double(b[i]) * double(x[i]));
    for (int w = 0; w < walls.n; ++w) rhs += nu[w] * J[w];
    rhs = -rhs / kRho;
    const double rel = std::abs(lhs - rhs) / terms;
    if (!(rel <= 1e-5)) std::fflush(stdout), std::fprintf(stderr, "(a) sum b x %.12e, -sum nu J / rho %.12e, sum |b x| %.6e\n", lhs, rhs, terms);
    assert(terms > 0 && rel <= 1e-5);
    assert(std::abs(lhs) > 1e-3 * terms);   // not a cancellation to 0: a sign error would show
    return rel;
}

// ------------------------------------------------------------------------------------------------- (b) and (h)

// a sparse matrix over the leaf cells, rows of (column, value) in double
struct Matrix {
    std::vector<std::vector<std::pair<int, double>>> rows;
    explicit Matrix(size_t n) : rows(n) {}
    void add(int i, int j, double v) { rows[i].emplace_back(j, v); }
    // merges the entries of each row by column
    void finish() {
        for (auto& row : rows) {
            std::sort(row.begin(), row.end());
            std::vector<std::pair<int, double>> merged;
            for (const auto& e : row) {
                if (!merged.empty() && merged.back().first == e.first) merged.back().second += e.second;
                else merged.push_back(e);
            }
            row.swap(merged);
        }
    }
    std::vector<double> apply(const std::vector<double>& x) const {
        std::vector<double> y(rows.size(), 0.0);
        for (size_t i = 0; i < rows.size(); ++i)
            for (const auto& e : rows[i]) y[i] += e.second * x[e.first];
        return y;
    }
};

// A = rho L + rho C beta^-1 C^T in Cirrus's units, from the leaf cells (level, global index, type with the wall bits) and
// the walls (S2 section 4.2): a face of two leaf cells of one level couples them with dx (A_f / delta_f) times the face
// rule's factor: 0 for a NEUMANN side, gamma_f = rho A_f tau_f^2 delta_f / beta_f for a wall (a wall bit that is not a
// wall of the list, a solid face, 0), else 1; a face of a leaf cell and a coarser leaf cell (Cirrus's ghost cell between
// them, delta = 1.5 dx of the fine cell) with dx / 1.5, or 0 for a NEUMANN side. Each coupling k adds k to the diagonal
// of its INTERIOR cells and -k between two INTERIOR cells (a DIRICHLET cell is x = 0)
static Matrix AssembleRobin(const std::vector<air::LeafCell>& cells, const air::WallList& walls, const std::vector<std::pair<int, int>>& wall_cells,
                            const std::vector<double>& beta) {
    auto key = [](int level, int i, int j, int k) { return uint64_t(level) << 48 | uint64_t(i) << 32 | uint64_t(j) << 16 | uint64_t(k); };
    std::unordered_map<uint64_t, int> index;
    for (size_t c = 0; c < cells.size(); ++c) index[key(cells[c].level, cells[c].ijk[0], cells[c].ijk[1], cells[c].ijk[2])] = int(c);
    auto find = [&](int level, const int g[3]) {
        if (level < 0 || g[0] < 0 || g[1] < 0 || g[2] < 0) return -1;
        const auto it = index.find(key(level, g[0], g[1], g[2]));
        return it == index.end() ? -1 : it->second;
    };
    std::unordered_map<int64_t, double> gamma;   // per (owner, axis) of a wall
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        gamma[int64_t(wall_cells[w].second) * 3 + f.axis] = kRho * f.area * f.tau * f.tau * std::sqrt(f.area) / beta[w];
    }
    Matrix A(cells.size());
    auto couple = [&](int c, int n, double k) {
        if (k == 0) return;
        const bool ic = (cells[c].type & kInterior) != 0, in = (cells[n].type & kInterior) != 0;
        if (ic) {
            A.add(c, c, k);
            if (in) A.add(c, n, -k);
        }
        if (in) {
            A.add(n, n, k);
            if (ic) A.add(n, c, -k);
        }
    };
    for (size_t c = 0; c < cells.size(); ++c) {
        const air::LeafCell& cell = cells[c];
        const double h = CellSize(cell.level);
        for (int a = 0; a < 3; ++a)
            for (int s : {-1, 1}) {
                int g[3] = {cell.ijk[0], cell.ijk[1], cell.ijk[2]};
                g[a] += s;
                if (g[a] < 0) {   // the domain's edge: the box's layers hold no INTERIOR cell there
                    assert(!(cell.type & kInterior));
                    continue;
                }
                const int n = find(cell.level, g);
                if (n >= 0) {
                    if (s == 1) continue;   // a face of one level, counted once from its owner, the upper cell
                    double factor = 1;
                    if ((cell.type | cells[n].type) & kNeumann) factor = 0;
                    else if (cell.type & (0x10 << a)) {
                        const auto it = gamma.find(int64_t(c) * 3 + a);
                        factor = it == gamma.end() ? 0.0 : it->second;
                    }
                    couple(int(c), n, factor * h);
                    continue;
                }
                const int pg[3] = {g[0] >> 1, g[1] >> 1, g[2] >> 1};
                const int p = find(cell.level - 1, pg);   // a coarser leaf cell across the face; finer ones count from their side
                if (p < 0) continue;
                couple(int(c), p, ((cell.type | cells[p].type) & kNeumann) ? 0.0 : h / 1.5);
            }
    }
    A.finish();
    return A;
}

// x with A x = b in double by Jacobi-preconditioned conjugate gradients, the constant over the INTERIOR cells (the closed
// box's null space) removed from every residual; to |r| <= 1e-13 |b|
static std::vector<double> SolveDouble(const Matrix& A, std::vector<double> b, const std::vector<char>& interior, int& iters) {
    const size_t n = b.size();
    double count = 0;
    for (char i : interior) count += i;
    auto project = [&](std::vector<double>& v) {
        double mean = 0;
        for (size_t i = 0; i < n; ++i)
            if (interior[i]) mean += v[i];
        mean /= count;
        for (size_t i = 0; i < n; ++i) v[i] = interior[i] ? v[i] - mean : 0.0;
    };
    auto dot = [&](const std::vector<double>& u, const std::vector<double>& v) {
        double s = 0;
        for (size_t i = 0; i < n; ++i) s += u[i] * v[i];
        return s;
    };
    std::vector<double> diag(n, 1.0);
    for (size_t i = 0; i < n; ++i)
        for (const auto& e : A.rows[i])
            if (e.first == int(i) && e.second > 0) diag[i] = e.second;
    project(b);
    const double b_norm = std::sqrt(dot(b, b));
    std::vector<double> x(n, 0.0), r = b, z(n), p(n);
    for (size_t i = 0; i < n; ++i) z[i] = interior[i] ? r[i] / diag[i] : 0.0;
    p = z;
    double rz = dot(r, z);
    for (iters = 0; iters < 100000 && std::sqrt(dot(r, r)) > 1e-13 * b_norm; ++iters) {
        const std::vector<double> Ap = A.apply(p);
        const double alpha = rz / dot(p, Ap);
        for (size_t i = 0; i < n; ++i) x[i] += alpha * p[i], r[i] -= alpha * Ap[i];
        project(r);
        for (size_t i = 0; i < n; ++i) z[i] = interior[i] ? r[i] / diag[i] : 0.0;
        const double rz_new = dot(r, z);
        for (size_t i = 0; i < n; ++i) p[i] = z[i] + rz_new / rz * p[i];
        rz = rz_new;
    }
    assert(std::sqrt(dot(r, r)) <= 1e-13 * b_norm);
    return x;
}

struct DenseResult {
    double operator_rel = 0;   // (b): max |device A x - A x| / max |A x| over the 10 vectors
    int cells = 0, walls = 0;
    double floor = 0;          // (h): max |J - J_double| / max |J_double|
    int iters = 0, cg_iters = 0;
    double sum_J = 0, sum_J_double = 0;
};

static DenseResult TestDense() {
    DenseResult out;
    const double c[3] = {0.5625, 0.5625, 0.5625};
    air::AirSolver solver(PlateScene(kPlate10, 0.625, c, 3, false, Static(), "b"));
    solver.begin_prescribed(0.0, kStep);
    const air::WallList walls = solver.walls();
    assert(walls.n == 16);   // 4 x 4 cells of level 3 under the plate
    const std::vector<double> beta = DefaultBeta(walls);
    const std::vector<double> sigma(walls.n, 1.0);
    std::vector<double> J(walls.n), nu(walls.n);
    air::SolveInfo info;
    solver.robin_solve(sigma.data(), beta.data(), J.data(), nu.data(), &info);
    assert(info.converged == 1);
    out.iters = info.iters;

    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<std::pair<int, int>> wall_cells = air::WallCellIndices(solver);
    const Matrix A = AssembleRobin(cells, walls, wall_cells, beta);
    std::vector<char> interior(cells.size(), 0);
    for (size_t i = 0; i < cells.size(); ++i) interior[i] = (cells[i].type & kInterior) ? 1 : 0;
    out.cells = int(cells.size()), out.walls = walls.n;

    // (b): the device operator, whose slots hold this beta's gammas, against A on 10 random x
    Lcg rng(17);
    for (int trial = 0; trial < 10; ++trial) {
        std::vector<float> x(cells.size(), 0.f);
        std::vector<double> xd(cells.size(), 0.0);
        for (size_t i = 0; i < cells.size(); ++i)
            if (interior[i]) x[i] = float(rng.next()), xd[i] = x[i];
        const std::vector<float> y = air::ApplyNegativeLaplacian(solver, x);
        const std::vector<double> yd = A.apply(xd);
        double max_y = 0, max_diff = 0, max_wall_diff = 0;
        for (size_t i = 0; i < cells.size(); ++i) max_y = std::max(max_y, std::abs(yd[i])), max_diff = std::max(max_diff, std::abs(y[i] - yd[i]));
        for (const auto& s : wall_cells)
            for (int i : {s.first, s.second}) max_wall_diff = std::max(max_wall_diff, std::abs(y[i] - yd[i]));
        const double rel = max_diff / max_y;
        if (!(rel <= 1e-5))
            std::fflush(stdout), std::fprintf(stderr, "(b) trial %d: max |dAx| %.3e (at the walls' cells %.3e), max |Ax| %.3e\n", trial, max_diff, max_wall_diff,
                                             max_y);
        assert(max_y > 0 && rel <= 1e-5);
        out.operator_rel = std::max(out.operator_rel, rel);
    }

    // (h): A x = C sigma~ in double; J against the float solve's
    std::vector<double> b(cells.size(), 0.0);
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        b[wall_cells[w].first] += f.area * f.tau * sigma[w];
        b[wall_cells[w].second] -= f.area * f.tau * sigma[w];
    }
    const std::vector<double> x = SolveDouble(A, b, interior, out.cg_iters);
    double max_J = 0, max_dJ = 0;
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        const double Jd = kRho * f.tau * f.area * (x[wall_cells[w].second] - x[wall_cells[w].first]);
        max_J = std::max(max_J, std::abs(Jd)), max_dJ = std::max(max_dJ, std::abs(J[w] - Jd));
        out.sum_J += J[w], out.sum_J_double += Jd;
    }
    assert(std::isfinite(max_dJ) && max_J > 0);
    out.floor = max_dJ / max_J;
    return out;
}

// ------------------------------------------------------------------------------------------------------------ (c)

static double TestSign(double& sum_J) {
    air::AirSolver solver(MainScene(Static(), false, "c"));
    solver.begin_prescribed(0.0, kStep);
    const air::WallList walls = solver.walls();
    const std::vector<double> beta = DefaultBeta(walls, 1e4);
    const std::vector<double> sigma(walls.n, 1.0);
    std::vector<double> J(walls.n), nu(walls.n);
    air::SolveInfo info;
    solver.robin_solve(sigma.data(), beta.data(), J.data(), nu.data(), &info);
    assert(info.converged == 1);
    // the plate's normal is +z: every wall is a lower z face (tau = 1) and n_f . n = 1
    sum_J = 0;
    for (int w = 0; w < walls.n; ++w) {
        assert(walls.host_walls[w].axis == 2 && walls.host_walls[w].tau == 1.0);
        sum_J += J[w];
        assert(std::abs(nu[w] - 1.0) < 1e-2);   // nearly closed walls: nu close to sigma~
    }
    const double m_a = 0.579 * kRho * kPi / 4 * 0.1 * 0.1 * 0.1;   // the square plate's added mass, kg
    if (!(sum_J < -0.1 * m_a)) std::fflush(stdout), std::fprintf(stderr, "(c) sum J n.n %.6e kg m/s, -m_a v %.6e\n", sum_J, -m_a);
    assert(sum_J < -0.1 * m_a);
    return -sum_J / m_a;
}

// ------------------------------------------------------------------------------------------------------------ (d)

static void TestRepeatable(double& max_du) {
    {   // two Robin solves, the same inputs
        air::AirSolver solver(MainScene(Static(), false, "d"));
        solver.begin_prescribed(0.0, kStep);
        const air::WallList walls = solver.walls();
        const std::vector<double> beta = DefaultBeta(walls);
        Lcg rng(5);
        std::vector<double> sigma(walls.n);
        for (double& s : sigma) s = 1.0 + 0.5 * rng.next();
        std::vector<double> J1(walls.n), nu1(walls.n), J2(walls.n), nu2(walls.n);
        solver.robin_solve(sigma.data(), beta.data(), J1.data(), nu1.data(), nullptr);
        const std::vector<float> x1 = air::ReadLeafChannel(solver, 0);
        solver.robin_solve(sigma.data(), beta.data(), J2.data(), nu2.data(), nullptr);
        const std::vector<float> x2 = air::ReadLeafChannel(solver, 0);
        double max_x = 0, max_dx = 0;
        for (size_t i = 0; i < x1.size(); ++i) max_x = std::max(max_x, double(std::abs(x1[i]))), max_dx = std::max(max_dx, double(std::abs(x1[i] - x2[i])));
        assert(max_x > 0 && max_dx <= 1e-6 * max_x);
        assert(std::memcmp(J1.data(), J2.data(), J1.size() * sizeof(double)) == 0);
        assert(std::memcmp(nu1.data(), nu2.data(), nu1.size() * sizeof(double)) == 0);
    }
    // the box with z+ open, the plate rising: commit after three sweeps equals commit after none
    std::vector<float> u[2][3];
    std::vector<double> J_c[2];
    std::vector<air::LeafCell> cells[2];
    for (int run = 0; run < 2; ++run) {
        air::AirSolver solver(MainScene(Rising(0.1), true, run ? "d_commit" : "d_sweeps"));
        const air::StepInfo step = solver.begin_prescribed(0.0, kStep);
        assert(step.n_components == 1 && step.n_pockets == 0);
        const air::WallList walls = solver.walls();
        const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
        assert(int(nv.size()) == walls.n);
        std::vector<double> w_c(walls.n);
        for (int w = 0; w < walls.n; ++w) w_c[w] = walls.host_walls[w].tau * nv[w], assert(std::abs(nv[w] - 0.1) < 1e-12);
        if (run == 0) {
            const std::vector<double> beta = DefaultBeta(walls);
            for (int sweep = 0; sweep < 3; ++sweep) solver.robin_solve(nv.data(), beta.data(), nullptr, nullptr, nullptr);
        }
        J_c[run].resize(walls.n);
        const air::CommitInfo commit = solver.commit(w_c.data(), J_c[run].data());
        assert(commit.solve.converged == 1 && commit.leak_sum_m3 == 0 && commit.leak_max_m3 == 0);
        cells[run] = air::LeafCells(solver);
        for (int a = 0; a < 3; ++a) u[run][a] = air::ReadLeafChannel(solver, 6 + a);
    }
    assert(cells[0].size() == cells[1].size());
    for (size_t i = 0; i < cells[0].size(); ++i)
        assert(cells[0][i].level == cells[1][i].level && cells[0][i].type == cells[1][i].type &&
               std::memcmp(cells[0][i].ijk, cells[1][i].ijk, sizeof(cells[0][i].ijk)) == 0);
    double max_u = 0;
    max_du = 0;
    for (int a = 0; a < 3; ++a)
        for (size_t i = 0; i < u[0][a].size(); ++i)
            max_u = std::max(max_u, double(std::abs(u[1][a][i]))), max_du = std::max(max_du, double(std::abs(u[0][a][i] - u[1][a][i])));
    if (!(max_du <= 1e-6 * max_u)) std::fflush(stdout), std::fprintf(stderr, "(d) commit after 3 sweeps and after 0: max |du| %.3e, max |u| %.3e\n", max_du, max_u);
    assert(max_u > 0 && max_du <= 1e-6 * max_u);
    assert(J_c[0].size() == J_c[1].size() && std::memcmp(J_c[0].data(), J_c[1].data(), J_c[0].size() * sizeof(double)) == 0);
    max_du /= max_u;
}

// ------------------------------------------------------------------------------------------------------------ (e)

struct PocketResult {
    int robin_iters = 0, commit_iters = 0;
    double level_rel = 0;   // max over the pockets of |mean of x_c - saved mean| / |saved mean|
    double union_rel = 0;   // |mean of x over the two components| / max |x| after the Robin solve
};

// the 90 cm plate at z = 0.3 m: rising at 0.1 m/s (hinged false), or hinged about the line y = 0, z = 0.3 m (outside the
// fluid) turning at 0.2 rad/s, its normal speed 0.2 y m/s, 0.1 m/s on average over the walls (hinged true)
static PocketResult TestPocketLevel(bool closed, bool hinged) {
    PocketResult out;
    const double c[3] = {0.5, 0.5, 0.3};
    const json motion = hinged ? json{{"type", "rotate"}, {"axis", {1.0, 0.0, 0.0}}, {"point", {0.5, 0.0, 0.3}}, {"rate", 0.2}} : Rising(0.1);
    const std::string tag = std::string("e_") + (closed ? "closed" : "open") + (hinged ? "_hinged" : "_rising");
    air::AirSolver solver(PlateScene(kPlate90, 1.0, c, 5, !closed, motion, tag));
    const air::StepInfo step = solver.begin_prescribed(0.0, kStep);
    assert(step.n_components == 2 && step.n_pockets == (closed ? 2 : 1));
    const air::WallList walls = solver.walls();
    assert(walls.n == 224 * 224);   // the fluid's cross-section in cells of level 5
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    std::vector<double> w_c(walls.n);
    double flux = 0;   // the walls' flux out of the air below the plate (every wall's c- is below it: s = +1)
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        assert(f.axis == 2 && f.tau == 1.0);
        w_c[w] = f.tau * nv[w];
        flux += f.area * w_c[w];
    }
    assert(std::abs(flux - 0.875 * 0.875 * 0.1) <= 1e-6 * flux);   // A_W times the mean normal speed, 0.1 m/s

    // no level yet: commit refuses
    bool threw = false;
    try {
        solver.commit(w_c.data(), nullptr);
    } catch (const std::logic_error& e) {
        threw = Contains(e.what(), "pocket level undefined");
    }
    assert(threw);

    // the Robin solve saves each component's mean of x
    const std::vector<double> beta = DefaultBeta(walls);
    air::SolveInfo info;
    solver.robin_solve(nv.data(), beta.data(), nullptr, nullptr, &info);
    if (!info.converged)
        std::fflush(stdout), std::fprintf(stderr, "(e) %s: the Robin solve: %d iterations, residual %.3e\n", tag.c_str(), info.iters, info.residual);
    assert(info.converged == 1);
    out.robin_iters = info.iters;
    const std::vector<air::Component> robin = Components(solver);
    assert(robin.size() == 2);
    std::vector<double> max_x;
    const std::vector<double> x_means = HostMeans(solver, air::ReadLeafChannel(solver, 0), 2, &max_x);
    for (int k = 0; k < 2; ++k) assert(std::abs(robin[k].mean_x - x_means[k]) <= 1e-9 * std::abs(x_means[k]));
    // the recentring groups (S2 section 4.4, CM section 7.3's amendment): the plate's Robin walls join its two components into
    // one group. Closed, the group has no open component and is recentred as one unit: its constant is a null vector of the
    // operator, and its mean of x over both components' cells is 0 (the saved levels with it); with z+ open the group holds
    // the open component and is not recentred
    const std::vector<std::pair<int, int>> groups = air::RecentreGroups(solver);
    assert(groups.size() == 2 && groups[0].second == groups[1].second);
    const double cells = double(robin[0].cells) + double(robin[1].cells), largest = std::max(max_x[0], max_x[1]);
    const double union_mean = (robin[0].cells * x_means[0] + robin[1].cells * x_means[1]) / cells;
    const double saved_union = (robin[0].cells * robin[0].mean_x + robin[1].cells * robin[1].mean_x) / cells;
    out.union_rel = std::abs(union_mean) / largest;
    if (closed) {
        if (!(std::abs(union_mean) <= 1e-6 * largest && std::abs(saved_union) <= 1e-6 * largest))
            std::fflush(stdout), std::fprintf(stderr, "(e) %s: the group's mean of x %.6e, of the saved levels %.6e, max |x| %.6e\n", tag.c_str(), union_mean,
                                             saved_union, largest);
        assert(groups[0].first == 1 && groups[1].first == 1);
        assert(std::abs(union_mean) <= 1e-6 * largest && std::abs(saved_union) <= 1e-6 * largest);
        assert(std::abs(robin[0].mean_x) > 1e-3 * largest && std::abs(robin[1].mean_x) > 1e-3 * largest);   // two levels, not one
    } else {
        assert(groups[0].first == 0 && groups[1].first == 0);
        if (!hinged) {   // the level of the sheet's inertia: the pocket keeps its volume, nu = 0, so J = -beta sigma~ and x- - x+ = sigma_s v / rho
            const double level = kSigma * 0.1 / kRho;
            for (int k = 0; k < 2; ++k)
                if (!robin[k].open) assert(std::abs(robin[k].mean_x - level) <= 1e-3 * level);
        }
    }

    // the commit: each pocket's net flux removed, the leak h |Q_P| per pocket, its committed x at the saved level
    std::vector<double> J_c(walls.n);
    const air::CommitInfo commit = solver.commit(w_c.data(), J_c.data());
    if (!commit.solve.converged)
        std::fflush(stdout), std::fprintf(stderr, "(e) %s: the commit's solve: %d iterations, residual %.3e\n", tag.c_str(), commit.solve.iters,
                                         commit.solve.residual);
    assert(commit.solve.converged == 1);
    out.commit_iters = commit.solve.iters;
    // rising, the correction cancels the datum exactly: b = 0, no iteration; hinged, a linear datum of zero mean is left
    assert(hinged ? commit.solve.iters > 0 : commit.solve.iters == 0);
    const double leak = kStep * flux;
    if (!(std::abs(commit.leak_max_m3 - leak) <= 1e-9 * leak))
        std::fflush(stdout), std::fprintf(stderr, "(e) %s: leak sum %.12e max %.12e, h |Q| %.12e\n", tag.c_str(), commit.leak_sum_m3, commit.leak_max_m3, leak);
    assert(std::abs(commit.leak_max_m3 - leak) <= 1e-9 * leak);
    assert(std::abs(commit.leak_sum_m3 - (closed ? 2 : 1) * leak) <= 1e-9 * leak);
    const std::vector<air::Component> after = Components(solver);
    std::vector<double> max_xc;
    const std::vector<double> xc_means = HostMeans(solver, air::ReadLeafChannel(solver, 4), 2, &max_xc);
    int pockets = 0;
    for (int k = 0; k < 2; ++k) {
        if (after[k].open) continue;
        ++pockets;
        assert(std::abs(after[k].Q) <= 1e-12 * flux);   // no net flux after the correction
        const double rel = std::abs(xc_means[k] - robin[k].mean_x) / std::abs(robin[k].mean_x);
        if (!(rel <= 1e-5))
            std::fflush(stdout), std::fprintf(stderr, "(e) %s, pocket %d: mean of x_c %.9e, saved %.9e, max |x_c| %.3e\n", tag.c_str(), k, xc_means[k], robin[k].mean_x,
                                             max_xc[k]);
        assert(robin[k].mean_x != 0 && rel <= 1e-5);
        out.level_rel = std::max(out.level_rel, rel);
    }
    assert(pockets == (closed ? 2 : 1));
    return out;
}

// the solids' flux into a pocket: a known 90 cm plate at z = 0.2 m rising at 0.1 m/s; with interface true also the static
// interface plate at z = 0.3 m and the z- and z+ sides open, else a closed box. Returns the leak of the commit
static double TestSolidInflow(bool interface) {
    const double low[3] = {0.5, 0.5, 0.2}, high[3] = {0.5, 0.5, 0.3};
    json sheets = json::array({json{{"mesh", WritePlate(kPlate90, 1.0, low, interface ? "e_solid_low.obj" : "e_sealed_low.obj").string()},
                                    {"known", true},
                                    {"motion", Rising(0.1)}}});
    if (interface) sheets.push_back({{"mesh", WritePlate(kPlate90, 1.0, high, "e_solid_high.obj").string()}, {"sigma_s", kSigma}, {"motion", Static()}});
    json scene = PlateScene(kPlate90, 1.0, high, 5, false, Static(), interface ? "e_solid" : "e_sealed");
    scene["scene"]["box"]["sheets"] = sheets;
    if (interface) scene["scene"]["box"]["boundary"]["z-"] = "open", scene["scene"]["box"]["boundary"]["z+"] = "open";
    air::AirSolver solver(scene);
    if (!interface) {   // the solid plate seals the air below it, a pocket without a wall that it pumps out of
        bool threw = false;
        try {
            solver.step_prescribed(0.0, kStep);
        } catch (const std::runtime_error& e) {
            threw = Contains(e.what(), "scene error: sealed group with net inflow");
            if (!threw) std::fflush(stdout), std::fprintf(stderr, "(e) the sealed solid: %s\n", e.what());
        }
        assert(threw);
        return 0;
    }
    const air::StepInfo step = solver.begin_prescribed(0.0, kStep);
    assert(step.n_components == 3 && step.n_pockets == 1);   // open below the solid plate and above the interface plate
    const air::WallList walls = solver.walls();
    assert(walls.n == 224 * 224);   // the interface plate's; the solid plate's crossings are solid faces
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver), beta = DefaultBeta(walls);
    for (double v : nv) assert(v == 0);   // the interface plate is at rest
    air::SolveInfo info;
    solver.robin_solve(nv.data(), beta.data(), nullptr, nullptr, &info);
    assert(info.converged == 1);
    // the pocket's Q of the Robin solve: the solid plate's inflow A v (its walls carry the datum 0), v as the solid faces
    // hold it, a float
    const double inflow = 0.875 * 0.875 * double(0.1f);
    std::vector<air::Component> comp = Components(solver);
    int pocket = -1;
    for (int k = 0; k < int(comp.size()); ++k)
        if (!comp[k].open) pocket = k;
    if (!(pocket >= 0 && std::abs(comp[pocket].Q + inflow) <= 1e-9 * inflow))
        for (size_t k = 0; k < comp.size(); ++k)
            std::fflush(stdout), std::fprintf(stderr, "(e) the solid's inflow: component %d open %d cells %d A_W %.9e Q %.12e (-A v %.12e)\n", int(k),
                                             comp[k].open, comp[k].cells, comp[k].area_W, comp[k].Q, -inflow);
    assert(pocket >= 0 && std::abs(comp[pocket].Q + inflow) <= 1e-9 * inflow);
    const std::vector<double> w_c(walls.n, 0.0);
    const air::CommitInfo commit = solver.commit(w_c.data(), nullptr);
    assert(commit.solve.converged == 1);
    if (!(std::abs(commit.leak_sum_m3 - kStep * inflow) <= 1e-9 * kStep * inflow))
        std::fflush(stdout), std::fprintf(stderr, "(e) the solid's inflow: leak %.12e, h A v %.12e\n", commit.leak_sum_m3, kStep * inflow);
    assert(std::abs(commit.leak_sum_m3 - kStep * inflow) <= 1e-9 * kStep * inflow && commit.leak_max_m3 == commit.leak_sum_m3);
    comp = Components(solver);
    assert(std::abs(comp[pocket].Q) <= 1e-12 * inflow);   // the walls take the solid's inflow
    return commit.leak_sum_m3;
}

// ------------------------------------------------------------------------------------------------------------ (f)

static void TestMissingSigma() {
    const double c[3] = {0.5, 0.5, 0.3};
    bool threw = false;
    try {
        air::AirSolver solver(PlateScene(kPlate90, 1.0, c, 5, false, Static(), "f", true));
    } catch (const std::runtime_error& e) {
        threw = Contains(e.what(), "sigma_s") && Contains(e.what(), "required");
        if (!threw) std::fflush(stdout), std::fprintf(stderr, "(f) the message: %s\n", e.what());
    }
    assert(threw);
}

// ------------------------------------------------------------------------------------------------------------ (g)

static int TestWarmStart(double& rel) {
    {   // the first step: no commit before, zeros
        air::AirSolver solver(MainScene(Rising(0.1), false, "g0"));
        solver.begin_prescribed(0.0, kStep);
        const air::WallList walls = solver.walls();
        std::vector<double> J0(walls.n, 1.0);
        solver.warm_start_J(J0.data());
        for (double j : J0) assert(j == 0);
    }
    air::AirSolver solver(MainScene(Rising(0.1), false, "g"));
    solver.step_prescribed(0.0, kStep);
    const std::vector<double> J_c = air::LastCommitJ(solver);
    const air::WallList walls1 = solver.walls();
    assert(int(J_c.size()) == walls1.n && MaxAbs(J_c) > 0);
    // each wall by its owner's level and global index and its axis
    auto owners = [&](std::vector<std::tuple<int, int, int, int, int>>& keys) {
        const std::vector<air::LeafCell> cells = air::LeafCells(solver);
        const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
        const air::WallList walls = solver.walls();
        keys.clear();
        for (int w = 0; w < walls.n; ++w) {
            const air::LeafCell& c = cells[sides[w].second];
            keys.emplace_back(c.level, c.ijk[0], c.ijk[1], c.ijk[2], walls.host_walls[w].axis);
        }
    };
    std::vector<std::tuple<int, int, int, int, int>> keys1, keys2;
    owners(keys1);
    std::vector<std::tuple<int, int, int, int, int>> sorted1 = keys1;
    std::sort(sorted1.begin(), sorted1.end());

    solver.begin_prescribed(kStep, kStep);
    const air::WallList walls2 = solver.walls();
    std::vector<double> J0(walls2.n);
    solver.warm_start_J(J0.data());
    owners(keys2);
    int same = 0;
    double max_diff = 0;
    for (int w = 0; w < walls2.n; ++w) {
        assert(std::isfinite(J0[w]));
        const auto it = std::lower_bound(sorted1.begin(), sorted1.end(), keys2[w]);
        if (it == sorted1.end() || *it != keys2[w]) continue;
        const int w1 = int(std::find(keys1.begin(), keys1.end(), keys2[w]) - keys1.begin());
        ++same;
        max_diff = std::max(max_diff, std::abs(J0[w] - J_c[w1]));
    }
    rel = max_diff / MaxAbs(J_c);
    if (!(rel <= 1e-6)) std::fflush(stdout), std::fprintf(stderr, "(g) %d walls kept: max |J0 - J_c| %.3e, max |J_c| %.3e\n", same, max_diff, MaxAbs(J_c));
    assert(same == walls2.n && same == walls1.n);   // 0.5 mm per step: every wall stays on its face
    assert(rel <= 1e-6);
    return same;
}

// ------------------------------------------------------------------------------------------------------------ (i)

struct TinyResult {
    int robin_iters[4] = {0, 0, 0, 0};   // sigma~ of 1, 1e-17 m/s, and the same with a random sign per wall
    int commit_iters[2] = {0, 0};        // w_c of tau, 1e-17 tau m/s
    double robin_ratio = 0, commit_ratio = 0;   // max |J| at 1e-17 m/s over max |J| at 1 m/s (uniform sigma~, w_c)
};

// max |a - s b| / (s max |b|)
static double LinearityError(const std::vector<double>& a, const std::vector<double>& b, double s) {
    double diff = 0;
    for (size_t i = 0; i < a.size(); ++i) diff = std::max(diff, std::abs(a[i] - s * b[i]));
    return diff / (s * MaxAbs(b));
}

// a near-zero right-hand side: the main scene with z+ open and the plate at rest (no pocket, u* = 0). One solver runs
// robin_solve with sigma~ = 1 m/s, 1e-17 m/s, and the two again with a random sign per wall, then commits w_c = 1e-17 tau
// m/s; a second solver run alike commits w_c = tau m/s. J at 1e-17 must be 1e-17 times J at 1 (the problem is linear)
static TinyResult TestTinyRhs() {
    TinyResult out;
    constexpr double kTiny = 1e-17;
    std::vector<double> J[4], J_c[2];
    air::SolveInfo robin[4];
    air::CommitInfo commit[2];
    for (int run = 0; run < 2; ++run) {
        air::AirSolver solver(MainScene(Static(), true, run ? "i_one" : "i_tiny"));
        solver.begin_prescribed(0.0, kStep);
        const air::WallList walls = solver.walls();
        const std::vector<double> beta = DefaultBeta(walls);
        if (run == 0)
            for (int k = 0; k < 4; ++k) {
                Lcg rng(99);
                std::vector<double> sigma(walls.n, (k & 1) ? kTiny : 1.0);
                if (k >= 2)
                    for (double& v : sigma) v *= rng.next() < 0 ? -1.0 : 1.0;
                J[k].resize(walls.n);
                solver.robin_solve(sigma.data(), beta.data(), J[k].data(), nullptr, &robin[k]);
            }
        const int c = run ? 0 : 1;   // commit 0 at tau m/s, commit 1 at 1e-17 tau m/s
        std::vector<double> w_c(walls.n);
        for (int w = 0; w < walls.n; ++w) w_c[w] = walls.host_walls[w].tau * (c ? kTiny : 1.0);
        J_c[c].resize(walls.n);
        commit[c] = solver.commit(w_c.data(), J_c[c].data());
    }
    for (int k = 0; k < 4; ++k) out.robin_iters[k] = robin[k].iters;
    for (int c = 0; c < 2; ++c) out.commit_iters[c] = commit[c].solve.iters;
    out.robin_ratio = MaxAbs(J[1]) / MaxAbs(J[0]);
    out.commit_ratio = MaxAbs(J_c[1]) / MaxAbs(J_c[0]);
    const double lin[3] = {LinearityError(J[1], J[0], kTiny), LinearityError(J[3], J[2], kTiny), LinearityError(J_c[1], J_c[0], kTiny)};
    std::fflush(stdout);
    for (int k = 0; k < 4; k += 2)
        std::fprintf(stderr, "(i) robin_solve, %s: %d iterations (residual %.3e, converged %d) at 1 m/s, %d (residual %.3e, converged %d) at 1e-17 m/s, "
                             "J linear within %.3e\n",
                     k ? "random signs" : "uniform", robin[k].iters, robin[k].residual, robin[k].converged, robin[k + 1].iters, robin[k + 1].residual,
                     robin[k + 1].converged, lin[k / 2]);
    std::fprintf(stderr, "(i) commit: %d iterations (residual %.3e, converged %d) at 1 m/s, %d (residual %.3e, converged %d) at 1e-17 m/s, J_c linear "
                         "within %.3e\n",
                 commit[0].solve.iters, commit[0].solve.residual, commit[0].solve.converged, commit[1].solve.iters, commit[1].solve.residual,
                 commit[1].solve.converged, lin[2]);
    for (int k = 0; k < 4; ++k) {
        assert(robin[k].converged == 1 && MaxAbs(J[k]) > 0);
        for (double j : J[k]) assert(std::isfinite(j));
    }
    for (int c = 0; c < 2; ++c) {
        assert(commit[c].solve.converged == 1 && MaxAbs(J_c[c]) > 0);
        for (double j : J_c[c]) assert(std::isfinite(j));
    }
    assert(out.robin_ratio <= 1e-9 && out.commit_ratio <= 1e-9);
    for (double e : lin) assert(e <= 1e-5);   // J(1e-17) = 1e-17 J(1), to the float datum's rounding
    for (int k = 0; k < 4; k += 2) assert(std::abs(robin[k + 1].iters - robin[k].iters) <= 2);
    assert(std::abs(commit[1].solve.iters - commit[0].solve.iters) <= 2);
    return out;
}

struct ScalingResult {
    int iters[4] = {0, 0, 0, 0};          // b of order 1, 1e-3, 1e3, 1e-20 through solve
    int upstream_iters = 0;               // b of order 1e-20 through upstream's PCG alone
    bool upstream_converged = false;
    double tiny_linearity = 0, upstream_linearity = 0;   // max |x - 1e-20 x(1)| / (1e-20 max |x(1)|), solve's and upstream's
};

// the scaling is exact (GMGSolver::solve): on the main scene (closed, its pocket recentred) a random b on the INTERIOR cells
// of order 1, 1e-3 and 1e3 gives the same x bit for bit through solve (which scales the last two by 2^10 and 2^-10) and
// through upstream's PCG alone (GMGSolver::solvePcg); at 1e-20, solve's x is 1e-20 times the x of order 1 (the problem is
// linear), where upstream's PCG alone gets the float products of its dot products subnormal (reported)
static ScalingResult TestScalingExact() {
    ScalingResult out;
    air::AirSolver solver(MainScene(Static(), false, "i_exact"));
    solver.begin_prescribed(0.0, kStep);
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    Lcg rng(31);
    std::vector<double> b(cells.size(), 0.0);
    for (size_t i = 0; i < cells.size(); ++i)
        if (cells[i].type & kInterior) b[i] = rng.next();
    const double scales[4] = {1.0, 1e-3, 1e3, 1e-20};
    std::vector<float> x_one;
    for (int k = 0; k < 4; ++k) {
        std::vector<float> bs(b.size());
        for (size_t i = 0; i < b.size(); ++i) bs[i] = float(b[i] * scales[k]);
        int iters = 0, iters_up = 0;
        bool converged = false, converged_up = false;
        const std::vector<float> x = air::SolvePoisson(solver, bs, iters, converged);
        const std::vector<float> x_up = air::SolvePoisson(solver, bs, iters_up, converged_up, true);
        assert(converged && iters > 0);
        out.iters[k] = iters;
        if (k == 0) x_one = x;
        if (k < 3) {   // the same bits with and without the scaling
            if (!(iters_up == iters && std::memcmp(x.data(), x_up.data(), x.size() * sizeof(float)) == 0))
                std::fflush(stdout), std::fprintf(stderr, "(i) b of order %g: solve %d iterations, upstream's PCG %d, x %s\n", scales[k], iters, iters_up,
                                                 std::memcmp(x.data(), x_up.data(), x.size() * sizeof(float)) == 0 ? "identical" : "different");
            assert(converged_up && iters_up == iters && std::memcmp(x.data(), x_up.data(), x.size() * sizeof(float)) == 0);
        } else {
            double diff = 0, diff_up = 0, largest = 0;
            for (size_t i = 0; i < x.size(); ++i) {
                diff = std::max(diff, std::abs(double(x[i]) - 1e-20 * x_one[i]));
                diff_up = std::max(diff_up, std::abs(double(x_up[i]) - 1e-20 * x_one[i]));
                largest = std::max(largest, double(std::abs(x_one[i])));
            }
            out.tiny_linearity = diff / (1e-20 * largest);
            out.upstream_linearity = diff_up / (1e-20 * largest);
            out.upstream_iters = iters_up;
            out.upstream_converged = converged_up;
            assert(out.tiny_linearity <= 1e-5 && std::abs(iters - out.iters[0]) <= 2);
        }
    }
    return out;
}

int main() {
    const TinyResult tiny = TestTinyRhs();
    const ScalingResult exact = TestScalingExact();
    const double adjoint = TestAdjoint();
    const DenseResult dense = TestDense();
    double sum_J = 0;
    const double added_mass = TestSign(sum_J);
    double commit_du = 0;
    TestRepeatable(commit_du);
    const PocketResult rising = TestPocketLevel(false, false), open = TestPocketLevel(false, true), closed = TestPocketLevel(true, true);
    const double solid_leak = TestSolidInflow(true);
    TestSolidInflow(false);
    TestMissingSigma();
    double warm = 0;
    const int warm_walls = TestWarmStart(warm);
    std::printf("test_air_robin: OK ((a) <C nu, q> - <nu, C^T q> %.2e of the absolute terms; (b) %d leaf cells, %d walls: the Robin operator within "
                "%.2e of the assembly in double; (c) sum J n.n %.4e kg m/s at 1 m/s, %.3f x the added mass; (d) x, J and nu repeat bit for bit, the "
                "commit after 3 sweeps within %.1e of the commit after none; (e) the pocket level within %.1e (rising, open: Robin solve %d iterations, "
                "commit %d), %.1e (hinged, open: %d, %d) and %.1e (hinged, sealed: %d, %d; the group's mean of x %.1e of max |x|), a solid's "
                "inflow through the walls (leak %.4e m^3) "
                "and the sealed solid refused; (f) sigma_s required; (g) the warm start equals J_c on %d "
                "walls within %.1e; (h) the float floor max |dJ| / max |J| = %.3e (the float solve %d iterations, the double one %d; sum J %.6e "
                "and %.6e kg m/s); (i) at 1e-17 m/s the Robin solve takes %d iterations (%d at 1 m/s) and the commit %d (%d), max |J| %.2e and "
                "%.2e of 1 m/s's; with random signs %d iterations (%d); a b of order 1e-3 and 1e3 solved as upstream's PCG alone solves it, bit for "
                "bit, in %d and %d iterations, and of order 1e-20 in %d (x linear within %.1e; upstream's PCG alone: %d iterations, %s, x off by %.1e))\n",
                adjoint, dense.cells, dense.walls, dense.operator_rel, sum_J, added_mass, commit_du, rising.level_rel, rising.robin_iters, rising.commit_iters,
                open.level_rel, open.robin_iters, open.commit_iters, closed.level_rel, closed.robin_iters, closed.commit_iters, closed.union_rel, solid_leak,
                warm_walls, warm,
                dense.floor, dense.iters, dense.cg_iters, dense.sum_J, dense.sum_J_double, tiny.robin_iters[1], tiny.robin_iters[0], tiny.commit_iters[1],
                tiny.commit_iters[0], tiny.robin_ratio, tiny.commit_ratio, tiny.robin_iters[3], tiny.robin_iters[2], exact.iters[1], exact.iters[2],
                exact.iters[3], exact.tiny_linearity, exact.upstream_iters, exact.upstream_converged ? "converged" : "not converged", exact.upstream_linearity);
    return 0;
}
