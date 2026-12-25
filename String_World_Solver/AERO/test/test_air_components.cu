// Components of the fluid cells (S2 P6, sections 4.4, 7 test 5; src/air/components.h)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The sheet scenes are a closed 1 m box (coarse_level 1: its NEUMANN layers are 6.25 cm thick, so the fluid spans
// [0.0625, 0.9375] m along each axis) without flow, fine_level 5 (dx_5 = 1/256 m), with interface plates (sigma_s 0.08)
// at z = 0.2 m and 0.3 m given as the scene's sheets; one step through AirSolver::step_prescribed, whose begin_step
// labels the new grid. (The plan's 0.5 m box: a box scene's domain is whole metres, so the box is 1 m and the plate that
// spans it 0.9 m, asset/air/plate_90x90.obj from tool/gen_air_assets.py.)
// (a) two 20 x 20 cm plates (plate_10x10.obj scaled by 2), 52 x 52 walls each: the air connects around their edges, so
//     one component, a pocket (open 0) holding every INTERIOR leaf cell; every wall has both sides in it (s = 0, CM
//     section 3.6), so A_W (CM section 5.5's G_PP) is 0 and area_internal the walls' area; no shared area; every wall's
//     two cells in it; StepInfo's counts;
// (b) two 90 x 90 cm plates, which reach into the NEUMANN layers on all four sides: three stacked components, every
//     INTERIOR leaf cell labelled by its centre's height (below 0.2 m, between the plates, above 0.3 m), each one's
//     cells, all three pockets; each plate's 224^2 walls (the fluid's cross-section in cells of level 5) lie between
//     the component below it (c-) and the one above (c+); the shared areas (bottom, middle) and (middle, top) are each
//     the plate's area within the fluid, 0.875^2 m^2 (the staircase of an axis-aligned plate is the plate itself), A_W
//     that area for the bottom and the top and twice it for the middle, area_internal 0; labelling the grid again gives
//     the same labels and pass count;
// (c) (b) with the z+ side open: the top component touches the open layer: open = 1 and it comes first (component 0);
//     the two others are pockets. Also a box with z+ open and no sheet whose top 10 cm reach fine_level 3 at init (a
//     refine box with "initial"; the initial grid labelled by AirSolver::label_components): every cell with an open
//     face to the layer is of level 3, and the cells of levels 1 and 2 below get the open key only from finer
//     neighbours (across non-leaf tiles): one open component;
// (d) a sealed cell: test_air_fixes (b)'s six solid spheres around the cell (12, 12, 12) of level 2 (no sheet; the grid
//     after init, labelled by AirSolver::label_components): two components, the sealed cell alone in one (cells 1,
//     A_W 0, open 0). The projection's solver on a random b (per-component sums not 0): without the components the
//     global recentring leaves the sealed cell's residual (its row of the Laplacian is zero) and the solve does not
//     converge in 1000 iterations; with them the cell is recentred on its own and the solve converges, x finite;
// (e) the recentring (RecentrePerComponent) on (b)'s grid, channel 1 (the residual's) filled with a random field plus
//     a different offset per component on the INTERIOR cells: with all three flagged each component's mean is 0 to 1e-6
//     of its mean |value|; with only the middle one flagged its mean is 0 and every other cell is unchanged, bit for bit;
//     and the recentring is repeatable: labelling the grid again and recentring the same channel contents, five times,
//     gives the same per-component sums (double) and the same channel, bit for bit; a group of two components (S7 Task 9,
//     folded from Task 7b's review): every cell less its group's mean as the host forms it from the per-component sums in the
//     members' order, bit for bit.
#include "Common.h"   // json
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_components";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kPlate90 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_90x90.obj";
constexpr uint8_t kInterior = 0x2, kNeumann = 0x4;   // PoissonTile.h
constexpr double kStep = 1.0 / 200;
constexpr double kZ1 = 0.2, kZ2 = 0.3;       // the plates' heights (m)
constexpr double kFluidSide = 0.875;         // the fluid's side within the NEUMANN layers (m)

static double CellSize(int level) { return 0.125 / double(1 << level); }

// ------------------------------------------------------------------------------------------------ meshes and scenes

// the plate `asset` (centred at (0.5, 0.5, 0.5), normal +z) scaled about its centre by `scale` and moved to the height z,
// written as kOut / name; returns its path
static fs::path WritePlate(const fs::path& asset, double scale, double z, const std::string& name) {
    const air::ObjMesh mesh = air::ReadObj(asset.string());
    fs::create_directories(kOut);
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v)
        std::fprintf(f, "v %.17g %.17g %.17g\n", 0.5 + scale * (mesh.x[3 * v] - 0.5), 0.5 + scale * (mesh.x[3 * v + 1] - 0.5), z + scale * (mesh.x[3 * v + 2] - 0.5));
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

static json Sides(bool z_plus_open) {
    return {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", z_plus_open ? "open" : "neumann"}};
}

// a config with a 1 m box scene: `box` gets domain_tiles, inflow (0 unless given) and the box's other keys from the caller
static json Config(int fine_level, json box, const std::string& tag) {
    box["domain_tiles"] = {1, 1, 1};
    if (!box.contains("inflow_velocity")) box["inflow_velocity"] = {0.0, 0.0, 0.0};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

// the closed (or z+ open) box at fine_level 5 with two interface plates of `asset` scaled by `scale` at kZ1 and kZ2
static json PlateScene(const fs::path& asset, double scale, bool z_plus_open, const std::string& tag) {
    json sheets = json::array();
    for (double z : {kZ1, kZ2})
        sheets.push_back({{"mesh", WritePlate(asset, scale, z, tag + "_" + std::to_string(int(z * 10)) + ".obj").string()},
                          {"sigma_s", 0.08},
                          {"motion", {{"type", "static"}}}});
    return Config(5, {{"boundary", Sides(z_plus_open)}, {"rho", 1.2}, {"band_cells", 2}, {"sheets", sheets}}, tag);
}

static std::vector<air::Component> Components(air::AirSolver& solver) {
    std::vector<air::Component> comp(16);
    const int n = solver.components(comp.data(), int(comp.size()));
    assert(n <= int(comp.size()));
    comp.resize(n);
    return comp;
}

static double WallArea(const air::WallList& walls) {
    double area = 0;
    for (int w = 0; w < walls.n; ++w) area += walls.host_walls[w].area;
    return area;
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

static int TestAroundTheEdges() {
    air::AirSolver solver(PlateScene(kPlate10, 2.0, false, "a"));
    const air::StepInfo step = solver.step_prescribed(0.0, kStep).first;
    const air::WallList walls = solver.walls();
    assert(walls.n == 2 * 52 * 52);   // the cells whose centres lie over the plate, (0.4, 0.6) m: 52 per axis
    assert(step.n_components == 1 && step.n_pockets == 1);
    const std::vector<air::Component> comp = Components(solver);
    assert(comp.size() == 1);
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    assert(labels.size() == cells.size());
    int interior = 0;
    for (size_t i = 0; i < cells.size(); ++i) {
        if (cells[i].type & kInterior) {
            ++interior;
            assert(labels[i] == 0);
        } else {
            assert(labels[i] == air::kNoComponentLabel);
        }
    }
    const double area = WallArea(walls);
    if (comp[0].cells != interior || comp[0].open != 0 || comp[0].area_W != 0 || comp[0].area_internal != area)
        std::fflush(stdout), std::fprintf(stderr, "(a) cells %d (INTERIOR leaf cells %d), open %d, A_W %.17g, area_internal %.17g (walls' area %.17g)\n",
                                         comp[0].cells, interior, comp[0].open, comp[0].area_W, comp[0].area_internal, area);
    assert(comp[0].cells == interior && comp[0].open == 0);
    assert(comp[0].area_W == 0);               // no wall has exactly one side in the component
    assert(comp[0].area_internal == area);     // sums of dx_5^2 = 2^-16: exact
    assert(comp[0].Q == 0 && comp[0].mean_x == 0);
    assert(air::ComponentSharedAreas(solver).empty());
    const std::vector<std::pair<int, int>> sides = air::WallComponents(solver);
    assert(int(sides.size()) == walls.n);
    for (const auto& s : sides) assert(s.first == 0 && s.second == 0);
    return air::ComponentPasses(solver);
}

// ------------------------------------------------------------------------------------------------- (b), (c), (e)

// the components of the three layers of a cut box: the label of the cells below kZ1, between the plates, above kZ2
struct Layers {
    uint32_t label[3] = {air::kNoComponentLabel, air::kNoComponentLabel, air::kNoComponentLabel};
    int cells[3] = {0, 0, 0};
};

static Layers CheckLayers(air::AirSolver& solver, const char* what) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    assert(labels.size() == cells.size());
    Layers layers;
    int bad = 0;
    for (size_t i = 0; i < cells.size(); ++i) {
        if (!(cells[i].type & kInterior)) {
            assert(labels[i] == air::kNoComponentLabel);
            continue;
        }
        const double z = (cells[i].ijk[2] + 0.5) * CellSize(cells[i].level);
        const int layer = z < kZ1 ? 0 : (z < kZ2 ? 1 : 2);
        if (layers.label[layer] == air::kNoComponentLabel) layers.label[layer] = labels[i];
        if (labels[i] != layers.label[layer] && bad++ < 5)
            std::fflush(stdout), std::fprintf(stderr, "%s: cell (%d, %d, %d) of level %d, z %.6f m, label %u, its layer's %u\n", what, cells[i].ijk[0], cells[i].ijk[1],
                                             cells[i].ijk[2], cells[i].level, z, labels[i], layers.label[layer]);
        ++layers.cells[layer];
    }
    assert(bad == 0);
    assert(layers.label[0] != layers.label[1] && layers.label[1] != layers.label[2] && layers.label[0] != layers.label[2]);
    const std::vector<air::Component> comp = Components(solver);
    assert(comp.size() == 3);
    for (int layer = 0; layer < 3; ++layer) assert(layers.label[layer] < 3 && comp[layers.label[layer]].cells == layers.cells[layer]);
    return layers;
}

// (b): the closed box cut in three; returns the passes, and in ms the time of a labelling with its table
static int TestCutBox(air::AirSolver& solver, double& ms) {
    const air::StepInfo step = solver.step_prescribed(0.0, kStep).first;
    assert(step.n_components == 3 && step.n_pockets == 3);
    const Layers layers = CheckLayers(solver, "(b)");
    const std::vector<air::Component> comp = Components(solver);
    for (const air::Component& c : comp) assert(c.open == 0);

    const int per_plate = 224 * 224;   // the fluid's cross-section, 0.875 m, in cells of level 5
    const double plate_area = kFluidSide * kFluidSide;
    const air::WallList walls = solver.walls();
    assert(walls.n == 2 * per_plate);
    const std::vector<std::pair<int, int>> sides = air::WallComponents(solver);
    assert(int(sides.size()) == walls.n);
    const int bottom = int(layers.label[0]), middle = int(layers.label[1]), top = int(layers.label[2]);
    int lower = 0, upper = 0;
    for (int w = 0; w < walls.n; ++w) {
        assert(walls.host_walls[w].axis == 2);
        if (sides[w] == std::make_pair(bottom, middle)) ++lower;        // the plate at kZ1: c- below it, c+ above
        else if (sides[w] == std::make_pair(middle, top)) ++upper;      // the plate at kZ2
        else assert(false);
    }
    assert(lower == per_plate && upper == per_plate);
    assert(WallArea(walls) == 2 * plate_area);   // 2 x 224^2 x 2^-16, exact

    // the shared areas: (bottom, middle) and (middle, top), each the plate's area within the fluid
    std::vector<std::tuple<int, int, double>> expected = {{std::min(bottom, middle), std::max(bottom, middle), plate_area},
                                                          {std::min(middle, top), std::max(middle, top), plate_area}};
    std::sort(expected.begin(), expected.end());
    const std::vector<std::tuple<int, int, double>> shared = air::ComponentSharedAreas(solver);
    assert(shared.size() == 2);
    for (int i = 0; i < 2; ++i) {
        assert(std::get<0>(shared[i]) == std::get<0>(expected[i]) && std::get<1>(shared[i]) == std::get<1>(expected[i]));
        assert(std::get<2>(shared[i]) == plate_area);   // 224^2 x 2^-16 = 0.765625, exact
    }
    assert(comp[bottom].area_W == plate_area && comp[top].area_W == plate_area && comp[middle].area_W == 2 * plate_area);
    for (const air::Component& c : comp) assert(c.area_internal == 0);   // every wall between two components

    // the labelling is deterministic: again on the same grid, the same labels in as many passes
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    const int passes = air::ComponentPasses(solver);
    const auto start = std::chrono::steady_clock::now();
    solver.label_components();
    ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    assert(air::ComponentLabels(solver) == labels && air::ComponentPasses(solver) == passes);
    return passes;
}

// (c): the top layer reaches the open z+ side
static int TestOpenSide() {
    air::AirSolver solver(PlateScene(kPlate90, 1.0, true, "c"));
    const air::StepInfo step = solver.step_prescribed(0.0, kStep).first;
    assert(step.n_components == 3 && step.n_pockets == 2);
    const Layers layers = CheckLayers(solver, "(c)");
    const std::vector<air::Component> comp = Components(solver);
    assert(layers.label[2] == 0);   // the open component comes first
    assert(comp[0].open == 1 && comp[1].open == 0 && comp[2].open == 0);
    return air::ComponentPasses(solver);
}

// (c), the second scene: the open key reaches coarse cells from finer ones
static void TestOpenThroughFinerCells() {
    air::AirSolver solver(Config(3, {{"boundary", Sides(true)}, {"refine", {{"boxes", {{{"min", {0.0, 0.0, 0.9}}, {"max", {1.0, 1.0, 1.0}}}}}, {"initial", true}}}},
                                 "c_refine"));
    solver.label_components();
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    int per_level[4] = {0, 0, 0, 0}, below_layer_fine = 0, below_layer = 0;
    for (const air::LeafCell& c : cells) {
        if (!(c.type & kInterior)) continue;
        assert(c.level >= 1 && c.level <= 3);
        ++per_level[c.level];
        const double top = (c.ijk[2] + 1) * CellSize(c.level);   // the cell's upper face; the open layer starts at 0.9375 m
        if (top == 0.9375) ++below_layer, below_layer_fine += c.level == 3;
    }
    assert(per_level[1] > 0 && per_level[2] > 0 && per_level[3] > 0 && below_layer > 0 && below_layer_fine == below_layer);
    const std::vector<air::Component> comp = Components(solver);
    assert(comp.size() == 1 && comp[0].open == 1 && comp[0].cells == per_level[1] + per_level[2] + per_level[3]);
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    for (size_t i = 0; i < cells.size(); ++i) assert(labels[i] == ((cells[i].type & kInterior) ? 0u : air::kNoComponentLabel));
}

// (e): RecentrePerComponent on (b)'s grid
static void TestRecentring(air::AirSolver& solver) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    const double offset[3] = {0.5, -0.25, 2.0};   // per component: a mean far from 0
    Lcg rng(20261005);
    std::vector<float> values(cells.size(), 0.f);
    for (size_t i = 0; i < cells.size(); ++i)
        if (labels[i] != air::kNoComponentLabel) values[i] = float(rng.next() + offset[labels[i]]);
    // per component: the mean of the INTERIOR cells' values and of their magnitudes
    auto means = [&](const std::vector<float>& v, double mean[3], double magnitude[3]) {
        double sum[3] = {0, 0, 0}, abs_sum[3] = {0, 0, 0};
        int count[3] = {0, 0, 0};
        for (size_t i = 0; i < cells.size(); ++i)
            if (labels[i] != air::kNoComponentLabel) sum[labels[i]] += v[i], abs_sum[labels[i]] += std::abs(v[i]), ++count[labels[i]];
        for (int k = 0; k < 3; ++k) mean[k] = sum[k] / count[k], magnitude[k] = abs_sum[k] / count[k];
    };
    double mean_before[3], magnitude_before[3];
    means(values, mean_before, magnitude_before);
    for (int k = 0; k < 3; ++k) assert(std::abs(mean_before[k] - offset[k]) < 0.05);

    // all three flagged
    std::vector<double> sums;
    const std::vector<float> all = air::RecentreComponents(solver, 1, values, {1, 1, 1}, &sums);
    assert(sums.size() == 3);
    double mean[3], magnitude[3];
    means(all, mean, magnitude);
    for (int k = 0; k < 3; ++k) {
        if (!(std::abs(mean[k]) <= 1e-6 * magnitude_before[k]))
            std::fflush(stdout), std::fprintf(stderr, "(e) all flagged: component %d's mean %.3e, mean |value| %.3e\n", k, mean[k], magnitude_before[k]);
        assert(std::abs(mean[k]) <= 1e-6 * magnitude_before[k]);
    }
    for (size_t i = 0; i < cells.size(); ++i)
        if (labels[i] == air::kNoComponentLabel) assert(all[i] == 0.f);   // only INTERIOR cells move

    // repeatable: the labelling and the recentring again from the same channel contents give the same bits
    int differ = 0;
    for (int run = 0; run < 5; ++run) {
        solver.label_components();
        std::vector<double> again_sums;
        const std::vector<float> again = air::RecentreComponents(solver, 1, values, {1, 1, 1}, &again_sums);
        const bool same = again_sums.size() == sums.size() && std::memcmp(again_sums.data(), sums.data(), sums.size() * sizeof(double)) == 0 &&
                          again.size() == all.size() && std::memcmp(again.data(), all.data(), all.size() * sizeof(float)) == 0;
        if (!same) {
            ++differ;
            std::fflush(stdout), std::fprintf(stderr, "(e) run %d: sums %.17g %.17g %.17g, first %.17g %.17g %.17g\n", run, again_sums[0], again_sums[1],
                                             again_sums[2], sums[0], sums[1], sums[2]);
        }
    }
    assert(differ == 0);

    // only the middle one (the component of the layer between the plates) flagged
    const Layers layers = CheckLayers(solver, "(e)");
    const uint32_t middle = layers.label[1];
    std::vector<uint8_t> flags(3, 0);
    flags[middle] = 1;
    const std::vector<float> one = air::RecentreComponents(solver, 1, values, flags);
    means(one, mean, magnitude);
    assert(std::abs(mean[middle]) <= 1e-6 * magnitude_before[middle]);
    for (size_t i = 0; i < cells.size(); ++i)
        if (labels[i] != middle) assert(one[i] == values[i]);   // bit for bit

    // S7 Task 9, folded from Task 7b's review (Minor 5): a recentring group of two components (the bottom and the middle layers) and the
    // top alone, all flagged. Each cell less its group's mean, the mean being its members' sums (the device's fixed-order sums, returned)
    // added in the members' order (ascending) over their cells added alike - GroupMeansKernel's arithmetic, at 9360c7f launched over the
    // groups and since Task 7b's M-5 over the components' slots - and the float less the double rounded to float: bit for bit
    {
        const std::vector<air::Component> comp = Components(solver);
        const int lo = int(std::min(layers.label[0], layers.label[1])), hi = int(std::max(layers.label[0], layers.label[1]));
        std::vector<int> rep = {0, 1, 2};
        rep[size_t(hi)] = lo;
        std::vector<double> group_sums;
        const std::vector<float> grouped = air::RecentreComponents(solver, 1, values, {1, 1, 1}, &group_sums, &rep);
        assert(group_sums.size() == 3 && std::memcmp(group_sums.data(), sums.data(), 3 * sizeof(double)) == 0);   // the same per-component sums
        double group_mean[3] = {0, 0, 0};
        for (int r = 0; r < 3; ++r) {
            if (rep[size_t(r)] != r) continue;
            double sum = 0, count = 0;
            for (int k = 0; k < 3; ++k)
                if (rep[size_t(k)] == r) sum += group_sums[size_t(k)], count += double(comp[size_t(k)].cells);
            group_mean[r] = sum / count;
        }
        long long checked = 0, differ = 0;
        for (size_t i = 0; i < cells.size(); ++i) {
            const float want = labels[i] == air::kNoComponentLabel ? values[i] : float(double(values[i]) - group_mean[rep[labels[i]]]);
            if (std::memcmp(&want, &grouped[i], sizeof(float)) != 0) ++differ;
            checked += labels[i] != air::kNoComponentLabel;
        }
        std::printf("(e) a group of two components and one alone: %lld cells against the host's group means, %lld differ\n", checked, differ);
        assert(differ == 0);
    }
}

// ------------------------------------------------------------------------------------------------------------ (d)

// returns the iterations of the solve with the components
static int TestSealedCell() {
    // test_air_fixes (b): six solid spheres of radius h/2 on the centres of the face neighbours of the cell (12, 12, 12)
    // of level 2 (h = 1/32 m); a refine sphere with "initial" starts its tile at level 2
    const double h = CellSize(2);
    const int c = 12;
    auto centre = [&](int i, int j, int k) { return json{(i + 0.5) * h, (j + 0.5) * h, (k + 0.5) * h}; };
    json spheres = json::array();
    for (int axis = 0; axis < 3; ++axis)
        for (int sgn : {-1, 1}) {
            int ijk[3] = {c, c, c};
            ijk[axis] += sgn;
            spheres.push_back({{"center", centre(ijk[0], ijk[1], ijk[2])}, {"radius", h / 2}});
        }
    air::AirSolver solver(Config(2, {{"boundary", Sides(false)}, {"spheres", spheres},
                                     {"refine", {{"spheres", {{{"center", centre(c, c, c)}, {"radius", 0.05}}}}, {"initial", true}}}},
                                 "d"));
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    std::map<std::tuple<int, int, int, int>, size_t> index;
    for (size_t i = 0; i < cells.size(); ++i) index[std::make_tuple(cells[i].level, cells[i].ijk[0], cells[i].ijk[1], cells[i].ijk[2])] = i;
    const size_t sealed = index.at(std::make_tuple(2, c, c, c));
    assert(cells[sealed].type & kInterior);
    for (int axis = 0; axis < 3; ++axis)
        for (int sgn : {-1, 1}) {
            int ijk[3] = {c, c, c};
            ijk[axis] += sgn;
            assert(cells[index.at(std::make_tuple(2, ijk[0], ijk[1], ijk[2]))].type & kNeumann);
        }

    // b: random on the INTERIOR cells, 1 on the sealed one
    Lcg rng(7);
    std::vector<float> b(cells.size(), 0.f);
    int interior = 0;
    for (size_t i = 0; i < cells.size(); ++i)
        if (cells[i].type & kInterior) b[i] = float(rng.next()), ++interior;
    b[sealed] = 1.f;

    // the global recentring: the sealed cell's residual stays
    int iters = 0;
    bool converged = true;
    air::SolvePoisson(solver, b, iters, converged);
    if (converged || iters != 1000)
        std::fflush(stdout), std::fprintf(stderr, "(d) without components: %d iterations, converged %d\n", iters, int(converged));
    assert(!converged && iters == 1000);

    // the components: the sealed cell alone, the rest one more
    solver.label_components();
    const std::vector<air::Component> comp = Components(solver);
    assert(comp.size() == 2);
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    const uint32_t k = labels[sealed];
    assert(k < 2 && comp[k].cells == 1 && comp[k].area_W == 0 && comp[k].area_internal == 0 && comp[k].open == 0);
    assert(comp[1 - k].cells == interior - 1 && comp[1 - k].open == 0);
    for (size_t i = 0; i < cells.size(); ++i)
        if (i != sealed && (cells[i].type & kInterior)) assert(labels[i] == 1 - k);

    // the recentring per component: the sealed cell's residual is removed, the solve converges
    const std::vector<float> x = air::SolvePoisson(solver, b, iters, converged);
    if (!converged) std::fflush(stdout), std::fprintf(stderr, "(d) with components: %d iterations, converged %d\n", iters, int(converged));
    assert(converged && iters > 0);
    for (float v : x) assert(std::isfinite(v));
    return iters;
}

int main() {
    const int passes_a = TestAroundTheEdges();
    int passes_b = 0;
    double ms_b = 0;
    {
        air::AirSolver solver(PlateScene(kPlate90, 1.0, false, "b"));
        passes_b = TestCutBox(solver, ms_b);
        TestRecentring(solver);
    }
    const int passes_c = TestOpenSide();
    TestOpenThroughFinerCells();
    const int iters_d = TestSealedCell();
    std::printf("test_air_components: OK (labelling passes: (a) %d, (b) %d in %.1f ms with the table, (c) %d; (d) the sealed cell's solve: "
                "1000 iterations unconverged without components, %d with)\n",
                passes_a, passes_b, ms_b, passes_c, iters_d);
    return 0;
}
