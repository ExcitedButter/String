// Folded layers (S2 section 7 test 3; Task 14): wall counts per layer, the shared faces and the nearest crossing, the pocket between
// two layers, the Robin solve's iterations against a single plate (S2 P5's stage-2 gate), and the material trace's side at a layer
// change of two or three sheets (S2 section 4.3 v0.5, Task 17)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a), (b1) and (d) use the committed scenes app/config/air/folded_layers_1cells.json, _2cells, _4cells, folded_v60.json and
// folded_v20.json (their mesh paths made absolute, their output below output/test/air_folded): a closed 1 m box (the plan's 0.5 m box:
// a box scene's domain is whole metres) at rest, rho 1.2, band_cells 2, flowmap_stride 5, fine_level 6 (dx = 1/512 m), two interface
// sheets (sigma_s 0.08) moving at 0.2 m/s along +z from t = 0 (impulsive): the 10 x 10 cm plate asset/air/plate_10x10.obj (z = 0.5 m,
// normal +z) and either the same plate 1, 2 or 4 cells above it (plate_10x10_dz1.obj, _dz2, _dz4) or the plate folded back over it
// about its x+ edge by 60 or 20 degrees (plate_10x10_fold60.obj, _fold20: a V of that opening along the common edge x = 0.55 m). Each
// scene's first step as air_run takes it (begin_prescribed at t = h = 5 ms), and the same step with one sheet of the scene alone (the
// other removed): a single layer.
// (a) wall counts per layer and the shared faces: the pair's walls whose triangle is of the first sheet (its triangles come first)
//     and of the second, against the walls of each sheet alone; a face crossed by both sheets alone is shared (both layers cross its
//     segment), and the pair's build keeps the crossing nearest the face's centre (S2 section 4.1). Asserted: the pair's walls are
//     the union of the two single layers' (as faces: the owner's level, global index and axis; so pair = A + B - shared); every
//     shared face assigned to the layer whose crossing (the single build's barycentric point on its triangle at the step's time) is
//     nearer the face's centre (100 % by construction, S2 section 4.1's 64-bit atomicMin); at 4 cells apart each layer's count within
//     2 % of the single plate's (2704 = 52 x 52); for the parallel plates 1, 2 and 4 cells apart no shared face (each segment is one
//     cell long, and the layers are a cell apart or more). Reported: the counts, the shared faces of the V's (at the fold, where the
//     two layers are closer than a cell), and how many of those went to each layer.
// (b) the pocket between the layers: (b1) the scenes' 10 cm plates leave the air between them connected to the box around the plates'
//     edges: one component, a pocket (the closed box has no DIRICHLET cell), whose walls all have both sides in it (A_W 0,
//     area_internal the walls' area; asserted, the counts reported); (b2) a pocket between two layers needs layers that seal it:
//     two 90 x 90 cm plates (asset/air/plate_90x90.obj at z = 0.5 m and the same plate written 1, 2 and 4 cells of level 5 above it),
//     which reach into the closed box's NEUMANN layers on all four sides, at fine_level 5 (the 90 cm plate's band at level 6 would
//     hold 8 times the cells), moving together at 0.2 m/s along +z: three components, all pockets, the middle one the slab between
//     the plates (224 x 224 x n cells, n the cells apart) with A_W twice the plate's area within the fluid, 2 x 0.875^2 m^2, to 1e-9;
//     asserted.
// (d) the Robin solve's iterations (S2 P5: stage 2 of the coarse operators if a folded layer needs more than 3 times the
//     iterations): at each scene's first step a robin_solve with sigma~ = N v and beta = sigma_s A |tau| (step_prescribed's), then
//     the commit (w_c = tau N v); the iterations of the pair against the first sheet alone (the brief's single plate), at 1, 2 and 4
//     cells apart and for the V's; and the same for (b2)'s sealing plates against one sealing plate (whose commits take no iteration:
//     the plates move uniformly, and the pocket correction removes their velocity from the pockets' walls, so that the commit's
//     right-hand side is 0). Reported, not asserted (the gate's verdict is doc/aero-s2-measurements.md section 4's): the counts and
//     the ratios.
// Part (c) uses scenes built here (Task 14's folded_layers_1cells.json is the same with both plates moving, case (c3)): a closed 1 m
// box (the plan's 0.5 m box: a box scene's domain is whole metres) at rest, rho 1.2, band_cells 2, flowmap_stride 5, fine_level 6
// (dx = 1/512 m), two interface sheets (sigma_s 0.08), three in (c6): the 10 x 10 cm plate asset/air/plate_10x10.obj in the plane
// z = 0.5 m = 256 dx and the same plate one cell above it, z = 257 dx (two cells, 258 dx, in (c4); (c6) adds a third at 258 dx; the
// moved plates are written below output/test/air_folded). Planes on cell faces: the lower plate's walls are the faces z = 256 dx (the
// lower faces of the cells k = 256, their owners), the upper plate's z = 257 dx, 52 x 52 = 2704 walls each, and the cells k = 256
// under the plates lie between two walls: a one-cell layer of air. Each case runs two steps through step_prescribed, the first from
// t = 0 with h = 5 ms (flow-map phase 0, from rest), the second from t = 5 ms (phase 1, h the first commit's CFL step size, at most
// 1 ms); at 0.2 m/s a moving plate passes a row of cell centres at t = 4.88 ms, so the second step's walls of that plate are one face
// layer further (asserted). The second step (a phase above 0) traces each cell back onto the first step's grid (src/air/robin.h, The
// gauge): its pressure impulse P = (x - xp) - h k (channel 5 of the committed grid) takes xp from the first commit's x (channel 4) on
// the cell's present side of the current walls. Read in the 400 columns of cells under the plates' centre (centres within 2 cm of
// x = y = 0.5 m).
// (c) the material trace's side at a layer change (S2 section 4.3 v0.5, Task 17; ClampToPresentSide, src/air/robin.cu). A cell next to
//     a wall of the current grid (its present side: above a wall on its lower face, below one on its upper face) whose back-traced
//     point lies in a cell of the previous grid with a wall of the previous grid on its face toward the present side crosses that wall
//     only when it is the previous position of the current wall's own sheet: the current wall's PREDECESSOR, the wall of the previous
//     grid in the column (faces F - 1 to F + 1) whose material point (the previous grid's side table: triangle and barycentric point)
//     lies at x^n within half a cell of the current wall's triangle plane; another sheet's old face stays uncrossed. A cell with walls
//     on both its faces of the current grid applies this to both: its point stays between the two predecessors' faces, the previous
//     layer.
//     Printed for every case: the ratio of P(a) - P(b) at step 2 to x_1(a) - x_1(b), the first commit's x, of two cells a and b of a
//     column (0: each cell takes its own region's x; +-1: one of them the other region's, the gauge's jump accumulated over the cycle),
//     and the sheets' sum_f J_f at step 2 and each sheet's sum_f J_f and sum_f |J_f| there, all over |J_1| (J_1 the sheets' sum_f J_f at
//     step 1, negative: a plate moving up), so that each value has its impulse's sign (J_2 / J_1 is printed too).
//     Where the sheets move together (constant velocity: each sheet's impulse about 0 in potential flow), asserted: each sheet's
//     |sum_f J_f| at most 0.10 |J_1| (the bound test_air_gauge (a) puts on the single plate's layer change), the pair's |sum_f J_f| at
//     most 0.10 |J_1|, and |ratio| at most 0.10, the signed ratio over the columns, sum (P(a) - P(b)) / sum (x_1(a) - x_1(b)):
//     (c3) both plates impulsive at 0.2 m/s along +z (folded_layers_1cells.json's motion): the second step's walls are z = 257 and
//          258 dx; a = 256, b = 255: k = 256 left the layer below the lower plate, as k = 255 lies below it at both steps. The cell the
//          pair moves into, k = 257, has walls on both current faces: before Task 17 it had no present side, its point stayed in the
//          previous grid's cell above the upper plate's old face and sampled the outside's x (each sheet +0.55 and -0.53, the pair's
//          sum right, +0.023);
//     (c5) the mirror: both plates impulsive at 0.2 m/s along -z, walls z = 255 and 256 dx at step 2; a = 256, b = 257: k = 256 left
//          the layer above the upper plate, as k = 257 lies above it at both steps (before Task 17 each sheet +0.53 and -0.52);
//     (c4) the plates two cells apart (the upper at z = 258 dx), both up: walls z = 257 and 259 dx at step 2, the cells k = 257 and 258
//          the layer; a = 257, b = 258. The cell k = 257 lies above the lower plate's current wall and lay below the upper plate's old
//          face (z = 258 dx): before Task 17 the clamp took that face for the lower plate's and crossed it into the air above the upper
//          plate (ratio 1.05; the lower sheet +0.54, the pair +0.56).
//     Where one sheet departs, each sheet carries the widening layer's own suction (about +-4 |J_1|, opposite signs: physics, not the
//     trace's error; printed, not bounded). Asserted: the unsigned ratio sum |P(a) - P(b)| / sum |x_1(a) - x_1(b)| at most 0.10, a the
//     cell between the remaining sheet and the departed one's old face (still in the layer: its point must not cross that face), b the
//     cell that joined the layer (its point crosses the departed sheet's old face, the predecessor of its new wall); about 1 when a takes
//     the outside's x:
//     (c1) the upper plate departs (the lower static, the upper impulsive at 0.2 m/s along +z): walls z = 256 and 258 dx at step 2;
//          a = 256, b = 257 (1.0045 before Task 14's guard);
//     (c2) the lower plate departs (along -z, the upper static): walls z = 255 and 257 dx; a = 256, b = 255 (0.9998 before the guard);
//     (c6) three plates one cell apart (z = 256, 257 and 258 dx), the top one departing (the other two static): walls z = 256, 257 and
//          259 dx at step 2; a = 257, b = 258. The cell k = 257 keeps its lower wall (the middle plate's) and has the layer k = 256 beyond
//          it: Task 14's guard took that layer for a pair that moved past the cell and crossed the departed plate's old face.
//     Also asserted in every case above: each wall of step 2 has a predecessor (the ledger's trace_no_predecessor 0; the moving
//     plate's material point lies on its current plane, the other plates' a cell or more from it).
//     (c7) the edge of a shorter layer (Task 17's fix round 1): the pair one cell apart moving up together at 0.2 m/s in a stream of
//          0.5 m/s along +x (x- neumann with that inflow, the other sides open), the upper plate shorter on its upstream side (its
//          x from 0.47 m, the lower plate's from 0.45 m: the upper plate's walls from the column i_e = 241 on, the lower plate's from
//          230), the first step 2 ms (no layer change at step 2), the second 0.75 dx / 0.5 m/s (outside the CFL on purpose: the
//          stream carries a back-traced point 0.75 dx upstream). The cell between the plates in the column i_e (walls on both its
//          faces) traces into the column i_e - 1, where the cell holding its point has the lower plate's old wall below it and no
//          upper plate: the upper wall's predecessor has no wall in that column, so before the fix the clamp crossed the lower plate's
//          old face into the air below it. Over the plates' rows j: sum |P(i_e, j, 256) - P(i_e + 1, j, 256)| (the edge cell against
//          its neighbour inside, whose point stays under the upper plate) over sum |x_1(i_e - 1, j, 256) - x_1(i_e - 1, j, 255)| (the
//          first commit's jump across the lower plate where the point lands): at most 0.10 (about 1 when the edge cell takes the air
//          below the lower plate); each sheet's |sum_f J_f| at step 2 at most 0.10 |J_1| (the pair at constant velocity in a
//          stream along it).
//     (c8) the fallback (no predecessor): the lower plate alone, impulsive at 0.2 m/s along +z, the first step 16 ms (the plate 1.64
//          dx up in one step, outside the CFL on purpose: its walls two faces up at step 2, z = 258 dx, beyond the faces F - 1 to F + 1
//          the predecessor is looked for), the second 10 ms (the air under the plate 1.02 dx up). Asserted: the ledger's
//          trace_no_predecessor at step 2 positive (every wall); the cell under the new wall, k = 257, traces into k = 256 just above
//          the old wall (z = 256 dx), and the fallback (v0.4's clamp) moves its point across that wall: over the 400 columns |sum (P(257)
//          - P(255))| at most 0.10 of |sum (x_1(256) - x_1(255))|, the first commit's jump across the old wall (about 1 without the
//          fallback's crossing). Each sheet's impulse is printed, not bounded.
//     (c9) a layer thinner than half a cell (Task 17's fix rounds 3 and 4): the lower plate and the same plate 0.3 dx above it, both
//          impulsive at 0.2 m/s along +z, the first step 3 ms, the second at most 1 ms. At step 1 both plates cross the faces
//          z = 256 dx, each of which keeps the nearer crossing, the lower plate's: the upper plate has no walls, and the first commit's
//          x jumps once, across z = 256 dx, the layer between the plates (0.3 dx, no cell centre in it) unresolved. At step 2 (the
//          plates 0.307 dx up) the lower plate's walls stay on z = 256 dx and the upper plate's are on 257 dx: the cells k = 256 lie
//          between two walls, both of whose predecessors are the face z = 256 dx of the previous grid (the lower plate's own material
//          point; for the upper wall the lower plate's again, 0.30 dx from the upper plate's plane). The cell samples the mean of the
//          two one-sided values of the previous commit's x at that face: the layer's own x, which the previous grid does not hold, lies
//          between them. Asserted: the ledger's trace_shared_face at step 2 is 2704 (a pair of walls per column) and its
//          trace_no_predecessor 0; over the 400 columns |sum (P_2(256) - P_2(257))| at most 0.10 of |sum (x_1(256) - x_1(255))|, the
//          first commit's jump across z = 256 dx; each sheet's |sum_f J_f| and the pair's at step 2 at most 0.10 |J_1| (the pair at
//          constant velocity). One side alone puts each sheet about +-0.5 |J_1| off: the cell sampling below the face (fix round 2:
//          the ratio +0.48, the sheets -0.55 and +0.48) or above it (fix round 3, the upper wall giving the face up: -0.54, +0.48 and
//          -0.55).
// The summary line gives (a)'s counts, (b)'s pockets, (d)'s iterations and (c)'s impulses and ratios. "test_air_folded a", "b", "c" or "d" runs
// one part ((a) and (d) share their solvers: "a" runs both).
// Not a part of the test (ctest does not run it): "test_air_folded replay SCENE J_PER_STEP_CSV [STRIDE]" steps the committed scene
// app/config/air/SCENE.json (its two sheets, the first of plate_10x10.obj's 800 triangles, each moving at a constant velocity from t = 0)
// through step_prescribed at the (t, h) of an air_run's J_per_step.csv (written with 10 significant digits) and prints per step each
// sheet's sum_f J_f n_f . e_z (n_f the wall's triangle's normal where the walls are built) and sum_f |J_f|, over |J_1| (J_1 the
// replay's step-1 sum), the replay's sum against the file's and the ledger's trace_no_predecessor and trace_shared_face; STRIDE
// replaces the scene's flowmap_stride (1: every step at phase 0, the gauge restarted, no material trace). doc/aero-s2-measurements.md
// section 4.6 splits the scenes' layer changes per sheet with it.
#include "Common.h"   // json
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"   // ReadObj
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_folded";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kPlate90 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_90x90.obj";
static const fs::path kConfig = fs::path(CS_TEST_CONFIG_DIR) / "air";
static const fs::path kRoot = fs::path(CS_TEST_ASSET_DIR).parent_path().parent_path();   // the repository: the scenes' mesh paths
constexpr int kFine = 6;
constexpr double kDx = 1.0 / 512;   // a cell of level 6
constexpr int kLower = 256, kUpper = 257;   // the first two plates' faces (z / dx) at t = 0
constexpr int kPlateTris = 800;   // plate_10x10.obj's triangles: each sheet's come after the one's before it
constexpr int kMaxSheets = 3;     // (c6)'s three plates

// plate_10x10.obj moved up by dz (m) and, with x_lo >= 0, shortened on its x- side to start at x = x_lo (m), written as kOut / name;
// returns its path
static fs::path WriteMovedPlate(double dz, const std::string& name, double x_lo = -1) {
    const air::ObjMesh mesh = air::ReadObj(kPlate10.string());
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    double x_min = 1e30, x_max = -1e30;
    for (int v = 0; v < mesh.n_vertices(); ++v) x_min = std::min(x_min, mesh.x[3 * v]), x_max = std::max(x_max, mesh.x[3 * v]);
    for (int v = 0; v < mesh.n_vertices(); ++v) {   // x_lo >= 0: the plate's x range [x_min, x_max] mapped onto [x_lo, x_max]
        const double x = x_lo < 0 ? mesh.x[3 * v] : x_max - (x_max - mesh.x[3 * v]) * (x_max - x_lo) / (x_max - x_min);
        std::fprintf(f, "v %.17g %.17g %.17g\n", x, mesh.x[3 * v + 1], mesh.x[3 * v + 2] + dz);
    }
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

// the closed 1 m box at rest, fine_level 6, with a plate per motion offsets[s] cells above z = 256 dx (0: plate_10x10.obj itself), the
// sheets in that order; its output below kOut / tag. With stream > 0 the air flows at stream m/s along +x instead (x- neumann with that
// inflow, the initial velocity everywhere; the other sides open), and upper_x_lo >= 0 shortens the last sheet's plate on its x- side to
// start at x = upper_x_lo (m)
static json LayerScene(const std::vector<json>& motions, const std::vector<int>& offsets, const std::string& tag, double stream = 0,
                       double upper_x_lo = -1) {
    const json closed = {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
    const json streamed = {{"x-", "neumann"}, {"x+", "open"}, {"y-", "open"}, {"y+", "open"}, {"z-", "open"}, {"z+", "open"}};
    json sheets = json::array();
    for (size_t s = 0; s < motions.size(); ++s) {
        const bool shorter = upper_x_lo >= 0 && s + 1 == motions.size();
        const std::string x_tag = shorter ? "_x" + std::to_string(int(std::lround(upper_x_lo * 1000))) : "";   // the start in mm
        const std::string name = "plate_10x10_dz" + std::to_string(offsets[s]) + x_tag + ".obj";
        const fs::path mesh = offsets[s] == 0 && !shorter ? kPlate10 : WriteMovedPlate(offsets[s] * kDx, name, shorter ? upper_x_lo : -1);
        sheets.push_back({{"mesh", mesh.string()}, {"sigma_s", 0.08}, {"motion", motions[s]}});
    }
    const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", stream > 0 ? streamed : closed}, {"inflow_velocity", {stream, 0.0, 0.0}},
                      {"rho", 1.2}, {"band_cells", 2}, {"probe_stride", 0}, {"sheets", sheets}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", kFine}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 0},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 4}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

static long long Key(int level, int i, int j, int k) { return ((static_cast<long long>(level) * 8192 + i) * 8192 + j) * 8192 + k; }

// the newest grid's leaf cells by (level, i, j, k): their index in LeafCells and in the channels ReadLeafChannel gives
static std::unordered_map<long long, int> IndexCells(air::AirSolver& solver) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    std::unordered_map<long long, int> index;
    index.reserve(cells.size());
    for (size_t c = 0; c < cells.size(); ++c) index[Key(cells[c].level, cells[c].ijk[0], cells[c].ijk[1], cells[c].ijk[2])] = int(c);
    return index;
}

// per sheet s < n (from the lowest; its triangles from s * kPlateTris on), the z index of its walls' owners when all of them have one,
// else -1; and its walls
static void WallLayers(air::AirSolver& solver, int n, int layer[], int count[]) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
    const air::WallList walls = solver.walls();
    for (int s = 0; s < n; ++s) layer[s] = -2, count[s] = 0;
    for (int w = 0; w < walls.n; ++w) {
        const int s = walls.host_walls[w].triangle / kPlateTris;
        const air::LeafCell& owner = cells[sides[w].second];
        assert(s < n && owner.level == kFine && walls.host_walls[w].axis == 2);
        ++count[s];
        if (layer[s] == -2) layer[s] = owner.ijk[2];
        else if (layer[s] != owner.ijk[2]) layer[s] = -1;
    }
}

// sum_f J_f n_f . e_z over the step's walls (every wall's triangle normal is +e_z: tau = +1, the impulse along z is J itself)
static double SumJ(const std::vector<double>& J) {
    double s = 0;
    for (double j : J) s += j;
    return s;
}

// per sheet s < n (from the lowest) the last commit's sum_f J_f (along e_z, as SumJ) and sum_f |J_f| over the sheet's walls
static void SheetImpulses(air::AirSolver& solver, int n, double sum[], double norm[]) {
    const air::WallList walls = solver.walls();
    const std::vector<double>& J = solver.last_commit_J();
    assert(int(J.size()) == walls.n);
    for (int s = 0; s < n; ++s) sum[s] = norm[s] = 0;
    for (int w = 0; w < walls.n; ++w) {
        const int s = walls.host_walls[w].triangle / kPlateTris;
        assert(s < n);
        sum[s] += J[w];
        norm[s] += std::abs(J[w]);
    }
}

// ------------------------------------------------------------------------------------------------------------ (a), (b1), (d)

// the committed scene app/config/air/<name>.json with its mesh paths made absolute and its output below kOut / tag; keep: the sheets
// kept (both by default, or {0} or {1}: one layer alone)
static json Scene(const std::string& name, const std::string& tag, std::vector<int> keep = {0, 1}) {
    json scene;
    {
        std::ifstream in(kConfig / (name + ".json"));
        assert(in);
        in >> scene;
    }
    scene["driver"]["output_base_dir"] = (kOut / tag).string();
    json kept = json::array();
    const json& sheets = scene["scene"]["box"]["sheets"];
    assert(sheets.size() == 2);
    for (int k : keep) {
        json sheet = sheets[k];
        sheet["mesh"] = (kRoot / sheet["mesh"].get<std::string>()).string();
        kept.push_back(sheet);
    }
    scene["scene"]["box"]["sheets"] = kept;
    assert(scene["scene"]["fine_level"].get<int>() == kFine && scene["scene"]["box"]["probe_stride"].get<int>() == 0);
    return scene;
}

using FaceKey = std::tuple<int, int, int, int, int>;   // the wall's owner (level, i, j, k) and axis

// a wall of a build: its face, the triangle that crosses it, and that crossing's distance from the face's centre along the axis (m)
struct BuiltWall {
    int triangle = 0;
    double distance = 0;
};

// the sheets' vertices at time t: the scene's meshes, each moved by its impulsive velocity times t (the sheets of these scenes move
// together from t = 0), one after the other as the solver concatenates them
static std::vector<double> SheetPositions(const json& scene, double t) {
    std::vector<double> x;
    for (const json& sheet : scene["scene"]["box"]["sheets"]) {
        const air::ObjMesh mesh = air::ReadObj(sheet["mesh"].get<std::string>());
        const json& v = sheet["motion"]["velocity"];
        for (int i = 0; i < mesh.n_vertices(); ++i)
            for (int a = 0; a < 3; ++a) x.push_back(mesh.x[3 * i + a] + v[a].get<double>() * t);
    }
    return x;
}

static std::vector<int> SheetTriangles(const json& scene) {
    std::vector<int> tris;
    int offset = 0;
    for (const json& sheet : scene["scene"]["box"]["sheets"]) {
        const air::ObjMesh mesh = air::ReadObj(sheet["mesh"].get<std::string>());
        for (int t : mesh.tris) tris.push_back(t + offset);
        offset += mesh.n_vertices();
    }
    return tris;
}

// the step's walls by face: the crossing triangle and its distance from the face's centre (the barycentric point of the build at x^n)
static std::map<FaceKey, BuiltWall> Built(air::AirSolver& solver, const json& scene, double t) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
    const air::WallList walls = solver.walls();
    const std::vector<double> x = SheetPositions(scene, t);
    const std::vector<int> tris = SheetTriangles(scene);
    std::map<FaceKey, BuiltWall> built;
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        const air::LeafCell& owner = cells[sides[w].second];
        const double dx = 0.125 / double(1 << owner.level);
        double cross = 0;   // the crossing's coordinate along the axis
        for (int k = 0; k < 3; ++k) cross += f.b[k] * x[3 * size_t(tris[3 * f.triangle + k]) + f.axis];
        const double face = owner.ijk[f.axis] * dx;   // the owner's lower face
        built[FaceKey(owner.level, owner.ijk[0], owner.ijk[1], owner.ijk[2], f.axis)] = BuiltWall{f.triangle, std::abs(cross - face)};
    }
    return built;
}

// the iterations of the first step's robin_solve (sigma~ = N v, beta = sigma_s A |tau|) and of its commit (w_c = tau N v)
struct StepIters {
    int robin = 0, commit = 0;
};

static StepIters RobinAndCommit(air::AirSolver& solver, double sigma_s) {
    const air::WallList walls = solver.walls();
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    std::vector<double> beta(walls.n), J(walls.n), nu(walls.n), w_c(walls.n);
    for (int w = 0; w < walls.n; ++w) {
        beta[w] = sigma_s * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
        w_c[w] = walls.host_walls[w].tau * nv[w];
    }
    air::SolveInfo info;
    solver.robin_solve(nv.data(), beta.data(), J.data(), nu.data(), &info);
    assert(info.converged == 1);
    const air::CommitInfo c = solver.commit(w_c.data(), nullptr);
    assert(c.solve.converged == 1);
    return StepIters{info.iters, c.solve.iters};
}

struct LayerRun {
    const char* name;
    int walls[2] = {0, 0};          // the pair's walls of each sheet
    int single[2] = {0, 0};         // each sheet alone
    int shared = 0, nearer = 0;     // faces both sheets cross alone; of those, assigned to the nearer crossing
    int shared_to[2] = {0, 0};      // the shared faces the pair gave each sheet
    int components = 0, pockets = 0;
    double area_W = 0, area_internal = 0, wall_area = 0;
    StepIters iters, iters_single;  // the pair's and the first sheet alone's
};

static LayerRun RunLayerScene(const char* name) {
    LayerRun r;
    r.name = name;
    const double t = 0.005, h = 0.005;   // air_run's first step: frame 1 from 1/fps, the air at rest (an infinite CFL step)
    std::map<FaceKey, BuiltWall> alone[2];
    for (int k = 0; k < 2; ++k) {
        const json scene = Scene(name, std::string("a_") + name + (k ? "_B" : "_A"), {k});
        air::AirSolver solver(scene);
        solver.begin_prescribed(t, h);
        alone[k] = Built(solver, scene, t);
        r.single[k] = int(alone[k].size());
        if (k == 0) r.iters_single = RobinAndCommit(solver, scene["scene"]["box"]["sheets"][0]["sigma_s"].get<double>());
    }
    const json scene = Scene(name, std::string("a_") + name);
    air::AirSolver solver(scene);
    const air::StepInfo step = solver.begin_prescribed(t, h);
    const std::map<FaceKey, BuiltWall> pair = Built(solver, scene, t);
    const int first_tris = air::ReadObj(scene["scene"]["box"]["sheets"][0]["mesh"].get<std::string>()).n_triangles();
    for (const auto& [face, wall] : pair) {
        const int s = wall.triangle < first_tris ? 0 : 1;
        ++r.walls[s];
        const auto a = alone[0].find(face), b = alone[1].find(face);
        assert(a != alone[0].end() || b != alone[1].end());   // a wall of the pair is a wall of one of the layers alone
        if (a != alone[0].end() && b != alone[1].end()) {
            ++r.shared;
            ++r.shared_to[s];
            const double mine = (s == 0 ? a : b)->second.distance, other = (s == 0 ? b : a)->second.distance;
            if (mine <= other + 1e-12) ++r.nearer;   // nearer, or as near (a tie goes to the lower triangle: the first sheet)
        }
    }
    for (int k = 0; k < 2; ++k)
        for (const auto& [face, wall] : alone[k]) assert(pair.count(face) == 1);   // and every layer's face is the pair's
    // so the pair's walls are the union of the layers': pair = A + B - shared, which needs no assert of its own
    std::vector<air::Component> comp(8);
    r.components = solver.components(comp.data(), int(comp.size()));
    r.pockets = step.n_pockets;
    assert(r.components >= 1 && r.components <= int(comp.size()));
    r.area_W = comp[0].area_W, r.area_internal = comp[0].area_internal;
    const air::WallList walls = solver.walls();
    for (int w = 0; w < walls.n; ++w) r.wall_area += walls.host_walls[w].area;
    r.iters = RobinAndCommit(solver, scene["scene"]["box"]["sheets"][0]["sigma_s"].get<double>());
    std::printf("(a) %s: walls %d + %d (alone %d and %d), shared %d (to the first %d, the second %d), assigned to the nearer crossing %d; "
                "(b1) %d component(s), %d pocket(s), A_W %.6e m^2, area_internal %.6e m^2 (the walls' %.6e); (d) iterations: the pair's "
                "robin_solve %d and commit %d, the first sheet alone's %d and %d\n",
                name, r.walls[0], r.walls[1], r.single[0], r.single[1], r.shared, r.shared_to[0], r.shared_to[1], r.nearer, r.components, r.pockets,
                r.area_W, r.area_internal, r.wall_area, r.iters.robin, r.iters.commit, r.iters_single.robin, r.iters_single.commit);
    std::fflush(stdout);
    assert(r.nearer == r.shared);   // the nearest crossing wins every shared face
    // (b1): the air between the layers is connected to the box around the plates' edges: one component, a pocket, every wall inside it
    assert(r.components == 1 && r.pockets == 1 && comp[0].open == 0 && r.area_W == 0);
    assert(std::abs(r.area_internal - r.wall_area) <= 1e-12 * r.wall_area);
    return r;
}

static std::vector<LayerRun> TestLayers() {
    std::vector<LayerRun> r;
    for (const char* name : {"folded_layers_1cells", "folded_layers_2cells", "folded_layers_4cells", "folded_v60", "folded_v20"}) r.push_back(RunLayerScene(name));
    for (int k = 0; k < 3; ++k) {   // the parallel plates: no face is shared, so each layer keeps its own walls
        assert(r[k].shared == 0 && r[k].walls[0] == r[k].single[0] && r[k].walls[1] == r[k].single[1]);
        assert(r[k].single[0] == 2704 && r[k].single[1] == 2704);
    }
    // the brief's criterion, 4 cells apart: each layer's walls within 2 % of the single plate's; the exact counts above imply it (0 %),
    // and it stays as the criterion's record
    for (int s = 0; s < 2; ++s) assert(std::abs(r[2].walls[s] - 2704) <= 0.02 * 2704);
    return r;
}

// ------------------------------------------------------------------------------------------------------------ (b2)

// plate_90x90.obj moved up by dz (m), written as kOut / name; returns its path
static fs::path WriteMovedPlate90(double dz, const std::string& name) {
    const air::ObjMesh mesh = air::ReadObj(kPlate90.string());
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v) std::fprintf(f, "v %.17g %.17g %.17g\n", mesh.x[3 * v], mesh.x[3 * v + 1], mesh.x[3 * v + 2] + dz);
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

struct SealResult {
    int n = 0;                      // the cells apart (0: the single plate)
    int components = 0, pockets = 0, walls = 0;
    long long middle_cells = 0;
    double middle_area_W = 0;
    StepIters iters;
};

// the closed 1 m box at rest, fine_level 5, the 90 cm plate at z = 0.5 m and (n > 0) the same plate n cells of level 5 above it, both
// moving at 0.2 m/s along +z from t = 0 (the sealed pockets' volumes change by v A and -v A, the middle one's not: a sealed group without
// net inflow); the first step as air_run takes it (begin_prescribed at t = h = 5 ms: the plates 1 mm up, still n cells apart)
static SealResult RunSeal(int n) {
    const double dx5 = 1.0 / 256;
    const json up = {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.2}}};
    json sheets = json::array({{{"mesh", kPlate90.string()}, {"sigma_s", 0.08}, {"motion", up}}});
    if (n > 0)
        sheets.push_back({{"mesh", WriteMovedPlate90(n * dx5, "plate_90x90_dz" + std::to_string(n) + ".obj").string()}, {"sigma_s", 0.08},
                          {"motion", up}});
    const json closed = {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
    const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", closed}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"rho", 1.2}, {"band_cells", 2},
                      {"probe_stride", 0}, {"sheets", sheets}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", 5}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 0},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / ("b2_" + std::to_string(n))).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    air::AirSolver solver(json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}});
    const air::StepInfo step = solver.begin_prescribed(0.005, 0.005);
    SealResult r;
    r.n = n;
    r.walls = step.n_walls;
    r.pockets = step.n_pockets;
    std::vector<air::Component> comp(8);
    r.components = solver.components(comp.data(), int(comp.size()));
    assert(r.components <= int(comp.size()));
    if (n > 0) {   // the middle component: the one whose A_W counts both plates
        int middle = -1;
        for (int c = 0; c < r.components; ++c)
            if (middle < 0 || comp[c].area_W > comp[middle].area_W) middle = c;
        r.middle_cells = comp[middle].cells;
        r.middle_area_W = comp[middle].area_W;
    }
    r.iters = RobinAndCommit(solver, 0.08);
    std::printf("(b2) the 90 cm plates %d cells of level 5 apart: %d walls, %d components, %d pockets, the middle %lld cells with A_W %.9e m^2; "
                "iterations: robin_solve %d, commit %d\n",
                n, r.walls, r.components, r.pockets, r.middle_cells, r.middle_area_W, r.iters.robin, r.iters.commit);
    std::fflush(stdout);
    return r;
}

static std::vector<SealResult> TestSeal() {
    std::vector<SealResult> r;
    for (int n : {0, 1, 2, 4}) r.push_back(RunSeal(n));
    assert(r[0].components == 2 && r[0].pockets == 2 && r[0].walls == 224 * 224);   // one plate: below and above it
    const double plate = 0.875 * 0.875;   // the plate's area within the fluid (m^2)
    for (size_t k = 1; k < r.size(); ++k) {
        assert(r[k].components == 3 && r[k].pockets == 3 && r[k].walls == 2 * 224 * 224);
        assert(r[k].middle_cells == 224LL * 224 * r[k].n);
        assert(std::abs(r[k].middle_area_W - 2 * plate) <= 1e-9 * 2 * plate);
    }
    return r;
}

// ------------------------------------------------------------------------------------------------------------ (c)

struct ClampCase {
    int n_sheets = 2;
    double ratio = 0;                    // sum over the columns of |P(a) - P(b)| / sum of |x_1(a) - x_1(b)| (c1, c2, c6), or the signed ratio
    double jump = 0, dP = 0;             // the columns' mean x_1(a) - x_1(b) and P(a) - P(b)
    double J1 = 0, J2 = 0;               // the sheets' sum_f J_f n_f . e_z at steps 1 and 2
    double sheet2[kMaxSheets] = {};      // each sheet's sum_f J_f at step 2, over |J1|
    double norm2[kMaxSheets] = {};       // each sheet's sum_f |J_f| at step 2, over |J1|
    int layers1[kMaxSheets] = {}, layers2[kMaxSheets] = {}, walls2 = 0;
    int no_predecessor = -1;             // the ledger's trace_no_predecessor at step 2
};

// the two steps of a case: a plate per motion, offsets[s] cells above z = 256 dx, then per column under the plates' centre P(a) - P(b) at
// step 2 and x_1(a) - x_1(b) of the first commit, a and b the z indices of two cells of the column
static ClampCase RunClampCase(const char* tag, const std::vector<json>& motions, const std::vector<int>& offsets, int a, int b, bool signed_ratio) {
    const int n = int(motions.size());
    assert(n >= 2 && n <= kMaxSheets && int(offsets.size()) == n);
    air::AirSolver solver(LayerScene(motions, offsets, std::string("c_") + tag));
    ClampCase r;
    r.n_sheets = n;
    const auto s1 = solver.step_prescribed(0.0, 0.005);
    assert(s1.second.solve.converged == 1);
    int count[kMaxSheets];
    WallLayers(solver, n, r.layers1, count);
    for (int s = 0; s < n; ++s) assert(count[s] == 2704 && r.layers1[s] == kLower + offsets[s]);
    r.J1 = SumJ(solver.last_commit_J());
    const std::vector<float> x1 = air::ReadLeafChannel(solver, 4);   // the first commit's x, which the second step traces
    const std::unordered_map<long long, int> index1 = IndexCells(solver);
    assert(solver.flowmap_phase() == 1);
    const double h2 = std::min(0.001, s1.second.dt_cfl);
    const auto s2 = solver.step_prescribed(0.005, h2);
    assert(s2.second.solve.converged == 1);
    WallLayers(solver, n, r.layers2, count);
    for (int s = 0; s < n; ++s) r.walls2 += count[s];
    assert(solver.ledger_values().phase == 1);
    r.no_predecessor = solver.ledger_values().trace_no_predecessor;
    r.J2 = SumJ(solver.last_commit_J());
    double sum[kMaxSheets], norm[kMaxSheets];
    SheetImpulses(solver, n, sum, norm);
    for (int k = 0; k < n; ++k) r.sheet2[k] = sum[k] / std::abs(r.J1), r.norm2[k] = norm[k] / std::abs(r.J1);
    const std::vector<float> P2 = air::ReadLeafChannel(solver, 5);   // the second step's pressure impulse per cell
    const std::unordered_map<long long, int> index2 = IndexCells(solver);
    double sum_dP = 0, sum_jump = 0, abs_dP = 0, abs_jump = 0;
    int columns = 0;
    const int lo = int(std::ceil((0.48) / kDx - 0.5)), hi = int(std::floor((0.52) / kDx - 0.5));   // centres within 2 cm of 0.5 m
    for (int i = lo; i <= hi; ++i)
        for (int j = lo; j <= hi; ++j) {
            const auto a1 = index1.find(Key(kFine, i, j, a)), b1 = index1.find(Key(kFine, i, j, b));
            const auto a2 = index2.find(Key(kFine, i, j, a)), b2 = index2.find(Key(kFine, i, j, b));
            assert(a1 != index1.end() && b1 != index1.end() && a2 != index2.end() && b2 != index2.end());
            const double jump = double(x1[a1->second]) - double(x1[b1->second]);
            const double dP = double(P2[a2->second]) - double(P2[b2->second]);
            sum_jump += jump, sum_dP += dP, abs_jump += std::abs(jump), abs_dP += std::abs(dP);
            ++columns;
        }
    assert(columns == (hi - lo + 1) * (hi - lo + 1) && columns > 0 && abs_jump > 0);
    r.jump = sum_jump / columns, r.dP = sum_dP / columns;
    r.ratio = signed_ratio ? sum_dP / sum_jump : abs_dP / abs_jump;
    std::string layers1, layers2, sheets;
    for (int s = 0; s < n; ++s) {
        char buf[96];
        std::snprintf(buf, sizeof buf, "%s%+.4f (%.4f)", s ? ", " : "", r.sheet2[s], r.norm2[s]);
        sheets += buf;
        layers1 += (s ? ", " : "") + std::to_string(r.layers1[s]);
        layers2 += (s ? ", " : "") + std::to_string(r.layers2[s]);
    }
    std::printf("(%s) %d columns: walls at z = %s dx at step 1, %s dx at step 2 (h %.4g ms, %d walls); x_1(%d) - x_1(%d) mean %.6e m^2/s, "
                "P_2(%d) - P_2(%d) mean %.6e m^2/s, ratio %.4f; the sheets' sum_f J_f at step 1 J_1 %.6e kg m/s, at step 2 J_2 %.6e kg m/s "
                "(over |J_1| %+.4f, J_2 / J_1 %+.4f); each sheet's sum_f J_f (sum_f |J_f|) at step 2 over |J_1|, from the lowest: %s; walls "
                "without a predecessor %d\n",
                tag, columns, layers1.c_str(), layers2.c_str(), 1e3 * h2, r.walls2, a, b, r.jump, a, b, r.dP, r.ratio, r.J1, r.J2,
                r.J2 / std::abs(r.J1), r.J2 / r.J1, sheets.c_str(), r.no_predecessor);
    std::fflush(stdout);
    return r;
}

// (c7) and (c8): the measured ratio, the sheets' impulses and the step-2 counter
struct TraceCase {
    double ratio = 0;
    double J1 = 0, J2 = 0;               // the sheets' sum_f J_f at steps 1 and 2
    double sheet2[kMaxSheets] = {};      // each sheet's sum_f J_f at step 2 over |J_1|
    int n_sheets = 0, no_predecessor = -1, rows = 0, edge = 0, layers2[kMaxSheets] = {};
    int shared_face = -1;                // the ledger's trace_shared_face at step 2
};

// (c7): the edge of the shorter upper plate in a stream along +x (the file's comment)
static TraceCase RunEdgeCase() {
    const double stream = 0.5, x_lo = 0.47;   // m/s; the upper plate from x = 0.47 m, the lower one from 0.45 m
    const json up = {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.2}}};
    air::AirSolver solver(LayerScene({up, up}, {0, 1}, "c_c7", stream, x_lo));
    TraceCase r;
    r.n_sheets = 2;
    const auto s1 = solver.step_prescribed(0.0, 0.002);   // the plates 0.4 mm up: their walls stay on the faces z = 256 and 257 dx
    assert(s1.second.solve.converged == 1);
    r.J1 = SumJ(solver.last_commit_J());
    // the columns of each plate's walls: the upper plate's first, i_e, and the rows j of both
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<std::pair<int, int>> sides = air::WallCellIndices(solver);
    const air::WallList walls = solver.walls();
    std::map<int, std::pair<int, int>> rows;   // row j -> the first column of the lower plate's walls and of the upper plate's
    for (int w = 0; w < walls.n; ++w) {
        const int s = walls.host_walls[w].triangle / kPlateTris;
        const air::LeafCell& owner = cells[sides[w].second];
        auto it = rows.emplace(owner.ijk[1], std::make_pair(1 << 30, 1 << 30)).first;
        int& first = s == 0 ? it->second.first : it->second.second;
        first = std::min(first, owner.ijk[0]);
        assert(owner.ijk[2] == (s == 0 ? kLower : kUpper));
    }
    int i_e = -1;
    for (const auto& [j, first] : rows) {
        assert(first.first < first.second - 1);   // the lower plate reaches upstream of the upper one by more than a column
        assert(i_e < 0 || i_e == first.second);
        i_e = first.second;
    }
    r.edge = i_e;
    const std::vector<float> x1 = air::ReadLeafChannel(solver, 4);
    const std::unordered_map<long long, int> index1 = IndexCells(solver);
    const double h2 = 0.75 * kDx / stream;   // the stream carries a back-traced point 0.75 dx upstream: 1.5 times the CFL's step
    const auto s2 = solver.step_prescribed(0.002, h2);
    assert(s2.second.solve.converged == 1);
    int count[kMaxSheets];
    WallLayers(solver, 2, r.layers2, count);
    assert(r.layers2[0] == kLower && r.layers2[1] == kUpper);
    r.no_predecessor = solver.ledger_values().trace_no_predecessor;
    r.J2 = SumJ(solver.last_commit_J());
    double sum[kMaxSheets], norm[kMaxSheets];
    SheetImpulses(solver, 2, sum, norm);
    for (int k = 0; k < 2; ++k) r.sheet2[k] = sum[k] / std::abs(r.J1);
    const std::vector<float> P2 = air::ReadLeafChannel(solver, 5);
    const std::unordered_map<long long, int> index2 = IndexCells(solver);
    double num = 0, den = 0;
    for (const auto& [j, first] : rows) {
        const auto a = index2.find(Key(kFine, i_e, j, kLower)), b = index2.find(Key(kFine, i_e + 1, j, kLower));
        const auto above = index1.find(Key(kFine, i_e - 1, j, kLower)), below = index1.find(Key(kFine, i_e - 1, j, kLower - 1));
        assert(a != index2.end() && b != index2.end() && above != index1.end() && below != index1.end());
        num += std::abs(double(P2[a->second]) - double(P2[b->second]));
        den += std::abs(double(x1[above->second]) - double(x1[below->second]));
        ++r.rows;
    }
    assert(r.rows > 0 && den > 0);
    r.ratio = num / den;
    std::printf("(c7) the upper plate's edge at the column i_e = %d, %d rows, in a stream of %.2f m/s (h_2 %.4g ms): sum |P(i_e, j, 256) - "
                "P(i_e + 1, j, 256)| %.6e over sum |x_1(i_e - 1, j, 256) - x_1(i_e - 1, j, 255)| %.6e m^2/s, ratio %.4f; J_1 %.6e kg m/s, "
                "at step 2 over |J_1| the lower sheet %+.4f, the upper %+.4f; walls without a predecessor %d\n",
                i_e, r.rows, stream, 1e3 * h2, num, den, r.ratio, r.J1, r.sheet2[0], r.sheet2[1], r.no_predecessor);
    std::fflush(stdout);
    return r;
}

// (c8): the fallback of a wall without a predecessor (the file's comment)
static TraceCase RunFallbackCase() {
    const json up = {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.2}}};
    air::AirSolver solver(LayerScene({up}, {0}, "c_c8"));
    TraceCase r;
    r.n_sheets = 1;
    const double h1 = 0.016, h2 = 0.010;   // the plate 1.64 dx up in step 1 (its walls two faces up at step 2), 1.02 dx in step 2
    const auto s1 = solver.step_prescribed(0.0, h1);
    assert(s1.second.solve.converged == 1);
    r.J1 = SumJ(solver.last_commit_J());
    int count[kMaxSheets], layers1[kMaxSheets];
    WallLayers(solver, 1, layers1, count);
    assert(layers1[0] == kLower);
    const std::vector<float> x1 = air::ReadLeafChannel(solver, 4);
    const std::unordered_map<long long, int> index1 = IndexCells(solver);
    assert(solver.flowmap_phase() == 1);
    const auto s2 = solver.step_prescribed(h1, h2);
    assert(s2.second.solve.converged == 1);
    WallLayers(solver, 1, r.layers2, count);
    assert(r.layers2[0] == kLower + 2);
    r.no_predecessor = solver.ledger_values().trace_no_predecessor;
    r.J2 = SumJ(solver.last_commit_J());
    double sum[kMaxSheets], norm[kMaxSheets];
    SheetImpulses(solver, 1, sum, norm);
    r.sheet2[0] = sum[0] / std::abs(r.J1);
    const std::vector<float> P2 = air::ReadLeafChannel(solver, 5);
    const std::unordered_map<long long, int> index2 = IndexCells(solver);
    double sum_dP = 0, sum_jump = 0;
    const int lo = int(std::ceil((0.48) / kDx - 0.5)), hi = int(std::floor((0.52) / kDx - 0.5));   // centres within 2 cm of 0.5 m
    for (int i = lo; i <= hi; ++i)
        for (int j = lo; j <= hi; ++j) {
            const auto a2 = index2.find(Key(kFine, i, j, kLower + 1)), b2 = index2.find(Key(kFine, i, j, kLower - 1));
            const auto a1 = index1.find(Key(kFine, i, j, kLower)), b1 = index1.find(Key(kFine, i, j, kLower - 1));
            assert(a1 != index1.end() && b1 != index1.end() && a2 != index2.end() && b2 != index2.end());
            sum_dP += double(P2[a2->second]) - double(P2[b2->second]);
            sum_jump += double(x1[a1->second]) - double(x1[b1->second]);
            ++r.rows;
        }
    assert(sum_jump != 0);
    r.ratio = sum_dP / sum_jump;
    std::printf("(c8) one plate, walls at z = %d dx at step 1 and %d dx at step 2 (h_1 %.4g ms, h_2 %.4g ms), %d walls without a predecessor at "
                "step 2; over %d columns sum (P_2(257) - P_2(255)) / sum (x_1(256) - x_1(255)) %.4f; J_1 %.6e kg m/s, at step 2 over |J_1| %+.4f\n",
                layers1[0], r.layers2[0], 1e3 * h1, 1e3 * h2, r.no_predecessor, r.rows, r.ratio, r.J1, r.sheet2[0]);
    std::fflush(stdout);
    return r;
}

// (c9): a layer thinner than half a cell (the file's comment)
static TraceCase RunSharedCase() {
    const json up = {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.2}}};
    json scene = LayerScene({up, up}, {0, 1}, "c_c9");
    scene["scene"]["box"]["sheets"][1]["mesh"] = WriteMovedPlate(0.3 * kDx, "plate_10x10_dz0.3.obj").string();   // 0.3 dx above
    air::AirSolver solver(scene);
    TraceCase r;
    r.n_sheets = 2;
    const double h1 = 0.003;   // the plates 0.307 dx up: the lower plate's walls stay on z = 256 dx, the upper plate's move to 257 dx
    const auto s1 = solver.step_prescribed(0.0, h1);
    assert(s1.second.solve.converged == 1);
    int count[kMaxSheets], layers1[kMaxSheets];
    WallLayers(solver, 2, layers1, count);
    assert(count[0] == 2704 && layers1[0] == kLower && count[1] == 0);   // each face keeps the nearer crossing, the lower plate's
    r.J1 = SumJ(solver.last_commit_J());
    const std::vector<float> x1 = air::ReadLeafChannel(solver, 4);
    const std::unordered_map<long long, int> index1 = IndexCells(solver);
    assert(solver.flowmap_phase() == 1);
    const double h2 = std::min(0.001, s1.second.dt_cfl);
    const auto s2 = solver.step_prescribed(h1, h2);
    assert(s2.second.solve.converged == 1);
    WallLayers(solver, 2, r.layers2, count);
    assert(r.layers2[0] == kLower && r.layers2[1] == kUpper && count[0] == 2704 && count[1] == 2704);
    assert(solver.ledger_values().phase == 1);
    r.no_predecessor = solver.ledger_values().trace_no_predecessor;
    r.shared_face = solver.ledger_values().trace_shared_face;
    r.J2 = SumJ(solver.last_commit_J());
    double sum[kMaxSheets], norm[kMaxSheets];
    SheetImpulses(solver, 2, sum, norm);
    for (int k = 0; k < 2; ++k) r.sheet2[k] = sum[k] / std::abs(r.J1);
    const std::vector<float> P2 = air::ReadLeafChannel(solver, 5);
    const std::unordered_map<long long, int> index2 = IndexCells(solver);
    double sum_dP = 0, sum_jump = 0;
    const int lo = int(std::ceil((0.48) / kDx - 0.5)), hi = int(std::floor((0.52) / kDx - 0.5));   // centres within 2 cm of 0.5 m
    for (int i = lo; i <= hi; ++i)
        for (int j = lo; j <= hi; ++j) {
            const auto a2 = index2.find(Key(kFine, i, j, kLower)), b2 = index2.find(Key(kFine, i, j, kUpper));
            const auto a1 = index1.find(Key(kFine, i, j, kLower)), b1 = index1.find(Key(kFine, i, j, kLower - 1));
            assert(a1 != index1.end() && b1 != index1.end() && a2 != index2.end() && b2 != index2.end());
            sum_dP += double(P2[a2->second]) - double(P2[b2->second]);
            sum_jump += double(x1[a1->second]) - double(x1[b1->second]);
            ++r.rows;
        }
    assert(sum_jump != 0);
    r.ratio = sum_dP / sum_jump;
    std::printf("(c9) the plates 0.3 dx apart, walls at z = %d dx (the upper plate none) at step 1 and %d, %d dx at step 2 (h_1 %.4g ms, h_2 "
                "%.4g ms), %d shared faces and %d walls without a predecessor at step 2; over %d columns sum (P_2(256) - P_2(257)) / sum "
                "(x_1(256) - x_1(255)) %.4f; J_1 %.6e kg m/s, at step 2 over |J_1| the pair %+.4f, the lower sheet %+.4f, the upper %+.4f\n",
                layers1[0], r.layers2[0], r.layers2[1], 1e3 * h1, 1e3 * h2, r.shared_face, r.no_predecessor, r.rows, r.ratio, r.J1,
                r.J2 / std::abs(r.J1), r.sheet2[0], r.sheet2[1]);
    std::fflush(stdout);
    return r;
}

struct ClampResult {
    ClampCase c1, c2, c3, c4, c5, c6;
    TraceCase c7, c8, c9;
};

// the bound on each sheet's |sum_f J_f| / |J_1|, the pair's and the ratios: test_air_gauge (a)'s on the single plate's layer change
constexpr double kBound = 0.10;

static ClampResult TestClamp() {
    const json still = {{"type", "static"}};
    const json up = {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.2}}};
    const json down = {{"type", "impulsive"}, {"velocity", {0.0, 0.0, -0.2}}};
    ClampResult r;
    // the sheets move together: (c3) both up (folded_layers_1cells.json's motion), (c5) both down, (c4) two cells apart, both up
    r.c3 = RunClampCase("c3", {up, up}, {0, 1}, kLower, kLower - 1, true);
    assert(r.c3.layers2[0] == kLower + 1 && r.c3.layers2[1] == kUpper + 1);
    r.c5 = RunClampCase("c5", {down, down}, {0, 1}, kLower, kLower + 1, true);
    assert(r.c5.layers2[0] == kLower - 1 && r.c5.layers2[1] == kUpper - 1);
    r.c4 = RunClampCase("c4", {up, up}, {0, 2}, kLower + 1, kLower + 2, true);
    assert(r.c4.layers2[0] == kLower + 1 && r.c4.layers2[1] == kLower + 3);
    // one sheet departs: (c1) the upper, (c2) the lower, (c6) the top of three
    r.c1 = RunClampCase("c1", {still, up}, {0, 1}, kLower, kLower + 1, false);
    assert(r.c1.layers2[0] == kLower && r.c1.layers2[1] == kUpper + 1);
    r.c2 = RunClampCase("c2", {down, still}, {0, 1}, kLower, kLower - 1, false);
    assert(r.c2.layers2[0] == kLower - 1 && r.c2.layers2[1] == kUpper);
    r.c6 = RunClampCase("c6", {still, still, up}, {0, 1, 2}, kLower + 1, kLower + 2, false);
    assert(r.c6.layers2[0] == kLower && r.c6.layers2[1] == kLower + 1 && r.c6.layers2[2] == kLower + 3);
    // (c7) the edge of a shorter layer, (c8) the fallback
    r.c7 = RunEdgeCase();
    r.c8 = RunFallbackCase();
    // (c9) a layer thinner than half a cell: its cells sample the mean of both sides of the shared previous face
    r.c9 = RunSharedCase();
    // the bounds, after every case has printed its numbers
    for (const ClampCase* c : {&r.c3, &r.c5, &r.c4}) {
        assert(std::abs(c->ratio) <= kBound);
        assert(std::abs(c->J2) <= kBound * std::abs(c->J1));                                  // the pair's sum
        for (int k = 0; k < c->n_sheets; ++k) assert(std::abs(c->sheet2[k]) <= kBound);   // each sheet's
    }
    for (const ClampCase* c : {&r.c1, &r.c2, &r.c6}) assert(c->ratio <= kBound);
    for (const ClampCase* c : {&r.c1, &r.c2, &r.c3, &r.c4, &r.c5, &r.c6}) assert(c->no_predecessor == 0);
    assert(r.c7.ratio <= kBound && r.c7.no_predecessor == 0);
    for (int k = 0; k < 2; ++k) assert(std::abs(r.c7.sheet2[k]) <= kBound);
    assert(r.c8.no_predecessor > 0 && std::abs(r.c8.ratio) <= kBound);
    assert(r.c9.shared_face == 2704 && r.c9.no_predecessor == 0 && std::abs(r.c9.ratio) <= kBound);
    assert(std::abs(r.c9.J2) <= kBound * std::abs(r.c9.J1));
    for (int k = 0; k < 2; ++k) assert(std::abs(r.c9.sheet2[k]) <= kBound);
    return r;
}

// ------------------------------------------------------------------------------------------------------------ replay

// the replay of a scene run (the file's comment above): returns 0, or 1 for a file it cannot read
static int Replay(const std::string& name, const std::string& csv, int stride) {
    std::ifstream in(csv);
    std::string line;
    if (!in || !std::getline(in, line) || line != "step,t,h,Jx,Jy,Jz,J_norm,n_walls") {
        std::fprintf(stderr, "replay: %s is not an air_run J_per_step.csv\n", csv.c_str());
        return 1;
    }
    std::vector<std::pair<double, double>> steps;   // (t, h)
    std::vector<double> file_Jz;
    while (std::getline(in, line)) {
        std::stringstream ss(line);
        std::string field[8];
        for (std::string& f : field) std::getline(ss, f, ',');
        steps.emplace_back(std::stod(field[1]), std::stod(field[2]));
        file_Jz.push_back(std::stod(field[5]));
    }
    json scene = Scene(name, "replay_" + name);
    if (stride > 0) scene["scene"]["flowmap_stride"] = stride;
    air::AirSolver solver(scene);
    const std::vector<int> tris = SheetTriangles(scene);
    double J1 = 0;
    for (size_t k = 0; k < steps.size(); ++k) {
        solver.step_prescribed(steps[k].first, steps[k].second);
        // per sheet sum_f J_f n_f . e_z (n_f its triangle's normal at the step's start, where the walls are) and sum_f |J_f|
        const std::vector<double> x = SheetPositions(scene, steps[k].first);
        const air::WallList walls = solver.walls();
        const std::vector<double>& J = solver.last_commit_J();
        double sum[2] = {0, 0}, norm[2] = {0, 0};
        for (int w = 0; w < walls.n; ++w) {
            const int t3 = 3 * walls.host_walls[w].triangle, s = walls.host_walls[w].triangle / kPlateTris;
            assert(s < 2);
            double e1[3], e2[3];
            for (int a = 0; a < 3; ++a) {
                const double o = x[3 * size_t(tris[t3]) + a];
                e1[a] = x[3 * size_t(tris[t3 + 1]) + a] - o, e2[a] = x[3 * size_t(tris[t3 + 2]) + a] - o;
            }
            const double n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
            sum[s] += J[w] * n[2] / std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            norm[s] += std::abs(J[w]);
        }
        if (k == 0) J1 = std::abs(sum[0] + sum[1]);
        std::printf("replay %s step %zu (t %.10g, h %.10g, phase %d, %lld faces replaced, %d walls without a predecessor, %d shared faces): over "
                    "|J_1| the sheets' sum_f J_f n_f . e_z %+.4f (the file's %+.4f), the lower sheet's %+.4f (sum_f |J_f| %.4f), the upper's %+.4f "
                    "(%.4f)\n",
                    name.c_str(), k + 1, steps[k].first, steps[k].second, solver.ledger_values().phase, solver.ledger_values().faces_replaced_sl,
                    solver.ledger_values().trace_no_predecessor, solver.ledger_values().trace_shared_face, (sum[0] + sum[1]) / J1,
                    file_Jz[k] / std::abs(file_Jz[0]), sum[0] / J1, norm[0] / J1, sum[1] / J1, norm[1] / J1);
        std::fflush(stdout);
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc >= 4 && std::string(argv[1]) == "replay") return Replay(argv[2], argv[3], argc > 4 ? std::atoi(argv[4]) : 0);
    const std::string only = argc > 1 ? argv[1] : "";
    auto run = [&](const char* part) { return only.empty() || only == part; };
    fs::create_directories(kOut);
    std::vector<LayerRun> a;
    if (run("a") || run("d")) a = TestLayers();
    std::vector<SealResult> b;
    if (run("b")) b = TestSeal();
    ClampResult c;
    if (run("c")) c = TestClamp();
    char part_a[1024] = "", part_b[512] = "", part_c[2048] = "";
    if (!a.empty())
        std::snprintf(part_a, sizeof part_a, "(a) walls per layer at 1, 2, 4 cells apart %d/%d, %d/%d, %d/%d (the single plate 2704), none "
                      "shared; the V at 60 and 20 degrees %d/%d and %d/%d (alone %d/%d and %d/%d), %d and %d shared, all to the nearer "
                      "crossing; (b1) one component, a pocket with A_W 0; (d) robin_solve iterations, the pair against the first plate "
                      "alone: %d/%d, %d/%d, %d/%d, V60 %d/%d, V20 %d/%d (commit %d/%d at 1 cell); ",
                      a[0].walls[0], a[0].walls[1], a[1].walls[0], a[1].walls[1], a[2].walls[0], a[2].walls[1], a[3].walls[0], a[3].walls[1], a[4].walls[0],
                      a[4].walls[1], a[3].single[0], a[3].single[1], a[4].single[0], a[4].single[1], a[3].shared, a[4].shared, a[0].iters.robin,
                      a[0].iters_single.robin, a[1].iters.robin, a[1].iters_single.robin, a[2].iters.robin, a[2].iters_single.robin, a[3].iters.robin,
                      a[3].iters_single.robin, a[4].iters.robin, a[4].iters_single.robin, a[0].iters.commit, a[0].iters_single.commit);
    if (!b.empty())
        std::snprintf(part_b, sizeof part_b, "(b2) the sealing 90 cm plates 1, 2, 4 cells apart: a middle pocket of A_W %.6f m^2 (2 x 0.875^2); "
                      "robin_solve iterations %d, %d, %d against the single plate's %d (commit %d, %d, %d against %d); ", b[1].middle_area_W,
                      b[1].iters.robin, b[2].iters.robin, b[3].iters.robin, b[0].iters.robin, b[1].iters.commit, b[2].iters.commit,
                      b[3].iters.commit, b[0].iters.commit);
    if (run("c"))
        std::snprintf(part_c, sizeof part_c, "(c) the trace's side at a layer change, over |J_1|: the sheets moving together, each sheet's "
                      "sum_f J_f at step 2, the pair's and the ratio of P to the first commit's jump: both up %+.4f and %+.4f, the pair %+.4f, "
                      "ratio %.4f; both down %+.4f and %+.4f, %+.4f, %.4f; two cells apart, both up %+.4f and %+.4f, %+.4f, %.4f; one sheet "
                      "departing, the ratio of the sandwiched cell's P against the joining cell's and each sheet's sum_f J_f (the widening "
                      "layer's suction): the upper plate %.4f (%+.4f and %+.4f), the lower plate %.4f (%+.4f and %+.4f), the top of three %.4f "
                      "(%+.4f, %+.4f and %+.4f); the edge of a shorter layer in a stream %.4f (each sheet %+.4f and %+.4f); the fallback (a plate "
                      "two faces up in a step) %d walls without a predecessor, ratio %.4f, the sheet %+.4f; a layer thinner than half a "
                      "cell (two plates 0.3 dx apart sharing their previous faces), the mean of both sides: %d shared faces, %d walls without "
                      "a predecessor, ratio %.4f, each sheet %+.4f and %+.4f",
                      c.c3.sheet2[0], c.c3.sheet2[1], c.c3.J2 / std::abs(c.c3.J1), c.c3.ratio, c.c5.sheet2[0], c.c5.sheet2[1],
                      c.c5.J2 / std::abs(c.c5.J1), c.c5.ratio, c.c4.sheet2[0], c.c4.sheet2[1], c.c4.J2 / std::abs(c.c4.J1), c.c4.ratio,
                      c.c1.ratio, c.c1.sheet2[0], c.c1.sheet2[1], c.c2.ratio, c.c2.sheet2[0], c.c2.sheet2[1], c.c6.ratio, c.c6.sheet2[0],
                      c.c6.sheet2[1], c.c6.sheet2[2], c.c7.ratio, c.c7.sheet2[0], c.c7.sheet2[1], c.c8.no_predecessor, c.c8.ratio, c.c8.sheet2[0],
                      c.c9.shared_face, c.c9.no_predecessor, c.c9.ratio, c.c9.sheet2[0], c.c9.sheet2[1]);
    std::printf("test_air_folded: OK%s (%s%s%s)\n", only.empty() ? "" : (" [" + only + " only]").c_str(), part_a, part_b, part_c);
    return 0;
}
