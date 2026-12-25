// Sheets, the band and the wall build (S2 P2, sections 4.1, 4.6, 4.12, 7 tests 1 and 4; src/air/walls.h, src/air/sheets.h)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The sheets are the plate asset/air/plate_10x10.obj (10 x 10 cm, 800 triangles, centred at (0.5, 0.5, 0.5) m, normal +z)
// and its second triangulation plate_10x10_alt.obj, both from tool/gen_air_assets.py, rotated and moved by this test,
// which writes the moved meshes as OBJ files and gives them to AirSolver as the scene's "sheets" (scene.box.sheets). The
// scenes are a closed 1 m box (coarse_level 1: the NEUMANN layer is 6.25 cm thick) without flow, so the band alone
// refines; one step runs through AirSolver::step_prescribed. dx_6 = 1/512 m is the cell size of level 6.
// (0) the assets: 800 triangles, area 0.01 m^2 to 1e-9 each; the motions' positions and velocities; the new scene keys
//     are strict (an unknown key, a missing sigma_s, a bad motion type, band_cells 1 and rho -1 fail naming the key),
//     and Run_FluidEuler refuses a scene with sheets (only AirSolver steps them);
// (a) staircase identities (S2 section 7 test 1, CM App. C): the plate at normals (0,0,1), (1,1,1)/sqrt3, (1,2,3)/sqrt14,
//     centred at (0.5, 0.5, 0.5) + (0.3, 0.6, 0.45) dx_6 (off the grid's symmetry planes), fine_level 5 and 6:
//     sum A_f |tau_f| / A_t in [0.98, 1.02] and sum A_f tau_f^2 / (A_t sum_a |n_a|^3) in [0.95, 1.05] at level 6, the
//     level-5 error (the larger of the two identities') larger than the level-6 one at every normal; and per wall:
//     tau = the plate's normal component along the axis, barycentric weights in [0, 1] summing to 1, area dx^2, the
//     list in canonical order, as many wall bits on the grid as walls;
// (b) once per edge: the two triangulations give the same wall count, on the axis-aligned plate centred at
//     (0.5, 0.5, 0.5) (the main diagonal of the first one passes exactly through cell centres: crossings with an exact
//     zero against a shared edge) and on the (1,2,3) plate;
// (c) the NEUMANN rule (fine_level 6, the floor layer's top at z = 0.0625 m): the plate at z = 0.0630 m (within the
//     first half cell above the layer: the face it crosses has the NEUMANN cell below it) makes no wall, at
//     z = 0.0655 m (between the second and third fluid cells' centres, 33.5 and 34.5 dx_6) and at z = 0.0644 m (between
//     the first and second, 32.5 and 33.5 dx_6) it makes walls; in all three runs no wall has a NEUMANN cell on either
//     side and every wall lies between two leaf cells of level 6;
// (d) solid faces: with "known": true the wall list is empty, the solid faces are as many as (a)'s walls of the same
//     plate and every one of them has its bit;
// (e) the open layer: a plate 3 cm from an open side (z+ open, the plate at z = 0.97 m, in the 6.25 cm layer) throws,
//     with "open" in the message;
// (f) the moving sheet (S2 section 7 test 4): the plate scaled to 20 x 20 cm, normal +z, moving at 0.25 m/s with steps
//     of 1/128 s (one cell of level 6 per step, "impulsive") for 50 steps through step_prescribed, once in its plane
//     (+x, at z = 260.3 dx_6, the band crossing tile boundaries every 8 steps) and once along its normal (+z, the band
//     crossing a layer of tiles every 8 steps and straddling two in 6 of 8): at every step every wall lies between two
//     leaf cells of level 6, neither NEUMANN nor DIRICHLET; the lists' dilation is K = band_cells + 1 = 3 cells; the
//     locked leaf tiles (all of level 6) are the step's band tiles and number between 1/2 and 3/2 of
//     N_band = A sum_a |n_a| (ceil((2K + 1) / 8) + 1) / T^2 (T = 8 dx_6; A sum_a |n_a| of the mesh: 327.68 tiles). The
//     10 cm plate cannot hold the 3/2 along its normal: its dilated width of 7.15 tiles always takes 8, 64 tiles a layer
//     for N_band's 40.96, 128 = 1.5625 N_band on two layers; at 20 cm, 14 or 15 tiles for 12.8. In the plane run, at
//     step 2 the reseeding seeds particles in the cells that hold a wall bit on the grid of step 1 (the masked type test:
//     the seeding region is a refine box around the plate's path; the air stays at rest, so the particles stay where they
//     were seeded);
// (g) the tile-hash load (S2 section 4.6): the init estimate counts the sheets' band (a 1.2 m plate in a 2 m box at
//     fine_level 7 is refused before the grid exists, naming level 7); the run-time check after the adaptation throws
//     naming the level when the level's tiles exceed 3/4 of the hash (a test-only capacity, air::SetTileHashCapacity,
//     equal to the tile count the step reaches), and only warns between 1/2 and 3/4 (a capacity of 1.9 times it);
// (h) orientation (CM section 3.1): the plate and the plate with every triangle's corners in the other order give the
//     same walls (tile, cell, axis, triangle), tau exactly negated and the same weights per corner: the (1,2,3) plate
//     of (a), and the axis-aligned plate exactly at the height of a row of cell centres (z = 260.5 dx_6), whose walls
//     are the faces below those centres, one per column, for both orientations (the face above them, whose lower end is
//     on the plane, is not a wall);
// (i) a triangle of no area (three collinear corners with distinct ids) in a small mesh is refused at the upload, the
//     message naming it.
#include "Common.h"                  // json, as FluidEulerInitializer.h needs it
#include "FluidEulerInitializer.h"   // Run_FluidEuler
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_walls";
static const fs::path kPlate = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kPlateAlt = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10_alt.obj";
constexpr uint8_t kDirichlet = 0x1, kNeumann = 0x4, kWallBits = 0x70;   // PoissonTile.h, wall_block.cuh
constexpr double kStep = 1.0 / 200;                                                      // the static runs' step size

static double CellSize(int level) { return 0.125 / double(1 << level); }

static bool Contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

// ------------------------------------------------------------------------------------------------ meshes and scenes

// the rotation taking +z to the unit vector n (Rodrigues; the identity for +z)
static void RotationZTo(const double n_in[3], double R[3][3]) {
    double n[3] = {n_in[0], n_in[1], n_in[2]};
    const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    for (double& c : n) c /= len;
    const double c = n[2];
    const double axis[3] = {-n[1], n[0], 0.0};   // z x n
    const double s = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1]);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) R[i][j] = i == j ? 1.0 : 0.0;
    if (s == 0) return;
    const double k[3] = {axis[0] / s, axis[1] / s, axis[2] / s};
    const double K[3][3] = {{0, -k[2], k[1]}, {k[2], 0, -k[0]}, {-k[1], k[0], 0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double kk = 0;
            for (int m = 0; m < 3; ++m) kk += K[i][m] * K[m][j];
            R[i][j] += s * K[i][j] + (1 - c) * kk;
        }
}

// the plate `asset` rotated about its centre (0.5, 0.5, 0.5) so that its normal is n, scaled by `scale` and moved to
// the centre c, written as kOut / name, every triangle's corners in the other order with flip (A, C, B for A, B, C: the
// normal -n); returns its path
static fs::path WritePlate(const fs::path& asset, const double n[3], const double c[3], const std::string& name, double scale = 1.0,
                           bool flip = false) {
    const air::ObjMesh mesh = air::ReadObj(asset.string());
    double R[3][3];
    RotationZTo(n, R);
    fs::create_directories(kOut);
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v) {
        const double r[3] = {mesh.x[3 * v] - 0.5, mesh.x[3 * v + 1] - 0.5, mesh.x[3 * v + 2] - 0.5};
        double p[3];
        for (int i = 0; i < 3; ++i) p[i] = c[i] + scale * (R[i][0] * r[0] + R[i][1] * r[1] + R[i][2] * r[2]);
        std::fprintf(f, "v %.17g %.17g %.17g\n", p[0], p[1], p[2]);
    }
    for (int t = 0; t < mesh.n_triangles(); ++t)
        std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + (flip ? 2 : 1)] + 1, mesh.tris[3 * t + (flip ? 1 : 2)] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

static json Closed() {
    return {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
}

// one sheet of the scene: an interface sheet with sigma_s 0.08 kg/m^2, or a known one (no sigma_s)
static json Sheet(const fs::path& mesh, bool known = false, const json& motion = json{{"type", "static"}}) {
    json s = {{"mesh", mesh.string()}, {"motion", motion}};
    if (known) s["known"] = true;
    else s["sigma_s"] = 0.08;
    return s;
}

// a box scene of domain^3 m without flow, fine_level, the sheets; refine (a refine object) only when given
static json Scene(int fine_level, const json& sheets, const std::string& tag, const json& boundary = Closed(), const json& refine = json(), int domain = 1) {
    json box = {{"domain_tiles", {domain, domain, domain}}, {"boundary", boundary}, {"inflow_velocity", {0.0, 0.0, 0.0}},
                {"rho", 1.2},          {"band_cells", 2},     {"sheets", sheets}};
    if (!refine.is_null()) box["refine"] = refine;
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

// the leaf cells of the newest grid by (level, i, j, k)
struct Cells {
    std::vector<air::LeafCell> list;
    std::unordered_map<long long, size_t> index;
    explicit Cells(air::AirSolver& solver) : list(air::LeafCells(solver)) {
        for (size_t n = 0; n < list.size(); ++n) index[Key(list[n].level, list[n].ijk[0], list[n].ijk[1], list[n].ijk[2])] = n;
    }
    static long long Key(int level, int i, int j, int k) { return ((((long long)level << 16 | i) << 16 | j) << 16) | k; }
    const air::LeafCell* find(int level, int i, int j, int k) const {
        const auto it = index.find(Key(level, i, j, k));
        return it == index.end() ? nullptr : &list[it->second];
    }
};

// every wall bit of the newest grid: on a leaf cell of level, whose lower neighbour along the bit's axis is a leaf cell
// of level too, neither of them NEUMANN nor DIRICHLET; returns the bits (wall and solid faces)
static int CheckWallBits(const Cells& cells, int level, const char* what) {
    int bits = 0, bad = 0;
    for (const air::LeafCell& c : cells.list)
        for (int a = 0; a < 3; ++a) {
            if (!(c.type & (0x10 << a))) continue;
            ++bits;
            int n[3] = {c.ijk[0], c.ijk[1], c.ijk[2]};
            --n[a];
            const air::LeafCell* below = cells.find(level, n[0], n[1], n[2]);
            const bool ok = c.level == level && below && !((c.type | below->type) & (kNeumann | kDirichlet));
            if (!ok && bad++ < 5)
                std::fflush(stdout), std::fprintf(stderr, "%s: the wall bit %d of cell (%d, %d, %d) level %d type 0x%x: lower neighbour %s type 0x%x\n", what, a,
                                                 c.ijk[0], c.ijk[1], c.ijk[2], c.level, c.type, below ? "found" : "missing", below ? below->type : 0);
        }
    assert(bad == 0);
    return bits;
}

// ------------------------------------------------------------------------------------------------------------ (0)

static void CheckAssetsAndKeys() {
    for (const fs::path& p : {kPlate, kPlateAlt}) {
        const air::ObjMesh m = air::ReadObj(p.string());
        assert(m.n_triangles() == 800 && m.n_vertices() == 441);
        assert(std::abs(air::MeshArea(m) - 0.01) <= 1e-9);
    }
    // the motions: positions and the velocity over a step
    {
        air::SheetSet set;
        air::SceneSheet s;
        s.rest.x = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        s.rest.tris = {0, 1, 2};
        set.vertex_offset = {0};
        set.n_vertices = 3;
        set.tris = {0, 1, 2};
        // impulsive: at rest before 0, then x0 + v t
        s.motion.type = air::Motion::Type::Impulsive;
        s.motion.velocity[0] = 0.0, s.motion.velocity[1] = 0.0, s.motion.velocity[2] = 0.25;
        set.sheets = {s};
        assert(set.positions(-1.0)[2] == 0.0 && set.positions(2.0)[2] == 0.5);
        const std::vector<double> v = set.velocity(0.0, 1.0 / 128);
        assert(v[2] == 0.25 && v[5] == 0.25 && v[0] == 0.0);
        // rotate: a quarter turn about z through the origin takes (1, 0, 0) to (0, 1, 0)
        set.sheets[0].motion = air::Motion();
        set.sheets[0].motion.type = air::Motion::Type::Rotate;
        set.sheets[0].motion.axis[0] = 0, set.sheets[0].motion.axis[1] = 0, set.sheets[0].motion.axis[2] = 1;
        set.sheets[0].motion.rate = 3.14159265358979323846 / 2;
        const std::vector<double> r = set.positions(1.0);
        assert(std::abs(r[0]) < 1e-12 && std::abs(r[1] - 1) < 1e-12 && std::abs(r[2]) < 1e-12);
        // oscillate: amplitude sin(2 pi f t) along the axis
        set.sheets[0].motion = air::Motion();
        set.sheets[0].motion.type = air::Motion::Type::Oscillate;
        set.sheets[0].motion.axis[0] = 1, set.sheets[0].motion.axis[1] = 0, set.sheets[0].motion.axis[2] = 0;
        set.sheets[0].motion.amplitude = 0.002, set.sheets[0].motion.frequency = 2;
        assert(std::abs(set.positions(0.125)[0] - 1.002) < 1e-12);
        // keyframes: half way between the identity and a half turn about z, translated by (0, 0, 1) -> (0, 0, 2)
        set.sheets[0].motion = air::Motion();
        set.sheets[0].motion.type = air::Motion::Type::Keyframes;
        air::Keyframe k0, k1;
        k0.t = 0, k1.t = 2;
        k0.translation[2] = 1, k1.translation[2] = 2;
        k1.quaternion[0] = 0, k1.quaternion[3] = 1;   // a half turn about z
        set.sheets[0].motion.keyframes = {k0, k1};
        const std::vector<double> q = set.positions(1.0);   // a quarter turn, z + 1.5
        assert(std::abs(q[0]) < 1e-12 && std::abs(q[1] - 1) < 1e-12 && std::abs(q[2] - 1.5) < 1e-12);
    }
    // the keys are strict: each error names its key
    const double up[3] = {0, 0, 1}, mid[3] = {0.5, 0.5, 0.5};
    const fs::path plate = WritePlate(kPlate, up, mid, "keys_plate.obj");
    auto refused = [](json scene, const std::string& key) {
        try {
            air::AirSolver solver(scene);
        } catch (const std::string& msg) {   // Cirrus's Error (rho, band_cells)
            return Contains(msg, key);
        } catch (const std::exception& e) {   // the sheets' parse (std::runtime_error)
            return Contains(e.what(), key);
        }
        return false;
    };
    json bad = Sheet(plate);
    bad["sigma"] = 0.08;   // a misspelled key
    assert(refused(Scene(5, json::array({bad}), "keys"), "sigma"));
    json no_sigma = Sheet(plate);
    no_sigma.erase("sigma_s");
    assert(refused(Scene(5, json::array({no_sigma}), "keys"), "sigma_s"));
    assert(refused(Scene(5, json::array({Sheet(plate, false, json{{"type", "wobble"}})}), "keys"), "type"));
    assert(refused(Scene(5, json::array({Sheet(plate, false, json{{"type", "impulsive"}, {"velocity", {0, 0, 1}}, {"amplitude", 1}})}), "keys"),
                   "amplitude"));
    json band = Scene(5, json::array({Sheet(plate)}), "keys");
    band["scene"]["box"]["band_cells"] = 1;
    assert(refused(band, "band_cells"));
    json rho = Scene(5, json::array({Sheet(plate)}), "keys");
    rho["scene"]["box"]["rho"] = -1.0;
    assert(refused(rho, "rho"));
    // a scene with sheets is AirSolver's: Run_FluidEuler (the Driver) refuses it
    bool driver_refused = false;
    try {
        json j = Scene(5, json::array({Sheet(plate)}), "keys");
        Run_FluidEuler(j);
    } catch (const std::string& msg) {
        driver_refused = Contains(msg, "AirSolver");
    }
    assert(driver_refused);
}

// ------------------------------------------------------------------------------------------------- (a), (b), (d)

struct StaticRun {
    air::WallBuildCounts counts;
    std::vector<air::Wall> walls;
    int bits = 0;
    double dx_band = 0;
};

// one static step of the scene with the sheets; the walls, the build's counts and the bits on the grid
static StaticRun RunStatic(const json& scene, int level, const char* what) {
    air::AirSolver solver(scene);
    const std::pair<air::StepInfo, air::CommitInfo> step = solver.step_prescribed(0.0, kStep);
    StaticRun run;
    run.counts = air::LastWallBuild(solver);
    const air::WallList list = solver.walls();
    run.walls.assign(list.host_walls, list.host_walls + list.n);
    run.dx_band = step.first.dx_band;
    assert(step.first.n_walls == list.n && step.first.n_walls == run.counts.n_walls && step.first.n_band_tiles == run.counts.n_band_tiles);
    assert(run.dx_band == CellSize(level));
    run.bits = CheckWallBits(Cells(solver), level, what);
    assert(run.bits == run.counts.n_walls + run.counts.n_solid_faces);
    return run;
}

// (a) at one normal and level: the two identity ratios; the per-wall properties
static void Identities(const double n_in[3], int level, double& r1, double& r2, int& n_walls) {
    const double dx6 = CellSize(6);
    const double centre[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, 0.5 + 0.45 * dx6};
    const std::string name = "a_" + std::to_string(int(n_in[0])) + std::to_string(int(n_in[1])) + std::to_string(int(n_in[2])) + "_L" + std::to_string(level);
    const fs::path mesh = WritePlate(kPlate, n_in, centre, name + ".obj");
    const double At = air::MeshArea(air::ReadObj(mesh.string()));
    const StaticRun run = RunStatic(Scene(level, json::array({Sheet(mesh)}), name), level, "(a)");
    double n[3] = {n_in[0], n_in[1], n_in[2]};
    const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    double cube = 0;
    for (double& c : n) c /= len, cube += std::abs(c * c * c);
    const double dx = CellSize(level);
    double s1 = 0, s2 = 0;
    for (size_t w = 0; w < run.walls.size(); ++w) {
        const air::Wall& f = run.walls[w];
        s1 += f.area * std::abs(f.tau);
        s2 += f.area * f.tau * f.tau;
        assert(f.area == dx * dx && f.axis >= 0 && f.axis < 3 && f.cell >= 0 && f.cell < 512 && f.triangle >= 0 && f.triangle < 800);
        // tau is the normal of the triangle's float corners (5 mm edges, coordinates near 0.5 m, an ulp of 6e-8 m): 1e-5
        assert(std::abs(f.tau - n[f.axis]) < 1e-4);
        assert(f.b[0] >= 0 && f.b[1] >= 0 && f.b[2] >= 0 && std::abs(f.b[0] + f.b[1] + f.b[2] - 1) < 1e-12);
        if (w > 0) {   // canonical order: (tile, cell, axis) strictly increasing
            const air::Wall& p = run.walls[w - 1];
            assert(std::make_tuple(p.tile, p.cell, p.axis) < std::make_tuple(f.tile, f.cell, f.axis));
        }
    }
    assert(run.counts.n_solid_faces == 0 && run.counts.n_band_tiles > 0);
    r1 = s1 / At;
    r2 = s2 / (At * cube);
    n_walls = int(run.walls.size());
}

// (b) the wall count of a plate (asset) at normal n and centre c, fine_level 6
static int WallCount(const fs::path& asset, const double n[3], const double c[3], const std::string& name) {
    const fs::path mesh = WritePlate(asset, n, c, name + ".obj");
    return RunStatic(Scene(6, json::array({Sheet(mesh)}), name), 6, "(b)").counts.n_walls;
}

// ------------------------------------------------------------------------------------------------------------ (c)

static int NeumannRun(double z, const std::string& name) {
    const double dx6 = CellSize(6);
    const double up[3] = {0, 0, 1}, centre[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, z};
    const fs::path mesh = WritePlate(kPlate, up, centre, name + ".obj");
    const StaticRun run = RunStatic(Scene(6, json::array({Sheet(mesh)}), name), 6, "(c)");
    assert(run.counts.n_band_tiles > 0 && run.counts.n_solid_faces == 0);
    return run.counts.n_walls;
}

// ------------------------------------------------------------------------------------------------------------ (f)

struct MovingResult {
    int steps = 0, locked_min = 1 << 30, locked_max = 0, walls_min = 1 << 30, walls_max = 0, dilation = 0;
    long long seeded_in_walled = 0, seeded_step2 = 0;
    double estimate = 0;
};

// A sum_a |n_a| of a mesh: sum over its triangles of A_t (|n_x| + |n_y| + |n_z|) (m^2)
static double ProjectedArea(const air::ObjMesh& m) {
    double s = 0;
    for (int t = 0; t < m.n_triangles(); ++t) {
        const double* a = &m.x[3 * m.tris[3 * t]];
        const double* b = &m.x[3 * m.tris[3 * t + 1]];
        const double* c = &m.x[3 * m.tris[3 * t + 2]];
        const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        s += 0.5 * (std::abs(u[1] * v[2] - u[2] * v[1]) + std::abs(u[2] * v[0] - u[0] * v[2]) + std::abs(u[0] * v[1] - u[1] * v[0]));
    }
    return s;
}

// the 20 cm plate, normal +z, centred at `centre`, moving along `dir` (a unit axis) at one cell of level 6 per step for
// 50 steps through step_prescribed (impulsive); every step: every wall bit between two leaf cells of level 6, neither
// NEUMANN nor DIRICHLET, the dilation K = 3, the locked leaf tiles all of level 6, as many as the band tiles, and within
// [1/2, 3/2] of N_band. With reseed, a refine box around the path seeds particles, and the particles seeded at step 2 in
// the cells walled on the grid of step 1 are counted (the air stays at rest)
static MovingResult MovingSheet(const double centre[3], const double dir[3], bool reseed, const std::string& tag) {
    const double dx6 = CellSize(6), h = 1.0 / 128, v = 0.25, T = 8 * dx6;   // v h = dx_6: one cell per step
    assert(v * h == dx6);
    const double up[3] = {0, 0, 1};
    const fs::path mesh = WritePlate(kPlate, up, centre, tag + "_plate.obj", 2.0);
    const double band_area = ProjectedArea(air::ReadObj(mesh.string()));   // A sum_a |n_a|
    // the walled cells (z = 260.5 dx_6) and their neighbours in z, along the 20 cm plate's 0.1 m path in x
    const json refine = {{"spheres", json::array()}, {"boxes", {{{"min", {0.39, 0.39, 0.506}}, {"max", {0.71, 0.61, 0.511}}}}}, {"initial", false}};
    const json motion = {{"type", "impulsive"}, {"velocity", {v * dir[0], v * dir[1], v * dir[2]}}};
    const json scene = Scene(6, json::array({Sheet(mesh, false, motion)}), tag, Closed(), reseed ? refine : json());
    air::AirSolver solver(scene);
    MovingResult r;
    std::set<std::tuple<int, int, int>> walled;   // the cells with a wall bit on the grid of step 1
    for (int s = 0; s < 50; ++s) {
        const double t = s * h;
        const std::pair<air::StepInfo, air::CommitInfo> step = solver.step_prescribed(t, h);
        const air::StepInfo& info = step.first;
        // the step's dilation and N_band = A sum_a |n_a| (ceil((2K + 1) / 8) + 1) / T^2
        const int K = air::LastWallBuild(solver).dilation_cells;
        assert(K == 2 + 1);   // band_cells + ceil(h |v| / dx_6), |v| h = dx_6 up to the rounding of (x(t + h) - x(t)) / h
        r.dilation = K;
        r.estimate = band_area * ((2 * K + 1 + 7) / 8 + 1) / (T * T);
        const Cells cells(solver);
        const int bits = CheckWallBits(cells, 6, tag.c_str());
        const std::vector<int> locked = air::LockedLeafTiles(solver);
        int locked_total = 0;
        for (size_t level = 0; level < locked.size(); ++level) {
            if (level != 6) assert(locked[level] == 0);   // the band is refined to fine_level
            locked_total += locked[level];
        }
        const bool in_bound = locked_total >= r.estimate / 2 && locked_total <= 1.5 * r.estimate;
        if (locked_total != info.n_band_tiles || !in_bound || info.n_walls <= 0 || bits != info.n_walls)
            std::fflush(stdout), std::fprintf(stderr, "(%s) step %d: %d locked leaf tiles, %d band tiles, N_band %.2f; %d walls, %d bits\n", tag.c_str(), s + 1,
                                             locked_total, info.n_band_tiles, r.estimate, info.n_walls, bits);
        assert(locked_total == info.n_band_tiles);
        assert(in_bound);
        assert(info.n_walls > 0 && bits == info.n_walls);
        assert(step.second.solve.converged == 1);
        r.locked_min = std::min(r.locked_min, locked_total), r.locked_max = std::max(r.locked_max, locked_total);
        r.walls_min = std::min(r.walls_min, info.n_walls), r.walls_max = std::max(r.walls_max, info.n_walls);
        if (reseed && s == 0) {
            for (const air::LeafCell& c : cells.list)
                if (c.type & kWallBits) walled.insert({c.ijk[0], c.ijk[1], c.ijk[2]});
            assert(!walled.empty());
        }
        if (reseed && s == 1) {   // step 2 reseeded on the grid of step 1 at t = h; the air is at rest, the particles where they were seeded
            const std::vector<float> pos = air::ParticlePositions(solver);
            const std::vector<double> born = air::ParticleStartTimes(solver);
            for (size_t p = 0; p < born.size(); ++p) {
                if (born[p] != t) continue;
                ++r.seeded_step2;
                const int i = int(std::floor(pos[3 * p] / dx6)), j = int(std::floor(pos[3 * p + 1] / dx6)), k = int(std::floor(pos[3 * p + 2] / dx6));
                r.seeded_in_walled += walled.count({i, j, k});
            }
            if (r.seeded_in_walled == 0)
                std::fflush(stdout), std::fprintf(stderr, "(%s) step 2: %lld particles seeded, none in the %zu cells walled at step 1\n", tag.c_str(), r.seeded_step2,
                                                 walled.size());
            assert(r.seeded_in_walled > 0);
        }
        ++r.steps;
    }
    return r;
}

// ------------------------------------------------------------------------------------------------------------ (h)

// the plate at normal n and centre c, and the same plate with every triangle's corners in the other order: the same walls
// (tile, cell, axis, triangle), tau exactly negated, the weights the same per corner (the flipped triangle's corners are
// A, C, B); with walled, also the same cells holding the same bits, which it returns. Returns the walls
static int Orientation(const double n[3], const double c[3], const std::string& name, std::vector<air::LeafCell>* walled = nullptr) {
    const fs::path a = WritePlate(kPlate, n, c, name + ".obj"), b = WritePlate(kPlate, n, c, name + "_flipped.obj", 1.0, true);
    std::vector<air::Wall> walls[2];
    for (int k = 0; k < 2; ++k) {
        air::AirSolver solver(Scene(6, json::array({Sheet(k ? b : a)}), k ? name + "_flipped" : name));
        const std::pair<air::StepInfo, air::CommitInfo> step = solver.step_prescribed(0.0, kStep);
        const air::WallList list = solver.walls();
        walls[k].assign(list.host_walls, list.host_walls + list.n);
        const Cells cells(solver);
        assert(CheckWallBits(cells, 6, "(h)") == step.first.n_walls);
        if (walled) {
            std::vector<air::LeafCell> bits;
            for (const air::LeafCell& cell : cells.list)
                if (cell.type & kWallBits) bits.push_back(cell);
            if (k == 0) *walled = bits;
            else {   // the same cells hold the same bits
                assert(bits.size() == walled->size());
                for (size_t i = 0; i < bits.size(); ++i)
                    assert(bits[i].level == (*walled)[i].level && bits[i].type == (*walled)[i].type &&
                           std::equal(bits[i].ijk, bits[i].ijk + 3, (*walled)[i].ijk));
            }
        }
    }
    size_t differ = 0;
    if (walls[0].size() == walls[1].size())
        for (size_t w = 0; w < walls[0].size(); ++w) {
            const air::Wall &x = walls[0][w], &y = walls[1][w];
            const bool same = x.tile == y.tile && x.cell == y.cell && x.axis == y.axis && x.triangle == y.triangle && y.tau == -x.tau &&
                              std::abs(y.b[0] - x.b[0]) < 1e-12 && std::abs(y.b[1] - x.b[2]) < 1e-12 && std::abs(y.b[2] - x.b[1]) < 1e-12;
            differ += !same;
        }
    if (walls[0].size() != walls[1].size() || differ || walls[0].empty())
        std::fflush(stdout), std::fprintf(stderr, "(h) %s: %zu walls, %zu flipped, %zu differ\n", name.c_str(), walls[0].size(), walls[1].size(), differ);
    assert(walls[0].size() == walls[1].size() && differ == 0 && !walls[0].empty());
    return int(walls[0].size());
}

// ------------------------------------------------------------------------------------------------------------ (i)

// a small mesh: triangle 0 a right triangle, triangle 1 three collinear corners (vertices 0, 3, 1, along y = 0.45);
// returns the message of the step's refusal ("" without one)
static std::string DegenerateRun() {
    fs::create_directories(kOut);
    const fs::path path = kOut / "i_degenerate.obj";
    {
        std::ofstream f(path);
        f << "v 0.45 0.45 0.5\nv 0.55 0.45 0.5\nv 0.45 0.55 0.5\nv 0.5 0.45 0.5\nf 1 2 3\nf 1 4 2\n";
        assert(f);
    }
    try {
        air::AirSolver solver(Scene(5, json::array({Sheet(path)}), "i"));
        solver.step_prescribed(0.0, kStep);
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

// ------------------------------------------------------------------------------------------------------------ (g)

// the init estimate: the band of a 1.2 m plate at fine_level 7, N_band = 1.44 m^2 x 2 / (1/128 m)^2 = 47,186 tiles (K = 3:
// two layers), fills half of level 7's hash (2^16 entries), so AirSolver's FluidEuler::init refuses the scene before the
// grid exists
static bool EstimateRefuses() {
    const double up[3] = {0, 0, 1}, centre[3] = {1.0 + 0.3 / 1024, 1.0 + 0.6 / 1024, 1.0 + 0.45 / 1024};
    const fs::path mesh = WritePlate(kPlate, up, centre, "g_big_plate.obj", 12.0);
    try {
        air::AirSolver solver(Scene(7, json::array({Sheet(mesh)}), "g_big", Closed(), json(), 2));
    } catch (const std::string& msg) {
        return Contains(msg, "level 7");
    }
    return false;
}

// the run-time check at fine_level 6 against a capacity of `entries` for level 6; returns the message of its throw
// ("" without one) and the level-6 tiles the step reached
static std::string LoadRun(long long entries, int& tiles6) {
    const double dx6 = CellSize(6);
    const double up[3] = {0, 0, 1}, centre[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, 0.5 + 0.45 * dx6};
    const fs::path mesh = WritePlate(kPlate, up, centre, "g_plate.obj");
    air::AirSolver solver(Scene(6, json::array({Sheet(mesh)}), "g_load"));
    if (entries > 0) air::SetTileHashCapacity(solver, 6, entries);
    try {
        solver.step_prescribed(0.0, kStep);
    } catch (const std::runtime_error& e) {
        return e.what();
    }
    tiles6 = air::TileCountsPerLevel(solver)[6];
    return "";
}

int main() {
    fs::remove_all(kOut);   // no mesh or dump of an earlier run may stand in for this one
    fs::create_directories(kOut);

    CheckAssetsAndKeys();   // (0)

    // (a)
    const double normals[3][3] = {{0, 0, 1}, {1, 1, 1}, {1, 2, 3}};
    double worst6 = 0, err5_min = 1e30;
    int walls6[3] = {0, 0, 0}, walls5[3] = {0, 0, 0};
    double ratios[3][2][2];   // [normal][level 5, 6][identity]
    for (int k = 0; k < 3; ++k) {
        double r5a, r5b, r6a, r6b;
        Identities(normals[k], 5, r5a, r5b, walls5[k]);
        Identities(normals[k], 6, r6a, r6b, walls6[k]);
        ratios[k][0][0] = r5a, ratios[k][0][1] = r5b, ratios[k][1][0] = r6a, ratios[k][1][1] = r6b;
        const double err5 = std::max(std::abs(r5a - 1), std::abs(r5b - 1)), err6 = std::max(std::abs(r6a - 1), std::abs(r6b - 1));
        if (!(r6a >= 0.98 && r6a <= 1.02 && r6b >= 0.95 && r6b <= 1.05 && err5 > err6))
            std::fflush(stdout), std::fprintf(stderr, "(a) normal %d: level-6 ratios %.5f %.5f, error %.2e at level 5 and %.2e at level 6\n", k, r6a, r6b, err5, err6);
        assert(r6a >= 0.98 && r6a <= 1.02);
        assert(r6b >= 0.95 && r6b <= 1.05);
        assert(err5 > err6);
        worst6 = std::max(worst6, err6);
        err5_min = std::min(err5_min, err5);
    }

    // (b)
    const double up[3] = {0, 0, 1}, mid[3] = {0.5, 0.5, 0.5};
    const double dx6 = CellSize(6), off[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, 0.5 + 0.45 * dx6};
    const int b_std = WallCount(kPlate, up, mid, "b_std_z"), b_alt = WallCount(kPlateAlt, up, mid, "b_alt_z");
    const int b_std2 = WallCount(kPlate, normals[2], off, "b_std_123"), b_alt2 = WallCount(kPlateAlt, normals[2], off, "b_alt_123");
    if (b_std != b_alt || b_std2 != b_alt2)
        std::fflush(stdout), std::fprintf(stderr, "(b) wall counts: axis-aligned %d and %d, (1,2,3) %d and %d\n", b_std, b_alt, b_std2, b_alt2);
    assert(b_std == b_alt && b_std2 == b_alt2 && b_std > 0 && b_std2 > 0);

    // (c)
    const int c_0630 = NeumannRun(0.0630, "c_0630"), c_0655 = NeumannRun(0.0655, "c_0655"), c_0644 = NeumannRun(0.0644, "c_0644");
    if (c_0630 != 0 || c_0655 <= 0 || c_0644 <= 0)
        std::fflush(stdout), std::fprintf(stderr, "(c) walls: %d at z = 0.0630, %d at z = 0.0655, %d at z = 0.0644\n", c_0630, c_0655, c_0644);
    assert(c_0630 == 0 && c_0655 > 0 && c_0644 > 0);

    // (d)
    const fs::path d_mesh = WritePlate(kPlate, up, off, "d_plate.obj");
    const StaticRun d = RunStatic(Scene(6, json::array({Sheet(d_mesh, true)}), "d"), 6, "(d)");
    assert(d.walls.empty() && d.counts.n_walls == 0);
    assert(d.counts.n_solid_faces == walls6[0] && d.bits == d.counts.n_solid_faces);

    // (e)
    const double e_centre[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, 0.97};
    const fs::path e_mesh = WritePlate(kPlate, up, e_centre, "e_plate.obj");
    json open_top = Closed();
    open_top["z+"] = "open";
    std::string e_msg;
    try {
        air::AirSolver solver(Scene(6, json::array({Sheet(e_mesh)}), "e", open_top));
        solver.step_prescribed(0.0, kStep);
    } catch (const std::runtime_error& e) {
        e_msg = e.what();
    }
    if (!Contains(e_msg, "open")) std::fflush(stdout), std::fprintf(stderr, "(e) the build did not refuse the open layer: \"%s\"\n", e_msg.c_str());
    assert(Contains(e_msg, "open"));

    // (f): in the plate's plane, at a height whose band (3 cells either side) stays within one layer of level-6 tiles,
    // and along its normal
    const double f_centre[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, 260.3 * dx6}, along_x[3] = {1, 0, 0}, along_z[3] = {0, 0, 1};
    const MovingResult f = MovingSheet(f_centre, along_x, true, "f");
    const MovingResult fz = MovingSheet(off, along_z, false, "f_normal");

    // (g)
    assert(EstimateRefuses());
    int tiles6 = 0, unused = 0;
    assert(LoadRun(0, tiles6).empty() && tiles6 > 0);
    const std::string g_throw = LoadRun(tiles6, unused);
    const std::string g_warn = LoadRun((long long)(1.9 * tiles6), unused);
    if (!Contains(g_throw, "level 6") || !g_warn.empty())
        std::fflush(stdout), std::fprintf(stderr, "(g) %d level-6 tiles; capacity %d: \"%s\"; capacity %d: \"%s\"\n", tiles6, tiles6, g_throw.c_str(),
                                         int(1.9 * tiles6), g_warn.c_str());
    assert(Contains(g_throw, "level 6") && g_warn.empty());

    // (h)
    const int h_walls = Orientation(normals[2], off, "h_123");
    std::vector<air::LeafCell> h_cells;
    const double h_centre[3] = {0.5 + 0.3 * dx6, 0.5 + 0.6 * dx6, 260.5 * dx6};   // exactly the height of the centres of k = 260
    const int h_walls_z = Orientation(up, h_centre, "h_centres", &h_cells);
    std::set<std::pair<int, int>> columns;
    for (const air::LeafCell& c : h_cells) {
        assert((c.type & kWallBits) == 0x40 && c.level == 6 && c.ijk[2] == 260);   // the z face below the centre, only
        columns.insert({c.ijk[0], c.ijk[1]});
    }
    assert(int(columns.size()) == h_walls_z && int(h_cells.size()) == h_walls_z);   // one wall per column

    // (i)
    const std::string i_msg = DegenerateRun();
    if (!Contains(i_msg, "triangle 1")) std::fflush(stdout), std::fprintf(stderr, "(i) the degenerate triangle was not refused: \"%s\"\n", i_msg.c_str());
    assert(Contains(i_msg, "triangle 1"));

    std::string identities;
    for (int k = 0; k < 3; ++k) {
        char line[256];
        std::snprintf(line, sizeof line, "%s(%g,%g,%g): L5 %.4f %.4f (%d walls), L6 %.4f %.4f (%d walls)", k ? "; " : "", normals[k][0], normals[k][1],
                      normals[k][2], ratios[k][0][0], ratios[k][0][1], walls5[k], ratios[k][1][0], ratios[k][1][1], walls6[k]);
        identities += line;
    }
    std::printf("test_air_walls: OK ((0) assets, motions, strict keys; (a) %s, level-6 error <= %.2e, level-5 >= %.2e; (b) %d = %d and %d = %d walls; "
                "(c) %d, %d and %d walls at z = 0.0630, 0.0655, 0.0644 m; (d) %d solid faces, no wall; (e) refused: %s; (f) 20 cm plate, K %d, "
                "N_band %.2f: in its plane %d steps, %d-%d locked tiles (%.3f-%.3f N_band), %d-%d walls, %lld of %lld particles seeded at step 2 in "
                "step 1's walled cells; along its normal %d-%d locked tiles (%.3f-%.3f N_band), %d-%d walls; (g) the estimate refuses level 7, the "
                "check level 6 at %d tiles; (h) %d walls with either orientation, and %d at a row of cell centres, one per column; (i) refused: %s)\n",
                identities.c_str(), worst6, err5_min, b_std, b_alt, b_std2, b_alt2, c_0630, c_0655, c_0644, d.counts.n_solid_faces, e_msg.c_str(),
                f.dilation, f.estimate, f.steps, f.locked_min, f.locked_max, f.locked_min / f.estimate, f.locked_max / f.estimate, f.walls_min,
                f.walls_max, f.seeded_in_walled, f.seeded_step2, fz.locked_min, fz.locked_max, fz.locked_min / fz.estimate, fz.locked_max / fz.estimate,
                fz.walls_min, fz.walls_max, tiles6, h_walls, h_walls_z, i_msg.c_str());
    return 0;
}
