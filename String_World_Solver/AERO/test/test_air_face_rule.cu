// The face rule, the wall bits and the side table (S2 P3, P4, section 4.2; src/air/face_rule.cuh, src/air/wall_block.cuh)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The walls are synthetic: there is no sheet yet (a later S2 task builds walls from one), so they are set by hand through
// the hooks of src/air/air_test_hooks.h, which run inside air (a test cannot include FluidEuler.h or the walls' device
// headers, air_euler_handle.h says why).
// The scene: a closed 1 m box (every side neumann, no flow), coarse_level 1, fine_level 3 (h = 1/64 m) on the refine box
// [0.25, 0.75]^3 m, which "initial" refines at frame 0. The walls: the lower z faces of the level-3 cells with k = k0
// whose centres lie in that cube, a 32 x 32 patch at z = k0 h; each face has bit 6 (4 + axis z) and the slot
// {tau 1, gamma g, datum 0} in its tile's block. With k0 = 32 the patch lies on a boundary of the level-3 tiles, so the
// cells below it are the last layer of their tiles and their upper faces' slots are in the + neighbour tiles (the halo
// loads of GMGSolver.cu); with k0 = 36 it lies inside the tiles. (a), (b), (c) and (f) run on both.
// (a) symmetry: <A u, v> = <u, A v> for 20 random pairs, with g = 0.5 and g = 0, to 1e-5 relative to the sum of the
//     dot's absolute terms, sum_c |(A u)_c v_c|, the scale of its rounding (the dot itself can nearly cancel: relative to
//     it the operator without walls already differs by up to 3e-5 in float). The pairs are random on every INTERIOR leaf
//     cell, and again on the 4 layers of cells around the patch only, where a wall read on one side of its face and not
//     on the other would weigh about 1e-3;
// (b) scaling, g = 0.5: A e_c for the cell c just above the patch equals the operator without walls except on the walled
//     face, whose coefficient is 0.5 times the open one (in the rows of c and of the cell below it); the diagonal (the
//     Gauss-Seidel smoother's D, calc_diag) of every cell next to the patch is half a face coefficient lower, and of
//     every other cell unchanged; the gradient of e_c on the walled face is 0.5 times the open one, on the other faces
//     unchanged;
// (c) decoupling, g = 0: A x of an x supported below the patch is exactly 0 above it (without walls it is not); its
//     gradient leaves the walled faces at 0;
// (f) the solve: GMGSolver::solve (the operator, the smoother and the restriction through the face rule) converges on
//     a dipole across the patch, to an x with |A x - b| <= 1e-4 |b| for the operator with the walls, which the operator
//     without them misses by more than 1e-2 |b| (this case is not in the plan's list; it covers the smoother and the
//     restriction with walls);
// (d) masking: one begin_step (FluidEuler::AdvanceBegin) from the grid with the walls, k0 = 32: the new grid holds the
//     same wall bits (the type assignment keeps them) and the walled cells hold as many particles as without walls,
//     8 each (the reseeding test masks the bits; upstream's whole-byte test reseeds none of them);
// (e) no walls: test_air_solver_split's procedure on app/config/air/box_smokesphere.json to frame 3, Run_FluidEuler (the
//     Driver) against AirSolver, each in a child process, where every level-6 leaf tile of AirSolver's new grid points at
//     a block of closed slots (gamma 0) before each commit but no wall bit is set: the same steps (sizes within 1e-5), a
//     byte-identical frame 0, and at frame 3 the same leaf tiles with byte-identical cell types, no wall bit, and every
//     channel within 1e-5 relative L2 (the float-atomic noise of two Driver runs is about 5e-7, test_air_solver_split);
// (g) the clear (not in the plan's list): with a solid sphere in the cube, a wall on the face between a fluid cell and
//     the sphere cell below it keeps its velocity through FluidEuler::applyVelocityBC, whose face clear zeroes that face
//     when it is not a wall.
#include "Common.h"
#include "FluidEulerInitializer.h"
#include "air_dump.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <random>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kBase = fs::path(CS_TEST_OUTPUT_DIR) / "air_face_rule";
constexpr uint8_t kWallBitZ = 0x40;   // bit 4 + axis z of the type byte (src/air/wall_block.cuh)
constexpr uint8_t kWallBits = 0x70;   // bits 4-6
constexpr int kLevel = 3;             // fine_level
constexpr double kH = 1.0 / 64;       // its cell size (m)
constexpr int kPatchLo = 16, kPatchHi = 47;   // the patch's cells along x and y: centres in [0.25, 0.75] m
static const double kCubeLo[3] = {0.25, 0.25, 0.25}, kCubeHi[3] = {0.75, 0.75, 0.75};

// ------------------------------------------------------------------------------------------------ the scene, the cells

static json closed_sides() {
    return {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
}

// a scene file's JSON: the closed 1 m box with the refined cube (the driver object only gives AirSolver its CFL number)
static json face_rule_scene() {
    const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", closed_sides()}, {"inflow_velocity", {0.0, 0.0, 0.0}},
                      {"refine", {{"spheres", json::array()}, {"boxes", {{{"min", {0.25, 0.25, 0.25}}, {"max", {0.75, 0.75, 0.75}}}}}, {"initial", true}}}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", kLevel}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kBase / "scene").string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

// the leaf cells of the newest grid (air::LeafCells), with an index by (level, i, j, k)
struct Cells {
    std::vector<air::LeafCell> list;
    std::unordered_map<long long, size_t> index;
    explicit Cells(air::AirSolver& solver) : list(air::LeafCells(solver)) {
        for (size_t n = 0; n < list.size(); ++n) index[key(list[n].level, list[n].ijk[0], list[n].ijk[1], list[n].ijk[2])] = n;
    }
    static long long key(int level, int i, int j, int k) { return ((((long long)level << 16 | i) << 16 | j) << 16) | k; }
    size_t at(int level, int i, int j, int k) const {
        const auto it = index.find(key(level, i, j, k));
        assert(it != index.end());
        return it->second;
    }
    size_t size() const { return list.size(); }
    bool interior(size_t n) const { return (list[n].type & INTERIOR) != 0; }
    // a level-3 cell of the patch's columns, i and j in [16, 47]
    bool in_columns(size_t n) const {
        const air::LeafCell& c = list[n];
        return c.level == kLevel && c.ijk[0] >= kPatchLo && c.ijk[0] <= kPatchHi && c.ijk[1] >= kPatchLo && c.ijk[1] <= kPatchHi;
    }
    // the cell's centre along z (m)
    double centre_z(size_t n) const { return (list[n].ijk[2] + 0.5) * (0.125 / double(1 << list[n].level)); }
};

static double dot(const std::vector<float>& a, const std::vector<float>& b) {
    double s = 0;
    for (size_t n = 0; n < a.size(); ++n) s += double(a[n]) * double(b[n]);
    return s;
}

static double norm(const std::vector<float>& a) { return std::sqrt(dot(a, a)); }

static bool close_to(double a, double b, double rel) { return std::abs(a - b) <= rel * std::max(std::abs(a), std::abs(b)); }

// the walls of the patch at k0 with conductance factor gamma; returns the number of wall faces (32 x 32)
static int set_patch(air::AirSolver& solver, int k0, float gamma) {
    const int faces = air::SetWallPlane(solver, kLevel, 2, k0, kCubeLo, kCubeHi, 1.f, gamma, 0.f);
    assert(faces == (kPatchHi - kPatchLo + 1) * (kPatchHi - kPatchLo + 1));
    return faces;
}

// ------------------------------------------------------------------------------------------- (a), (b), (c), (f)

// sum_n |a_n b_n|, in double
static double dot_abs(const std::vector<float>& a, const std::vector<float>& b) {
    double s = 0;
    for (size_t n = 0; n < a.size(); ++n) s += std::abs(double(a[n]) * double(b[n]));
    return s;
}

// (a) <A u, v> = <u, A v> for 20 random pairs, uniform in [-1, 1] on the INTERIOR leaf cells (around_patch: only on the
// level-3 cells of the patch's columns with k0 - 2 <= k <= k0 + 1), 0 elsewhere; returns the largest difference relative
// to the dots' absolute terms
static double check_symmetry(air::AirSolver& solver, const Cells& cells, std::mt19937& rng, int k0, bool around_patch) {
    std::uniform_real_distribution<float> uniform(-1.f, 1.f);
    auto random_vector = [&] {
        std::vector<float> x(cells.size(), 0.f);
        for (size_t n = 0; n < x.size(); ++n) {
            const bool around = cells.in_columns(n) && cells.list[n].ijk[2] >= k0 - 2 && cells.list[n].ijk[2] <= k0 + 1;
            if (cells.interior(n) && (!around_patch || around)) x[n] = uniform(rng);
        }
        return x;
    };
    double worst = 0;
    for (int pair = 0; pair < 20; ++pair) {
        const std::vector<float> u = random_vector(), v = random_vector();
        const std::vector<float> Au = air::ApplyNegativeLaplacian(solver, u), Av = air::ApplyNegativeLaplacian(solver, v);
        const double scale = 0.5 * (dot_abs(Au, v) + dot_abs(u, Av));
        assert(scale > 0);
        worst = std::max(worst, std::abs(dot(Au, v) - dot(u, Av)) / scale);
    }
    return worst;
}

// (b) with g = 0.5 on the patch at k0, against the same grid without walls
static void check_scaling(air::AirSolver& solver, const Cells& cells, int k0) {
    const size_t c = cells.at(kLevel, 32, 32, k0), below = cells.at(kLevel, 32, 32, k0 - 1);
    assert(cells.interior(c) && cells.interior(below));
    std::vector<float> e(cells.size(), 0.f);
    e[c] = 1.f;

    air::ClearWalls(solver);
    const std::vector<float> y_open = air::ApplyNegativeLaplacian(solver, e), d_open = air::ApplyNegativeLaplacian(solver, e, true),
                             u_open = air::ApplyGradient(solver, e);
    set_patch(solver, k0, 0.5f);
    const std::vector<float> y_wall = air::ApplyNegativeLaplacian(solver, e), d_wall = air::ApplyNegativeLaplacian(solver, e, true),
                             u_wall = air::ApplyGradient(solver, e);

    // the operator: the walled face couples c and the cell below with half the open coefficient (-h for two level-3
    // cells, A being the volume-integrated -Laplacian); every other entry of A e_c is the open one
    const double face = kH;   // K_geom h^3 = h^3 / h^2
    if (!(close_to(y_open[below], -face, 1e-6) && y_wall[below] == 0.5f * y_open[below] && close_to(y_wall[c], y_open[c] - 0.5 * face, 1e-6)))
        std::fflush(stdout), std::fprintf(stderr, "(b) k0 %d: A e_c below %.9g (open %.9g), at c %.9g (open %.9g)\n", k0, y_wall[below],
                                         y_open[below], y_wall[c], y_open[c]);
    assert(close_to(y_open[below], -face, 1e-6) && close_to(y_open[c], 6 * face, 1e-6));
    assert(y_wall[below] == 0.5f * y_open[below]);
    assert(close_to(y_wall[c], y_open[c] - 0.5 * face, 1e-6));
    for (size_t n = 0; n < cells.size(); ++n)
        if (n != c && n != below) assert(y_wall[n] == y_open[n]);

    // the diagonal: every cell next to the patch, above it (k0) or below (k0 - 1), half a face coefficient lower
    int walled = 0;
    for (size_t n = 0; n < cells.size(); ++n) {
        const bool next_to_patch = cells.in_columns(n) && (cells.list[n].ijk[2] == k0 || cells.list[n].ijk[2] == k0 - 1);
        walled += next_to_patch;
        if (next_to_patch) assert(close_to(d_wall[n], d_open[n] - 0.5 * face, 1e-6));
        else assert(d_wall[n] == d_open[n]);
    }
    assert(walled == 2 * 32 * 32);

    // the gradient of e_c: the walled face (c's lower face along z) gets half the open kick (x+ - x-)/h = 1/h
    assert(close_to(u_open[3 * c + 2], 1.0 / kH, 1e-6) && u_wall[3 * c + 2] == 0.5f * u_open[3 * c + 2]);
    for (size_t n = 0; n < u_open.size(); ++n)
        if (n != 3 * c + 2) assert(u_wall[n] == u_open[n]);
}

// (c) with g = 0 on the patch at k0: an x random on 8 layers of the patch's columns below it
static void check_decoupling(air::AirSolver& solver, const Cells& cells, int k0, std::mt19937& rng) {
    std::uniform_real_distribution<float> uniform(-1.f, 1.f);
    std::vector<float> x(cells.size(), 0.f);
    for (size_t n = 0; n < x.size(); ++n)
        if (cells.in_columns(n) && cells.list[n].ijk[2] >= k0 - 8 && cells.list[n].ijk[2] <= k0 - 1) x[n] = uniform(rng);
    const double plane = k0 * kH;

    air::ClearWalls(solver);
    const std::vector<float> y_open = air::ApplyNegativeLaplacian(solver, x), u_open = air::ApplyGradient(solver, x);
    set_patch(solver, k0, 0.f);
    const std::vector<float> y_wall = air::ApplyNegativeLaplacian(solver, x), u_wall = air::ApplyGradient(solver, x);

    int above_open = 0, above_wall = 0, faces_open = 0, faces_wall = 0;
    for (size_t n = 0; n < cells.size(); ++n) {
        if (cells.centre_z(n) > plane) {
            above_open += y_open[n] != 0.f;
            above_wall += y_wall[n] != 0.f;
        }
        if (cells.in_columns(n) && cells.list[n].ijk[2] == k0) {   // the walled faces
            faces_open += u_open[3 * n + 2] != 0.f;
            faces_wall += u_wall[3 * n + 2] != 0.f;
        }
    }
    if (above_wall != 0 || faces_wall != 0)
        std::fflush(stdout), std::fprintf(stderr, "(c) k0 %d: %d cells above the patch with A x != 0, %d walled faces with a gradient\n", k0, above_wall,
                                         faces_wall);
    assert(above_open > 0 && faces_open > 0);   // without the walls the vector reaches across
    assert(above_wall == 0 && faces_wall == 0);
}

// (f) A x = b for a dipole across the patch at k0 (b = e_c - e_below), with factor gamma; returns the iterations
static int check_solve(air::AirSolver& solver, const Cells& cells, int k0, float gamma, double& residual_wall, double& residual_open) {
    std::vector<float> b(cells.size(), 0.f);
    b[cells.at(kLevel, 32, 32, k0)] = 1.f;
    b[cells.at(kLevel, 32, 32, k0 - 1)] = -1.f;
    set_patch(solver, k0, gamma);
    int iters = 0;
    bool converged = false;
    const std::vector<float> x = air::SolvePoisson(solver, b, iters, converged);
    std::vector<float> r = air::ApplyNegativeLaplacian(solver, x);
    for (size_t n = 0; n < r.size(); ++n) r[n] -= b[n];
    residual_wall = norm(r) / norm(b);
    air::ClearWalls(solver);
    r = air::ApplyNegativeLaplacian(solver, x);
    for (size_t n = 0; n < r.size(); ++n) r[n] -= b[n];
    residual_open = norm(r) / norm(b);
    if (!converged || !(residual_wall <= 1e-4) || !(residual_open > 1e-2))
        std::fflush(stdout), std::fprintf(stderr, "(f) k0 %d gamma %g: %d iterations, converged %d, |Ax - b|/|b| %.3e with the walls, %.3e without\n", k0,
                                         gamma, iters, int(converged), residual_wall, residual_open);
    assert(converged && iters > 0);
    assert(residual_wall <= 1e-4);
    assert(residual_open > 1e-2);
    return iters;
}

// ----------------------------------------------------------------------------------------------------------- (g)

// (g) a sphere of radius 0.05 m in the cube; the first fluid level-3 cell of the cube (in the grid's order) whose lower
// z neighbour is a NEUMANN cell, a sphere cell (the domain's NEUMANN layer is outside the cube), gets a wall on that face,
// which holds 1.5 m/s before the boundary conditions. Returns the cell
static const air::LeafCell* check_clear(std::vector<air::LeafCell>& keep) {
    json scene = face_rule_scene();
    scene["scene"]["box"]["spheres"] = {{{"center", {0.5, 0.5, 0.40625}}, {"radius", 0.05}}};
    air::AirSolver solver(scene);
    const Cells cells(solver);
    size_t c = cells.size();
    for (size_t n = 0; n < cells.size() && c == cells.size(); ++n) {
        const air::LeafCell& cell = cells.list[n];
        if (!cells.in_columns(n) || cell.ijk[2] < kPatchLo || cell.ijk[2] > kPatchHi || !(cell.type & INTERIOR)) continue;
        const auto below = cells.index.find(Cells::key(kLevel, cell.ijk[0], cell.ijk[1], cell.ijk[2] - 1));
        if (below != cells.index.end() && (cells.list[below->second].type & NEUMANN)) c = n;
    }
    assert(c < cells.size());
    const air::LeafCell& cell = cells.list[c];
    double lo[3], hi[3];
    for (int a = 0; a < 3; ++a) lo[a] = (cell.ijk[a] + 0.25) * kH, hi[a] = (cell.ijk[a] + 0.75) * kH;   // its centre only
    std::vector<float> u(3 * cells.size(), 0.f);
    u[3 * c + 2] = 1.5f;

    const std::vector<float> cleared = air::ApplyVelocityBC(solver, u, 0.0);
    const int faces = air::SetWallPlane(solver, kLevel, 2, cell.ijk[2], lo, hi, 1.f, 0.f, 1.5f);
    const std::vector<float> kept = air::ApplyVelocityBC(solver, u, 0.0);
    if (faces != 1 || cleared[3 * c + 2] != 0.f || kept[3 * c + 2] != 1.5f)
        std::fflush(stdout), std::fprintf(stderr, "(g) %d wall faces; the face's velocity after the boundary conditions: %g without the wall, %g with it\n", faces,
                                         cleared[3 * c + 2], kept[3 * c + 2]);
    assert(faces == 1);
    assert(cleared[3 * c + 2] == 0.f);   // not a wall: cleared, as every face next to a NEUMANN cell
    assert(kept[3 * c + 2] == 1.5f);     // a wall: kept
    for (size_t n = 0; n < u.size(); ++n)
        if (n != 3 * c + 2) assert(kept[n] == cleared[n]);
    keep.assign(1, cell);
    return &keep[0];
}

// ----------------------------------------------------------------------------------------------------------- (d)

// the particles in the walled cells of the patch at k0: those whose position falls in one of them, a cell being the
// half-open box [i h, (i + 1) h) per axis, as the reseeding draws its particles
static long long particles_in_patch(air::AirSolver& solver, int k0) {
    const std::vector<float> pos = air::ParticlePositions(solver);
    long long n = 0;
    for (size_t p = 0; p < pos.size() / 3; ++p) {
        int ijk[3];
        for (int a = 0; a < 3; ++a) ijk[a] = int(std::floor(double(pos[3 * p + a]) / kH));
        n += ijk[0] >= kPatchLo && ijk[0] <= kPatchHi && ijk[1] >= kPatchLo && ijk[1] <= kPatchHi && ijk[2] == k0;
    }
    return n;
}

// (d) one begin_step from the grid with the patch at k0 = 32 (g = 0.5), against one from the grid without walls; there
// is no particle at the start (the box scene seeds by reseeding), the flow is zero, so every particle stays where the
// reseeding put it, 8 to a cell. Returns the walled cells and their particles
static void check_masking(int& walled_cells, long long& particles) {
    const int k0 = 32;
    const double step = 1.0 / 200;
    long long plain = 0;
    {
        air::AirSolver solver(face_rule_scene());
        solver.begin_step(0.0, step);
        plain = particles_in_patch(solver, k0);
    }
    air::AirSolver solver(face_rule_scene());
    const int faces = set_patch(solver, k0, 0.5f);
    solver.begin_step(0.0, step);
    const Cells cells(solver);   // the new grid's leaf cells
    int bits = 0, misplaced = 0;
    for (size_t n = 0; n < cells.size(); ++n) {
        const uint8_t wall = cells.list[n].type & kWallBits;
        const bool walled = cells.in_columns(n) && cells.list[n].ijk[2] == k0;
        bits += wall != 0;
        misplaced += walled ? wall != kWallBitZ : wall != 0;
        if (walled) assert((cells.list[n].type & ~kWallBits) == INTERIOR);   // and the type is the one cellType gives
    }
    const long long with_walls = particles_in_patch(solver, k0);
    if (bits != faces || misplaced != 0 || with_walls != plain || plain != 8LL * faces)
        std::fflush(stdout), std::fprintf(stderr, "(d) %d wall faces set; after the step %d bits, %d misplaced; particles in the walled cells: %lld, %lld without walls\n",
                                         faces, bits, misplaced, with_walls, plain);
    assert(bits == faces && misplaced == 0);
    assert(plain == 8LL * faces);
    assert(with_walls == plain);
    walled_cells = faces;
    particles = with_walls;
}

// ----------------------------------------------------------------------------------------------------------- (e)

static fs::path dump_path(const fs::path& dir, int frame) {
    char name[32];
    std::snprintf(name, sizeof name, "fluid%04d.airdump", frame);
    return dir / name;
}

// box_smokesphere.json to frame 3 with a dump every frame, its output in out_dir
static json split_config(const fs::path& out_dir) {
    std::ifstream in(fs::path(CS_TEST_CONFIG_DIR) / "air" / "box_smokesphere.json");
    assert(in);
    json j;
    in >> j;
    j["driver"]["last_frame"] = 3;
    j["driver"]["output_base_dir"] = out_dir.string();
    j["scene"]["dump_stride"] = 1;
    return j;
}

// child "driver": Run_FluidEuler, FluidEuler::Advance stepped by Cirrus's Driver (no wall blocks)
static int run_driver() {
    json j = split_config(kBase / "driver");
    try {
        Run_FluidEuler(j);
    } catch (const std::string& msg) {   // Cirrus's Error()
        std::fprintf(stderr, "driver: %s", msg.c_str());
        return 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "driver: %s\n", e.what());
        return 1;
    }
    return 0;
}

// child "solver": AirSolver stepped by the Driver's step-size rule (test_air_solver_split's run_solver, which says how),
// every level-6 leaf tile of the new grid pointing at a block of closed slots (gamma 0) before the commit, no bit set.
// steps.txt: per step the frame, the size and the tiles given a block
static int run_solver() {
    const fs::path dir = kBase / "solver";
    fs::create_directories(dir);
    json j = split_config(dir);
    const json& d = j.at("driver");
    const int fps = d.at("fps"), last_frame = d.at("last_frame"), fine_level = j.at("scene").at("fine_level");
    const double min_step_frame_fraction = d.at("min_step_frame_fraction");
    const double time_per_frame = 1.0 / fps;
    try {
        air::AirSolver solver(j);
        std::ofstream steps(dir / "steps.txt");
        solver.dump(dump_path(dir, 0).string());
        double math_dt = solver.initial_dt_cfl();
        for (int frame = 1; frame <= last_frame; ++frame) {
            double t = frame * time_per_frame;
            const double next_time = (frame + 1) * time_per_frame;
            while (true) {
                double dt = std::clamp(math_dt, min_step_frame_fraction * time_per_frame, time_per_frame);
                bool last_iter = false;
                if (t + dt >= next_time) {
                    dt = next_time - t;
                    last_iter = true;
                } else if (t + 2 * dt >= next_time) {
                    dt = .5 * (next_time - t);
                }
                solver.begin_step(t, dt);
                const int blocks = air::SetBlocksWithoutBits(solver, fine_level, 0.f);
                const air::CommitInfo c = solver.commit();
                math_dt = c.dt_cfl;
                t += dt;
                char line[256];
                std::snprintf(line, sizeof line, "%d %.17g %d %d\n", frame, dt, blocks, c.solve.converged);
                steps << line;
                if (last_iter) break;
            }
            solver.dump(dump_path(dir, frame).string());
        }
        steps.close();
        return steps ? 0 : 1;
    } catch (const std::string& msg) {
        std::fprintf(stderr, "solver: %s", msg.c_str());
        return 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "solver: %s\n", e.what());
        return 1;
    }
}

// runs this executable with one argument, its stdout into log; the child's exit code
static int run_child(const char* argv0, const char* mode, fs::path log) {
    std::string cmd = "\"" + fs::absolute(argv0).make_preferred().string() + "\" " + mode + " >\"" + log.make_preferred().string() + "\"";
#ifdef _WIN32
    cmd = "\"" + cmd + "\"";   // cmd.exe /c removes the outer pair of quotes
#endif
    return std::system(cmd.c_str());
}

static std::vector<char> read_bytes(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    assert(in);
    return std::vector<char>(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

// (e) the parent's comparison of the two children's runs; returns the steps, the largest relative L2 over the channels
// and the leaf tiles at frame 3
static void check_no_walls(const char* argv0, int& n_steps, double& worst_rel, size_t& tiles) {
    fs::remove_all(kBase / "driver");   // no dump of an earlier run may stand in for this one
    fs::remove_all(kBase / "solver");
    fs::create_directories(kBase);
    for (const char* mode : {"driver", "solver"}) {
        const fs::path log = kBase / (std::string(mode) + ".log");
        const int rc = run_child(argv0, mode, log);
        if (rc != 0) std::fflush(stdout), std::fprintf(stderr, "(e) the %s run failed with exit code %d, its log: %s\n", mode, rc, log.string().c_str());
        assert(rc == 0);
    }

    // the same steps: the Driver's from its log ("frame F dt X", printed by AdvanceBegin), AirSolver's from steps.txt
    std::vector<std::pair<int, double>> drv, sol;
    {
        std::ifstream in(kBase / "driver.log");
        assert(in);
        for (std::string line; std::getline(in, line);) {
            int frame = 0;
            double dt = 0;
            if (std::sscanf(line.c_str(), "#     frame %d dt %lf", &frame, &dt) == 2) drv.emplace_back(frame, dt);
        }
    }
    {
        std::ifstream in(kBase / "solver" / "steps.txt");
        assert(in);
        for (std::string line; std::getline(in, line);) {
            int frame = 0, blocks = 0, converged = 0;
            double dt = 0;
            const int n = std::sscanf(line.c_str(), "%d %lf %d %d", &frame, &dt, &blocks, &converged);
            assert(n == 4 && blocks > 0 && converged == 1);   // every step ran with blocks, and its solve converged
            sol.emplace_back(frame, dt);
        }
    }
    bool same_steps = !drv.empty() && drv.size() == sol.size();
    double dt_dev = 0;
    for (size_t k = 0; same_steps && k < drv.size(); ++k) {
        same_steps = drv[k].first == sol[k].first;
        dt_dev = std::max(dt_dev, std::abs(sol[k].second - drv[k].second) / drv[k].second);
    }
    if (!same_steps || !(dt_dev <= 1e-5))
        std::fflush(stdout), std::fprintf(stderr, "(e) steps: the Driver took %zu, AirSolver %zu; largest relative step size difference %.3e\n", drv.size(),
                                         sol.size(), dt_dev);
    assert(same_steps && dt_dev <= 1e-5);

    // frame 0: byte-identical files
    const auto bytes_d0 = read_bytes(dump_path(kBase / "driver", 0)), bytes_s0 = read_bytes(dump_path(kBase / "solver", 0));
    assert(!bytes_d0.empty() && bytes_d0 == bytes_s0);

    // frame 3: the same leaf tiles, byte-identical cell types without a wall bit, every channel within 1e-5
    const air::Dump a = air::ReadDump(dump_path(kBase / "driver", 3)), b = air::ReadDump(dump_path(kBase / "solver", 3));
    assert(a.h0 == b.h0 && a.max_level == b.max_level && !a.tiles.empty());
    using Key = std::tuple<int, int, int, int>;
    std::map<Key, const air::DumpTile*> b_tiles;
    for (const auto& t : b.tiles) b_tiles[Key(t.level, t.coord[0], t.coord[1], t.coord[2])] = &t;
    size_t missing = 0, type_differs = 0, wall_bits = 0;
    double num[air::kDumpChannels] = {}, den[air::kDumpChannels] = {};
    for (const auto& ta : a.tiles) {
        const auto it = b_tiles.find(Key(ta.level, ta.coord[0], ta.coord[1], ta.coord[2]));
        if (it == b_tiles.end()) { ++missing; continue; }
        const air::DumpTile& tb = *it->second;
        if (std::memcmp(ta.type, tb.type, sizeof ta.type) != 0) { ++type_differs; continue; }
        for (int i = 0; i < air::kDumpCells; ++i) wall_bits += (ta.type[i] & kWallBits) != 0;
        for (int c = 0; c < air::kDumpChannels; ++c)
            for (int i = 0; i < air::kDumpCells; ++i) {
                if (!(ta.type[i] & INTERIOR)) continue;
                const double x = ta.data[c][i], dx = double(tb.data[c][i]) - x;
                num[c] += dx * dx;
                den[c] += x * x;
            }
    }
    worst_rel = 0;
    for (int c = 0; c < air::kDumpChannels; ++c) worst_rel = std::max(worst_rel, std::sqrt(num[c] / (den[c] + 1e-30)));
    if (a.tiles.size() != b.tiles.size() || missing || type_differs || wall_bits || !(worst_rel <= 1e-5))
        std::fflush(stdout), std::fprintf(stderr, "(e) frame 3: %zu and %zu leaf tiles, %zu missing, %zu with other cell types, %zu wall bits, largest relative L2 %.3e\n",
                                         a.tiles.size(), b.tiles.size(), missing, type_differs, wall_bits, worst_rel);
    assert(a.tiles.size() == b.tiles.size() && missing == 0 && type_differs == 0 && wall_bits == 0);
    assert(worst_rel <= 1e-5);
    n_steps = int(sol.size());
    tiles = a.tiles.size();
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "driver") return run_driver();
    if (argc == 2 && std::string(argv[1]) == "solver") return run_solver();
    assert(argc == 1);
    // S7 P6 (the plan's Task 5): the Driver's "frame F dt X" line, which (e) reads from its child's log, is a debug-level line now
    // (Common.h's Debug, AIR_DEBUG_LOG set in the environment); the children inherit the environment
#ifdef _WIN32
    _putenv_s("AIR_DEBUG_LOG", "1");
#else
    setenv("AIR_DEBUG_LOG", "1", 1);
#endif

    std::mt19937 rng(20261005);
    double symmetry = 0;
    int iters[2] = {0, 0};
    double res_wall = 0, res_open = 1e30;
    {
        air::AirSolver solver(face_rule_scene());
        const Cells cells(solver);
        for (int k0 : {32, 36}) {
            for (float gamma : {0.5f, 0.f}) {   // (a)
                set_patch(solver, k0, gamma);
                for (bool around_patch : {false, true}) symmetry = std::max(symmetry, check_symmetry(solver, cells, rng, k0, around_patch));
            }
            check_scaling(solver, cells, k0);              // (b)
            check_decoupling(solver, cells, k0, rng);      // (c)
            for (int g = 0; g < 2; ++g) {                  // (f)
                double rw = 0, ro = 0;
                iters[g] = std::max(iters[g], check_solve(solver, cells, k0, g == 0 ? 0.5f : 0.f, rw, ro));
                res_wall = std::max(res_wall, rw);
                res_open = std::min(res_open, ro);
            }
        }
        if (!(symmetry <= 1e-5)) std::fflush(stdout), std::fprintf(stderr, "(a) largest asymmetry %.3e, relative to the dots' absolute terms\n", symmetry);
        assert(symmetry <= 1e-5);
    }
    std::vector<air::LeafCell> keep;
    const air::LeafCell* cleared_cell = check_clear(keep);   // (g)
    int walled_cells = 0;
    long long particles = 0;
    check_masking(walled_cells, particles);   // (d)
    int n_steps = 0;
    double worst_rel = 0;
    size_t tiles = 0;
    check_no_walls(argv[0], n_steps, worst_rel, tiles);   // (e)

    std::printf("test_air_face_rule: OK ((a) asymmetry <= %.1e; (b) half the coefficient, diagonal and kick on 1024 faces; (c) exact zero across a closed "
                "patch; (f) solves in <= %d (g 0.5) and %d (g 0) iterations, |Ax-b|/|b| <= %.1e with the walls, >= %.1e without; (d) %d wall bits kept, "
                "%lld particles in the walled cells as without walls; (e) %d steps, frame 3 %zu tiles, relative L2 <= %.1e; (g) the wall above sphere cell "
                "(%d, %d, %d) kept by the clear)\n",
                symmetry, iters[0], iters[1], res_wall, res_open, walled_cells, particles, n_steps, tiles, worst_rel, cleared_cell->ijk[0],
                cleared_cell->ijk[1], cleared_cell->ijk[2] - 1);
    return 0;
}
