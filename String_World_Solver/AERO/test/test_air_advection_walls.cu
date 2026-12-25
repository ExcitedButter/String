// Advection at walls (S2 P9, section 4.7, section 7 test 8; src/air/wall_cross.cuh)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The scenes: a 1 m box (S2's 0.5 m box: a box scene is whole metres), coarse_level 1, fine_level 5 (dx = 1/256 m), and the
// static 20 x 20 cm plate normal to x at the centre, asset/air/plate_20x20_x.obj (tool/gen_air_assets.py), an interface sheet
// (sigma_s 0.08) in the plane x = 0.5 m: its walls are the lower x faces of the cells i = 128 of level 5 whose centres lie
// within the plate. Every step runs through AirSolver::begin_prescribed and commit (w_c = tau N v, 0 for the static plate).
// (a), (b) a uniform stream of 2 m/s along x: x- neumann with inflow_velocity [2, 0, 0] (the initial velocity everywhere), x+
//     open, the other four sides neumann; particles seeded only upstream of the plate, in the refine box [0.47, 0.4999] x
//     [0.46, 0.54]^2 m with "initial": true (a refine box seeds; S2 Task 11's seed key will), 20 steps of the CFL step size
//     (cfl 0.5). At step 1 the particles move with the initial 2 m/s, half a cell, so those in the box's last half cell
//     cross the plate.
//     (a) after the 20 steps no particle lies downstream within 2 cells of the plate's projection (0.5 m < x <= 0.5 m + 2 dx,
//         |y - 0.5|, |z - 0.5| <= 0.1 m), and particles_removed_at_walls > 0; the same run with the advection at walls off
//         (air::SetAdvectionAtWalls) leaves particles there (the check bites) with every counter 0.
//     (b) faces_replaced_sl is 0 at step 1 (its chain is the initial grid, which has no walls) and above 0 over the steps
//         from 2 on, and every replaced face (air::RecordReplacedFaces) lies on or behind the plate's plane (x >= 0.5 m, at
//         most 8 cells) within 3 cells of its projection: the band faces just behind the plate's edges, where the flow wraps
//         around them (the replacements come in the steps whose chain is long enough for a back-march to reach around an
//         edge); faces_replaced_sl is 0 at every step of a run without the plate (no sheet) and of a run with the plate
//         parallel to the stream (normal +z, through the centre: walls that the band faces' back-march runs along but never
//         crosses), which also removes no particle.
// (c) the scatter: a closed box without flow; after one step (which refines the band on the grid that becomes last) the
//     particles are replaced by one particle; on the next step's new grid, after the P2G (begin_prescribed: channels 0-2
//     hold uw until the commit):
//     (c1) the particle one cell upstream of the plate (in the cell i = 127, a quarter cell from the plate): uw is exactly 0
//          on every lower face of every leaf cell downstream of the plate (centre x > 0.5 m), the particle's own cell has a
//          weight and scatter_skips > 0; with the advection at walls off the same particle gives the cell downstream of it a
//          weight on all three of its faces (the check bites);
//     (c2) the plate normal to z (walls: the lower z faces of the cells k = 128 in the columns i, j = 102 ... 153) and the
//          particle in the column beyond its +x edge, in the cell (154, 128, 127) a quarter cell below the plate's plane: its
//          targets in the column i = 153 above the plate are reached by walks whose z leg runs at x = 153, one column below
//          the particle's, and crosses the plate there, so uw is exactly 0 on every face of every leaf cell above the plate
//          in its columns (the z face of (153, 128, 129) among them), while the particle's own column above the plate's
//          plane, past the edge, gets a weight; with the advection at walls off that z face gets a weight. (Fix round 1 of
//          the review: a reach test that took the walks' owners within c ... c + 2 per axis missed the z leg at x = c - 1,
//          and the particle scattered over the edge.)
// (d) S7 A15 (the plan's Task 11): the step limit's counters against a host recount (air::TraceStepLimit: the kernels also write
//     each counted particle's and each NFM face's counts into a test buffer, summed on the host), and the counters only count:
//     (d1) particles pushed outside the fluid region: (c)'s closed box after its first step, its particles replaced by four, two in
//          the z- NEUMANN layer (z = 0.03 m: the coarse layer is 0 .. 6.25 cm) and two in the fluid (z = 0.3 m): the next step's
//          particles_erased_outside is 2, and the recount 2;
//     (d2) a forced level mismatch: the same box after its first step, its particles replaced by 128 on the segment along x at
//          y = z = 0.5 m + 3.5 dx from 1.5 dx inside the +x edge of the level-5 leaf cells on that line (from LeafCells) to 17.5 dx
//          beyond it (past the ghost tiles, where the level-5 tiles end), a seventh of a cell apart: the particles whose quadratic
//          stencil reaches a missing level-5 tile (NODATA, FMParticles.cu:1095) are erased by the level rule:
//          particles_erased_level > 0 and equal to the recount;
//     (d3) a sample in a hole and a coarser sample, the tally on its own (air::MarchTally): from 16 points 1 cm outside the domain
//          (x = -0.01 m), on the box of (d1) after its first step, every sample is unresolved; from 16 points in the plate's level-5
//          band (x = 0.5 m - 1.5 dx), on that box, the chain includes the initial grid (no band: step 1 refines it), so some samples
//          are coarser (asserted); on a fresh box after 7 steps, whose chain is the grids of steps 5 and 6, both with the band, none
//          is unresolved or coarser at face level 5 and every one is coarser at face level 6 (the plan's check, run there: the
//          deviation of the box and the extra assertion);
//     (d4) the stream of (a), 6 steps: at every step the three NFM counters equal the per-face recount, nfm_samples > 0;
//     (d5) the counters only count: at steps 3 and 6 of (d4), 4096 face positions of the newest grid marched along its chain with
//          and without the tally give psi and matT bit for bit (air::CompareTalliedMarches: 0 mismatches).
// The summary line gives the counters and the replaced faces per step.
#include "Common.h"   // json
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"   // ReadObj, to write the plate normal to z
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_advection_walls";
static const fs::path kPlateX = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_20x20_x.obj";
constexpr int kLevel = 5;
constexpr double kDx = 0.125 / (1 << kLevel);   // 1/256 m
constexpr double kPlane = 0.5, kHalf = 0.1;     // the plate's plane x = 0.5 m and half side
constexpr int kSteps = 20;

// the plate normal to x, its coordinates cycled (x, y, z) -> (y, z, x): the same plate normal to z, through the centre
static fs::path WritePlateZ() {
    const air::ObjMesh mesh = air::ReadObj(kPlateX.string());
    fs::create_directories(kOut);
    const fs::path path = kOut / "plate_20x20_z.obj";
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v) std::fprintf(f, "v %.17g %.17g %.17g\n", mesh.x[3 * v + 1], mesh.x[3 * v + 2], mesh.x[3 * v]);
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

// a 1 m box scene at fine_level 5 with the plate mesh (none when empty); stream: (a)'s inflow and seeding, else closed and
// at rest without seeding
static json Scene(const fs::path& mesh, bool stream, const std::string& tag) {
    const json boundary = stream ? json{{"x-", "neumann"}, {"x+", "open"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}}
                                 : json{{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
    json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", boundary}, {"inflow_velocity", {stream ? 2.0 : 0.0, 0.0, 0.0}}, {"rho", 1.2}, {"band_cells", 2}};
    if (stream) box["refine"] = {{"boxes", json::array({{{"min", {0.47, 0.46, 0.46}}, {"max", {0.4999, 0.54, 0.54}}}})}, {"initial", true}};
    if (!mesh.empty()) box["sheets"] = json::array({{{"mesh", mesh.string()}, {"sigma_s", 0.08}, {"motion", {{"type", "static"}}}}});
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", kLevel}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 0},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

// the second half of a step: with the scene's sheet commit(w_c = tau N v), the static plate's 0; without, commit()
static air::CommitInfo Commit(air::AirSolver& solver, bool sheet) {
    if (!sheet) return solver.commit();
    const air::WallList walls = solver.walls();
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    assert(int(nv.size()) == walls.n);
    std::vector<double> w_c(walls.n);
    for (int w = 0; w < walls.n; ++w) w_c[w] = walls.host_walls[w].tau * nv[w];
    return solver.commit(w_c.data(), nullptr);
}

struct Run {
    std::vector<air::StepInfo> steps;
    std::vector<std::vector<air::ReplacedFace>> replaced;   // per step
    int downstream = 0;                                     // particles downstream within 2 cells after the last step
    long long removed = 0, replaced_sum = 0, skips = 0;
    long long particles = 0;
};

// (a) and (b): kSteps steps of the stream scene with the mesh (none: no sheet), the advection at walls on or off
static Run RunStream(const fs::path& mesh, bool walls_on, const std::string& tag) {
    const bool sheet = !mesh.empty();
    air::AirSolver solver(Scene(mesh, true, tag));
    if (sheet) {
        air::SetAdvectionAtWalls(solver, walls_on);
        air::RecordReplacedFaces(solver, 1 << 16);
    }
    Run run;
    double t = 0, h = solver.initial_dt_cfl();
    for (int n = 1; n <= kSteps; ++n) {
        const air::StepInfo s = sheet ? solver.begin_prescribed(t, h) : solver.begin_step(t, h);
        run.steps.push_back(s);
        run.replaced.push_back(sheet ? air::ReplacedFaces(solver) : std::vector<air::ReplacedFace>());
        assert(int64_t(run.replaced.back().size()) == std::min<int64_t>(s.faces_replaced_sl, 1 << 16));
        run.removed += s.particles_removed_at_walls, run.replaced_sum += s.faces_replaced_sl, run.skips += s.scatter_skips;
        const air::CommitInfo c = Commit(solver, sheet);
        assert(c.solve.converged == 1);
        t += h;
        h = c.dt_cfl;
    }
    const std::vector<float> x = air::ParticlePositions(solver);
    run.particles = (long long)(x.size() / 3);
    for (size_t p = 0; p + 2 < x.size(); p += 3)
        if (x[p] > kPlane && x[p] <= kPlane + 2 * kDx && std::abs(x[p + 1] - 0.5) <= kHalf && std::abs(x[p + 2] - 0.5) <= kHalf) ++run.downstream;
    return run;
}

// (c) after one step, the particles replaced by the one at p; the uw of the next step's new grid after its P2G (channels 0-2,
// read before the commit), the leaf cells and the step's scatter skips
struct Scattered {
    long long skips = 0;
    std::vector<air::LeafCell> cells;
    std::vector<float> uw[3];
    // the largest, or the smallest, uw of the three lower faces of the leaf cell (i, j, k) of level 5; -1 when it is no leaf
    float at(int i, int j, int k, bool largest) const {
        for (size_t c = 0; c < cells.size(); ++c)
            if (cells[c].level == kLevel && cells[c].ijk[0] == i && cells[c].ijk[1] == j && cells[c].ijk[2] == k)
                return largest ? std::max(std::max(uw[0][c], uw[1][c]), uw[2][c]) : std::min(std::min(uw[0][c], uw[1][c]), uw[2][c]);
        return -1;
    }
    float channel(int a, int i, int j, int k) const {
        for (size_t c = 0; c < cells.size(); ++c)
            if (cells[c].level == kLevel && cells[c].ijk[0] == i && cells[c].ijk[1] == j && cells[c].ijk[2] == k) return uw[a][c];
        return -1;
    }
};

static Scattered ScatterOne(const fs::path& mesh, const float p[3], bool walls_on, const std::string& tag) {
    air::AirSolver solver(Scene(mesh, false, tag));
    const double h = 1e-3;
    const std::pair<air::StepInfo, air::CommitInfo> first = solver.step_prescribed(0.0, h);
    assert(first.first.n_walls == 52 * 52);   // the cells 102 ... 153 across the plate: centres within [0.4, 0.6] m
    air::SetAdvectionAtWalls(solver, walls_on);
    air::SetParticles(solver, std::vector<float>(p, p + 3), h);
    const air::StepInfo s = solver.begin_prescribed(h, h);
    assert(s.n_particles == 1 && s.particles_removed_at_walls == 0 && s.faces_replaced_sl == 0);
    Scattered r;
    r.skips = s.scatter_skips;
    r.cells = air::LeafCells(solver);
    for (int a = 0; a < 3; ++a) r.uw[a] = air::ReadLeafChannel(solver, a);
    return r;
}

// (c1) the plate normal to x, the particle a quarter cell upstream of it: the largest uw of a face of a leaf cell downstream of
// the plate (centre x > 0.5 m)
static float DownstreamMax(const Scattered& r) {
    float m = 0;
    for (size_t c = 0; c < r.cells.size(); ++c) {
        const double h_cell = 0.125 / double(1 << r.cells[c].level);
        if ((r.cells[c].ijk[0] + 0.5) * h_cell > kPlane) m = std::max(m, std::max(std::max(r.uw[0][c], r.uw[1][c]), r.uw[2][c]));
    }
    return m;
}

// (c2) the plate normal to z: the largest uw of a face of a leaf cell of level 5 above the plate in its walled columns (i, j in
// 102 ... 153, k >= 128)
static float AbovePlateMax(const Scattered& r) {
    float m = 0;
    for (size_t c = 0; c < r.cells.size(); ++c) {
        const air::LeafCell& cell = r.cells[c];
        if (cell.level == kLevel && cell.ijk[0] >= 102 && cell.ijk[0] <= 153 && cell.ijk[1] >= 102 && cell.ijk[1] <= 153 && cell.ijk[2] >= 128)
            m = std::max(m, std::max(std::max(r.uw[0][c], r.uw[1][c]), r.uw[2][c]));
    }
    return m;
}

int main() {
    fs::remove_all(kOut);
    fs::create_directories(kOut);

    // (a), (b) the plate across the stream, the advection at walls on and off
    const Run on = RunStream(kPlateX, true, "stream_on");
    const Run off = RunStream(kPlateX, false, "stream_off");
    // (a)
    assert(on.downstream == 0);
    assert(on.removed > 0);
    assert(off.downstream > 0);
    assert(off.removed == 0 && off.replaced_sum == 0 && off.skips == 0);
    // (b) from step 2 on faces are replaced, every one of them on or behind the plate, within 3 cells of its projection
    size_t checked = 0;
    std::string per_step;
    for (int n = 0; n < kSteps; ++n) per_step += (n ? " " : "") + std::to_string(on.steps[n].faces_replaced_sl);
    for (int n = 1; n < kSteps; ++n) {
        for (const air::ReplacedFace& f : on.replaced[n]) {
            const bool behind = f.x[0] >= float(kPlane) && f.x[0] <= kPlane + 8 * kDx;
            const bool within = std::abs(f.x[1] - 0.5) <= kHalf + 3 * kDx && std::abs(f.x[2] - 0.5) <= kHalf + 3 * kDx;
            if (!(behind && within))
                std::fflush(stdout), std::fprintf(stderr, "(b) step %d: a replaced face at (%.6f, %.6f, %.6f) axis %d\n", n + 1, f.x[0], f.x[1], f.x[2], f.axis);
            assert(behind && within);
            ++checked;
        }
    }
    assert(on.steps[0].faces_replaced_sl == 0);   // step 1: last is the initial grid, which has no walls
    assert(on.replaced_sum > 0 && checked == size_t(on.replaced_sum));
    // (b) without the plate, and with the plate parallel to the stream
    const Run none = RunStream(fs::path(), true, "stream_none");
    assert(none.removed == 0 && none.replaced_sum == 0 && none.skips == 0);
    const Run parallel = RunStream(WritePlateZ(), true, "stream_parallel");
    for (const air::StepInfo& s : parallel.steps) assert(s.faces_replaced_sl == 0 && s.particles_removed_at_walls == 0 && s.n_walls > 0);

    // (c1) the scatter across the plate normal to x
    const float p1[3] = {float(kPlane - 0.25 * kDx), float(0.5 + 0.3 * kDx), float(0.5 + 0.6 * kDx)};   // the cell (127, 128, 128)
    const Scattered c1_on = ScatterOne(kPlateX, p1, true, "c1_on"), c1_off = ScatterOne(kPlateX, p1, false, "c1_off");
    const float own_on = c1_on.at(127, 128, 128, true), next_on = c1_on.at(128, 128, 128, true), next_off = c1_off.at(128, 128, 128, false);
    assert(own_on > 0 && next_on == 0.0f && DownstreamMax(c1_on) == 0.0f && c1_on.skips > 0);
    assert(next_off > 0 && DownstreamMax(c1_off) > 0 && c1_off.skips == 0);
    // (c2) the plate normal to z, the particle in the column beyond its +x edge, a quarter cell below its plane
    const fs::path plate_z = WritePlateZ();
    const float p2[3] = {float(154.3 * kDx), float(0.5 + 0.3 * kDx), float(kPlane - 0.25 * kDx)};   // the cell (154, 128, 127)
    const Scattered c2_on = ScatterOne(plate_z, p2, true, "c2_on"), c2_off = ScatterOne(plate_z, p2, false, "c2_off");
    const float face_on = c2_on.channel(2, 153, 128, 129), face_off = c2_off.channel(2, 153, 128, 129);
    const float past_edge = c2_on.at(154, 128, 128, true), above_on = AbovePlateMax(c2_on);
    if (!(face_on == 0.0f && above_on == 0.0f))
        std::fflush(stdout), std::fprintf(stderr, "(c2) uw across the plate past its +x edge: the z face of (153, 128, 129) %.6f, the largest above the plate %.6f\n",
                                          face_on, above_on);
    assert(face_on == 0.0f && above_on == 0.0f && past_edge > 0 && c2_on.skips > 0);
    assert(face_off > 0 && c2_off.skips == 0);

    {   // (d1) .. (d3): the closed box of (c) after its first step
        const double h = 1e-3;
        auto box_after_one_step = [&](const std::string& tag) {
            auto solver = std::make_unique<air::AirSolver>(Scene(kPlateX, false, tag));
            (void)solver->step_prescribed(0.0, h);   // step 1 refines the band (as (c))
            air::TraceStepLimit(*solver, true);
            return solver;
        };
        auto s1 = box_after_one_step("d1");
        air::SetParticles(*s1, {0.3f, 0.5f, 0.03f, 0.7f, 0.5f, 0.03f, 0.3f, 0.5f, 0.3f, 0.7f, 0.5f, 0.3f}, h);
        (void)s1->step_prescribed(h, h);
        const air::StepLimitCounts c1 = s1->step_limit_counts();
        const air::StepLimitTrace t1 = air::LastStepLimitTrace(*s1);
        std::printf("(d1) outside: counted %lld, recount %lld\n", c1.particles_erased_outside, t1.erased_outside);
        std::fflush(stdout);
        assert(c1.particles_erased_outside == 2 && t1.erased_outside == 2);

        auto s2 = box_after_one_step("d2");
        const int line_j = 131;   // y = z = 0.5 m + 3.5 dx: the centres of the cells j = k = 131
        int edge = -1;
        for (const air::LeafCell& c : air::LeafCells(*s2))
            if (c.level == kLevel && c.ijk[1] == line_j && c.ijk[2] == line_j) edge = std::max(edge, c.ijk[0]);
        assert(edge > 0);
        std::vector<float> line;
        for (int q = 0; q < 128; ++q) {
            const double x = (edge + 1 - 1.5) * kDx + q * (19.0 * kDx / 127);
            line.insert(line.end(), {float(x), float((line_j + 0.5) * kDx), float((line_j + 0.5) * kDx)});
        }
        air::SetParticles(*s2, line, h);
        (void)s2->step_prescribed(h, h);
        const air::StepLimitCounts c2 = s2->step_limit_counts();
        const air::StepLimitTrace t2 = air::LastStepLimitTrace(*s2);
        std::printf("(d2) level: counted %lld, recount %lld (edge i = %d)\n", c2.particles_erased_level, t2.erased_level, edge);
        std::fflush(stdout);
        assert(c2.particles_erased_level > 0 && c2.particles_erased_level == t2.erased_level);

        std::vector<double> outside, band;
        for (int q = 0; q < 16; ++q) {
            const double y = 0.42 + 0.01 * q;
            outside.insert(outside.end(), {-0.01, y, 0.5});
            band.insert(band.end(), {kPlane - 1.5 * kDx, y, 0.5});
        }
        // s1's last chain (its second step's) is the initial grid, which has no band (step 1 refines it), and step 1's grid: the
        // band points' samples on the initial grid resolve at a coarser level. The plan's band check therefore runs on the same box
        // after 7 steps, whose chain (step 7's: flowmap_stride 5, phase 1) is the grids of steps 5 and 6, both with the band
        const air::NfmTallySums hole = air::MarchTally(*s1, outside, kLevel), first5 = air::MarchTally(*s1, band, kLevel);
        auto s3 = box_after_one_step("d3");
        for (int k = 1; k < 7; ++k) (void)s3->step_prescribed(k * h, h);
        const air::NfmTallySums fine5 = air::MarchTally(*s3, band, kLevel), fine6 = air::MarchTally(*s3, band, kLevel + 1);
        std::printf("(d3) outside: %lld samples, %lld unresolved; band at level 5: %lld, %lld, %lld; as level 6: %lld coarser; on the "
                    "chain with the initial grid: %lld samples, %lld unresolved, %lld coarser\n", hole.samples, hole.unresolved, fine5.samples,
                    fine5.unresolved, fine5.coarser, fine6.coarser, first5.samples, first5.unresolved, first5.coarser);
        std::fflush(stdout);
        assert(hole.samples > 0 && hole.unresolved == hole.samples);
        assert(fine5.samples > 0 && fine5.unresolved == 0 && fine5.coarser == 0 && fine6.coarser == fine6.samples);
        assert(first5.samples > 0 && first5.coarser > 0);
    }
    {   // (d4), (d5): the stream of (a)
        air::AirSolver solver(Scene(kPlateX, true, "d4"));
        air::TraceStepLimit(solver, true);
        double t = 0, h = solver.initial_dt_cfl();
        for (int n = 1; n <= 6; ++n) {
            (void)solver.begin_prescribed(t, h);
            const air::CommitInfo ci = Commit(solver, true);
            const air::StepLimitCounts c = solver.step_limit_counts();
            const air::StepLimitTrace tr = air::LastStepLimitTrace(solver);
            std::printf("(d4) step %d: nfm samples %lld, unresolved %lld, coarser %lld (recount %lld, %lld, %lld)\n", n, c.nfm_samples,
                        c.nfm_samples_unresolved, c.nfm_samples_coarser, tr.nfm_samples, tr.nfm_unresolved, tr.nfm_coarser);
            std::fflush(stdout);
            assert(c.nfm_samples > 0 && c.nfm_samples == tr.nfm_samples && c.nfm_samples_unresolved == tr.nfm_unresolved &&
                   c.nfm_samples_coarser == tr.nfm_coarser);
            if (n == 3 || n == 6) {   // (d5)
                const int mismatches = air::CompareTalliedMarches(solver, 4096);
                std::printf("(d5) step %d: 4096 marches with and without the tally, %d words differ\n", n, mismatches);
                std::fflush(stdout);
                assert(mismatches == 0);
            }
            t += h, h = ci.dt_cfl;
        }
    }

    std::printf("test_air_advection_walls: OK (a: %lld particles removed at the plate over %d steps, %lld left, 0 downstream within 2 cells; off: %d "
                "downstream; b: faces replaced per step %s, %lld in all, every one behind the plate; 0 without the plate and with it parallel "
                "(%lld scatter skips there); c1: %lld skips, uw 0 downstream, %.4f in the particle's cell, off %.4f next to it; c2: %lld skips, uw 0 "
                "above the plate (the z face of (153, 128, 129); off %.4f), %.4f past the edge; %lld scatter skips over the stream run)\n",
                on.removed, kSteps, on.particles, off.downstream, per_step.c_str(), on.replaced_sum, parallel.skips, c1_on.skips, own_on, next_off,
                c2_on.skips, face_off, past_edge, on.skips);
    return 0;
}
