// The Cirrus fixes of S2 P12 (src/cirrus/IMPORT.md): the interior count, the zero diagonal, the solve's result.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a) the count by which the global pure-Neumann recentring divides is the number of INTERIOR leaf cells;
// (b) a cell whose six face neighbours are NEUMANN (a zero row of the Laplacian) leaves no NaN in x, and the solve
//     converges;
// (c) the solve's result reaches FluidEuler::mLastSolve, finite, on the scene of test_air_box_scene.
// The FluidEuler is reached through air::EulerHandle: a test cannot include FluidEuler.h (air_euler_handle.h says why).
#include "Common.h"
#include "air_dump.h"
#include "air_euler_handle.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>

namespace fs = std::filesystem;

// a box scene's "scene" object, with the keys of test_air_box_scene's
static json box_scene(int coarse_level, int fine_level, const json& box) {
    return json{{"test", "box"}, {"coarse_level", coarse_level}, {"fine_level", fine_level}, {"flowmap_stride", 5},
                {"refine_threshold", 0.1}, {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025},
                {"reserve_particles_m", 1}, {"dump_stride", 1}, {"box", box}};
}

static json closed_sides() {
    return {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
}

// (a) A 1 m box (one level-0 tile, the smallest domain_tiles allows), all sides neumann, no flow, one sphere,
// fine_level 3: after init, InteriorCount (the count MeanAsync divides the residual's sum by) equals the INTERIOR cells
// of the leaf tiles of a dump of the same grid (upstream's count was twice that; every scene counts once since S2 P6).
static void test_interior_count() {
    json scene = box_scene(1, 3, {{"domain_tiles", {1, 1, 1}}, {"boundary", closed_sides()}, {"inflow_velocity", {0.0, 0.0, 0.0}},
                                  {"spheres", {{{"center", {0.5, 0.5, 0.5}}, {"radius", 0.1}}}}});
    air::EulerHandle euler(scene);
    auto& grid = euler.grid();
    const double count = InteriorCount(grid, LEAF);

    const fs::path path = fs::path(CS_TEST_OUTPUT_DIR) / "air_fixes" / "interior_count.airdump";
    fs::create_directories(path.parent_path());
    air::WriteDump(grid.getHostTileHolderForLeafs(), path);
    const air::Dump dump = air::ReadDump(path);
    int64_t interior = 0;
    for (const auto& tile : dump.tiles)
        for (int i = 0; i < air::kDumpCells; ++i) interior += (tile.type[i] & INTERIOR) != 0;

    if (count != double(interior))
        std::fflush(stdout), std::fprintf(stderr, "(a) InteriorCount %.0f, INTERIOR leaf cells in the dump %lld\n", count, (long long)interior);
    assert(dump.max_level == 3 && interior > 0);   // leaf tiles of several levels are counted
    assert(count == double(interior));
}

// (b) A 1 m box, all sides neumann, a stream of 0.4 m/s along z, fine_level 2 (h = 1/32 m): six solid spheres of radius
// h/2, one on the centre of each face neighbour of the cell (12, 12, 12) of level 2 (tile (1, 1, 1), local (4, 4, 4)),
// leave that cell INTERIOR with no open face: its Laplacian row and diagonal are zero. A refine sphere with "initial"
// starts its tile at level 2 (the spheres are too small to be seen at coarse_level). The faces next to the spheres are
// held at zero, so the right-hand side is not, and the smoother visits the cell. One project: x (channel 0) is finite
// everywhere and the solve converges.
static void test_isolated_cell() {
    const double h = 1.0 / 32;
    const int c = 12;
    auto centre = [&](int i, int j, int k) { return json{(i + 0.5) * h, (j + 0.5) * h, (k + 0.5) * h}; };
    json spheres = json::array();
    for (int axis = 0; axis < 3; ++axis)
        for (int sgn : {-1, 1}) {
            int ijk[3] = {c, c, c};
            ijk[axis] += sgn;
            spheres.push_back({{"center", centre(ijk[0], ijk[1], ijk[2])}, {"radius", h / 2}});
        }
    json scene = box_scene(1, 2, {{"domain_tiles", {1, 1, 1}}, {"boundary", closed_sides()}, {"inflow_velocity", {0.0, 0.0, 0.4}},
                                  {"spheres", spheres},
                                  {"refine", {{"spheres", {{{"center", centre(c, c, c)}, {"radius", 0.05}}}}, {"initial", true}}}});
    air::EulerHandle euler(scene);

    {   // the set-up: the cell is INTERIOR, its six face neighbours are NEUMANN
        auto holder = euler.grid().getHostTileHolderForLeafs();
        const HATileInfo<Tile>* info = nullptr;
        for (const auto& candidate : holder->mHostLevels[2])
            if (candidate.mTileCoord == Coord(1, 1, 1)) info = &candidate;
        assert(info);
        const Coord l(c - 8, c - 8, c - 8);
        assert(info->tile().type(l) & INTERIOR);
        for (int axis = 0; axis < 3; ++axis)
            for (int sgn : {-1, 1}) {
                Coord n = l;
                n[axis] += sgn;
                assert(info->tile().type(n) & NEUMANN);
            }
    }

    euler.project(0.0);

    auto holder = euler.grid().getHostTileHolderForLeafs();
    int64_t non_finite = 0;
    for (const auto& tile : holder->mHostTiles)
        for (int i = 0; i < int(Tile::SIZE); ++i) non_finite += !std::isfinite(tile.mData[Tile::x_channel][i]);
    const SolveResult s = euler.last_solve();
    if (non_finite != 0 || !s.converged)
        std::fflush(stdout), std::fprintf(stderr, "(b) %lld non-finite x, solve: %d iterations, residual %e, converged %d\n", (long long)non_finite, s.iters,
                    s.residual, int(s.converged));
    assert(s.iters > 0);   // the solve iterated, so the smoother ran over the cell
    assert(non_finite == 0);
    assert(s.converged);
}

// (c) The scene of test_air_box_scene (z+ open): one project after init; its solve's result is in mLastSolve.
static void test_solve_result() {
    json scene = box_scene(1, 3, {{"domain_tiles", {1, 1, 1}},
                                  {"boundary", {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "open"}}},
                                  {"inflow_velocity", {0.0, 0.0, 0.4}},
                                  {"spheres", {{{"center", {0.5, 0.5, 0.3}}, {"radius", 0.05}}}}});
    air::EulerHandle euler(scene);
    euler.project(0.0);
    const SolveResult s = euler.last_solve();
    if (!(s.iters > 0 && std::isfinite(s.residual) && s.converged))
        std::fflush(stdout), std::fprintf(stderr, "(c) solve: %d iterations, residual %e, converged %d\n", s.iters, s.residual, int(s.converged));
    assert(s.iters > 0 && s.iters <= 1000);
    assert(std::isfinite(s.residual) && s.residual >= 0);
    assert(s.converged == (s.residual <= 1e-6));
    assert(s.converged);
}

int main() {
    test_interior_count();
    test_isolated_cell();
    test_solve_result();
    std::puts("test_air_fixes: OK");
    return 0;
}
