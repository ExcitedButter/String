// S7 A6, A7, A8 (the plan's Task 8): the adaptation with dirty uploads, a tile pool and the children made on the device, checked in one
// process (P-R11): after every synchronisation the device's hash tables (every slot of every level), tile arrays ([0, hNumTiles) of
// every level), level counts and all-tiles list equal the host's byte for byte (kCheckAdaptUpload); every child tile made on the
// device equals the host's childTile of its parent byte for byte, the reference built on a zero-filled tile (kCheckChildren, P-R14). (a) 20 steps of
// v6b_folded_jet.json's air with its folded A4 moving at 0.2 m/s along +z (P-R12: the band moves); (b) a pool of 64 tiles: it grows
// during the first adaptation (Review Focus 7), the checks still clean; (c) the step's tile sets per level, the host's, are the
// device's (part of (a)'s check, counted per step). Task 8's addition: after (a) and (b) the pool's tiles in use are the tiles the
// ring's grids hold (TilePoolAccount: no tile leaks). S7 Task 9, folded from Task 8's review: (I-1) every synchronisation also compares
// each level's device tile array with a full scan of the host's hash table (the compress checked on its own, HAGrid.h's
// checkDeviceTables); (M-2) after each step of (a) the newest grid's device tables, which its dirty upload wrote, equal those a full
// upload writes, byte for byte, and both paths ran ((a) dirty uploads, (b) more than three full ones: the pool's growths).
#undef NDEBUG
#include "Common.h"
#include "air_crosscheck.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"   // Task 7
#include <cassert>
#include <cstdio>
#include <string>

namespace {

void run(int steps, const char* what) {
    air::AirSolver solver(air_test::V6bAirMoving());
    solver.crosscheck().flags |= air::kCheckAdaptUpload | air::kCheckChildren;
    int compared = 0, equal = 0;
    for (int k = 0; k < steps; ++k) {
        (void)solver.step_prescribed(k * 2.5e-4, 2.5e-4);
        // S7 Task 9, folded from Task 8's review (M-2): the newest grid's tables after its dirty upload are those a full upload writes
        const int same = air::DirtyUploadEqualsFull(solver);
        if (same >= 0) ++compared, equal += same;
    }
    const air::Crosscheck& c = solver.crosscheck();
    std::printf("%s: %lld comparisons, %lld mismatches%s%s; pool growths %d\n", what, c.checks, c.mismatches, c.first.empty() ? "" : ": ",
                c.first.c_str(), air::TilePoolGrowths(solver));
    assert(c.checks > 0 && c.mismatches == 0);
    // S7 Task 9, folded from Task 8's review (M-1, M-2): both upload paths ran, and the dirty one wrote what the full one writes
    const air::UploadCounts u = air::RingUploadCounts(solver);
    std::printf("%s: the ring's uploads %lld full, %lld dirty (%lld of them growing the all-tiles list: a synchronisation each); the newest "
                "grid's dirty upload against a full one at %d steps: %d equal\n", what, u.full, u.dirty, u.all_tiles_growths, compared, equal);
    assert(u.full > 0 && u.dirty > 0 && compared > 0 && equal == compared);
    // the pool's account (Task 8's addition): every tile handed out is held by a grid of the ring (none leaks)
    const air::TilePoolCounts p = air::TilePoolAccount(solver);
    std::printf("%s: the pool %lld tiles, %lld in use, the ring's grids %lld\n", what, p.capacity, p.in_use, p.ring_tiles);
    assert(p.in_use == p.ring_tiles);
}

}  // namespace

int main() {
    run(20, "(a) v6b's air, 20 steps");
    air::SetNextTilePoolCapacity(64);
    {
        air::AirSolver solver(air_test::V6bAirMoving());
        solver.crosscheck().flags |= air::kCheckAdaptUpload | air::kCheckChildren;
        for (int k = 0; k < 2; ++k) (void)solver.step_prescribed(k * 2.5e-4, 2.5e-4);
        std::printf("(b) a pool of 64 tiles: %d growths, %lld comparisons, %lld mismatches\n", air::TilePoolGrowths(solver),
                    solver.crosscheck().checks, solver.crosscheck().mismatches);
        assert(air::TilePoolGrowths(solver) >= 1 && solver.crosscheck().checks > 0 && solver.crosscheck().mismatches == 0);
        // S7 Task 9, folded from Task 8's review (M-2): a growth of the pool makes full uploads (P-R13), more than the ring's first ones
        const air::UploadCounts u = air::RingUploadCounts(solver);
        std::printf("(b) the ring's uploads %lld full, %lld dirty\n", u.full, u.dirty);
        assert(u.full > 3);
        const air::TilePoolCounts p = air::TilePoolAccount(solver);
        std::printf("(b) the pool %lld tiles, %lld in use, the ring's grids %lld\n", p.capacity, p.in_use, p.ring_tiles);
        assert(p.in_use == p.ring_tiles);
    }
    std::printf("test_air_adapt_pool: OK\n");
    return 0;
}
