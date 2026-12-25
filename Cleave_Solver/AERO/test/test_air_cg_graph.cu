// S7 A4, A5, section 11.2 modes 1 and 2 (the plan's Task 7). The graph path (a conditional WHILE node, the device-side stop) against the
// loop CG on the same right-hand side, every solve, in one process (the crosscheck kCheckCgGraph: b saved, the loop solved, b
// restored, the graph solved; x over every leaf cell and the SolveResult compared bit for bit):
// (a) the solves of the open plate box (the probe's three, the commit; the plate box has no pocket, so step_prescribed runs no Robin
//     solve: (c) and (e) run the plate's Robin solves) and of the closed box's two pockets (their recentred group: the recentring
//     inside the solve, its components' means); and the closed box without a sheet (no components: the global pure-Neumann
//     recentring), the loop and the graph on one b by hand;
// (b) 20 steps of v6b_folded_jet.json's air with its folded A4 moving at 0.2 m/s along +z (P-R12): the commits and the probes, every one
//     equal, and a graph rebuilt once per step and variant at most;
// (c) mode 1: a refine of a 30 x 30 x 30-tile region between two Robin solves bumps the generation; the next solve rebuilds (x equal
//     to the loop's) and a replay at the stale generation throws "stale graph";
// (d) mode 2: tolerance 0 -> exactly max_iters, not converged, both paths; a NaN in b -> the graph stops after one iteration, not
//     converged, NaN residual (the loop runs to max_iters: the documented difference); b = 0 -> 0 iterations, converged, x = 0;
// (e) A5: on the open plate box (one open component, no group flagged) a Robin solve launches no recentring; with the launch forced
//     as 83a5db6 made it (ForceRecentring: any_flagged reported true, the flags unchanged), the same solve gives x bit for bit;
// (f) P4, no allocation inside a capture: arena slot 0 released, the next graph solve reserves it before its capture (the arena's
//     epoch moves, the graph is rebuilt) and still equals the loop bit for bit; a growth requested inside a capture throws.
// (g) Task 7's review M-3: a solve given the components of another grid throws, by both paths, also when no group is flagged.
// (h) S7 phase 2 Task 3 (P-RB2, P-RB5): on the open plate box, Robin solves through robin_solve_device_at at 1e-4, 1e-5 and 1e-6 (the one
//     device word rewritten between the calls), cold and warm: every solve's graph equal to its loop (x, the iterations, the residual), the
//     graph built once per variant (no rebuild for a tolerance: the start kernel reads it from memory); a warm repeat of a solve takes 0
//     iterations (P-RB5) on both paths.
// Task 7b also checks in (a) that the pocket scene builds its graph once a step (M-5) and in (d) an odd max_iters.
// Task 4 found the WHILE node supported on this driver: the block replay (the plan's Step 6) is not built.
#undef NDEBUG
#include "Common.h"
#include "air_arena.h"
#include "air_crosscheck.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

constexpr uint8_t kInterior = 0x2;   // PoissonTile.h

void expect_clean(air::AirSolver& solver, const char* what) {
    const air::Crosscheck& c = solver.crosscheck();
    std::printf("%s: %lld solves compared, %lld mismatches%s%s\n", what, c.checks, c.mismatches, c.first.empty() ? "" : ": ", c.first.c_str());
    assert(c.checks > 0 && c.mismatches == 0);
}

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
}

void print_graphs(air::AirSolver& solver, const char* what) {
    const air::CgGraphCounts g = air::CgGraphStats(solver);
    std::printf("%s: %d graph builds (%d instantiations, %d updates), %lld graph solves\n", what, g.builds, g.instantiations, g.updates, g.launches);
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before an assert's abort
    // (a) the plate: the probe, the commit
    {
        air::AirSolver solver(air_test::PlateScene());
        solver.set_cg_graph(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        for (int k = 0; k < 3; ++k) {
            air::ProbeInfo probe;
            (void)solver.step_prescribed(k * 1e-3, 1e-3, &probe);
        }
        expect_clean(solver, "(a) the plate: probe, commit");
        assert(solver.crosscheck().checks >= 12);   // 3 steps x (3 probe solves + the commit)
    }
    {
        air::AirSolver solver(air_test::PocketScene());
        solver.set_cg_graph(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        int builds_before_last = 0;
        for (int k = 0; k < 3; ++k) {
            if (k == 2) builds_before_last = air::CgGraphStats(solver).builds;
            (void)solver.step_prescribed(k * 1e-3, 1e-3);
        }
        expect_clean(solver, "(a) the closed box's two pockets");
        assert(air::SolveRecentrings(solver) > 0);   // the pockets' group recentred inside the solves (both paths count)
        // Task 7's review M-5: the Robin solves (the pockets grouped) and the commit (a group per pocket) share the recentring variant's
        // capture (GroupMeansKernel no longer holds the group count): one build a step, the step's new grid's
        const int last_step_builds = air::CgGraphStats(solver).builds - builds_before_last;
        print_graphs(solver, "(a) the closed box's two pockets, 3 steps");
        std::printf("(a) the closed box's two pockets: %d graph build(s) in the last step\n", last_step_builds);
        assert(last_step_builds == 1);
    }
    {
        air::AirSolver solver(air_test::ClosedBoxScene());
        (void)solver.step_prescribed(0.0, 1e-3);
        const std::vector<air::LeafCell> cells = air::LeafCells(solver);
        std::vector<float> b(cells.size(), 0.f);
        double sum = 0;
        int n_interior = 0;
        for (size_t i = 0; i < cells.size(); ++i)
            if (cells[i].type & kInterior) b[i] = float(std::sin(0.37 * double(i))), sum += b[i], ++n_interior;
        for (size_t i = 0; i < cells.size(); ++i)
            if (cells[i].type & kInterior) b[i] -= float(sum / n_interior);   // a consistent pure-Neumann right-hand side, near enough
        const air::CgOutcome loop = air::SolveCg(solver, b, false, 1e-6, 1000, false, false);
        const air::CgOutcome graph = air::SolveCg(solver, b, true, 1e-6, 1000, false, false);
        const long long recentrings = air::SolveRecentrings(solver);
        std::printf("(a) the closed box without a sheet (the global recentring): the loop %d iterations, the graph %d; x %s; %lld recentring "
                    "solve(s)\n",
                    loop.iters, graph.iters, same_bits(loop.x, graph.x) ? "bit for bit" : "DIFFERS", recentrings);
        assert(loop.iters == graph.iters && loop.converged == graph.converged && loop.residual == graph.residual && same_bits(loop.x, graph.x));
        assert(loop.iters > 0 && recentrings >= 2);
    }
    // (b) the jet on the moving folded sheet, 20 steps
    {
        air::AirSolver solver(air_test::V6bAirMoving());
        solver.set_cg_graph(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        const double h = 2.5e-4;
        int probes = 0;
        for (int k = 0; k < 20; ++k) {
            air::ProbeInfo probe;
            (void)solver.step_prescribed(k * h, h, k % 5 == 0 ? &probe : nullptr);
            probes += k % 5 == 0 ? 1 : 0;
        }
        expect_clean(solver, "(b) v6b's air, 20 steps");
        print_graphs(solver, "(b) v6b's air, 20 steps");
        assert(air::CgGraphStats(solver).builds <= 20 + probes);   // once per step and variant at most (the commit's, the probe's)
    }
    // (c) section 11.2 mode 1
    {
        air::AirSolver solver(air_test::PlateScene());
        solver.set_cg_graph(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        (void)solver.begin_prescribed(0.0, 1e-3);
        std::vector<double> sig(solver.walls().n, 0.1), beta(solver.walls().n, 1e-3);
        solver.robin_solve(sig.data(), beta.data(), nullptr, nullptr, nullptr);
        const int builds0 = air::CgGraphStats(solver).builds;
        const double lo[3] = {0.03, 0.03, 0.03}, hi[3] = {0.97, 0.97, 0.97};   // 30 x 30 x 30 tiles of level 5 (3.125 cm each)
        air::RefineRegion(solver, 5, lo, hi);
        const bool stale = air::ReplayStaleCgGraph(solver);
        std::printf("(c) a replay at the stale generation %s\n", stale ? "threw \"stale graph\"" : "DID NOT THROW");
        assert(stale);
        solver.robin_solve(sig.data(), beta.data(), nullptr, nullptr, nullptr);
        expect_clean(solver, "(c) after the forced refine");
        assert(air::CgGraphStats(solver).builds == builds0 + 1);   // the solve after the refine rebuilt its variant
        print_graphs(solver, "(c) after the forced refine");
    }
    // (d) section 11.2 mode 2
    {
        air::AirSolver solver(air_test::PlateScene());
        (void)solver.step_prescribed(0.0, 1e-3);
        const size_t n = air::LeafCells(solver).size();
        std::vector<float> b(n, 0.f);
        for (size_t i = 0; i < n; i += 7) b[i] = float(std::sin(0.001 * double(i)));
        for (bool graph : {false, true}) {
            const air::CgOutcome o = air::SolveCg(solver, b, graph, 0.0, 50, false, false);
            assert(o.iters == 50 && !o.converged);
        }
        std::printf("(d) tolerance 0: 50 iterations of 50, not converged, both paths\n");
        for (bool graph : {false, true}) {   // Task 7b: an odd count
            const air::CgOutcome o = air::SolveCg(solver, b, graph, 0.0, 49, false, false);
            assert(o.iters == 49 && !o.converged);
        }
        std::printf("(d) tolerance 0: 49 iterations of 49, not converged, both paths\n");
        std::vector<float> bn = b;
        bn[n / 2] = std::numeric_limits<float>::quiet_NaN();
        const air::CgOutcome g = air::SolveCg(solver, bn, true, 1e-6, 1000, false, false);
        std::printf("(d) NaN: the graph %d iteration(s), residual %g\n", g.iters, g.residual);
        assert(g.iters == 1 && !g.converged && std::isnan(g.residual));
        const air::CgOutcome z = air::SolveCg(solver, std::vector<float>(n, 0.f), true, 1e-6, 1000, false, false);
        assert(z.iters == 0 && z.converged && z.residual == 0.0);
        for (float v : z.x) assert(v == 0.f);
        std::printf("(d) b = 0: the graph 0 iterations, converged, x = 0\n");
    }
    // (e) A5
    {
        air::AirSolver solver(air_test::PlateScene());
        solver.set_cg_graph(true);
        (void)solver.begin_prescribed(0.0, 1e-3);
        std::vector<double> sig(solver.walls().n, 0.1), beta(solver.walls().n, 1e-3);
        solver.robin_solve(sig.data(), beta.data(), nullptr, nullptr, nullptr);
        const std::vector<float> skipped = air::ReadLeafChannel(solver, 0);
        const long long launches_skipped = air::SolveRecentrings(solver);
        air::ForceRecentring(solver, true);
        solver.robin_solve(sig.data(), beta.data(), nullptr, nullptr, nullptr);
        const std::vector<float> forced = air::ReadLeafChannel(solver, 0);
        const long long launches_forced = air::SolveRecentrings(solver) - launches_skipped;
        std::printf("(e) A5: the recentring launched by %lld solve(s) skipped, %lld forced; x %s\n", launches_skipped, launches_forced,
                    same_bits(skipped, forced) ? "bit for bit" : "DIFFERS");
        assert(launches_skipped == 0 && launches_forced == 1 && same_bits(skipped, forced));
        // Task 11's review M-4: ForceRecentring(false) puts the flags back (it clears the Robin state's identity_flags): after one more solve
        // without gammas the state is word for word what SetRecentreFlags without gammas writes, and the recentring is not launched again
        air::ForceRecentring(solver, false);
        solver.robin_solve(sig.data(), beta.data(), nullptr, nullptr, nullptr);
        bool identity = false;
        const bool restored = air::RecentreFlagsMatchSkipped(solver, &identity);
        const long long launches_off = air::SolveRecentrings(solver) - launches_skipped - launches_forced;
        std::printf("(e) A5: forced off again: the state %s the skipped one's (identity_flags %d), %lld recentring(s) launched by the next solve\n",
                    restored ? "is" : "is NOT", int(identity), launches_off);
        assert(restored && launches_off == 0);
    }
    // (f) P4: the arena's slot grown outside the capture
    {
        air::AirSolver solver(air_test::PlateScene());
        solver.set_cg_graph(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        (void)solver.step_prescribed(0.0, 1e-3);
        const uint64_t epoch0 = air::Arena().epoch();
        const int builds0 = air::CgGraphStats(solver).builds;
        air::ReleaseArenaSlot(0);
        (void)solver.step_prescribed(1e-3, 1e-3);
        const bool refused = air::GrowArenaInsideCapture();
        std::printf("(f) the arena's epoch %llu -> %llu; a growth inside a capture %s\n", (unsigned long long)epoch0,
                    (unsigned long long)air::Arena().epoch(), refused ? "refused" : "NOT refused");
        assert(air::Arena().epoch() > epoch0 && refused && air::GrowArenaInsideCapture());
        assert(air::CgGraphStats(solver).builds > builds0);
        expect_clean(solver, "(f) after the slot's growth");
    }
    // (g) Task 7's review M-3: a solve given the components of another grid throws, by the loop and by the graph, also when no group is
    // flagged (the open plate box: A5 launches no recentring, whose check this was)
    {
        air::AirSolver solver(air_test::PlateScene());
        for (int k = 0; k < 3; ++k) (void)solver.step_prescribed(k * 1e-3, 1e-3);
        const bool loop = air::SolveWithOtherGridsComponentsThrows(solver, false), graph = air::SolveWithOtherGridsComponentsThrows(solver, true);
        std::printf("(g) the components of another grid: the loop %s, the graph %s\n", loop ? "threw" : "DID NOT THROW", graph ? "threw" : "DID NOT THROW");
        assert(loop && graph);
    }
    // (h) S7 phase 2 Task 3 (P-RB2, P-RB5): the tolerance read from device memory and the warm start, graph against loop
    {
        air::AirSolver solver(air_test::PlateScene());
        solver.set_cg_graph(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        (void)solver.begin_prescribed(0.0, 1e-3);
        const int n = solver.walls().n;
        const std::vector<double> sig(n, 0.1), beta(n, 1e-3);
        double *d_sig = nullptr, *d_beta = nullptr, *d_tol = nullptr;
        assert(cudaMalloc(&d_sig, sizeof(double) * n) == cudaSuccess && cudaMalloc(&d_beta, sizeof(double) * n) == cudaSuccess &&
               cudaMalloc(&d_tol, sizeof(double)) == cudaSuccess);
        assert(cudaMemcpy(d_sig, sig.data(), sizeof(double) * n, cudaMemcpyHostToDevice) == cudaSuccess &&
               cudaMemcpy(d_beta, beta.data(), sizeof(double) * n, cudaMemcpyHostToDevice) == cudaSuccess);
        const auto solve = [&](double tol, int warm) {
            assert(cudaMemcpy(d_tol, &tol, sizeof tol, cudaMemcpyHostToDevice) == cudaSuccess);
            solver.robin_solve_device_at(d_sig, d_beta, nullptr, nullptr, d_tol, warm);
        };
        int same_builds = 1;
        for (const int warm : {0, 1}) {
            int builds = -1;
            for (const double tol : {1e-4, 1e-5, 1e-6}) {
                solve(tol, warm);
                if (builds < 0) builds = air::CgGraphStats(solver).builds;
            }
            same_builds &= int(air::CgGraphStats(solver).builds == builds);
        }
        solve(1e-4, 0);   // a cold solve (from x = 0: iterations)
        solve(1e-4, 1);   // its warm repeat, the same problem: P-RB5's stop before the first iteration, on both paths
        std::vector<unsigned char> rec(solver.step_record_bytes());
        assert(!rec.empty() && cudaMemcpy(rec.data(), solver.step_record_device(), rec.size(), cudaMemcpyDeviceToHost) == cudaSuccess);
        air::SolveInfo slots[16];
        const int count = solver.record_solves(rec.data(), slots, 16);
        expect_clean(solver, "(h) Robin solves at a device tolerance (1e-4, 1e-5, 1e-6), cold and warm, and a warm repeat");
        std::printf("(h) the graph's builds %s across the tolerances; the warm repeat %d iterations (the solve before it %d)\n",
                    same_builds ? "unchanged" : "CHANGED", slots[count - 1].iters, slots[count - 2].iters);
        assert(count == 8 && same_builds && slots[count - 1].iters == 0 && slots[count - 1].converged == 1 && slots[count - 2].iters > 0);
        for (double* p : {d_sig, d_beta, d_tol}) assert(cudaFree(p) == cudaSuccess);
    }
    std::printf("test_air_cg_graph: OK\n");
    return 0;
}
