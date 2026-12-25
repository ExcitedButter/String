// S7 Task 7b: the CG graph's period per iteration and the bisect of Task 7's gap (about 92 us of idle GPU at every launch of the WHILE
// node's body, the gate's 0.81). On the plate scene's grid (or v6b's air: `test_air_cg_gap v6b`) after one step:
// (1) the real solve (GMGSolver::solve, the solver's own graph cache) at tolerance 0, max_iters n1 and n2: the loop and the graph;
// (2) the bisect (air::CgGapBench): the body whole and without its parts (the V-cycle, the dot products with cub's reductions, the
//     operator alone, the V-cycle alone, the review's 73 spin kernels, the spin kernels led by a kernel with a stack frame, the whole
//     body led by an empty kernel), each in a WHILE node and as a flat graph of 10 iterations launched back to back (the kernels' own
//     time); the whole body also with the condition set at the body's end (late) and as one iteration a host launch (seq).
// Task 7b's finding: untraced, a WHILE body's launch costs nothing (the period at or below the flat graph's); the ~95 us that nsys
// shows at each body launch with --cuda-graph-trace=node is the trace's (handoff/s7/task-7b-report.md).
// The times are printed, not asserted (a shared GPU moves them); the asserts are the iteration counts (every variant ran what it was
// asked). Arguments: [plate|v6b] [n1 n2 reps] [variant ...]
#undef NDEBUG
#include "Common.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // the table survives a failed assert
    std::string scene = "plate";
    int n1 = 10, n2 = 30, reps = 5;   // at tolerance 0 the plate's CG stops short of 60 iterations (a zero or NaN residual)
    std::vector<std::string> variants;
    int a = 1;
    if (a < argc && (std::string(argv[a]) == "plate" || std::string(argv[a]) == "v6b")) scene = argv[a++];
    if (a + 2 < argc && std::atoi(argv[a]) > 0) n1 = std::atoi(argv[a]), n2 = std::atoi(argv[a + 1]), reps = std::atoi(argv[a + 2]), a += 3;
    for (; a < argc; ++a) variants.push_back(argv[a]);
    if (variants.empty())
        variants = {"full/while", "full/late", "full/seq", "full/flat", "novc/while", "novc/flat",
                    "nodot/while", "nodot/flat", "op/while", "op/flat", "vc/while", "vc/flat", "spin/while", "spin/flat",
                    "stkspin/while", "stkspin/flat", "pre/while", "pre/flat"};

    air::AirSolver solver(scene == "v6b" ? air_test::V6bAirMoving() : air_test::PlateScene());
    const int steps = scene == "v6b" ? 3 : 1;
    const double h = scene == "v6b" ? 2.5e-4 : 1e-3;   // the steps test_air_cg_graph takes on these scenes
    for (int k = 0; k < steps; ++k) (void)solver.step_prescribed(k * h, h);
    std::printf("scene %s after %d step(s): %zu leaf tiles; n1 %d, n2 %d, %d timed launches each\n", scene.c_str(), steps,
                air::LeafCells(solver).size() / 512, n1, n2, reps);

    // (1) the real solve
    std::printf("\n%-24s %12s %8s\n", "the real solve", "us/iter", "iters");
    std::vector<air::CgPeriod> solves;
    solves.push_back(air::CgSolvePeriod(solver, false, n1, n2, reps));
    solves.push_back(air::CgSolvePeriod(solver, true, n1, n2, reps));
    for (const air::CgPeriod& p : solves) {
        std::printf("%-24s %12.1f %8d\n", p.name.c_str(), p.period_us, p.iters);
        assert(p.iters == n2);
    }

    // (2) the bisect
    const std::vector<air::CgPeriod> bench = air::CgGapBench(solver, variants, n1, n2, reps);
    std::map<std::string, double> flat;   // per body: the flat graph's period
    for (const air::CgPeriod& p : bench)
        if (p.name.size() > 5 && p.name.compare(p.name.size() - 5, 5, "/flat") == 0) flat[p.name.substr(0, p.name.size() - 5)] = p.period_us;
    std::printf("\n%-24s %12s %12s %10s %8s\n", "variant", "us/iter", "over flat", "flat/this", "iters");
    for (const air::CgPeriod& p : bench) {
        const std::string body = p.name.substr(0, p.name.find('/'));
        const auto f = flat.find(body);
        if (f != flat.end())
            std::printf("%-24s %12.1f %12.1f %10.3f %8d\n", p.name.c_str(), p.period_us, p.period_us - f->second, f->second / p.period_us, p.iters);
        else
            std::printf("%-24s %12.1f %12s %10s %8d\n", p.name.c_str(), p.period_us, "-", "-", p.iters);
        assert(p.iters == n2);
    }
    const auto full_flat = flat.find("full");
    // the flat graph's period over the solve's WHILE period: not a busy fraction (it exceeds 1 where the flat graph pays a tenth of a
    // launch an iteration); a busy fraction needs the kernels' sum from a node-level trace (doc/aero-s7-measurements.md section 2.6;
    // Task 7b's review, Minor 2)
    if (full_flat != flat.end())
        for (const air::CgPeriod& p : solves)
            if (p.name != "solve/loop")
                std::printf("%s: the flat graph's period over this WHILE period (flat / this) %.3f\n", p.name.c_str(), full_flat->second / p.period_us);
    std::printf("test_air_cg_gap: OK\n");
    return 0;
}
