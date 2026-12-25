// S7 A9, A10 (the plan's Task 9), in one process (P-R11): (a) the reseeding's compacted readback against the full one, every step of
// 20 steps of v6b's air with its folded sheet moving (P-R12): the same cells in the same order, the particles bit for bit (both lists
// drawn from copies of the same generator); (b) the labelling as a device loop against the host-checked passes over the same steps:
// every label and the pass count equal; (c) section 11.2 mode 2: a cap of 3 passes on a grid that needs more stops the loop, and the
// step's end (read_step_record) throws "the component labelling did not settle in 3 passes". Both hold on Task 4's two branches (the
// WHILE node supported on this toolkit and driver, Task 4: the block replay is not built).
// S7 Task 10, folded from Task 9's review: (M-1) (a, b) on the plate scene and on the closed box's two pockets too (8 steps each), and
// the cap's edge: v6b's first step needs P passes (its last changing nothing): a cap of P throws nothing, a cap of P - 1 throws;
// (M-5) the legacy profile's labelling (set_labelling_graph(false): 83a5db6's host loop) gives the same pass count on that step, the
// same cap error at P - 1, and reports no labelling graph (StepInfo::labelling_graph 0).
#undef NDEBUG
#include "Common.h"
#include "air_crosscheck.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"   // Task 7
#include <cassert>
#include <cstdio>
#include <exception>
#include <string>

namespace {

// (a, b) on a scene: the two crosschecks over its steps
void crosscheck_scene(const json& scene, int steps, double h, const char* what) {
    air::AirSolver solver(scene);
    solver.crosscheck().flags |= air::kCheckReseed | air::kCheckLabelling;
    for (int k = 0; k < steps; ++k) (void)solver.step_prescribed(k * h, h);
    const air::Crosscheck& c = solver.crosscheck();
    std::printf("(a, b) %s, %d steps: %lld comparisons, %lld mismatches%s%s; passes at the last step %d\n", what, steps, c.checks, c.mismatches,
                c.first.empty() ? "" : ": ", c.first.c_str(), solver.ledger_values().labelling_passes);
    assert(c.checks >= 2 * steps && c.mismatches == 0);
}

// v6b's first step with the labelling capped at cap (0: the default) and on the graph or the host loop: the error's text (empty: none),
// the step's passes and its labelling_graph
std::string first_step(int cap, bool graph, int* passes, int* labelling_graph) {
    air::AirSolver solver(air_test::V6bAirMoving());
    if (cap > 0) air::SetLabellingCap(solver, cap);
    solver.set_labelling_graph(graph);
    std::string what;
    try {
        const std::pair<air::StepInfo, air::CommitInfo> s = solver.step_prescribed(0.0, 2.5e-4);
        if (passes) *passes = solver.ledger_values().labelling_passes;
        if (labelling_graph) *labelling_graph = s.first.labelling_graph;
    } catch (const std::exception& e) {
        what = e.what();
    }
    return what;
}

}  // namespace

int main() {
    {
        air::AirSolver solver(air_test::V6bAirMoving());
        solver.crosscheck().flags |= air::kCheckReseed | air::kCheckLabelling;
        for (int k = 0; k < 20; ++k) (void)solver.step_prescribed(k * 2.5e-4, 2.5e-4);
        const air::Crosscheck& c = solver.crosscheck();
        std::printf("(a, b) 20 steps: %lld comparisons, %lld mismatches%s%s; passes at the last step %d\n", c.checks, c.mismatches,
                    c.first.empty() ? "" : ": ", c.first.c_str(), solver.ledger_values().labelling_passes);
        assert(c.checks >= 40 && c.mismatches == 0 && solver.ledger_values().labelling_passes > 3);
    }
    crosscheck_scene(air_test::PlateScene(), 8, 1e-3, "the plate");                        // Task 9's review M-1
    crosscheck_scene(air_test::PocketScene(), 8, 1e-3, "the closed box's two pockets");
    {
        air::AirSolver solver(air_test::V6bAirMoving());
        air::SetLabellingCap(solver, 3);
        std::string what;
        try {
            (void)solver.step_prescribed(0.0, 2.5e-4);
        } catch (const std::exception& e) {
            what = e.what();
        }
        std::printf("(c) %s\n", what.c_str());
        assert(what.find("the component labelling did not settle in 3 passes") != std::string::npos);
    }
    {   // Task 9's review M-1: the cap's edge; M-5: the legacy profile's host loop
        int P = 0, graph = -1;
        assert(first_step(0, true, &P, &graph).empty() && P > 1 && graph == 1);
        const std::string at_P = first_step(P, true, nullptr, nullptr), below = first_step(P - 1, true, nullptr, nullptr);
        std::printf("(c) the cap's edge: v6b's first step takes %d passes; a cap of %d: %s; a cap of %d: %s\n", P, P, at_P.empty() ? "no error" : at_P.c_str(),
                    P - 1, below.c_str());
        assert(at_P.empty() && below.find("did not settle in " + std::to_string(P - 1) + " passes") != std::string::npos);
        int P_host = 0, graph_host = -1;
        assert(first_step(0, false, &P_host, &graph_host).empty());
        const std::string host_below = first_step(P - 1, false, nullptr, nullptr);
        std::printf("(d) the legacy labelling (83a5db6's host loop): %d passes, labelling_graph %d; a cap of %d: %s\n", P_host, graph_host, P - 1,
                    host_below.c_str());
        assert(P_host == P && graph_host == 0 && host_below.find("did not settle in " + std::to_string(P - 1) + " passes") != std::string::npos);
    }
    std::printf("test_air_reseed_label: OK\n");
    return 0;
}
