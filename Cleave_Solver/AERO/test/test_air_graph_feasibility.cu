// S7 section 4.6.1 item 4 and A4 (the plan's Task 4): what this toolkit (12.6) and driver (WDDM) allow. (a) a conditional WHILE node
// whose body counts to 100; (b) a rebuild with a body of another launch configuration: cudaGraphExecUpdate on a graph that holds a
// conditional node, or the re-instantiation and its cost; (c) a NaN in the condition's input stops the loop after one pass; (d)
// Cirrus's CG iteration (the operator, the dots, the V-cycle, the vector updates) captured on the per-thread stream and replayed,
// bit for bit the direct launches; (e) a SequenceGraph replayed, and refused at a stale generation (every build's check). The findings
// are written to output/test/s7_graph_feasibility.json (the measurements' section 2.3); the asserts are what Tasks 7 and 9 need
// whichever path they take: (d) and (e) always, (a)-(c) unless the node is unsupported (then the JSON says so and Tasks 7 and 9 take
// their block replays). Only the node's first build and launch decide "unsupported": an error of a later rebuild or replay is recorded
// under its own key and fails the test. Beyond the plan's brief, for Task 7's A4: (f) what an update carries into the node's body
// (another counter, another launch width: the pointers and grid sizes a new generation changes; the condition handle the body saw
// against the new template's) and the cost of a re-instantiation when the body's topology changes; (g) the CG iteration of (d) as the
// body of a WHILE node, three passes bit for bit three direct iterations. The times are indicative (the JSON's "timing" says why).
#undef NDEBUG
#include "Common.h"
#include "air_graph.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>

// a CUDA call that must succeed: on an error, the call and the error's name on stderr, then the test fails
#define CHECK(call)                                                                                             \
    do {                                                                                                        \
        const cudaError_t check_err_ = (call);                                                                  \
        if (check_err_ != cudaSuccess) {                                                                        \
            std::fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, #call, cudaGetErrorName(check_err_)); \
            assert(!"a CUDA call failed");                                                                      \
        }                                                                                                       \
    } while (0)

namespace {

__global__ void StartCount(int* counter, cudaGraphConditionalHandle h) {
    *counter = 0;
    cudaGraphSetConditional(h, 1u);
}

__global__ void SetSeven(int* counter) { *counter = 7; }

__global__ void CountOnce(int* counter, const double* x, cudaGraphConditionalHandle h) {
    if (threadIdx.x == 0 && blockIdx.x == 0) {
        *counter += 1;
        const double v = x ? *x : 0.0;
        cudaGraphSetConditional(h, (*counter < 100 && !isnan(v)) ? 1u : 0u);
    }
}

// (f): the launch's width, gridDim.x * blockDim.x (the body's launch configuration as the replay ran it), and the condition handle the
// body was given
__global__ void RecordBody(int* width, unsigned long long* handle, cudaGraphConditionalHandle h) {
    if (threadIdx.x == 0 && blockIdx.x == 0) {
        *width = int(gridDim.x * blockDim.x);
        *handle = (unsigned long long)h;
    }
}

int ReadInt(const int* d) {
    int v = 0;
    CHECK(cudaMemcpy(&v, d, sizeof(int), cudaMemcpyDeviceToHost));
    return v;
}

void Sync() { CHECK(cudaStreamSynchronize(air::CaptureStream())); }

}  // namespace

int main() {
    json out;
    out["timing"] = "indicative: the host wall time of one build (the capture and the instantiation or update) in one process, not "
                    "measured under section 4.1's protocol";
    const auto write = [&] { std::ofstream(std::string(CS_TEST_OUTPUT_DIR) + "s7_graph_feasibility.json") << out.dump(1) << "\n"; };
    // an error of a rebuild or a replay after the node was shown to work: recorded under key, then the test fails
    const auto fail = [&](const char* key, const std::exception& e) {
        out[key] = e.what();
        write();
        std::fprintf(stderr, "%s: %s\n", key, e.what());
        assert(!"a rebuild or a replay failed");
    };
    int driver = 0, runtime = 0;
    CHECK(cudaDriverGetVersion(&driver));
    CHECK(cudaRuntimeGetVersion(&runtime));
    out["cuda_driver_api"] = driver;
    out["cuda_runtime"] = runtime;
    int* counter = nullptr;
    double* x = nullptr;
    CHECK(cudaMalloc(&counter, sizeof(int)));
    CHECK(cudaMalloc(&x, sizeof(double)));
    CHECK(cudaMemset(x, 0, sizeof(double)));
    // (a) the feature probe: the node built (its handle, the node in the capture, the body's capture, the instantiation) and launched
    // once. A std::runtime_error here, and only here, means the node is unsupported: Tasks 7, 9 and 14 take their block replays
    air::WhileGraph g;
    bool node_ok = true;
    try {
        g.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { StartCount<<<1, 1, 0, s>>>(counter, h); },
                [&](cudaStream_t s, cudaGraphConditionalHandle h) { CountOnce<<<1, 32, 0, s>>>(counter, x, h); },
                [&](cudaStream_t, cudaGraphConditionalHandle) {}, 1);
        g.launch(1);
        const cudaError_t e = cudaStreamSynchronize(air::CaptureStream());
        if (e != cudaSuccess) throw std::runtime_error(std::string("the first launch: ") + cudaGetErrorName(e));
    } catch (const std::runtime_error& e) {   // the node itself refused: Task 7's block replay
        node_ok = false;
        out["while_node_error"] = e.what();
        std::printf("WHILE node unsupported: %s\n", e.what());
    }
    out["while_node"] = node_ok;
    if (node_ok) {
        out["first_build_ms"] = g.last_build_ms();
        int c = ReadInt(counter);
        std::printf("(a) WHILE node: counted to %d (built in %.3f ms)\n", c, g.last_build_ms());
        assert(c == 100);
        // (b) the body at another launch configuration: an update, or a re-instantiation; (c) NaN: one pass; the stale check
        try {
            g.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { StartCount<<<1, 1, 0, s>>>(counter, h); },
                    [&](cudaStream_t s, cudaGraphConditionalHandle h) { CountOnce<<<4, 64, 0, s>>>(counter, x, h); },
                    [&](cudaStream_t, cudaGraphConditionalHandle) {}, 2);
            const bool updated = g.updates() == 1;
            out["exec_update_with_conditional"] = updated;
            out[updated ? "update_ms" : "reinstantiate_ms"] = g.last_build_ms();
            out["exec_update_refusal"] = g.last_update_refusal();
            std::printf("(b) rebuild: %s (%.3f ms)%s%s\n", updated ? "cudaGraphExecUpdate" : "re-instantiated", g.last_build_ms(),
                        g.last_update_refusal().empty() ? "" : "; the update refused: ", g.last_update_refusal().c_str());
            assert(g.instantiations() + g.updates() == 2);
            g.launch(2);
            Sync();
            c = ReadInt(counter);
            std::printf("(b) the rebuilt graph: counted to %d\n", c);
            assert(c == 100);
            const double nan = std::numeric_limits<double>::quiet_NaN();
            CHECK(cudaMemcpy(x, &nan, sizeof(double), cudaMemcpyHostToDevice));
            g.launch(2);
            Sync();
            c = ReadInt(counter);
            std::printf("(c) NaN: %d pass\n", c);
            assert(c == 1);
            bool threw = false;
            try {
                g.launch(3);
            } catch (const std::logic_error& e) {
                threw = std::string(e.what()).find("stale graph") != std::string::npos;
            }
            assert(threw);
        } catch (const std::runtime_error& e) {
            fail("exec_update_error", e);
        }
        // (f) what an update carries into the body: the prologue and the body rebuilt with another counter and another launch width,
        // the old counter set to -1 to stay as it is; RecordBody shows the width the replay ran and the condition handle the body was
        // given, against the handles the two templates were given (the WHILE node evaluates the handle the body sets: with the new
        // template's, the loop counts to 100; with another one, which is 0 at every launch, it would not run). On 12.6 / 610.88 the
        // two templates' handles have the same value (a graph numbers its own handles), so the update has no handle to remap
        int *counter2 = nullptr, *width = nullptr;
        unsigned long long* seen = nullptr;
        CHECK(cudaMalloc(&counter2, sizeof(int)));
        CHECK(cudaMalloc(&width, sizeof(int)));
        CHECK(cudaMalloc(&seen, sizeof(unsigned long long)));
        CHECK(cudaMemset(x, 0, sizeof(double)));   // (c)'s NaN taken back
        air::WhileGraph f;
        unsigned long long h10 = 0, h11 = 0, h_seen = 0;
        int w = 0, c2 = 0;
        bool f_updated = false;
        try {
            f.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { StartCount<<<1, 1, 0, s>>>(counter, h); },
                    [&](cudaStream_t s, cudaGraphConditionalHandle h) {
                        h10 = (unsigned long long)h;
                        CountOnce<<<1, 32, 0, s>>>(counter, x, h);
                        RecordBody<<<1, 32, 0, s>>>(width, seen, h);
                    },
                    [&](cudaStream_t, cudaGraphConditionalHandle) {}, 10);
            f.launch(10);
            Sync();
            c = ReadInt(counter);
            w = ReadInt(width);
            assert(c == 100 && w == 32);
            f.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { StartCount<<<1, 1, 0, s>>>(counter2, h); },
                    [&](cudaStream_t s, cudaGraphConditionalHandle h) {
                        h11 = (unsigned long long)h;
                        CountOnce<<<4, 64, 0, s>>>(counter2, x, h);
                        RecordBody<<<4, 64, 0, s>>>(width, seen, h);
                    },
                    [&](cudaStream_t, cudaGraphConditionalHandle) {}, 11);
            f_updated = f.updates() == 1;
            out["update_carries_parameters_updated"] = f_updated;
            out[f_updated ? "update_carries_parameters_update_ms" : "update_carries_parameters_reinstantiate_ms"] = f.last_build_ms();
            CHECK(cudaMemset(counter, 0xff, sizeof(int)));
            CHECK(cudaMemset(seen, 0, sizeof(unsigned long long)));
            f.launch(11);
            Sync();
            c = ReadInt(counter);
            c2 = ReadInt(counter2);
            w = ReadInt(width);
            CHECK(cudaMemcpy(&h_seen, seen, sizeof(h_seen), cudaMemcpyDeviceToHost));
            std::printf("(f) a rebuild with another counter and launch width: %s (%.3f ms)%s%s; the old counter %d, the new %d, the body's "
                        "width %d\n",
                        f_updated ? "cudaGraphExecUpdate" : "re-instantiated", f.last_build_ms(),
                        f.last_update_refusal().empty() ? "" : "; the update refused: ", f.last_update_refusal().c_str(), c, c2, w);
            std::printf("(f) the condition handles: the first template's %#llx, the new one's %#llx (%s); the updated body saw %#llx\n", h10,
                        h11, h10 != h11 ? "they differ"
                                   : "the same value, a graph's own index of its handle: every WhileGraph template's one handle has it, so "
                                     "an update has no handle to remap",
                        h_seen);
            out["update_carries_parameters"] = c == -1 && c2 == 100 && w == 256;
            out["update_handles_differ"] = h10 != h11;
            out["update_body_saw_new_handle"] = h_seen == h11;
            assert(c == -1 && c2 == 100 && w == 256 && h_seen == h11);
        } catch (const std::runtime_error& e) {
            fail("update_carries_parameters_error", e);
        }
        // (f) then a body of one more node (another topology): the update refused, a re-instantiation and its cost
        try {
            f.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { StartCount<<<1, 1, 0, s>>>(counter2, h); },
                    [&](cudaStream_t s, cudaGraphConditionalHandle h) {
                        CountOnce<<<4, 64, 0, s>>>(counter2, x, h);
                        RecordBody<<<4, 64, 0, s>>>(width, seen, h);
                        RecordBody<<<1, 32, 0, s>>>(width, seen, h);
                    },
                    [&](cudaStream_t, cudaGraphConditionalHandle) {}, 12);
            const bool f_reinstantiated = f.updates() == (f_updated ? 1 : 0);
            out["topology_change_reinstantiated"] = f_reinstantiated;
            out[f_reinstantiated ? "topology_change_reinstantiate_ms" : "topology_change_update_ms"] = f.last_build_ms();
            out["topology_change_refusal"] = f.last_update_refusal();
            f.launch(12);
            Sync();
            c2 = ReadInt(counter2);
            w = ReadInt(width);
            std::printf("(f) a rebuild with one more node in the body: %s (%.3f ms)%s%s; counted to %d, the last node's width %d\n",
                        f_reinstantiated ? "re-instantiated" : "cudaGraphExecUpdate", f.last_build_ms(),
                        f.last_update_refusal().empty() ? "" : "; the update refused: ", f.last_update_refusal().c_str(), c2, w);
            assert(c2 == 100 && w == 32);
        } catch (const std::runtime_error& e) {
            fail("topology_change_error", e);
        }
    }
    // (e) always: a SequenceGraph replays, and a replay at a stale generation is refused (the check every build shares)
    {
        air::SequenceGraph q;
        q.build([&](cudaStream_t s) { SetSeven<<<1, 1, 0, s>>>(counter); }, 5);
        CHECK(cudaMemset(counter, 0, sizeof(int)));
        q.launch(5);
        Sync();
        int c = ReadInt(counter);
        bool threw = false;
        try {
            q.launch(6);
        } catch (const std::logic_error& e) {
            threw = std::string(e.what()).find("stale graph: built at generation 5, replayed at 6") != std::string::npos;
        }
        std::printf("(e) a SequenceGraph: replayed (%d), a stale replay %s\n", c, threw ? "refused" : "NOT refused");
        assert(c == 7 && threw);
        out["sequence_graph"] = true;
        // a rebuild at the next generation with another launch configuration (the block replay's refresh): an update expected
        q.build([&](cudaStream_t s) { SetSeven<<<2, 32, 0, s>>>(counter); }, 6);
        CHECK(cudaMemset(counter, 0, sizeof(int)));
        q.launch(6);
        Sync();
        c = ReadInt(counter);
        const bool updated = q.updates() == 1;
        out["sequence_update"] = updated;
        out[updated ? "sequence_update_ms" : "sequence_reinstantiate_ms"] = q.last_build_ms();
        std::printf("(e) the SequenceGraph rebuilt at another launch configuration: %s (%.3f ms)%s%s, replayed (%d)\n",
                    updated ? "cudaGraphExecUpdate" : "re-instantiated", q.last_build_ms(),
                    q.last_update_refusal().empty() ? "" : "; the update refused: ", q.last_update_refusal().c_str(), c);
        assert(c == 7);
    }
    // (d) Cirrus's CG iteration on the per-thread stream
    {
        std::ifstream in(std::string(CS_TEST_CONFIG_DIR) + "air/v2_plate_impulsive_l5.json");
        json scene = json::parse(in, nullptr, true, true);
        scene["scene"]["box"]["ledger"] = false;
        // the paths the config gives relative to the repository's root, made absolute: ctest runs in the build tree
        scene["scene"]["box"]["sheets"][0]["mesh"] = std::string(CS_TEST_ASSET_DIR) + "air/plate_10x10.obj";
        scene["driver"]["output_base_dir"] = std::string(CS_TEST_OUTPUT_DIR) + "air_graph_feasibility";
        air::AirSolver solver(scene);
        (void)solver.step_prescribed(0.0, 1e-3);
        const bool same = air::CaptureCgIterationMatches(solver);
        std::printf("(d) the CG iteration captured on the per-thread stream: %s\n", same ? "bitwise equal" : "DIFFERS");
        out["cirrus_capture"] = same;
        write();   // before the assert, so that a failing (d) is recorded too (Step 5's branch)
        assert(same);
        // (g) the same iteration as a WHILE node's body, three passes (the node supported)
        if (node_ok) {
            const bool in_while = air::CaptureCgIterationsInWhileMatches(solver, 3);
            std::printf("(g) three CG iterations as a WHILE node's body: %s\n", in_while ? "bitwise equal" : "DIFFERS");
            out["cirrus_in_while"] = in_while;
            write();
            assert(in_while);
        }
    }
    if (!node_ok) {   // (a)-(c) and (g) did not run: not a pass (final review, item 9); ctest's SKIP_RETURN_CODE 77 (test/CMakeLists.txt) reports it skipped
        std::printf("SKIPPED: no conditional node on this toolkit ((d) and (e) ran and passed)\n");
        return 77;
    }
    std::printf("test_air_graph_feasibility: OK\n");
    return 0;
}
