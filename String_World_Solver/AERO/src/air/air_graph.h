// air::WhileGraph and air::SequenceGraph (S7 sections 6.0 P3, P4 and 6.1 A4; the plan's Task 4): CUDA graphs recorded by stream
// capture on the air's capture stream, built once per grid generation and refreshed by cudaGraphExecUpdate where the toolkit and the
// driver allow it (re-instantiated otherwise, both counted); a replay at another generation than its build's is refused (section 11.2,
// failure mode 1). C++17; the CUDA runtime only, no Cirrus header.
#pragma once
#include <cuda_runtime.h>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <string>

namespace air {

// The stream the air captures on: the per-thread default stream, where every launch of the air library goes (P-R7). On Step 5's
// branch (the per-thread stream not capturable) a blocking stream of the air's own, created once, which the captured launches take
// explicitly.
inline cudaStream_t CaptureStream() { return cudaStreamPerThread; }

// prologue -> while (condition) { body } -> epilogue, each part recorded by stream capture; the condition is set by kernels of the
// prologue and the body through handle() (cudaGraphSetConditional). Built once per generation; a rebuild refreshes the executable
// with cudaGraphExecUpdate when the topology is unchanged and re-instantiates it otherwise (both counted).
// The condition is 0 at the start of every launch (cudaGraphCondAssignDefault): a prologue that sets nothing runs no body pass.
// A CUDA error of a capture, of the conditional node or of the instantiation throws std::runtime_error ("air graph: ...", the
// error's name in it); a build that throws keeps the previous build's generation, and leaves no executable (built() false) when it
// threw at the instantiation that followed a refused update.
class WhileGraph {
public:
    using Recorder = std::function<void(cudaStream_t stream, cudaGraphConditionalHandle condition)>;
    WhileGraph() = default;
    ~WhileGraph();
    WhileGraph(const WhileGraph&) = delete;
    WhileGraph& operator=(const WhileGraph&) = delete;
    void build(const Recorder& prologue, const Recorder& body, const Recorder& epilogue, uint64_t generation);
    // throws std::logic_error "stale graph: built at generation G, replayed at H" when generation is not the build's (section 11.2
    // mode 1). S7 phase 2 Task 5b: launched on stream (the capture stream by default; the probe's own non-blocking stream under
    // acceleration.probe_stream, whose caller fences it against the work the graph reads and writes)
    void launch(uint64_t generation, cudaStream_t stream = CaptureStream()) const;
    bool built() const;
    uint64_t generation() const;
    int instantiations() const;   // re-instantiations included
    int updates() const;          // cudaGraphExecUpdate successes
    double last_build_ms() const; // the capture and the instantiation or update, host wall time
    // why the last build's cudaGraphExecUpdate was refused (the cudaError_t, the cudaGraphExecUpdateResult and the type of the node
    // it named), "" when that build updated or had no executable to update
    const std::string& last_update_refusal() const;
    // S7 phase 2 Task 4: the last build's body graph's node count (cudaGraphGetNodes after the body's capture); 0 before the first build
    int body_nodes() const;

private:
    cudaGraphExec_t exec_ = nullptr;
    uint64_t generation_ = 0;
    int instantiations_ = 0, updates_ = 0;
    int body_nodes_ = 0;
    double last_build_ms_ = 0;
    std::string last_update_refusal_;
};

// A plain captured sequence (no condition), the same build and stale rules: Task 7's block replay and Task 9's labelling blocks
// where the WHILE node is refused, the stale check's test
class SequenceGraph {
public:
    using Recorder = std::function<void(cudaStream_t stream)>;
    SequenceGraph() = default;
    ~SequenceGraph();
    SequenceGraph(const SequenceGraph&) = delete;
    SequenceGraph& operator=(const SequenceGraph&) = delete;
    void build(const Recorder& body, uint64_t generation);   // captured on CaptureStream(); then an update or an instantiation
    void launch(uint64_t generation) const;                  // the stale check of WhileGraph::launch, then cudaGraphLaunch
    bool built() const;
    uint64_t generation() const;
    int instantiations() const;
    int updates() const;
    double last_build_ms() const;
    const std::string& last_update_refusal() const;   // as WhileGraph's

private:
    cudaGraphExec_t exec_ = nullptr;
    uint64_t generation_ = 0;
    int instantiations_ = 0, updates_ = 0;
    double last_build_ms_ = 0;
    std::string last_update_refusal_;
};

}  // namespace air
