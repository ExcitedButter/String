// air_graph.cu - see air_graph.h. Built on CUDA 12.4+'s conditional nodes (cudaGraphConditionalHandleCreate, a WHILE node added
// to the capture with cudaGraphAddNode, its body captured with cudaStreamBeginCaptureToGraph), as the CUDA samples'
// graphConditionalNodes builds them.
#include "air_graph.h"
#include <chrono>
#include <string>

namespace air {
namespace {

void Check(cudaError_t e, const char* what) {
    if (e == cudaSuccess) return;
    (void)cudaGetLastError();
    throw std::runtime_error(std::string("air graph: ") + what + ": " + cudaGetErrorName(e) + " (" + cudaGetErrorString(e) + ")");
}

double MsSinceSteady(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// a graph this file created, destroyed when it leaves scope (an exception included)
struct OwnedGraph {
    cudaGraph_t graph = nullptr;
    OwnedGraph() = default;
    OwnedGraph(const OwnedGraph&) = delete;
    OwnedGraph& operator=(const OwnedGraph&) = delete;
    ~OwnedGraph() {
        if (graph) (void)cudaGraphDestroy(graph);
    }
};

// record between a begun capture of s and its end: an exception from record ends the capture before it leaves, so that the stream
// is usable again (the partial graph is its owner's to destroy). The end is checked: an invalidated capture throws
template <class Record>
void RecordThenEnd(cudaStream_t s, const Record& record, const char* what) {
    try {
        record();
    } catch (...) {
        cudaGraph_t partial = nullptr;
        (void)cudaStreamEndCapture(s, &partial);
        (void)cudaGetLastError();
        throw;
    }
    cudaGraph_t ended = nullptr;   // a capture to a graph returns that graph: its owner keeps it
    Check(cudaStreamEndCapture(s, &ended), what);
}

const char* UpdateResultName(cudaGraphExecUpdateResult r) {
    switch (r) {
        case cudaGraphExecUpdateSuccess: return "cudaGraphExecUpdateSuccess";
        case cudaGraphExecUpdateError: return "cudaGraphExecUpdateError";
        case cudaGraphExecUpdateErrorTopologyChanged: return "cudaGraphExecUpdateErrorTopologyChanged";
        case cudaGraphExecUpdateErrorNodeTypeChanged: return "cudaGraphExecUpdateErrorNodeTypeChanged";
        case cudaGraphExecUpdateErrorFunctionChanged: return "cudaGraphExecUpdateErrorFunctionChanged";
        case cudaGraphExecUpdateErrorParametersChanged: return "cudaGraphExecUpdateErrorParametersChanged";
        case cudaGraphExecUpdateErrorNotSupported: return "cudaGraphExecUpdateErrorNotSupported";
        case cudaGraphExecUpdateErrorUnsupportedFunctionChange: return "cudaGraphExecUpdateErrorUnsupportedFunctionChange";
        case cudaGraphExecUpdateErrorAttributesChanged: return "cudaGraphExecUpdateErrorAttributesChanged";
    }
    return "cudaGraphExecUpdateResult(?)";
}

const char* NodeTypeName(cudaGraphNodeType t) {
    switch (t) {
        case cudaGraphNodeTypeKernel: return "kernel";
        case cudaGraphNodeTypeMemcpy: return "memcpy";
        case cudaGraphNodeTypeMemset: return "memset";
        case cudaGraphNodeTypeHost: return "host";
        case cudaGraphNodeTypeGraph: return "child graph";
        case cudaGraphNodeTypeEmpty: return "empty";
        case cudaGraphNodeTypeConditional: return "conditional";
        default: return "other";
    }
}

// cudaGraphExecUpdate when the executable exists and the topology is unchanged; else a new instantiation. refusal gets why an
// update was refused ("" when it updated or there was nothing to update)
void InstantiateOrUpdate(cudaGraphExec_t& exec, cudaGraph_t graph, int& instantiations, int& updates, std::string& refusal) {
    refusal.clear();
    if (exec) {
        cudaGraphExecUpdateResultInfo info{};
        const cudaError_t e = cudaGraphExecUpdate(exec, graph, &info);
        if (e == cudaSuccess) {
            ++updates;
            return;
        }
        (void)cudaGetLastError();
        refusal = std::string(cudaGetErrorName(e)) + ", " + UpdateResultName(info.result);
        cudaGraphNodeType type{};
        if (info.errorNode && cudaGraphNodeGetType(info.errorNode, &type) == cudaSuccess)
            refusal += std::string(", at a ") + NodeTypeName(type) + " node";
        (void)cudaGetLastError();
        // the refused executable is given up and a new one instantiated
        (void)cudaGraphExecDestroy(exec);
        exec = nullptr;
    }
    Check(cudaGraphInstantiate(&exec, graph, 0), "cudaGraphInstantiate");
    ++instantiations;
}

void CheckGeneration(uint64_t built, uint64_t asked, bool has_exec) {
    if (!has_exec) throw std::logic_error("air graph: launched before it was built");
    if (built != asked)
        throw std::logic_error("stale graph: built at generation " + std::to_string(built) + ", replayed at " + std::to_string(asked));
}

}  // namespace

WhileGraph::~WhileGraph() {
    if (exec_) (void)cudaGraphExecDestroy(exec_);
}

void WhileGraph::build(const Recorder& prologue, const Recorder& body, const Recorder& epilogue, uint64_t generation) {
    const auto t0 = std::chrono::steady_clock::now();
    const cudaStream_t s = CaptureStream();
    OwnedGraph owned;
    Check(cudaGraphCreate(&owned.graph, 0), "cudaGraphCreate");
    const cudaGraph_t graph = owned.graph;
    // the condition is 0 at every launch's start (the prologue sets it)
    cudaGraphConditionalHandle cond{};
    Check(cudaGraphConditionalHandleCreate(&cond, graph, 0, cudaGraphCondAssignDefault), "cudaGraphConditionalHandleCreate");
    // the prologue, the WHILE node after it, the epilogue after the node
    cudaGraph_t body_graph = nullptr;
    Check(cudaStreamBeginCaptureToGraph(s, graph, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal), "capture (prologue)");
    RecordThenEnd(
        s,
        [&] {
            prologue(s, cond);
            cudaStreamCaptureStatus status = cudaStreamCaptureStatusNone;
            cudaGraph_t capturing = nullptr;
            const cudaGraphNode_t* deps = nullptr;
            size_t n_deps = 0;
#if CUDART_VERSION >= 13000   // CUDA 13: the edge-data variants are the names (cudaStreamGetCaptureInfo_v3, ...UpdateCaptureDependencies_v2)
            Check(cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps), "cudaStreamGetCaptureInfo");
#else
            Check(cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps), "cudaStreamGetCaptureInfo");
#endif
            if (status != cudaStreamCaptureStatusActive) Check(cudaErrorStreamCaptureInvalidated, "capture (prologue)");
            cudaGraphNodeParams p = {};
            p.type = cudaGraphNodeTypeConditional;
            p.conditional.handle = cond;
            p.conditional.type = cudaGraphCondTypeWhile;
            p.conditional.size = 1;
            cudaGraphNode_t node = nullptr;
#if CUDART_VERSION >= 13000   // cudaGraphAddNode_v2: the edge data (none) before the count
            Check(cudaGraphAddNode(&node, capturing, deps, nullptr, n_deps, &p), "the WHILE node");
#else
            Check(cudaGraphAddNode(&node, capturing, deps, n_deps, &p), "the WHILE node");
#endif
            body_graph = p.conditional.phGraph_out[0];
#if CUDART_VERSION >= 13000
            Check(cudaStreamUpdateCaptureDependencies(s, &node, nullptr, 1, cudaStreamSetCaptureDependencies), "after the WHILE node");
#else
            Check(cudaStreamUpdateCaptureDependencies(s, &node, 1, cudaStreamSetCaptureDependencies), "after the WHILE node");
#endif
            epilogue(s, cond);
        },
        "capture (epilogue)");
    // the body, into the node's graph (owned by the node)
    Check(cudaStreamBeginCaptureToGraph(s, body_graph, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal), "capture (body)");
    RecordThenEnd(s, [&] { body(s, cond); }, "capture (body) end");
    size_t body_nodes = 0;   // S7 phase 2 Task 4: the body's node count (test_air_multigrid (a): the cycle's launches)
    Check(cudaGraphGetNodes(body_graph, nullptr, &body_nodes), "cudaGraphGetNodes (body)");
    body_nodes_ = int(body_nodes);
    InstantiateOrUpdate(exec_, graph, instantiations_, updates_, last_update_refusal_);
    generation_ = generation;
    last_build_ms_ = MsSinceSteady(t0);
}

void WhileGraph::launch(uint64_t generation, cudaStream_t stream) const {
    CheckGeneration(generation_, generation, exec_ != nullptr);
    Check(cudaGraphLaunch(exec_, stream), "cudaGraphLaunch");
}

bool WhileGraph::built() const { return exec_ != nullptr; }
uint64_t WhileGraph::generation() const { return generation_; }
int WhileGraph::instantiations() const { return instantiations_; }
int WhileGraph::updates() const { return updates_; }
double WhileGraph::last_build_ms() const { return last_build_ms_; }
const std::string& WhileGraph::last_update_refusal() const { return last_update_refusal_; }
int WhileGraph::body_nodes() const { return body_nodes_; }

SequenceGraph::~SequenceGraph() {
    if (exec_) (void)cudaGraphExecDestroy(exec_);
}

void SequenceGraph::build(const Recorder& body, uint64_t generation) {
    const auto t0 = std::chrono::steady_clock::now();
    const cudaStream_t s = CaptureStream();
    OwnedGraph owned;
    Check(cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal), "capture (sequence)");
    try {
        body(s);
    } catch (...) {   // end the capture before the exception leaves, so that the stream is usable again
        (void)cudaStreamEndCapture(s, &owned.graph);
        (void)cudaGetLastError();
        throw;
    }
    Check(cudaStreamEndCapture(s, &owned.graph), "capture (sequence) end");
    InstantiateOrUpdate(exec_, owned.graph, instantiations_, updates_, last_update_refusal_);
    generation_ = generation;
    last_build_ms_ = MsSinceSteady(t0);
}

void SequenceGraph::launch(uint64_t generation) const {
    CheckGeneration(generation_, generation, exec_ != nullptr);
    Check(cudaGraphLaunch(exec_, CaptureStream()), "cudaGraphLaunch");
}

bool SequenceGraph::built() const { return exec_ != nullptr; }
uint64_t SequenceGraph::generation() const { return generation_; }
int SequenceGraph::instantiations() const { return instantiations_; }
int SequenceGraph::updates() const { return updates_; }
double SequenceGraph::last_build_ms() const { return last_build_ms_; }
const std::string& SequenceGraph::last_update_refusal() const { return last_update_refusal_; }

}  // namespace air
