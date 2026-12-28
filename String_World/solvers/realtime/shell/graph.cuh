#pragma once
namespace rt {
using Conditional = cudaGraphConditionalHandle;
using Stream = cudaStream_t;
struct Recorded {
    cudaGraphExec_t exec{};
    Constraint *pairs{};
    double h = 0.;
    Recorded() = default;
    Recorded(const Recorded &) = delete;
    Recorded &operator=(const Recorded &) = delete;
    ~Recorded() {
        if (exec) cudaGraphExecDestroy(exec);
    }
    void reset() {
        if (exec) CHECK(cudaGraphExecDestroy(exec));
        exec = nullptr;
    }
};
// Append a conditional loop to an in-progress stream capture. Its
// body is captured separately, after ending the parent capture.
inline cudaGraph_t loop_body(cudaGraph_t parent, Conditional h, Stream stream) {
    cudaStreamCaptureStatus state;
    cudaGraph_t graph = nullptr;
    const cudaGraphNode_t *deps = nullptr;
    size_t n = 0;
    CHECK(cudaStreamGetCaptureInfo(stream, &state, nullptr, &graph, &deps, nullptr, &n));
    if (state != cudaStreamCaptureStatusActive || graph != parent) throw std::runtime_error("CUDA record error");
    cudaGraphNodeParams p{};
    p.type = cudaGraphNodeTypeConditional;
    p.conditional.handle = h;
    p.conditional.type = cudaGraphCondTypeWhile;
    p.conditional.size = 1;
    cudaGraphNode_t node;
    CHECK(cudaGraphAddNode(&node, parent, deps, nullptr, n, &p));
    CHECK(cudaStreamUpdateCaptureDependencies(stream, &node, nullptr, 1, cudaStreamSetCaptureDependencies));
    return p.conditional.phGraph_out[0];
}
__global__ void assess(State st, double *e, Conditional retry, int limit, bool first) {
    Report &o = *st.out;
    int k = first ? 0 : o.retry;
    double h2 = st.h * st.h;
    double a = e[0] + h2 * (e[1] + e[2]), b = e[3] + h2 * (e[4] + e[5]);
    if (!isfinite(a)) o.failed = 11;
    bool accept = isfinite(b) && b <= a + st.lsTol * fmax(1., fabs(a));
    if (accept)
        o.halves += k;
    else if (k >= limit)
        o.failed = 22;
    o.lastE = b;
    o.done = accept;
    o.retry = k + 1;
    cudaGraphSetConditional(retry, (!accept && !o.failed && !o.unconverged) ? 1 : 0);
}
__global__ void smaller_step(State st, const V *step, V *trial) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < st.n) trial[i] = st.x[i] + ldexp(1., -st.out->retry) * step[i];
}
__global__ void decide_loop(State st, Conditional repeat) {
    Report &o = *st.out;
    double a = o.alpha > st.alpha_min ? o.alpha : 0.;
    o.amin = fmin(o.amin, a);
    o.sum += a;
    if (++o.outer >= st.Kmin) o.beta *= 1. - a;
    bool moving = a > 0 && o.continued < st.Kmin && o.dx2 >= st.vtol * st.vtol * st.h * st.h * st.n;
    if (o.beta <= st.eps) {
        if (moving)
            o.continued++;
        else
            o.complete = 1;
    }
    if (!o.complete && o.outer >= st.outer_max) o.failed = 23;
    cudaGraphSetConditional(repeat, !o.complete && !o.failed && !o.unconverged ? 1 : 0);
}
} // namespace rt
