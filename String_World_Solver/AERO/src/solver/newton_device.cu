// newton_device.cu - see newton_device.cuh. S7 S2 (the S7 phase-1 plan's Task 14): the decision kernels, each the host's statements
// of Stepper::Impl::newton_step_host / solve_subproblem in their order, and NewtonSequence, the Newton step's launches captured per
// generation with the halving fallback as a conditional WHILE node (Task 4's mechanism, src/air/air_graph.cu's CUDA 13 calls).
#include "solver/newton_device.cuh"
#include "core/cuda_check.h"
#include "core/log.h"
#include <chrono>
#include <cmath>
#include <exception>
#include <stdexcept>

namespace cs {

namespace {

// the host's combine_positional_parts (stepper.cu): e = h[0]; e += h2 h[1]; bending: e += h2 h[2]; wall: e += h[5]
__device__ double combine_positional_dev(const double* h, const NewtonConstants& c) {
    double e = h[0];
    e = __dadd_rn(e, __dmul_rn(c.h2, h[1]));
    if (c.bending) e = __dadd_rn(e, __dmul_rn(c.h2, h[2]));
    if (c.wall) e = __dadd_rn(e, h[5]);   // kg m^2 already (CM section 6.1): no h2
    return e;
}
// the host's combine_contact_parts: e = 0; contact: e += h[3]; e += h[4]
__device__ double combine_contact_dev(const double* h, const NewtonConstants& c) {
    double e = 0.0;
    if (c.contact) {
        e = __dadd_rn(e, h[3]);
        e = __dadd_rn(e, h[4]);
    }
    return e;
}
// the host's acceptance test: E <= E0 + tol * std::max(1.0, |E0|), std::max(1.0, a) picking (1.0 < a) ? a : 1.0
__device__ bool accepts_dev(double E, double E0, const NewtonConstants& c) {
    const double a = fabs(E0);
    return E <= __dadd_rn(E0, __dmul_rn(c.tol, (1.0 < a) ? a : 1.0));
}
__device__ __forceinline__ double quiet_nan() { return __longlong_as_double(0x7ff8000000000000ll); }
// the fallback's condition (the host loop's for (; it <= max_halvings; ...) with no trial accepted)
__device__ __forceinline__ unsigned fallback_go(const NewtonRecord* rec, const NewtonConstants& c) {
    return (!rec->accepted && rec->it <= c.max_halvings) ? 1u : 0u;
}

}  // namespace

// The step's start (newton_step_host's E0 and r): r = 1, or min(1, t_inv) as std::min(r, t_inv) picks; E0 from slot 0. The
// positional part is recomputed at x_hat where the host may reuse its cache: the same deterministic kernels at the same x_hat,
// x_tilde, masses and x_prev give the same bits.
__global__ void k_newton_E0(const double* parts, const real* t_inv, NewtonRecord* rec, NewtonConstants c) {
    real r = real(1);
    if (t_inv) r = (*t_inv < r) ? *t_inv : r;
    rec->r = r;
    rec->accepted = 0, rec->accepted_slot = -1, rec->halvings = 0, rec->it = 0, rec->stop = 0;
    rec->rms_v = quiet_nan();
    const double pos = combine_positional_dev(parts, c);
    rec->e_pos_cache = pos;
    rec->E0 = __dadd_rn(pos, combine_contact_dev(parts, c));
}

// A trial's position: x_hat = x_ls0 + (r scale) p, r read on the device; scale 1, 0.5, 0.25 for the batched slots (the host's
// rk[k] = r * factor, exact), 1 in the fallback
__global__ void k_axpy_free_dev(int n, const NewtonRecord* rec, real scale, const real3* x0, const real3* p, real3* x_hat) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const real rs = rec->r * scale;
    x_hat[i] = axpy_free_value(rs, x0[i], p[i]);
}

// The batched decision (newton_step_host's batched block): the first accepted of the three trials r, r/2, r/4; none accepted: x_hat
// holds the last trial (its positional energy is the cache), r = r/8 and the fallback starts at it = 3
__global__ void k_newton_batched(const double* parts, NewtonRecord* rec, NewtonConstants c) {
    real rk[3];
    for (int k = 0; k < 3; ++k) rk[k] = rec->r * real(k == 0 ? 1.0 : k == 1 ? 0.5 : 0.25);
    for (int k = 0; k < 3; ++k) {
        const double pos = combine_positional_dev(parts + 6 * k, c);
        if (accepts_dev(__dadd_rn(pos, combine_contact_dev(parts + 6 * k, c)), rec->E0, c)) {
            rec->e_pos_cache = pos, rec->accepted = 1, rec->accepted_slot = k, rec->halvings += k, rec->r = rk[k];
            return;
        }
    }
    rec->e_pos_cache = combine_positional_dev(parts + 12, c);   // x_hat holds the last trial
    rec->accepted = 0, rec->accepted_slot = -1, rec->halvings += 3, rec->r = rk[2] * real(0.5), rec->it = 3;
}

// The restore of the accepted trial (the host's "x_hat holds the last trial: restore trial k") when it is slot 0 or 1
__global__ void k_newton_restore(int n, const NewtonRecord* rec, const real3* x0, const real3* p, real3* x_hat) {
    const int k = rec->accepted_slot;
    if (k != 0 && k != 1) return;
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) x_hat[i] = axpy_free_value(rec->r, x0[i], p[i]);
}

__global__ void k_newton_fallback_start(const NewtonRecord* rec, NewtonConstants c, cudaGraphConditionalHandle h) {
    cudaGraphSetConditional(h, fallback_go(rec, c));
}

// One fallback trial's decision (the host loop's body after the trial's evaluation); x_hat holds the trial, accepted or not
__global__ void k_newton_halving(const double* parts, NewtonRecord* rec, NewtonConstants c, cudaGraphConditionalHandle h,
                                 int use_handle) {
    const double pos = combine_positional_dev(parts, c);
    rec->e_pos_cache = pos;
    if (accepts_dev(__dadd_rn(pos, combine_contact_dev(parts, c)), rec->E0, c)) {
        rec->accepted = 1;
    } else {
        rec->r = rec->r * real(0.5);
        rec->halvings += 1;
        rec->it += 1;
    }
    if (use_handle) cudaGraphSetConditional(h, fallback_go(rec, c));
}

// The PCG's outcome (Pcg::solve_fused's PcgStats, from the fused kernel's state) and its path; S7 S3: the kernel that ran from its
// own word (PcgDeviceState::pipelined, which both fused kernels write)
__global__ void k_newton_pcg_outcome(const PcgDeviceState* S, NewtonRecord* rec, int fused, int factor) {
    rec->pcg_iters = S->iter, rec->pcg_converged = S->converged;
    rec->pcg_r0 = sqrt(S->bb), rec->pcg_r = sqrt(S->rr);
    if (factor)   // S7 phase 2 Task 7 (P2-RA12): the block-Jacobi-weighted ratio of the factor PCG's stop
        rec->pcg_pratio = (S->rd0 > 0.0 && S->rd >= 0.0) ? sqrt(S->rd / S->rd0) : 0.0;
    else
        rec->pcg_pratio = (S->rz0 > 0.0 && S->rz >= 0.0) ? sqrt(S->rz / S->rz0) : 0.0;
    rec->pcg_fused = fused, rec->pcg_pipelined = factor ? 0 : S->pipelined;
    rec->pcg_factor = factor;
}

// The velocity test (solve_subproblem): stop when r == 1 and (vtol <= 0 or n_free == 0 or rms_v < vtol); the device's sqrt and
// division are correctly rounded, as the host's
__global__ void k_newton_stop(const double* sum_sq, NewtonRecord* rec, NewtonConstants c) {
    rec->stop = 0;
    rec->rms_v = quiet_nan();
    if (rec->r != real(1)) return;
    if (c.vtol <= 0.0 || c.n_free == 0) {
        rec->stop = 1;
        return;
    }
    rec->rms_v = sqrt(*sum_sq / double(c.n_free)) / c.h;
    rec->stop = rec->rms_v < c.vtol ? 1 : 0;
}

__global__ void k_poison(double* d) { *d = quiet_nan(); }

// ---- NewtonSequence ----------------------------------------------------------------------------------------------------------
void NewtonSequence::run(cudaStream_t s, std::uint64_t generation, bool sized, const Recorder& before, const Recorder& pcg,
                         const Recorder& after, bool force_direct) {
    last_direct_ = false;
    if (enabled && generation != generation_) {
        generation_ = generation;
        captured_ = false;
    }
    if (!enabled || force_direct || (!captured_ && !sized)) {   // a direct run: the same launches, every buffer they size grown outside a capture
        last_direct_ = true;
        ++direct_;
        before(s);
        pcg(s);
        after(s);
        return;
    }
    if (!captured_) {
        try {
            if (debug_refuse_capture) throw std::runtime_error("refused by the test switch debug_refuse_capture");
            if (cooperative_in_graph) {
                record(s, one_, [&] {
                    before(s);
                    pcg(s);
                    after(s);
                });
            } else {   // Task 4 refused the cooperative launch in a capture: two graphs around it
                record(s, before_, [&] { before(s); });
                record(s, after_, [&] { after(s); });
            }
        } catch (const std::exception& e) {
            // Task 14's review M-6: a refused capture (record() has left the stream out of capture and destroyed the partial graph;
            // a capture executes nothing) degrades to the direct run, the same launches, logged once and counted; the spec forbids
            // only a replay at a stale generation (section 11.2 mode 1), which this never does. A genuine CUDA fault throws again
            // from the direct run.
            ++capture_refusals_;
            enabled = false;
            log().warn("newton graph (S7 S2): the capture was refused ({}); this stepper's Newton steps run directly from here on",
                       e.what());
            last_direct_ = true;
            ++direct_;
            before(s);
            pcg(s);
            after(s);
            return;
        }
        captured_ = true;
    }
    // Task 14's review M-6, the recorded limitation for phase 2: only the capture's refusals degrade (above); a launch of a graph that
    // was built and instantiated and fails here (CS_CUDA_CHECK) aborts the run, with no fallback to the direct run.
    ++replays_;
    if (cooperative_in_graph) {
        CS_CUDA_CHECK(cudaGraphLaunch(one_, s));
    } else {
        CS_CUDA_CHECK(cudaGraphLaunch(before_, s));
        pcg(s);   // the cooperative launch itself, on the same stream between the two graphs
        CS_CUDA_CHECK(cudaGraphLaunch(after_, s));
    }
}

void NewtonSequence::record(cudaStream_t s, cudaGraphExec_t& exec, const std::function<void()>& body) {
    struct Clock {   // the host time of this capture with its update or instantiation, added however record() leaves
        double& total;
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        ~Clock() { total += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); }
    } clock{capture_ms_};
    pending_.clear();
    cudaGraph_t graph = nullptr;
    bool in_body = false;
    ++detail::g_stream_capture_depth;   // CS_CUDA_KERNEL_CHECK does not synchronise; DeviceArray::reallocate throws
    try {
        CS_CUDA_CHECK(cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal));
        body();
        CS_CUDA_CHECK(cudaStreamEndCapture(s, &graph));
        for (const PendingWhile& w : pending_) {   // each WHILE node's body, captured into the node's own graph (Task 4's order)
            CS_CUDA_CHECK(cudaStreamBeginCaptureToGraph(s, w.body_graph, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal));
            in_body = true;
            w.body(s, w.handle);
            cudaGraph_t same = nullptr;
            CS_CUDA_CHECK(cudaStreamEndCapture(s, &same));   // the node's graph: owned by graph
            in_body = false;
        }
    } catch (...) {   // leave the stream out of capture before the error propagates (pcg.cu's capture_block pattern)
        --detail::g_stream_capture_depth;
        cudaStreamCaptureStatus st = cudaStreamCaptureStatusNone;
        cudaGraph_t partial = nullptr;
        if (cudaStreamIsCapturing(s, &st) == cudaSuccess && st != cudaStreamCaptureStatusNone) (void)cudaStreamEndCapture(s, &partial);
        if (partial && !in_body) (void)cudaGraphDestroy(partial);
        if (graph) (void)cudaGraphDestroy(graph);
        (void)cudaGetLastError();
        pending_.clear();
        throw;
    }
    --detail::g_stream_capture_depth;
    pending_.clear();
    ++captures_;
    if (exec) {
        cudaGraphExecUpdateResultInfo info{};
        if (cudaGraphExecUpdate(exec, graph, &info) == cudaSuccess) {
            ++updates_;
            (void)cudaGraphDestroy(graph);
            return;
        }
        (void)cudaGetLastError();   // refused (a changed topology: a term's launches appearing or going): re-instantiate
        (void)cudaGraphExecDestroy(exec);
        exec = nullptr;
    }
    const cudaError_t e = cudaGraphInstantiate(&exec, graph, 0);
    (void)cudaGraphDestroy(graph);
    if (e != cudaSuccess) exec = nullptr;
    CS_CUDA_CHECK(e);
}

bool NewtonSequence::capture_while(cudaStream_t s, const CondRecorder& start, const CondRecorder& body) {
    cudaStreamCaptureStatus status = cudaStreamCaptureStatusNone;
    CS_CUDA_CHECK(cudaStreamIsCapturing(s, &status));
    if (status != cudaStreamCaptureStatusActive || !while_in_graph) return false;
    cudaGraph_t capturing = nullptr;
    const cudaGraphNode_t* deps = nullptr;
    size_t n_deps = 0;
#if CUDART_VERSION >= 13000   // CUDA 13: the edge-data variants are the names (as src/air/air_graph.cu)
    CS_CUDA_CHECK(cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps));
#else
    CS_CUDA_CHECK(cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps));
#endif
    // the condition is 0 at every launch's start (Task 4's choice, air_graph.cu): start's kernel sets it before the node
    cudaGraphConditionalHandle handle{};
    CS_CUDA_CHECK(cudaGraphConditionalHandleCreate(&handle, capturing, 0, cudaGraphCondAssignDefault));
    start(s, handle);
#if CUDART_VERSION >= 13000
    CS_CUDA_CHECK(cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps));
#else
    CS_CUDA_CHECK(cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps));
#endif
    if (status != cudaStreamCaptureStatusActive) CS_CUDA_CHECK(cudaErrorStreamCaptureInvalidated);
    cudaGraphNodeParams p = {};
    p.type = cudaGraphNodeTypeConditional;
    p.conditional.handle = handle;
    p.conditional.type = cudaGraphCondTypeWhile;
    p.conditional.size = 1;
    cudaGraphNode_t node = nullptr;
#if CUDART_VERSION >= 13000   // cudaGraphAddNode_v2: the edge data (none) before the count
    CS_CUDA_CHECK(cudaGraphAddNode(&node, capturing, deps, nullptr, n_deps, &p));
    CS_CUDA_CHECK(cudaStreamUpdateCaptureDependencies(s, &node, nullptr, 1, cudaStreamSetCaptureDependencies));
#else
    CS_CUDA_CHECK(cudaGraphAddNode(&node, capturing, deps, n_deps, &p));
    CS_CUDA_CHECK(cudaStreamUpdateCaptureDependencies(s, &node, 1, cudaStreamSetCaptureDependencies));
#endif
    pending_.push_back({p.conditional.phGraph_out[0], handle, body});
    return true;
}

NewtonSequence::~NewtonSequence() {
    for (cudaGraphExec_t e : {one_, before_, after_})
        if (e) (void)cudaGraphExecDestroy(e);
}

}  // namespace cs
