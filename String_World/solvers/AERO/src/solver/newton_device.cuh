#pragma once
// newton_device.cuh - S7 S2 (doc/aero-s7-performance-spec.md section 6.2; the S7 phase-1 plan's Task 14): the Newton step's
// decisions on the device and its launches as a graph, for the s7 profile (acceleration.newton_on_device). The host's statements of
// Stepper::Impl::newton_step_host (the acceptance test, the batched choice and its restore, the halving fallback, the inversion
// guard's bound, the velocity test, the PCG's outcome) are one-thread kernels here, in the host's order and with __dadd_rn /
// __dmul_rn wherever a product meets a sum (MSVC rounds each host operation; nvcc would contract), so that every energy and every
// decision is the host's bit for bit; one packed readback (NewtonRecord) a Newton step. NewtonSequence captures the step's launches
// per generation (P4) on the PCG's blocking stream (P3) and replays them. C++20, cs_device; nvcc translation units only.
#include "core/typedef.cuh"
#include "linsys/pcg.cuh"
#include <cuda_runtime.h>
#include <cstdint>
#include <functional>
#include <vector>

namespace cs {

struct NewtonRecord {                 // device; one pinned copy a Newton step
    double E0;                        // the model energy at x_ls0
    double e_pos_cache;               // the positional energy of the trial x_hat holds (the stepper's e_pos_cache)
    double rms_v;                     // the accepted increment's RMS velocity (MS section 7); NaN when not evaluated
    double pcg_r0, pcg_r, pcg_pratio; // the PCG's initial and final residual and preconditioned ratio (the cap's warning)
    real r;                           // the accepted step size, or the last halved one (exhausted): newton_step's return value
    int accepted;                     // 1: a trial was accepted
    int accepted_slot;                // batched: the slot accepted (-1: none)
    int halvings;                     // the Newton step's halvings
    int it;                           // the fallback's trial counter (the host loop's it)
    int pcg_iters, pcg_converged;     // the PCG's outcome (PcgStats' iterations, converged)
    int pcg_fused, pcg_pipelined;     // the path the solve took (F3: StepStats' path counters count from it; pipelined the kernel's own word, S7 S3)
    int stop;                         // the Newton loop ends after this step (solve_subproblem's two breaks)
    int pcg_factor;                   // S7 phase 2 Task 7: the solve ran on the factor path (StepStats::pcg_factor_solves counts it)
};

// The Newton step's constants, passed by value to the decision kernels (fixed for a step: h and the scene's options)
struct NewtonConstants {
    double h2, tol, vtol, h;
    int n_free, bending, wall, contact, max_halvings;
};

struct NewtonCounts {                 // the counts that size the Newton step's launches and buffers (Pcg's fused grid, the pair side)
    long long rows = 0, pairs = 0, friction = 0, hinges = 0, wall = 0, blocks = 0;
    bool within(const NewtonCounts& o) const {   // every count <= o's
        return rows <= o.rows && pairs <= o.pairs && friction <= o.friction && hinges <= o.hinges && wall <= o.wall &&
               blocks <= o.blocks;
    }
    NewtonCounts max_with(const NewtonCounts& o) const {   // the elementwise maximum
        NewtonCounts m;
        m.rows = rows > o.rows ? rows : o.rows;
        m.pairs = pairs > o.pairs ? pairs : o.pairs;
        m.friction = friction > o.friction ? friction : o.friction;
        m.hinges = hinges > o.hinges ? hinges : o.hinges;
        m.wall = wall > o.wall ? wall : o.wall;
        m.blocks = blocks > o.blocks ? blocks : o.blocks;
        return m;
    }
};

// a line-search trial's position x0 + r p: the host path's k_axpy_free and the device's trial and restore kernels evaluate this one
// expression, so that nvcc contracts it alike in every kernel
__device__ __forceinline__ real3 axpy_free_value(real r, const real3& x0, const real3& p) { return x0 + r * p; }

// ---- the decision kernels (newton_device.cu), one thread each but the trial positions ----
// the step's start: r = 1, or min(1, *t_inv) as std::min picks (t_inv null without the inversion guard); E0 from slot 0's parts
__global__ void k_newton_E0(const double* parts, const real* t_inv, NewtonRecord* rec, NewtonConstants c);
// a trial's position x_hat = x0 + (rec->r scale) p (scale 1, 0.5, 0.25 for the batched slots; 1 in the fallback)
__global__ void k_axpy_free_dev(int n, const NewtonRecord* rec, real scale, const real3* x0, const real3* p, real3* x_hat);
// the batched decision: the first accepted of the three trials (parts: three six-part slots)
__global__ void k_newton_batched(const double* parts, NewtonRecord* rec, NewtonConstants c);
// the restore of the accepted batched trial when it is slot 0 or 1 (x_hat holds slot 2)
__global__ void k_newton_restore(int n, const NewtonRecord* rec, const real3* x0, const real3* p, real3* x_hat);
// the WHILE node's condition before its first pass: nothing accepted and it <= max_halvings
__global__ void k_newton_fallback_start(const NewtonRecord* rec, NewtonConstants c, cudaGraphConditionalHandle h);
// one fallback trial's decision (x_hat holds the trial, accepted or not); with use_handle the WHILE node's condition for its next pass
__global__ void k_newton_halving(const double* parts, NewtonRecord* rec, NewtonConstants c, cudaGraphConditionalHandle h,
                                 int use_handle);
// the PCG's outcome from the fused kernel's state, and its path (pipelined: S->pipelined, S7 S3); S7 phase 2 Task 7: with factor, the
// factor PCG's state: pcg_factor 1, pcg_pratio = sqrt(rd / rd0) (the block-Jacobi-weighted ratio, P2-RA12), pcg_pipelined 0
__global__ void k_newton_pcg_outcome(const PcgDeviceState* S, NewtonRecord* rec, int fused, int factor);
// the velocity test: stop when r == 1 and (vtol <= 0 or n_free == 0 or rms_v < vtol); sum_sq is reduce_sum_sq_to's of p
__global__ void k_newton_stop(const double* sum_sq, NewtonRecord* rec, NewtonConstants c);
// test-only (Stepper::debug_poison_energy): a quiet NaN into *d
__global__ void k_poison(double* d);

// The Newton step's launches, captured per generation (S2, P4) on the stream the caller gives (the PCG's blocking stream, P3).
// The generation is the caller's hash of everything a recorder passes by value or sizes a launch with; an unchanged generation
// replays. Nothing is allocated inside a capture: a generation whose buffers may still grow (sized false) runs its recorders
// directly first (DeviceArray::reallocate throws inside a captured region, device_buffer.cuh).
// S7 phase 2 Task 7: a GraphWhileHost (linsys/pcg.cuh), so that the factor PCG's WHILE node joins the Newton step's capture.
class NewtonSequence : public GraphWhileHost {
public:
    using Recorder = std::function<void(cudaStream_t)>;
    using CondRecorder = GraphWhileHost::CondRecorder;
    NewtonSequence() = default;
    NewtonSequence(const NewtonSequence&) = delete;
    NewtonSequence& operator=(const NewtonSequence&) = delete;
    ~NewtonSequence() override;
    // A new generation whose buffers may still grow (sized false) runs the three recorders directly: every buffer they size grows
    // there, outside any capture. Otherwise a new generation is captured (one graph of the three with cooperative_in_graph, else
    // two graphs, before and after, with pcg launched directly between them), refreshed by cudaGraphExecUpdate or re-instantiated,
    // and launched; an unchanged generation replays. A capture that throws degrades to direct runs (capture_refusals, below).
    // S7 phase 2 Task 7: force_direct runs the three recorders directly (counted in direct_runs), whatever the generation (the factor's
    // sample: its D2H copies and event outside any capture, P2-RA7); the generation is still taken, so that the next run captures it.
    void run(cudaStream_t s, std::uint64_t generation, bool sized, const Recorder& before, const Recorder& pcg, const Recorder& after,
             bool force_direct = false);
    // Inside a capture on s with while_in_graph: start's kernel sets the handle, then a WHILE node whose body is captured once the
    // enclosing capture ends; returns false and records nothing otherwise (a direct run, or the node refused by Task 4's result)
    bool capture_while(cudaStream_t s, const CondRecorder& start, const CondRecorder& body) override;
    // The defaults are Task 4's recorded results (output/test/s7_pcg_capture.json "cooperative_capture" true and
    // "cooperative_update_grid" true; output/test/s7_graph_feasibility.json "while_node" true; doc/aero-s7-measurements.md section
    // 2.3: the cooperative launch captured and its grid changed by an update, the conditional WHILE node supported): one graph with
    // the PCG's cooperative launch inside, the halving fallback in a WHILE node. The refused branches stay built and tested
    // (test_stepper_device_newton's case (d) forces them).
    bool cooperative_in_graph = true;   // Task 4's (a); false: two graphs around the PCG's launch
    bool while_in_graph = true;         // Task 4's WHILE node; false: the host drives the halving fallback
    bool enabled = true;                // false: every call runs the recorders directly (a test switch)
    bool last_direct() const { return last_direct_; }   // the last run() ran its recorders directly
    int captures() const { return captures_; }      // graphs captured (two a generation on the refused cooperative branch)
    int updates() const { return updates_; }        // ... of which refreshed an executable by cudaGraphExecUpdate
    int replays() const { return replays_; }        // run() calls that launched the graph(s)
    int direct_runs() const { return direct_; }     // run() calls that ran the recorders directly
    double capture_ms() const { return capture_ms_; }   // host milliseconds in the captures with their updates or instantiations
    // ---- Task 14's review, folded into Task 15 ----
    // I-1: the halving fallback's trials the host drove after the record's readback (the stepper counts each through
    // count_host_trial): all of them, and those after a graph launch rather than a direct run. With while_in_graph a graph launch's
    // fallback runs in its WHILE node, so the second count stays 0 (test_stepper_device_newton (c)); without it, the host drives it
    // ((d), poisoned).
    void count_host_trial() {
        ++host_trials_;
        if (!last_direct_) ++host_trials_after_graph_;
    }
    int host_fallback_trials() const { return host_trials_; }
    int host_fallback_trials_after_graph() const { return host_trials_after_graph_; }
    // M-6: a capture or instantiation that throws (a refused capture, a growth inside a captured region) does not end the run: the
    // step runs directly (the same launches, so the same bits), the refusal is logged once at warn, and the stepper's Newton steps
    // run directly from then on (enabled false); the number of such refusals (0 or 1)
    int capture_refusals() const { return capture_refusals_; }
    bool debug_refuse_capture = false;   // test-only (M-6): the next capture throws as a refused one would

private:
    struct PendingWhile {
        cudaGraph_t body_graph;
        cudaGraphConditionalHandle handle;
        CondRecorder body;
    };
    void record(cudaStream_t s, cudaGraphExec_t& exec, const std::function<void()>& body);
    cudaGraphExec_t one_ = nullptr, before_ = nullptr, after_ = nullptr;
    std::vector<PendingWhile> pending_;
    std::uint64_t generation_ = ~0ull;
    bool captured_ = false, last_direct_ = false;
    int captures_ = 0, updates_ = 0, replays_ = 0, direct_ = 0;
    int host_trials_ = 0, host_trials_after_graph_ = 0, capture_refusals_ = 0;   // Task 14's review I-1, M-6
    double capture_ms_ = 0.0;
};

}  // namespace cs
