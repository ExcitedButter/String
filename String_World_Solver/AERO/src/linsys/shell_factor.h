#pragma once
// src/linsys/shell_factor.h - S7 phase 2 Task 6 (spec 7.2): host only (C++20; <cuda_runtime_api.h> for the stream and event types; no
// contact_solver device header, no Cirrus header), double precision (the factor path needs CS_USE_DOUBLE, P2-RA15), compiled into cs_device.
// The factorization preconditioner's host side: the P pattern, the two orderings and the symbolic phase that chooses between them by
// fill, the static index maps of A_P's assembly, and ShellFactor, the worker thread that assembles A_P from a D2H snapshot of its
// ingredients, factorizes it with Eigen's SimplicialLLT and uploads L on a non-blocking stream of its own (P3), one job at a time
// (P2-RA5 to P2-RA11). Task 7: the swap gives the uploaded values to the device factor's two SpSV (FactorDevice::swap_in), the stepper
// drives it through RefactorRule (spec 7.2's refactor rule, deterministic: P2-RA7 to P2-RA9, P2-RA18).
// P3's no-stall property (the upload never waits for the Newton step's work on the PCG's stream, the step never waits for the upload
// but at the swap's cudaStreamWaitEvent) holds once each kernel involved is loaded: under CUDA's lazy module loading a kernel's first
// launch waits for the kernels running on any stream (Task 6's finding, test_shell_factor (d)). FactorDevice's constructor loads the
// gather and cuSPARSE's solve kernels; the stepper loads the factor PCG's kernels (Pcg::preload_factor_kernels) when it builds the
// factor, before any capture and before the first Newton step that uses them.
#include <cuda_runtime_api.h>
#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

namespace cs {

// The P pattern (spec 7.2: "the membrane's vertex pairs plus the hinges' opposite-vertex pairs"): CSR over the free vertices, both
// triangles and the diagonal, sorted, from the BSR pattern's pairs and every pair of a hinge's free vertices (16 a hinge; ids >= n_free
// skipped). A wall triangle's pairs are membrane pairs: a sample with a wall pair outside the pattern throws std::logic_error.
struct VertexPattern { int n = 0; std::vector<int> ptr, col; };
VertexPattern build_p_pattern(int n_free, const std::vector<int>& bsr_row_ptr, const std::vector<int>& bsr_col_idx,
                              const std::vector<int>& hinge_vertices /* 4 a hinge, global ids */);

// The orderings of the 3n scalar unknowns: perm[k] = the original scalar index at position k (vertex v gives 3v, 3v+1, 3v+2 where a
// vertex order is expanded).
std::vector<int> amd_ordering(const VertexPattern& p);   // Eigen's AMDOrdering<int> on the scalar pattern's selfadjoint view
// George-Liu (spec 7.2: "recursive bisection by BFS level sets"): per connected component of a part, a pseudo-peripheral start (BFS
// from the lowest id, then from the farthest vertex of lowest id, while the eccentricity grows, at most 5 rounds), its level structure,
// the separator the first level at which the cumulative count reaches half the part, the levels below and above ordered recursively
// before it; a part of <= leaf vertices ordered by id. Deterministic. `tree` (Task 9's input): per dissection node in postorder, its
// first ordered vertex, its vertex count and its parent (-1 at a root).
struct DissectionTree { std::vector<int> first, count, parent; };
std::vector<int> nested_dissection(const VertexPattern& p, int leaf = 16, DissectionTree* tree = nullptr);

enum class FactorOrdering { Amd = 0, NestedDissection = 1 };
struct SymbolicReport {                  // printed once at info (spec 7.2: "the symbolic phase prints both")
    long long nnz[2] = {0, 0};           // nnz(L) with its diagonal (Eigen's analyzePattern: m_matrix's outer index at n)
    double flops[2] = {0, 0};            // sum over columns of (its nonzero count)^2
    int height[2] = {0, 0};              // the elimination tree's height (m_parent): the level-scheduled solve's depth bound (Q2)
    double order_ms[2] = {0, 0}, analyze_ms[2] = {0, 0};
    // The controller's ruling of 2026-10-27 on Task 7's Step 1 (Q2; spec 7.2's "whichever ... with the smaller fill" amended): among the
    // orderings under the cap, those whose nnz is within 25 % of the smallest are eligible; among the eligible the shorter elimination
    // tree wins (the level-scheduled solve follows the height, and it is on the critical path; the worker and the upload are not), ties by
    // the smaller nnz, then AMD; neither under the cap: the smaller nnz (over_cap)
    FactorOrdering chosen = FactorOrdering::Amd;
    // Task 7: the ordering the factor is built on: `chosen`, or ShellFactor::Config::ordering's override (test_shell_factor (h): both
    // orderings timed; the CS_FACTOR_SWEEP0 option's second factor: the first's ordering)
    FactorOrdering used = FactorOrdering::Amd;
    long long cap = 8000000;             // spec 7.2's 8 M
    bool over_cap = false;               // nnz[used] > cap: no factor for the run (spec 7.2's fallback)
    double first_factor_ms = 0;          // the placeholder factorization at construction (the startup's wall time)
    // Task 9 (spec 7.2's (b2), P2-RA22): the device triangular solve in use, (b2) the supernodal one (ND forced: `used` ND whatever
    // `chosen`) or (b1) SpSV; under (b2) the layout's numbers (supernodal_text's)
    bool supernodal = false;
    int sn_nodes = 0, sn_levels = 0, sn_widest = 0, sn_max_cols = 0, sn_max_rows = 0;
    long long sn_panel_values = 0;
};
// "shell factor: symbolic: AMD nnz(L) 1,369,569 (3.4e+08 flops, height 1,353; 4.4 + 6.6 ms); ND nnz(L) ... ; chosen ND by height 999
// against 1,353 (fill 1.15x, within 25 %); cap 8,000,000" (or "chosen AMD by fill (ND's fill 1.30x, over 25 %)", "by fill (equal
// heights)", "(ND over the cap)") and, over the cap, "; over the cap: block-Jacobi for the run"; with an ordering override, "; used AMD
// (Config::ordering)" after the choice. Task 9: under (b2) and a choice of AMD "; used ND ((b2) forces ND, P2-RA22)"; then "; the
// triangular solve (b1) SpSV" or "; the triangular solve (b2) supernodal: N nodes, L levels (the widest W), the largest node C columns,
// the most rows R; panels P values (padding x.xxx)"
std::string symbolic_text(const SymbolicReport& r);
// The rule of SymbolicReport::chosen on a report's nnz, height and cap; why (optional): 0 by fill (the other's over 25 %), 1 by height,
// 2 neither under the cap, 3 the other over the cap, 4 by fill (equal heights)
FactorOrdering choose_ordering(const SymbolicReport& r, int* why);

// A_P's ingredients at the sampling Newton step (spec 7.2: A_P = M + h2 (K_el + K_bend,GN) + K_wall + D_contact): device pointers valid on
// `stream` at that Newton step.
struct FactorSources {
    const double* bsr_blocks = nullptr;  // 9 a slot, both triangles: M + h2 K_el (BsrMatrix::blocks)
    const double* extra_diag = nullptr;  // 9 a free vertex: contact + friction + bending + wall diagonal blocks (assemble_matrix's extra); null: none
    int n_hinges = 0;                    // BendingSpmvView's n, grad (12 a hinge), coeff and h2 (its idx is static: given at construction)
    const double* hinge_grad = nullptr;
    const double* hinge_coeff = nullptr;
    double h2 = 0;
    int n_wall = 0;                      // WallSpmvView's n (0 while the term is off), ids (3 a triangle), normal (3), K (6: K00 K01 K02 K11 K12 K22)
    const int* wall_ids = nullptr;
    const double* wall_normal = nullptr;
    const double* wall_K = nullptr;
};
struct FactorJob { long long step = -1; double h = 0; std::vector<int> held; };   // held: n_free, nonzero = held at the sample

class FactorDevice;   // factor_device.h
struct SupernodalLayout;   // supernodal_solve.cuh

class ShellFactor {
public:
    // ordering (Task 7): -1 the symbolic phase's choice by fill (the run's); 0 AMD, 1 ND: an override (test_shell_factor (h); the
    // CS_FACTOR_SWEEP0 option's second factor takes the first's ordering, "from the same symbolic analysis", P2-RA24)
    // trsv (Task 9, spec 7.2's (b2)): the device triangular solve, chosen at construction: -1 (the run's) the supernodal solve (b2)
    // unless the environment's CS_FACTOR_TRSV=spsv (read once: (b1) kept for comparisons) or an ordering override names AMD; 0 (b1)
    // cuSPARSE's SpSV; 1 (b2) (std::invalid_argument with an AMD override). (b2) forces ND (P2-RA22), its dissection tree making the
    // supernodal layout at the symbolic phase; a layout the device cannot run (its shared memory a block over the device's limit) falls
    // back to (b1) on ND, warned.
    struct Config { long long nnz_cap = 8000000; int max_wall_triangles = 0; int ordering = -1; int trsv = -1; };
    // On the calling thread, once a run: the P pattern; both orderings and both symbolic analyses; the choice and the cap; the static
    // index maps (every BSR entry, every hinge pair entry -> its CSC position in the permuted upper triangle, -1 for the dropped half;
    // every vertex pair of the pattern -> its 3x3 block's 9 positions, the walls' lookup); one placeholder factorization (A_P's pattern,
    // the diagonal 1 + the row's entry count, the off-diagonal entries -1e-3) for L's pattern, the transpose map and the first wall time;
    // every allocation of the run (the pinned snapshot sized for max_wall_triangles, the pinned staging of nnz doubles, the device
    // factor, the upload stream (cudaStreamNonBlocking) and its events); the worker thread. Over the cap: the report only (usable() false).
    ShellFactor(int n_free, const std::vector<int>& bsr_row_ptr, const std::vector<int>& bsr_col_idx,
                const std::vector<int>& hinge_vertices, Config cfg);
    ~ShellFactor();   // stop, notify, join (never throws); then synchronise the upload stream; then free
    ShellFactor(const ShellFactor&) = delete;
    ShellFactor& operator=(const ShellFactor&) = delete;
    bool usable() const;
    const SymbolicReport& report() const;
    // Main thread (P2-RA7): src's arrays copied D2H into the pinned snapshot on `stream` (cudaMemcpyAsync; the stream must not be
    // capturing), an event recorded after them, the job handed to the worker with its held mask copied. std::logic_error while a job is
    // in flight (P2-RA9).
    void sample(const FactorSources& src, cudaStream_t stream, FactorJob job);
    bool job_in_flight() const;          // sampled and not yet swapped
    long long job_step() const;          // the in-flight job's step (-1: none)
    // Main thread (P2-RA8): waits (host) for the in-flight job, the wait counted and timed when the worker was not done; on success
    // cudaStreamWaitEvent(stream, the job's ready event), the device factor's swap_in (Task 7), the retired event of the buffer left
    // recorded on `stream`, serial() + 1, true. A numerical failure: a warning naming the job's step, the previous factor kept, false. A
    // CUDA error or std::bad_alloc the worker stored: rethrown here as std::runtime_error("ShellFactor: the factorization sampled at
    // step S failed: <what>"); so is a failure of the worker's cudaSetDevice at its start (stored into its first job's result).
    bool swap(cudaStream_t stream);
    double job_h() const;                // the in-flight job's h (0: none)
    const std::vector<int>& job_held() const;   // the in-flight job's held mask (empty: none, or no held regions)
    bool has_factor() const;
    long long factor_step() const;       // the in-use factor's sampled step (-1: none)
    double factor_h() const;
    const std::vector<int>& factor_held() const;
    int serial() const;                  // 0 before the first swap
    const FactorDevice& device() const;
    const SupernodalLayout* supernodal_layout() const;   // Task 9: (b2)'s layout (null under (b1) or over the cap)
    struct Stats { long long jobs = 0, failures = 0, waits = 0; double wait_ms = 0, worker_ms_sum = 0, worker_ms_max = 0,
                   assemble_ms_sum = 0, factorize_ms_sum = 0, upload_ms_sum = 0;
                   std::vector<double> factorize_ms_each; };   // Task 7: each swapped or failed job's factorize ms, in swap order
    Stats stats() const;
    // test-only (test_shell_factor)
    void debug_assembled(std::vector<std::tuple<int, int, double>>& upper) const;   // the last job's A_P, (i <= j) original indices
    void debug_host_solve(const std::vector<double>& r, std::vector<double>& z) const;   // z = A_P^-1 r by the last factor, original order
    void debug_fail_next(int kind);      // the next job: 1 a NaN on A_P's first diagonal entry (numerical), 2 throws std::bad_alloc
    void debug_hold_worker(bool hold);   // the worker waits before factorizing until released (the destructor's case)
    void debug_pad_upload(std::size_t bytes);   // a D2D copy of that many bytes queued before each upload (the ordering case)
    cudaStream_t debug_upload_stream() const;   // the upload stream (the non-blocking case)
    // test-only, beyond the contract's list (test_shell_factor (e)): the in-use factor's value buffer (-1: none), and the last
    // factor's values as the worker uploaded them (Eigen's column-major L = U in CSR, nnz doubles)
    int debug_factor_buffer() const;
    void debug_factor_values(std::vector<double>& u) const;
    // test-only (Task 7, folds-t7.md F2/R1, R5): a timed spin of `ms` milliseconds (bounded by %globaltimer, well under the TDR) queued
    // on the upload stream before each upload (0: none); whether the worker thread was started (false over the cap)
    void debug_spin_upload(double ms);
    bool debug_worker_started() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ---------------------------------------------------------------------------------------------------------------------------------
// S7 phase 2 Task 7: spec 7.2's refactor rule, deterministic (P2-RA7, P2-RA8, P2-RA9, P2-RA18); host only, unit-tested
// (test_shell_factor_pcg (h)). The stepper asks it at each solve's start for the solve's plan, tells it when a sample was taken and a
// swap made, and gives it every Newton step's PCG iterations. Requests (rule (1): the first step, a held-mask change; rule (2): the
// iterations; rule (3): the age) are counted when made (triggers), even while another is pending; one request is pending at a time (the
// first made), served by the next sample, which waits for no job in flight (P2-RA9: a request made while a job is in flight is served
// at the first eligible solve after the swap) and for a solve with the wall term on, or the next step's first solve when the request's
// step had none (P2-RA7). A held change is one request until a sample takes the new mask; the age request once per factor.
class RefactorRule {
public:
    struct Config { int lag = 3; int max_age = 200; int window = 10; double t_min = 10, t_factor = 3; double h_rel = 1e-6; };
    enum Reason { None = 0, First = 1, HeldChanged = 2, Iterations = 3, Age = 4 };
    explicit RefactorRule(Config c = {});
    struct Plan {
        bool swap = false;            // swap the in-flight job in before this solve (a step's first solve, step >= job step + lag)
        bool use_factor = false;      // this solve's Newton steps on the factor (one in use and |h / h_f - 1| <= h_rel)
        bool sample = false;          // sample at this solve's first Newton step (a request pending, no job in flight, the wall term on
                                      //   or the request a step old)
        Reason reason = None;         // the pending request's
    };
    // at each solve's start; step = the stepper's committed-step counter (its frame). With swap, the factor in use for use_factor is the
    // job's (its h the h given at the solve that sampled it)
    // first_solve_of_step in the swap's condition (Task 7's review M4, folded into Task 9: why it stays): with lag >= 1 (the stepper's
    // kFactorLagSteps 3) it never decides, because a job is sampled in an earlier step's solve and step >= job_step + lag is the same
    // at every solve of a step, so the first solve of the step where it holds swaps; it keeps the swap at a step's first solve (P2-RA8)
    // for every lag the Config admits: with lag 0 a job sampled at a step's solve would otherwise swap at that step's next solve (with
    // it, at the next step's first solve)
    Plan begin_solve(long long step, bool first_solve_of_step, bool wall_on, double h, bool held_changed,
                     bool job_in_flight, long long job_step, bool has_factor, long long factor_step, double factor_h);
    void sampled(long long step);     // the sample was taken (the request served)
    void swapped(long long step);     // a successful swap: rule (2)'s window restarts
    void newton_step(int pcg_iters, bool on_factor);   // rule (2): T = max(t_min, t_factor x the median of the first `window` Newton
                                      //   steps on this factor); two consecutive above T request Iterations
    long long triggers(Reason r) const;   // the requests made, by reason (counted when made, even while a request is pending)
    // a request made outside the rules (the stepper's test-only debug_factor_request), counted under `r`
    void request(Reason r, long long step);
    Reason pending() const { return pending_; }
    double threshold() const { return t_valid_ ? t_ : -1.0; }   // rule (2)'s T (-1 while the window fills)
    const Config& config() const { return c_; }

private:
    Config c_;
    bool started_ = false;
    Reason pending_ = None;
    long long request_step_ = -1;
    bool held_open_ = false;          // a HeldChanged request made and not yet served by a sample
    bool age_open_ = false;           // the Age request of the factor in use made
    long long last_step_ = -1;        // the step of the last begin_solve (a sample with the request a step old)
    double plan_h_ = 0, job_h_ = 0;   // the h of the solve whose plan sampled; the job's h
    std::vector<int> window_;         // the first `window` Newton steps' iterations on the current factor
    double t_ = 0;
    bool t_valid_ = false;
    int above_ = 0;                   // consecutive Newton steps above T
    std::array<long long, 5> triggers_{};
};

}  // namespace cs
