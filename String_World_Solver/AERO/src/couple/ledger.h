#pragma once
// The coupled step's ledger (S3 §4.7, P12; CM §10): one row per committed step. The columns are one table,
// AERO_LEDGER_COLUMNS below: the row's fields, the CSV header and the CSV values all come from it (duo's lockstep rule).
// cs::CsvWriter writes doubles, so the enumerations are numeric codes. SI units; ms are wall-clock milliseconds. A redone step's
// row (S3 §4.6) is its committed attempt's, with the redo count; only total_ms covers the discarded attempts too.
//
//   step, t, h, h_prev         the step's number (from 0, the shell's frame counter), its start time t^n, its size and the previous
//                              step's (at the first step its first attempt's h, which the air's own warm start is over)
//   redo, flagged              redos of the step (attempts at half the previous h after a failed wall check), 1 when the wall check
//                              failed and the step was committed anyway (without a snapshot, or after coupling.n_redo redos)
//   wall_move_cells            max over the interface set of |x^K_i - x^n_i|_inf / dx_band (CM §9.2; 0 without a band size)
//   n_walls, n_interface       the step's walls and interface vertices; n_components, n_pockets from the air's StepInfo
//   sweeps, capped             regular sweeps run; 1 when the step committed without passing the stop test (always with k_max 0)
//   r_p, r_d, dv               the residuals and scale of CM §5.2 at exit (k_max 0: r_p = max |N v^0 - nu^1|, r_d = 0)
//   J_norm                     sum_f |J_c,f|, the impulse exchanged (kg m/s)
//   mom_err, mom_err_rel       |N^T (J_felt - J_c)| with J_felt = J^K - beta (N v^K - nu^K) (J^0 when K = 0), and that over
//                              |N^T J_c| (0 when both are 0); the norm is over the interface vertices (kg m/s)
//   mom_err_bound              2 sum_f (beta_f + m_a,f)(eps_a + eps_r dv), m_a,f the added mass in force where the wall has an
//                              estimate (the probe's or carried) and 0 where not: what the stop test implies for a converged step,
//                              J_felt - J_c = (A - beta)(N v^K - nu^K) being r_p plus r_d (S3 §4.7 as amended; kg m/s)
//   mom_tan                    |sum_f J_c,f n_f - sum_f (J_c,f / tau_f) e_axis(f)| with |tau_f| clamped at tau_min (CM §10)
//   leak_sum_m3, leak_max_m3   the air's commit (CommitInfo)
//   beta_rule, m_a_trace       the rule's code (0 R0 ... 4 R4); sum_f m_a,f in force this step (the probe's at a probe step)
//   probe                      1 when the step ran the air's added-mass probe
//   poisson_iters_min/_mean/_max, poisson_resid_max   over the step's Robin solves (the residual over the commit's too)
//   commit_iters               the commit's solve
//   shell_solves, shell_outer_iters, shell_newton, shell_pcg_iters   the shell's solves of the step and their sums (the committed
//                              attempt's, as AeroSimulator::shell_stats() and stats.csv)
//   shell_ms, air_ms, robin_ms, commit_ms, total_ms   the shell's solves and commit; the air's begin_step, warm start and probe;
//                              its Robin solves; its commit; the whole step (with the air's snapshot, a redo's discarded attempts
//                              and the discards)
//   air_phase                  the air's flow-map phase of the step (AirModel::flowmap_phase)
//   increment_velocity_tol, rel_tol, K_min   the shell's inner tolerances in force (CM §10 asks the header to name them)
//   step_policy, cfl, sheet_cells   S7 section 9.4: the step policy's code (0 legacy, 1 cfl, 2 h0); the step's measured CFL number
//                              c_air h / dt_cfl, c_air = air.driver.cfl (section 5.4: max |u^{n+1}| h / dx_b, 0 in still air; every
//                              policy); c_s h max |v^n| / dx_band
//   n_sub, window              the sub-steps of a window (1) and the window H (= h): phase 3b's, not built
//   relax, anderson_accepted   the consensus's over-relaxation alpha (acceleration.relax; 1 under legacy) and the step's regular
//                              sweeps whose next iterate was Anderson's mixed one (acceleration.anderson; 0 when off): S7 section 7.4,
//                              phase 2 Task 2
//   robin_tol_max, poisson_warm   S7 7.3 (phase 2 Task 3, P-RB19): the largest relative tolerance of the step's Robin solves (sweep 0's
//                              from the host, each regular sweep's from its readback: the device rule's under acceleration.robin_tol
//                              "adaptive", else the fixed value; 1e-6 without a Robin solve, and under legacy), and the step's
//                              warm-started solves (its Robin solves and its commit under acceleration.robin_warm, else 0; the air's
//                              record's count)
//   factor_age                 the steps since the shell's factorization (-1: block-Jacobi; phase 2)
//   pcg_fused_solves, pcg_unfused_solves   the shell's PCG solves on the fused kernel, and those that fell off it (section 3.3)
//   mom_err_mr                 the window's momentum error (0: phase 3b)
//   graphs                     the graphs the step replayed: 1 the air's CG, 2 the labelling, 4 the shell's Newton step, 8 the
//                              adaptation's pass graph (S7 Task 10, Task 9's review M-5: the legacy profile runs 83a5db6's paths, the
//                              labelling's host loop included, so its rows read 0)
//   api_launches, api_graph_launches, api_syncs, api_allocs   aero_run --api-counts's CUPTI counts of the step (section 4.5); -1 off
//   growth_calls               S7 P1 (the plan's Task 16, the allocation gate): the allocation calls (cudaMalloc and cudaFree) of the
//                              shell's and the driver's noted high-water growths since the previous row (cs::growth_tally(),
//                              core/device_buffer.cuh), the coupled side's twin of the air ledger's growth_calls: after the first steps
//                              api_allocs is the sum of the two
#include "io/mesh_io.h"
#include <string>
#include <vector>

#define AERO_LEDGER_COLUMNS(X)          \
    X(int, step)                        \
    X(double, t)                        \
    X(double, h)                        \
    X(double, h_prev)                   \
    X(int, redo)                        \
    X(int, flagged)                     \
    X(double, wall_move_cells)          \
    X(int, n_walls)                     \
    X(int, n_interface)                 \
    X(int, n_components)                \
    X(int, n_pockets)                   \
    X(int, sweeps)                      \
    X(int, capped)                      \
    X(double, r_p)                      \
    X(double, r_d)                      \
    X(double, dv)                       \
    X(double, J_norm)                   \
    X(double, mom_err)                  \
    X(double, mom_err_rel)              \
    X(double, mom_err_bound)            \
    X(double, mom_tan)                  \
    X(double, leak_sum_m3)              \
    X(double, leak_max_m3)              \
    X(int, beta_rule)                   \
    X(double, m_a_trace)                \
    X(int, probe)                       \
    X(int, poisson_iters_min)           \
    X(double, poisson_iters_mean)       \
    X(int, poisson_iters_max)           \
    X(double, poisson_resid_max)        \
    X(int, commit_iters)                \
    X(int, shell_solves)                \
    X(int, shell_outer_iters)           \
    X(int, shell_newton)                \
    X(int, shell_pcg_iters)             \
    X(double, shell_ms)                 \
    X(double, air_ms)                   \
    X(double, robin_ms)                 \
    X(double, commit_ms)                \
    X(double, total_ms)                 \
    X(int, air_phase)                   \
    X(double, increment_velocity_tol)   \
    X(double, rel_tol)                  \
    X(int, K_min)                       \
    X(int, step_policy)                 \
    X(double, cfl)                      \
    X(double, sheet_cells)              \
    X(int, n_sub)                       \
    X(double, window)                   \
    X(double, relax)                    \
    X(int, anderson_accepted)           \
    X(double, robin_tol_max)            \
    X(int, poisson_warm)                \
    X(int, factor_age)                  \
    X(int, pcg_fused_solves)            \
    X(int, pcg_unfused_solves)          \
    X(double, mom_err_mr)               \
    X(int, graphs)                      \
    X(long long, api_launches)          \
    X(long long, api_graph_launches)    \
    X(long long, api_syncs)             \
    X(long long, api_allocs)            \
    X(long long, growth_calls)

namespace couple {

constexpr int kGraphAirCg = 1, kGraphLabelling = 2, kGraphNewton = 4, kGraphAdaptation = 8;   // the graphs column's bits (S7 section 9.4)

struct LedgerRow {
#define AERO_LEDGER_FIELD(type, name) type name = 0;
    AERO_LEDGER_COLUMNS(AERO_LEDGER_FIELD)
#undef AERO_LEDGER_FIELD
};

class Ledger {
public:
    static const std::vector<std::string>& columns();   // in the table's order
    static std::vector<double> values(const LedgerRow& row);
    // keeps the row, and writes it to the CSV when one is open; S7 D6, A14 (the plan's Task 17): buffered, written out by flush() (the
    // coupled runner's once a frame, at a stop, at exit and in its fatal handler) or when the ledger is destroyed
    void append(const LedgerRow& row);
    // opens the CSV (header, then the rows kept so far) and writes every later row to it; throws std::runtime_error
    void open(const std::string& csv_path);
    bool is_open() const { return csv_.is_open(); }
    void flush() { csv_.flush(); }
    const std::vector<LedgerRow>& rows() const { return rows_; }
    bool empty() const { return rows_.empty(); }
    const LedgerRow& back() const { return rows_.back(); }

private:
    std::vector<LedgerRow> rows_;
    cs::CsvWriter csv_;
};

}  // namespace couple
