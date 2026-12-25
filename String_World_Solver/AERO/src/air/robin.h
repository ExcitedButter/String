// The Robin solve, the commit and their readouts (doc/aero-s2-spec.md sections 4.3, 4.4; CM sections 5.1, 5.5, 5.6, 7):
// the datum write into the walls' slots and face velocities, the readouts J and Q and the components' means of x, the
// recentring flags, the commit's pocket correction G c = Q and its level shift, the copy of the committed x into channel 4
// and the warm start sampled on the previous grid; the added-mass probe's pieces (S2 section 4.8, CM section 7.6: the wall-only
// right-hand side, the pockets' mask, the solve with the walls closed) and the ledger's mom_tan (S2 section 4.10, CM section 10);
// the flow-map gauge (CM section 7.7, S2 section 4.3 v0.4, P16): the previous commit's x traced back to the walls' cells, on the side
// that the walls' own previous positions give (v0.5, Task 17), the kinetic energy there, and the per-cell pressure impulse P of a commit.
// air::AirSolver (air_solver.h) runs them around FluidEuler's project parts (projectDivergence, projectSolve, projectGradient). A device header of air, for air's .cu files (air_solver.cu,
// air_test_hooks.cu); a test_air_* test does not include it (src/air/README.md, Tests).
//
// Signs (S2 section 4.3). x is Cirrus's unknown (channel 0), x = -q / rho (CM section 7.4). A wall's owner c+ is the cell whose
// lower face it is (the gradient's p1, the side table's slot), c- its lower neighbour along the axis; x+ and x- are x in them.
// J_f = rho tau_f A_f (x+ - x-), CM section 3.4's tau_f A_f (q(c-) - q(c+)): a plate with n = +e_z moving up has the higher
// pressure above, x+ < x-, J_f < 0. For a component P, s_{P,f} = +1 when P holds c- only (f is on its upper side), -1 when it
// holds c+ only, 0 when it holds both or neither (CM section 3.6).
//
// The gauge (CM section 7.7). Cirrus's projection removes the flow map's gauge, accumulated since the cycle's reinitialisation
// (flow-map phase 0, every flowmap_stride steps), not the step's pressure impulse: x_n = -q_x / rho with q_x = h (p - rho |u|^2 / 2)
// summed along the fluid paths over the cycle. Per wall, the readout J_x,f = rho tau_f A_f (x+ - x-) is the gauge's jump; the
// step's pressure impulse is J_f = rho tau_f A_f ([x_n - x_(n-1)(psi)] - h [|u*|^2 / 2]) (jumps c+ - c-), i.e. J = J_x - J_prev,mat - K
// with J_prev,mat,f = rho tau A (xp+ - xp-), xp = the previous commit's x (channel 4 of the previous grid) at the one-step back-traced
// cell centre psi(c) (a semi-Lagrangian trace with u^n; 0 at phase 0), and K_f = h rho tau A (k+ - k-), k = |u*|^2 / 2 at the cell
// from u*'s faces. Per cell P = (x_n - xp) - h k, the step's pressure impulse in x's units (p = -rho P / h), is stored at the commit.
//
// Determinism. No float atomics: the readouts are per wall; the components' sums (the means, the solids' flux) are the fixed
// order sums of components.h; Q and the commit's system are summed on the host in double in the walls' order; the trace's two counts,
// the walls without a predecessor (trace_no_predecessor) and the cells whose two walls share their predecessor (trace_shared_face),
// are integer atomics.
#pragma once
#include "GMGSolver.h"     // SolveResult; HADeviceGrid<Tile>, Tile through PoissonGrid.h
#include "PoissonGrid.h"   // HADeviceGrid<Tile>, Tile
#include "air_step_record.h"   // air::StepRecord: the step's device record, whose words the kernels' checks write (S7 A2)
#include "air_types.h"     // air::Wall
#include "components.h"    // ComponentIndex, ComponentTable
#include "wall_block.cuh"  // WallBlock
#include "walls.h"         // PinnedBuffer (S7 Task 10: the device path's pinned staging), SheetWalls
#include <cstdint>
#include <thrust/device_vector.h>
#include <vector>

// The material identity of the previous grid's walls (S2 section 4.3 v0.5, Task 17), on the device: the previous grid's side table (the
// array of blocks that its own PoissonTile::mWallBlock index: air::AirSolver keeps two arrays and swaps them at each begin_step with a
// sheet, so that the build writes the other one; nullptr when it holds none), the newest grid's (AirSolver::wall_blocks(): the current
// walls' triangles and crossing points), and the sheet's positions at x^n (SheetWalls::x, a float3 per vertex), its n_triangles triangles
// (SheetWalls::tris) and their unit normals at x^n (SheetWalls::normals). A wall is its slot's material point x_t(b) = sum_k b_k x[t_k]
// at x^n; a current wall's plane is its triangle's at x^n
struct MaterialWalls {
    const WallBlock* last_blocks = nullptr;
    const WallBlock* current_blocks = nullptr;
    const float3* x = nullptr;
    const int3* tris = nullptr;
    const float3* normals = nullptr;
    int n_triangles = 0;
};

// the step's walls on the device and the state that the Robin solves and the commit of a step share; air::AirSolver keeps one
struct RobinState {
    air::StepRecord* record = nullptr;          // the step's device record (AirSolver's): the kernels' error words (S7 A2), reset at
                                                // begin_step and read at the step's end, where the first error is thrown
    int wall_level = -1;                        // fine_level: a wall's tile is grid.dTileArrays[wall_level][tile]
    thrust::device_vector<int3> walls;          // per wall of the host list, in its order: (tile, cell, axis) of its owner c+
    thrust::device_vector<uint8_t> tri_solid;   // per triangle of the sheet: 1 when its three vertices are known (solid faces)
    std::vector<double> solid_flux;             // per component: the outward flux through its solid faces (m^3/s), at the labelling
    std::vector<double> solid_abs_flux;         // per component: the sum of |A_f u_f| over the same faces (m^3/s), at the labelling
    bool level_saved = false;                   // a Robin solve of this step saved the components' means of x (saved_mean)
    std::vector<double> saved_mean;             // per component: the mean of x of the last Robin solve, the pockets' level (CM 5.5)
    bool committed_xc = false;                  // the newest grid's channel 4 holds its committed x (a commit with a sheet)
    bool last_has_xc = false;                   // the grid before it holds the previous step's committed x in channel 4
    // S7 phase 2 Task 3 (spec 7.3 (i), P-RB6): channel 0 holds the step's last Robin solve's x (a Robin solve sets it; begin_step, both
    // commits, the probe and a dropped step clear it: channel 0 is then another solve's x or scratch); the step size of the newest grid's
    // commit (0 before it: begin_step moves it into last_commit_h, the step that wrote last's channel 4); x_save_d, the reference solve's
    // copy of channel 0's leaf tiles (512 per tile); ref_error_d, the reference solve's error words (not the step record's)
    bool x_is_robin = false;
    double committed_h = 0, last_commit_h = 0;
    thrust::device_vector<float> x_save_d;
    thrust::device_vector<int> ref_error_d;
    bool committed_pc = false;                  // the newest grid's channel 5 holds its commit's pressure impulse P (a commit with a sheet)
    bool last_has_pc = false;                   // the grid before it holds the previous step's P in channel 5
    std::vector<double> last_J_c;               // the last commit's J_c per wall of its step: the step's pressure impulse
    std::vector<double> last_J_x;               // the last commit's gauge readout J_x per wall (J_c = J_x - J_prev_mat - K)
    // S7 phase 2 Task 10: false after a device commit, whose J_c and J_x stay in J_c_d and commit_J_x_d (below) until AirSolver::last_commit_J
    // (or the snapshot, or the test hook LastGauge) downloads them into last_J_c and last_J_x; a host commit and a restore set it
    bool last_J_host_valid = true;
    int last_J_walls = 0;   // the device commit's walls (the count last_commit_J downloads; its step's, whatever begin_step came after)
    // the step's flow-map gauge (CM section 7.7), set by begin_step: the phase (FluidEuler's time_step_counter % flowmap_stride),
    // the step's size, and per wall of the step J_prev,mat,f and K_f (kg m/s) and their sum in x's units, gauge_jump_f = [xp] + h [k]
    // (J_prev,mat + K = rho tau A gauge_jump); J_prev,mat is 0 at phase 0 and without a previous commit
    int phase = 0;
    double step_h = 0;
    std::vector<double> J_prev_mat, K, gauge_jump;
    int trace_no_predecessor = 0;   // the step's walls without a predecessor in the trace (GaugeWallSides; 0 when the step traces nothing)
    int trace_shared_face = 0;      // the step's cells whose two walls along an axis share their predecessor (GaugeWallSides; 0 likewise)
    bool trace_nodes = false;   // the step computed the node values of last's x (GaugeTraceNodes): once per step, for both gauge passes
    double gauge_wall_ms = 0, gauge_cell_ms = 0;   // the last per-wall gauge pass (begin_step) and per-cell pass (commit), ms
    std::vector<double> prescribed_nv;          // AirSolver::begin_prescribed's (N v)_f per wall of the step (m/s)
    // scratch, kept to reuse its memory
    thrust::device_vector<float> values, gammas;
    thrust::device_vector<float2> sides, probe_values;
    thrust::device_vector<float4> gauge_sides;
    thrust::device_vector<double> shift;
    thrust::device_vector<int> count;
    // (S7 A3: the locked-tiles count's cub temporary storage, locked_temp here since Task 5, is the air's arena's slot 2, walls.h)
    // S7 A11, A13 (the plan's Task 10): the device path's arrays per wall of the step, in the walls' order (sized at UploadWalls,
    // never shrunk: SizeDeviceArrays). The step's gauge terms J_prev,mat and K (uploaded by AirSolver's WallGauge from its host
    // loop); a host call's sigma~ and beta (sigma_in_d, beta_in_d); a Robin solve's sigma_air, u_f, gamma_f, J_x, J and nu; the warm
    // start's J0; the probe's nu^(d) and (C^T q^(d)) per direction (3 n each: direction d's at d n), its terms e = -nu^(d) (C^T q^(d))
    // (3 n), their running sum per wall (term_d) and m_a; the wall-only right-hand side's pairs (values_d) and the walls' (x-, x+)
    // (sides_d, the device path's; `sides` above stays ReadWallSides')
    thrust::device_vector<double> J_prev_mat_d, K_d, sigma_in_d, beta_in_d, sigma_air_d, J_x_d, J_d, nu_d, J0_d, m_a_d, term_d, e_d, probe_nu_d,
        probe_ctq_d;
    thrust::device_vector<float> u_d, gamma_d;
    thrust::device_vector<float2> values_d, sides_d;
    // S7 phase 2 Task 10 (the device commit, a step without a pocket): the step's gauge_jump (uploaded with J_prev,mat and K), the commit's
    // w_c (a copy of the caller's d_w_c: components() reads it on demand for Q), its J_x (an array of its own: the next step's Robin
    // solves rewrite J_x_d, while last_commit_J's J_x is the last commit's until the next one), J_c and D = [x] - gauge_jump per wall;
    // MomTan's per-wall terms (3 n: component a's at a n), CommitSumsKernel's addends
    thrust::device_vector<double> gauge_jump_d, w_c_d, commit_J_x_d, J_c_d, jumps_d, commit_mom_d;
    // the device path's pinned staging, each written before its copy and not rewritten before a synchronisation of the air's stream:
    // the gauge terms' upload (gauge_stage, 3 n doubles: J_prev,mat, K and gauge_jump), a host call's inputs (input_stage, 2 n) and outputs
    // (output_stage), and the packed readbacks' small words (words_stage)
    PinnedBuffer gauge_stage, input_stage, output_stage, words_stage;
    // the recentring of a solve without gammas (SetRecentreFlags with nullptr: every component a group of its own, every pocket
    // flagged) is set on the index since its labelling, and unchanged: the next such call is skipped (its four uploads, S7 Task 10)
    bool identity_flags = false;
    // the last Robin solve of the step left the components' Q and mean_x to components() (a step without a pocket, A11: computed on
    // demand from sigma_air_d and channel 0)
    bool q_pending = false;
    // S7 phase 2 Task 10: whose Q and mean_x q_pending leaves to components(): 0 the last Robin solve's (sigma_air_d, channel 0), 1 the
    // device commit's (w_c_d, and channel 4: the committed x, the same floats as channel 0 before AdvanceCommitEnd overwrote it)
    int q_source = 0;
    // the last probe's walls (its nu^(d), (C^T q^(d)) and m_a stay in probe_nu_d, probe_ctq_d and m_a_d, which the test hook LastProbe
    // downloads; S7 Task 10: were host vectors filled at every probe); 0 before the first probe
    int probe_walls = 0;
};

// S7 A11, A13 (the plan's Task 10): the device path's per-wall arrays at n walls at least (RobinState above; UploadWalls calls it)
void SizeDeviceArrays(RobinState& state, int n);
// the step's gauge terms J_prev,mat, K and (S7 phase 2 Task 10) gauge_jump (state's host vectors, n per wall) to J_prev_mat_d, K_d and
// gauge_jump_d: three cudaMemcpyAsync from the pinned gauge_stage on the air's stream, no synchronisation
void UploadGaugeTerms(RobinState& state);

// S7 phase 2 Task 10 (the hand-off's addition, P-RB14, P-RB15): the commit of a step without a pocket on the device, each expression as
// commit(w_c, J_c)'s host statements write it (air_solver.cu's commit_body, WriteDatum's kCommit line, ReadJ's loop, MomTan's loop),
// operand for operand, a product before an addition by __dmul_rn / __dadd_rn (nvcc contracts nothing then). d_walls: the step's walls
// (SheetWalls::d_walls), n of them.
// CommitDatumAsync: d_w_c (device, one per wall) copied into w_c_d (device to device, on the air's stream: components() reads it on
// demand), the first wall whose w_c is not finite into the record's error[kErrCommitInput] (its value into commit_bad; thrown at the
// step's end with commit's message), u_f = float(w_c,f) - 0.f and gamma_f = 0 into u_d, gamma_d (WriteDatum's kCommit line with the
// pocket correction's zero), and WriteDatum's kernel with them (a wall without its bit or block into error[kErrDatumWall])
void CommitDatumAsync(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, int n, const double* d_w_c, int u_channel);
// CommitReadoutAsync, after the gradient: the walls' sides of channel (x) into sides_d (WallSidesKernel, its error word
// kErrSidesNotLeaf), J_x = rho tau A (x+ - x-) into commit_J_x_d, J_c = (J_x - J_prev,mat) - K into J_c_d, D = (x+ - x-) - gauge_jump
// into jumps_d, and MomTan's per-wall terms (rho A_f D_f) (tau_f n_f,a - [a == axis_f]) into commit_mom_d (normals: the sheet's float
// normals, n_tri of them; a wall whose triangle is not one of them into error[kErrCommitTriangle])
void CommitReadoutAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, double rho, int channel, const float3* normals,
                        int n_tri);
// CommitSumsAsync: CommitSumsKernel<<<1, 4>>>, four single-thread sums in the walls' order from 0.0 into the record: commit_J_norm =
// sum |J_c,f| and commit_mom[a] = the sum of commit_mom_d's component a (MomTan's m[a]), and commit_on_device = 1
void CommitSumsAsync(RobinState& state, int n);

// S7 A11 (the plan's Task 10): the Robin solve's statements on the device, each expression as the host loops of 83a5db6 write it
// (air_solver.cu's robin_solve, WriteDatum's and ReadJ's loops), operand for operand: no product there is followed by an addition, so
// nvcc contracts nothing. d_walls: the step's walls (SheetWalls::d_walls), n of them; d_sigma, d_beta: device, one per wall.
// RobinDatumAsync: the record's last_robin reset (its nu word to kNoStepError), the input check (the first wall whose beta is not above 0
// or whose sigma~ is not finite into error[kErrRobinInput]), sigma_air = sigma~ - (J_prev,mat + K) / beta, u_f = float(tau sigma_air),
// gamma_f = float(rho A tau^2 sqrt(A) / beta) into sigma_air_d, u_d, gamma_d, and WriteDatum's kernel with them (a wall without its bit
// or block into error[kErrDatumWall]). RobinReadoutAsync, after the solve and the recentring: the walls' sides of channel into sides_d
// (WallSidesKernel), J_x = rho tau A (x+ - x-), J = J_x - J_prev,mat - K, nu = sigma~ + J / beta into J_x_d, J_d, nu_d, the nu check against
// sigma_air + J_x / beta (the first failing wall into last_robin.nu_bad_wall, and into error[kErrNuCheck] when defer_nu), and one thread
// writing the failing walls' values for the two messages (robin_bad, nu_bad when defer_nu, last_robin.nu_bad). defer_nu (S7 phase 1's
// final review, fix round B): the device call's failure is the step's, thrown at its end; the host call (false) throws its own at once
// from the sweep words and leaves the step's word and values as they were, so that an earlier device call's failure stays pending (the
// host call cleared the word after its throw before, which erased such a failure)
void RobinDatumAsync(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, const air::Wall* d_walls, int n, const double* d_sigma,
                     const double* d_beta, double rho, int u_channel);
void RobinReadoutAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, const double* d_sigma, const double* d_beta,
                       double rho, int channel, bool defer_nu);
// a solve's SolveInfo into slot (and into copy when given), on the device: from the CG graph's record (rec, CgResult's three cases with
// the tolerance the solve's start read, rec->rel; device sqrt and division are correctly rounded: the host's bits), or, rec nullptr, the
// synchronous solve's result (host values, as kernel arguments). One single-thread launch, no synchronisation; on stream (S7 phase 2
// Task 5b: the probe's own stream under acceleration.probe_stream, the air's per-thread stream otherwise). S7 phase 2 Task 3 (P-RB2,
// P-RB5): the stop case (r.it > 0 || r.warm) && r.rr_stop < r.thr (a warm start below the threshold: 0 iterations, converged); the solve's
// tolerance into *tol_out when given (the record's rec->rel; the synchronous solve's rel, or *rel_d when given: the loop downloaded that
// value), and *warm_count += warm when warm_count is given (the step's warm-started solves, the ledger's poisson_warm)
__global__ void CgSlotKernel(const CgRecord* rec, air::SolveSlot* slot, air::SolveSlot* copy, double* tol_out, int warm, int* warm_count);
void WriteSolveSlot(const CgRecord* rec, const SolveResult& host, double rel, air::SolveSlot* slot, air::SolveSlot* copy = nullptr,
                    cudaStream_t stream = cudaStreamPerThread, double* tol_out = nullptr, const double* rel_d = nullptr, int warm = 0,
                    int* warm_count = nullptr);
// S7 phase 2 Task 3: *warm_count += 1 by one thread on the air's stream (the host commit's warm start: its solve has no slot)
void CountWarmSolve(int* warm_count);

// S7 phase 2 Task 3 (spec 7.3 (i), P-RB6): sweep 0's x0. A block per tile of grid's LEAF tiles; when last holds a LEAF tile at the same
// level and tile coordinates, x := s * its xc_channel cell for cell (float(double(v) * s), exact for a power of two; INTERIOR cells of
// grid, 0 elsewhere), else per cell s * SampleLeaf(last, level, the cell, xc_channel) (0 when last's leaf there is finer, or the cell is
// not INTERIOR); s = 0 or last nullptr writes zeros. Channel x_channel of grid, on the air's stream
void WarmSampleStartAsync(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>* last, double s, int xc_channel, int x_channel);
// sweep 0's x0 scale (P-RB6): at flowmap_stride 1 (every step a phase 0, its committed x one step's impulse) step_h / last_commit_h when
// the grid before the newest holds a committed x (last_has_xc) of a known step size, else 0; at a stride above 1, 0 at phase 0 (the gauge
// restarts) or without a committed x on last, else 1 (the cycle's cumulative gauge, taken as it is)
double WarmSampleScale(const RobinState& state, int flowmap_stride);
// S7 phase 2 Task 3 (the reference solve, AirSolver::robin_reference_device): channel 0's leaf tiles into state.x_save_d (grown as the
// air's arrays are, noted) and back, on the air's stream
void SaveLeafX(HADeviceGrid<Tile>& grid, RobinState& state, int channel);
void RestoreLeafX(HADeviceGrid<Tile>& grid, RobinState& state, int channel);
// the reference solve's datum and readout: RobinDatumAsync's kernels without its record words (no reset of the sweep words, no input
// check; the datum write's error word state.ref_error_d's), and RobinReadoutAsync's sides (error word state.ref_error_d's) and its nu,
// nu_f = sigma~_f + J_f / beta_f with J = J_x - J_prev,mat - K, RobinReadoutKernel's expressions, into nu_out: the bits of a Robin solve's
// nu on the same x
void RobinReferenceDatumAsync(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, const air::Wall* d_walls, int n, const double* d_sigma,
                              const double* d_beta, double rho, int u_channel);
void RobinReferenceNuAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, const double* d_sigma, const double* d_beta,
                           double rho, int channel, double* nu_out);
// one thread: *out := the CG graph's record's iterations (rec given) or iters
void WriteIterationsAsync(const CgRecord* rec, int iters, int* out);

// S7 A11 (the plan's Task 10): the warm start on the device: WarmStartKernel's sides on last into sides_d, then J0_f = rho tau A (P+ - P-)
// into d_J0 (n per wall), as WarmStartJ's host loop writes it
void WarmStartJAsync(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>& last, RobinState& state, const air::Wall* d_walls, int n, double rho, int channel,
                     double* d_J0);

// S7 A13 (the plan's Task 10): the probe on the device, direction d = 0, 1, 2. ProbeRhsAsync: nu^(d)_f = n_t's component d (the
// triangle's float normal, normals) into probe_nu_d[d n + f] and the wall-only right-hand side's pairs into values_d, (A tau nu, -(A tau
// nu)) as floats, 0 on a side whose component (d_wall_comp: c-, c+) is a pocket (not below n_open), then WallOnlyRhs's kernels from
// values_d. ProbeTermAsync, after the solve: the sides of channel into sides_d, (C^T q^(d))_f = rho tau A (x+ - x-) into probe_ctq_d, e
// = -nu^(d) (C^T q^(d)) into e_d, term_f += e (from 0.0 at d = 0) and at d = 2 m_a,f = max(0, term_f) into m_a_d (__dmul_rn/__dadd_rn:
// the host rounds the product before the addition). ProbeSumsAsync: four single-thread sums in the walls' order from 0.0, M[0..2] and
// sum m_a, into the record's probe_M and probe_m_a_sum. S7 phase 2 Task 5b: each launches on stream (the air's per-thread stream by
// default; the probe's own non-blocking stream under acceleration.probe_stream, AirSolver::probe_device's fences around them)
void ProbeRhsAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, int d, const float3* normals, const int2* d_wall_comp,
                   int n_open, int b_channel, cudaStream_t stream = cudaStreamPerThread);
void ProbeTermAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, int d, double rho, int channel,
                    cudaStream_t stream = cudaStreamPerThread);
void ProbeSumsAsync(RobinState& state, int n, cudaStream_t stream = cudaStreamPerThread);
// the probe's solve as SolveWallsClosed, without the host's readback when the CG graph can run (the solver's graph path, not under the
// CG graph's crosscheck): its result stays in solver.record_device(), and the call returns true; otherwise the synchronous solve, its
// result into *result, false. S7 phase 2 Task 5b: the graph launched on stream; a stream other than the per-thread one needs the grid's
// neighbour tiles current (EnsureNeighborTiles on the per-thread stream before the caller's fence): std::logic_error otherwise, and for
// a stream other than the per-thread one when the CG graph cannot run (the synchronous solve is the per-thread stream's). S7 phase 2
// Task 4 (P-RB10): at the multigrid settings given, as SolveWallsClosed
bool SolveWallsClosedAsync(GMGSolver& solver, HADeviceGrid<Tile>& grid, SolveResult* result, double tol, int level_iters, int cycle,
                           int coarsest_iters, cudaStream_t stream);
// S7 A4's once-per-generation neighbour pointers (CalculateNeighborTiles on the per-thread stream when the grid's generation moved since
// they were last computed), as SolveWallsClosed runs them first; S7 phase 2 Task 5b: AirSolver::probe_device calls it before the fence
// into the probe's own stream, whose solves read the pointers
void EnsureNeighborTiles(HADeviceGrid<Tile>& grid);

// the step's walls to the device (RobinState::walls, wall_level), and the triangles' solid flags from the sheet's topology
// and known flags (nullptr: no sheet, no flags)
void UploadWalls(RobinState& state, int wall_level, const std::vector<air::Wall>& walls, const SheetWalls* sheet);

// S2 section 3.2 step 7, at the end of begin_step: every wall-bit face of the grid's leaf tiles at wall_level gets its slot's
// datum as its face velocity in channel u_channel + axis: the walls the build's tau_f (n_f . v) (u*, until a Robin solve or the
// commit writes theirs), the solid faces their u_S, which no later write changes (the solids keep their velocity)
void WriteBuildDatum(HADeviceGrid<Tile>& grid, int wall_level, const WallBlock* blocks, int u_channel);

// The datum write of S2 section 4.3, per wall of the list (values in double, written as floats into the slot's datum and
// gamma and into the owner's face velocity u_f in channel u_channel + axis):
//   kRobin   values = sigma~: u_f = tau_f sigma~_f, gamma_f = rho kappa_f delta_f / A_f = rho A_f tau_f^2 delta_f / beta_f
//            (kappa_f = A_f^2 tau_f^2 / beta_f, CM section 7.1; delta_f = dx_b, the walls lying between two cells of
//            fine_level); beta_f = +infinity gives gamma 0, a closed wall
//   kCommit  values = w_c, correction = the pocket correction per wall (PocketCorrection::dc, nullptr: none):
//            u_f = float(w_c,f) - float(correction_f), gamma_f = 0 (closed, the beta -> infinity limit, CM section 5.5).
//            The two are rounded to float before the subtraction: a correction that cancels w_c to double precision (a
//            pocket sealed by a sheet in uniform motion) leaves 0, not the double rounding (1e-17 m/s) as a datum, whose
//            divergence the float solve cannot resolve (its dot products of floats underflow)
// The solid faces are not in the list and keep their velocity. Returns the gammas as written (float), which the recentring
// criterion reads. A wall whose face has no wall bit or whose tile has no block (the list and the grid disagree) goes into the step
// record's word kErrDatumWall (S7 A2: the smallest such wall; no launch is checked synchronously any more), which the step's end
// reads and throws as std::logic_error with the message the synchronous check gave (air_solver.cu, ThrowStepError)
enum class DatumMode { kRobin, kCommit };
std::vector<float> WriteDatum(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, const std::vector<air::Wall>& walls, DatumMode mode,
                              const double* values, const double* beta, const double* correction, double rho, int u_channel);

// x- and x+ (channel, floats) at every wall's two cells, in the walls' order. A wall whose c- is not a leaf cell of wall_level goes
// into the step record's word kErrSidesNotLeaf (thrown at the step's end, as WriteDatum's)
void ReadWallSides(HADeviceGrid<Tile>& grid, RobinState& state, int channel, std::vector<float2>& sides);
// J_f = rho tau_f A_f (x+ - x-) in double, x from channel (Tile::x_channel after a solve); sides_out (may be nullptr) gets the
// walls' (x-, x+) as ReadWallSides reads them
std::vector<double> ReadJ(HADeviceGrid<Tile>& grid, RobinState& state, const std::vector<air::Wall>& walls, double rho, int channel,
                          std::vector<float2>* sides_out = nullptr);

// The ledger's mom_tan (S2 section 4.10, CM section 10): |sum_f J_f n_f - sum_f A_f (q(c-) - q(c+)) e_f| with J_f = rho tau_f A_f D_f and
// A_f (q(c-) - q(c+)) = rho A_f D_f, i.e. |sum_f rho A_f D_f (tau_f n_f - e_f)|, in double in the walls' order: the sheet's impulse
// minus what the air lost, the tangential staircase mismatch (CM section 3.3); jumps are the walls' D_f, the step's jump of the
// pressure impulse in x's units (the commit's [x] - gauge_jump, CM section 7.7), n_f the normal of the wall's triangle at x^n as the
// build took it (the sheet's float normals)
double MomTan(const SheetWalls& sheet, const std::vector<air::Wall>& walls, const std::vector<double>& jumps, double rho);
// S7 phase 2 Task 10: MomTan's three sums m[3] before its norm (MomTan is the norm of them: the same loop, the device commit's crosscheck
// reads the sums); the same checks and throws
void MomTanSums(const SheetWalls& sheet, const std::vector<air::Wall>& walls, const std::vector<double>& jumps, double rho, double m[3]);

// The probe's right-hand side (S2 section 4.8, CM section 7.6), built from the walls alone, not from the divergence of the stored
// face velocities (which would add D_O u* and the solids' flux): channel b_channel := 0 on every cell of every leaf tile, then per
// wall values[w] = (the term of its lower cell c-, the term of its owner c+), (A_f tau_f nu_f, -A_f tau_f nu_f) for C nu with
// (C nu)_c = sum_f s_{c,f} A_f tau_f nu_f, 0 for a side the caller masks (a pocket's cell), added to the cells' b in six passes
// (per axis, the owners c+, then the lower cells c-), each of which writes a cell at most once: a fixed order of the additions, no
// atomics. A wall whose lower cell is not a leaf cell of the walls' level goes into the step record's word kErrProbeRhs (thrown at
// the step's end, as WriteDatum's)
void WallOnlyRhs(HADeviceGrid<Tile>& grid, RobinState& state, const std::vector<float2>& values, int b_channel);
// channel := 0 on the cells of the components first ... n - 1 (with first = n_open, the pockets: the probe's mask); the kernel on stream
// (S7 phase 2 Task 5b; the components' offsets are read synchronously, as before, after the labelling that wrote them)
void ZeroComponentCells(HADeviceGrid<Tile>& grid, const ComponentIndex& index, int first, int channel, cudaStream_t stream = cudaStreamPerThread);
// The probe's solve: A x = b (Tile::b_channel, consumed) into Tile::x_channel by the projection's solver and settings
// (GMGSolver::solve from x = 0, relative tolerance tol (1e-6 by default; the probe's acceleration.probe_tol, S7 phase 2 Task 5), at most 1000 iterations, after CalculateNeighborTiles, once per grid generation since S7 A4) with no wall blocks,
// so that every wall-bit face is closed (the face rule's factor 0: CM section 7.6's L, the walls closed), and without recentring
// (is_pure_neumann false, no components: the open components hold DIRICHLET cells, and the pockets' b is 0). It prints no log line
// (the projection's MGPCG lines stay one per projection). S7 A3: solver is the caller's GMGSolver (FluidEuler::mSolver, the projection's:
// one per solver, its device scalars allocated once), whose wall blocks and components are set to nullptr here. S7 phase 2 Task 3: and its
// warm start and device tolerance reset (warm_start false, rel_device nullptr): the probe's solves stay cold at their host tolerance.
// S7 phase 2 Task 4 (spec 7.3 (iii), P-RB10): at the air's multigrid settings (level_iters, cycle 0 V or 1 W, coarsest_iters: the
// FluidEuler's mMg* that AirSolver::set_multigrid sets, one setting for every air solve; 83a5db6's 1, 0, 10), solver.cycle set here
SolveResult SolveWallsClosed(GMGSolver& solver, HADeviceGrid<Tile>& grid, double tol, int level_iters, int cycle, int coarsest_iters);

// Q_P = sum_f s_{P,f} A_f w_f + solid_flux_P per component (CM section 3.6): the walls' term in double in the walls' order,
// w_f the walls' face velocity (tau sigma~ in a Robin solve, w_c at the commit); the solids' term from the labelling
// (ComponentSolidFlux)
std::vector<double> ReadQ(const ComponentTable& table, const std::vector<air::Wall>& walls, const double* w, const std::vector<double>& solid_flux);

// per component its mean of channel over its INTERIOR cells (each counted once): the fixed-order sums of components.h over
// the cell counts
std::vector<double> ComponentMeans(HADeviceGrid<Tile>& grid, int channel, const ComponentIndex& index);

// The recentring of a solve (S2 section 4.4, CM section 7.3 and its amendment), into the index's flags and groups
// (SetRecentreGroups): with gamma (a Robin solve, the gammas WriteDatum wrote) the components are joined into groups by a
// union-find over the walls with gamma_f > 0 (kappa_f > 0 exactly where the operator's gamma_f is) whose two sides lie in
// different components; a group without an open component is recentred as one unit, by the mean over the union of its
// cells (adding one constant to all its components leaves every x+ - x- across its walls unchanged: the group's constant is
// a null vector of the Robin operator), a group with one is not (the Robin walls tie its constant to the DIRICHLET cells). A
// component without a Robin wall to another is a group of one: recentred iff it has no DIRICHLET cell. Without gamma (the
// commit, kappa = 0 everywhere) every component is a group of its own and every pocket is recentred
void SetRecentreFlags(ComponentIndex& index, const ComponentTable& table, const std::vector<float>* gamma);

// The commit's pocket correction (CM section 5.5, S2 section 4.4), on the host in double. The pockets that share walls form
// groups (a union-find over the shared areas); a group with no wall to an open component is sealed: its sum of Q_P must be
// at most 1e-9 x (its A_W, the sum of its pockets' area_W) x (the largest |w_f| of the walls with a side in it) + 1e-6 x
// (the sum over its pockets of solid_abs_flux, the |A_f u_f| of their solid faces: float face velocities, whose balance a
// solid keeps to 1e-6, src/air/boundaries.h), else std::runtime_error "scene error: sealed group with net inflow"; its
// lowest pocket is grounded (c = 0). G c = Q over the
// other pockets (G_PP = area_W(P), G_PP' = -their shared area; open components c = 0) is solved by Eigen's LDLT, and every
// wall between two components gets w_f -= sum_P s_{P,f} c_P = c(c-) - c(c+). The leak is h |Q_P| per pocket before the
// correction: its sum and maximum
struct PocketCorrection {
    std::vector<double> c;    // per component
    std::vector<double> dc;   // per wall: sum_P s_{P,f} c_P = c(c-) - c(c+), taken off w_f
    double leak_sum = 0, leak_max = 0;
    int n_unknowns = 0, n_sealed = 0;
};
PocketCorrection CorrectPockets(const ComponentTable& table, const std::vector<air::Wall>& walls, const std::vector<double>& Q,
                                const std::vector<double>& solid_abs_flux, double h, std::vector<double>& w);

// channel += shift[k] (double, rounded to float) on the cells of every component k with shift[k] != 0
void ShiftComponents(HADeviceGrid<Tile>& grid, const ComponentIndex& index, const std::vector<double>& shift, int channel, RobinState& state);

// channel to := channel from on every cell of every LEAF tile (the committed x into channel 4, S2 section 4.3)
void CopyLeafChannel(HADeviceGrid<Tile>& grid, int from, int to);

// The warm start (CM sections 5.6, 7.7, S2 section 4.3): for each wall of the newest grid (RobinState::walls), its two cells'
// centres are looked up on last, from wall_level down to the leaf that holds them (a coarser leaf there gives its own
// value), and P is that leaf cell's channel (channel 5: the previous commit's pressure impulse P), 0 for a cell that is not
// INTERIOR or not found; J0_f = rho tau_f A_f (P+ - P-) in double
std::vector<double> WarmStartJ(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>& last, RobinState& state, const std::vector<air::Wall>& walls, double rho,
                               int channel);

// The flow-map gauge (CM section 7.7, S2 section 4.3 v0.4). The material trace reads the previous commit's x (xc_channel, 4) on last at
// psi(c) = SemiLagrangianBackwardPosition(last, the cell centre, h, u_channel, the node velocities of last in channels
// last_u_node_channel...+2, which the step's advection computed), Cirrus's semi-Lagrangian back-trace, on the cell's present side of the
// newest grid's walls (v0.5, Task 17): per axis, each wall of the newest grid on the cell's lower or upper face has a PREDECESSOR, its own
// sheet's previous position: of last's walls on the faces F - 1, F and F + 1 of the cell's column (F the wall's face), each identified
// with its material point (the previous grid's side table, material.last_blocks: triangle t and barycentric b; MaterialWalls), the one
// whose material point x_t(b) at x^n lies within 0.5 dx + 1e-3 dx of the current wall's triangle plane (|n_c . (p - x_F)|, x_F the current
// wall's crossing point; fix round 2: a sheet moving along itself keeps its predecessors), the nearest when several do (ties: the lower
// face); a cell whose two walls have one predecessor (a layer thinner than half a cell) samples the mean of last's two one-sided values at
// that face (fix round 4; RobinState::trace_shared_face counts those cells). A psi whose cell on last has a wall W of last on its face
// toward the present side moves across W's plane onto that side, 1e-3 dx beyond (a cell the sheet passed between the two builds takes its
// new side's x), when W lies at the predecessor's face or psi's column has no wall of last there; another sheet's previous position (a W
// elsewhere while psi's column has a wall of last at the predecessor's face) is not crossed. A cell with walls on both faces applies both
// (its psi stays between the two predecessors' faces) and never crosses the face of the other wall's predecessor (also where psi's column
// has no wall of last at the predecessor's face: psi past the edge of the shorter of two layers); a wall without a predecessor crosses W
// (v0.4's clamp) and is counted (RobinState::trace_no_predecessor, the ledger's column). With one layer per column this is v0.4's clamp
// exactly (src/air/README.md, The gauge: the trace's side, and what it does not cover, a layer thinner than half a cell among it). It
// samples x there on psi's side of last's walls: in last's band (a locked leaf tile of fine_level), the value of the leaf cell that holds
// psi plus per axis psi's offset times the difference to a neighbour that no wall of last separates from it (toward psi, else the other
// one, else none); elsewhere InterpolateCellValue(last, psi, xc_channel, node_channel) with the node values of xc_channel in node_channel,
// Cirrus's sampling, whose node values average both sides of a wall (src/air/README.md, The gauge). GaugeTraceNodes computes those node
// values on last (CalcLeafNodeValuesFromCellCenters: node_channel on its leaf tiles, and xc_channel on its ghost tiles from their parents;
// last's leaf cells keep their x, and its channel 5 is not touched)
void GaugeTraceNodes(HADeviceGrid<Tile>& last, int xc_channel, int node_channel);
// per wall of the newest grid (RobinState::walls, its owner c+ and lower cell c-): (xp-, xp+, k-, k+) into sides, xp the traced x
// (0 when last is nullptr: flow-map phase 0, or no committed x on last) and k = |u*|^2 / 2 at the cell: the sum over the axes of the
// square of the mean of the cell's two faces along the axis (u_channel...+2 of grid; the lower face is the cell's own, the upper the
// next cell's along the axis: a leaf of the same level, a coarser leaf's lower face, or the mean of the four finer ones), over 2; the
// traced walls without a predecessor into state.trace_no_predecessor and the cells whose two walls share their predecessor (once per
// such cell, at its lower wall) into state.trace_shared_face (both 0 without last). A wall whose lower cell is not a leaf cell of
// the walls' level goes into the step record's word kErrGaugeNotLeaf (thrown at the step's end, as WriteDatum's)
void GaugeWallSides(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>* last, const MaterialWalls& material, RobinState& state, double h, int u_channel,
                    int last_u_node_channel, int xc_channel, int node_channel, std::vector<float4>& sides);
// the per-cell pressure impulse of a commit: on every INTERIOR leaf cell of grid, out_channel := x_channel - xp - h k (xp and k by the
// device functions GaugeWallSides uses, level the walls' (fine_level), in double, rounded to float once), 0 on the other leaf cells; a
// cell without a wall of the grid takes psi unclamped. One kernel over the leaf tiles
void WriteGaugeField(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>* last, const MaterialWalls& material, int level, double h, int x_channel, int u_channel,
                     int last_u_node_channel, int xc_channel, int node_channel, int out_channel);

// (N v)_f = n_f . sum_k b_k v_k per wall: n_f the triangle's normal at x^n as the build took it (the sheet's float normals),
// v the caller's velocities (host, 3 doubles per vertex), b the wall's barycentric weights (S2 section 3.2: the datum's own
// value, tau_f (N v)_f, for a prescribed sheet)
std::vector<double> WallNormalSpeeds(const SheetWalls& sheet, const std::vector<air::Wall>& walls, const double* host_v);
