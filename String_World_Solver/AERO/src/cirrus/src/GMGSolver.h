#pragma once

#include "PoissonGrid.h"
#include "air_crosscheck.h"//aero_solver (S7 A4, P-R11, src/cirrus/IMPORT.md): the crosscheck's flags and counts (src/air, the standard library only)
#include "air_graph.h"//aero_solver (S7 A4, src/cirrus/IMPORT.md): air::WhileGraph, the CG's captured graph (src/air, the CUDA runtime only)
#include <cstdint>

//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the side table's block of wall slots (src/air/wall_block.cuh), which the
//face rule reads for a face whose wall bit is set; the functions below take the device array of blocks, nullptr for a grid
//without walls
struct WallBlock;
//aero_solver (S2 P6, section 4.4, src/cirrus/IMPORT.md): the grid's components (src/air/components.h), whose flagged ones the solve
//recentres one by one
struct ComponentIndex;


//launch on block size 128
void NegativeLaplacianSameLevel128(HADeviceGrid<Tile>& grid, thrust::device_vector<HATileInfo<Tile>>& tiles, int launch_tile_num, int subtree_level, uint8_t launch_tile_types, int x_channel, int Ax_channel, bool calc_diag = false, const WallBlock* wall_blocks = nullptr);

//Ax=-lap(x)
//will execute on all ghost and leafs
//at the end ghost values are gathered to parent leafs
//the results are calculated on interior cells only
void FullNegativeLaplacian(HADeviceGrid<Tile>& grid, const int x_channel, const int Ax_channel, bool calc_diag = false, const WallBlock* wall_blocks = nullptr);

void ProlongateAndUpdate128(HADeviceGrid<Tile>& grid, int coarse_x_channel, int fine_x_channel, int fine_level, T prolong_coeff);

//aero_solver (S7 A3, src/cirrus/IMPORT.md): the largest |value| of channel over the cells of the grid's LEAF tiles into the device double
//d_out (0 without tiles), a cub maximum on the air's stream whose temporary storage is the air's arena (slot 0): no allocation, no
//synchronisation. Exact in any order, as the thrust reduction it replaces
void LeafAbsMaxAsync(HADeviceGrid<Tile>& grid, int channel, double* d_out);
//aero_solver (S7 A4, P4, src/cirrus/IMPORT.md): the bytes of LeafAbsMaxAsync's temporary storage for the grid (cub's size query on the
//same iterator: no allocation, no launch), which the CG graph reserves in the arena's slot 0 before its capture
size_t LeafAbsMaxTempBytes(HADeviceGrid<Tile>& grid, int channel);

//aero_solver: what GMGSolver::solve returns (S2 P12, src/cirrus/IMPORT.md): the iterations, the relative residual
//|r|/|b| it ended with (-1 when sync_stride <= 0, which computes none), and whether that is within the tolerance
struct SolveResult {
    int iters = 0;
    double residual = 0;
    bool converged = false;
};

//aero_solver (S7 A4, src/cirrus/IMPORT.md): what the CG graph leaves on the device for the host, read once after the solve: b's squared
//norm, the stop's threshold, the residual's squared norm at the last stop test and after the last tail, and the iterations (S7 Task 7b,
//Task 7's review M-4: the stop's last verdict, which nothing read, is no longer kept)
//aero_solver (S7 phase 2 Task 3, P-RB2, P-RB5, src/cirrus/IMPORT.md): rel, the relative tolerance the start read (from device memory: the
//caller's device tolerance or the solver's own scalar), and warm, 1 when the start was warm (x0 from x_channel; rr_stop and rr_final are
//then (r0, r0) at the start)
struct CgRecord {
    double rhs2, thr, rr_stop, rr_final, rel;
    int it, warm;
};
//the loop's SolveResult from the record (the plan's P-R8): b = 0 -> {0, 0, true} (solvePcg's early return); a stop at rr < thr ->
//{it, sqrt(rr_stop / rhs2), true} (its return inside the loop; S7 phase 2 Task 3: also a warm start's at 0 iterations, P-RB5: (r.it > 0 ||
//r.warm) && rr_stop < thr); otherwise (max_iters, or a residual that is not finite) {it, sqrt(rr_final / rhs2), sqrt(...) <=
//relative_tolerance} (its return after the loop, the residual after the last iteration's tail). Callers pass r.rel
SolveResult CgResult(const CgRecord& r, double relative_tolerance);

class GMGSolver {
public:
    T one_over_alpha = 1.0;//somehow only 1.0 works for multiple-level
    T prolong_coeff = 1; // 2 is better but does not work for cross-levels
    //aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the device array of wall blocks that the operator, the smoother and the
    //restriction read through the face rule; nullptr for a grid without walls
    const WallBlock* wall_blocks = nullptr;
    //aero_solver (S2 P6, section 4.4, src/cirrus/IMPORT.md): the grid's components; solve recentres the residual per component, the
    //components whose recentre flag is set, whatever is_pure_neumann says. nullptr (a grid without components): the global
    //recentring when is_pure_neumann, none otherwise, as upstream
    const ComponentIndex* components = nullptr;
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): use_graph (acceleration.air_cg_graph, through air::AirSolver::set_cg_graph; the legacy
    //profile's false) makes solve run the CG as a captured graph with the stop on the device (solvePcgGraph) instead of the loop. The
    //crosscheck (test-only, the plan's P-R11: air::kCheckCgGraph in crosscheck->flags) runs both on the same b in every solve and counts
    //into crosscheck_out whether x on every leaf cell and the SolveResult are equal bit for bit
    bool use_graph = false;
    const air::Crosscheck* crosscheck = nullptr;
    air::Crosscheck* crosscheck_out = nullptr;
    //aero_solver (S7 phase 2 Task 3, spec 7.3 (i), (ii), src/cirrus/IMPORT.md): warm_start, x0 from x_channel (scaled by b's 2^k, the
    //recentred groups' means removed, r0 = b - A x0; warmStart) instead of x := 0; set by the caller before every solve (FluidEuler's
    //projectSolve and projectSolveAsync, which put it back to false after the solve; the probe's SolveWallsClosed*, which keep it false).
    //rel_device, the relative tolerance as a device double (the coupled driver's per-sweep rule, P-RB1), which the CG's start reads; nullptr:
    //the solve's argument
    bool warm_start = false;
    const double* rel_device = nullptr;
    //aero_solver (S7 phase 2 Task 4, spec 7.3 (iii), P-RB11, src/cirrus/IMPORT.md; acceleration.mg_cycle): the preconditioner's cycle, 0 V
    //(VCycle, 83a5db6's), 1 W (WCycle: gamma = 2); set by the caller before every solve (FluidEuler's projectSolve and projectSolveAsync from
    //mMgCycle, the probe's SolveWallsClosed* from their argument), read by Cycle at the solve's launches and by the graph's variant key
    int cycle = 0;
    //aero_solver (S7 A5, src/cirrus/IMPORT.md): the solves that launched the recentring of r (both paths; a host count, for the tests)
    long long mRecentrings = 0;

    //aero_solver (S7 A3, src/cirrus/IMPORT.md): d_tmp holds 10 doubles (was 7): bmax_d, the right-hand side's max |b| (solve's scaling),
    //and k_d, its power-of-two exponent as an int (gamma_d + 8, reinterpreted), so that the scaling's exponent never reaches the host;
    //the constructor stays the solver's only allocation, and FluidEuler keeps one solver (mSolver) for all its solves. S7 phase 2 Task 3:
    //12 doubles, slot 10 rel_own_d (the tolerance the graph's start reads, written before each graph launch) and slot 11 rr0_d (a warm
    //start's (r0, r0))
    GMGSolver(T _one_over_alpha = 1, T _prolong_coeff = 1) : d_tmp(12), one_over_alpha(_one_over_alpha), prolong_coeff(_prolong_coeff) {
        gamma_d = thrust::raw_pointer_cast(d_tmp.data());
        beta_d = gamma_d + 1;
        alpha_d = gamma_d + 2;
        gamma_old_d = gamma_d + 3;
        fp_d = gamma_d + 4;
		mean_d = gamma_d + 5;
		count_d = gamma_d + 6;
        bmax_d = gamma_d + 7;
        k_d = reinterpret_cast<int*>(gamma_d + 8);
        rel_own_d = gamma_d + 10;
        rr0_d = gamma_d + 11;
    }
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): the graphs and the record are the solver's own (a copy would share them): not copyable;
    //the destructor frees the record (the graphs free themselves)
    ~GMGSolver();
    GMGSolver(const GMGSolver&) = delete;
    GMGSolver& operator=(const GMGSolver&) = delete;

    void VCycle(HADeviceGrid<Tile>& grid, int x_channel, int f_channel, const int D_channel, int level_iters, int coarsest_iters);
    //aero_solver (S7 phase 2 Task 4, spec 7.3 (iii), P-RB11, src/cirrus/IMPORT.md): the W-cycle (gamma = 2) on the composite grid: VCycle's
    //initialisation, then at every level l >= 1 from the finest down VCycle's pre-smoothing, two coarse corrections (VCycle's restriction,
    //the level below's W-cycle or the coarsest's two sweeps, VCycle's prolongation), the second after every level below l is re-initialised
    //(x := 0, rhs := f on LEAF and NONLEAF, 0 on GHOST) and level l's GHOST x zeroed, no smoothing between them, and VCycle's post-smoothing
    //(reversed); 1 + (2^M - 1)(4 level_iters + 5) + 2^(M + 1) coarsest_iters launches (M = grid.mMaxLevel). Cycle: WCycle when cycle is 1,
    //VCycle otherwise (VCycle's launches in its order: the (1, V, 10) bits unchanged). Public: nvcc's extended lambdas
    void WCycle(HADeviceGrid<Tile>& grid, int x_channel, int f_channel, int rhs_channel, int level_iters, int coarsest_iters);
    void Cycle(HADeviceGrid<Tile>& grid, int x_channel, int f_channel, int rhs_channel, int level_iters, int coarsest_iters);


    //solve -lap(x_channel)=b_channel
    //b channel will be modified
    //return: {num_iters, relative_residual, converged} (aero_solver: was the tuple (num_iters, relative_residual))
    //if sync_stride is 0 or -1, we will not perform synced dot and just do max_iters
    //in this case, the returned value will be {max_iters, -1, false}
    //aero_solver (S2 section 4.4, src/cirrus/IMPORT.md): b is scaled by the power of two that brings max|b| over the leaf cells into
    //[0.5, 1), solvePcg runs, and x and the residual are scaled back; exact, so a normal solve is unchanged bit for bit, and a b near
    //0 no longer underflows the float products of the dot products
    SolveResult solve(HADeviceGrid<Tile>& grid, bool verbose, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, int sync_stride, bool is_pure_neumann);
    //aero_solver (S2 section 4.4, src/cirrus/IMPORT.md): upstream's solve (the PCG with the V-cycle), renamed; S7 A5: the recentring of
    //r launched only when recentres(); S7 A4: its loop body's statements in iterationUpdate and iterationTail, which the graph shares
    SolveResult solvePcg(HADeviceGrid<Tile>& grid, bool verbose, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, int sync_stride, bool is_pure_neumann);
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): the loop path of solve (S2's scaling of b around solvePcg: S7 A3's solve body)
    SolveResult solveLoop(HADeviceGrid<Tile>& grid, bool verbose, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, int sync_stride, bool is_pure_neumann);
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): the graph path of solve: solveLoop's kernels in their order, recorded once per generation
    //and variant into an air::WhileGraph (the prologue: the scaling, x := 0, (r, r), the stop's start, the recentring, z := V(r), p := z,
    //(z, r); a conditional WHILE node whose body is one iteration with the stop test on the device - continue while the residual is
    //finite, not below the threshold and the iterations below max_iters, the loop's stop negated -; the epilogue: the residual after
    //the last tail, the scale back) and replayed; the record read once (one synchronisation a solve). x and the iterations equal the
    //loop's bit for bit; r does not (the tail after the stop runs once more: nothing reads r); a residual that is not finite stops after
    //that iteration (the loop runs to max_iters). The variants: the wall blocks given or not x the recentring none, global or per
    //component; the generation: the grid's, the components' and the arena's slots' (P4); a rebuild refreshes the executable by
    //cudaGraphExecUpdate when the topology is unchanged
    SolveResult solvePcgGraph(HADeviceGrid<Tile>& grid, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, bool is_pure_neumann);
    //aero_solver (S7 A11, A13, the plan's Task 10, src/cirrus/IMPORT.md): solvePcgGraph without its readback: the graph launched, the
    //record left on the device (record_device(): the air turns it into a SolveSlot there, robin.h's CgSlotKernel), no synchronisation.
    //The record is the solver's one: a later solve overwrites it, so its reader is enqueued before the next solve.
    //aero_solver (S7 phase 2 Task 5b, src/cirrus/IMPORT.md): the graph launched on launch_stream (the air's per-thread stream by default;
    //the probe's own non-blocking stream under acceleration.probe_stream); the capture stays on the per-thread stream (air_graph.h), and
    //the caller fences launch_stream against the work the graph reads and writes. S7 phase 2 Task 3 (P-RB2): the tolerance the start reads
    //is rel_own_d, written before the launch on launch_stream by a one-thread kernel (relative_tolerance, or *rel_device when given);
    //warm_start selects the warm variant (warmStart in the prologue, the start kernel's P-RB5 test)
    void solvePcgGraphAsync(HADeviceGrid<Tile>& grid, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, bool is_pure_neumann,
                            cudaStream_t launch_stream = cudaStreamPerThread);
    const CgRecord* record_device() const { return rec_d; }
    //aero_solver (S7 Task 10, src/cirrus/IMPORT.md): whether solve's graph path may run without the host's readback: use_graph, and not
    //the CG graph's crosscheck (kCheckCgGraph: its comparison reads both results on the host)
    bool graphAsync() const { return use_graph && !(crosscheck && crosscheck_out && (crosscheck->flags & air::kCheckCgGraph)); }
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): solvePcg's loop body up to its stop test (Ap := A p, fp := (p, Ap), alpha := gamma / fp,
    //x += alpha p, r -= alpha Ap) and after its recentring (z := V(r), gamma_old := gamma, gamma := (r, z), beta := gamma / gamma_old,
    //p := z + beta p), shared by the loop and the graph. Public: nvcc's extended lambdas need a public enclosing member function
    void iterationUpdate(HADeviceGrid<Tile>& grid);
    void iterationTail(HADeviceGrid<Tile>& grid, int level_iters, int coarsest_iters);
    //aero_solver (S7 phase 2 Task 3, spec 7.3 (i), src/cirrus/IMPORT.md): a warm start after b's scaling and rhs2: x0's scale (x := 2^k x on
    //the INTERIOR cells of the LEAF tiles, k = *k_d, b's exponent; 0 where rhs2 == 0 (rhs2_d given), on the other leaf cells and where 2^k x
    //is not finite), x0's groups' means removed when recentre (ReCenterLeafVoxels on x, as the solve removes them from r), Ap := A x0
    //(FullNegativeLaplacian, which propagates x to the ghosts first; Ap is the V-cycle's scratch, rewritten at its start), r := r - Ap on the
    //INTERIOR leaf cells, and rr0_d := (r, r) (rr0_d nullptr: not computed). Every launch on the per-thread stream (the capture's)
    void warmStart(HADeviceGrid<Tile>& grid, bool recentre, const double* rhs2_d, double* rr0_d);
    //aero_solver (S7 A5, src/cirrus/IMPORT.md): whether a solve recentres r: with components, only when one of them is flagged
    //(ComponentIndex::any_flagged); without, the global recentring of a pure-Neumann grid
    bool recentres(bool is_pure_neumann) const;
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): the graphs built (captures), their instantiations and updates, the graph solves
    int graph_builds() const;
    int graph_instantiations() const;
    int graph_updates() const;
    long long graph_launches() const;
    //aero_solver (S7 phase 2 Task 4, src/cirrus/IMPORT.md): the node count of the body of the last graph solve's variant at its last build
    //(air::WhileGraph::body_nodes); 0 before the first graph solve
    int graph_body_nodes() const;
    //aero_solver (S7 section 11.2 mode 1's test): the last graph built for grid replayed at the generation the grid, the components and the
    //arena hold now: true when the replay threw "stale graph" (nothing launched), false when the graph is not stale (nothing launched)
    bool replay_stale_for_test(HADeviceGrid<Tile>& grid);

    thrust::device_vector<double> d_tmp;
    double* gamma_d;
    double* beta_d;
    double* alpha_d;
    double* gamma_old_d;
    double* fp_d;
    double* mean_d;
	double* count_d;
    double* bmax_d;//aero_solver (S7 A3, src/cirrus/IMPORT.md): solve's max |b| over the leaf cells
    int* k_d;//aero_solver (S7 A3, src/cirrus/IMPORT.md): solve's scaling exponent k (b *= 2^k), computed on the device
    double* rel_own_d;//aero_solver (S7 phase 2 Task 3, P-RB2, src/cirrus/IMPORT.md): the tolerance the graph's start reads
    double* rr0_d;//aero_solver (S7 phase 2 Task 3, P-RB5, src/cirrus/IMPORT.md): a warm start's (r0, r0)

private:
    //aero_solver (S7 A4, src/cirrus/IMPORT.md): the crosscheck's copies: channel's values on the LEAF tiles' cells to and from buffer
    //(tile t's at t * 512), and the graph's x and SolveResult against the loop's
    void saveLeafChannel(HADeviceGrid<Tile>& grid, int channel, thrust::device_vector<float>& buffer);
    void restoreLeafChannel(HADeviceGrid<Tile>& grid, int channel, thrust::device_vector<float>& buffer);
    void compareWithLoop(HADeviceGrid<Tile>& grid, const SolveResult& loop, const SolveResult& graph, air::Crosscheck& out);
    //aero_solver (S7 phase 2 Task 4, P-RB11, src/cirrus/IMPORT.md): WCycle's level l >= 1 (its pre-smoothing, two coarse corrections with
    //the re-initialisation before the second, its post-smoothing), recursive down to level 1
    void WLevel(HADeviceGrid<Tile>& grid, int level, int x_channel, int f_channel, int rhs_channel, int level_iters, int coarsest_iters);

    //aero_solver (S7 A4, src/cirrus/IMPORT.md): the graph cache, one per variant (wall blocks given or not, x the recentring none, global
    //or per component; S7 phase 2 Task 3: x cold or warm, 12 variants): the graph and what it was captured with (the grid, its generation,
    //the components' generation, the arena's epoch, the pointers and the solve's settings, which its launches hold). S7 phase 2 Task 3
    //(P-RB2): the tolerance is no longer a captured value: the start reads it from rel_ptr, the solver's own scalar, so that a solve at
    //another tolerance replays the graph instead of refreshing it. S7 phase 2 Task 4 (src/cirrus/IMPORT.md): the cycle beside level_iters and
    //coarsest_iters, a key of the slot (a change rebuilds it: the body's topology differs, so the executable is re-instantiated)
    struct Variant {
        air::WhileGraph graph;
        const void* grid = nullptr;
        uint64_t grid_generation = 0, components_generation = 0, epoch = 0;
        const WallBlock* wall_blocks = nullptr;
        const ComponentIndex* components = nullptr;
        const double* rel_ptr = nullptr;
        bool warm = false;
        int max_iters = 0, level_iters = 0, coarsest_iters = 0, cycle = 0;
    };
    //aero_solver (S7, Task 7's review M-3, src/cirrus/IMPORT.md): a solver holding the components of another grid than the one it solves
    //throws (RecentrePerComponent's check, which A5's skip no longer reaches when no group is flagged)
    void checkComponentsGrid(const HADeviceGrid<Tile>& grid) const;
    Variant cache_[12];
    int last_variant_ = -1;
    CgRecord* rec_d = nullptr;   // the record on the device and its pinned host copy, allocated at the first graph solve
    CgRecord* rec_h = nullptr;
    int builds_ = 0;
    long long launches_ = 0;
    thrust::device_vector<float> saved_b_, saved_x_;   // the crosscheck's (test-only)
    thrust::device_vector<float> saved_x0_;            // S7 phase 2 Task 3: the crosscheck's warm start x0 (test-only)
};
