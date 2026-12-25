// Host functions compiled inside air for the test_air_* tests, which reach here what they cannot include (FluidEuler.h,
// and the device headers wall_block.cuh, face_rule.cuh, walls.h, components.h and robin.h; air_euler_handle.h says why): synthetic
// walls on an AirSolver's newest grid, the Poisson operator, its diagonal, the gradient and the solve applied to vectors,
// the leaf cells' types and the particles (read and placed, their persistent fields, the vector's storage), the flow-map ring's
// grids, the wall build's counts, the side table's slots and array, the band's lock, the tile counts and
// the hash-load check's capacity, the components' labels, shared areas, walls' sides, passes and recentring, the Robin
// solve's pieces (a channel of the leaf cells, the walls' cells, the datum-only divergence, J of a given x, the prescribed
// N v, the last J_c, the step's gauge terms (CM section 7.7), the last probe's readouts), the solids' last mass balance, the
// advection at walls (on or off, the replaced faces), and S7's check of a captured CG iteration. No Cirrus header.
#pragma once
#include "air_types.h"   // air::Wall (standard library only)
#include <cstdint>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace air {

class AirSolver;

// a cell of a leaf tile of the newest grid: its level, its global index at that level, its type byte (wall bits
// included)
struct LeafCell {
    int level = 0;
    int ijk[3] = {0, 0, 0};
    uint8_t type = 0;
};

// every cell of every leaf tile of the newest grid, 512 per tile (cell offset i*64 + j*8 + k), the tiles in the grid's
// order (level by level); the vectors of the functions below are indexed like this list
std::vector<LeafCell> LeafCells(AirSolver& solver);

// synthetic walls, without a sheet (S2 section 4.1's bits and side table, set by hand): the lower face along axis of
// every leaf cell of the newest grid at level whose index along axis is index and whose centre lies in the box
// [lo, hi] (m) is a wall, with bit 4 + axis of its type byte and the slot {triangle -1, b 0, tau, gamma, datum} in its
// tile's block. Each tile with such a face gets one block of the solver's array (its other slots zero); the walls set
// before are cleared first (ClearWalls). Returns the number of wall faces.
int SetWallPlane(AirSolver& solver, int level, int axis, int index, const double lo[3], const double hi[3], float tau, float gamma,
                 float datum);
// no wall: the wall bits of every leaf cell of the newest grid cleared, every tile's block index -1
void ClearWalls(AirSolver& solver);
// every leaf tile of the newest grid at level gets a block of the solver's array whose slots all hold
// {triangle -1, b 0, tau 1, gamma, datum 0}, and no wall bit is set: the face rule must not read a slot without its bit.
// Returns the number of tiles
int SetBlocksWithoutBits(AirSolver& solver, int level, float gamma);

// the Poisson operator of the newest grid: y = A x (GMGSolver's FullNegativeLaplacian, with the solver's wall blocks),
// or with diagonal its diagonal (calc_diag: y = D, x unused, the smoother's D); x and y indexed like LeafCells. x must
// be 0 off the INTERIOR cells, as every vector of the solve is. Channels 2 and 3 (p, Ap) are scratch
std::vector<float> ApplyNegativeLaplacian(AirSolver& solver, const std::vector<float>& x, bool diagonal = false);
// the gradient on the newest grid: u = 0, then AddGradientToFaceCenters of x with the solver's wall blocks. Returns 3
// values per cell, the cell's lower faces along x, y, z, cell after cell like LeafCells. Channels 0 to 3 are scratch
std::vector<float> ApplyGradient(AirSolver& solver, const std::vector<float>& x);
// A x = b solved on the newest grid by the projection's solver (GMGSolver::solve, relative tolerance 1e-6, the scene's
// pure-Neumann setting) with the solver's wall blocks and, when the newest grid has components (AirSolver::label_components),
// the recentring per component, as the projection's; b indexed like LeafCells, 0 off the INTERIOR cells (and, without
// components, of zero sum for a pure-Neumann scene). Returns x; iters and converged get the solve's. Channels 0 to 5 are
// scratch. With upstream, the solve is GMGSolver::solvePcg, upstream's PCG without solve's scaling of b by a power of two
std::vector<float> SolvePoisson(AirSolver& solver, const std::vector<float>& b, int& iters, bool& converged, bool upstream = false);
// S7 section 4.6.1 item 4 (the plan's Task 4, test_air_graph_feasibility (d)): one CG iteration's kernels on the newest grid,
// run directly and replayed from a capture on CaptureStream(), the channels it writes compared bit for bit. x := 0 and r := a fixed
// pseudo-random field on the INTERIOR leaf cells (every other cell of every tile 0), the solve's prologue once (z := V(r), p := z,
// gamma := (z, r)); then GMGSolver::solvePcg's iteration up to its V-cycle (GMGSolver.cu:565-598, :614: Ap := A p, fp := (p, Ap),
// alpha := gamma / fp, x += alpha p, r -= alpha Ap, z := V(r)) with the solver's wall blocks, run directly; x, r, p, z and Ap put
// back and fp, alpha zeroed; the same calls captured, instantiated and launched. True when x, r and z (every tile's cells) and fp
// and alpha are equal byte for byte; false, with the CUDA error on stderr, when the capture or its replay fails. Throws
// std::logic_error when the direct iteration's alpha is 0 or not finite (the comparison would prove nothing). Prints the captured
// graph's node counts (all, kernel) and the capture and instantiation times. Channels 0 to 4 are scratch
bool CaptureCgIterationMatches(AirSolver& solver);
// S7 A4's mechanism ahead of the plan's Task 7 (test_air_graph_feasibility (f)): the same start, then the same iteration passes times
// directly, against the iteration as the body of an air::WhileGraph's conditional WHILE node (a device counter stops it after passes
// passes) built and launched on CaptureStream(); true when the node ran passes passes and x, r, z, fp and alpha are equal byte for byte,
// false, with the error on stderr, when the build or the launch fails. The same throws and scratch channels as above
bool CaptureCgIterationsInWhileMatches(AirSolver& solver, int passes);

// the boundary conditions on the newest grid: u (3 per cell, the cell's lower faces along x, y, z, cell after cell like
// LeafCells) written into the velocity channels, then FluidEuler::applyVelocityBC at time t (the face clear,
// ClearAllNeumannNeighborFaces, then the scene's boundary velocities); returns the velocity channels after it
std::vector<float> ApplyVelocityBC(AirSolver& solver, const std::vector<float>& u, double t);

// the particles' positions (m), 3 per particle
std::vector<float> ParticlePositions(AirSolver& solver);
// the particles' seeding times (s), FluidEuler's Particle::start_time, in the order of ParticlePositions
std::vector<double> ParticleStartTimes(AirSolver& solver);
// the particles replaced by one per position (m, 3 per particle), each with impulse 0, matT the identity, gradm 0 and the
// seeding time start_time (s): a test's own particles (the reseeding adds its own where the scene seeds)
void SetParticles(AirSolver& solver, const std::vector<float>& positions, double start_time);
// The snapshot and restore (S2 section 4.9, src/air/snapshot.h). Every particle's persistent fields, in the vector's order: 15
// floats each in fields, pos (3), impulse (3) and matT (9, column by column), and its start_time in start_times
void ParticleState(AirSolver& solver, std::vector<float>& fields, std::vector<double>& start_times);
// the particle vector's size, its capacity and the address of its storage (a reallocation moves it)
struct ParticleStorage {
    long long size = 0, capacity = 0;
    const void* data = nullptr;
};
ParticleStorage ParticleStorageOf(AirSolver& solver);
// the grids of the flow-map ring in its order (FluidEuler::grid_ptrs; the grids' addresses), and in nfm_query_index (when
// given) the position of the NFM query grid among them, -1 when it is none
std::vector<const void*> RingGrids(AirSolver& solver, int* nfm_query_index = nullptr);

// The advection at walls of a solver with a sheet (S2 section 4.7, src/air/wall_cross.cuh; StepInfo's counters).
// test-only: on (the default) or off from the next begin_step on; off, the advection is the one without a sheet (no particle
// removed at the sheet, no back-march walked, no scatter skipped; the counters 0) and the walls are built as before
void SetAdvectionAtWalls(AirSolver& solver, bool on);
// test-only: from the next begin_step on, the centre (m) and the axis of each face that took the semi-Lagrangian value
// (StepInfo::faces_replaced_sl), the first `capacity` of them in no particular order; 0 keeps none. ReplacedFaces gives the
// last begin_step's, min(capacity, faces_replaced_sl) of them
struct ReplacedFace {
    float x[3] = {0, 0, 0};
    int axis = 0;
};
void RecordReplacedFaces(AirSolver& solver, int capacity);
std::vector<ReplacedFace> ReplacedFaces(AirSolver& solver);

// the last wall build of a solver with a sheet (src/air/walls.h, WallBuildResult) and the dilation of its lists in cells
// of fine_level (K = band_cells + ceil(h |v|_max / dx_b)); zeros without a sheet
struct WallBuildCounts {
    int n_walls = 0, n_solid_faces = 0, n_band_tiles = 0, dilation_cells = 0;
};
WallBuildCounts LastWallBuild(AirSolver& solver);
// per level, the leaf tiles of the newest grid whose PoissonTile::mIsLockedRefine is set (the band's lock)
std::vector<int> LockedLeafTiles(AirSolver& solver);
// per level, the tiles of the newest grid (leaf, non-leaf and ghost), the count the tile-hash load check reads
std::vector<int> TileCountsPerLevel(AirSolver& solver);
// test-only: the tile-hash load check (walls.h, TileLoadCheck) measures level's tiles against `entries` instead of
// the level's hash size (0 restores the hash's); the hash itself is unchanged
void SetTileHashCapacity(AirSolver& solver, int level, long long entries);

// The components of the newest grid (src/air/components.h; AirSolver::label_components, which begin_step with a sheet
// runs). Each throws std::logic_error when the newest grid has none.
constexpr uint32_t kNoComponentLabel = 0xFFFFFFFFu;   // the label of a non-INTERIOR cell
// per leaf cell, indexed like LeafCells: its component, kNoComponentLabel for a non-INTERIOR cell
std::vector<uint32_t> ComponentLabels(AirSolver& solver);
// per pair of components that share walls: (P, P', the sum of those walls' A_f), P < P', ascending
std::vector<std::tuple<int, int, double>> ComponentSharedAreas(AirSolver& solver);
// per wall of AirSolver::walls(): the components of its lower cell c- and of its owner c+
std::vector<std::pair<int, int>> WallComponents(AirSolver& solver);
// the labelling's passes (the last one changing nothing; S7 A10: the device loop's count, read with a synchronisation)
int ComponentPasses(AirSolver& solver);
// S7 A10 (the plan's Task 9; section 11.2 mode 2's test of the cap): the most passes of the solver's next labellings
// (AirSolver::set_labelling_cap; 1,000 by default); a labelling stopped at the cap with a key still changing throws at the step's end
void SetLabellingCap(AirSolver& solver, int passes);
// values (indexed like LeafCells) written into channel of the leaf cells, then RecentrePerComponent with the recentre
// flags given (one per component), every component a group of its own, instead of the step's flags and groups, which are
// put back after; returns the channel, and in sums (when given) the per-component sums of channel in double that the
// means were taken from. rep (S7 Task 9, folded from Task 7b's review, Minor 5): the groups instead, per component its group's
// lowest component (SetRecentreGroups' rep), the flags equal within a group
std::vector<float> RecentreComponents(AirSolver& solver, int channel, const std::vector<float>& values, const std::vector<uint8_t>& recentre,
                                      std::vector<double>* sums = nullptr, const std::vector<int>* rep = nullptr);

// The Robin solve and the commit (src/air/robin.h; AirSolver::robin_solve, commit(w_c, J_c), warm_start_J).
// the values of channel at every leaf cell of the newest grid, indexed like LeafCells: channel 0 holds x after a Robin
// solve, channel 4 the committed x after a commit with a sheet, channels 6 to 8 the face velocities
std::vector<float> ReadLeafChannel(AirSolver& solver, int channel);
// per wall of AirSolver::walls(): the indices in LeafCells of its lower cell c- and of its owner c+ (the cell whose lower
// face it is). Throws std::logic_error when the newest grid has no such cell
std::vector<std::pair<int, int>> WallCellIndices(AirSolver& solver);
// the side table's slot (S2 section 4.1) of each of walls on the newest grid (a list as walls() gives it: the owner's tile, an index
// into the newest grid's tiles of fine_level, its cell and the axis): the triangle and the barycentric weights, triangle kNoSlot where
// the tile has no block or the face no wall bit. A restore or discard keeps the restored grid's slots (S2 section 4.3 v0.5: the two side
// tables swapped back), which the walls of that grid's step, kept before, then read back. Throws std::logic_error for a tile not on the grid
constexpr int kNoSlot = -2;
struct WallSlotRead {
    int triangle = kNoSlot;
    float b[3] = {0, 0, 0};
};
std::vector<WallSlotRead> NewestWallSlots(AirSolver& solver, const std::vector<Wall>& walls);
// the newest grid's side-table array as an identity (AirSolver keeps two arrays of wall blocks, S2 section 4.3 v0.5: each begin_step with
// a sheet swaps them before its build, and restore and discard swap them back): an address that tells the two apart, nothing to read
const void* SideTableIdentity(AirSolver& solver);
// S2 section 7 test 2's datum-only divergence: every face velocity of the newest grid (all its tiles) set to 0, then the
// walls' datum u_f = tau_f nu_f (the Robin solve's datum write, nu per wall of walls()) and b = D u (the projection's
// divergence, FluidEuler::projectDivergence); returns b per leaf cell (m^3/s), indexed like LeafCells. The step's u* is
// lost: after it the solver serves the test only
std::vector<float> DatumDivergence(AirSolver& solver, const std::vector<double>& nu);
// x (per leaf cell, indexed like LeafCells) written into channel 0 of the leaf cells, then per wall of walls() J_f = rho
// tau_f A_f (x+ - x-), the Robin solve's readout of J
std::vector<double> WallJ(AirSolver& solver, const std::vector<float>& x);
// the last AirSolver::begin_prescribed's (N v)_f per wall (m/s), n_f . v at the crossing: step_prescribed commits w_c =
// tau N v
std::vector<double> PrescribedNormalSpeeds(AirSolver& solver);
// the last commit's J_c per wall of its step (commit(w_c, J_c), or step_prescribed's commit): the step's pressure impulse
// (AirSolver::last_commit_J)
std::vector<double> LastCommitJ(AirSolver& solver);
// The flow-map gauge (CM section 7.7, src/air/robin.h): per wall of the step in progress or last begun, J_prev,mat,f and K_f (kg m/s,
// begin_step's: the previous commit's x traced back to the wall's cells and the kinetic term); per wall of the last committed step,
// its gauge readout J_x,f (its J_c = J_x - J_prev,mat - K); the times (ms) of the last per-wall gauge pass (begin_step) and of the
// last per-cell pass (the commit's P, with its trace)
struct GaugeReadouts {
    std::vector<double> J_prev_mat, K, J_x;
    double wall_ms = 0, cell_ms = 0;
};
GaugeReadouts LastGauge(AirSolver& solver);
// S7 phase 2 Task 3 (test_air_robin_warm; spec 7.3 (i)). SetSolveStart: x0 (indexed like LeafCells) written into channel 0 of the newest
// grid's leaf cells, marked as the step's last Robin solve's x (RobinState::x_is_robin), so that the next warm Robin solve (and a commit under
// set_robin_warm) starts from it. SampledStartCheck: sweep 0's sampled start (AirSolver's: WarmSampleStartAsync with the ring's previous
// grid, the step's scale WarmSampleScale) run into channel 0 now, then both grids' leaf tiles downloaded and compared on the host: cells, the
// new grid's INTERIOR leaf cells; same_tile, those on a leaf tile that the previous grid holds at the same level and coordinates; equal, those
// whose value is the sampling's bit for bit (s times last's channel 4 there, float(double(v) * s); a coarser leaf of last: its INTERIOR
// cell's value times s, else 0; no leaf of last at the cell's level or coarser, a finer one: 0; s = 0: 0); zero_finer, the cells without
// such a leaf (0); zero_other, the other cells whose value is 0. Throws std::logic_error outside a step with a sheet
void SetSolveStart(AirSolver& solver, const std::vector<float>& x0);
struct SampledStart {
    long long cells = 0, same_tile = 0, equal = 0, zero_finer = 0, zero_other = 0;
};
SampledStart SampledStartCheck(AirSolver& solver);
// S7 phase 2 Task 10 (test_air_commit_device): AirSolver::commit_device takes the host path (on: w_c downloaded, the host statements, the
// record's commit_on_device 0) for every step, a step without a pocket too, instead of the device path (off, the default)
void ForceHostCommit(AirSolver& solver, bool on);
// S7 phase 2 Task 5 (Task 10 review M2): the device commit's readout is given n_tri triangles (>= 0) instead of the sheet's, -1 restores: a wall
// of a larger triangle index fires kErrCommitTriangle (test_air_commit_device (f))
void SetCommitTriangleCount(AirSolver& solver, int n_tri);
// the recentring of the last solve (S2 section 4.4): per component its recentre flag and its group (0 ... n_groups - 1,
// numbered by their lowest components)
std::vector<std::pair<int, int>> RecentreGroups(AirSolver& solver);
// the last AirSolver::probe (S2 section 4.8), per wall of its step: nu[d][f] = n_f . e_d, CTq[d][f] = (C^T q^(d))_f (the readout of
// direction d's solve, rho tau_f A_f (x+ - x-)) and m_a[f]; empty before the first probe
struct ProbeReadouts {
    std::vector<double> nu[3], CTq[3], m_a;
};
ProbeReadouts LastProbe(AirSolver& solver);

// The box scene's solids (src/air/boundaries.h, S2 section 4.5): per solid, the solver's last mass-balance check (at its
// construction, then at every begin_step): the net flux out of the solid and the sum of |A_f u_f| over its faces next to
// the fluid (m^3/s), the tolerance's scale (U A_out for a dryer, the sum of |A_f u_f| for a rigid solid), the faces, and a
// dryer's discrete areas A_out and A_in (m^2) and U_in / U on the newest grid. checks (when given) gets the checks made
struct SolidReport {
    double flux = 0, abs_flux = 0, scale = 0;
    int faces = 0;
    double area_out = 0, area_in = 0, intake_ratio = 0;
};
std::vector<SolidReport> LastSolidBalances(AirSolver& solver, int* checks = nullptr);

// S7 A2, A12 (the plan's Task 5, test_air_step_errors). ClearWallBit clears bit 4 + axis of the type byte of wall `wall`'s owner cell
// (a wall of walls()) on the newest grid, so that the datum write finds a wall without its bit (a one-thread kernel; std::invalid_argument
// for a wall that is not in the list). InjectStepError writes `id` into the step record's error word `kind` (air_step_record.h's
// StepErrorKind; a one-thread kernel; std::invalid_argument for another kind), which the step's commit reads and throws.
// VelocityLinfNow is the synchronous VelocityLinfSync of the newest grid's u (the reference of A12's max_speed and dt_cfl)
void ClearWallBit(AirSolver& solver, int wall);
void InjectStepError(AirSolver& solver, int kind, int id);
double VelocityLinfNow(AirSolver& solver);

// S7 A4, A5, P4 (the plan's Task 7, test_air_cg_graph).
// SolveCg: b (indexed like LeafCells) written into the newest grid's b channel, then the solver's own GMGSolver (FluidEuler::mSolver, its
// graph cache) solves it from x = 0 by the graph path (graph true) or the loop, at rel_tol and max_iters, with the projection's multigrid
// (the solver's set_multigrid settings, S7 phase 2 Task 4: 1, V, 10 by default), the solver's wall blocks when walls and its components
// when components (else none), the scene's pure-Neumann setting, and no crosscheck; the solver's settings are put back after. Returns x
// (indexed like LeafCells) and the SolveResult.
struct CgOutcome {
    std::vector<float> x;
    int iters = 0;
    double residual = 0;
    bool converged = false;
};
CgOutcome SolveCg(AirSolver& solver, const std::vector<float>& b, bool graph, double rel_tol, int max_iters, bool walls, bool components);
// the newest grid refined and synchronised (Cirrus's IterativeRefine, then CalcCellTypesFromLeafs): every leaf tile coarser than level
// with a tile of level inside it whose centre lies in the box [lo, hi] (m) refined until those tiles are leaves (the 2:1 balance
// refining around them); prints the leaf tiles before and after and whether the all-tiles list moved. The step's walls and components
// are not rebuilt (they index the grid before the refine): the solves after it serve the stale-graph test only
void RefineRegion(AirSolver& solver, int level, const double lo[3], const double hi[3]);
// true when the newest grid's last CG graph, replayed at the generation the grid, the components and the arena hold now, threw
// "stale graph" (nothing is launched either way; false when the graph is not stale)
bool ReplayStaleCgGraph(AirSolver& solver);
// test-only: the arena's raw slot freed (its size 0), so that its next user grows it (air::DeviceArena::release)
void ReleaseArenaSlot(int slot);
// a capture begun on CaptureStream(), Arena().raw(1 GB, slot 7) asked inside it, the capture ended in every case: true when the call
// threw std::logic_error (a growth inside a captured region)
bool GrowArenaInsideCapture();
// A5's reference: the newest grid's component index reports any_flagged true at every SetRecentreGroups (and labelling) with the
// flags unchanged, so that the solves launch the recentring as 83a5db6 launched it (on) or as A5 decides (off). Throws
// std::logic_error when the newest grid has no components
void ForceRecentring(AirSolver& solver, bool on);
// the solves of the solver's GMGSolver that launched the recentring of r (both paths)
long long SolveRecentrings(AirSolver& solver);
// S7 Task 11 (folded from Task 10's review, M-2): the recentring state of the newest grid's components as it stands (the groups, their
// members and offsets, the recentre flags, the group count, any_flagged, the index's generation) against the state that SetRecentreFlags
// without gammas (robin.h) writes over it, run here as a Robin solve or the commit runs it when the solver's skip does not hold: true when
// every word is equal and the generation unchanged. identity (when given) gets RobinState::identity_flags as found, true when the
// solver skips that call (Task 10's ruling: LabelComponents leaves exactly that state). The state is left as SetRecentreFlags wrote it
// (what the commit writes in any case). Throws std::logic_error when the newest grid has no components
bool RecentreFlagsMatchSkipped(AirSolver& solver, bool* identity = nullptr);
// the solver's CG graphs: the captures, the instantiations, the updates (cudaGraphExecUpdate) and the graph solves
struct CgGraphCounts {
    int builds = 0, instantiations = 0, updates = 0;
    long long launches = 0;
};
CgGraphCounts CgGraphStats(AirSolver& solver);
// S7 Task 7b (test_air_cg_gap): the CG graph's period per iteration, and the bisect of Task 7's gap at each launch of the WHILE node's
// body. On the newest grid the capture checks' start (x, r, p, Ap, z := 0, r := the fixed field on the INTERIOR leaf cells, z := V(r),
// p := z, gamma := (z, r), a GMGSolver(1, 1) of the hook's own with the solver's wall blocks), then each variant "<body>/<container>"
// built once and launched to run n1 and n2 iterations (an iteration counter on the device), reps times each after one warm launch, timed
// by events on CaptureStream() around the launches; period = (median at n2 - median at n1) / (n2 - n1), microseconds. The channels
// are put back before each variant (the values drift over a variant's launches: the timing does not depend on them).
// The bodies: full (GMGSolver::iterationUpdate, (r, r), the stop, iterationTail: the real body without the recentring); novc (the same
// without the tail's V-cycle); nodot (without the three dot products, cub's reductions with them); op (the operator
// FullNegativeLaplacian and the stop); vc (the V-cycle and the stop); spin (73 kernels spinning 5.5 us each on 256 x 128 threads, the
// review's synthetic body, and the stop); pre (an empty one-thread kernel, then full); stkspin (spin with its first kernel one that has
// a stack frame, as the real body's first kernel has). The stop is a one-thread kernel after the body's first dot product (the real
// stop's place; spin's 15th kernel): the counter + 1, and the condition (counter < limit) set on the handle it is given.
// The containers: while (a WHILE node whose body is one iteration, Task 7's shape); late (the same, the stop counting only and a second
// one-thread kernel at the body's end setting the condition); seq (one iteration captured as a SequenceGraph, launched n times from the
// host back to back); flat (10 iterations captured as one SequenceGraph, launched n / 10 times: the kernels' own time and a tenth of a
// launch's).
// iters is the counter after a launch at n2 (n2 when the variant ran what it was asked). Throws std::invalid_argument for an unknown
// name; a CUDA error throws std::runtime_error
struct CgPeriod {
    std::string name;
    double period_us = 0;
    int iters = 0;
};
std::vector<CgPeriod> CgGapBench(AirSolver& solver, const std::vector<std::string>& variants, int n1, int n2, int reps);
// the solver's own GMGSolver (FluidEuler::mSolver) solving a fixed b on the newest grid by the graph path (or the loop: graph false) at
// tolerance 0 and max_iters n1, then n2 (the walls' blocks, no components; S7 phase 2 Task 4: the solver's set_multigrid settings, 1, V,
// 10 by default), reps times each after a warm solve, host wall time around GMGSolver::solve (it synchronises once); period = (median at
// n2 - median at n1) / (iterations at n2 - iterations at n1), microseconds; iters the iterations at n2. The solver's settings are put back
// after
CgPeriod CgSolvePeriod(AirSolver& solver, bool graph, int n1, int n2, int reps);
// S7 phase 2 Task 4 (spec 7.3 (iii), P-RB11; test_air_multigrid). ApplyPreconditioner: z = M r on the newest grid's LEAF cells (r and z
// indexed like LeafCells): r written into the r channel of the leaf tiles, GMGSolver::Cycle at (level_iters, cycle 0 V or 1 W,
// coarsest_iters) into the z channel (Ap the scratch) by a GMGSolver(1, 1) of the hook's own with the solver's wall blocks, z downloaded.
// CgBodyNodeCount: a walls solve's CG graph body at those settings (a GMGSolver(1, 1) of the hook's own with the solver's wall blocks, no
// components, a fixed b, 2 iterations at tolerance 0 by the graph path: its body's node count, GMGSolver::graph_body_nodes). Both leave the
// newest grid's channels 0 to 5 as scratch; std::invalid_argument for a cycle not 0 or 1
std::vector<float> ApplyPreconditioner(AirSolver& solver, const std::vector<float>& r, int level_iters, int cycle, int coarsest_iters);
int CgBodyNodeCount(AirSolver& solver, int level_iters, int cycle, int coarsest_iters);
// Task 7's review M-3: the solver's GMGSolver given the components of the newest grid and asked to solve on another grid of the flow
// map's ring (its oldest), by the loop (graph false) or the graph: true when the solve threw "GMGSolver: the grid is not the one the
// components label" (nothing launched). Throws std::logic_error when the newest grid has no components or the ring holds one grid
bool SolveWithOtherGridsComponentsThrows(AirSolver& solver, bool graph);

// S7 P1, the controller's ruling of 2026-10-22 on the allocation gate: the process's tally of the air's high-water growths
// (air::Growths(), air_arena.h): the growths noted and their cudaMalloc and cudaFree calls
long long HighWaterGrowths();
long long HighWaterGrowthCalls();

// S7 A6, A7 (the plan's Task 8, test_air_adapt_pool). SetNextTilePoolCapacity: the capacity in tiles of the tile pool the next AirSolver
// makes (FluidEuler::init takes it; 0, the default, keeps init's own estimate), so that a test can start with a pool too small for the
// scene (Review Focus 7: the growth path). TilePoolGrowths: the solver's pool's growths so far (the first slab is not one)
void SetNextTilePoolCapacity(long long tiles);
int TilePoolGrowths(AirSolver& solver);
// the solver's pool: its capacity, the tiles it has handed out and not had back, and the tiles the ring's grids hold (each grid's
// numTotalTiles; equal to in_use when no tile leaks)
struct TilePoolCounts {
    long long capacity = 0, in_use = 0, ring_tiles = 0;
};
TilePoolCounts TilePoolAccount(AirSolver& solver);
// S7 P1 (Task 8; the review of Task 7, M-2: test_air_growth_tally (b)): the labelling's scratch arrays keys and slot_leaf (ComponentIndex)
// and the wall build's per-tile band keys (WallBuildScratch::band_key) freed, their capacity 0, so that the next begin_step with a sheet
// regrows each of them: a noted high-water growth at two sites (the labelling's, the wall build's), a cudaMalloc each. Scratch only: the
// next labelling and build write them before they read them. std::logic_error without a sheet or components; returns the arrays freed
int ReleaseLabellingAndWallBuildScratch(AirSolver& solver);

// S7 A15 (the plan's Task 11, test_air_advection_walls (d)): the step limit's counters against a host recount, and the tally on its own.
// TraceStepLimit: from the next begin_step on (on), the counting kernels also write each counted item's count (a particle erased at a
// level mismatch: 1, or a mismatched block's particles; a particle erased outside the fluid region: 1; an NFM face's samples, unresolved
// and coarser samples, each when not 0) into a device buffer of 5 x 2^22 slots, a slot counter per kind reset at each begin_step; off
// frees it. LastStepLimitTrace: the last begun step's items summed per kind on the host (the recount); std::logic_error when the trace is
// off or a kind counted more items than its 2^22 slots
struct StepLimitTrace {
    long long erased_level = 0, erased_outside = 0, nfm_samples = 0, nfm_unresolved = 0, nfm_coarser = 0;
};
void TraceStepLimit(AirSolver& solver, bool on);
StepLimitTrace LastStepLimitTrace(AirSolver& solver);
// CompareTalliedMarches: after a committed step, n_points face centres of the newest grid's leaf tiles (a fixed stride through them, the
// cell and the axis from the point's index) each marched along the last NFM pass's chain (FluidEuler::mNfmChain, its grids and step sizes
// as the pass took them) twice, by NFMBackMarchPsiAndT without and with a tally (NfmTally, the face's level): the words of psi and matT
// that differ (0: the counters only count). MarchTally: each point (3 doubles, m) marched along the same chain with a tally whose
// face_level is face_level; the tallies summed. Both throw std::logic_error before the first NFM pass
struct NfmTallySums {
    long long samples = 0, unresolved = 0, coarser = 0;
};
int CompareTalliedMarches(AirSolver& solver, int n_points);
NfmTallySums MarchTally(AirSolver& solver, const std::vector<double>& points, int face_level);

// S7 Task 9, folded from Task 8's review (M-1, M-2; test_air_adapt_pool). RingUploadCounts: the synchronisations of the ring's grids so
// far, summed: the full uploads, the dirty uploads, and the dirty uploads that grew the all-tiles list (each synchronises once more:
// thrust value-initialises the new entries of HATileInfo, a type with a user-provided constructor)
struct UploadCounts {
    long long full = 0, dirty = 0, all_tiles_growths = 0;
};
UploadCounts RingUploadCounts(AirSolver& solver);
// the newest grid's device tables as its last synchronisation left them against those a full upload of the same host tables writes
// (HADeviceGrid::syncHostAndDeviceFull, run here; the grid's generation renewed after it, so that no captured graph replays across it):
// every level's hash table and tile array [0, hNumTiles), the level counts and the all-tiles list, byte for byte. 1: equal; 0: not;
// -1: the last synchronisation was a full upload itself (nothing to compare)
int DirtyUploadEqualsFull(AirSolver& solver);

}  // namespace air
