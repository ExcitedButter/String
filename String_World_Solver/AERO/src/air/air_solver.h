// air::AirSolver: one FluidEuler stepped by its caller (S2 section 3.2). begin_step runs the first half of Cirrus's
// step (FluidEuler::AdvanceBegin: the ring, advection, adaptation, external force, boundary conditions, leaving u* on
// the new grid), commit the second (FluidEuler::AdvanceCommit: the projection, the vorticity); the caller picks the
// step size, which Cirrus's Driver picked (test_air_solver_split repeats the Driver's rule and gets the Driver's run).
// With a sheet (set_sheet, or the scene's "sheets", S2 section 4.12), begin_step takes the sheet at x^n and adds S2
// section 3.2's steps 2, 4 and 5 to the first half: the per-tile triangle lists at x^n, the band's lock before every
// refine and coarsen pass of the adaptation, and the walls built on the adapted grid before the P2G (src/air/walls.h).
// It owns the side table's arrays of wall blocks (S2 section 4.1, P3, src/air/wall_block.cuh): the newest grid's, whose blocks the
// projection reads through the face rule, and the previous grid's, which the gauge's material trace reads (S2 section 4.3 v0.5); each
// begin_step with a sheet swaps the two before its build. With a sheet, begin_step then labels the new grid's components (S2 section 4.4,
// src/air/components.h) and writes the walls' datum into their face velocities; between begin_step and commit the caller
// runs any number of Robin solves (robin_solve, S2 section 4.3: the walls as Robin faces, the readouts J, nu, Q and the
// components' levels), and commit(w_c, J_c) projects once more with the walls closed at w_c, after the pocket correction,
// with the pockets at the last Robin solve's level (src/air/robin.h). Without a sheet the step labels nothing and commit()
// projects as Cirrus does, recentring globally when the scene is pure Neumann.
// The J of robin_solve, commit and warm_start_J is the step's pressure impulse per wall (CM section 7.7, S2 section 4.3 v0.4, P16):
// Cirrus's projection removes the flow map's gauge accumulated over the flow-map cycle, so the solves read the gauge's jump J_x
// and the solver returns J = J_x - J_prev,mat - K (the previous commit's x traced back to the walls' cells, and the kinetic term),
// with the Robin datum shifted so that nu = sigma~ + J / beta (src/air/robin.h, The gauge).
// The box scene's solids (scene.box.solids, S2 sections 4.5, 4.12; src/air/boundaries.h) are NEUMANN cells whose faces carry
// a prescribed velocity; every step locks their tiles (and a dryer's nozzle volume) at fine_level, before every refine and
// coarsen pass, and checks each solid's mass balance on the face velocities of u* after the adaptation (once at
// construction too). Only AirSolver steps a scene with solids: FluidEuler::init refuses it otherwise (the Driver).
// The call order (S2 section 8): begin_step, then any number of robin_solve, then exactly one commit or discard; a call out of
// that order throws std::logic_error naming the call (begin_step during a step, commit, robin_solve, probe, warm_start_J or discard
// outside one, a second commit; after a begin_step that threw, a failed step, the step calls, snapshot, walls, components,
// initial_dt_cfl, dump and ledger_row until discard or restore).
// snapshot() before a begin_step saves the particles and the host values (S2 section 4.9, src/air/snapshot.h) and restore()
// or discard() goes back to it, so that a step can be redone (with another h); the Driver's runs (air_run) step
// FluidEuler::Advance and none of this applies to them.
// Between begin_step and commit, probe() runs the added-mass probe (S2 section 4.8): three solves with a wall-only right-hand side
// on the open components, which leave the face velocities as they are. Each committed step leaves a ledger row (S2 section 4.10,
// src/air/air_ledger.h; ledger_row appends it to a CSV), and dump writes AIRDUMP1 or AIRDUMP2 (the scene's dump_format, with the
// committed x_c). air_run steps a box scene with sheets or solids through this class (step_prescribed, with the Driver's frame
// and step rule), every other scene through the Driver.
// This header includes no Cirrus header: a translation unit outside air (a test_air_* test) may include it, where
// FluidEuler.h may not be included (air_euler_handle.h says why); everything is implemented in air_solver.cu.
#pragma once
#include "air_crosscheck.h"     // air::Crosscheck (S7 P-R11)
#include "air_ledger.h"
#include "air_step_record.h"    // air::StepRecord (S7 P2, A2, A12)
#include "air_types.h"
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

class FluidEuler;       // src/cirrus/src/FluidEuler.h
class DriverMetaData;   // src/cirrus/common/MetaData.h
struct CUstream_st;     // cudaStream_t is CUstream_st* (the CUDA runtime's driver_types.h; S7 phase 2 Task 5b, the probe's stream)
struct CUevent_st;      // cudaEvent_t is CUevent_st*
struct WallBlockArray;  // src/air/wall_block.cuh
struct SheetWalls;      // src/air/walls.h
struct TileLoadCheck;   // src/air/walls.h
struct ComponentIndex;  // src/air/components.h
struct ComponentTable;  // src/air/components.h
struct RobinState;      // src/air/robin.h
struct SolidState;      // src/air/boundaries.h
struct SolverSnapshot;  // src/air/snapshot.h

namespace air {

struct SheetSet;        // src/air/sheets.h
class IntervalEvents;   // src/air/air_stage_events.h (S7 P5)

// the box scene's run settings that air_run's loop reads (S2 section 4.12, src/air/README.md; FluidParams parses them): a dump every
// dump_stride frames (0: none) in dump_format (1 AIRDUMP1, 2 AIRDUMP2), a probe every probe_stride steps (0: none), a ledger row
// per step when ledger
struct RunSettings {
    int dump_stride = 1, dump_format = 1, probe_stride = 20;
    bool ledger = false;
};

// The strict top-level keys of a box scene (S2 section 4.12): when the "scene" object of `scene` (a scene file's JSON) has "test":
// "box", each of its keys must be one that FluidEuler::init and FluidParams read (test, flowmap_stride, coarse_level, fine_level,
// refine_threshold, gravity, particle_life, dump_stride, sdf_isovalue, reserve_particles_m, box) and each key of the "driver" object
// one that DriverMetaData::Init reads (output_base_dir, fps, cfl, min_step_frame_fraction, first_frame, last_frame, snapshot_stride,
// queue_size): Cirrus reads every one of them with a default and ignores any other, so that a misspelled key would leave its default
// in place silently. Throws std::invalid_argument naming the first unknown key and the object's keys ("box scene: unknown key
// scene.fine_levle (the keys of scene: test, ...)"). No key is exempt, a "_comment" neither (as in "box", which
// FluidParams::parseBox checks); the top level ("simulator", "driver", "scene") is not checked, nor a scene that is not a box scene
// (the smoke sphere is read as upstream reads it), nor a missing or malformed object (its reader reports it). AirSolver's
// constructor calls it first, and air_run before it runs any scene
void CheckKnownKeys(const nlohmann::json& scene);

class AirSolver {
public:
    // a FluidEuler built as Run_FluidEuler builds one, without the Driver's loop. `scene` is a scene file's JSON: a box scene's
    // top-level keys are checked first (CheckKnownKeys, above), then its "driver" object is read as the Driver reads it
    // (DriverMetaData::Init; the CFL number), then the box scene's sheets (scene.box.sheets, src/air/sheets.h) are loaded, whose
    // band the tile-hash estimate counts, then its "scene" object initialises the FluidEuler (FluidEuler::init, as
    // FluidEulerInitializer::Apply), then the sheets are set as the solver's sheet (set_sheet), and the solids' mass balance is
    // checked on the initial grid. A bad scene throws Cirrus's std::string message, a json exception, std::invalid_argument for an
    // unknown key of a box scene's driver or scene object, or, for the sheets, the solids and the balance, std::runtime_error
    explicit AirSolver(const nlohmann::json& scene);
    ~AirSolver();
    AirSolver(const AirSolver&) = delete;
    AirSolver& operator=(const AirSolver&) = delete;

    // FluidEuler::CFL_Time of the scene's cfl on the current grid: the CFL step size of u^0 before the first step. Throws
    // std::logic_error after a failed begin_step (S2 section 8: every call but discard and restore)
    double initial_dt_cfl() const;
    // the air's floor (S2 section 4.5): the top of the z- side's layer, one cell of coarse_level (0.0625 m at coarse_level 1),
    // when that side is neumann (S3 and S4 put the contact plane there; the ledger's header prints it); quiet NaN when it
    // is open (no floor)
    double floor_z() const;
    // S7 section 5.1 (the step policy's inputs, at construction): the largest prescribed boundary speed, |inflow_velocity|, every
    // solid's |velocity|, every dryer's outlet speed U after its ramp and its intake speed U x intake_ratio (m/s); the top of the
    // domain's bottom coarse cell, whether that side is neumann or open (m: floor_z() without its NaN); the band's cell size
    // (mH0 / 2^fine_level, m); the driver's CFL number (DriverMetaData::cfl, Cirrus's default 1.0)
    double max_boundary_speed() const;
    double layer_top_z() const;
    double dx_band() const;
    double driver_cfl() const;
    // the scene's JSON with the defaults Cirrus filled in (DriverMetaData::Init, FluidEuler::init), as the Driver writes it to
    // config.json
    const nlohmann::json& config() const;
    // the scene's run settings (above)
    RunSettings run_settings() const;
    // the frame number the step's log lines carry ("frame N dt h", FluidEuler::AdvanceBegin) and write_frame_stats uses; the step
    // interface has no frames (0 until set); air_run sets it as the Driver does
    void set_frame(int frame);
    // logs/simulator_stat_NNNN.txt below the scene's output_base_dir for the frame set by set_frame, the timers and counts of the last
    // step (FluidEuler::WriteStatToFile, what the Driver's Output writes; tool/air_stats.py reads it)
    void write_frame_stats();
    // the sheet's topology, once (S2 section 8): n_triangles triangles of 3 vertex ids in [0, n_vertices) (host), and
    // optionally sigma_s per triangle (host, kg/m^2) for the walls' default Robin factor gamma = rho dx_b |tau| / sigma_s
    // (S2 section 4.1; without it gamma is 0, a closed wall). Throws std::logic_error when a sheet is set already (the
    // scene's), std::invalid_argument on a bad topology
    void set_sheet(int n_vertices, int n_triangles, const int* host_triangles, const double* host_sigma_s = nullptr);
    // the step from time t of size h, first half, without a sheet: FluidEuler::AdvanceBegin with the Driver's
    // current_time = t and dt = h, its adaptation as upstream's; then the tile-hash load of the new grid is checked
    // (walls.h, TileLoadCheck). With solids, the adaptation locks their tiles before every refine and coarsen pass
    // (MarkLockedTiles) and the solids' mass balance is checked after AdvanceBegin (std::runtime_error when it fails,
    // src/air/boundaries.h). Returns the new grid's leaf cells, the particles and the solids' faces next to the fluid; dx_band,
    // the band tiles, walls, components and pockets are 0 (no labelling: commit recentres as Cirrus does). Throws
    // std::logic_error when a sheet is set, and during a step (a begin_step whose commit or discard has not run). A begin_step
    // that throws after its checks leaves a failed step, whose state is half changed (the warm start's flags, and from a late
    // failure the ring's rotation and the particles' advection): begin_step, snapshot, commit, robin_solve, probe, warm_start_J,
    // walls, components, initial_dt_cfl, dump and ledger_row then throw std::logic_error "step N failed in begin_step: discard()
    // or restore() first" until discard() or restore() takes the run back to a snapshot taken before it
    StepInfo begin_step(double t, double h);
    // the same with the sheet at x^n (S2 section 3.2 steps 1-7): d_x, d_v (device, 3 doubles per vertex: positions and
    // velocities over the step) and d_known (device, 1 per vertex: 1 = held or prescribed). The sheet is copied to floats
    // with its triangle normals; the triangle lists are built at x^n with the dilation (band_cells + ceil(h |v|_max /
    // dx_b)) dx_b, dx_b the cell size of fine_level; the adaptation locks the band before every refine and coarsen pass;
    // between the coarsen and the P2G the new grid's wall bits and block indices are reset (walls.h, ClearStepWalls) and
    // its walls built (BuildWalls) into the side table's other array (the two swapped first: the previous grid keeps its slots for the
    // trace, S2 section 4.3 v0.5), and the tile-hash load is checked before every pass and after the adaptation; after
    // AdvanceBegin (its CalcCellTypesFromLeafs) the solids' mass balance is checked, as above, and the components are
    // labelled (label_components). The step's advection is the advection at walls (S2 section 4.7, src/air/wall_cross.cuh): a
    // particle whose step on the previous grid crosses the sheet's triangles at x^n is removed, a band face whose back-march
    // crosses a wall of its stage's chain grid takes a semi-Lagrangian value, the P2G skips the targets across a wall of the new
    // grid. Returns, besides the counts above, dx_b, the band tiles, the walls, the components, the pockets (components without
    // a DIRICHLET cell), in n_solid_faces also the sheet's solid faces, and the advection's three counters. The build's checks
    // and the load check throw std::runtime_error (walls.h); a sheet the solver does not have throws std::logic_error, and so
    // does a begin_step during a step or after a failed one, as above
    StepInfo begin_step(double t, double h, const double* d_x, const double* d_v, const uint8_t* d_known);
    // the second half without a sheet, FluidEuler::AdvanceCommit's statements (the projection, u^{n+1}, with the wall blocks,
    // which only the test hooks set without a sheet, and with the components when label_components ran: the residual of
    // each component whose recentre flag is set, every pocket, is recentred on its own, S2 section 4.4; then AdvanceCommitEnd),
    // with the committed x copied into channel 4 between the two (AIRDUMP2's xc, S2 section 4.10); then the time
    // advances by h, as the Driver's does after Advance. Returns the projection's solve (FluidEuler::mLastSolve) and
    // FluidEuler::CFL_Time of u^{n+1}, the CFL step size of the next step; the leak is 0. A step with a sheet commits
    // through commit(w_c, J_c): std::logic_error; so is a commit without a step in progress ("commit without begin_step", or
    // "a second commit" of a committed step, or a failed begin_step). A commit that throws leaves its step in progress
    CommitInfo commit();
    // One sweep's air step with the step's walls (S2 section 4.3, CM sections 5.1 step 2, 7.1, 7.2, 7.7), per wall in the order of
    // walls() (host doubles, SI): the air's datum sigma_air_f = sigma_tilde_f - (J_prev,mat,f + K_f) / beta_f (CM section 7.7: the
    // step's gauge terms of begin_step), written as u_f = tau_f sigma_air_f with the Robin factor gamma_f = rho kappa_f delta_f / A_f,
    // kappa_f = A_f^2 tau_f^2 / beta_f (beta_f > 0; +infinity closes the wall, sigma_air = sigma~); b = D u*; the recentring
    // groups (S2 section 4.4: components joined by their Robin walls; a group without an open component is recentred as one
    // unit); the solve from x = 0, then x's mean on each recentred group set to 0 (its constant is the operator's null
    // vector); the gauge readout J_x,f = rho tau_f A_f (x+ - x-), and out the step's pressure impulse J_f = J_x,f - J_prev,mat,f - K_f
    // and nu_f = sigma_tilde_f + J_f / beta_f, which equals the solve's own sigma_air_f + J_x,f / beta_f (checked to round-off:
    // std::logic_error otherwise) (J_out, nu_out may be nullptr), per component Q_P (the walls' tau sigma_air flux, the datum
    // written, and the solids', components()) and its mean of x, which is saved as the pockets' level for the commit (CM section
    // 5.5); info (may be nullptr) gets the solve. Nothing is applied to u: the call is repeatable, and two calls with the same
    // inputs give the same bits. Throws std::logic_error without a sheet or outside a step (before begin_step, after the commit,
    // after a failed begin_step), std::invalid_argument for a missing array, a beta not above 0 or a sigma_tilde not finite
    // S7 A11 (the plan's Task 10, P-R19): since Task 10 this host call is robin_solve_device (below) on an upload of sigma~ and beta, at
    // the tolerance 1e-6, with one packed readback (J and nu when asked for, the solve's words: one synchronisation); its input check
    // and its nu check are thrown at once as before
    void robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info);
    // S7 A11, section 9.2 (the plan's Task 10): robin_solve on device arrays (d_sigma, d_beta: one per wall of walls(); d_J, d_nu: out,
    // may be nullptr), without a synchronisation (with the CG graph; the loop CG of the legacy profile synchronises in its solve): the
    // datum, b, the recentring flags (the gammas downloaded only when the step has a pocket and more than one component: otherwise every
    // component is a group of its own for the flags' purpose), the solve at the relative tolerance tol, the readouts and the nu check by
    // kernels, each expression the host loops' (robin.h). The solve's SolveInfo goes into the step record's next Robin slot
    // (record_solves) and into its sweep words (robin_sweep_words_device); the input check (a beta not above 0, a sigma~ not finite)
    // and the nu check are deferred to the step's end, thrown there with robin_solve's messages. With a pocket the components' Q and
    // means are computed at the call (the commit's pocket level); without, components() computes them on demand from this solve's
    // datum and channel 0 (a call after the step's probe or commit reads their x). Throws as robin_solve for the call order and the
    // sheet, std::invalid_argument for warm not 0 or 1 or tol not above 0, std::logic_error for the step's 65th Robin solve
    // (kMaxRobinSolves). S7 phase 2 Task 3 (spec 7.3 (i), P-RB6, P-RB7): warm 1 starts the solve from x0 = channel 0, the step's last
    // Robin solve's x, or, when channel 0 holds none (the step's first Robin solve, or one after the probe), from the previous commit's x
    // sampled on the new grid (WarmSampleStartAsync: last's channel 4 times h / h_last at flowmap_stride 1; as it is at a phase above 0 of
    // a larger stride; 0 at a phase 0 or without a committed x); x0 scaled with b and its recentred groups' means removed (GMGSolver::
    // warmStart); the threshold stays rel^2 |b|^2 (a warm start never loosens a solve), and a warm start already below it runs no
    // iteration. warm 0 is the cold solve of 83a5db6 (bit for bit: the same kernels). The record's robin_tol[k] gets the solve's
    // tolerance, its warm_solves counts the warm ones
    void robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm);
    // S7 phase 2 Task 3 (spec 7.3 (ii), P-RB1, P-RB2): robin_solve_device at the tolerance *d_tol, a device double that the solve's start
    // reads (the coupled driver's per-sweep rule writes it on the device; no host round trip); d_tol null: std::invalid_argument. With the
    // loop CG (the legacy profile) the solve downloads it. The record's robin_tol[k] gets that tolerance, the per-solve warning reads it
    void robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm);
    // S7 phase 2 Task 3 (spec 7.3 (i), P-RB7; acceleration.robin_warm): commit_device (both its paths) starts its solve from the step's
    // last Robin solve's x when on and channel 0 holds it (no probe since); off by default. The host-array commit(w_c, J_c) and
    // robin_solve stay 83a5db6's cold solves at 1e-6 whatever this says (the tests that assert repeatability drive them)
    void set_robin_warm(bool on);
    // S7 phase 2 Task 3, test-only (the calibration, AERO_ROBIN_CALIBRATE; spec 7.3 (ii)'s "the same Robin problem is solved at 1e-6 too"):
    // the problem of the next robin_solve_device* (d_sigma, d_beta) solved cold at 1e-6 from x = 0 (the datum, the divergence, the
    // recentring flags, the solve, the recentring of x: robin_solve_device's statements), its nu (robin_solve_device's expressions, the bits
    // a cold robin_solve_device(..., 1e-6, 0) gives) into d_nu_ref (one per wall) and its iterations into *d_iters; channel 0 (its leaf
    // tiles saved and put back), the step record (its slots and count, the sweep words, the error words) and the step's Robin intervals as
    // they were. Throws as robin_solve_device for the call order, std::invalid_argument for a missing array
    void robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters);
    // S7 phase 2 Task 3 (P-RB19): the step's warm-started solves (its Robin solves and its commit) from a downloaded record (host_record:
    // step_record_bytes() bytes of step_record_device()), the coupled ledger's poisson_warm. Throws std::invalid_argument for a null record
    int record_warm_solves(const void* host_record) const;
    // the commit of a step with a sheet (S2 section 4.3, CM section 5.5): the pocket correction (Q_P of w_c with the solids',
    // G c = Q over the pockets, a sealed group's lowest pocket grounded, w_f -= c(c-) - c(c+); a sealed group's net flux
    // above 1e-9 x its A_W x its max |w| throws std::runtime_error "scene error: sealed group with net inflow"), the datum
    // u_f = w_c,f with the walls closed (gamma 0), b, every pocket recentred, the solve, each pocket's x shifted by a
    // constant to the mean the last robin_solve saved, the per-cell pressure impulse P = (x - xp) - h k into channel 5 (CM section
    // 7.7: on every INTERIOR leaf cell, xp the previous commit's x traced back, k = |u*|^2 / 2; src/air/robin.h, WriteGaugeField), the
    // gradient and the boundary conditions (u^{n+1}), J_c per wall, the step's pressure impulse J_c = J_x,c - J_prev,mat - K with the
    // gauge terms of begin_step (J_c_out, may be nullptr; also last_commit_J()), x copied into channel 4 (the gauge, AIRDUMP2's xc),
    // then the rest of Cirrus's step (FluidEuler::AdvanceCommitEnd) and the time advances by h. w_c: per wall of walls(), host
    // doubles (m/s). Returns the solve, CFL_Time of u^{n+1} and the leak h |Q_P| per pocket before the correction, summed and its
    // maximum. Throws std::logic_error "pocket level undefined: run robin_solve first" when the step has a pocket and no robin_solve
    // ran since begin_step, and as commit() without a step in progress. Without a sheet it is commit()
    CommitInfo commit(const double* w_c, double* J_c_out);
    // S7 section 9.2, D1, P-R19 (the plan's Task 16): the commit of a step with a sheet on device arrays and its end from a copy of the
    // record. commit_device(d_w_c, d_J_c): commit(w_c, J_c)'s statements on w_c downloaded (one copy and one synchronisation of the air's
    // stream: the pocket correction, the datum's values and the readouts are the host's, as commit's) and J_c uploaded into d_J_c (may be
    // nullptr; asynchronous, pinned staging), without read_step_record: the step stays in progress, its CommitInfo kept (the solve and
    // the leak; dt_cfl from the record at finish_step). finish_step(host_record): read_step_record on the caller's copy of the record
    // (step_record_bytes() bytes of step_record_device() copied after commit_device and synchronised: the driver's single readback of
    // the step), the step's first error thrown as the commit's read throws it (the step stays in progress), the ledger row filled, then
    // the step committed and its CommitInfo returned. Without a sheet commit_device is commit()'s statements without the read. Both
    // throw as commit for the call order; finish_step without a commit_device before it throws std::logic_error, and so does a
    // commit_device after one (a second commit).
    // S7 phase 2 Task 10 (the hand-off's addition, P-RB14): a step without a pocket (every component open) commits on the device instead,
    // without a synchronisation or a host read of its own (two exceptions, both Cirrus's: (a) UpdateDryerAreas, boundaries.cu, copies the
    // dryers' face counts to the host inside projectGradient's applyVelocityBC, the commit's step 3, for any scene with a box solid
    // (params.mBoxNumSolids > 0), not only one with a dryer; (b) under the legacy profile, and in the CG graph's debug-log or
    // crosscheck fallback, projectSolveAsync takes the synchronous mSolver.solve branch, FluidEuler.h:512-531): the same statements by
    // kernels, each expression the host's (robin.h's CommitDatumAsync,
    // CommitReadoutAsync, CommitSumsAsync; the same bits, test_air_commit_device), J_c copied into d_J_c on the air's stream, the
    // CommitInfo's solve and the ledger's commit_iters, J_norm and mom_tan in the step record (StepRecord::commit, commit_J_norm,
    // commit_mom, commit_on_device 1) read by finish_step, its leak 0, 0; its input check (a w_c not finite) deferred to finish_step with
    // commit's message (the step stays in progress); components()' Q and mean_x and last_commit_J() computed when asked. A step with a
    // pocket keeps the host path above (commit_on_device 0). finish_step throws std::logic_error when the record's commit_on_device is
    // not the path the commit took (a record copied before the commit's work)
    // S7 phase 2 Task 10 review, M3: a w_c that is not finite is found at finish_step, after the device commit has run: the air's state is
    // undefined after that throw; discard() restores it only with a snapshot (SnapshotPolicy::WhenNeeded may hold none)
    void commit_device(const double* d_w_c, double* d_J_c);
    CommitInfo finish_step(const void* host_record);
    // S7 phase 2 Task 10, test-only (air_test_hooks.h's ForceHostCommit): commit_device takes the host path for every step (off by default)
    void set_force_host_commit(bool on);
    // S7 phase 2 Task 5 (Task 10 review M2), test-only (air_test_hooks.h's SetCommitTriangleCount): the device commit's readout is given n_tri
    // triangles instead of the sheet's (n_tri >= 0), so that a wall with a larger triangle index fires kErrCommitTriangle; -1 restores
    void set_test_commit_triangles(int n_tri);
    // the warm start (S2 section 4.3, CM sections 5.6, 7.7), between begin_step and the step's commit or discard: per wall of walls(),
    // J0_f = rho tau_f A_f (P+ - P-) with P the previous commit's pressure impulse per cell (channel 5 of the previous grid) sampled at
    // the wall's two cell centres (the leaf there, 0 for a NEUMANN or DIRICHLET cell or none): the previous step's pressure impulse on
    // the current walls; all zeros when the previous step committed no P (the first step, a commit without a sheet). Throws
    // std::logic_error outside a step (before begin_step; after the commit, when the grid before the newest holds the P of the commit
    // before last, a step late for the last step's walls; after a discard or a restore that dropped the step) and after a failed
    // begin_step
    void warm_start_J(double* J0_out) const;
    // S7 A11, section 9.2 (the plan's Task 10): warm_start_J into the device array d_J0 (one per wall), by kernels, without a
    // synchronisation (zeros by a memset without a previous P); warm_start_J is it plus one readback. Throws as warm_start_J
    void warm_start_J_device(double* d_J0) const;
    // the flow-map phase of the step being built (CM section 7.7): FluidEuler's time_step_counter % flowmap_stride, the phase of the
    // step in progress between begin_step and its commit, and of the next step outside one (phase 0 reinitialises the flow map: the
    // gauge restarts and the material trace is skipped); the ledger's column phase. Throws std::logic_error after a failed begin_step
    // (S2 section 8: every call but discard and restore)
    int flowmap_phase() const;
    // the last commit's J_c per wall of its step (the step's pressure impulse, kg m/s, in the order of that step's walls(); empty
    // before the first commit with a sheet), as commit(w_c, J_c) returned it; restored by restore() with the snapshot. S7 phase 2 Task 10:
    // after a device commit it is downloaded at the first call (one synchronisation), and by snapshot(): under SnapshotPolicy::Always that
    // is one cudaMemcpy pair a step after every device commit (the default policy takes few snapshots)
    const std::vector<double>& last_commit_J() const;
    // The added-mass probe (S2 section 4.8, CM section 7.6), between begin_step and commit: for d = x, y, z, nu^(d)_f = n_f . e_d
    // (n_f the normal of the wall's triangle at x^n), the right-hand side b = C nu^(d), (C nu)_c = sum_f s_{c,f} A_f tau_f nu_f, built
    // from the walls alone (robin.h, WallOnlyRhs; not the divergence of the stored field) and 0 on the pockets' cells, the solve
    // L q^(d) = -C nu^(d) with the walls closed and no recentring (robin.h, SolveWallsClosed), x := 0 on the pockets' cells (CM 7.6:
    // the probe is restricted to the open components), and the readout (C^T q^(d))_f = rho tau_f A_f (x+ - x-) (the sign of J,
    // S2 section 4.3); then per wall of walls() m_a_out[f] = m_a,f = max(0, -sum_d nu^(d)_f (C^T q^(d))_f) (kg). A wall with a side
    // in a pocket gets the value of that mask (the pocket's side at x = 0; between two pockets 0): CM 7.6 keeps such a wall's
    // previous m_a, the caller's to carry. Returns the three solves, M_dd = -sum_f nu^(d)_f (C^T q^(d))_f, tr M_a and the sum of
    // m_a, which the step's ledger row keeps (probe, probe_iters, m_a_trace = the sum of m_a, m_a_heave = M_zz, probe_ms). The face
    // velocities (channels 6 to 8) and the step's Robin state (the saved levels, Q, the components' table) are left
    // as they are; channels 0 to 5 of the new grid are the solves' scratch, as for any solve. At most one probe per step (S2
    // section 8): a second one throws std::logic_error; so does a probe without a sheet, outside a step (before begin_step, after
    // the commit) and after a failed begin_step. m_a_out: one per wall (may be nullptr without walls)
    ProbeInfo probe(double* m_a_out);
    // S7 A13, section 9.2 (the plan's Task 10): the probe into the device array d_m_a (one per wall), its right-hand sides, solves (with
    // the CG graph: without the host's readback), readouts and sums by kernels; its three solves' SolveInfo, M and sum m_a go into the
    // step record (the ledger's probe columns at the step's end). probe is it plus one packed readback (m_a, the solves, the sums).
    // Throws as probe. S7 phase 2 Task 5b: on the solver's own stream under set_probe_stream(true) (below), d_m_a written there too
    void probe_device(double* d_m_a);
    // S7 phase 2 Task 5b (spec 7.5's measured option, acceleration.probe_stream; P-RB13): probe_device enqueues the probe on the solver's
    // own non-blocking stream (created at the first set_probe_stream(true), with two events), fenced in and out: the stream waits for an
    // event recorded on the air's per-thread stream after the grid's neighbour tiles are made current there (the probe reads the walls,
    // the grid's tiles, the normals and the components, all written on the per-thread stream by begin_step, which already orders after
    // the legacy stream's earlier work, P3), and records its end (the probe's interval, the ledger's probe_ms, is timed on the stream).
    // With the CG graph off, under the probe's crosscheck (kCheckRobinDevice, whose downloads read the host) or without walls, the probe
    // runs in place. Off by default; set_probe_stream joins an in-flight probe first
    void set_probe_stream(bool on);
    // the legacy stream and the air's per-thread stream wait for an in-flight probe of probe_device's (cudaStreamWaitEvent on its end, no
    // host wait); nothing when none is in flight: the caller's join before its own readers of d_m_a on its streams (the coupled driver's
    // carry fold on the legacy stream). The solver's calls that work on the device or read what the probe writes join first (begin_step,
    // begin_prescribed, step_prescribed, robin_solve, robin_solve_device, robin_solve_device_at, set_robin_warm, robin_reference_device,
    // commit, commit_device, finish_step, read_step_record, warm_start_J, warm_start_J_device, probe, probe_device, snapshot, restore,
    // discard, components, label_components, dump, walls, walls_device, last_commit_J, initial_dt_cfl, set_sheet, set_cg_graph,
    // set_multigrid, euler, robin_state); the exceptions are the two pointer getters step_record_device() and robin_sweep_words_device(), which launch nothing
    // and hand out pointers into data the probe writes: their callers (the driver, the tests) read through them only after a joined call
    // (S7 phase 2 Task 3, Task 5b's review M3). The probe writes the solver's GMGSolver scalars, record and graph (and air::Scratch()'s
    // slots 3 and 4, the arena's slot 0), the Robin state's sides, values, nu, C^T q, e, term and m_a, the step record's probe slots and
    // sums, and the newest grid's channels 0 to 5. The process's scratch (air::Scratch, air::Arena) is every solver's: another solver's work
    // between this probe and its join races with it (the coupled driver has one solver; test_air_probe orders its twins). The destructor
    // synchronises the stream before it destroys it and its events
    void join_probe_device();
    // one step of S2's own scenes (S2 section 3.2): begin_prescribed; with probe (may be nullptr), the probe (below) into *probe;
    // when the step has a pocket, one robin_solve with sigma_tilde = N v (per wall n_f . v at the crossing, the datum's own value) and
    // the walls' default beta_f = sigma_s A_f |tau_f| (sigma_s of the wall's sheet, which the scene requires of an interface sheet),
    // which defines the pockets' level; then commit(w_c = tau N v). Without sheets, begin_step(t, h) and commit() (no probe: *probe
    // keeps probed 0). Throws std::logic_error when the sheet came from set_sheet (its motion is the caller's)
    std::pair<StepInfo, CommitInfo> step_prescribed(double t, double h, ProbeInfo* probe = nullptr);
    // step_prescribed's first half: the scene's sheets at t and their velocity over the step, (x(t + h) - x(t)) / h
    // (src/air/sheets.h), uploaded and given to begin_step; their N v per wall is kept for step_prescribed (RobinState). A
    // caller (a test) may then run robin_solve and commit itself. Throws std::logic_error without the scene's sheets, and
    // during a step or after a failed begin_step (before it writes the sheet's state)
    StepInfo begin_prescribed(double t, double h);
    // S2 section 4.9 (P10): the snapshot of the air before a step, valid only before begin_step (during a step, and after a
    // failed begin_step until discard() or restore(), it throws std::logic_error naming the step: the failed step's state is
    // not one to go back to). No grid data: the particles' pos, start_time, impulse and matT (68 bytes each,
    // gathered into one device buffer and copied to pinned host memory in one cudaMemcpyAsync), the flow-map ring's order
    // and time steps, the flow-map phase (time_step_counter), the NFM query grid, the reseeding RNG and particle counter, the
    // dryers' discrete areas, the time, and the solver's step count and warm-start state (src/air/snapshot.h). The ring must
    // be full: it is filled lazily, the first flowmap_stride + 1 steps each appending a grid where a later step rotates it,
    // which the restore's rotation back would not undo, so a snapshot before step flowmap_stride + 2 throws std::logic_error
    // naming the call, the step and the ring. A second snapshot replaces the first. Its cost (ms, cudaEvents) is reported in
    // the next begin_step's StepInfo::snapshot_ms
    void snapshot();
    // back to the snapshot (S2 section 4.9): the ring rotated back by one when a step began since the snapshot (the newest
    // grid is then again the one the snapshot found, whose leaf velocities, dye, cell types with their wall bits and channel
    // 4, the committed x, no step writes; the spare's content is irrelevant: the next step re-adapts it from any topology),
    // the particles uploaded into the existing vector (its capacity kept), the host values, the RNG, the particle counter and
    // the solver's counters put back, and the step it undoes dropped: its walls (walls() is empty), its side table (the two
    // arrays of wall blocks swapped back: the dropped step built into the other one, so the newest grid's slots and block indices
    // are its own again, and the next step's trace reads them as the previous grid's, as the dropped step's did; S2 section 4.3
    // v0.5), its components and its saved levels. Valid after a snapshot within a step (which it ends), after a failed
    // begin_step (which it ends), or after the step's commit, and again after a redo of the step (the snapshot stays). Throws
    // std::logic_error "restore without snapshot"
    // without one, and when more than one begin_step ran since the snapshot or the last restore (a restore undoes one step:
    // the ring rotated back by one). Its cost is reported in the next begin_step's StepInfo::restore_ms
    void restore();
    // the end of a step without its commit (S2 section 8), or of a failed begin_step: restore() of the snapshot taken before
    // the step's begin_step, which drops the step's walls, side table, components and saved levels. Throws std::logic_error
    // outside a step (before begin_step, after the commit) and as restore() without a snapshot
    void discard();
    // the walls of the last begin_step, in canonical order (tile serial index, cell offset, axis), each with its pocket_side
    // from the labelling (1 when a side lies in a pocket), valid until the next begin_step (S2 section 8); none after a restore
    // or a discard that dropped the step. Throws std::logic_error after a failed begin_step (its walls are a build's half)
    WallList walls() const;
    // S7 section 9.2 (the plan's Task 10): walls() on the device (SheetWalls::d_walls, its bytes, uploaded at the labelling), their
    // count on the host; the same validity. Throws as walls()
    DeviceWallList walls_device() const;
    // the components of the newest grid (S2 sections 4.4, 8): the last begin_step's with a sheet (or label_components'),
    // none after a begin_step without a sheet. Copies the first min(n, max) of them to out (host) and returns n. Per
    // component its cells, open (1: it has a DIRICHLET cell), A_W (the walls with exactly one side in it) and
    // area_internal (the walls with both sides in it), and Q (the walls' and the solids' outward flux, m^3/s) and mean_x
    // (the mean of x over its cells) of the last robin_solve, or of the commit after it (Q after the pocket correction,
    // the mean after the level shift); 0 after begin_step. The open components come first (src/air/components.h). Throws
    // std::logic_error after a failed begin_step
    int components(Component* out, int max) const;
    // labels the newest grid's components now (LabelComponents, then BuildComponentTable with the walls of the last
    // build, none without a sheet, each wall's pocket_side from its two components, and the solids' flux per component,
    // ComponentSolidFlux) and makes commit recentre per component; a Robin solve's saved level is dropped. begin_step with
    // a sheet calls it, and the test hooks on a grid without a sheet (air_test_hooks.h)
    void label_components();
    // the current grid as a dump file (src/air/air_dump.h) in format 1 (AIRDUMP1, air::WriteDump) or 2 (AIRDUMP2, air::WriteDump2,
    // with the channel xc: channel 4 when the grid holds its committed x, after a commit; 0 before the first commit and during a
    // step); format 0 is the scene's dump_format. Throws std::invalid_argument for another format, std::runtime_error when the
    // file cannot be written, std::logic_error after a failed begin_step (a dump outside a step, or during one, is allowed)
    void dump(const std::string& path, int format = 0) const;
    // The ledger (S2 section 4.10, src/air/air_ledger.h): the row of the last committed step appended to the CSV file at path (its
    // header lines first when the file does not exist or is empty) through one buffered stream per run (S7 A14, LedgerWriter: the
    // bytes reach the file at flush_ledger(), which the runner calls every frame, at exit and on an error, and at the solver's
    // destruction). Throws std::logic_error when no step is committed since the
    // last begin_step (during a step, after a restore or a discard that dropped it, before the first step), std::runtime_error when
    // the file cannot be written
    void ledger_row(const std::string& path) const;
    // S7 A14: the ledger's buffered rows written out (std::runtime_error when the write fails); nothing when no row was appended
    void flush_ledger();
    // the row of the last committed step (the step in progress's so far during a step) and the ledger's header lines' values. The
    // stage times, max_speed and n_locked_tiles of a row are filled at its step's commit (the record's read, S7 P2): 0 during the step
    const LedgerRow& ledger_values() const;
    LedgerHeader ledger_header() const;
    // S7 P2, A2, A12 (the plan's Task 5): the step's one packed readback of the air's device record (air_step_record.h) and the one
    // synchronisation of the step's end, called at the end of both commits until Task 16 moves it into the driver's packed readback:
    // the record copied to pinned host memory, the stream synchronised, the step's first error (by kind order) thrown as
    // std::logic_error with the message the synchronous check gave, then the ledger row's stage times (Cirrus's from the stage marks,
    // the solver's from its intervals), max_speed and n_locked_tiles filled from it
    void read_step_record();
    // the last commit's dt_cfl (CommitInfo::dt_cfl: CFL_Time's expression on the record's max_speed), 0 before the first
    double last_dt_cfl() const;
    // S7 A15 (the plan's Task 11): the step limit's counts of the last committed step (air_types.h; the record's five counters, read with
    // the commit's read_step_record, and the step's particles_removed_at_walls); zeros before the first commit
    StepLimitCounts step_limit_counts() const;
    // S7 P5: logging.timing: every stage mark and interval event synchronises the device when on (the CPU timers' behaviour, for
    // diagnosis); off by default
    void set_sync_timers(bool on);
    // S7 A4 (acceleration.air_cg_graph; the plan's Task 7): every solve of the solver (the Robin solves', the probe's, the commit's) runs
    // the CG as a captured graph with the stop on the device when on (GMGSolver::use_graph: x and the iterations the loop's bit for bit,
    // one synchronisation a solve), the loop CG (83a5db6's) when off, the default; the ledger's cg_graph column says which
    void set_cg_graph(bool on);
    // S7 phase 2 Task 5 (spec 7.5, acceleration.probe_tol): the relative tolerance of the probe's three closed-wall solves, 1e-6 by
    // default (83a5db6's); std::invalid_argument naming probe_tol outside (0, 1e-2]
    void set_probe_tol(double tol);
    // S7 phase 2 Task 4 (spec 7.3 (iii), P-RB10; acceleration.mg_level_iters, mg_cycle, mg_coarsest_iters): the multigrid preconditioner of
    // every solve of the solver (the Robin solves', the commit's, the probe's): level_iters red-black pairs a level, the cycle 0 V or 1 W
    // (P-RB11's two-pass W-cycle), coarsest_iters sweeps on the coarsest level (two halves); 1, 0, 10 by default (83a5db6's). Joins an
    // in-flight probe first; std::invalid_argument naming the setting for level_iters < 1, a cycle not 0 or 1, coarsest_iters odd or < 2
    // (nothing set then). A change of the cycle or the counts rebuilds the CG graph at the next solve (the body's topology)
    void set_multigrid(int level_iters, int cycle, int coarsest_iters);
    // S7 P-R11: the test-only crosschecks' flags and counts (air_crosscheck.h); kCheckCgGraph runs the loop and the graph on every solve
    Crosscheck& crosscheck();
    // S7 A10 (the plan's Task 9): the most passes of the component labelling, 1,000 by default; a labelling stopped there with a key still
    // changing throws at the step's end (section 11.2 mode 2). Test-only below the default (air_test_hooks.h's SetLabellingCap); throws
    // std::invalid_argument for fewer than 1 pass
    void set_labelling_cap(int passes);
    // S7 Task 10 (folded from Task 9's review, M-5): the labelling's passes as the device graph (on, the default: Task 9's A10) or as
    // 83a5db6's host loop (off: the coupled driver's legacy profile, so that a legacy row is 83a5db6's paths, spec section 3.6); the same
    // labels, pass count, cap and record words either way; StepInfo::labelling_graph says which ran
    void set_labelling_graph(bool on);
    // the step's device record and its size (S7 section 9.2's step_record_device: the driver's single readback from Task 16 on)
    const void* step_record_device() const;
    std::size_t step_record_bytes() const;
    // S7 D1, P-R22 (the plan's Task 10): the record's copy of the last Robin solve's words (StepRecord::last_robin), a pointer stable for
    // the solver's life (the driver copies sizeof(RobinSweepWords) bytes of it with each sweep's readback, Task 16)
    const RobinSweepWords* robin_sweep_words_device() const;
    // S7 P-R19 (the plan's Task 10): the step's Robin solves in call order from a downloaded record (host_record: step_record_bytes() bytes
    // of step_record_device()), the first min(count, cap) into out; returns the count, the solver's own count of the step's Robin solves.
    // Throws std::invalid_argument for a null host_record, or a null out with cap > 0
    int record_solves(const void* host_record, SolveInfo* out, int cap) const;
    // the grids of the flow-map ring (FluidEuler::grid_ptrs): 1 after construction, one more per step until
    // flowmap_stride + 2, which it keeps (S2 section 4.9)
    int ring_size() const;
    // the FluidEuler, for the .cu files of air; a translation unit outside air cannot use it (it cannot include
    // FluidEuler.h)
    FluidEuler& euler();
    // the side table's device array of wall blocks (S2 section 4.1): block i holds the wall slots of the newest grid's
    // tiles whose PoissonTile::mWallBlock is i. Empty at construction; the wall build grows it with a Warn
    // (WallBlockArray::reserve). The previous grid's slots are in a second array (S2 section 4.3 v0.5): each begin_step with a
    // sheet swaps the two before its build, and restore and discard swap them back. For the .cu files of air, as euler()
    WallBlockArray& wall_blocks();
    // the sheet's device state, the lists and the last build (walls.h), nullptr without a sheet; for the .cu files of air
    SheetWalls* sheet_walls();
    // the tile-hash load check (walls.h), with its test-only capacity override; for the .cu files of air
    TileLoadCheck& tile_load_check();
    // the newest grid's component index and table (components.h), nullptr when it has none; for the .cu files of air
    ComponentIndex* component_index();
    ComponentTable* component_table();
    // the step's walls on the device and the state of its Robin solves and commit (robin.h); for the .cu files of air
    RobinState* robin_state();
    // the solids' last mass balance and the number of checks (boundaries.h); for the .cu files of air
    SolidState* solid_state();

private:
    // how the last step ended (S2 section 8's call order; the messages of the checks): none yet (or the step in progress),
    // committed, dropped by a restore or discard, or failed (its begin_step threw after its checks)
    enum StepEnd : int { kStepEndNone = 0, kStepEndCommitted = 1, kStepEndDropped = 2, kStepEndFailed = 3 };
    // after a failed begin_step: std::logic_error "AirSolver::call: step N failed in begin_step: discard() or restore() first"
    void check_not_failed(const char* call) const;
    // the call-order check of a call that starts a step (begin_step, begin_prescribed): no step in progress, none failed
    void check_not_in_step(const char* call) const;
    // the start of a step, both begin_step overloads: that check, the step count, the steps since the snapshot
    void start_step();
    // the call-order check of a call that needs a step in progress (commit, robin_solve, discard; discard also ends a failed
    // step, the others refuse it)
    void check_in_step(const char* call) const;
    // restore() for call (restore or discard), and the state of the step it drops. A restore that drops a step whose commit did not
    // read the step's record (S7 A2, the review's M-1) reads it before drop_step (which clears the walls a message names: Task 5's
    // re-review, N1) and throws the step's first error last, after the restore is complete, as the commit's read does, so that no error
    // word is lost; a commit that threw at its read leaves its step in progress, and the discard after it does not throw the same
    // error again (mRecordRead)
    void restore_snapshot(const char* call);
    void drop_step();
    // the copy, the synchronisation and ThrowStepError of read_step_record, without the row: step_record_error returns the step's first
    // error (nullptr for none), check_step_record throws it
    std::exception_ptr step_record_error();
    void check_step_record();
    // S7 Task 16: the two commits' statements before their read (the CommitInfo without dt_cfl), the record's read into the ledger row
    // after the copy (read_step_record's second part), and the step's end after the read (dt_cfl from the record, the step committed)
    CommitInfo commit_body();
    // S7 phase 2 Task 3: warm, the solve started from the step's last Robin solve's x (commit_device's host path under set_robin_warm; the
    // host API commit(w_c, J_c) passes false, P-RB7)
    CommitInfo commit_body(const double* w_c, double* J_c_out, bool warm = false);
    void fill_row_from_record();
    CommitInfo commit_end(CommitInfo info);
    // S7 A11, A13 (the plan's Task 10): the device path. The Robin call's checks after the call order (warm, tol, the gauge terms, the
    // step's count of Robin solves); the Robin solve's statements on the device, into the step's next slot (its index returned), with the
    // CG graph without a synchronisation; the warm start's and the probe's statements on the device; their crosschecks against 83a5db6's
    // host loops on downloads of the same inputs (kCheckRobinDevice, test-only); the components' Q and means of a Robin solve without a
    // pocket, on demand (components())
    // S7 phase 2 Task 3: warm 0 or 1; a host tolerance (d_tol null) above 0
    void check_robin_call(const char* call, double tol, const double* d_tol, int warm) const;
    // defer_nu (fix round B): the nu check's failure into the step's error word (the device call) or only into the sweep words, which
    // the host call throws at once (RobinReadoutAsync). S7 phase 2 Task 3: d_tol, the tolerance as a device double (tol unused then);
    // warm 1, the warm start (sweep 0's sampled start when channel 0 holds no Robin solve's x)
    int robin_enqueue(const double* d_sigma, const double* d_beta, double tol, const double* d_tol, int warm, bool defer_nu);
    // S7 phase 2 Task 3: robin_solve_device and robin_solve_device_at's common body (d_tol null: the host tolerance tol)
    void robin_device(const char* call, const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, const double* d_tol,
                      int warm);
    // S7 phase 2 Task 3 (P-RB6): sweep 0's sampled start into channel 0 (WarmSampleStartAsync with the ring's previous grid and the step's s)
    void sample_warm_start();
    void warm_start_enqueue(double* d_J0) const;
    // S7 phase 2 Task 5b: the probe's launches on stream (the per-thread stream in place, the solver's own under set_probe_stream)
    void probe_enqueue(CUstream_st* stream);
    // S7 phase 2 Task 5b: join_probe_device's statements, for the const calls too
    void join_probe() const;
    void crosscheck_robin(const double* d_sigma, const double* d_beta, int slot, bool on_device);
    void crosscheck_warm_start(const double* d_J0) const;
    void components_on_demand() const;
    // S7 phase 2 Task 10 (the hand-off's addition, P-RB14, P-RB15): commit(w_c, J_c)'s statements for a step without a pocket on the
    // device (commit_device's device path; its CommitInfo's solve and leak at finish_step), and its crosscheck against 83a5db6's host
    // statements on downloads of the same w_c, sides and normals (kCheckCommitDevice, test-only)
    CommitInfo commit_device_body(const double* d_w_c, double* d_J_c);
    void crosscheck_commit();

    nlohmann::json mConfig;                  // the scene's JSON, with the defaults Cirrus fills in
    std::unique_ptr<FluidEuler> mFluid;
    std::unique_ptr<DriverMetaData> mMeta;   // the time, the step size and the CFL number, where the Driver keeps them
    std::unique_ptr<WallBlockArray> mWallBlocks;      // the newest grid's side table (wall_blocks())
    std::unique_ptr<WallBlockArray> mLastWallBlocks;  // the previous grid's, for the gauge's material trace (swapped per step with a sheet)
    std::unique_ptr<SheetSet> mSceneSheets;  // the scene's sheets and motions (step_prescribed), nullptr without
    std::unique_ptr<SheetWalls> mSheet;      // the sheet (set_sheet), nullptr without
    std::unique_ptr<TileLoadCheck> mLoadCheck;
    std::unique_ptr<ComponentIndex> mComponents;     // the newest grid's components when mHasComponents
    std::unique_ptr<ComponentTable> mComponentTable;
    std::unique_ptr<RobinState> mRobin;      // the step's walls on the device, the saved levels, the committed x_c (robin.h)
    std::unique_ptr<SolidState> mSolids;     // the solids' mass-balance checks (boundaries.h)
    bool mHasComponents = false;             // label_components ran on the newest grid (a begin_step clears it)
    int mSteps = 0;                          // begin_step calls, which the messages of the checks count from 1
    bool mInStep = false;                    // a begin_step succeeded and its commit or discard has not run
    int mStepEnd = kStepEndNone;             // how the last step ended
    std::unique_ptr<SolverSnapshot> mSnapshot;   // the last snapshot, nullptr before the first (src/air/snapshot.h)
    double mSnapshotMs = 0, mRestoreMs = 0;  // the snapshots' and the restores' cost since the last begin_step (StepInfo)
    bool mProbed = false;                    // the step in progress ran its probe (at most one per step)
    LedgerRow mRow;                          // the ledger row of the step in progress, then of the last committed step
    // S7 (the plan's Task 5): the step's device record and its pinned host copy (read_step_record), allocated once; the solver's
    // interval events (the wall build, the labelling, the Robin solves, the probe, the commit, the gauge passes: the ledger's ms
    // columns); the ledger's buffered writer (A14; ledger_row is const); the crosschecks' counts; the last commit's dt_cfl
    StepRecord* mRecordDevice = nullptr;
    StepRecord* mRecordHost = nullptr;
    std::unique_ptr<IntervalEvents> mIntervals;
    mutable LedgerWriter mLedgerWriter;
    mutable Crosscheck mCrosscheck;          // mutable: the const warm start's crosscheck counts into it (S7 Task 10)
    int mLabellingCap = 1000;                // S7 A10: copied into the component index's pass_cap at each labelling
    bool mLabellingGraph = true;             // S7 Task 10 (Task 9's review M-5): copied into the index's use_graph at each labelling
    long long mGrowthCallsSeen = 0;          // S7 Task 9 (Task 8's review M-4): the growth tally's calls at the previous row (growth_calls)
    double mLastDtCfl = 0;
    StepLimitCounts mStepLimitCounts;        // S7 A15 (Task 11): the last committed step's (step_limit_counts)
    bool mRecordRead = false;                // the step in progress's record was read (the commit's read, or check_step_record's)
    // S7 A11, A13 (the plan's Task 10): the step's Robin solves (their slots in the record), those whose slot a host call read at once
    // (bit k: its warning given there, not again at the step's end), each one's host tolerance (S7 phase 2 Task 3: NaN for a device
    // tolerance; the warning reads the record's robin_tol[k], the tolerance each start read), and whether the step's probe ran with walls
    // (the ledger's probe columns from the record)
    int mRobinSolves = 0;
    unsigned long long mRobinHostRead = 0;
    double mRobinTol[kMaxRobinSolves] = {};
    bool mProbeWalls = false;
    double mProbeTol = 1e-6;   // S7 phase 2 Task 5: the probe's solves' tolerance
    bool mCommitWarm = false;   // S7 phase 2 Task 3: set_robin_warm (commit_device's warm start)
    // S7 phase 2 Task 5b: the probe's own non-blocking stream and its fences' two events (created at the first set_probe_stream(true);
    // cudaStream_t and cudaEvent_t without the CUDA runtime's header), whether probe_device enqueues there, and whether a probe of
    // probe_device's is in flight on it (mutable: the const calls join)
    CUstream_st* mProbeStream = nullptr;
    CUevent_st* mProbeReady = nullptr;
    CUevent_st* mProbeDone = nullptr;
    bool mProbeStreamOn = false;
    mutable bool mProbeInFlight = false;
    // S7 Task 16 (commit_device, finish_step): the commit's pinned staging (w_c down, J_c up: 2 n doubles, grown and noted), and the
    // CommitInfo a commit_device keeps for its finish_step
    double* mCommitStage = nullptr;
    size_t mCommitStageCap = 0;
    CommitInfo mPendingCommit;
    bool mCommitPending = false;
    // S7 phase 2 Task 10: the step's commit_device took the device path (finish_step checks the record's word against it), and the
    // test hook's ForceHostCommit
    bool mCommitOnDevice = false;
    bool mForceHostCommit = false;
    int mTestCommitTriangles = -1;   // S7 phase 2 Task 10 review M2, test-only: the sheet's triangle count CommitReadoutAsync is given (-1: the true one)
};

}  // namespace air
