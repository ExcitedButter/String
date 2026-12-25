// air::Air, the air solver's facade that S3 includes (doc/aero-s2-spec.md section 8, P15; CM section 13.2): air::AirSolver
// (air_solver.h) behind a private implementation pointer, with the plain structs of air_types.h. C++17, and it includes nothing but
// air_types.h (the standard library): no Cirrus header, so that S3's C++20 translation units may include it (design spec section 7;
// test_air_facade_cxx20 compiles it as C++20). The target air_facade (src/air/CMakeLists.txt) links air PRIVATE: a consumer links
// air but inherits none of its include directories or compile options.
//
// SI units on both sides (J in kg m/s, nu and sigma_tilde in m/s, beta and m_a in kg; CM section 1.4). J is the step's pressure
// impulse per wall (CM section 7.7, S2 section 4.3 v0.4: the solver converts the flow map's gauge; src/air/README.md, The gauge). The
// per-wall arrays are host doubles, one per wall in the order of walls(); the sheet's per-vertex arrays are device pointers (the shell
// keeps them on the device): the solver makes its own float copies of the positions and accumulates J in double.
//
// The contract (S2 section 8): begin_step, then any number of robin_solve and at most one probe, then exactly one commit or discard;
// walls() and components() hold the step's between them (and the last step's until the next begin_step; none after a discard, or
// after a restore that drops a step: a restore with no step begun since the snapshot keeps them); warm_start_J reads the previous
// commit, between begin_step and the step's commit or discard (outside a step it throws); snapshot is valid only before begin_step
// and only once the flow-map ring is full (after flowmap_stride + 1 steps). A call out of that order throws std::logic_error naming
// the call ("AirSolver::commit: step 3 is committed already (a second commit)"), and restore() or discard() without a snapshot throws
// std::logic_error "restore without snapshot". A begin_step that throws after its call-order checks leaves a failed step: until
// discard() or restore() takes the run back to the snapshot taken before it, every other call throws std::logic_error ("step N
// failed in begin_step: discard() or restore() first"), so S3 snapshots before every begin_step it may need to undo. A null pointer
// in the SheetState is refused before the step begins (std::invalid_argument; no failed step); a missing array or a bad value is
// std::invalid_argument, and so is an unknown key of the box scene's "driver" or "scene" object (S2 section 4.12, checked before
// anything is built) or a scene.box.sheets. Every error is a std::exception: any other scene error or a failure inside the solver is
// std::runtime_error (Cirrus throws its errors as a std::string, which the facade rethrows as std::runtime_error with the same
// message), or nlohmann's json exception for a text that is not JSON, a missing object or a value of the wrong type.
#pragma once
#include "air_types.h"

namespace air {

// the box scene: a scene file's JSON as text ("driver", "scene" with "test": "box", "simulator"; src/air/README.md), with its solids
// and seed regions and without "sheets" (refused): S3's sheet comes through set_sheet
struct SceneDesc {
    const char* json_text = nullptr;
};

class Air {
public:
    explicit Air(const SceneDesc&);                       // builds the grid, solids, band parameters
    ~Air();
    Air(const Air&) = delete;
    Air& operator=(const Air&) = delete;
    void set_sheet(const SheetMesh&);                      // once (topology); S3's shell mesh
    double initial_dt_cfl() const;                         // from u^0 (S3 caps it with its h0)
    // S7 section 5.1 (S7 plan P-R6), the step policy's inputs: the largest prescribed boundary speed (m/s: |inflow|, the solids'
    // speeds, the dryers' U and U x intake_ratio); the top of the domain's bottom coarse cell, neumann or open (m); the band's cell
    // size mH0 / 2^fine_level (m); the driver's CFL number (air.driver.cfl, Cirrus's default 1.0)
    double max_boundary_speed() const; double floor_z() const; double dx_band() const; double driver_cfl() const;
    StepInfo begin_step(double t, double h, const SheetState& at_tn);   // section 3.2 steps 1-7 -> u*, walls, components
    // S7 section 9.2 (the plan's Task 10): h_band, the band's motion horizon (section 8.1.5), passed through and unused in phase 1 (the band
    // moves over h; phase 3b's window passes its own); the three-argument call is this one with h_band = h
    StepInfo begin_step(double t, double h, const SheetState& at_tn, double h_band);
    WallList walls() const;                                 // frozen for the step (CM section 5.8 line 1); host_walls points into the
                                                            // solver until the next begin_step, discard or restore
    int components(Component* out, int max) const;          // returns the count; copies the first min(count, max) to out (host)
    // CM section 5.1 step 2; repeatable: two calls with the same inputs give the same bits. J_out, nu_out and info may be nullptr
    void robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info);
    void probe(double* m_a_out);                            // CM section 7.6, three wall-only solves on open components; before commit
    void warm_start_J(double* J0_out) const;                // all walls: rho tau A (P jump) sampled on the previous grid, CM sections 5.6, 7.7
    int flowmap_phase() const;                              // the flow-map phase of the step being built (CM section 7.7, S2 P16): the step in
                                                            // progress's between begin_step and its commit, the next step's outside one
    CommitInfo commit(const double* w_c, double* J_c_out);  // CM section 5.5; J_c per wall for S3's ledger (J_c_out may be nullptr)
    void snapshot(); void restore();                        // section 4.9
    void discard();                                         // restore + drop the step's walls
    void dump(const char* path) const; void ledger_row(const char* csv_path) const;   // the scene's dump_format; the ledger's row
    // S7 A14: the ledger's rows are buffered in one stream per run; flush_ledger writes them out (the runner: every frame, at exit,
    // on an error; the solver's destruction flushes too). S7 P5: set_sync_timers(true) makes every stage mark and interval event
    // synchronise the device (logging.timing, for diagnosis)
    void flush_ledger(); void set_sync_timers(bool on);
    // S7 A4 (acceleration.air_cg_graph): the solves' CG as a captured graph with the stop on the device (on) or the loop (off, the default)
    void set_cg_graph(bool on);
    void set_probe_tol(double tol);   // S7 phase 2 Task 5 (acceleration.probe_tol): the probe's three solves' relative tolerance
    // S7 phase 2 Task 4 (acceleration.mg_level_iters, mg_cycle, mg_coarsest_iters; spec 7.3 (iii)): every solve's multigrid preconditioner,
    // level_iters red-black pairs a level, the cycle 0 V or 1 W, coarsest_iters sweeps on the coarsest level (1, 0, 10 by default, 83a5db6's);
    // std::invalid_argument naming the setting for level_iters < 1, a cycle not 0 or 1, coarsest_iters odd or < 2
    void set_multigrid(int level_iters, int cycle, int coarsest_iters);
    // S7 Task 10 (folded from Task 9's review, M-5): the labelling's passes as the device graph (on, the default) or 83a5db6's host loop
    // (off: the legacy profile); the same labels either way
    void set_labelling_graph(bool on);
    // S7 section 9.2, A11, A13 (the plan's Task 10): the device calls, beside the host-array calls above (which are now these plus one
    // upload and one packed readback each, as the mock air, the tests and air_run use them). Device pointers, one double per wall of
    // walls(); no synchronisation with the CG graph (set_cg_graph). walls_device: the step's walls on the device, walls()'s bytes and
    // count, as long as walls() is valid. robin_solve_device: robin_solve on device arrays at the relative tolerance tol (> 0; the host
    // call's is 1e-6), warm 0 or 1 (S7 phase 2 Task 3, below: std::invalid_argument otherwise, and for tol <= 0); d_J, d_nu may be nullptr;
    // its iterations, residual and convergence go into the step's record (record_solves, robin_sweep_words_device), and its input and nu
    // checks are thrown at the step's end (the commit) with robin_solve's messages; at most 64 a step (std::logic_error). warm_start_J_device,
    // probe_device: warm_start_J and probe into device arrays (probe's sums go into the step's record and ledger row)
    DeviceWallList walls_device() const;
    void robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm);
    void warm_start_J_device(double* d_J0) const;
    void probe_device(double* d_m_a);
    // S7 phase 2 Task 3 (spec 7.3 (i), (ii); air_solver.h): robin_solve_device's warm 1 is the warm start (x0 the step's last Robin solve's
    // x, or the previous commit's x sampled on the new grid; warm 0 the cold solve; other values refused); robin_solve_device_at, the
    // tolerance a device double (*d_tol, read by the solve's start; d_tol null refused, std::invalid_argument); set_robin_warm, commit_device
    // from the step's last Robin solve's x (acceleration.robin_warm; the host-array calls stay cold); robin_reference_device, test-only (the
    // calibration's): the same problem cold at 1e-6, its nu into d_nu_ref and its iterations into *d_iters, the step as it was;
    // record_warm_solves, the step's warm-started solves from a downloaded record
    void robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm);
    void set_robin_warm(bool on);
    void robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters);
    int record_warm_solves(const void* host_record) const;
    // S7 phase 2 Task 5b (spec 7.5's measured option, acceleration.probe_stream): probe_device on the air's own non-blocking stream
    // (with the CG graph; in place otherwise), fenced in after the air's begin_step work; join_probe_device makes the legacy stream and
    // the air's stream wait for its end (no host wait), and every other call of the air joins first (air_solver.h)
    void set_probe_stream(bool on);
    void join_probe_device();
    // S7 P-R19: the step's device record (the driver's single readback from Task 16 on) and its size; the record's copy of the last Robin
    // solve's words (D1, P-R22: stable for the solver's life, copied by the driver with each sweep's readback); the step's Robin solves in
    // call order from a downloaded record (host_record: step_record_bytes() bytes), the first min(count, cap) into out, the count returned
    const void* step_record_device() const;
    std::size_t step_record_bytes() const;
    const RobinSweepWords* robin_sweep_words_device() const;
    int record_solves(const void* host_record, SolveInfo* out, int cap) const;
    // S7 A15 (the plan's Task 11): the step limit's counts of the last committed step (air_types.h's StepLimitCounts; zeros before the first)
    StepLimitCounts step_limit_counts() const;
    // S7 section 9.2, D1, P-R19 (the plan's Task 16): commit on device arrays (d_w_c one per wall of walls(), J_c into d_J_c, which may
    // be nullptr) without the step record's read, and the step's end from the driver's copy of the record (host_record:
    // step_record_bytes() bytes of step_record_device(), copied after commit_device and synchronised): the record's errors thrown as the
    // commit's read throws them, the ledger row filled, the CommitInfo returned. commit(w_c, J_c) is the two with the read between them.
    // finish_step without a commit_device before it throws std::logic_error
    void commit_device(const double* d_w_c, double* d_J_c);
    CommitInfo finish_step(const void* host_record);
private:
    struct Impl; Impl* impl_;
};

}  // namespace air
