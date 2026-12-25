#pragma once
// The air as the coupled step sees it (S3 §4.1, P7): the abstract AirModel that AeroSimulator's sweep loop drives, and the
// plain structs of its interface. Names, argument order and semantics mirror S2's facade air::Air as built (src/air/air_facade.h
// on dev, S2 §8), and the structs mirror src/air/air_types.h field for field, so that the facade's adapter (S3 Task 6) passes
// every call through. This header includes nothing of src/air: the driver builds and is tested without the air library, against
// MockAir (mock_air.h).
//
// SI units on both sides (CM §1.4): J in kg m/s per wall (the step's pressure impulse, nothing cumulative), nu and sigma_tilde
// in m/s, beta and m_a in kg. The per-wall arrays are host doubles, one per wall in the order of walls(); the sheet's per-vertex
// arrays are device pointers.
//
// The contract (S2 §8): begin_step, then any number of robin_solve and at most one probe, then exactly one commit or discard.
// walls() holds the step's list from begin_step until the next begin_step, discard or restore; warm_start_J reads the previous
// commit, after begin_step; snapshot() is valid only before begin_step (the facade: and only once its flow-map ring is full);
// restore() and discard() need a snapshot. Every error is a std::exception (std::logic_error for the call order,
// std::invalid_argument for bad inputs, std::runtime_error for a failure inside the solver).
// S7 section 9.2 (the plan's Task 10): the device calls beside the host-array ones (walls_device, robin_solve_device,
// warm_start_J_device, probe_device; the step's device record and the last Robin solve's words; record_solves), virtual with defaults
// in air_model.cu that download, call the host version and upload (MockAir uses them; FacadeAir forwards to the facade's own), and
// begin_step with the band's motion horizon h_band (the virtual; the three-argument call passes h).
#include <cstddef>
#include <cstdint>
#include <vector>

namespace couple {

// the sheet's topology, set once: n_triangles triangles of 3 vertex indices in [0, n_vertices) (host)
struct SheetMesh {
    int n_vertices = 0;
    int n_triangles = 0;
    const int* triangles = nullptr;
};

// the sheet at the start of a step (device arrays over the n_vertices of SheetMesh)
struct SheetState {
    const double* d_x = nullptr;       // 3 per vertex: x^n
    const double* d_v = nullptr;       // 3 per vertex: the free vertices' v^n, the known vertices' scripted velocity
    const uint8_t* d_known = nullptr;  // 1 per vertex: 1 = held or prescribed
};

// a wall: the lower face along `axis` of cell `cell` of tile `tile`, crossed by triangle `triangle` (an index into SheetMesh)
// at the barycentric weights `b`; tau = e_axis . n_t and area = A_f; pocket_side 1 when a side of the face lies in a pocket
// (the probe masks m_a there and the caller carries the wall's previous value)
struct Wall {
    int tile = 0, cell = 0, axis = 0, triangle = 0;
    double b[3] = {0, 0, 0};
    double tau = 0, area = 0;
    int pocket_side = 0;
};

// the step's walls; every per-wall array of the interface follows this order
struct WallList {
    int n = 0;
    const Wall* host_walls = nullptr;
};

// S7 section 9.2: the step's walls on the device, walls()'s order and bytes (one Wall a wall), their count on the host
struct DeviceWallList {
    int n = 0;
    const Wall* d_walls = nullptr;
};

// a connected component of fluid cells: open = 1 when it has a Dirichlet cell (else a pocket)
struct Component {
    int cells = 0, open = 0;
    double area_W = 0, area_internal = 0, Q = 0, mean_x = 0;
};

// one Poisson solve: iterations, |r|/|b| at the end, 1 when that is within the tolerance
struct SolveInfo {
    int iters = 0;
    double residual = 0;
    int converged = 0;
};

// S7 (the plan's Task 10): a solve's SolveInfo values as the air's device record holds them
struct SolveSlot {
    int iters = 0, converged = 0;
    double residual = 0;
};

// S7 D1, P-R22: the last Robin solve's outcome in the air's device record, for the driver's per-sweep packed copy (Task 16): its
// iterations, residual and convergence, the nu check's first failing wall of that solve (0x7FFFFFFF: none) and its nu and nu_air
struct RobinSweepWords {
    SolveSlot solve;
    int nu_bad_wall = 0x7FFFFFFF;
    int pad = 0;
    double nu_bad[2] = {0, 0};
};

// what begin_step built (dx_band: the band's cell size, the wall check's Delta x_b)
struct StepInfo {
    double dx_band = 0;
    int n_leaf_cells = 0;
    long long n_particles = 0;
    int n_band_tiles = 0, n_walls = 0, n_components = 0, n_pockets = 0;
    int n_solid_faces = 0;
    long long particles_removed_at_walls = 0, faces_replaced_sl = 0, scatter_skips = 0;
    double snapshot_ms = 0, restore_ms = 0;
    int trace_no_predecessor = 0, trace_shared_face = 0;   // the gauge's clamp and shared-face samples of the step (S7 5.4; S2 4.3 v0.5)
    int labelling_graph = 0;   // S7 A10 (Task 9): 1 when the step labelled its grid with the passes as a graph (the ledger's graphs bit 2)
};

// what commit did: its solve, the CFL step size for the next step (from u^{n+1}), the pockets' leaked volume
struct CommitInfo {
    SolveInfo solve;
    double dt_cfl = 0;
    double leak_sum_m3 = 0, leak_max_m3 = 0;
};

// S7 A15 (the plan's Task 11; spec section 5.4): the step limit's counts of the last committed step (air_types.h's StepLimitCounts): the
// particles erased at a level mismatch, outside the fluid region and at walls, and the NFM pass's samples, those no level resolved and
// those resolved coarser than their face's tile
struct StepLimitCounts {
    long long particles_erased_level = 0, particles_erased_outside = 0, particles_removed_at_walls = 0, nfm_samples = 0,
              nfm_samples_unresolved = 0, nfm_samples_coarser = 0;
};

class AirModel {
public:
    AirModel() = default;
    virtual ~AirModel();   // air_model.cu: frees the default walls_device's buffer
    AirModel(const AirModel&) = delete;   // the default device calls own a device buffer
    AirModel& operator=(const AirModel&) = delete;
    virtual void set_sheet(const SheetMesh& mesh) = 0;              // once, before the first step
    virtual double initial_dt_cfl() const = 0;                       // from u^0 (the driver caps it with coupling.h0)
    // S7 section 9.2: h_band, the band's motion horizon (section 8.1.5; = h in phase 1, unused by the air there); an override calls
    // begin_step_hook() when its step begins. The three-argument call is this one with h_band = h (a derived class that overrides the
    // virtual writes `using AirModel::begin_step;` to keep it)
    virtual StepInfo begin_step(double t, double h, const SheetState& at_tn, double h_band) = 0;
    StepInfo begin_step(double t, double h, const SheetState& at_tn) { return begin_step(t, h, at_tn, h); }
    virtual WallList walls() const = 0;                              // frozen for the step
    virtual int components(Component* out, int max) const = 0;       // the count; copies the first min(count, max)
    // CM §5.1 step 2: the Robin solve for sigma_tilde with the penalties beta; J = C^T q and nu = sigma_tilde + J / beta.
    // Repeatable (same inputs, same bits). J_out, nu_out and info may be nullptr.
    virtual void robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info) = 0;
    virtual void probe(double* m_a_out) = 0;                         // CM §7.6, at most once per step, before commit
    virtual void warm_start_J(double* J0_out) const = 0;             // CM §5.6: the previous commit's impulse at the current walls
    virtual int flowmap_phase() const = 0;                           // the flow-map phase of the step in progress (S2 P16)
    virtual CommitInfo commit(const double* w_c, double* J_c_out) = 0;   // CM §5.5; J_c_out may be nullptr
    virtual void snapshot() = 0;
    virtual void restore() = 0;
    virtual void discard() = 0;                                      // restore and drop the step's walls
    virtual void dump(const char* path) const = 0;
    virtual void ledger_row(const char* csv_path) const = 0;         // the air's own ledger row
    // S7 A14 (the plan's Task 5): the air ledger's rows are buffered in one stream per run; the runner flushes them every frame, at
    // exit and on an error. S7 P5: logging.timing makes the air's event timers synchronise (diagnosis). No-ops by default (MockAir)
    virtual void flush_ledger() {}
    virtual void set_sync_timers(bool) {}
    // S7 A4 (acceleration.air_cg_graph, the plan's Task 7): the air's CG as a captured graph (on) or the loop (off). A no-op by default
    // (MockAir)
    virtual void set_cg_graph(bool) {}
    // S7 phase 2 Task 5 (acceleration.probe_tol): the probe's solves' tolerance; a no-op by default (a host model's probe keeps its own)
    virtual void set_probe_tol(double) {}
    // S7 phase 2 Task 4 (acceleration.mg_level_iters, mg_cycle, mg_coarsest_iters; spec 7.3 (iii), P-RB10): the air's multigrid
    // preconditioner for every solve (level_iters, the cycle 0 V or 1 W, coarsest_iters); a no-op by default (MockAir has no multigrid)
    virtual void set_multigrid(int, int, int) {}
    // S7 phase 2 Task 5b (acceleration.probe_stream, spec 7.5's measured option): probe_device on the air's own stream, and the join that
    // makes the legacy stream (and the air's) wait for it before the driver reads d_m_a; no-ops by default (a host model probes in place)
    virtual void set_probe_stream(bool) {}
    virtual void join_probe_device() {}
    // S7 Task 10 (folded from Task 9's review, M-5): the air's labelling as its graph (s7) or 83a5db6's host loop (legacy). A no-op by
    // default (MockAir)
    virtual void set_labelling_graph(bool) {}
    // S7 section 5.1 (the step policy's inputs, read once at the driver's construction; S7 plan P-R6):
    virtual double max_boundary_speed() const = 0;   // m/s: |inflow|, the solids' speeds, the dryers' U and U_in
    virtual double floor_z() const = 0;              // m: the top of the domain's bottom coarse cell (neumann or open)
    virtual double dx_band() const = 0;              // m: the band's cell size, mH0 / 2^fine_level
    virtual double driver_cfl() const = 0;           // air.driver.cfl (Cirrus's default 1.0 when absent): dt_cfl's CFL number

    // S7 section 9.2, A11, A13 (the plan's Task 10): the device calls. Device pointers, one double per wall of walls(). The defaults
    // (air_model.cu) download, call the host version and upload, synchronously: walls_device uploads walls() into a buffer of the model's
    // (kept until the next call); robin_solve_device refuses tol <= 0 (std::invalid_argument) and runs robin_solve (whose own tolerance
    // governs a host model; S7 phase 2 Task 3: a host model has no warm start, warm 0 or 1 solves cold, another value is refused), keeping
    // its SolveInfo for record_solves; warm_start_J_device and probe_device run warm_start_J
    // and probe. A model without a device record returns nullptr and 0 from step_record_device and step_record_bytes and nullptr from
    // robin_sweep_words_device (the driver then takes the SolveInfo its robin_solve_device kept); record_solves returns the step's Robin
    // solves in call order from a downloaded record (the default ignores host_record: the SolveInfos its robin_solve_device calls kept
    // since the step began), the first min(count, cap) into out
    virtual DeviceWallList walls_device() const;
    virtual void robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm);
    virtual void warm_start_J_device(double* d_J0) const;
    virtual void probe_device(double* d_m_a);
    // S7 phase 2 Task 3 (spec 7.3 (i), (ii); the air's air_solver.h): robin_solve_device_at, the tolerance a device double read by the solve's
    // start (d_tol null: std::invalid_argument); the default downloads *d_tol and calls robin_solve_device (a host model ignores warm: it
    // solves cold). set_robin_warm: commit_device from the step's last Robin solve's x (a no-op by default). robin_reference_device, the
    // calibration's reference solve (AERO_ROBIN_CALIBRATE): the same problem as the next robin_solve_device* at 1e-6 from x = 0, its nu into
    // d_nu_ref and its iterations into *d_iters, the step as it was; the default throws std::logic_error. record_warm_solves: the step's
    // warm-started solves from a downloaded record (the ledger's poisson_warm; 0 by default: a model without a record)
    virtual void robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm);
    virtual void set_robin_warm(bool) {}
    virtual void robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters);
    virtual int record_warm_solves(const void*) const { return 0; }
    virtual const void* step_record_device() const { return nullptr; }
    virtual size_t step_record_bytes() const { return 0; }
    virtual const RobinSweepWords* robin_sweep_words_device() const { return nullptr; }
    virtual int record_solves(const void* host_record, SolveInfo* out, int cap) const;
    // S7 A15 (the plan's Task 11): the step limit's counts of the last committed step; zeros by default (MockAir)
    virtual StepLimitCounts step_limit_counts() const { return StepLimitCounts{}; }
    // S7 section 9.2, D1, P-R19 (the plan's Task 16): the commit on device arrays and the step's end from a downloaded record, so that
    // the driver's one synchronisation of the step reads the air's record with its own words. commit_device: commit with d_w_c (one per
    // wall of walls(), device) and J_c into d_J_c (device, may be nullptr), without the step record's read; its CommitInfo is kept for
    // finish_step. finish_step(host_record): the step's end of a commit_device, host_record being step_record_bytes() bytes of
    // step_record_device() copied after commit_device and synchronised (nullptr for a model without a record): the record's errors
    // thrown (the commit's read's messages), the air's ledger row filled, and the CommitInfo returned (dt_cfl from the record's
    // largest speed). The defaults (air_model.cu, the mock air's): download w_c, commit, upload J_c (synchronously), the CommitInfo
    // kept; finish_step returns it (std::logic_error without a commit_device before it)
    virtual void commit_device(const double* d_w_c, double* d_J_c);
    virtual CommitInfo finish_step(const void* host_record);

protected:
    // a step began: the default record_solves' SolveInfos are cleared (MockAir::begin_step and FacadeAir::begin_step call it)
    void begin_step_hook() { host_solves_.clear(); }

private:
    CommitInfo pending_commit_;            // the default commit_device's CommitInfo, for the default finish_step
    bool commit_pending_ = false;
    std::vector<SolveInfo> host_solves_;   // the default robin_solve_device's SolveInfos of the step, in call order
    mutable Wall* d_walls_ = nullptr;      // the default walls_device's upload (cudaMalloc), and its capacity in walls
    mutable size_t d_walls_capacity_ = 0;
};

}  // namespace couple
