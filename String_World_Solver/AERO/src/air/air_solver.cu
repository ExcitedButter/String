// air::AirSolver (air_solver.h): with air_euler_handle.cu and air_test_hooks.cu, the translation units of air outside
// src/cirrus that include FluidEuler.h.
#include "air_solver.h"
#include "FluidEuler.h"
#include "air_arena.h"   // air::Growths: the ledger's growth_calls (S7 Task 9, Task 8's review M-4)
#include "air_scratch.cuh"   // air::EnsureSize: the device path's kept arrays (S7 Task 10)
#include "MetaData.h"
#include "nfm_trace.h"   // S7 phase 2 Task 10b: the silent-zero NFM trace (empty without AERO_NFM_TRACE)
#include "air_dump.h"
#include "air_nvtx.h"
#include "air_stage_events.h"
#include "boundaries.h"
#include "components.h"
#include "robin.h"
#include "sheets.h"
#include "snapshot.h"
#include "wall_block.cuh"
#include "walls.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fmt/format.h>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thrust/copy.h>
#include <thrust/host_vector.h>

// Cirrus's asynchronous max |u| over the faces of the grid's tiles of launch_tile_types into a device double (src/cirrus/src/PoissonGrid.cu,
// the kernel and the cub max of VelocityLinfSync, which declares only its synchronous form in PoissonGrid.h): S7 A12, the commit's
// one reduction into the step record. Declared as PoissonGrid.cu defines it (robin.cu declares SemiLagrangianBackwardPosition the same way)
void VelocityLinfAsync(double* d_result, HADeviceGrid<Tile>& grid, const int u_channel, const uint8_t launch_tile_types);

namespace air {
namespace {

SolveInfo ToSolveInfo(const SolveResult& s) {
    SolveInfo info;
    info.iters = s.iters;
    info.residual = s.residual;
    info.converged = s.converged ? 1 : 0;
    return info;
}

SolveInfo ToSolveInfo(const SolveSlot& s) {   // S7 Task 10: a slot of the step's record
    SolveInfo info;
    info.iters = s.iters;
    info.residual = s.residual;
    info.converged = s.converged;
    return info;
}

template <class T>
T* Ptr(thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }

// S7 P2: the step's record reset at begin_step (one thread block, on the air's stream): the error words to kNoStepError, the counts
// and the maximum to 0; S7 Task 10: the probe's slots and sums, the two messages' values and the last Robin solve's words; S7 phase 2
// Task 10: the device commit's slot, sums, value and path word (its two error words with the others: kNumStepErrors < the block's 32)
__global__ void ResetStepRecordKernel(StepRecord* r) {
    const int i = threadIdx.x;
    if (i < kNumStepErrors) r->error[i] = kNoStepError;
    if (i < 3) r->probe[i] = SolveSlot{}, r->probe_M[i] = 0, r->commit_mom[i] = 0;
    if (i == 0) {
        r->n_locked_tiles = 0;
        r->labelling_passes = 0;   // S7 A10: a step without a labelling has none
        r->max_speed = 0;
        r->particles_erased_level = r->particles_erased_outside = 0;
        r->nfm_samples = r->nfm_samples_unresolved = r->nfm_samples_coarser = 0;
        r->robin_bad[0] = r->robin_bad[1] = r->nu_bad[0] = r->nu_bad[1] = 0;
        r->probe_m_a_sum = 0;
        r->last_robin = RobinSweepWords{};
        r->commit = SolveSlot{};
        r->commit_J_norm = 0;
        r->commit_bad = 0;
        r->commit_on_device = 0;   // a step whose commit takes the host path (or has none yet) keeps 0
        r->commit_pad = 0;
        r->warm_solves = 0;   // S7 phase 2 Task 3 (robin_tol[k] is written by solve k's slot, read for k < the step's count)
        r->warm_pad = 0;
    }
}

// an interval of the step opened on the solver's events (S7 P5); a pool used up is logged once and that interval is not timed
int OpenInterval(IntervalEvents& intervals, IntervalEvents::Kind kind, cudaStream_t stream = cudaStreamPerThread) {   // S7 phase 2 Task 5b: on stream
    const int s = intervals.open(kind, stream);
    static bool warned = false;
    if (s < 0 && !warned) {
        Warn("air: the step's interval events are used up: an interval of kind {} is not timed (the ledger's ms columns miss it)", int(kind));
        warned = true;
    }
    return s;
}

// S7 phase 2 Task 10 (the final review's Minor 5, P-RB21): an interval opened by OpenInterval and closed when the closer is destroyed, so
// that a call that throws after the open still closes it (a failed step's interval ends where the throw left the stream); close() ends it
// earlier, where the explicit close stood (its end event at the same place in the stream as before)
struct IntervalCloser {
    IntervalEvents* e;
    int s;
    IntervalCloser(IntervalEvents& events, IntervalEvents::Kind kind) : e(&events), s(OpenInterval(events, kind)) {}
    IntervalCloser(const IntervalCloser&) = delete;
    IntervalCloser& operator=(const IntervalCloser&) = delete;
    ~IntervalCloser() { close(); }
    void close() {
        if (s >= 0) e->close(s);
        s = -1;
    }
};

// S7 A2: the step's first error, by kind order, with the message the synchronous check gave (robin.cu's WriteDatum, ReadWallSides,
// WallOnlyRhs and GaugeWallSides; components.cu's LabelComponents, at 5868317); nothing when the record is clean
void ThrowStepError(const StepRecord& r, const std::vector<Wall>& walls, int wall_level, const ComponentIndex& index) {
    auto wall_name = [&](int w) {
        return w >= 0 && w < int(walls.size()) ? fmt::format("wall {} (tile {}, cell {}, axis {})", w, walls[w].tile, walls[w].cell, walls[w].axis)
                                               : fmt::format("wall {}", w);
    };
    // S7 A11 (the plan's Task 10): a device Robin solve's input check (robin_solve's message at 83a5db6, which threw it at once)
    if (r.error[kErrRobinInput] != kNoStepError)
        throw std::invalid_argument(fmt::format("AirSolver::robin_solve: wall {}: beta {} (must be > 0), sigma_tilde {} (must be finite)",
                                                r.error[kErrRobinInput], r.robin_bad[0], r.robin_bad[1]));
    // S7 phase 2 Task 10: the device commit's input check (commit(w_c, J_c)'s message, which the host path throws at once)
    if (r.error[kErrCommitInput] != kNoStepError)
        throw std::invalid_argument(fmt::format("AirSolver::commit: wall {}: w_c {} (must be finite)", r.error[kErrCommitInput], r.commit_bad));
    if (r.error[kErrDatumWall] != kNoStepError)
        throw std::logic_error("air robin: the datum write: " + wall_name(r.error[kErrDatumWall]) + " has no wall bit or no block on the grid");
    if (r.error[kErrSidesNotLeaf] != kNoStepError)
        throw std::logic_error(fmt::format("air robin: wall {}: its lower cell is not a leaf cell of level {}", r.error[kErrSidesNotLeaf], wall_level));
    if (r.error[kErrProbeRhs] != kNoStepError)
        throw std::logic_error(fmt::format("air robin: the probe's right-hand side: wall {}: its lower cell is not a leaf cell of level {}",
                                           r.error[kErrProbeRhs], wall_level));
    if (r.error[kErrGaugeNotLeaf] != kNoStepError)
        throw std::logic_error(fmt::format("air robin: the walls' gauge: wall {}: its lower cell is not a leaf cell of level {}",
                                           r.error[kErrGaugeNotLeaf], wall_level));
    // S7 phase 2 Task 10: the device commit's mom_tan, a wall without a triangle of the sheet (MomTan's message, robin.cu)
    if (r.error[kErrCommitTriangle] != kNoStepError)
        throw std::logic_error("air robin: mom_tan: " + wall_name(r.error[kErrCommitTriangle]) + " has no triangle of the sheet");
    // S7 A11: a device Robin solve's nu check (robin_solve's message at 83a5db6)
    if (r.error[kErrNuCheck] != kNoStepError)
        throw std::logic_error(fmt::format("AirSolver::robin_solve: wall {}: nu = sigma~ + J / beta = {:.17g} is not the solve's sigma_air + J_x / beta = "
                                           "{:.17g}",
                                           r.error[kErrNuCheck], r.nu_bad[0], r.nu_bad[1]));
    for (int e : {kErrLinkGhostParent, kErrLinkFineChild})
        if (r.error[e] != kNoStepError) throw std::logic_error(LinkErrorMessage(index, e - kErrLinkGhostParent, r.error[e]));
    if (r.error[kErrLabellingCap] != kNoStepError)   // S7 A10, section 11.2 mode 2: the cap reached with a key still changing
        throw std::runtime_error(fmt::format("air components: the component labelling did not settle in {} passes ({} leaf tiles)",
                                             r.error[kErrLabellingCap], int(index.leaf_tiles.size())));
}

// S7 A12: FluidEuler::CFL_Time's expression (FluidEuler.h: dx = acc.voxelSize(acc.mMaxLevel); dx * cfl / max_vel) on the record's
// max_speed, the same value VelocityLinfSync returned there: the same bits
double DtCfl(HADeviceGrid<Tile>& grid, double cfl, double max_vel) {
    HATileAccessor<Tile> acc = grid.deviceAccessor();
    double dx = acc.voxelSize(acc.mMaxLevel);
    return dx * cfl / max_vel;
}

// the largest tiles / hash entries over the grid's levels (leaf, non-leaf and ghost tiles), the ledger's hash_load_max
double HashLoadMax(const HADeviceGrid<Tile>& grid) {
    double load = 0;
    for (int level = 0; level < int(grid.mNumLayers); ++level)
        load = std::max(load, double(grid.hNumTiles[level]) / double(int64_t(1) << grid.hLog2Hashes[level]));
    return load;
}

// a solve's iterations and residual into the step's ledger row (S2 section 4.10: poisson_iters sums the step's Robin solves and
// its commit, poisson_residual is the largest residual among them; the probe has its own columns)
void AddSolve(LedgerRow& row, const SolveResult& s) {
    row.poisson_iters += s.iters;
    row.poisson_residual = std::max(row.poisson_residual, s.residual);
}
void AddSolve(LedgerRow& row, const SolveSlot& s) {   // S7 Task 10: a Robin slot of the step's record (an integer sum and a maximum: order-free)
    row.poisson_iters += s.iters;
    row.poisson_residual = std::max(row.poisson_residual, s.residual);
}

// FluidEuler::projectSolve's warning for a solve that did not converge (FluidEuler.h), for a Robin solve on the device (S7 Task 10)
void WarnNotConverged(const SolveSlot& s, double tol) {
    if (!s.converged) Warn("MGPCG did not converge: relative residual {:e} after {} iterations, tolerance {:e}", s.residual, s.iters, tol);
}

// S7 Task 10: a CUDA call of the device path's host side, std::runtime_error naming it when it fails
void Check(cudaError_t e, const char* what) {
    if (e != cudaSuccess) throw std::runtime_error(std::string("AirSolver: ") + what + ": " + cudaGetErrorString(e));
}

// the crosscheck's comparison of two arrays bit for bit (S7 P-R11, kCheckRobinDevice): one check, a mismatch counted and the first named
template <class T>
void CompareBits(Crosscheck& c, const char* what, const std::vector<T>& host, const std::vector<T>& device) {
    ++c.checks;
    size_t first = host.size() == device.size() ? host.size() : 0;
    for (size_t i = 0; i < host.size() && i < device.size() && first == host.size(); ++i)
        if (std::memcmp(&host[i], &device[i], sizeof(T)) != 0) first = i;
    if (first == host.size()) return;
    ++c.mismatches;
    if (!c.first.empty()) return;
    if (host.size() != device.size()) c.first = fmt::format("air robin device: {}: {} host values, {} device values", what, host.size(), device.size());
    else c.first = fmt::format("air robin device: {}: entry {} of {}: the host's {:.17g}, the device's {:.17g}", what, first, host.size(), double(host[first]),
                               double(device[first]));
}

template <class T>
std::vector<T> Download(const T* d, size_t n, const char* what) {
    std::vector<T> h(n);
    if (n > 0) Check(cudaMemcpy(h.data(), d, n * sizeof(T), cudaMemcpyDeviceToHost), what);   // test-only (the crosschecks)
    return h;
}

// the ledger row of a step after its begin_step: the step's counts (StepInfo) and the hash load; the leaf tiles locked and Cirrus's
// phase times come from the step's record at the commit (S7 P2, P5: read_step_record)
LedgerRow BeginRow(const StepInfo& info, int step, double t, double h, FluidEuler& fluid) {
    HADeviceGrid<Tile>& grid = *fluid.grid_ptrs.back();
    LedgerRow r;
    r.step = step, r.t = t, r.h = h;
    r.n_leaf_cells = info.n_leaf_cells, r.n_particles = info.n_particles;
    r.n_band_tiles = info.n_band_tiles;
    r.n_walls = info.n_walls, r.n_solid_faces = info.n_solid_faces, r.n_components = info.n_components, r.n_pockets = info.n_pockets;
    r.hash_load_max = HashLoadMax(grid);
    r.snapshot_ms = info.snapshot_ms, r.restore_ms = info.restore_ms;
    r.particles_removed_at_walls = info.particles_removed_at_walls, r.faces_replaced_sl = info.faces_replaced_sl, r.scatter_skips = info.scatter_skips;
    r.cg_graph = fluid.mSolver.use_graph ? 1 : 0;   // S7 A4: the step's solves replay the CG graph (set_cg_graph)
    return r;
}

// calls f when destroyed before release(): a begin_step that throws after its checks marks its step failed (S2 section 8)
template <class F>
class OnFailure {
public:
    explicit OnFailure(F f) : mF(f) {}
    ~OnFailure() {
        if (mArmed) mF();
    }
    OnFailure(const OnFailure&) = delete;
    OnFailure& operator=(const OnFailure&) = delete;
    void release() { mArmed = false; }

private:
    F mF;
    bool mArmed = true;
};

// a new step's state of the Robin solves and the commit: the grid that becomes the previous one holds x_c (and P) if the step
// before committed one; no level saved yet; the step's flow-map phase and size, and no gauge terms yet (CM section 7.7). S7 phase 2
// Task 3 (P-RB6): the step size of that commit kept (last_commit_h, sweep 0's x0 scale), and channel 0 holds no Robin solve's x yet
void NewStep(RobinState& robin, const FluidEuler& fluid, double h) {
    robin.last_has_xc = robin.committed_xc;
    robin.committed_xc = false;
    robin.last_commit_h = robin.committed_h;
    robin.committed_h = 0;
    robin.x_is_robin = false;
    robin.last_has_pc = robin.committed_pc;
    robin.committed_pc = false;
    robin.level_saved = false;
    robin.phase = fluid.time_step_counter % fluid.mParams.mFlowMapStride;
    robin.step_h = h;
    robin.trace_nodes = false;
    robin.J_prev_mat.clear();
    robin.K.clear();
    robin.gauge_jump.clear();
    robin.q_pending = false;   // S7 A11 (Task 10): no Robin solve of the step yet
}

// The gauge's channels on the previous grid (CM section 7.7, robin.h): the node velocities of u^n, which the step's advection
// computed into channels 0 to 2 of last (FluidEuler::adaptAndAdvect, last_u_node_channel) and which the semi-Lagrangian trace reads;
// and the node values of last's committed x for InterpolateCellValue, written into channel 3 of last (the reseeding's count, which
// the step's advection has used by then and the next step recomputes before it reads it), not into channels 4 and 5 (x_c and P,
// which the trace and the warm start read) nor 6 to 10 (last's velocity, vorticity and dye)
constexpr int kLastUNodeChannel = 0;
constexpr int kGaugeNodeChannel = Tile::Ap_channel;

// the grid before the newest when the step traces the previous commit's x (CM section 7.7: a phase above 0, and the grid holds the
// previous step's committed x in channel 4), with its node values of x computed, once per step (begin_step's walls pass computes them,
// the commit's cells pass reuses them: nothing writes channel 3 of last between the two); nullptr otherwise (phase 0 restarts the gauge)
HADeviceGrid<Tile>* GaugeTraceGrid(FluidEuler& fluid, RobinState& robin) {
    if (robin.phase == 0 || !robin.last_has_xc || fluid.grid_ptrs.size() < 2) return nullptr;
    HADeviceGrid<Tile>& last = *fluid.grid_ptrs[fluid.grid_ptrs.size() - 2];
    if (!robin.trace_nodes) GaugeTraceNodes(last, Tile::z_channel, kGaugeNodeChannel);
    robin.trace_nodes = true;
    return &last;
}

// the material identity of the walls for the gauge's trace (S2 section 4.3 v0.5, robin.h): the previous grid's side table (the array
// begin_step swapped out of the build), the newest grid's, and the sheet's positions at x^n, its triangles and their normals
MaterialWalls Material(WallBlockArray& last_blocks, WallBlockArray& current_blocks, SheetWalls& sheet) {
    MaterialWalls m;
    m.last_blocks = last_blocks.data();
    m.current_blocks = current_blocks.data();
    m.x = thrust::raw_pointer_cast(sheet.x.data());
    m.tris = thrust::raw_pointer_cast(sheet.tris.data());
    m.normals = thrust::raw_pointer_cast(sheet.normals.data());
    m.n_triangles = sheet.n_triangles;
    return m;
}

// the step's gauge terms per wall (CM section 7.7, S2 section 4.3 v0.4), at the end of begin_step with the step's walls on the device
// and their build datum in u*: per wall the previous commit's x traced back to c- and c+ (0 at phase 0; the side from the walls' material
// identity, v0.5) and k = |u*|^2 / 2 there; J_prev,mat,f = rho tau A (xp+ - xp-), K_f = h rho tau A (k+ - k-) and gauge_jump_f = (xp+ -
// xp-) + h (k+ - k-) into robin, the traced walls without a predecessor (robin.trace_no_predecessor) and the cells whose two walls share
// their predecessor (robin.trace_shared_face). Its time is the caller's kGaugeWall interval (S7 P5)
void WallGauge(FluidEuler& fluid, RobinState& robin, const MaterialWalls& material, const std::vector<Wall>& walls) {
    HADeviceGrid<Tile>* last = GaugeTraceGrid(fluid, robin);
    std::vector<float4> sides;
    GaugeWallSides(*fluid.grid_ptrs.back(), last, material, robin, robin.step_h, Tile::u_channel, kLastUNodeChannel, Tile::z_channel, kGaugeNodeChannel,
                   sides);
    const double rho = fluid.mParams.mRho, h = robin.step_h;
    const size_t n = walls.size();
    robin.J_prev_mat.assign(n, 0.0);
    robin.K.assign(n, 0.0);
    robin.gauge_jump.assign(n, 0.0);
    for (size_t w = 0; w < n; ++w) {
        const double xp = double(sides[w].y) - double(sides[w].x), k = double(sides[w].w) - double(sides[w].z);
        const double s = rho * walls[w].tau * walls[w].area;
        robin.J_prev_mat[w] = s * xp;
        robin.K[w] = s * h * k;
        robin.gauge_jump[w] = xp + h * k;
    }
    // S7 A11 (the plan's Task 10): J_prev,mat and K to the device for the Robin solves' kernels (the host loop stays: the commit's host
    // path reads J_prev_mat, K and gauge_jump in phase 1), two cudaMemcpyAsync from pinned staging, no synchronisation
    UploadGaugeTerms(robin);
}

// S2 section 4.5: the box scene's solids' mass balance on the newest grid's face velocities (src/air/boundaries.h), kept in
// state; std::runtime_error when it fails. Returns the solids' faces next to the fluid (0 without solids)
int CheckSolids(FluidEuler& fluid, SolidState& state, int step, double time) {
    if (fluid.mParams.mBoxNumSolids == 0) return 0;
    state.last = SolidBalances(*fluid.grid_ptrs.back(), fluid.mParams, Tile::u_channel, state);   // S7 A3, P1: the state's device arrays
    ++state.checks;
    CheckSolidBalances(state.last, step, time);
    int faces = 0;
    for (const SolidBalance& b : state.last) faces += b.faces;
    return faces;
}

// the keys that Cirrus reads, each with a default, of a box scene's "scene" object (FluidEuler::init, FluidParams) and of its "driver"
// object (DriverMetaData::Init): CheckKnownKeys
const char* const kSceneKeys[] = {"test", "flowmap_stride", "coarse_level", "fine_level", "refine_threshold", "gravity", "particle_life",
                                  "dump_stride", "sdf_isovalue", "reserve_particles_m", "box"};
const char* const kDriverKeys[] = {"output_base_dir", "fps", "cfl", "min_step_frame_fraction", "first_frame", "last_frame", "snapshot_stride",
                                   "queue_size"};

// std::invalid_argument for the first key of the JSON object `name` that is not among `keys`, naming it and them
template <size_t N>
void RefuseUnknownKeys(const nlohmann::json& object, const char* name, const char* const (&keys)[N]) {
    for (auto it = object.begin(); it != object.end(); ++it) {
        bool known = false;
        for (const char* k : keys) known = known || it.key() == k;
        if (known) continue;
        std::string list;
        for (const char* k : keys) list += (list.empty() ? "" : ", ") + std::string(k);
        throw std::invalid_argument(fmt::format("box scene: unknown key {}.{} (the keys of {}: {})", name, it.key(), name, list));
    }
}

}  // namespace

void CheckKnownKeys(const nlohmann::json& scene) {
    if (!scene.is_object() || !scene.contains("scene")) return;
    const nlohmann::json& s = scene.at("scene");
    if (!s.is_object() || !s.contains("test") || s.at("test") != "box") return;   // the smoke sphere: read as upstream reads it
    RefuseUnknownKeys(s, "scene", kSceneKeys);
    if (scene.contains("driver") && scene.at("driver").is_object()) RefuseUnknownKeys(scene.at("driver"), "driver", kDriverKeys);
}

AirSolver::AirSolver(const nlohmann::json& scene)
    : mConfig(scene), mFluid(std::make_unique<FluidEuler>()), mMeta(std::make_unique<DriverMetaData>()),
      mWallBlocks(std::make_unique<WallBlockArray>()), mLastWallBlocks(std::make_unique<WallBlockArray>()),
      mLoadCheck(std::make_unique<TileLoadCheck>()),
      mComponents(std::make_unique<ComponentIndex>()), mComponentTable(std::make_unique<ComponentTable>()),
      mRobin(std::make_unique<RobinState>()), mSolids(std::make_unique<SolidState>()) {
    CheckKnownKeys(mConfig);   // S2 section 4.12: a box scene's driver and scene keys, before anything reads them
    json& j = mConfig;   // Json::Value inserts the defaults it applies into the object it reads, as in Run_FluidEuler (config())
    mMeta->Init(j.at("driver"));   // DriverFunc::Initialize_And_Run reads the driver first,
    // the box scene's sheets (S2 section 4.12): loaded before the FluidEuler, whose tile-hash estimate counts their band
    const json& s = j.at("scene");
    if (s.contains("test") && s.at("test") == "box" && s.contains("box") && s.at("box").contains("sheets")) {
        mSceneSheets = std::make_unique<SheetSet>(LoadSheets(s.at("box").at("sheets")));
        mFluid->mSheetBandArea = mSceneSheets->band_area();
    }
    mFluid->mSteppedByAirSolver = true;   // its steps lock the solids and check their balance (FluidEuler::init refuses solids otherwise)
    // S7 A6, A7, P-R11 (the plan's Task 8): every grid of the ring compares its device tables with its host tables after each
    // synchronisation (kCheckAdaptUpload) and its created tiles with childTile's (kCheckChildren) when the flags are set, counted here
    mFluid->mCrosscheck = &mCrosscheck;
    // S7 P1 (Task 8): the two side tables' growths noted as two sites (each grows to the same sizes in turn)
    mWallBlocks->site = "the wall blocks' side table (array 1 of 2)";
    mLastWallBlocks->site = "the wall blocks' side table (array 2 of 2)";
    mFluid->init(j.at("scene"));   // then FluidEulerInitializer::Apply initialises the FluidEuler
    // the Driver fills these per frame and per step; Advance reads dt and current_time and prints current_frame (the
    // step interface has no frames: it prints 0)
    mMeta->current_frame = 0;
    mMeta->current_time = 0;
    mMeta->dt = 0;
    mMeta->running_cfl = 0;
    if (mSceneSheets && mSceneSheets->n_triangles() > 0)
        set_sheet(mSceneSheets->n_vertices, mSceneSheets->n_triangles(), mSceneSheets->tris.data(), mSceneSheets->sigma_s.data());
    // S7 P2 (the plan's Task 5): the step's device record and its pinned host copy, once (after the scene's checks, which may throw),
    // the interval events, and the record handed to the Robin state, whose kernels write its error words. S7 phase 1's final review (fix
    // round B): a constructor that throws runs no destructor, so the two are owned by a guard until the constructor's end: whatever throws
    // after the record's cudaMalloc (its host copy's cudaMallocHost, the interval events, CheckSolids below) frees them as it propagates
    struct RecordGuard {
        StepRecord*& device;
        StepRecord*& host;
        bool armed = true;
        ~RecordGuard() {
            if (!armed) return;
            if (device) cudaFree(device);   // a throw path: the error being thrown is the one reported
            if (host) cudaFreeHost(host);
            device = nullptr, host = nullptr;
        }
    } record_guard{mRecordDevice, mRecordHost};
    if (cudaMalloc(&mRecordDevice, sizeof(StepRecord)) != cudaSuccess) {
        mRecordDevice = nullptr;
        throw std::runtime_error("AirSolver: the step record (cudaMalloc)");
    }
    if (cudaMallocHost(&mRecordHost, sizeof(StepRecord)) != cudaSuccess) {
        mRecordHost = nullptr;
        throw std::runtime_error("AirSolver: the step record's host copy (cudaMallocHost)");
    }
    mIntervals = std::make_unique<IntervalEvents>();
    mRobin->record = mRecordDevice;
    // S7 A15 (the plan's Task 11): the step limit's counters are the record's five fields (long long and unsigned long long share size and
    // alignment; ResetStepRecordKernel zeroes them each step), counted by the particles' marking and advection and the NFM pass
    StepLimitCounters& counters = mFluid->mStepLimit;
    counters.erased_level = reinterpret_cast<unsigned long long*>(&mRecordDevice->particles_erased_level);
    counters.erased_outside = reinterpret_cast<unsigned long long*>(&mRecordDevice->particles_erased_outside);
    counters.nfm_samples = reinterpret_cast<unsigned long long*>(&mRecordDevice->nfm_samples);
    counters.nfm_unresolved = reinterpret_cast<unsigned long long*>(&mRecordDevice->nfm_samples_unresolved);
    counters.nfm_coarser = reinterpret_cast<unsigned long long*>(&mRecordDevice->nfm_samples_coarser);
    // S7 A4, P-R11: the solver's GMGSolver reads the crosscheck's flags (kCheckCgGraph) and counts its comparisons into it
    mFluid->mSolver.crosscheck = &mCrosscheck;
    mFluid->mSolver.crosscheck_out = &mCrosscheck;
    // S7 A10, P-R11 (the plan's Task 9): the labelling compares its device loop with the host-checked passes when kCheckLabelling is set
    mComponents->crosscheck = &mCrosscheck;
    // S2 section 4.5: the solids' mass balance at init (init's boundary velocities, with the dryers' areas of the initial grid)
    CheckSolids(*mFluid, *mSolids, 0, 0.0);
    mGrowthCallsSeen = Growths().calls;   // S7 Task 9 (Task 8's review M-4): the first row's growth_calls count from here
    record_guard.armed = false;   // fix round B: built; the destructor frees the record from here on
    NfmTraceArmFromEnv();   // S7 phase 2 Task 10b: empty in the default build
}

AirSolver::~AirSolver() {
    if (mProbeStream) {   // S7 phase 2 Task 5b: an in-flight probe ends before the arrays it writes are freed
        (void)cudaStreamSynchronize(mProbeStream);
        (void)cudaEventDestroy(mProbeReady);
        (void)cudaEventDestroy(mProbeDone);
        (void)cudaStreamDestroy(mProbeStream);
    }
    if (mFluid && mFluid->mStepLimit.trace) cudaFree(mFluid->mStepLimit.trace);   // S7 A15: the test hook's trace (air::TraceStepLimit)
    if (mRecordDevice) cudaFree(mRecordDevice);
    if (mRecordHost) cudaFreeHost(mRecordHost);
    if (mCommitStage) cudaFreeHost(mCommitStage);   // S7 Task 16
}

double AirSolver::initial_dt_cfl() const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("initial_dt_cfl");   // S2 section 8: after a failed begin_step every call but discard and restore throws
    return mFluid->CFL_Time(mMeta->cfl);
}

double AirSolver::floor_z() const {
    const FluidParams& p = mFluid->mParams;
    if (p.mTestCase == BOX && p.mBoxBoundaryType[4] != NEUMANN) return std::numeric_limits<double>::quiet_NaN();
    return double(mFluid->grid_ptrs.back()->mH0) / double(1 << p.mCoarseLevel);   // one cell of coarse_level
}

// S7 section 5.1: the dryers' intake_ratio is set on the initial grid by UpdateDryerAreas, which init's boundary conditions run
// before the constructor's CheckSolids, so it is known here
double AirSolver::max_boundary_speed() const {
    const FluidParams& p = mFluid->mParams;
    double u = std::sqrt(double(p.mBoxInflow[0]) * double(p.mBoxInflow[0]) + double(p.mBoxInflow[1]) * double(p.mBoxInflow[1]) +
                         double(p.mBoxInflow[2]) * double(p.mBoxInflow[2]));
    for (int s = 0; s < p.mBoxNumSolids; ++s) {
        const BoxSolid& b = p.mBoxSolids[s];
        if (b.dryer) u = std::max({u, std::fabs(b.speed), std::fabs(b.speed * b.intake_ratio)});
        else u = std::max(u, std::sqrt(b.velocity[0] * b.velocity[0] + b.velocity[1] * b.velocity[1] + b.velocity[2] * b.velocity[2]));
    }
    return u;
}

double AirSolver::layer_top_z() const {
    return double(mFluid->grid_ptrs.back()->mH0) / double(1 << mFluid->mParams.mCoarseLevel);
}

double AirSolver::dx_band() const {
    return double(mFluid->grid_ptrs.back()->mH0) / double(1 << mFluid->mParams.mFineLevel);
}

double AirSolver::driver_cfl() const { return mMeta->cfl; }

const nlohmann::json& AirSolver::config() const { return mConfig; }

RunSettings AirSolver::run_settings() const {
    const FluidParams& p = mFluid->mParams;
    RunSettings s;
    s.dump_stride = p.mDumpStride;
    s.dump_format = p.mDumpFormat;
    s.probe_stride = p.mProbeStride;
    s.ledger = p.mLedger;
    return s;
}

void AirSolver::set_frame(int frame) { mMeta->current_frame = frame; }

void AirSolver::write_frame_stats() { mFluid->WriteStatToFile(*mMeta); }

void AirSolver::set_sheet(int n_vertices, int n_triangles, const int* host_triangles, const double* host_sigma_s) {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (mSheet) throw std::logic_error("AirSolver::set_sheet: the solver has a sheet already (set_sheet is called once, and not for a scene with sheets)");
    auto sheet = std::make_unique<SheetWalls>();
    SetSheetTopology(*sheet, n_vertices, n_triangles, host_triangles, host_sigma_s);
    mSheet = std::move(sheet);
}

void AirSolver::check_not_failed(const char* call) const {
    if (mStepEnd == kStepEndFailed)
        throw std::logic_error(fmt::format("AirSolver::{}: step {} failed in begin_step: discard() or restore() first", call, mSteps));
}

void AirSolver::check_not_in_step(const char* call) const {
    check_not_failed(call);
    if (mInStep)
        throw std::logic_error(fmt::format("AirSolver::{}: step {} is in progress: its commit or discard comes before the next begin_step", call, mSteps));
}

void AirSolver::start_step() {
    check_not_in_step("begin_step");
    if (mSnapshot && mSnapshot->valid) ++mSnapshot->begin_steps;   // before anything changes: a restore must undo even a failed step
    ++mSteps;
    NfmTraceResetStep();   // S7 phase 2 Task 10b: empty in the default build
    mStepEnd = kStepEndNone;
    mProbed = false;
    mRow = LedgerRow();
    mRow.cg_graph = mFluid->mSolver.use_graph ? 1 : 0;   // S7 A4 (BeginRow sets it again)
    // S7 P2, P5: the step's record reset on the air's stream (the error words, the counts, the maximum), the step's events cleared
    ResetStepRecordKernel<<<1, 32, 0, cudaStreamPerThread>>>(mRecordDevice);
    const cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) throw std::runtime_error(std::string("AirSolver: the step record's reset: ") + cudaGetErrorString(err));
    // S7 A15 (Task 11): the test hook's trace (air::TraceStepLimit), when on, starts the step with its kinds' slot counters at 0
    if (mFluid->mStepLimit.trace) {
        const cudaError_t trace_err = cudaMemsetAsync(mFluid->mStepLimit.trace, 0, sizeof(uint32_t) * kStepLimitTraceHeader, cudaStreamPerThread);
        if (trace_err != cudaSuccess) throw std::runtime_error(std::string("AirSolver: the step limit's trace reset: ") + cudaGetErrorString(trace_err));
    }
    mIntervals->clear();
    mFluid->mStageEvents.clear();
    mRecordRead = false;
    mCommitPending = false;   // S7 Task 16: no commit_device of this step yet
    mCommitOnDevice = false;
    mRobinSolves = 0;   // S7 A11, A13 (Task 10): the step's slots
    mRobinHostRead = 0;
    mProbeWalls = false;
}

void AirSolver::check_in_step(const char* call) const {
    if (mInStep) return;
    if (mStepEnd == kStepEndFailed && std::string(call) == "discard") return;   // discard ends a failed step too
    check_not_failed(call);
    const bool commit = std::string(call) == "commit";
    if (mStepEnd == kStepEndCommitted)
        throw std::logic_error(commit ? fmt::format("AirSolver::commit: step {} is committed already (a second commit)", mSteps)
                                      : fmt::format("AirSolver::{}: step {} is committed already ({} runs between begin_step and commit)", call, mSteps, call));
    throw std::logic_error(fmt::format("AirSolver::{}: no step in progress ({} without begin_step)", call, call));
}

StepInfo AirSolver::begin_step(double t, double h) {
    AIR_NVTX_RANGE("air.begin");   // S7 section 4.4
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (mSheet) throw std::logic_error("AirSolver::begin_step: the solver has a sheet: pass its positions, velocities and known flags");
    start_step();
    OnFailure failed([this] { mStepEnd = kStepEndFailed; });   // from here a throw leaves a half-changed state
    mHasComponents = false;   // the new grid is not labelled: commit recentres as Cirrus does
    NewStep(*mRobin, *mFluid, h);
    mMeta->current_time = t;
    mMeta->dt = h;
    // no sheet: the adaptation is upstream's, with the solids' lock before every refine and coarsen pass when the scene has
    // solids (S2 section 4.6); the new grid's tile-hash load is checked after it (a host read of the tile counts). The new
    // grid's wall bits and block indices are left as they are: without a sheet nothing sets them
    AdaptHooks hooks;
    if (mFluid->mParams.mBoxNumSolids > 0)
        hooks.mark_locked = [this](HADeviceGrid<Tile>& grid) {
            mLoadCheck->check(grid, mSteps, "during the adaptation");
            MarkLockedTiles(grid, nullptr, mFluid->mParams);
        };
    hooks.after_adapt = [this](HADeviceGrid<Tile>& grid) { mLoadCheck->check(grid, mSteps, "after the adaptation"); };
    mFluid->AdvanceBegin(*mMeta, &hooks);
    // S7 P2: the leaf tiles locked (the solids') summed into the step's record, read at the commit (the ledger's n_locked_tiles)
    CountLockedLeafTilesAsync(*mFluid->grid_ptrs.back(), &mRecordDevice->n_locked_tiles);   // its temporary storage: the arena's slot 2 (S7 A3)
    StepInfo info;
    info.n_leaf_cells = int(int64_t(mFluid->grid_ptrs.back()->numTotalLeafTiles()) * Tile::SIZE);
    info.n_particles = (long long)mFluid->particles.size();
    info.n_solid_faces = CheckSolids(*mFluid, *mSolids, mSteps, t);   // S2 section 4.5, after every adaptation
    info.snapshot_ms = mSnapshotMs, info.restore_ms = mRestoreMs;
    mSnapshotMs = mRestoreMs = 0;
    mRow = BeginRow(info, mSteps, t, h, *mFluid);   // the ledger (S2 section 4.10)
    mRow.phase = mRobin->phase;
    mInStep = true;
    failed.release();
    return info;
}

StepInfo AirSolver::begin_step(double t, double h, const double* d_x, const double* d_v, const uint8_t* d_known) {
    AIR_NVTX_RANGE("air.begin");   // S7 section 4.4
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet) throw std::logic_error("AirSolver::begin_step: the solver has no sheet (set_sheet), so it takes no sheet state");
    start_step();
    // S2 section 4.3 v0.5: the newest grid becomes the previous one, and its side table with it: the build writes the other array, so
    // that the previous grid's slots stay readable through its own block indices (the gauge's material trace); restore and discard swap
    // back (drop_step). Every begin_step with a sheet that passes start_step swaps, a failed one too
    std::swap(mWallBlocks, mLastWallBlocks);
    OnFailure failed([this] { mStepEnd = kStepEndFailed; });   // from here a throw leaves a half-changed state
    mHasComponents = false;
    NewStep(*mRobin, *mFluid, h);
    mMeta->current_time = t;
    mMeta->dt = h;
    const FluidParams& params = mFluid->mParams;
    const int fine_level = params.mFineLevel;
    const double dx_band = double(mFluid->grid_ptrs.back()->mH0) / double(1 << fine_level);
    // S2 section 3.2 step 2: the sheet at x^n as floats, its normals, |v|_max, and the lists dilated by
    // (k_b + ceil(h |v|_max / dx_b)) cells (S2 section 4.6). The 1e-6 cell under the ceiling absorbs the rounding of a
    // velocity taken as (x(t + h) - x(t)) / h: a sheet moving exactly one cell per step comes out at 1 + 1e-14 cells,
    // which the bare ceiling would count as 2
    const double v_max = UploadSheetState(*mSheet, d_x, d_v, d_known);
    const int dilation = params.mBandCells + int(std::ceil(h * v_max / dx_band - 1e-6));
    const WallBuildInput input = mSheet->input(float(params.mRho));
    BuildTriangleTileLists(*mFluid->grid_ptrs.back(), input, fine_level, dilation, mSheet->lists);
    // steps 4 and 5: the band's lock before every refine and coarsen pass, then the walls on the adapted grid
    AdaptHooks hooks;
    hooks.mark_locked = [this](HADeviceGrid<Tile>& grid) {
        mLoadCheck->check(grid, mSteps, "during the adaptation");
        MarkLockedTiles(grid, &mSheet->lists, mFluid->mParams);   // the band, and the solids (S2 section 4.6)
    };
    hooks.after_adapt = [this, input, t](HADeviceGrid<Tile>& grid) {
        AIR_NVTX_RANGE("walls");   // S7 section 4.4
        mLoadCheck->check(grid, mSteps, "after the adaptation");
        const int interval = OpenInterval(*mIntervals, IntervalEvents::kWalls);   // the wall build (the ledger's walls_ms, S7 P5)
        ClearStepWalls(grid);
        mSheet->result = BuildWalls(grid, input, mSheet->lists, mFluid->mParams, t, mSteps, mSheet->staging, mSheet->scratch, *mWallBlocks,
                                     mSheet->host_walls);
        mIntervals->close(interval);
    };
    // steps 3 and 6 (S2 section 4.7): the advection at walls, with the sheet at x^n and its lists (the particles moved on last,
    // the band faces' back-march, the P2G's scatter); the counters start at 0
    const AdvectionWalls advection = mSheet->advection();
    if (mSheet->advect_at_walls) hooks.walls = &advection;
    mSheet->result = WallBuildResult();
    mSheet->host_walls.clear();
    mFluid->AdvanceBegin(*mMeta, &hooks);
    const thrust::host_vector<unsigned long long> counters = mSheet->advect_counters;
    const int solid_faces = CheckSolids(*mFluid, *mSolids, mSteps, t);   // S2 section 4.5, after every adaptation
    // S2 section 3.2 step 7: every wall-bit face's velocity := its slot's datum, the walls' tau (n . v) (u*, until a Robin
    // solve or the commit writes theirs) and the solid faces' u_S (kept); the walls to the device
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    // S7 P2: the leaf tiles locked (the band's and the solids') summed into the step's record, read at the commit (n_locked_tiles)
    CountLockedLeafTilesAsync(grid, &mRecordDevice->n_locked_tiles);   // its temporary storage: the arena's slot 2 (S7 A3)
    {
        AIR_NVTX_RANGE("walls");   // S7 section 4.4
        const int interval = OpenInterval(*mIntervals, IntervalEvents::kWalls);   // the walls' upload (walls_ms, S7 P5)
        WriteBuildDatum(grid, fine_level, mWallBlocks->data(), Tile::u_channel);
        UploadWalls(*mRobin, fine_level, mSheet->host_walls, mSheet.get());
        mIntervals->close(interval);
    }
    // S2 section 4.4: the components of the new grid, whose types (CalcCellTypesFromLeafs, at the end of the advection)
    // and walls are the step's, and the solids' flux into them
    {
        AIR_NVTX_RANGE("label");   // S7 section 4.4
        const int interval = OpenInterval(*mIntervals, IntervalEvents::kComponents);   // the ledger's components_ms (S7 P5)
        label_components();
        mIntervals->close(interval);
    }
    // CM section 7.7: the step's gauge terms per wall, from u* with the walls' build datum (timed with the walls: kGaugeWall)
    {
        AIR_NVTX_RANGE("gauge");   // S7 section 4.4
        const int interval = OpenInterval(*mIntervals, IntervalEvents::kGaugeWall);
        WallGauge(*mFluid, *mRobin, Material(*mLastWallBlocks, *mWallBlocks, *mSheet), mSheet->host_walls);
        mIntervals->close(interval);
    }
    StepInfo info;
    info.dx_band = dx_band;
    info.n_leaf_cells = int(int64_t(mFluid->grid_ptrs.back()->numTotalLeafTiles()) * Tile::SIZE);
    info.n_particles = (long long)mFluid->particles.size();
    info.n_band_tiles = mSheet->result.n_band_tiles;
    info.n_walls = mSheet->result.n_walls;
    info.n_components = mComponents->n;
    info.n_pockets = mComponents->n - mComponents->n_open;
    info.n_solid_faces = solid_faces + mSheet->result.n_solid_faces;
    info.particles_removed_at_walls = (long long)counters[kRemovedAtWalls];
    info.faces_replaced_sl = (long long)counters[kFacesReplacedSL];
    info.scatter_skips = (long long)counters[kScatterSkips];
    info.snapshot_ms = mSnapshotMs, info.restore_ms = mRestoreMs;
    info.trace_no_predecessor = mRobin->trace_no_predecessor;   // S7 section 5.4: the gauge's counts of the step (WallGauge, above)
    info.trace_shared_face = mRobin->trace_shared_face;
    info.labelling_graph = mComponents->graph_ran ? 1 : 0;   // S7 A10: the labelling ran its passes as a graph (Task 10, Task 9's review M-5: read, not inferred)
    mSnapshotMs = mRestoreMs = 0;
    mRow = BeginRow(info, mSteps, t, h, *mFluid);   // the ledger (S2 section 4.10)
    mRow.phase = mRobin->phase;
    // walls_ms and components_ms: from the intervals at the record's read (the commit); labelling_passes too (S7 A10: the device's count
    // in the step's record, read_step_record)
    mRow.trace_no_predecessor = mRobin->trace_no_predecessor;
    mRow.trace_shared_face = mRobin->trace_shared_face;
    mInStep = true;
    failed.release();
    return info;
}

void AirSolver::label_components() {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    mHasComponents = false;
    mRobin->level_saved = false;
    const std::vector<Wall> no_walls;   // a grid without a sheet has none
    mComponents->pass_cap = mLabellingCap;   // S7 A10: the labelling's cap (1,000; the test hook SetLabellingCap's)
    mComponents->use_graph = mLabellingGraph;   // S7 Task 10 (Task 9's review M-5): the graph, or 83a5db6's host loop (legacy)
    LabelComponents(*mFluid->grid_ptrs.back(), *mComponents, mRecordDevice);   // S7 A2: the links' errors into the step's record
    BuildComponentTable(*mComponents, mSheet ? mSheet->host_walls : no_walls, mFluid->mParams.mFineLevel, *mComponentTable);
    // each wall's pocket_side (S2 section 8): 1 when the component of either side is a pocket (the open components come first,
    // below n_open), where the probe masks m_a and the caller carries the previous value (CM section 7.6)
    if (mSheet)
        for (size_t w = 0; w < mSheet->host_walls.size(); ++w) {
            const std::pair<int, int>& c = mComponentTable->wall_components[w];
            mSheet->host_walls[w].pocket_side = c.first >= mComponents->n_open || c.second >= mComponents->n_open ? 1 : 0;
        }
    // S7 A11, A13, section 9.2 (the plan's Task 10): the walls (their bytes, pocket_side set) and their components to the device for the
    // device path (walls_device, the readouts, the probe's mask): copied into pinned staging, two cudaMemcpyAsync on the air's stream, no
    // synchronisation (the staging is rewritten at the next step's labelling, after that step's wall build has synchronised the stream)
    if (mSheet) {
        SheetWalls& sheet = *mSheet;
        const size_t n = sheet.host_walls.size();
        if (mComponentTable->wall_components.size() != n) throw std::logic_error("AirSolver::label_components: the table's walls are not the build's");
        Wall* const d_walls = EnsureSize(sheet.d_walls, n, "the step's walls on the device");
        int2* const d_comp = EnsureSize(sheet.d_wall_comp, n, "the walls' components on the device");
        if (n > 0) {
            Wall* const stage = sheet.walls_stage.as<Wall>(n);
            int2* const comp = sheet.comp_stage.as<int2>(n);
            std::memcpy(stage, sheet.host_walls.data(), n * sizeof(Wall));   // the bytes, the padding included (walls_device's contract)
            for (size_t w = 0; w < n; ++w) comp[w] = make_int2(mComponentTable->wall_components[w].first, mComponentTable->wall_components[w].second);
            Check(cudaMemcpyAsync(d_walls, stage, n * sizeof(Wall), cudaMemcpyHostToDevice, cudaStreamPerThread), "the walls' upload");
            Check(cudaMemcpyAsync(d_comp, comp, n * sizeof(int2), cudaMemcpyHostToDevice, cudaStreamPerThread), "the walls' components' upload");
        }
    }
    // LabelComponents leaves every component a group of its own and every pocket flagged: SetRecentreFlags without gammas would write
    // that state again (S7 Task 10: its four uploads skipped until a solve with gammas changes the groups); no Robin solve's Q yet
    mRobin->identity_flags = true;
    mRobin->q_pending = false;
    // Q_P's second term (S2 section 4.4): the flux through the solid faces, from the face velocities the step holds (the
    // boundary conditions', the solid faces' datum); a wall-bit face is solid when its triangle's vertices are all known
    const uint8_t* tri_solid = (mSheet && !mRobin->tri_solid.empty()) ? thrust::raw_pointer_cast(mRobin->tri_solid.data()) : nullptr;
    ComponentSolidFlux(*mComponents, Tile::u_channel, mWallBlocks->data(), tri_solid, mRobin->solid_flux, &mRobin->solid_abs_flux);
    mHasComponents = true;
}

int AirSolver::components(Component* out, int max) const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("components");
    if (!mHasComponents) return 0;
    if (mRobin->q_pending) components_on_demand();   // S7 A11 (P-R21): the last Robin solve's Q and means, computed when asked
    const int n = int(mComponentTable->comp.size());
    for (int k = 0; k < n && k < max; ++k) out[k] = mComponentTable->comp[k];
    return n;
}

CommitInfo AirSolver::commit() {
    AIR_NVTX_RANGE("commit.air");   // S7 section 4.4
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (mSheet) throw std::logic_error("AirSolver::commit: the step has a sheet: it commits through commit(w_c, J_c)");
    check_in_step("commit");
    if (mCommitPending) throw std::logic_error("AirSolver::commit: the step's commit_device ran: finish_step ends it");
    const CommitInfo info = commit_body();
    read_step_record();   // S7 P2: the step's one synchronisation; the step's first error is thrown here (the step stays in progress)
    return commit_end(info);
}

// S7 Task 16: commit()'s statements before the record's read
CommitInfo AirSolver::commit_body() {
    IntervalCloser interval(*mIntervals, IntervalEvents::kCommit);   // the ledger's commit_ms (S7 P5); closed on a throw too (phase 2 Task 10)
    // FluidEuler::AdvanceCommit's two statements, the projection and AdvanceCommitEnd, with the committed x copied into channel 4
    // between them (AIRDUMP2's xc, S2 section 4.10: z, dead after the solve, and not written again while the grid is in the ring)
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    mFluid->project(grid, Tile::u_channel, mMeta->current_time, mWallBlocks->data(), mHasComponents ? mComponents.get() : nullptr);
    CopyLeafChannel(grid, Tile::x_channel, Tile::z_channel);
    mRobin->committed_xc = true;
    mRobin->committed_h = mRobin->step_h;   // S7 phase 2 Task 3 (P-RB6): the step size of the committed x in channel 4
    mRobin->x_is_robin = false;             // channel 0 is the commit's x
    mFluid->AdvanceCommitEnd(*mMeta);
    mMeta->current_time += mMeta->dt;
    // S7 A12: the commit's two maxima (CFL_Time's and the ledger's max_speed) as one reduction into the step's record
    VelocityLinfAsync(&mRecordDevice->max_speed, grid, Tile::u_channel, LEAF);
    interval.close();
    // the ledger (S2 section 4.10): no walls, so J_norm and mom_tan are 0
    AddSolve(mRow, mFluid->mLastSolve);
    mRow.commit_iters = mFluid->mLastSolve.iters;
    CommitInfo info;
    info.solve = ToSolveInfo(mFluid->mLastSolve);
    return info;
}

// S7 Task 16: after a commit's read of the record (read_step_record, or finish_step's on the driver's copy): dt_cfl from the record's
// largest speed (CFL_Time's expression, A12), and the step committed
CommitInfo AirSolver::commit_end(CommitInfo info) {
    info.dt_cfl = DtCfl(*mFluid->grid_ptrs.back(), mMeta->cfl, mRecordHost->max_speed);
    mLastDtCfl = info.dt_cfl;
    mInStep = false;
    mStepEnd = kStepEndCommitted;
    mCommitPending = false;
    return info;
}

// S7 section 9.2, D1, P-R19 (the plan's Task 16): the commit's statements without the record's read; the driver's step readback copies
// the record and finish_step reads it
// S7 Task 16's review M-5: the commit's host statements (the pocket correction, the datum's values, the readouts and the means) and
// its CommitInfo stay on the host, and w_c is downloaded and synchronised here: the spec's section 9.2 and the plan put the CommitInfo
// into the device record, the task's report (Rulings 2 and 3, handoff/s7/task-16-report.md) kept it on the host and the review
// accepted that; the Robin path's kernels serve most of a device commit for a step without a pocket. A recorded limitation, not a bug.
// S7 phase 2 Task 10 (the hand-off's addition, P-RB14) closes it for a step without a pocket: commit_device_body, on the device, its
// CommitInfo's solve in the record; a step with a pocket (the pocket correction's union-find and LDLT on the host, phase 3a's) keeps the
// host path above, w_c downloaded
void AirSolver::commit_device(const double* d_w_c, double* d_J_c) {
    AIR_NVTX_RANGE("commit.air");   // S7 section 4.4
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_in_step("commit");
    if (mCommitPending) throw std::logic_error("AirSolver::commit: step " + std::to_string(mSteps) + " is committed already (a second commit)");
    if (!mSheet) {
        mPendingCommit = commit_body();
        mCommitPending = true;
        mCommitOnDevice = false;
        return;
    }
    const int n = int(mSheet->host_walls.size());
    if (n > 0 && !d_w_c) throw std::invalid_argument("AirSolver::commit: w_c is required, one per wall");
    if (mHasComponents && mComponents->n_open == mComponents->n && !mForceHostCommit) {   // no pocket: the device path (P-RB14)
        mPendingCommit = commit_device_body(d_w_c, d_J_c);
        mCommitPending = true;
        mCommitOnDevice = true;
        return;
    }
    mCommitOnDevice = false;
    if (size_t(2 * n) > mCommitStageCap) {   // the pinned staging, grown by half again and noted (S7 P1)
        const size_t cap = size_t(2 * n) + size_t(n);
        const int calls = mCommitStage ? 2 : 1;   // the old block's cudaFreeHost and the new one's cudaMallocHost
        if (mCommitStage) cudaFreeHost(mCommitStage);
        mCommitStage = nullptr, mCommitStageCap = 0;
        Check(cudaMallocHost(reinterpret_cast<void**>(&mCommitStage), cap * sizeof(double)), "the commit's staging (cudaMallocHost)");
        mCommitStageCap = cap;
        NoteGrowth("the commit's pinned staging", cap * sizeof(double), calls);
    }
    double* w = mCommitStage;
    double* J = mCommitStage + n;
    if (n > 0) {   // w_c to the host: the commit's host statements (the pocket correction, the datum's values) read it
        Check(cudaMemcpyAsync(w, d_w_c, sizeof(double) * size_t(n), cudaMemcpyDeviceToHost, cudaStreamPerThread), "the commit's w_c (cudaMemcpyAsync)");
        Check(cudaStreamSynchronize(cudaStreamPerThread), "the commit's w_c (cudaStreamSynchronize)");
    }
    mPendingCommit = commit_body(w, J, mCommitWarm && mRobin->x_is_robin);   // S7 phase 2 Task 3 (P-RB7): warm under set_robin_warm
    mCommitPending = true;
    if (n > 0 && d_J_c)   // J_c to the driver, asynchronously (the staging is not written again before the step's synchronisation)
        Check(cudaMemcpyAsync(d_J_c, J, sizeof(double) * size_t(n), cudaMemcpyHostToDevice, cudaStreamPerThread), "the commit's J_c (cudaMemcpyAsync)");
}

CommitInfo AirSolver::finish_step(const void* host_record) {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mCommitPending) throw std::logic_error("AirSolver::finish_step: no commit_device before it");
    if (host_record == nullptr) throw std::invalid_argument("AirSolver::finish_step: host_record is null");
    std::memcpy(mRecordHost, host_record, sizeof(StepRecord));
    mRecordRead = true;   // as step_record_error: a read that throws is not repeated by the discard that follows
    // S7 phase 2 Task 10: the record must hold the commit's words (CommitSumsKernel's path word): a copy taken before the commit's work
    // would give a device commit a zero solve
    if ((mRecordHost->commit_on_device != 0) != mCommitOnDevice)
        throw std::logic_error(fmt::format("AirSolver::finish_step: the record's commit_on_device is {}, the step's commit took the {} path (a record "
                                           "copied before the commit's work?)",
                                           mRecordHost->commit_on_device, mCommitOnDevice ? "device" : "host"));
    static const std::vector<Wall> no_walls;
    ThrowStepError(*mRecordHost, mSheet ? mSheet->host_walls : no_walls, mRobin->wall_level, *mComponents);
    fill_row_from_record();
    CommitInfo info = mPendingCommit;
    if (mRecordHost->commit_on_device) {   // S7 phase 2 Task 10: the device commit's solve from the record; no pocket, no leak
        info.solve = ToSolveInfo(mRecordHost->commit);
        info.leak_sum_m3 = info.leak_max_m3 = 0;
    }
    return commit_end(info);
}

// S7 phase 2 Task 10 (the hand-off's addition, doc/aero-s7-measurements.md section 2.7; P-RB14, P-RB15): commit(w_c, J_c)'s statements
// (commit_body's below) for a step without a pocket, on device arrays and in their order, without a synchronisation or a host read of a
// device value of its own (air_solver.h: the dryers' face-count copy in applyVelocityBC, for any scene with a box solid, and the
// synchronous solve branch under the legacy profile and the CG graph's debug-log or crosscheck fallback are Cirrus's): the gauge terms'
// sizes; the datum u_f = w_c,f with the walls closed (CommitDatumAsync: no pocket, no correction; the input
// check deferred to the step's end); b, the recentring flags (no pocket: every component open, none recentred), the solve
// (projectSolveAsync at commit's 1e-6: with the CG graph its result stays in the solver's record) into the record's commit slot; P into
// channel 5 (WriteGaugeField); the gradient and the boundary conditions (u^{n+1}); J_x, J_c and D per wall (CommitReadoutAsync), J_c
// copied into the caller's d_J_c on the air's stream, J_norm and mom_tan's sums into the record (CommitSumsAsync); x_c into channel 4;
// the components' Q and means and last_commit_J left to be computed on demand; AdvanceCommitEnd, the time, max |u| into the record.
// Its CommitInfo's solve and leak (0, 0) come at finish_step from the record; the ledger row's from fill_row_from_record
CommitInfo AirSolver::commit_device_body(const double* d_w_c, double* d_J_c) {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    RobinState& robin = *mRobin;
    if (robin.J_prev_mat.size() != walls.size() || robin.K.size() != walls.size() || robin.gauge_jump.size() != walls.size())
        throw std::logic_error("AirSolver::commit: the step's gauge terms do not match its walls");
    IntervalCloser interval(*mIntervals, IntervalEvents::kCommit);   // the ledger's commit_ms (S7 P5)
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    WallBlock* blocks = mWallBlocks->data();
    const double rho = mFluid->mParams.mRho;
    const Wall* const d_walls = n > 0 ? Ptr(mSheet->d_walls) : nullptr;
    // S2 section 4.3, commit step 1: the datum (no pocket: w_c itself, the walls closed)
    CommitDatumAsync(grid, robin, blocks, n, d_w_c, Tile::u_channel);
    // step 2: b, the recentring flags (as commit_body's: skipped when already so), the solve into the record's commit slot
    mFluid->projectDivergence(grid, Tile::u_channel);
    if (!robin.identity_flags) SetRecentreFlags(*mComponents, *mComponentTable, nullptr);
    robin.identity_flags = true;
    // S7 phase 2 Task 3 (spec 7.3 (i), P-RB7): under set_robin_warm the solve starts from the step's last Robin solve's x (channel 0, when no
    // probe came after it); the commit's tolerance stays 1e-6 (its closed walls carry the no-leak property, CM section 5.5)
    const int warm = mCommitWarm && robin.x_is_robin ? 1 : 0;
    const bool on_device = mFluid->projectSolveAsync(grid, blocks, mComponents.get(), 1e-6, nullptr, warm != 0);
    WriteSolveSlot(on_device ? mFluid->mSolver.record_device() : nullptr, mFluid->mLastSolve, 1e-6, &mRecordDevice->commit, nullptr, cudaStreamPerThread,
                   nullptr, nullptr, warm, &mRecordDevice->warm_solves);
    // CM section 7.7: the step's pressure impulse per cell into channel 5 (no pocket: no level shift before it)
    {
        IntervalCloser gauge_interval(*mIntervals, IntervalEvents::kGaugeCell);   // RobinState::gauge_cell_ms (S7 P5)
        WriteGaugeField(grid, GaugeTraceGrid(*mFluid, robin), Material(*mLastWallBlocks, *mWallBlocks, *mSheet), mFluid->mParams.mFineLevel,
                        robin.step_h, Tile::x_channel, Tile::u_channel, kLastUNodeChannel, Tile::z_channel, kGaugeNodeChannel, Tile::tmp_channel);
        robin.committed_pc = true;
    }
    // step 3: the gradient through the face rule and the boundary conditions: u^{n+1}
    mFluid->projectGradient(grid, Tile::u_channel, mMeta->current_time, blocks);
    // step 4: J_x, J_c and D per wall, J_c to the caller (device to device), the air ledger's two sums (P-RB15)
    CommitReadoutAsync(grid, robin, d_walls, n, rho, Tile::x_channel, Ptr(mSheet->normals),
                      mTestCommitTriangles >= 0 ? mTestCommitTriangles : int(mSheet->normals.size()));
    if (n > 0 && d_J_c)
        Check(cudaMemcpyAsync(d_J_c, Ptr(robin.J_c_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToDevice, cudaStreamPerThread), "the commit's J_c (cudaMemcpyAsync)");
    CommitSumsAsync(robin, n);
    if (mCrosscheck.flags & kCheckCommitDevice) crosscheck_commit();
    CopyLeafChannel(grid, Tile::x_channel, Tile::z_channel);
    robin.committed_xc = true;
    robin.committed_h = robin.step_h;   // S7 phase 2 Task 3 (P-RB6): the step size of the committed x in channel 4
    robin.x_is_robin = false;           // channel 0 is the commit's x (then the vorticity: AdvanceCommitEnd)
    robin.q_pending = true;    // components(): Q from w_c_d, the means from channel 4, when asked (commit_body computes them here)
    robin.q_source = 1;
    robin.last_J_host_valid = false;   // last_commit_J(): J_c_d and commit_J_x_d downloaded when asked
    robin.last_J_walls = n;
    // the rest of Cirrus's step (the vorticity, which overwrites channels 0 to 2, the counters), and the time
    mFluid->AdvanceCommitEnd(*mMeta);
    mMeta->current_time += mMeta->dt;
    // S7 A12: the commit's two maxima (CFL_Time's and the ledger's max_speed) as one reduction into the step's record
    VelocityLinfAsync(&mRecordDevice->max_speed, grid, Tile::u_channel, LEAF);
    interval.close();
    return CommitInfo();   // its solve and leak at finish_step (the record's), dt_cfl at commit_end
}

// S7 phase 2 Task 10, P-R11 (kCheckCommitDevice, test-only): the device commit's datum, readouts and ledger sums against 83a5db6's host
// statements (commit_body's below) on downloads of the same w_c and sides and the sheet's normals: u_f by ReadQ, CorrectPockets and
// WriteDatum's kCommit line, gamma_f 0, J_x by ReadJ's loop, J_c, D and J_norm by commit_body's loop, mom's three sums by MomTanSums
// (MomTan's loop), each bit for bit
void AirSolver::crosscheck_commit() {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const size_t n = walls.size();
    RobinState& robin = *mRobin;
    const double rho = mFluid->mParams.mRho;
    const std::vector<double> w_c = Download(Ptr(robin.w_c_d), n, "crosscheck: w_c");
    std::vector<double> w = w_c;
    const std::vector<double> Q = ReadQ(*mComponentTable, walls, w.data(), robin.solid_flux);
    const PocketCorrection correction = CorrectPockets(*mComponentTable, walls, Q, robin.solid_abs_flux, mMeta->dt, w);
    const std::vector<float2> sides = Download(Ptr(robin.sides_d), n, "crosscheck: the commit's sides");
    std::vector<float> u(n), gamma(n, 0.f);
    std::vector<double> J_x(n), J(n), jumps(n);
    double J_norm = 0;
    for (size_t f = 0; f < n; ++f) {
        u[f] = float(w_c[f]) - float(correction.dc[f]);                                                         // WriteDatum's kCommit line
        J_x[f] = rho * walls[f].tau * walls[f].area * (double(sides[f].y) - double(sides[f].x));                  // ReadJ's loop
    }
    for (size_t f = 0; f < n; ++f) {   // commit_body's loop
        J[f] = J_x[f] - robin.J_prev_mat[f] - robin.K[f];
        jumps[f] = (double(sides[f].y) - double(sides[f].x)) - robin.gauge_jump[f];
        J_norm += std::abs(J[f]);
    }
    double m[3];
    MomTanSums(*mSheet, walls, jumps, rho, m);
    const StepRecord* const rec = mRecordDevice;
    CompareBits(mCrosscheck, "the commit's u_f", u, Download(Ptr(robin.u_d), n, "crosscheck: the commit's u"));
    CompareBits(mCrosscheck, "the commit's gamma_f", gamma, Download(Ptr(robin.gamma_d), n, "crosscheck: the commit's gamma"));
    CompareBits(mCrosscheck, "the commit's J_x", J_x, Download(Ptr(robin.commit_J_x_d), n, "crosscheck: the commit's J_x"));
    CompareBits(mCrosscheck, "the commit's J_c", J, Download(Ptr(robin.J_c_d), n, "crosscheck: the commit's J_c"));
    CompareBits(mCrosscheck, "the commit's D", jumps, Download(Ptr(robin.jumps_d), n, "crosscheck: the commit's D"));
    CompareBits(mCrosscheck, "the commit's J_norm", std::vector<double>{J_norm}, Download(&rec->commit_J_norm, 1, "crosscheck: the commit's J_norm"));
    CompareBits(mCrosscheck, "the commit's mom sums", std::vector<double>(m, m + 3), Download(&rec->commit_mom[0], 3, "crosscheck: the commit's mom"));
}

void AirSolver::robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info) {
    AIR_NVTX_RANGE("air.robin");   // S7 section 4.4, with its parts datum, divergence, solve and readout (robin_enqueue)
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet) throw std::logic_error("AirSolver::robin_solve: the solver has no sheet, so the step has no walls");
    check_in_step("robin_solve");
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    if (n > 0 && (!sigma_tilde || !beta)) throw std::invalid_argument("AirSolver::robin_solve: sigma_tilde and beta are required, one per wall");
    for (int w = 0; w < n; ++w)   // thrown at once, as 83a5db6 threw it (the device call defers it to the step's end)
        if (!(beta[w] > 0) || !std::isfinite(sigma_tilde[w]))
            throw std::invalid_argument(fmt::format("AirSolver::robin_solve: wall {}: beta {} (must be > 0), sigma_tilde {} (must be finite)", w, beta[w],
                                                    sigma_tilde[w]));
    check_robin_call("robin_solve", 1e-6, nullptr, 0);
    IntervalCloser interval(*mIntervals, IntervalEvents::kRobin);   // the ledger's robin_ms, summed over the step's solves (S7 P5); closed on a throw (phase 2 Task 10, Minor 5)
    RobinState& robin = *mRobin;
    // S7 A11 (the plan's Task 10): sigma~ and beta to the device through pinned staging (rewritten only after this call's readback)
    const double* d_sigma = nullptr;
    const double* d_beta = nullptr;
    if (n > 0) {
        double* const stage = robin.input_stage.as<double>(2 * size_t(n));
        std::memcpy(stage, sigma_tilde, size_t(n) * sizeof(double));
        std::memcpy(stage + n, beta, size_t(n) * sizeof(double));
        Check(cudaMemcpyAsync(Ptr(robin.sigma_in_d), stage, size_t(n) * sizeof(double), cudaMemcpyHostToDevice, cudaStreamPerThread), "sigma~'s upload");
        Check(cudaMemcpyAsync(Ptr(robin.beta_in_d), stage + n, size_t(n) * sizeof(double), cudaMemcpyHostToDevice, cudaStreamPerThread), "beta's upload");
        d_sigma = Ptr(robin.sigma_in_d), d_beta = Ptr(robin.beta_in_d);
    }
    // the solve on the device at 83a5db6's tolerance, then one packed readback: J and nu (when asked for) and the solve's words; its nu
    // check's failure in the solve's words only (thrown below), not in the step's word (fix round B). S7 phase 2 Task 3 (P-RB7): cold
    const int k = robin_enqueue(d_sigma, d_beta, 1e-6, nullptr, 0, false);
    double* const out = (n > 0 && (J_out || nu_out)) ? robin.output_stage.as<double>(2 * size_t(n)) : nullptr;
    RobinSweepWords* const words = robin.words_stage.as<RobinSweepWords>(1);
    if (out && J_out) Check(cudaMemcpyAsync(out, Ptr(robin.J_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToHost, cudaStreamPerThread), "J's readback");
    if (out && nu_out) Check(cudaMemcpyAsync(out + n, Ptr(robin.nu_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToHost, cudaStreamPerThread), "nu's readback");
    Check(cudaMemcpyAsync(words, &mRecordDevice->last_robin, sizeof(RobinSweepWords), cudaMemcpyDeviceToHost, cudaStreamPerThread), "the solve's words");
    Check(cudaStreamSynchronize(cudaStreamPerThread), "the Robin solve's readback");   // the call's one synchronisation (with the CG graph)
    mRobinHostRead |= 1ull << k;
    // CM section 7.7: nu = sigma~ + J / beta is the solve's own sigma_air + J_x / beta to round-off (checked by the readout kernel), thrown
    // at once with 83a5db6's message. S7 phase 1's final review (fix round B): the readout left the step's word as it was (defer_nu false),
    // so the step's end does not throw this failure again and an earlier device call's deferred failure stays pending (the word was
    // cleared here before, which erased it when host and device calls were mixed in one step)
    if (words->nu_bad_wall != kNoStepError) {
        throw std::logic_error(fmt::format("AirSolver::robin_solve: wall {}: nu = sigma~ + J / beta = {:.17g} is not the solve's sigma_air + J_x / beta = "
                                           "{:.17g}",
                                           words->nu_bad_wall, words->nu_bad[0], words->nu_bad[1]));
    }
    WarnNotConverged(words->solve, 1e-6);   // projectSolve's warning, at once as before
    if (out && J_out) std::memcpy(J_out, out, size_t(n) * sizeof(double));
    if (out && nu_out) std::memcpy(nu_out, out + n, size_t(n) * sizeof(double));
    if (info) *info = ToSolveInfo(words->solve);
    interval.close();
}

void AirSolver::robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm) {
    robin_device("robin_solve_device", d_sigma, d_beta, d_J, d_nu, tol, nullptr, warm);
}

void AirSolver::robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm) {
    if (!d_tol) throw std::invalid_argument("AirSolver::robin_solve_device_at: d_tol is required (the tolerance as a device double)");
    robin_device("robin_solve_device_at", d_sigma, d_beta, d_J, d_nu, 0.0, d_tol, warm);
}

void AirSolver::robin_device(const char* call, const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, const double* d_tol,
                             int warm) {
    AIR_NVTX_RANGE("air.robin");   // S7 section 4.4, with its parts datum, divergence, solve and readout (robin_enqueue)
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet) throw std::logic_error(fmt::format("AirSolver::{}: the solver has no sheet, so the step has no walls", call));
    check_in_step("robin_solve");
    check_robin_call(call, tol, d_tol, warm);
    const int n = int(mSheet->host_walls.size());
    if (n > 0 && (!d_sigma || !d_beta)) throw std::invalid_argument(fmt::format("AirSolver::{}: d_sigma and d_beta are required, one per wall", call));
    IntervalCloser interval(*mIntervals, IntervalEvents::kRobin);   // closed on a throw too (phase 2 Task 10)
    (void)robin_enqueue(d_sigma, d_beta, tol, d_tol, warm, true);   // a nu check's failure deferred to the step's end (the step's error word)
    // the outputs into the caller's arrays, device to device on the air's stream
    if (n > 0 && d_J) Check(cudaMemcpyAsync(d_J, Ptr(mRobin->J_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToDevice, cudaStreamPerThread), "d_J");
    if (n > 0 && d_nu) Check(cudaMemcpyAsync(d_nu, Ptr(mRobin->nu_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToDevice, cudaStreamPerThread), "d_nu");
    interval.close();
}

void AirSolver::check_robin_call(const char* call, double tol, const double* d_tol, int warm) const {
    // S7 phase 2 Task 3 (spec 7.3 (i)): warm 1 is the warm start (acceleration.robin_warm); 0 the cold solve
    if (warm != 0 && warm != 1) throw std::invalid_argument(fmt::format("AirSolver::{}: warm must be 0 or 1, got {}", call, warm));
    if (!d_tol && !(tol > 0)) throw std::invalid_argument(fmt::format("AirSolver::{}: tol must be > 0, got {}", call, tol));
    if (mRobin->J_prev_mat.size() != mSheet->host_walls.size() || mRobin->K.size() != mSheet->host_walls.size())
        throw std::logic_error(fmt::format("AirSolver::{}: the step's gauge terms do not match its walls", call));
    if (mRobinSolves >= kMaxRobinSolves)
        throw std::logic_error(fmt::format("AirSolver::{}: step {}'s Robin solve {} (a step holds at most {}: kMaxRobinSolves)", call, mSteps,
                                           mRobinSolves + 1, kMaxRobinSolves));
}

// S7 A11 (the plan's Task 10): the Robin solve of S2 section 4.3 on the device. 83a5db6's statements in their order, the host loops as
// kernels (robin.h's RobinDatumAsync and RobinReadoutAsync); its result in the step record's slot k and in the sweep words
int AirSolver::robin_enqueue(const double* d_sigma, const double* d_beta, double tol, const double* d_tol, int warm, bool defer_nu) {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    WallBlock* blocks = mWallBlocks->data();
    const double rho = mFluid->mParams.mRho;
    RobinState& robin = *mRobin;
    const Wall* const d_walls = Ptr(mSheet->d_walls);
    const int k = mRobinSolves++;
    mRobinTol[k] = d_tol ? std::numeric_limits<double>::quiet_NaN() : tol;   // S7 phase 2 Task 3: a device tolerance is the record's (robin_tol[k])
    // CM section 7.7: the air's datum sigma_air = sigma~ - (J_prev,mat + K) / beta, so that the solve's nu = sigma_air + J_x / beta is
    // sigma~ + J / beta with the step's J = J_x - J_prev,mat - K (beta = +infinity: sigma_air = sigma~); S2 section 4.3 steps 1-4: the
    // datum u_f = tau sigma_air with the Robin factor, b = D u*, the recentring flags, the solve
    std::optional<NvtxRange> part(std::in_place, "datum");
    RobinDatumAsync(grid, robin, blocks, d_walls, n, d_sigma, d_beta, rho, Tile::u_channel);
    part.emplace("divergence");
    mFluid->projectDivergence(grid, Tile::u_channel);
    part.emplace("solve");
    // the recentring groups need the gammas only with a pocket and more than one component: otherwise a group with an open component is
    // not recentred and a lone component is its own group, so that the flags without gammas are the same (and already set, identity_flags)
    const bool pockets = mComponents->n_open < mComponents->n;
    if (pockets && mComponents->n > 1) {
        std::vector<float> gamma(static_cast<size_t>(n));
        if (n > 0) {
            Check(cudaMemcpyAsync(gamma.data(), Ptr(robin.gamma_d), size_t(n) * sizeof(float), cudaMemcpyDeviceToHost, cudaStreamPerThread), "the gammas");
            Check(cudaStreamSynchronize(cudaStreamPerThread), "the gammas' download");
        }
        SetRecentreFlags(*mComponents, *mComponentTable, &gamma);
        robin.identity_flags = false;
    } else if (!robin.identity_flags) {
        SetRecentreFlags(*mComponents, *mComponentTable, nullptr);
        robin.identity_flags = true;
    }
    // S7 phase 2 Task 3 (spec 7.3 (i), P-RB6): a warm solve starts from channel 0, the step's last Robin solve's x; without one there (the
    // step's first Robin solve, or one after the probe) from the previous commit's x sampled on the new grid
    if (warm && !robin.x_is_robin) sample_warm_start();
    // with the CG graph the solve's result stays on the device (its record into slot k); the loop's (the legacy profile) into slot k by a
    // single-thread launch of its values. S7 phase 2 Task 3: at the device tolerance d_tol when given (P-RB1, P-RB2), warm (x0 from channel 0);
    // the slot's tolerance into the record's robin_tol[k] and a warm solve counted in warm_solves
    const bool on_device = mFluid->projectSolveAsync(grid, blocks, mComponents.get(), tol, d_tol, warm != 0);
    WriteSolveSlot(on_device ? mFluid->mSolver.record_device() : nullptr, mFluid->mLastSolve, tol, &mRecordDevice->robin[k],
                   &mRecordDevice->last_robin.solve, cudaStreamPerThread, &mRecordDevice->robin_tol[k], d_tol, warm, &mRecordDevice->warm_solves);
    // a recentred group's constant is a null vector of the operator, which the solve leaves where its iterations put it:
    // its mean of x is set to 0, so that the group's level (saved below for the commit) does not depend on them
    RecentrePerComponent(grid, Tile::x_channel, *mComponents);
    robin.x_is_robin = true;   // S7 phase 2 Task 3: channel 0 holds this solve's x, the next warm solve's x0
    // step 5: the readouts from x (channel 0); nothing is applied to u (step 6)
    part.emplace("readout");
    RobinReadoutAsync(grid, robin, d_walls, n, d_sigma, d_beta, rho, Tile::x_channel, defer_nu);
    if (pockets) {   // the components' Q and means at once: the commit's pocket level (CM section 5.5) needs the means
        std::vector<double> sigma_air(static_cast<size_t>(n));
        if (n > 0) Check(cudaMemcpy(sigma_air.data(), Ptr(robin.sigma_air_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToHost), "sigma_air");
        const std::vector<double> mean = ComponentMeans(grid, Tile::x_channel, *mComponents);
        std::vector<double> datum(static_cast<size_t>(n));
        for (int w = 0; w < n; ++w) datum[w] = walls[w].tau * sigma_air[w];
        const std::vector<double> Q = ReadQ(*mComponentTable, walls, datum.data(), robin.solid_flux);
        for (size_t c = 0; c < mComponentTable->comp.size(); ++c) mComponentTable->comp[c].Q = Q[c], mComponentTable->comp[c].mean_x = mean[c];
        robin.saved_mean = mean;   // the pockets' level for the commit (CM section 5.5)
        robin.level_saved = true;
        robin.q_pending = false;
    } else {
        robin.q_pending = true;   // components() computes them on demand (A11, P-R21)
        robin.q_source = 0;       // from this solve's sigma_air_d and channel 0 (S7 phase 2 Task 10: the device commit's are 1)
    }
    part.reset();
    if (mCrosscheck.flags & kCheckRobinDevice) crosscheck_robin(d_sigma, d_beta, k, on_device);
    return k;
}

// S7 phase 2 Task 3 (spec 7.3 (i), P-RB6): sweep 0's x0 into channel 0, the previous commit's x (channel 4 of the ring's previous grid)
// sampled on the new grid at the step's scale (WarmSampleScale), zeros without a previous grid
void AirSolver::sample_warm_start() {
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    HADeviceGrid<Tile>* const last = mFluid->grid_ptrs.size() >= 2 ? mFluid->grid_ptrs[mFluid->grid_ptrs.size() - 2].get() : nullptr;
    WarmSampleStartAsync(grid, last, WarmSampleScale(*mRobin, mFluid->mParams.mFlowMapStride), Tile::z_channel, Tile::x_channel);
}

// S7 phase 2 Task 3 (the calibration's reference, spec 7.3 (ii)): robin_enqueue's statements for the same problem, cold at 1e-6, without a
// slot, a count, an interval or a record word (RobinReferenceDatumAsync, RobinReferenceNuAsync: robin.h); channel 0 saved and put back
void AirSolver::robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters) {
    AIR_NVTX_RANGE("air.robin_reference");
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet) throw std::logic_error("AirSolver::robin_reference_device: the solver has no sheet, so the step has no walls");
    check_in_step("robin_solve");
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    if (n > 0 && (!d_sigma || !d_beta || !d_nu_ref))
        throw std::invalid_argument("AirSolver::robin_reference_device: d_sigma, d_beta and d_nu_ref are required, one per wall");
    if (!d_iters) throw std::invalid_argument("AirSolver::robin_reference_device: d_iters is required");
    RobinState& robin = *mRobin;
    if (robin.J_prev_mat.size() != walls.size() || robin.K.size() != walls.size())
        throw std::logic_error("AirSolver::robin_reference_device: the step's gauge terms do not match its walls");
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    WallBlock* blocks = mWallBlocks->data();
    const double rho = mFluid->mParams.mRho;
    const Wall* const d_walls = n > 0 ? Ptr(mSheet->d_walls) : nullptr;
    SaveLeafX(grid, robin, Tile::x_channel);   // the next warm solve's x0
    RobinReferenceDatumAsync(grid, robin, blocks, d_walls, n, d_sigma, d_beta, rho, Tile::u_channel);
    mFluid->projectDivergence(grid, Tile::u_channel);
    const bool pockets = mComponents->n_open < mComponents->n;   // the recentring flags as robin_enqueue's
    if (pockets && mComponents->n > 1) {
        std::vector<float> gamma(static_cast<size_t>(n));
        if (n > 0) {
            Check(cudaMemcpyAsync(gamma.data(), Ptr(robin.gamma_d), size_t(n) * sizeof(float), cudaMemcpyDeviceToHost, cudaStreamPerThread), "the gammas");
            Check(cudaStreamSynchronize(cudaStreamPerThread), "the gammas' download");
        }
        SetRecentreFlags(*mComponents, *mComponentTable, &gamma);
        robin.identity_flags = false;
    } else if (!robin.identity_flags) {
        SetRecentreFlags(*mComponents, *mComponentTable, nullptr);
        robin.identity_flags = true;
    }
    const bool on_device = mFluid->projectSolveAsync(grid, blocks, mComponents.get(), 1e-6, nullptr, false);
    WriteIterationsAsync(on_device ? mFluid->mSolver.record_device() : nullptr, mFluid->mLastSolve.iters, d_iters);
    RecentrePerComponent(grid, Tile::x_channel, *mComponents);
    RobinReferenceNuAsync(grid, robin, d_walls, n, d_sigma, d_beta, rho, Tile::x_channel, d_nu_ref);
    RestoreLeafX(grid, robin, Tile::x_channel);
}

// S7 A11, P-R11 (the plan's Task 10): the Robin solve's device readouts against 83a5db6's host loops (air_solver.cu:492-493, WriteDatum's
// loop, ReadJ's loop, :512-522 at 83a5db6) on downloads of the same inputs and of the device's sides: sigma_air, u_f, gamma_f, J_x, J and
// nu per wall bit for bit, and the slot against CgResult of the CG graph's record (when the solve ran on the graph without a readback)
void AirSolver::crosscheck_robin(const double* d_sigma, const double* d_beta, int slot, bool on_device) {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const size_t n = walls.size();
    const RobinState& robin = *mRobin;
    const double rho = mFluid->mParams.mRho;
    const std::vector<double> sigma = Download(d_sigma, n, "crosscheck: sigma~"), beta = Download(d_beta, n, "crosscheck: beta");
    const std::vector<float2> sides = Download(thrust::raw_pointer_cast(robin.sides_d.data()), n, "crosscheck: the sides");
    std::vector<double> sigma_air(n), J_x(n), J(n), nu(n);
    std::vector<float> u(n), gamma(n);
    for (size_t w = 0; w < n; ++w) {
        const Wall& f = walls[w];
        sigma_air[w] = sigma[w] - (robin.J_prev_mat[w] + robin.K[w]) / beta[w];                             // :493
        u[w] = float(f.tau * sigma_air[w]);                                                                // WriteDatum's loop
        gamma[w] = float(rho * f.area * f.tau * f.tau * std::sqrt(f.area) / beta[w]);
        J_x[w] = rho * walls[w].tau * walls[w].area * (double(sides[w].y) - double(sides[w].x));           // ReadJ's loop
        J[w] = J_x[w] - robin.J_prev_mat[w] - robin.K[w];                                                  // :512-516
        nu[w] = sigma[w] + J[w] / beta[w];
    }
    CompareBits(mCrosscheck, "sigma_air", sigma_air, Download(thrust::raw_pointer_cast(robin.sigma_air_d.data()), n, "crosscheck: sigma_air"));
    CompareBits(mCrosscheck, "u_f", u, Download(thrust::raw_pointer_cast(robin.u_d.data()), n, "crosscheck: u"));
    CompareBits(mCrosscheck, "gamma_f", gamma, Download(thrust::raw_pointer_cast(robin.gamma_d.data()), n, "crosscheck: gamma"));
    CompareBits(mCrosscheck, "J_x", J_x, Download(thrust::raw_pointer_cast(robin.J_x_d.data()), n, "crosscheck: J_x"));
    CompareBits(mCrosscheck, "J", J, Download(thrust::raw_pointer_cast(robin.J_d.data()), n, "crosscheck: J"));
    CompareBits(mCrosscheck, "nu", nu, Download(thrust::raw_pointer_cast(robin.nu_d.data()), n, "crosscheck: nu"));
    if (on_device) {   // the device's CgResult against the host's on the same record
        const CgRecord rec = Download(mFluid->mSolver.record_device(), 1, "crosscheck: the CG record")[0];
        const SolveResult host = CgResult(rec, rec.rel);   // S7 phase 2 Task 3: the tolerance the start read (a host or a device one)
        const SolveSlot dev = Download(&mRecordDevice->robin[slot], 1, "crosscheck: the slot")[0];
        CompareBits(mCrosscheck, "the slot's iterations", std::vector<int>{host.iters}, std::vector<int>{dev.iters});
        CompareBits(mCrosscheck, "the slot's convergence", std::vector<int>{host.converged ? 1 : 0}, std::vector<int>{dev.converged});
        CompareBits(mCrosscheck, "the slot's residual", std::vector<double>{host.residual}, std::vector<double>{dev.residual});
    }
}

// S7 A11 (P-R21): the last Robin solve's Q (the walls' tau sigma_air flux and the solids') and each component's mean of x (channel 0),
// as robin_solve computed them at 83a5db6 at each call; a step without a pocket computes them only when components() asks.
// S7 phase 2 Task 10 (q_source 1): the device commit's, as commit_body computes them there: Q from w_c (w_c_d: without a pocket the
// corrected w is w_c, the correction 0), the means of the committed x from channel 4 (CopyLeafChannel's copy of channel 0, the same
// floats: channel 0 holds the vorticity after AdvanceCommitEnd)
void AirSolver::components_on_demand() const {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const size_t n = walls.size();
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    const bool commit = mRobin->q_source == 1;
    std::vector<double> values(n);
    if (n > 0)
        Check(cudaMemcpy(values.data(), thrust::raw_pointer_cast(commit ? mRobin->w_c_d.data() : mRobin->sigma_air_d.data()), n * sizeof(double),
                         cudaMemcpyDeviceToHost),
              commit ? "components(): w_c" : "components(): sigma_air");
    std::vector<double> datum(n);
    if (commit) datum = values;
    else
        for (size_t w = 0; w < n; ++w) datum[w] = walls[w].tau * values[w];
    const std::vector<double> Q = ReadQ(*mComponentTable, walls, datum.data(), mRobin->solid_flux);
    const std::vector<double> mean = ComponentMeans(grid, commit ? Tile::z_channel : Tile::x_channel, *mComponents);
    for (size_t k = 0; k < mComponentTable->comp.size(); ++k) mComponentTable->comp[k].Q = Q[k], mComponentTable->comp[k].mean_x = mean[k];
    mRobin->q_pending = false;
}

CommitInfo AirSolver::commit(const double* w_c, double* J_c_out) {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet) return commit();   // a step without a sheet has no walls
    AIR_NVTX_RANGE("commit.air");   // S7 section 4.4
    check_in_step("commit");
    if (mCommitPending) throw std::logic_error("AirSolver::commit: the step's commit_device ran: finish_step ends it");
    const CommitInfo info = commit_body(w_c, J_c_out);
    read_step_record();   // S7 P2: the step's one synchronisation; the step's first error is thrown here (the step stays in progress)
    return commit_end(info);
}

// S7 Task 16: commit(w_c, J_c)'s statements before the record's read (w_c and J_c_out host arrays). S7 phase 2 Task 3: warm, the solve
// from the step's last Robin solve's x (channel 0; commit_device's host path under set_robin_warm)
CommitInfo AirSolver::commit_body(const double* w_c, double* J_c_out, bool warm) {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    if (n > 0 && !w_c) throw std::invalid_argument("AirSolver::commit: w_c is required, one per wall");
    for (int w = 0; w < n; ++w)
        if (!std::isfinite(w_c[w])) throw std::invalid_argument(fmt::format("AirSolver::commit: wall {}: w_c {} (must be finite)", w, w_c[w]));
    const int n_comp = mComponents->n, pockets = mComponents->n - mComponents->n_open;
    if (pockets > 0 && !mRobin->level_saved) throw std::logic_error("pocket level undefined: run robin_solve first");
    if (mRobin->J_prev_mat.size() != walls.size() || mRobin->K.size() != walls.size() || mRobin->gauge_jump.size() != walls.size())
        throw std::logic_error("AirSolver::commit: the step's gauge terms do not match its walls");
    IntervalCloser interval(*mIntervals, IntervalEvents::kCommit);   // the ledger's commit_ms (S7 P5); closed on a throw (phase 2 Task 10)
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    WallBlock* blocks = mWallBlocks->data();
    const double rho = mFluid->mParams.mRho;
    // S2 section 4.3, commit step 1: the pocket correction (CM section 5.5; w becomes the corrected w_c, in double), then the
    // datum u_f = w_c - the correction with the walls closed
    std::vector<double> w(w_c, w_c + n);
    const std::vector<double> Q = ReadQ(*mComponentTable, walls, w.data(), mRobin->solid_flux);
    const PocketCorrection correction = CorrectPockets(*mComponentTable, walls, Q, mRobin->solid_abs_flux, mMeta->dt, w);
    WriteDatum(grid, *mRobin, blocks, walls, DatumMode::kCommit, w_c, nullptr, correction.dc.data(), rho, Tile::u_channel);
    // step 2: b, every pocket recentred (no Robin wall: each is pure Neumann), the solve, each pocket's level
    mFluid->projectDivergence(grid, Tile::u_channel);
    if (!mRobin->identity_flags) SetRecentreFlags(*mComponents, *mComponentTable, nullptr);   // S7 Task 10: skipped when already so
    mRobin->identity_flags = true;
    mFluid->projectSolve(grid, blocks, mComponents.get(), warm);   // S7 phase 2 Task 3: warm under set_robin_warm (commit_device's host path)
    if (warm) CountWarmSolve(&mRecordDevice->warm_solves);
    const SolveResult solve = mFluid->mLastSolve;
    if (pockets > 0) {
        const std::vector<double> mean = ComponentMeans(grid, Tile::x_channel, *mComponents);
        std::vector<double> shift(n_comp, 0.0);
        for (int k = 0; k < n_comp; ++k)
            if (!mComponentTable->comp[k].open) shift[k] = mRobin->saved_mean[k] - mean[k];
        ShiftComponents(grid, *mComponents, shift, Tile::x_channel, *mRobin);
    }
    // CM section 7.7: the step's pressure impulse per cell, P = (x - xp) - h k on every INTERIOR leaf cell into channel 5 (the next
    // step's warm start), from the committed x and u* before the gradient (one kernel over the leaf tiles, with the previous commit's
    // x traced back at a phase above 0)
    IntervalCloser gauge_interval(*mIntervals, IntervalEvents::kGaugeCell);   // RobinState::gauge_cell_ms (S7 P5)
    WriteGaugeField(grid, GaugeTraceGrid(*mFluid, *mRobin), Material(*mLastWallBlocks, *mWallBlocks, *mSheet), mFluid->mParams.mFineLevel,
                    mRobin->step_h, Tile::x_channel, Tile::u_channel, kLastUNodeChannel, Tile::z_channel, kGaugeNodeChannel, Tile::tmp_channel);
    mRobin->committed_pc = true;
    gauge_interval.close();
    // step 3: the gradient through the face rule (the closed walls get nothing) and the boundary conditions: u^{n+1}
    mFluid->projectGradient(grid, Tile::u_channel, mMeta->current_time, blocks);
    // step 4: J_c, the step's pressure impulse (CM section 7.7: the gauge readout J_x less the step's gauge terms of begin_step), x_c
    // into channel 4, the table's Q after the correction and means
    std::vector<float2> sides;
    const std::vector<double> J_x = ReadJ(grid, *mRobin, walls, rho, Tile::x_channel, &sides);
    std::vector<double> J(n), jumps(n);
    double J_norm = 0;   // the ledger (S2 section 4.10): CM section 10's J_norm = sum_f |J_c,f|, in the walls' order
    for (int w = 0; w < n; ++w) {
        J[w] = J_x[w] - mRobin->J_prev_mat[w] - mRobin->K[w];
        jumps[w] = (double(sides[w].y) - double(sides[w].x)) - mRobin->gauge_jump[w];   // the step's jump of P, in x's units
        J_norm += std::abs(J[w]);
    }
    mRow.J_norm = J_norm;
    mRow.mom_tan = MomTan(*mSheet, walls, jumps, rho);
    if (J_c_out) std::copy(J.begin(), J.end(), J_c_out);
    mRobin->last_J_c = J;
    mRobin->last_J_x = J_x;
    mRobin->last_J_host_valid = true;   // S7 phase 2 Task 10: a host commit's J are the host vectors
    CopyLeafChannel(grid, Tile::x_channel, Tile::z_channel);
    mRobin->committed_xc = true;
    mRobin->committed_h = mRobin->step_h;   // S7 phase 2 Task 3 (P-RB6): the step size of the committed x in channel 4
    mRobin->x_is_robin = false;             // channel 0 is the commit's x
    const std::vector<double> Q_after = ReadQ(*mComponentTable, walls, w.data(), mRobin->solid_flux);
    const std::vector<double> mean_after = ComponentMeans(grid, Tile::x_channel, *mComponents);
    for (int k = 0; k < n_comp; ++k) mComponentTable->comp[k].Q = Q_after[k], mComponentTable->comp[k].mean_x = mean_after[k];
    mRobin->q_pending = false;   // S7 A11: the commit's Q and means replace the last Robin solve's
    // the rest of Cirrus's step (the vorticity, which overwrites channels 0 to 2, the counters), and the time
    mFluid->AdvanceCommitEnd(*mMeta);
    mMeta->current_time += mMeta->dt;
    // S7 A12: the commit's two maxima (CFL_Time's and the ledger's max_speed) as one reduction into the step's record
    VelocityLinfAsync(&mRecordDevice->max_speed, grid, Tile::u_channel, LEAF);
    interval.close();
    // the ledger (S2 section 4.10)
    AddSolve(mRow, solve);
    mRow.commit_iters = solve.iters;
    mRow.leak_sum_m3 = correction.leak_sum, mRow.leak_max_m3 = correction.leak_max;
    CommitInfo info;
    info.solve = ToSolveInfo(mFluid->mLastSolve);
    info.leak_sum_m3 = correction.leak_sum;
    info.leak_max_m3 = correction.leak_max;
    return info;
}

// S7 A2: the record's copy, the synchronisation and the step's first error as an exception, nullptr when the record is clean
// (read_step_record's first part); a failed copy or synchronisation throws at once
std::exception_ptr AirSolver::step_record_error() {
    mRecordRead = true;   // before the throw: a read that throws is not repeated by the discard that follows (restore_snapshot)
    if (cudaMemcpyAsync(mRecordHost, mRecordDevice, sizeof(StepRecord), cudaMemcpyDeviceToHost, cudaStreamPerThread) != cudaSuccess)
        throw std::runtime_error("AirSolver: the step record's copy (cudaMemcpyAsync)");
    const cudaError_t err = cudaStreamSynchronize(cudaStreamPerThread);
    if (err != cudaSuccess) throw std::runtime_error(std::string("AirSolver: the step's synchronisation: ") + cudaGetErrorString(err));
    static const std::vector<Wall> no_walls;
    try {
        ThrowStepError(*mRecordHost, mSheet ? mSheet->host_walls : no_walls, mRobin->wall_level, *mComponents);
    } catch (...) {
        return std::current_exception();
    }
    return nullptr;
}

void AirSolver::check_step_record() {   // the read and its throw (read_step_record's first part)
    if (const std::exception_ptr e = step_record_error()) std::rethrow_exception(e);
}

void AirSolver::read_step_record() {   // S7 P2: the step's one packed readback of the air (the host commits'; finish_step reads the driver's)
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_step_record();
    fill_row_from_record();
}

// read_step_record's second part (S7 Task 16): the ledger row from the record's host copy
void AirSolver::fill_row_from_record() {
    const StepRecord& r = *mRecordHost;
    mFluid->readStageTimes();
    mRow.reseeding_ms = mFluid->reseeding_time, mRow.particle_advection_ms = mFluid->particle_advection_time;
    mRow.adaptive_ms = mFluid->adaptive_time, mRow.p2g_ms = mFluid->p2g_time, mRow.nfm_ms = mFluid->nfm_advection_time;
    mRow.walls_ms = mIntervals->ms(IntervalEvents::kWalls) + mIntervals->ms(IntervalEvents::kGaugeWall);
    mRow.components_ms = mIntervals->ms(IntervalEvents::kComponents);
    mRow.robin_ms = mIntervals->ms(IntervalEvents::kRobin);
    mRow.probe_ms = mIntervals->ms(IntervalEvents::kProbe);
    mRow.commit_ms = mIntervals->ms(IntervalEvents::kCommit);
    mRobin->gauge_wall_ms = mIntervals->ms(IntervalEvents::kGaugeWall);
    mRobin->gauge_cell_ms = mIntervals->ms(IntervalEvents::kGaugeCell);
    mRow.max_speed = r.max_speed;
    mRow.n_locked_tiles = r.n_locked_tiles;
    // S7 A15 (the plan's Task 11): the step limit's counters into the ledger's five columns and the step's counts (with the advection at
    // walls' removals, BeginRow's from the step's StepInfo)
    mRow.particles_erased_level = r.particles_erased_level, mRow.particles_erased_outside = r.particles_erased_outside;
    mRow.nfm_samples = r.nfm_samples, mRow.nfm_samples_unresolved = r.nfm_samples_unresolved, mRow.nfm_samples_coarser = r.nfm_samples_coarser;
    NfmTraceCollect(mSteps, r.nfm_samples_unresolved);   // S7 phase 2 Task 10b: empty in the default build
    mStepLimitCounts.particles_erased_level = r.particles_erased_level;
    mStepLimitCounts.particles_erased_outside = r.particles_erased_outside;
    mStepLimitCounts.particles_removed_at_walls = mRow.particles_removed_at_walls;
    mStepLimitCounts.nfm_samples = r.nfm_samples;
    mStepLimitCounts.nfm_samples_unresolved = r.nfm_samples_unresolved;
    mStepLimitCounts.nfm_samples_coarser = r.nfm_samples_coarser;
    // S7 phase 2 Task 10 (P-RB15): a device commit's ledger columns from the record, as commit_body writes them (its solve first, as there
    // before the Robin slots below; mom_tan MomTan's last line on the record's three sums; no pocket: no leak), and projectSolve's warning
    // for its solve when it did not converge (projectSolveAsync gives none)
    if (r.commit_on_device) {
        AddSolve(mRow, r.commit);
        mRow.commit_iters = r.commit.iters;
        mRow.J_norm = r.commit_J_norm;
        mRow.mom_tan = std::sqrt(r.commit_mom[0] * r.commit_mom[0] + r.commit_mom[1] * r.commit_mom[1] + r.commit_mom[2] * r.commit_mom[2]);
        mRow.leak_sum_m3 = mRow.leak_max_m3 = 0;
        WarnNotConverged(r.commit, 1e-6);
    }
    // S7 A11 (the plan's Task 10): the step's Robin solves from their slots (the ledger's poisson_iters and poisson_residual, S2 section
    // 4.10: an integer sum and a maximum, in any order), projectSolve's warning for a device call's solve that did not converge (a host
    // call warned at its readback)
    for (int k = 0; k < mRobinSolves; ++k) {
        AddSolve(mRow, r.robin[k]);
        // S7 phase 2 Task 3: each solve's own tolerance as its start read it (a device tolerance is the record's only), spec 3.3's
        // "each Robin solve's <= its own tolerance" in the log
        if (!((mRobinHostRead >> k) & 1ull)) WarnNotConverged(r.robin[k], r.robin_tol[k]);
    }
    // S7 A13: the probe's ledger columns from the record (S2 section 4.10, CM section 10): probe, probe_iters (its three solves'),
    // m_a_trace = sum m_a, m_a_heave = M_zz; a step without a probe (or whose probe had no walls) keeps 0
    if (mProbeWalls) {
        mRow.probe = 1;
        mRow.probe_iters = r.probe[0].iters + r.probe[1].iters + r.probe[2].iters;
        mRow.m_a_trace = r.probe_m_a_sum;
        mRow.m_a_heave = r.probe_M[2];
    }
    mRow.adapt_passes = mFluid->mAdaptPasses;   // S7 A8: the step's refine and coarsen passes (FluidEuler's count, a host value)
    // S7 A10: the labelling's passes, the device's count (was mComponents->passes at begin_step), and the Warn components.cu logged
    mRow.labelling_passes = r.labelling_passes;
    if (r.labelling_passes > kComponentPassesWarn)
        Warn("air: the component labelling took {} passes (more than {}), {} leaf tiles", r.labelling_passes, kComponentPassesWarn,
             int(mComponents->leaf_tiles.size()));
    // S7 Task 9 (folded from Task 8's review, M-4): the allocation calls of the air's noted growths since the previous row (the process's
    // tally), so that the counting run sets the coupled ledger's api_allocs against the air's share from the ledgers alone
    const long long calls = Growths().calls;
    mRow.growth_calls = calls - mGrowthCallsSeen;
    mGrowthCallsSeen = calls;
}

void AirSolver::set_labelling_graph(bool on) { mLabellingGraph = on; }

void AirSolver::set_force_host_commit(bool on) { mForceHostCommit = on; }   // S7 phase 2 Task 10, test-only
void AirSolver::set_test_commit_triangles(int n_tri) { mTestCommitTriangles = n_tri; }   // S7 phase 2 Task 5 (Task 10 review M2), test-only

void AirSolver::set_labelling_cap(int passes) {
    if (passes < 1) throw std::invalid_argument(fmt::format("AirSolver::set_labelling_cap: {} passes (at least 1)", passes));
    mLabellingCap = passes;
}

double AirSolver::last_dt_cfl() const { return mLastDtCfl; }

StepLimitCounts AirSolver::step_limit_counts() const { return mStepLimitCounts; }   // S7 A15 (Task 11)

void AirSolver::set_sync_timers(bool on) {
    mIntervals->set_sync(on);
    mFluid->mStageEvents.set_sync(on);
}

Crosscheck& AirSolver::crosscheck() { return mCrosscheck; }

void AirSolver::set_cg_graph(bool on) {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    mFluid->mSolver.use_graph = on;
    mRow.cg_graph = on ? 1 : 0;
}

void AirSolver::set_probe_tol(double tol) {
    if (!(tol > 0 && tol <= 1e-2))
        throw std::invalid_argument(fmt::format("AirSolver::set_probe_tol: probe_tol must be in (0, 1e-2], got {}", tol));
    mProbeTol = tol;
}

void AirSolver::set_multigrid(int level_iters, int cycle, int coarsest_iters) {   // S7 phase 2 Task 4 (spec 7.3 (iii), P-RB10)
    join_probe();   // S7 phase 2 Task 5b's contract: a call of the solver joins first
    if (level_iters < 1)
        throw std::invalid_argument(
            fmt::format("AirSolver::set_multigrid: level_iters (acceleration.mg_level_iters) must be >= 1, got {}", level_iters));
    if (cycle != 0 && cycle != 1)
        throw std::invalid_argument(
            fmt::format("AirSolver::set_multigrid: cycle (acceleration.mg_cycle) must be 0 (V) or 1 (W), got {}", cycle));
    if (coarsest_iters < 2 || coarsest_iters % 2 != 0)
        throw std::invalid_argument(fmt::format("AirSolver::set_multigrid: coarsest_iters (acceleration.mg_coarsest_iters) must be even and "
                                                ">= 2 (the coarsest level's two halves), got {}", coarsest_iters));
    mFluid->mMgLevelIters = level_iters;
    mFluid->mMgCycle = cycle;
    mFluid->mMgCoarsestIters = coarsest_iters;
}

void AirSolver::set_robin_warm(bool on) {   // S7 phase 2 Task 3 (acceleration.robin_warm): commit_device's warm start
    join_probe();   // S7 phase 2 Task 5b's contract: a call of the solver joins first
    mCommitWarm = on;
}

int AirSolver::record_warm_solves(const void* host_record) const {   // S7 phase 2 Task 3 (P-RB19): the ledger's poisson_warm
    if (!host_record) throw std::invalid_argument("AirSolver::record_warm_solves: host_record is null (a downloaded step_record_device())");
    return static_cast<const StepRecord*>(host_record)->warm_solves;
}

const void* AirSolver::step_record_device() const { return mRecordDevice; }

std::size_t AirSolver::step_record_bytes() const { return sizeof(StepRecord); }

void AirSolver::warm_start_J(double* J0_out) const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("warm_start_J");
    // S2 section 8: the previous commit's P, on the grid before the newest, at the walls of the step in progress. After the step's
    // commit that grid holds the P of the commit before last, which the call would return at the last step's walls, a step late and
    // silently; after a discard there are no walls
    if (!mInStep)
        throw std::logic_error("AirSolver::warm_start_J: no step in progress (warm_start_J runs between begin_step and the step's commit or discard): "
                               "begin_step first");
    if (!mSheet) return;   // no walls
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    if (n == 0) return;
    if (!J0_out) throw std::invalid_argument("AirSolver::warm_start_J: J0_out is required, one per wall");
    if (!mRobin->last_has_pc || mFluid->grid_ptrs.size() < 2) {   // no previous P (the first step, a commit without a sheet): J0 = 0
        std::fill(J0_out, J0_out + n, 0.0);
        return;
    }
    // S7 A11 (the plan's Task 10): the device version into the Robin state's J0_d, then one readback (one synchronisation, as the
    // sides' download of 83a5db6)
    RobinState& robin = *mRobin;
    warm_start_enqueue(Ptr(robin.J0_d));
    double* const out = robin.output_stage.as<double>(size_t(n));
    Check(cudaMemcpyAsync(out, Ptr(robin.J0_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToHost, cudaStreamPerThread), "J0's readback");
    Check(cudaStreamSynchronize(cudaStreamPerThread), "the warm start's readback");
    std::memcpy(J0_out, out, size_t(n) * sizeof(double));
}

void AirSolver::warm_start_J_device(double* d_J0) const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("warm_start_J");
    if (!mInStep)
        throw std::logic_error("AirSolver::warm_start_J: no step in progress (warm_start_J runs between begin_step and the step's commit or discard): "
                               "begin_step first");
    if (!mSheet) return;   // no walls
    const int n = int(mSheet->host_walls.size());
    if (n == 0) return;
    if (!d_J0) throw std::invalid_argument("AirSolver::warm_start_J_device: d_J0 is required, one per wall");
    warm_start_enqueue(d_J0);
}

// S7 A11 (the plan's Task 10): the warm start of CM sections 5.6, 7.7 on the device (robin.h's WarmStartJAsync): without a previous P (the
// first step, a commit without a sheet) zeros (0.0 is all-zero bits), else the previous step's pressure impulse on the current walls from its
// P (channel 5 of the previous grid)
void AirSolver::warm_start_enqueue(double* d_J0) const {
    const int n = int(mSheet->host_walls.size());
    if (!mRobin->last_has_pc || mFluid->grid_ptrs.size() < 2) {
        Check(cudaMemsetAsync(d_J0, 0, size_t(n) * sizeof(double), cudaStreamPerThread), "the warm start's zeros");
    } else {
        HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
        HADeviceGrid<Tile>& last = *mFluid->grid_ptrs[mFluid->grid_ptrs.size() - 2];
        WarmStartJAsync(grid, last, *mRobin, thrust::raw_pointer_cast(mSheet->d_walls.data()), n, mFluid->mParams.mRho, Tile::tmp_channel, d_J0);
    }
    if (mCrosscheck.flags & kCheckRobinDevice) crosscheck_warm_start(d_J0);
}

// S7 A11, P-R11: the warm start's J0 against WarmStartJ's host loop on the downloaded sides (0 without a previous P), bit for bit
void AirSolver::crosscheck_warm_start(const double* d_J0) const {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const size_t n = walls.size();
    std::vector<double> J0(n, 0.0);
    if (mRobin->last_has_pc && mFluid->grid_ptrs.size() >= 2) {
        const std::vector<float2> sides = Download(thrust::raw_pointer_cast(mRobin->sides_d.data()), n, "crosscheck: the warm start's sides");
        const double rho = mFluid->mParams.mRho;
        for (size_t w = 0; w < n; ++w) J0[w] = rho * walls[w].tau * walls[w].area * (double(sides[w].y) - double(sides[w].x));
    }
    CompareBits(mCrosscheck, "J0", J0, Download(d_J0, n, "crosscheck: J0"));
}

int AirSolver::flowmap_phase() const {
    check_not_failed("flowmap_phase");   // S2 section 8: after a failed begin_step every call but discard and restore throws
    return mFluid->time_step_counter % mFluid->mParams.mFlowMapStride;
}

// S7 phase 2 Task 10: after a device commit, its J_c and J_x (J_c_d, commit_J_x_d, its step's walls) downloaded once, when asked (the
// tests, air_run's report, the snapshot): the arrays are written by the device commit only, so a later step's Robin solves leave them
const std::vector<double>& AirSolver::last_commit_J() const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    RobinState& robin = *mRobin;
    if (!robin.last_J_host_valid) {
        const size_t n = size_t(robin.last_J_walls);
        robin.last_J_c.assign(n, 0.0);
        robin.last_J_x.assign(n, 0.0);
        if (n > 0) {
            Check(cudaMemcpy(robin.last_J_c.data(), Ptr(robin.J_c_d), n * sizeof(double), cudaMemcpyDeviceToHost), "last_commit_J: J_c");
            Check(cudaMemcpy(robin.last_J_x.data(), Ptr(robin.commit_J_x_d), n * sizeof(double), cudaMemcpyDeviceToHost), "last_commit_J: J_x");
        }
        robin.last_J_host_valid = true;
    }
    return robin.last_J_c;
}

ProbeInfo AirSolver::probe(double* m_a_out) {
    AIR_NVTX_RANGE("air.probe");   // S7 section 4.4
    join_probe();   // S7 phase 2 Task 5b
    if (!mSheet) throw std::logic_error("AirSolver::probe: the solver has no sheet, so the step has no walls");
    check_in_step("probe");
    if (mProbed) throw std::logic_error(fmt::format("AirSolver::probe: step {} is probed already (at most one probe per step)", mSteps));
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    if (n > 0 && !m_a_out) throw std::invalid_argument("AirSolver::probe: m_a_out is required, one per wall");
    const int interval = OpenInterval(*mIntervals, IntervalEvents::kProbe);   // the ledger's probe_ms (S7 P5)
    ProbeInfo info;
    if (n > 0) {
        // S7 A13 (the plan's Task 10): the device version into the Robin state's m_a_d, then one packed readback: m_a, the three solves'
        // slots and the sums (the record's probe..probe_m_a_sum, one contiguous copy), one synchronisation
        RobinState& robin = *mRobin;
        probe_enqueue(cudaStreamPerThread);   // in place (the readback follows)
        double* const out = robin.output_stage.as<double>(size_t(n));
        const char* const first = reinterpret_cast<const char*>(&mRecordDevice->probe[0]);
        const size_t bytes = size_t(reinterpret_cast<const char*>(&mRecordDevice->probe_m_a_sum + 1) - first);
        char* const words = static_cast<char*>(robin.words_stage.reserve(bytes));
        Check(cudaMemcpyAsync(out, Ptr(robin.m_a_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToHost, cudaStreamPerThread), "m_a's readback");
        Check(cudaMemcpyAsync(words, first, bytes, cudaMemcpyDeviceToHost, cudaStreamPerThread), "the probe's words");
        Check(cudaStreamSynchronize(cudaStreamPerThread), "the probe's readback");
        StepRecord r;   // the copied range only
        std::memcpy(reinterpret_cast<char*>(&r.probe[0]), words, bytes);
        std::memcpy(m_a_out, out, size_t(n) * sizeof(double));
        for (int d = 0; d < 3; ++d) info.solve[d] = ToSolveInfo(r.probe[d]), info.M[d] = r.probe_M[d];
        info.m_a_sum = r.probe_m_a_sum;
        info.trace = info.M[0] + info.M[1] + info.M[2];
        info.probed = 1;
    }
    mProbed = true;   // the ledger's probe columns: from the record at the step's end (read_step_record)
    mIntervals->close(interval);
    return info;
}

void AirSolver::probe_device(double* d_m_a) {
    AIR_NVTX_RANGE("air.probe");   // S7 section 4.4
    join_probe();   // S7 phase 2 Task 5b
    if (!mSheet) throw std::logic_error("AirSolver::probe: the solver has no sheet, so the step has no walls");
    check_in_step("probe");
    if (mProbed) throw std::logic_error(fmt::format("AirSolver::probe: step {} is probed already (at most one probe per step)", mSteps));
    const int n = int(mSheet->host_walls.size());
    if (n > 0 && !d_m_a) throw std::invalid_argument("AirSolver::probe_device: d_m_a is required, one per wall");
    // S7 phase 2 Task 5b (spec 7.5's measured option): on the solver's own stream when asked, with walls, the CG graph (the loop CG
    // synchronises the per-thread stream and reads on the host) and no crosscheck of the probe (its downloads read the host)
    const bool own = mProbeStreamOn && n > 0 && mFluid->mSolver.graphAsync() && (mCrosscheck.flags & kCheckRobinDevice) == 0;
    if (!own) {   // in place: Task 10's statements
        const int interval = OpenInterval(*mIntervals, IntervalEvents::kProbe);
        if (n > 0) {
            probe_enqueue(cudaStreamPerThread);
            Check(cudaMemcpyAsync(d_m_a, Ptr(mRobin->m_a_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToDevice, cudaStreamPerThread), "d_m_a");
        }
        mProbed = true;
        mIntervals->close(interval);
        return;
    }
    const cudaStream_t s = mProbeStream;
    // the fence in: the stream waits for the per-thread stream's work so far (begin_step's walls, grid, normals and components, the
    // warm start's sides, and the neighbour tiles the solves read, made current there first: EnsureNeighborTiles)
    EnsureNeighborTiles(*mFluid->grid_ptrs.back());
    Check(cudaEventRecord(mProbeReady, cudaStreamPerThread), "the probe's fence in (record)");
    Check(cudaStreamWaitEvent(s, mProbeReady, 0), "the probe's fence in (wait)");
    const int interval = OpenInterval(*mIntervals, IntervalEvents::kProbe, s);   // the ledger's probe_ms: the probe's time on its stream
    try {
        probe_enqueue(s);
        Check(cudaMemcpyAsync(d_m_a, Ptr(mRobin->m_a_d), size_t(n) * sizeof(double), cudaMemcpyDeviceToDevice, s), "d_m_a");
    } catch (...) {   // the stream's work so far is joined as a whole probe's (the fence out recorded after it)
        mIntervals->close(interval, s);
        (void)cudaEventRecord(mProbeDone, s);
        mProbeInFlight = true;
        throw;
    }
    mProbed = true;
    mIntervals->close(interval, s);
    // the fence out: join_probe_device, or the solver's next call, makes the legacy and the per-thread streams wait for it
    Check(cudaEventRecord(mProbeDone, s), "the probe's fence out");
    mProbeInFlight = true;
}

void AirSolver::set_probe_stream(bool on) {   // S7 phase 2 Task 5b
    join_probe();
    if (on && mProbeStream == nullptr) {
        cudaStream_t s = nullptr;
        cudaEvent_t ready = nullptr, done = nullptr;
        Check(cudaStreamCreateWithFlags(&s, cudaStreamNonBlocking), "the probe's stream");
        if (cudaEventCreateWithFlags(&ready, cudaEventDisableTiming) != cudaSuccess || cudaEventCreateWithFlags(&done, cudaEventDisableTiming) != cudaSuccess) {
            if (ready) (void)cudaEventDestroy(ready);
            (void)cudaStreamDestroy(s);
            Check(cudaErrorMemoryAllocation, "the probe's fences' events");
        }
        mProbeStream = s, mProbeReady = ready, mProbeDone = done;
    }
    mProbeStreamOn = on;
}

void AirSolver::join_probe_device() { join_probe(); }

// S7 phase 2 Task 5b: the legacy stream (the driver's, its carry fold reading d_m_a) and the per-thread stream (the air's later work) wait
// for the probe's end; no host wait
void AirSolver::join_probe() const {
    if (!mProbeInFlight) return;
    mProbeInFlight = false;
    Check(cudaStreamWaitEvent(cudaStreamLegacy, mProbeDone, 0), "the probe's join (the legacy stream)");
    Check(cudaStreamWaitEvent(cudaStreamPerThread, mProbeDone, 0), "the probe's join (the per-thread stream)");
}

// S7 A13 (the plan's Task 10): the added-mass probe of S2 section 4.8 on the device, 83a5db6's statements in their order (robin.h's
// ProbeRhsAsync, ProbeTermAsync, ProbeSumsAsync): per direction d, nu^(d)_f = n_f . e_d (the sheet's float normals, on the device) and the
// right-hand side C nu^(d) from the walls, 0 on a side in a pocket; L q = -C nu with the walls closed (Cirrus's A x = C nu, x = -q / rho;
// with the CG graph without the host's readback), its SolveInfo into the record's probe slot d; x := 0 on the pockets; the readout and the
// running sum per wall; then m_a = max(0, -sum_d nu^(d) (C^T q^(d))) into d_m_a (the Robin state's m_a_d) and M and sum m_a into the record.
// With kCheckRobinDevice, 83a5db6's loops on the downloaded normals, sides and components compare nu^(d), (C^T q^(d)), m_a, M and sum m_a.
// S7 phase 2 Task 5b: every launch on stream (the per-thread stream in place; the solver's own stream from probe_device's own branch,
// which never runs the crosscheck)
void AirSolver::probe_enqueue(cudaStream_t s) {
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    HADeviceGrid<Tile>& grid = *mFluid->grid_ptrs.back();
    const double rho = mFluid->mParams.mRho;
    RobinState& robin = *mRobin;
    const Wall* const d_walls = Ptr(mSheet->d_walls);
    const int n_open = mComponents->n_open;
    const bool check = (mCrosscheck.flags & kCheckRobinDevice) != 0;
    std::vector<float2> check_sides[3], check_values[3];   // the crosscheck's downloads of each direction's (test-only)
    for (int d = 0; d < 3; ++d) {
        ProbeRhsAsync(grid, robin, d_walls, n, d, Ptr(mSheet->normals), Ptr(mSheet->d_wall_comp), n_open, Tile::b_channel, s);
        if (check) check_values[d] = Download(Ptr(robin.values_d), size_t(n), "crosscheck: the probe's right-hand side");
        SolveResult sync;
        // S7 A3: the solver's one GMGSolver; phase 2 Task 5: the probe's tolerance; phase 2 Task 4 (P-RB10): the air's multigrid settings
        const bool on_device = SolveWallsClosedAsync(mFluid->mSolver, grid, &sync, mProbeTol, mFluid->mMgLevelIters, mFluid->mMgCycle,
                                                     mFluid->mMgCoarsestIters, s);
        WriteSolveSlot(on_device ? mFluid->mSolver.record_device() : nullptr, sync, mProbeTol, &mRecordDevice->probe[d], nullptr, s);
        if (n_open < mComponents->n) ZeroComponentCells(grid, *mComponents, n_open, Tile::x_channel, s);
        ProbeTermAsync(grid, robin, d_walls, n, d, rho, Tile::x_channel, s);
        if (check) check_sides[d] = Download(Ptr(robin.sides_d), size_t(n), "crosscheck: the probe's sides");
    }
    ProbeSumsAsync(robin, n, s);
    mProbeWalls = n > 0;
    robin.probe_walls = n;   // the test hook LastProbe reads its arrays
    robin.x_is_robin = false;   // S7 phase 2 Task 3: channel 0 is the probe's x (both of probe_device's branches): the next warm solve samples
    if (!check) return;
    // 83a5db6's loops (air_solver.cu:665-691 at 83a5db6) on the downloaded normals, sides and components
    const thrust::host_vector<float3> normals = mSheet->normals;
    std::vector<double> nu(3 * size_t(n)), ctq(3 * size_t(n)), term(size_t(n), 0.0), m_a(static_cast<size_t>(n)), M(3, 0.0);
    double m_a_sum = 0;
    std::vector<float> values_h, values_d;
    for (int d = 0; d < 3; ++d)
        for (int w = 0; w < n; ++w) {
            const float3 nt = normals[walls[w].triangle];
            const double v = d == 0 ? nt.x : (d == 1 ? nt.y : nt.z);
            nu[size_t(d) * n + w] = v;
            const double flux = walls[w].area * walls[w].tau * v;
            const std::pair<int, int>& comp = mComponentTable->wall_components[w];
            values_h.push_back(comp.first < n_open ? float(flux) : 0.f), values_h.push_back(comp.second < n_open ? float(-flux) : 0.f);
            values_d.push_back(check_values[d][w].x), values_d.push_back(check_values[d][w].y);
            const float2 s = check_sides[d][w];
            ctq[size_t(d) * n + w] = rho * walls[w].tau * walls[w].area * (double(s.y) - double(s.x));
            const double e = -v * ctq[size_t(d) * n + w];
            M[d] += e;
            term[w] += e;
        }
    for (int w = 0; w < n; ++w) {
        m_a[w] = std::max(0.0, term[w]);
        m_a_sum += m_a[w];
    }
    const StepRecord* const rec = mRecordDevice;
    CompareBits(mCrosscheck, "the probe's nu", nu, Download(Ptr(robin.probe_nu_d), 3 * size_t(n), "crosscheck: the probe's nu"));
    CompareBits(mCrosscheck, "the probe's right-hand side", values_h, values_d);
    CompareBits(mCrosscheck, "the probe's C^T q", ctq, Download(Ptr(robin.probe_ctq_d), 3 * size_t(n), "crosscheck: the probe's C^T q"));
    CompareBits(mCrosscheck, "m_a", m_a, Download(Ptr(robin.m_a_d), size_t(n), "crosscheck: m_a"));
    CompareBits(mCrosscheck, "M", M, Download(&rec->probe_M[0], 3, "crosscheck: M"));
    CompareBits(mCrosscheck, "sum m_a", std::vector<double>{m_a_sum}, Download(&rec->probe_m_a_sum, 1, "crosscheck: sum m_a"));
}

StepInfo AirSolver::begin_prescribed(double t, double h) {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet || !mSceneSheets)
        throw std::logic_error("AirSolver::begin_prescribed: the solver has no scene sheets (a sheet from set_sheet: pass its state to begin_step)");
    check_not_in_step("begin_prescribed");   // before the step's sheet state is written
    const std::vector<double> x = mSceneSheets->positions(t), v = mSceneSheets->velocity(t, h);
    mSheet->prescribed_x.assign(x.begin(), x.end());
    mSheet->prescribed_v.assign(v.begin(), v.end());
    mSheet->prescribed_known.assign(mSceneSheets->known.begin(), mSceneSheets->known.end());
    const StepInfo b = begin_step(t, h, thrust::raw_pointer_cast(mSheet->prescribed_x.data()), thrust::raw_pointer_cast(mSheet->prescribed_v.data()),
                                  thrust::raw_pointer_cast(mSheet->prescribed_known.data()));
    // N v per wall, n_f . v at the crossing: the datum's own value (S2 section 3.2)
    mRobin->prescribed_nv = WallNormalSpeeds(*mSheet, mSheet->host_walls, v.data());
    return b;
}

std::pair<StepInfo, CommitInfo> AirSolver::step_prescribed(double t, double h, ProbeInfo* probe_info) {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    if (!mSheet) {
        const StepInfo b = begin_step(t, h);
        return {b, commit()};
    }
    if (!mSceneSheets) throw std::logic_error("AirSolver::step_prescribed: the sheet came from set_sheet: pass its state to begin_step");
    const StepInfo b = begin_prescribed(t, h);
    const std::vector<Wall>& walls = mSheet->host_walls;
    const int n = int(walls.size());
    if (probe_info) {   // S2 section 4.8: the probe between begin_step and commit (its m_a stays in the Robin state)
        std::vector<double> m_a(n);
        *probe_info = probe(m_a.data());
    }
    const std::vector<double>& nv = mRobin->prescribed_nv;
    // S2 section 3.2: with a pocket, one Robin solve at the walls' default beta = sigma_s A |tau| defines the pockets' level
    // (a wall of tau 0 carries no flux: closed, beta infinite)
    if (b.n_pockets > 0) {
        std::vector<double> beta(n);
        for (int w = 0; w < n; ++w)
            beta[w] = walls[w].tau == 0 ? std::numeric_limits<double>::infinity()
                                        : mSceneSheets->sigma_s[walls[w].triangle] * walls[w].area * std::abs(walls[w].tau);
        robin_solve(nv.data(), beta.data(), nullptr, nullptr, nullptr);
    }
    std::vector<double> w_c(n);
    for (int w = 0; w < n; ++w) w_c[w] = walls[w].tau * nv[w];
    return {b, commit(w_c.data(), nullptr)};
}

void AirSolver::snapshot() {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("snapshot");   // the failed step's state is not one to go back to
    if (mInStep) throw std::logic_error(fmt::format("AirSolver::snapshot: step {} is in progress: a snapshot is taken before begin_step", mSteps));
    // the lazy ring (S2 section 4.9): a step appends a grid until the ring is full, and a restore rotates it back, which
    // would not take an appended grid away
    const int ring = int(mFluid->grid_ptrs.size()), capacity = mFluid->ringCapacity();
    if (ring != capacity)
        throw std::logic_error(fmt::format("AirSolver::snapshot: before step {} the flow-map ring holds {} of its {} grids (each of the first {} steps adds "
                                           "one, which a restore cannot take back): a snapshot needs the full ring, before step {} or later",
                                           mSteps + 1, ring, capacity, capacity - 1, capacity));
    if (!mSnapshot) mSnapshot = std::make_unique<SolverSnapshot>();
    SolverSnapshot& s = *mSnapshot;
    s.valid = false;
    const double ms = SaveFluidSnapshot(*mFluid, *mMeta, s.fluid);
    s.begin_steps = 0;
    s.steps = mSteps;
    s.committed_xc = mRobin->committed_xc;
    s.last_has_xc = mRobin->last_has_xc;
    s.committed_pc = mRobin->committed_pc;
    s.last_has_pc = mRobin->last_has_pc;
    s.committed_h = mRobin->committed_h;   // S7 phase 2 Task 3 (P-RB6): the newest grid's commit's step size (sweep 0's scale after a redo)
    (void)last_commit_J();   // S7 phase 2 Task 10: a device commit's J_c and J_x into the host vectors first (one download)
    s.last_J_c = mRobin->last_J_c;
    s.last_J_x = mRobin->last_J_x;
    s.valid = true;
    mSnapshotMs += ms;
}

void AirSolver::restore() {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    restore_snapshot("restore");
}

void AirSolver::discard() {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_in_step("discard");
    restore_snapshot("discard");
}

void AirSolver::restore_snapshot(const char* call) {
    if (!mSnapshot || !mSnapshot->valid) throw std::logic_error(fmt::format("AirSolver::{}: restore without snapshot", call));
    SolverSnapshot& s = *mSnapshot;
    if (s.begin_steps > 1)
        throw std::logic_error(fmt::format("AirSolver::{}: the snapshot is from before step {}, and {} steps have begun since (the last is step {}): a "
                                           "restore goes back one step",
                                           call, s.steps + 1, s.begin_steps, mSteps));
    const bool dropped = s.begin_steps == 1;   // a step began since the snapshot (or the last restore), a failed one included
    const double ms = RestoreFluidSnapshot(*mFluid, *mMeta, s.fluid);
    mCommitPending = false;   // S7 Task 16: a commit_device of the dropped step has no finish_step
    mSteps = s.steps;
    if (dropped) mStepEnd = kStepEndDropped;
    mRobin->committed_xc = s.committed_xc;
    mRobin->last_has_xc = s.last_has_xc;
    mRobin->committed_pc = s.committed_pc;
    mRobin->last_has_pc = s.last_has_pc;
    mRobin->committed_h = s.committed_h;   // S7 phase 2 Task 3
    mRobin->last_J_c = s.last_J_c;
    mRobin->last_J_x = s.last_J_x;
    mRobin->last_J_host_valid = true;   // S7 phase 2 Task 10: the snapshot's host vectors (snapshot() downloaded a device commit's)
    mCommitOnDevice = false;
    mRobin->trace_nodes = false;   // the next step computes the node values of its own previous grid
    // S7 A2 (the review's M-1): a dropped step whose commit did not read the record (a discard, a restore within the step, a failed
    // begin_step) has its error words read here, so that no error is lost: the step's first error is thrown as the commit's read throws
    // it, last, with the restore complete. The read and the message come before drop_step (Task 5's re-review, N1: drop_step clears
    // the dropped step's walls, whose (tile, cell, axis) the datum write's message names). A commit that threw at its read leaves its
    // step in progress and mRecordRead set, so the discard after it does not throw the same error again
    std::exception_ptr late;
    if (dropped && !mRecordRead) {
        try {
            late = step_record_error();
        } catch (...) {   // a failed copy or synchronisation: thrown last as well
            late = std::current_exception();
        }
    }
    if (dropped) drop_step();
    mInStep = false;
    s.begin_steps = 0;
    mRestoreMs += ms;
    if (late) std::rethrow_exception(late);
}

void AirSolver::drop_step() {
    mHasComponents = false;   // the components of the dropped grid
    mRobin->level_saved = false;
    mRobin->saved_mean.clear();
    mRobin->prescribed_nv.clear();
    mRobin->J_prev_mat.clear();   // the dropped step's gauge terms
    mRobin->K.clear();
    mRobin->gauge_jump.clear();
    mRobin->trace_nodes = false;
    mRobin->q_pending = false;        // S7 Task 10: the dropped step's Robin solves
    mRobin->identity_flags = false;   // its index's flags (the next labelling sets them again)
    mRobin->x_is_robin = false;       // S7 phase 2 Task 3: the dropped step's Robin solves' x
    if (mSheet) {
        mSheet->host_walls.clear();
        mSheet->result = WallBuildResult();
        // the two side tables back (S2 section 4.3 v0.5): the dropped step's begin_step swapped them and built into the other
        // array, so the newest grid (the snapshot's again) has its own slots, wall bits and block indices untouched, and the next
        // step's trace reads them as the previous grid's, as the dropped step's did (a redo traces as the first attempt)
        std::swap(mWallBlocks, mLastWallBlocks);
    }
}

WallList AirSolver::walls() const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("walls");   // a failed step's walls are a build's half (or none)
    WallList list;
    if (mSheet) {
        list.n = int(mSheet->host_walls.size());
        list.host_walls = mSheet->host_walls.data();
    }
    return list;
}

DeviceWallList AirSolver::walls_device() const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("walls_device");   // as walls()
    DeviceWallList list;
    if (mSheet) {
        list.n = int(mSheet->host_walls.size());
        list.d_walls = list.n > 0 ? thrust::raw_pointer_cast(mSheet->d_walls.data()) : nullptr;
    }
    return list;
}

const RobinSweepWords* AirSolver::robin_sweep_words_device() const { return &mRecordDevice->last_robin; }

int AirSolver::record_solves(const void* host_record, SolveInfo* out, int cap) const {
    if (!host_record) throw std::invalid_argument("AirSolver::record_solves: host_record is null (a downloaded step_record_device())");
    if (!out && cap > 0) throw std::invalid_argument("AirSolver::record_solves: out is null and cap > 0");
    const StepRecord& r = *static_cast<const StepRecord*>(host_record);
    for (int k = 0; k < mRobinSolves && k < cap; ++k) out[k] = ToSolveInfo(r.robin[k]);
    return mRobinSolves;
}

void AirSolver::dump(const std::string& path, int format) const {
    join_probe();   // S7 phase 2 Task 5b: an in-flight probe of probe_device's joined first
    check_not_failed("dump");   // S2 section 8: after a failed begin_step every call but discard and restore throws
    if (format == 0) format = mFluid->mParams.mDumpFormat;
    if (format != 1 && format != 2) throw std::invalid_argument(fmt::format("AirSolver::dump: format {} (1 AIRDUMP1, 2 AIRDUMP2, 0 the scene's)", format));
    const auto holder = mFluid->grid_ptrs.back()->getHostTileHolderForLeafs();
    if (format == 1) WriteDump(holder, path);
    else WriteDump2(holder, path, mRobin->committed_xc, mRobin->committed_pc);   // xc, pc: the newest grid's channels 4 and 5 once its step committed
}

void AirSolver::ledger_row(const std::string& path) const {
    if (mInStep || mStepEnd != kStepEndCommitted)
        throw std::logic_error(fmt::format("AirSolver::ledger_row: no committed step to write (step {} is {})", mSteps,
                                           mInStep ? "in progress" : mStepEnd == kStepEndFailed ? "failed" : mStepEnd == kStepEndDropped ? "dropped" : "not begun"));
    mLedgerWriter.append(path, ledger_header(), mRow);   // S7 A14: buffered; flush_ledger writes it out
}

void AirSolver::flush_ledger() { mLedgerWriter.flush(); }

const LedgerRow& AirSolver::ledger_values() const { return mRow; }

LedgerHeader AirSolver::ledger_header() const {
    const FluidParams& p = mFluid->mParams;
    LedgerHeader h;
    h.floor_z = floor_z();
    h.fine_level = p.mFineLevel;
    h.dx_band = double(mFluid->grid_ptrs.back()->mH0) / double(1 << p.mFineLevel);
    h.particles_per_cell = p.mParticlesPerCell;
    h.particle_life = p.mParticleLife;
    h.flowmap_stride = p.mFlowMapStride;
    h.rho = p.mRho;
    return h;
}

int AirSolver::ring_size() const { return int(mFluid->grid_ptrs.size()); }

FluidEuler& AirSolver::euler() {
    join_probe();   // S7 phase 2 Task 5b: the test hooks read the grid through it
    return *mFluid;
}

WallBlockArray& AirSolver::wall_blocks() { return *mWallBlocks; }

SheetWalls* AirSolver::sheet_walls() { return mSheet.get(); }

TileLoadCheck& AirSolver::tile_load_check() { return *mLoadCheck; }

ComponentIndex* AirSolver::component_index() { return mHasComponents ? mComponents.get() : nullptr; }

ComponentTable* AirSolver::component_table() { return mHasComponents ? mComponentTable.get() : nullptr; }

RobinState* AirSolver::robin_state() {
    join_probe();   // S7 phase 2 Task 5b: the test hooks read the probe's arrays through it
    return mRobin.get();
}

SolidState* AirSolver::solid_state() { return mSolids.get(); }

}  // namespace air
