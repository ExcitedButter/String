// aero_simulator.cu - the coupled step; see aero_simulator.h. The step's numbers are S3 §4.2's.
#include "couple/aero_simulator.h"
#include "couple/admm_device.cuh"
#include "couple/anderson_device.cuh"
#include "couple/beta.h"
#include "couple/coupled_run.h"
#include "couple/sheet_record_device.cuh"
#include "couple/step_policy.h"
#include "couple/step_readback.h"
#include "couple/wall_ops.h"
#include "air/air_nvtx.h"
#include "core/cuda_check.h"
#include "core/device_arena.cuh"
#include "core/device_buffer.cuh"
#include "core/log.h"
#include "core/typedef.cuh"
#include "contact/contact_system.cuh"
#include "fem/wall_term.cuh"
#include "linsys/reduce.cuh"
#include "scene/scene.h"
#include <cuda_runtime.h>
#include <nlohmann/json.hpp>
#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

// Task 14's review M-2: the ordering of the air's writes before the shell's Newton step (the argument at the Newton step's wait,
// stepper.cu) rests on this driver's launches and copies going to the legacy default stream; a per-thread default stream here
// would break it silently, so it does not compile
#if defined(CUDA_API_PER_THREAD_DEFAULT_STREAM) || defined(__CUDART_API_PER_THREAD_DEFAULT_STREAM)
#error "aero_simulator.cu must use the legacy default stream (the air-to-shell ordering, stepper.cu's Newton step wait)"
#endif

namespace couple {

using cs::real;
using cs::real3;

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }

__device__ __forceinline__ double3 to_d3(const real3& v) { return make_double3(double(v.x), double(v.y), double(v.z)); }

// S3 §4.2 step 2: x^n in double; v^n on the free, not known vertices, the scripted (target - x^n) / h on the known ones
__global__ void k_sheet_state(int n, const real3* __restrict__ x_n, const real3* __restrict__ v_n, const real3* __restrict__ target,
                              const uint8_t* __restrict__ known, double inv_h, double3* __restrict__ x_out,
                              double3* __restrict__ v_out) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const double3 x = to_d3(x_n[i]);
    x_out[i] = x;
    if (known[i]) {
        const double3 t = to_d3(target[i]);   // the stepper's target (S7 S7); a double3 in the double build, the driver's of 83a5db6 bit for bit
        v_out[i] = make_double3((t.x - x.x) * inv_h, (t.y - x.y) * inv_h, (t.z - x.z) * inv_h);
    } else {
        v_out[i] = to_d3(v_n[i]);
    }
}

// a sweep's velocity: (x_solved - x^n) / h on the free, not known vertices, the scripted one (v_state) on the known ones
__global__ void k_sweep_velocity(int n, const real3* __restrict__ x_solved, const real3* __restrict__ x_n, const uint8_t* __restrict__ known,
                                 const double3* __restrict__ v_state, double inv_h, double3* __restrict__ v) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    if (known[i]) {
        v[i] = v_state[i];
        return;
    }
    const double3 a = to_d3(x_solved[i]), b = to_d3(x_n[i]);
    v[i] = make_double3((a.x - b.x) * inv_h, (a.y - b.y) * inv_h, (a.z - b.z) * inv_h);
}

// on the interface set: |v_i - v^n_i| (dv) and |x_solved_i - x^n_i|_inf (the wall check); 0 elsewhere
__global__ void k_interface_motion(int n_free, const uint8_t* __restrict__ iface, const double3* __restrict__ v,
                                   const real3* __restrict__ v_n, const real3* __restrict__ x_solved, const real3* __restrict__ x_n,
                                   double* __restrict__ dv, double* __restrict__ dx) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_free) return;
    if (!iface[i]) {
        dv[i] = 0.0;
        dx[i] = 0.0;
        return;
    }
    const double3 u = v[i], w = to_d3(v_n[i]);
    const double ex = u.x - w.x, ey = u.y - w.y, ez = u.z - w.z;
    dv[i] = sqrt(ex * ex + ey * ey + ez * ez);
    const double3 a = to_d3(x_solved[i]), b = to_d3(x_n[i]);
    dx[i] = fmax(fabs(a.x - b.x), fmax(fabs(a.y - b.y), fabs(a.z - b.z)));
}

// |v^n_i| on the free vertices of the mask (all free vertices without one)
__global__ void k_speed(int n_free, const uint8_t* __restrict__ mask, const real3* __restrict__ v_n, double* __restrict__ out) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_free) return;
    if (mask != nullptr && !mask[i]) {
        out[i] = 0.0;
        return;
    }
    const double3 w = to_d3(v_n[i]);
    out[i] = sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
}

__global__ void k_to_real3(int n, const double3* __restrict__ in, real3* __restrict__ out) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    out[i] = cs::make_real3(real(in[i].x), real(in[i].y), real(in[i].z));
}

__global__ void k_norm2(int n, const double3* __restrict__ in, double* __restrict__ out) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    out[i] = in[i].x * in[i].x + in[i].y * in[i].y + in[i].z * in[i].z;
}

// single block, fixed order (as wall_term.cu's k_reduce_sum): the max or the sum of n doubles; n = 0 gives 0
__global__ void k_reduce(int n, const double* __restrict__ in, double* __restrict__ out, int take_max) {
    __shared__ double sh[kBlock];
    double acc = 0.0;
    for (int i = threadIdx.x; i < n; i += kBlock) acc = take_max ? fmax(acc, in[i]) : acc + in[i];
    sh[threadIdx.x] = acc;
    __syncthreads();
    for (int w = kBlock / 2; w > 0; w >>= 1) {
        if (threadIdx.x < w) sh[threadIdx.x] = take_max ? fmax(sh[threadIdx.x], sh[threadIdx.x + w]) : sh[threadIdx.x] + sh[threadIdx.x + w];
        __syncthreads();
    }
    if (threadIdx.x == 0) *out = sh[0];
}

// duo's add_garment_stats: counts summed over the step's solves, the last solve's contact set and mu (the step's energy and time are the commit's)
void add_shell_stats(cs::StepStats& sum, const cs::StepStats& s, int solves) {
    sum.frame = s.frame;
    sum.outer_iters += s.outer_iters;
    sum.inner_newton += s.inner_newton;
    sum.line_search_halvings += s.line_search_halvings;
    sum.pcg_iters_total += s.pcg_iters_total;
    sum.pcg_fused_solves += s.pcg_fused_solves;
    sum.pcg_unfused_solves += s.pcg_unfused_solves;
    sum.pcg_factor_solves += s.pcg_factor_solves;   // S7 phase 2 Task 7 (P2-RA16)
    sum.candidates += s.candidates;
    sum.hits += s.hits;
    sum.kept += s.kept;
    sum.removed += s.removed;
    sum.ccd_filtered += s.ccd_filtered;
    sum.prescribed_hits += s.prescribed_hits;
    sum.outer_continued += s.outer_continued;
    // time_ms and energy are the step's, not the solve's: the stepper fills them at its commit (S7 S1), run_step copies them there
    for (const auto& [k, v] : s.stage_ms) sum.stage_ms[k] += v;
    sum.hit_iteration_cap = sum.hit_iteration_cap || s.hit_iteration_cap;
    sum.alpha_min = std::min(sum.alpha_min, s.alpha_min);
    sum.alpha_mean = (sum.alpha_mean * double(solves - 1) + s.alpha_mean) / double(solves);
    sum.pairs_pt = s.pairs_pt;
    sum.pairs_ee = s.pairs_ee;
    sum.pairs_ph = s.pairs_ph;
    sum.beta_final = s.beta_final;
    sum.mu = s.mu;
    sum.stall_adaptations = s.stall_adaptations;
    sum.gpu_mem_mb = s.gpu_mem_mb;
    sum.max_penetration = s.max_penetration;
    sum.pcg_iters_avg = sum.inner_newton ? double(sum.pcg_iters_total) / sum.inner_newton : 0.0;
}

// %.17g: a double as it reads back exactly (std::to_string prints six decimals)
std::string g17(double x) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.17g", x);
    return buf;
}

// coupling.snapshot (S3 §4.6); the scene's parser checks the name, a SceneDesc built in code is checked here
enum class SnapshotPolicy { Always, WhenNeeded, Never };

SnapshotPolicy snapshot_policy(const std::string& name) {
    if (name == "always") return SnapshotPolicy::Always;
    if (name == "when_needed") return SnapshotPolicy::WhenNeeded;
    if (name == "never") return SnapshotPolicy::Never;
    throw std::invalid_argument("AeroSimulator: coupling.snapshot '" + name + "' (always, when_needed, never)");
}

// The steps before which the air cannot take a snapshot (S2 §4.9; src/air/README.md, Snapshot, restore and discard): the
// facade's flow-map ring of flowmap_stride + 2 grids grows by one grid per step until it is full, after flowmap_stride + 1
// steps, and a restore cannot take an appended grid back. The stride is the air section's scene.flowmap_stride (the box scene,
// read as Cirrus's FluidParams reads it, default 5); a scene without an air section has no such ring (the mock air): 0.
int air_ring_steps(const cs::SceneDesc& desc) {
    if (!desc.air) return 0;
    const nlohmann::json j = nlohmann::json::parse(desc.air->json_text);
    int stride = 5;
    const auto scene = j.find("scene");
    if (scene != j.end() && scene->is_object()) stride = scene->value("flowmap_stride", stride);
    return std::max(stride + 1, 0);
}

double max_abs_diff(const std::vector<double>& a, const std::vector<double>& b) {
    double r = 0.0;
    for (size_t f = 0; f < a.size(); ++f) r = std::max(r, std::fabs(a[f] - b[f]));
    return r;
}

// S7 A15 (the plan's Task 11): a committed step's step-limit counts into the run's sums and each field's largest single-step value
void add_step_limit(AeroSimulator::StepMonitors& m, const StepLimitCounts& c) {
    auto add = [](long long& sum, long long& most, long long v) {
        sum += v;
        most = std::max(most, v);
    };
    add(m.sums.particles_erased_level, m.max_per_step.particles_erased_level, c.particles_erased_level);
    add(m.sums.particles_erased_outside, m.max_per_step.particles_erased_outside, c.particles_erased_outside);
    add(m.sums.particles_removed_at_walls, m.max_per_step.particles_removed_at_walls, c.particles_removed_at_walls);
    add(m.sums.nfm_samples, m.max_per_step.nfm_samples, c.nfm_samples);
    add(m.sums.nfm_samples_unresolved, m.max_per_step.nfm_samples_unresolved, c.nfm_samples_unresolved);
    add(m.sums.nfm_samples_coarser, m.max_per_step.nfm_samples_coarser, c.nfm_samples_coarser);
}

// S7 D7 (the plan's Task 16): the ledger's stage times as GPU-event intervals at the host clocks' boundaries, recorded on the legacy
// default stream (after the air's per-thread-stream work, which the legacy stream orders after) and read after the step's readback:
// the pairs of the air's begin_step (with its walls), its probe, its warm start and its commit, and one pair per Robin solve. Created
// once (no event is created after the construction but for a step with more Robin solves than 1 + k_max)
class StageEvents {
public:
    enum Pair : int { kBegin = 0, kProbe = 1, kWarm = 2, kCommit = 3, kRobin0 = 4 };
    StageEvents() = default;
    StageEvents(const StageEvents&) = delete;
    StageEvents& operator=(const StageEvents&) = delete;
    ~StageEvents() {
        for (cudaEvent_t e : ev_) (void)cudaEventDestroy(e);
    }
    void reserve(int robin_pairs) {
        const size_t want = 2 * size_t(kRobin0 + std::max(robin_pairs, 1));
        while (ev_.size() < want) {
            cudaEvent_t e = nullptr;
            CS_CUDA_CHECK(cudaEventCreate(&e));
            ev_.push_back(e);
        }
        done_.resize(ev_.size() / 2, 0);
    }
    void clear() {   // an attempt's start: no pair recorded yet
        std::fill(done_.begin(), done_.end(), 0);
        robin_ = 0;
    }
    void start(int pair) { CS_CUDA_CHECK(cudaEventRecord(ev_[2 * size_t(pair)], 0)); }
    void stop(int pair) {
        CS_CUDA_CHECK(cudaEventRecord(ev_[2 * size_t(pair) + 1], 0));
        done_[size_t(pair)] = 1;
    }
    int next_robin() {   // the pair of the attempt's next Robin solve
        const int pair = kRobin0 + robin_++;
        if (2 * size_t(pair) + 2 > ev_.size()) reserve(robin_ + 1);
        return pair;
    }
    // after the step's synchronisation: a recorded pair's milliseconds (0 when it was not recorded)
    double ms(int pair) const {
        if (!done_[size_t(pair)]) return 0.0;
        float t = 0.f;
        CS_CUDA_CHECK(cudaEventElapsedTime(&t, ev_[2 * size_t(pair)], ev_[2 * size_t(pair) + 1]));
        return double(t);
    }
    double robin_ms() const {
        double s = 0.0;
        for (int k = 0; k < robin_; ++k) s += ms(kRobin0 + k);
        return s;
    }

private:
    std::vector<cudaEvent_t> ev_;
    std::vector<uint8_t> done_;
    int robin_ = 0;
};

// pinned host memory, allocated once (cudaMallocHost) and freed with its owner
struct PinnedBytes {
    void* p = nullptr;
    PinnedBytes() = default;
    PinnedBytes(const PinnedBytes&) = delete;
    PinnedBytes& operator=(const PinnedBytes&) = delete;
    ~PinnedBytes() {
        if (p) (void)cudaFreeHost(p);
    }
    void allocate(size_t bytes) {
        CS_CUDA_CHECK(cudaMallocHost(&p, std::max<size_t>(bytes, 16)));
        std::memset(p, 0, std::max<size_t>(bytes, 16));
    }
};

template <class T>
std::vector<T> download_vector(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(T) * n, cudaMemcpyDeviceToHost));
    return h;
}

// the air's message for a failed nu check (air_solver.cu's ThrowStepError, kErrNuCheck: robin_solve's at 83a5db6), thrown by the
// driver at the sweep whose readback carries it (S7 P-R22)
[[noreturn]] void throw_nu_check(const RobinSweepWords& w) {
    char msg[512];
    std::snprintf(msg, sizeof msg, "AirSolver::robin_solve: wall %d: nu = sigma~ + J / beta = %.17g is not the solve's sigma_air + J_x / beta = %.17g",
                  w.nu_bad_wall, w.nu_bad[0], w.nu_bad[1]);
    throw std::logic_error(msg);
}

}  // namespace

struct AeroSimulator::Impl {
    cs::AccelerationSettings acc;   // S7 section 9.3: the settings in force (the step policy reads them from S7 phase 1 Task 3 on)
    cs::CouplingDesc cfg;
    BetaRule rule = BetaRule::SheetMass;
    SnapshotPolicy policy = SnapshotPolicy::WhenNeeded;
    int ring_steps = 0;           // steps before the air can take a snapshot (air_ring_steps)
    std::unique_ptr<cs::Stepper> stepper;   // with its own copy of the scene
    std::unique_ptr<AirModel> air;
    int nv = 0, nf = 0, n_tri = 0;
    std::vector<int3> tris;                 // the sheet: Scene::cloth_triangles of air mask 1 (S4 Task 7), in their order
    std::vector<int> tris_flat;
    std::vector<double> sigma_tri;          // sigma_s per sheet triangle
    std::unique_ptr<WallOps> ops;
    AddedMassCarry carry{0};
    Ledger ledger;
    double g_norm = 0.0;

    // device
    cs::DeviceArray<double3> x_state, v_state, v_sweep, nt_out;
    cs::DeviceArray<uint8_t> known_d;
    cs::DeviceArray<real3> impulse;
    cs::DeviceArray<double> scratch_a, scratch_b;
    cs::DeviceVar<double> reduced;
    // host
    std::vector<int> held, held_prev;
    std::vector<uint8_t> known_h;

    // the run's state
    int step_index = 0;
    double h_prev = 0.0;          // the previous step's h (0 before the first step)
    double h_cfl = 0.0;           // the air's CFL step for the next step
    double dx_band_prev = 0.0;    // the previous step's StepInfo.dx_band (0 before the first step)
    double v_max_prev = 0.0;      // the a-priori bound's speed of the step being taken (step_size's v_max; S7 9.4 sheet_cells)
    std::function<void(LedgerRow&)> step_end_hook;   // called once per committed step, before the row is appended
    // S7 section 5: the step policy
    double fixed_h = 0.0;         // the run's h under the cfl and h0 policies (0: the legacy per-step rule)
    double c_air = 1.0;           // air.driver.cfl, the CFL number of the air's dt_cfl (the cfl column's normalization, 5.4)
    int flowmap_stride = 0;       // the air section's scene.flowmap_stride (air_ring_steps - 1); 0 without an air section
    StepMonitors monitors;        // section 5.4's run monitors
    int last_probe = -1;
    bool probe_pending = true;    // the first step probes; a release, or a due probe without walls, keeps it pending
    bool probe_beside_shell = false;   // S7 phase 2 Task 5b: the probe on the air's own stream beside sweep 0's shell solve (R0, CG graph)
    bool record_sweeps = false;
    std::vector<SweepRecord> sweeps;
    std::vector<SweepStat> sweep_stats;    // S7 7.4 (phase 2 Task 2, P2-RC10): the committed attempt's sweeps' stop-test inputs
    std::vector<AttemptRecord> attempts;   // the last step's
    int snapshot_refusals = 0;             // the air's refusals caught (the first is logged)
    StepDetail detail;
    cs::StepStats shell_sum;

    // ---- S7 D1-D5, D7 (the plan's Task 16): the device algebra's state (set_reference_algebra(true): 83a5db6's host statements) ----
    bool reference = false;
    DeviceAdmm adm;
    AndersonDevice aa;                           // S7 7.4 (phase 2 Task 2): Anderson's history (acceleration.anderson >= 1)
    cs::DeviceArena arena;                       // the driver's scans (WallOps::build_device), reset at each attempt
    cs::DeviceArray<int3> tris_d;                // the sheet's triangles (R4's flags)
    cs::DeviceArray<SweepReadback> d_sweep;      // 1: the sweep's packed words
    cs::DeviceArray<StepReadback> d_step;        // 1: the step's
    PinnedBytes pinned_sweep, pinned_step, pinned_record;   // their pinned mirrors and the air's record (step_record_bytes())
    SweepReadback* h_sweep = nullptr;
    StepReadback* h_step = nullptr;
    size_t air_record_bytes = 0;
    StageEvents events;
    // D4: the next step's a-priori speed from this step's readback (valid after a committed step of the device algebra; an attempt
    // that builds walls and does not commit clears it, so that the next step reduces over the walls built last, as the host's did)
    double v_max_next = 0.0;
    bool v_max_next_valid = false;
    // last_step() and last_attempts() on demand: the committed step's set of kept arrays, its host walls and counts; each attempt's
    // J^0 (adm.attempt_J0[k], attempt_nw[k] walls)
    bool detail_pending = false;
    int detail_set = 0, detail_nw = 0, detail_n_interface = 0;
    std::vector<Wall> detail_walls;
    bool attempts_pending = false;
    std::vector<int> attempt_nw;
    long long growth_calls_seen = 0;   // S7 P1: cs::growth_tally().calls at the previous row (the ledger's growth_calls)
    SheetRecord last_sheet;            // S7 D6 (the plan's Task 17): the last committed step's sheet record (last_sheet_record())
    // S7 phase 2 Task 1 (P2-RA2, test-only): the sweep crosscheck (set_sweep_crosscheck, CS_SWEEP_CROSSCHECK): its start time
    // (negative: off), its summary, its CSV beside the ledger, the cold solves' states and the reduction's scratch; attempt_h the
    // attempt's h (the crosscheck's tolerance)
    double xcheck_from = -1.0;
    SweepCrosscheckSummary xsum;
    std::string ledger_dir;
    cs::CsvWriter xcsv;
    cs::DeviceArray<real3> xc_cold, xc_inner, xc_plain, xc_pert;
    cs::DeviceArray<double> xc_scratch;
    double attempt_h = 0.0;
    // S7 phase 2 Task 3 (spec 7.3 (ii)'s calibration, test-only: set_robin_calibration, AERO_ROBIN_CALIBRATE): its mode (0 off, 1 the two
    // CSVs, 2 also the per-wall J_c), its files
    int calib_mode = 0;
    cs::CsvWriter calib_csv, calib_steps_csv;
    std::ofstream calib_jc;

    Impl(const cs::SceneDesc& desc, std::unique_ptr<AirModel> a, const cs::AccelerationSettings& acceleration) {
        acc = acceleration;
        if (!a) throw std::invalid_argument("AeroSimulator: no air model");
        cfg = desc.coupling ? *desc.coupling : cs::CouplingDesc{};
        rule = beta_rule_from_name(cfg.beta.rule);
        policy = snapshot_policy(cfg.snapshot);
        ring_steps = air_ring_steps(desc);
        air = std::move(a);
        stepper = std::make_unique<cs::Stepper>(cs::build_scene(desc));
        stepper->set_time_based(true);       // the coupled runner owns the clock (S3 §3.4)
        stepper->enable_wall_term();         // on after enabling; every step switches it (S3 §3.1)
        stepper->set_resolve_warm(cfg.resolve_warm);
        // S7 section 7.1, R13 (phase 2 Task 1): acceleration.sweep_start; under legacy without the key the scene's
        // coupling.resolve_from_iterate, as before (cs::resolve_acceleration)
        // through resolve_acceleration this equals the scene's coupling.resolve_from_iterate under both profiles; an AccelerationSettings built in code defaults to false
        stepper->set_resolve_from_iterate(acc.sweep_iterate);
        if (const char* e = std::getenv("CS_SWEEP_CROSSCHECK"); e != nullptr && *e != '\0') {   // P2-RA2, test-only
            char* end = nullptr;
            const double t = std::strtod(e, &end);
            if (end == e || *end != '\0' || !std::isfinite(t))
                throw std::invalid_argument(std::string("CS_SWEEP_CROSSCHECK='") + e + "': expected a time in seconds");
            xcheck_from = t;
        }
        if (xcheck_from >= 0.0)
            cs::log().warn("sweep crosscheck (CS_SWEEP_CROSSCHECK): every later shell solve from t = {} s is solved cold four times "
                           "beside the warm one (test-only: the run's times are not a measurement)", xcheck_from);
        stepper->set_newton_on_device(acc.newton_on_device);   // S7 S2: the device decisions (s7) or the host's (legacy)
        stepper->set_cg_pipelined(acc.cg_pipelined);           // S7 S3: the classic fused CG (both profiles) or, by the key, the pipelined
        // S7 phase 2 Task 7 (P2-RA15): under s7 the linear solver's selectors superseded (the configs' own values: none differs), and
        // the shell's preconditioner resolved from acceleration.shell_preconditioner ("auto": the factor path since Task 9 (kShellFactorAdopted), block-Jacobi under legacy)
        stepper->set_solver_selectors_superseded(acc.profile == cs::Profile::S7);
        stepper->set_shell_preconditioner(acc.shell_factor ? cs::ShellPreconditioner::Factor : cs::ShellPreconditioner::BlockJacobi);
        const cs::Scene& scene = stepper->scene();
        nv = stepper->n_vertices();
        nf = stepper->n_free();
        tris = scene.cloth_triangles();
        sigma_tri = scene.cloth_triangle_areal_density();   // in cloth_triangles' order
        // S4 Task 7: the air couples to the triangles of air mask 1 (a body's air_triangles; all of a body's without the key). The
        // sheet is those triangles in their order, and every per-triangle array of the step indexes it: the air's sheet, WallOps,
        // the walls' sheet mass, the added-mass carry, R4's contact flags. The vertices stay the shell's.
        const std::vector<uint8_t> air_mask = scene.cloth_triangle_air_mask();
        const size_t n_cloth = tris.size();
        size_t kept = 0;
        for (size_t t = 0; t < n_cloth; ++t) {
            if (!air_mask[t]) continue;
            tris[kept] = tris[t];
            sigma_tri[kept] = sigma_tri[t];
            ++kept;
        }
        tris.resize(kept);
        sigma_tri.resize(kept);
        n_tri = int(tris.size());
        cs::log().info("air sheet: {} of {} cloth triangles coupled", n_tri, n_cloth);
        tris_flat.reserve(3 * tris.size());
        for (const int3& t : tris) tris_flat.insert(tris_flat.end(), {t.x, t.y, t.z});
        SheetMesh mesh;
        mesh.n_vertices = nv;
        mesh.n_triangles = n_tri;
        mesh.triangles = tris_flat.data();
        air->set_sheet(mesh);
        ops = std::make_unique<WallOps>(nv, nf, tris);
        carry = AddedMassCarry(n_tri);
        g_norm = scene.desc.simulation.gravity.norm();
        const size_t n = size_t(std::max(nv, 1)), m = size_t(std::max(nf, 1));
        x_state.resize(n);
        v_state.resize(n);
        v_sweep.resize(n);
        known_d.resize(n);
        nt_out.resize(m);
        impulse.resize(m);
        scratch_a.resize(m);
        scratch_b.resize(m);
        // S7 D1 (the plan's Task 16): the device algebra's arrays that do not change with the walls, and its pinned words, once
        adm.sigma_tri.upload(sigma_tri);
        tris_d.upload(tris);
        adm.m_a_tri.resize(size_t(std::max(n_tri, 1)));
        adm.m_a_tri.zero();
        adm.has_tri.resize(size_t(std::max(n_tri, 1)));
        adm.has_tri.zero();
        adm.m_a_tri_saved.resize(adm.m_a_tri.size());
        adm.has_tri_saved.resize(adm.has_tri.size());
        adm.vertex_flag.resize(n);
        adm.contact_tri.resize(size_t(std::max(n_tri, 1)));
        adm.dv_max.resize(1);
        adm.attempt_J0.resize(size_t(std::max(cfg.n_redo, 0)) + 1);
        // S7 7.4 (phase 2 Task 2): the relaxation and Anderson's memory, as resolve_acceleration checks them (a settings built in
        // code, as the tests' are, is checked here)
        if (!(acc.relax > 0.0 && acc.relax < 2.0))
            throw std::invalid_argument("AeroSimulator: acceleration.relax " + g17(acc.relax) + " (expected (0, 2))");
        if (acc.anderson < 0 || acc.anderson > kAndersonMaxM)
            throw std::invalid_argument("AeroSimulator: acceleration.anderson " + std::to_string(acc.anderson) + " (expected 0, 1, 2 or 3)");
        if (acc.anderson > 0) aa.init(acc.anderson);
        d_sweep.resize(1);
        d_step.resize(1);
        pinned_sweep.allocate(sizeof(SweepReadback));
        pinned_step.allocate(sizeof(StepReadback));
        h_sweep = static_cast<SweepReadback*>(pinned_sweep.p);
        h_step = static_cast<StepReadback*>(pinned_step.p);
        air_record_bytes = air->step_record_bytes();
        if (air_record_bytes > 0) pinned_record.allocate(air_record_bytes);
        events.reserve(cfg.k_max + 1);
        h_cfl = air->initial_dt_cfl();
        check_dt_cfl(h_cfl, "the air's initial CFL step");
        c_air = air->driver_cfl();
        air->set_cg_graph(acc.air_cg_graph);   // S7 A4: the air's CG as a captured graph (s7) or the loop (legacy)
        // S7 phase 2 Task 4 (spec 7.3 (iii), P-RB10): the air's multigrid for every solve (s7 resolves (2, V, 10) since Task 4, legacy (1, V, 10); acceleration.cpp, measurements 3.1.3)
        air->set_multigrid(acc.mg_level_iters, acc.mg_cycle_w ? 1 : 0, acc.mg_coarsest_iters);
        air->set_probe_tol(acc.probe_tol);   // S7 phase 2 Task 5 (spec 7.5): 1e-4 under s7, 1e-6 under legacy
        // S7 phase 2 Task 5b (spec 7.5's measured option, P-RB13): under R0 (beta does not read m_a) with the CG graph and
        // acceleration.probe_stream, the probe on the air's own stream beside sweep 0's shell solve (run_step_device's order); in place
        // under any other rule, the loop CG or the key off
        probe_beside_shell = acc.probe_stream && rule == BetaRule::SheetMass && acc.air_cg_graph;
        air->set_probe_stream(probe_beside_shell);
        // S7 phase 2 Task 3 (spec 7.3 (i), (ii)): the commit warm under acceleration.robin_warm (the Robin solves' warm and tolerance are
        // the sweep loop's arguments); the per-sweep tolerance's device words
        if (!(acc.robin_tol > 0.0 && acc.robin_tol <= 1e-2))
            throw std::invalid_argument("AeroSimulator: acceleration.robin_tol " + g17(acc.robin_tol) + " (expected (0, 1e-2])");
        air->set_robin_warm(acc.robin_warm);
        adm.tol.resize(1);
        adm.tol_scratch.resize(1);
        // S7 Task 10 (folded from Task 9's review, M-5): the air's labelling as its graph under s7, 83a5db6's host loop under legacy
        // (a legacy row is 83a5db6's paths, spec section 3.6; no acceleration key: the profile decides)
        air->set_labelling_graph(acc.profile == cs::Profile::S7);
        flowmap_stride = std::max(ring_steps - 1, 0);
        if (acc.step_policy == cs::StepPolicyKind::Cfl) {   // section 5.1: computed once, never changed by the run's measurements
            const StepPolicyInputs in = policy_inputs(desc, scene, *air, acc);
            const StepPolicyResult r = cfl_step(in);
            fixed_h = r.h;
            cs::log().info("step policy cfl: {}", step_banner(in, r, c_air));
            cs::log().debug("step policy cfl: dx_b {:.6g} m, V_0 {:.6g} m/s, dz {:.6g} m, |g| {:.6g} m/s^2, c_s {:.3g}, f_o {:.3g}; "
                            "C dx_b / u_ref {:.6g} s, dx_b / (c_s U_s) {:.6g} s, h_raw {:.6g} s, h {:.9g} s",
                            in.dx_b, in.v0, in.dz, in.g, in.c_s, in.f_o, r.h_cfl, r.h_sheet, r.h_raw, r.h);
        } else if (acc.step_policy == cs::StepPolicyKind::H0) {   // section 5.6: the forced step of the splitting runs
            const StepPolicyResult r = fixed_h0_step(desc.simulation.dt, cfg.h0);
            fixed_h = r.h;
            cs::log().info("step policy h0: h = {:.6g} s fixed, from coupling.h0 = {:.6g} s ({} steps a frame); air.driver.cfl = {:g} "
                           "superseded as the step's CFL number",
                           fixed_h, cfg.h0, r.steps_per_frame, c_air);
        } else {
            cs::log().info("step policy legacy: h = min(coupling.h0 = {:.6g} s, the air's CFL step at air.driver.cfl = {:g}, "
                           "dx_band / (c_s max |v^n|)) at every step (S3)",
                           cfg.h0, c_air);
        }
    }

    // The air's CFL step bounds h (S3 §4.2 step 1): > 0, or +inf, Cirrus's value for still air (dx cfl / max |u| with
    // max |u| = 0: no bound but h0). NaN, 0 and negative values are errors, which std::min would otherwise hide.
    static void check_dt_cfl(double dt, const std::string& what) {
        if (!(dt > 0.0))
            throw std::runtime_error("AeroSimulator: " + what + " is " + std::to_string(dt) + " s (needs > 0; +inf: no bound)");
    }

    double reduce(const double* d, int n, bool take_max) {
        k_reduce<<<1, kBlock>>>(n, d, reduced.data(), take_max ? 1 : 0);
        CS_CUDA_KERNEL_CHECK();
        return reduced.get();
    }

    // |N^T x| over the interface vertices
    double norm_NT(const std::vector<double>& x) {
        if (nf == 0) return 0.0;
        ops->apply_NT(x.data(), nt_out.data());
        k_norm2<<<grid_for(nf), kBlock>>>(nf, nt_out.data(), scratch_a.data());
        CS_CUDA_KERNEL_CHECK();
        return std::sqrt(reduce(scratch_a.data(), nf, false));
    }

    // the solved state of the open step as velocities, N v to the host; dv = max(max over the interface |v - v^n|, h |g|)
    double sweep_velocity(double h, std::vector<double>& Nv) {
        k_sweep_velocity<<<grid_for(nv), kBlock>>>(nv, stepper->device_x_solved(), stepper->device_x_prev(), known_d.data(),
                                                   v_state.data(), 1.0 / h, v_sweep.data());
        CS_CUDA_KERNEL_CHECK();
        Nv.resize(size_t(ops->n_walls()));
        ops->apply_N(v_sweep.data(), Nv.data());
        double dv_max = 0.0;
        if (nf > 0) {
            k_interface_motion<<<grid_for(nf), kBlock>>>(nf, ops->d_interface(), v_sweep.data(), stepper->device_v(),
                                                         stepper->device_x_solved(), stepper->device_x_prev(), scratch_a.data(),
                                                         scratch_b.data());
            CS_CUDA_KERNEL_CHECK();
            dv_max = reduce(scratch_a.data(), nf, true);
        }
        return std::max(dv_max, h * g_norm);
    }

    void solve_shell(int& solves) {
        // S7 phase 2 Task 1 (P2-RA2): a later solve of the attempt (sweep k >= 1) under the crosscheck is compared with the cold solve
        if (solves >= 1 && xcheck_from >= 0.0 && stepper->time() >= xcheck_from) crosscheck_solve(solves);
        else stepper->solve();
        ++solves;
        add_shell_stats(shell_sum, stepper->last_stats(), solves);
    }

    // S7 phase 2 Task 1 (spec section 3.4's 7.1 row; P2-RA2, P2-RA3): the cold reference and its spread from the same inputs, then the
    // production solve. The four cold solves run from debug_save_solve_state's snapshot and are restored away; only the production
    // solve's statistics reach the step (solve_shell adds them). Synchronising and host reads throughout: a test path.
    void crosscheck_solve(int sweep) {
        cs::Stepper& st = *stepper;
        using V = cs::Stepper::ColdVariant;
        const bool warm = st.resolve_from_iterate();
        const size_t n = size_t(std::max(nv, 0));
        st.debug_save_solve_state();
        double e_cold = 0.0;
        int newton_cold = 0, pcg_cold = 0;
        auto cold = [&](V v, cs::DeviceArray<real3>& x) {
            st.set_resolve_from_iterate(false);
            st.debug_cold_variant(v);
            try {
                st.solve();
            } catch (...) {
                st.set_resolve_from_iterate(warm);
                throw;
            }
            x.resize(n);
            if (n > 0) CS_CUDA_CHECK(cudaMemcpy(x.data(), st.device_x_solved(), sizeof(real3) * n, cudaMemcpyDeviceToDevice));
            if (v == V::None) {
                e_cold = st.debug_solve_energy();
                newton_cold = st.last_stats().inner_newton;
                pcg_cold = st.last_stats().pcg_iters_total;
            }
            st.debug_restore_solve_state();
        };
        cold(V::None, xc_cold);
        cold(V::InnerPlusOne, xc_inner);
        cold(V::PlainZero, xc_plain);
        cold(V::PerturbedPcg, xc_pert);
        st.set_resolve_from_iterate(warm);
        st.solve();   // the production solve: its state, statistics and final energy are the step's
        const double e_warm = st.debug_solve_energy();
        const int n_v = int(n);
        const real3* xw = st.device_x_solved();
        const double d_warm_cold = cs::reduce_max_abs_diff(xw, xc_cold.data(), n_v, xc_scratch);
        const double d_cold_inner = cs::reduce_max_abs_diff(xc_inner.data(), xc_cold.data(), n_v, xc_scratch);
        const double d_cold_pcg = cs::reduce_max_abs_diff(xc_pert.data(), xc_plain.data(), n_v, xc_scratch);
        const double d_cold_path = cs::reduce_max_abs_diff(xc_plain.data(), xc_cold.data(), n_v, xc_scratch);
        const cs::SceneDesc& sd = st.scene().desc;
        const double tol_state = std::max(4.0 * attempt_h * sd.newton.increment_velocity_tol, 3.0 * std::max(d_cold_inner, d_cold_pcg));
        const double de = std::fabs(e_warm - e_cold);
        const double tol_energy = sd.newton.line_search.energy_tolerance * std::max(1.0, std::fabs(e_cold));
        ++xsum.solves;
        const bool over_state = !(d_warm_cold <= tol_state), over_energy = !(de <= tol_energy);   // a NaN counts as over
        if (over_state) ++xsum.over_state;
        if (over_energy) ++xsum.over_energy;
        const double ratio = tol_state > 0.0 ? d_warm_cold / tol_state : (d_warm_cold > 0.0 ? std::numeric_limits<double>::infinity() : 0.0);
        const double eratio = tol_energy > 0.0 ? de / tol_energy : (de > 0.0 ? std::numeric_limits<double>::infinity() : 0.0);
        if (!(ratio <= xsum.worst_ratio)) {
            xsum.worst_ratio = ratio;
            xsum.worst_step = st.frame();
            xsum.worst_sweep = sweep;
        }
        if (!(eratio <= xsum.worst_energy_ratio)) xsum.worst_energy_ratio = eratio;
        if (over_state || over_energy)
            cs::log().warn("sweep crosscheck: step {} sweep {}: |x_warm - x_cold| {:.3e} m (tol {:.3e}), energies {:.17g} warm, {:.17g} "
                           "cold (|dE| {:.3e}, tol {:.3e})",
                           st.frame(), sweep, d_warm_cold, tol_state, e_warm, e_cold, de, tol_energy);
        if (!xcsv.is_open() && !ledger_dir.empty()) open_crosscheck_csv();
        if (xcsv.is_open())
            xcsv.row({double(st.frame()), st.time(), attempt_h, double(sweep), d_warm_cold, d_cold_inner, d_cold_pcg, d_cold_path,
                      tol_state, e_warm, e_cold, de, tol_energy, double(st.last_stats().inner_newton), double(newton_cold),
                      double(st.last_stats().pcg_iters_total), double(pcg_cold)});
    }
    void open_crosscheck_csv() {
        xcsv.open((std::filesystem::path(ledger_dir) / "sweep_crosscheck.csv").string(), sweep_crosscheck_columns());
        xcsv.flush();
    }
    // S7 phase 2 Task 7 (CS_FACTOR_CROSSCHECK, P2-RA14, test-only): the stepper's crosscheck rows of the committed step (every Newton
    // step of its attempts) into factor_crosscheck.csv beside the ledger, with the step index
    cs::CsvWriter fcsv;
    void append_factor_crosscheck(long long step) {
        const std::vector<cs::Stepper::FactorCrosscheckRow> rows = stepper->take_factor_crosscheck_rows();
        if (rows.empty()) return;
        if (!fcsv.is_open() && !ledger_dir.empty())
            fcsv.open((std::filesystem::path(ledger_dir) / "factor_crosscheck.csv").string(), factor_crosscheck_columns());
        if (!fcsv.is_open()) return;
        for (const cs::Stepper::FactorCrosscheckRow& r : rows)
            fcsv.row({double(step), double(r.solve), double(r.newton), double(r.on_factor), double(r.factor_age), double(r.stale),
                      double(r.iters_run), double(r.iters_bj), double(r.conv_run), double(r.conv_bj), r.ms_run, r.ms_bj, r.rd_ratio_run,
                      r.rd_ratio_bj});
    }

    StepResult step(std::optional<double> t_stop);
    double step_size(std::optional<double> t_stop, double& v_max);
    bool take_snapshot(double h, double v_max);
    std::optional<StepResult> run_step(double h, double hp, int redo, bool may_redo, Clock::time_point t_step);
    // S7 P-R11, D1 (the plan's Task 16): 83a5db6's host algebra (set_reference_algebra(true)) and the device algebra
    std::optional<StepResult> run_step_reference(double h, double hp, int redo, bool may_redo, Clock::time_point t_step);
    std::optional<StepResult> run_step_device(double h, double hp, int redo, bool may_redo, Clock::time_point t_step);
    void init_row(LedgerRow& row, double h, double hp, int redo, double t_n) const;
    void commit_monitors(StepResult& res, LedgerRow& row, const StepInfo& info, const CommitInfo& ci, double h, double t_n);
    void read_sweep();
    void materialize_detail();
    void materialize_attempts();

    // S7 D1: sweep_velocity on device outputs: N v into d_Nv, dv into the sweep's words (k_reduce's interface maximum and k_dv_final,
    // max(dv_max, h |g|) as std::max picks), and the wall check's |x^K - x^n|_inf into the words' move (0 without free vertices)
    void sweep_velocity_device_impl(double h, double* d_Nv) {
        k_sweep_velocity<<<grid_for(nv), kBlock>>>(nv, stepper->device_x_solved(), stepper->device_x_prev(), known_d.data(),
                                                   v_state.data(), 1.0 / h, v_sweep.data());
        CS_CUDA_KERNEL_CHECK();
        ops->apply_N_device(v_sweep.data(), d_Nv);
        if (nf > 0) {
            k_interface_motion<<<grid_for(nf), kBlock>>>(nf, ops->d_interface(), v_sweep.data(), stepper->device_v(),
                                                         stepper->device_x_solved(), stepper->device_x_prev(), scratch_a.data(),
                                                         scratch_b.data());
            CS_CUDA_KERNEL_CHECK();
        }
        k_reduce<<<1, kBlock>>>(nf, scratch_a.data(), adm.dv_max.data(), 1);   // n = 0 writes 0: the host's dv_max = 0
        CS_CUDA_KERNEL_CHECK();
        launch_dv_final(adm.dv_max.data(), h * g_norm, d_sweep.data());
        k_reduce<<<1, kBlock>>>(nf, scratch_b.data(), &d_sweep.data()->move, 1);
        CS_CUDA_KERNEL_CHECK();
    }
};

StepResult AeroSimulator::Impl::step(std::optional<double> t_stop) {
    AIR_NVTX_RANGE("step");   // S7 section 4.4
    if (stepper->step_open()) throw std::logic_error("AeroSimulator::step: the shell has a step open");
    if (t_stop && !(*t_stop > stepper->time()))
        throw std::invalid_argument("AeroSimulator::step: t_stop = " + g17(*t_stop) + " s is not after the time " +
                                    g17(stepper->time()) + " s");
    const auto t_step = Clock::now();
    const double t_n = stepper->time();   // only the shell's commit advances it within the step
    double v_max = 0.0;
    double h = step_size(t_stop, v_max);
    v_max_prev = v_max;
    // the warm start's previous step (S3 §4.2 step 5): the last committed step's length; at the first step the air's own J^0 is
    // taken over the first attempt's h, so that a redo halves it as at every other step
    const double hp = h_prev > 0.0 ? h_prev : h;
    attempts.clear();
    attempts_pending = false;
    attempt_nw.clear();
    const bool snap = take_snapshot(h, v_max);
    // the run state an attempt changes before its commit, put back for a redo (S3 §4.6): the probe schedule and the added-mass
    // carry (its values and has-estimate flags; a probing attempt folds into it). The rest of the run state (h_prev, h_cfl,
    // dx_band_prev, held_prev, step_index, the ledger) changes only once the step commits.
    const int last_probe_0 = last_probe;
    const bool probe_pending_0 = probe_pending;
    std::optional<AddedMassCarry> carry_0;
    if (snap) {
        if (reference) {
            carry_0 = carry;
        } else {   // S7 D1: the device carry's copy, asynchronous on the legacy stream (the attempts' kernels follow it there)
            CS_CUDA_CHECK(cudaMemcpyAsync(adm.m_a_tri_saved.data(), adm.m_a_tri.data(), adm.m_a_tri.bytes(), cudaMemcpyDeviceToDevice, 0));
            CS_CUDA_CHECK(cudaMemcpyAsync(adm.has_tri_saved.data(), adm.has_tri.data(), adm.has_tri.bytes(), cudaMemcpyDeviceToDevice, 0));
        }
    }
    auto put_back = [&] {
        last_probe = last_probe_0;
        probe_pending = probe_pending_0;
        if (carry_0) carry = *carry_0;   // copied when the step has a snapshot: a redo, and the catch's put back, need one
        if (snap && !reference) {
            CS_CUDA_CHECK(cudaMemcpyAsync(adm.m_a_tri.data(), adm.m_a_tri_saved.data(), adm.m_a_tri.bytes(), cudaMemcpyDeviceToDevice, 0));
            CS_CUDA_CHECK(cudaMemcpyAsync(adm.has_tri.data(), adm.has_tri_saved.data(), adm.has_tri.bytes(), cudaMemcpyDeviceToDevice, 0));
        }
    };
    stepper->set_step(h);
    try {
        for (int redo = 0;; ++redo) {
            std::optional<StepResult> res = run_step(h, hp, redo, snap && redo < cfg.n_redo, t_step);
            if (res) {
                res->snapshot = snap;
                return *res;
            }
            // the wall check failed and the step has a snapshot (S3 §4.6): both sides back at t^n, the run state as before the first
            // attempt, and the step again from S3 §4.2 step 2 at h / 2 (step 1 is not re-run, no new snapshot is taken)
            cs::log().debug("AeroSimulator: step {}: the wall check failed at h = {:.6g} s ({:.3f} cells); redo {} at h / 2",
                            step_index, h, attempts.back().wall_move_cells, redo + 1);
            stepper->discard();
            // Task 5's re-review N2 (carried to Task 16): the run state is put back whether or not the air's discard throws (its
            // deferred error words are thrown there, after its restore)
            try {
                air->discard();
            } catch (...) {
                put_back();
                throw;
            }
            put_back();
            h *= 0.5;
            stepper->set_step(h);
        }
    } catch (...) {
        // Before the shell's commit: the shell back at x^n without an impulse; with a snapshot the air back at it and the run state
        // as before the step, so that the step can be taken again (without one the air's step stays open: undoing it needs the
        // snapshot). After the shell's commit (its time has moved on: the exception came from the air's commit, the CFL check or
        // the ledger) nothing is rolled back: the air's discard would take its step back alone and part the two sides at
        // different times; such a run cannot go on (the runner ends it).
        const bool shell_committed = stepper->time() != t_n;
        try {
            if (stepper->step_open()) stepper->discard();
        } catch (...) {
            // the original exception is the one to report
        }
        try {
            stepper->set_impulse(nullptr);
        } catch (...) {
        }
        if (snap && !shell_committed) {
            try {
                air->discard();   // refused when the air's step is not open (the exception came before its begin_step)
            } catch (...) {
            }
            // Task 5's re-review N2: unconditional, so that a discard throwing the air's deferred error leaves no attempt's probe
            // schedule or carry behind
            try {
                put_back();
            } catch (...) {
            }
        }
        v_max_next_valid = false;   // S7 D4: an attempt's walls may have replaced the interface set the next step's speed reduces over
        throw;
    }
}

// S3 §4.6: the air's snapshot before begin_step, when the policy asks for one and the air can take it; true when taken
bool AeroSimulator::Impl::take_snapshot(double h, double v_max) {
    bool wanted = false;
    switch (policy) {
        case SnapshotPolicy::Always: wanted = true; break;
        // the a-priori bound (S3 §4.6, CM §9.1): dx_band the previous step's, 0 before the first step (any motion fires it)
        case SnapshotPolicy::WhenNeeded: wanted = cfg.c_s * h * v_max > 0.5 * dx_band_prev; break;
        case SnapshotPolicy::Never: break;
    }
    // no snapshot, hence no redo, until the air's flow-map ring is full: a failing step there is committed and flagged
    if (!wanted || step_index < ring_steps) return false;
    try {
        air->snapshot();
        return true;
    } catch (const std::logic_error& e) {
        // the air refused (its ring not full yet, against ring_steps): the step goes on without a snapshot, as the policy's
        // "never" would; logged once, the run is not stopped for it
        if (snapshot_refusals++ == 0)
            cs::log().warn("AeroSimulator: step {}: the air refused the snapshot ({}); such a step has no redo (its failed wall check "
                           "is flagged), and further refusals are not logged", step_index, e.what());
        return false;
    }
}

double AeroSimulator::Impl::step_size(std::optional<double> t_stop, double& v_max) {
    // 1. the step size (S3 §4.2 step 1; CM §9.1): h0 caps the air's CFL step; from the second step on, the sheet may move at most
    // dx_band / c_s at its speed v_max over the previous interface set (all free vertices before any wall), which the snapshot
    // policy's a-priori bound reads too
    // (S7 section 5: under the cfl and h0 policies h is the run's fixed step; the speed is still reduced, for the snapshot
    // decision and the ledger's sheet_cells)
    double h = fixed_h > 0.0 ? fixed_h : std::min(cfg.h0, h_cfl);
    v_max = 0.0;
    if (nf > 0) {
        if (!reference && v_max_next_valid) {
            // S7 D4 (the plan's Task 16): the previous step's readback carries this reduction's value, launched after its commit on the
            // same inputs (k_speed over its interface set at v^{n+1}, the same k_reduce): the same bits, no synchronisation here
            v_max = v_max_next;
        } else {   // the reference algebra; the first step; a step after one that threw
            k_speed<<<grid_for(nf), kBlock>>>(nf, ops->n_walls() > 0 ? ops->d_interface() : nullptr, stepper->device_v(),
                                              scratch_a.data());
            CS_CUDA_KERNEL_CHECK();
            v_max = reduce(scratch_a.data(), nf, true);
        }
        if (fixed_h <= 0.0 && dx_band_prev > 0.0 && v_max > 0.0) h = std::min(h, dx_band_prev / (cfg.c_s * v_max));
    }
    if (!(h > 0.0) || !std::isfinite(h))
        throw std::runtime_error("AeroSimulator::step: step size h = " + std::to_string(h) + " (h0 " + std::to_string(cfg.h0) +
                                 ", the air's CFL step " + std::to_string(h_cfl) + ")");
    // the frame boundary (S3 §4.2 step 1), with Cirrus's Driver's rule (src/cirrus/common/Driver.cpp): land on t_stop, or halve
    // what is left when one full step would leave less than another. A rest above h by a relative 1e-6 or less is landed: the
    // summed clock's round-off (49 steps of 0.1 ms leave 0.1 ms + 2.6e-19 s of a 5 ms frame) would otherwise halve a full step,
    // and it grows with t (a relative 1e-9 would re-split fixed-h frames past t of about 1 s at h0); a landed step exceeds the
    // CFL and a-priori caps by 1e-6 of h at most
    if (t_stop) {
        const double rest = *t_stop - stepper->time();   // > 0 (step checked it)
        if (rest <= h * (1.0 + 1e-6)) h = rest;
        else if (2.0 * h >= rest) h = 0.5 * rest;
    }
    // the step must advance the clock (S3 final review, I1): t + h == t means h is below the clock's resolution (an ulp of t), as
    // when the air's CFL step collapses in a runaway (V6(c): h fell to 1.2e-27 s and the last 409 of its 2589 steps stood at
    // t = 0.0838134 s, each a full coupled step of shell and Robin solves). Parameter-free, and no sane step meets it: h0 =
    // 4.9e-5 s against an ulp of 4.4e-16 s at t = 2 s, and the runner's frame landings are above 1e-12 of the frame's end. Thrown
    // here, before the snapshot and the air's begin_step: nothing has changed
    const double t_n = stepper->time();
    if (t_n + h == t_n)
        throw std::runtime_error("AeroSimulator::step: step " + std::to_string(step_index) + ": the step size h = " + g17(h) +
                                 " s cannot advance the clock at t = " + g17(t_n) + " s (t + h == t, h below the clock's resolution; h0 " +
                                 g17(cfg.h0) + " s, the air's CFL step " + g17(h_cfl) + " s)");
    return h;
}

// One attempt of the step: S3 §4.2 steps 2-9 at the step size h, which the caller has set (Stepper::set_step); hp the warm
// start's previous step length, redo the attempts before this one. The sheet state at t^n, the air's step, the operators and
// beta, the warm start, the sweeps, the wall check, the commit and the ledger row. When the wall check fails and may_redo (the
// step has a snapshot, and redos are left) it returns nothing, before the commit, with both sides' steps open: the caller
// discards them and redoes at h / 2. It records the attempt (attempts), reads the run's state and changes it once the step has
// committed (h_prev, h_cfl, dx_band_prev, held_prev, step_index, the ledger), apart from the probe schedule and the added-mass
// carry, which a probing attempt updates and the caller puts back for a redo.
std::optional<StepResult> AeroSimulator::Impl::run_step(double h, double hp, int redo, bool may_redo, Clock::time_point t_step) {
    return reference ? run_step_reference(h, hp, redo, may_redo, t_step) : run_step_device(h, hp, redo, may_redo, t_step);
}

// the row's settings and the attempt's identity (both algebras)
void AeroSimulator::Impl::init_row(LedgerRow& row, double h, double hp, int redo, double t_n) const {
    row.step = step_index;
    row.t = t_n;
    row.h = h;
    row.h_prev = hp;
    row.redo = redo;
    row.beta_rule = int(rule);
    row.increment_velocity_tol = stepper->scene().desc.newton.increment_velocity_tol;
    row.rel_tol = stepper->scene().desc.linear_solver.rel_tol;
    row.K_min = stepper->scene().desc.contact.K_min;
    row.step_policy = int(acc.step_policy);   // Task 1's settings (cs::StepPolicyKind's code)
    row.n_sub = 1;
    row.window = h;
    row.relax = acc.relax;                    // S7 7.4 (phase 2 Task 2): acceleration.relax (1 under legacy)
    row.robin_tol_max = 1e-6;                 // the legacy value (no Robin solve); run_step_device sets the step's largest (phase 2 Task 3)
    row.factor_age = -1;
    row.graphs |= acc.air_cg_graph ? kGraphAirCg : 0;   // S7 A4: the air's solves replay the CG graph (section 9.4's bit 1)
    row.graphs |= acc.newton_on_device ? kGraphNewton : 0;   // S7 S2: the shell's Newton steps replay their graph (section 9.4's bit 4)
    row.api_launches = row.api_graph_launches = row.api_syncs = row.api_allocs = -1;
    row.sheet_cells = dx_band_prev > 0.0 ? cfg.c_s * h * v_max_prev / dx_band_prev : 0.0;
}

// after the air's commit (both algebras): its CFL step checked and kept for the next step, the step's measured CFL number and S7
// section 5.4's monitors
void AeroSimulator::Impl::commit_monitors(StepResult& res, LedgerRow& row, const StepInfo& info, const CommitInfo& ci, double h, double t_n) {
    check_dt_cfl(ci.dt_cfl, "step " + std::to_string(step_index) + ": the air's CFL step for the next step");
    h_cfl = ci.dt_cfl;
    // S7 section 5.4: the step's measured CFL number, c_air h / dt_cfl = max |u^{n+1}| h / dx_b (0 in still air, dt_cfl = +inf)
    row.cfl = std::isfinite(ci.dt_cfl) ? c_air * h / ci.dt_cfl : 0.0;
    res.cfl = row.cfl;
    if (row.cfl > monitors.cfl_max) monitors.cfl_max = row.cfl, monitors.cfl_max_step = step_index;
    add_step_limit(monitors, air->step_limit_counts());   // S7 A15 (the plan's Task 11): every policy and both step paths, the committed step's counts
    if (fixed_h > 0.0) {
        if (acc.cfl < 1.0 && row.cfl > acc.cfl) ++monitors.steps_over_C;
        if (flowmap_stride > 1 && row.cfl > 0.5) {   // the gauge's half-cell assumption (section 5.3)
            ++monitors.steps_over_half_at_stride;
            monitors.trace_no_predecessor += info.trace_no_predecessor;
            monitors.trace_shared_face += info.trace_shared_face;
        }
        if (row.cfl > 1.0) {   // the stencil's limit: the run stops before the next step (the runner's exit code 6)
            // S7 phase 1's final review (fix round B): the options that remain at the run's C (the s7 profile's default is already 0.5,
            // section 5.8's fallback): the legacy step policy, or a C below the run's (acceleration.cfl)
            char msg[512];
            std::snprintf(msg, sizeof msg,
                          "the fixed step's CFL assumption failed at step %d, t = %.9g s: max|u| = %.4g m/s > dx_b/h = %.4g m/s; rerun with "
                          "--set acceleration.step_policy=legacy, or with a C below this run's %g (--set acceleration.cfl=<C>)",
                          step_index, t_n, row.cfl * info.dx_band / h, info.dx_band / h, acc.cfl);
            res.cfl_stop = true;
            res.stop_message = msg;
        }
    }
}

// S7 P-R11 (the plan's Task 16): 83a5db6's host algebra of the attempt, kept as the reference the tests compare the device algebra
// against (set_reference_algebra(true))
std::optional<StepResult> AeroSimulator::Impl::run_step_reference(double h, double hp, int redo, bool may_redo, Clock::time_point t_step) {
    cs::WallTerm& wall = *stepper->wall_term();
    const double t_n = stepper->time();
    attempt_h = h;   // S7 phase 2 Task 1: the sweep crosscheck's tolerance

    StepResult res;
    res.h = h;
    res.redo = redo;
    LedgerRow row;
    init_row(row, h, hp, redo, t_n);
    // per attempt: a redone step's shell statistics (shell_stats(), stats.csv) and the ledger's shell columns are its committed
    // attempt's; only the ledger's total_ms covers the discarded attempts (ledger.h)
    shell_sum = cs::StepStats{};
    sweeps.clear();
    sweep_stats.clear();
    int solves = 0;
    double air_ms = 0.0, robin_ms = 0.0;

    // 2. the sheet at t^n (S3 P6): known = prescribed or held at t^n + h, with the scripted velocity (S7 S7: the stepper's
    // evaluation of the targets and the held mask at the same t^n + h, done once for the step and shared with its solves)
    {
        AIR_NVTX_RANGE("sheet_state");   // S7 section 4.4
        stepper->prepare_targets();
        held = stepper->held_host();   // empty without held regions (a scene with none)
        known_h.assign(size_t(nv), 0);
        for (int i = 0; i < nv; ++i) known_h[size_t(i)] = (i >= nf || (!held.empty() && held[size_t(i)] != 0)) ? 1 : 0;
        if (nv > 0) {
            known_d.upload(known_h.data(), size_t(nv));
            k_sheet_state<<<grid_for(nv), kBlock>>>(nv, stepper->device_x_prev(), stepper->device_v(), stepper->device_targets(),
                                                    known_d.data(), 1.0 / h, x_state.data(), v_state.data());
            CS_CUDA_KERNEL_CHECK();
        }
    }
    bool released = false;
    for (size_t i = 0; i < held_prev.size() && i < held.size(); ++i) released = released || (held_prev[i] && !held[i]);

    // 3. the air's step begins; the walls
    auto t_air = Clock::now();
    SheetState state;
    state.d_x = reinterpret_cast<const double*>(x_state.data());
    state.d_v = reinterpret_cast<const double*>(v_state.data());
    state.d_known = known_d.data();
    const StepInfo info = air->begin_step(t_n, h, state);
    const WallList wl = air->walls();
    std::vector<Wall> walls(wl.host_walls, wl.host_walls + wl.n);
    const int nw = int(walls.size());
    const size_t nws = size_t(nw);
    row.air_phase = air->flowmap_phase();
    air_ms += ms_since(t_air);
    row.n_walls = nw;
    row.n_components = info.n_components;
    row.n_pockets = info.n_pockets;
    // S7 A10 (the plan's Task 9): the air labelled the step's grid with its passes as a conditional-while graph (section 9.4's bit 2):
    // every step of the real air with a sheet under s7; under legacy the air runs 83a5db6's host loop and reports none (Task 10, Task
    // 9's review M-5), and the tests' mock air reports none
    row.graphs |= info.labelling_graph ? kGraphLabelling : 0;

    // 4. the operators and beta
    ops->build(walls.data(), nw, stepper->device_x_prev(), known_d.data());
    row.n_interface = ops->n_interface();
    std::vector<double> m_f(nws), m_a(nws), beta(nws);
    std::vector<uint8_t> has_m_a(nws, 0);   // 1 where the wall has an added-mass estimate, the probe's or carried
    wall_sheet_mass(walls.data(), nw, sigma_tri, cfg.tau_min, m_f.data());
    probe_pending = probe_pending || released || last_probe < 0 || step_index - last_probe >= cfg.probe_stride;
    if (probe_pending && nw > 0) {
        std::vector<double> m_a_probe(nws);
        t_air = Clock::now();
        air->probe(m_a_probe.data());
        air_ms += ms_since(t_air);
        carry.fold(walls.data(), nw, m_f.data(), m_a_probe.data(), m_a.data(), has_m_a.data());
        last_probe = step_index;
        probe_pending = false;
        row.probe = 1;
    } else {
        carry.spread(walls.data(), nw, m_f.data(), m_a.data(), has_m_a.data());
    }
    for (double x : m_a) row.m_a_trace += x;
    std::vector<uint8_t> contact_tri;
    if (rule == BetaRule::ContactAware) {   // R4: a triangle with a known vertex or a vertex of an active contact pair
        std::vector<uint8_t> flagged(known_h);
        if (cs::ContactSystem* contact = stepper->contact_system()) {
            std::vector<int> verts;
            contact->active_pair_vertices(verts);
            for (int v : verts)
                if (v >= 0 && v < nv) flagged[size_t(v)] = 1;
        }
        contact_tri.assign(size_t(n_tri), 0);
        for (int t = 0; t < n_tri; ++t) {
            const int3& id = tris[size_t(t)];
            contact_tri[size_t(t)] = (flagged[size_t(id.x)] || flagged[size_t(id.y)] || flagged[size_t(id.z)]) ? 1 : 0;
        }
    }
    wall_beta(rule, cfg.beta.alpha, cfg.tau_min, walls.data(), nw, m_f.data(), m_a.data(), has_m_a.data(), contact_tri, beta.data());
    ops->assemble_K(beta.data());

    // 5. the warm start, an impulse over the previous step's length (S3 §4.2 step 5)
    std::vector<double> J0(nws, 0.0);
    if (nw > 0) {
        t_air = Clock::now();
        air->warm_start_J(J0.data());
        air_ms += ms_since(t_air);
        for (double& x : J0) x *= h / hp;
    }

    // 6. sweep 0: the shell's step under the carried impulse N^T J^0, without the wall term (CM §5.1); S7's range "sweep 0" ends
    // after it (its declarations outlive it)
    std::optional<air::NvtxRange> sweep0_range(std::in_place, air::SweepRangeName(0));
    if (nw > 0 && nf > 0) {
        ops->apply_NT(J0.data(), nt_out.data());
        // on the legacy default stream, as set_impulse copies: load-bearing (Task 14's review M-2): this legacy hop orders the
        // air's per-thread-stream writes before the PCG stream's Newton step (stepper.cu, at the Newton step's wait)
        k_to_real3<<<grid_for(nf), kBlock>>>(nf, nt_out.data(), impulse.data());
        CS_CUDA_KERNEL_CHECK();
        stepper->set_impulse(impulse.data());
    } else {
        stepper->set_impulse(nullptr);
    }
    wall.enable(false);
    solve_shell(solves);
    const double mu = stepper->last_stats().mu;   // estimated by the attempt's first solve
    stepper->set_impulse(nullptr);   // the regular sweeps feel the air through the wall term only
    std::vector<double> Nv;
    double dv = sweep_velocity(h, Nv);
    std::vector<double> J(nws), nu(nws), sigma(nws);
    std::vector<int> iters;
    double resid_max = 0.0;
    double r_p = 0.0, r_d = 0.0;
    auto robin = [&](std::vector<double>& J_out, std::vector<double>& nu_out) {
        SolveInfo si;
        const auto t_robin = Clock::now();
        air->robin_solve(sigma.data(), beta.data(), J_out.data(), nu_out.data(), &si);
        robin_ms += ms_since(t_robin);
        iters.push_back(si.iters);
        resid_max = std::max(resid_max, si.residual);
    };
    if (nw > 0) {
        for (int f = 0; f < nw; ++f) sigma[size_t(f)] = Nv[size_t(f)] - J0[size_t(f)] / beta[size_t(f)];
        robin(J, nu);
        r_p = max_abs_diff(Nv, nu);   // the staggered scheme's |N v^0 - nu^1| (S3 §4.3)
    }
    if (record_sweeps) sweeps.push_back(SweepRecord{0, r_p, 0.0, dv, Nv, J, nu});
    // sweep 0's stat when the device algebra reads it (no regular sweep follows, or the test's record): the same rows both ways
    if (!(cfg.k_max >= 1 && nw > 0) || record_sweeps) sweep_stats.push_back(SweepStat{0, r_p, 0.0, dv});
    sweep0_range.reset();

    // 7. the regular sweeps (CM §5.1, §5.2)
    std::vector<double> J_in = J0, nu_in(nws, 0.0);   // J^K and nu^K: what the last shell solve was driven by
    std::vector<double> nu_hat(nws), J_next(nws), nu_next(nws);
    int K = 0;
    bool converged = false;
    for (int k = 1; k <= cfg.k_max && nw > 0; ++k) {
        AIR_NVTX_RANGE(air::SweepRangeName(k));   // S7 section 4.4
        if (k == 1) wall.set_walls(ops->n_wall_triangles(), ops->d_wall_triangle_ids(), ops->d_wall_triangle_normals(), ops->d_K());
        for (int f = 0; f < nw; ++f) nu_hat[size_t(f)] = nu[size_t(f)] + J[size_t(f)] / beta[size_t(f)];
        ops->assemble_g(nu_hat.data());
        wall.set_targets(ops->d_g());
        wall.enable(true);
        solve_shell(solves);
        dv = sweep_velocity(h, Nv);
        for (int f = 0; f < nw; ++f) sigma[size_t(f)] = Nv[size_t(f)] - J[size_t(f)] / beta[size_t(f)];
        robin(J_next, nu_next);
        r_p = max_abs_diff(Nv, nu_next);
        r_d = max_abs_diff(nu_next, nu);
        J_in.swap(J);
        nu_in.swap(nu);
        J.swap(J_next);
        nu.swap(nu_next);
        K = k;
        if (record_sweeps) sweeps.push_back(SweepRecord{k, r_p, r_d, dv, Nv, J, nu});
        sweep_stats.push_back(SweepStat{k, r_p, r_d, dv});
        const double tol = cfg.eps_a + cfg.eps_r * dv;
        if (r_p <= tol && r_d <= tol && k >= cfg.min_sweeps) {
            converged = true;
            break;
        }
    }

    // 8. the wall check (CM §9.2) on the solved state: a failure is redone by the caller when may_redo, else flagged
    double move = 0.0;
    if (nf > 0) move = reduce(scratch_b.data(), nf, true);   // sweep_velocity's |x^K - x^n|_inf over the interface
    row.wall_move_cells = info.dx_band > 0.0 ? move / info.dx_band : 0.0;
    res.flagged = info.dx_band > 0.0 && move > info.dx_band;
    attempts.push_back(AttemptRecord{h, mu, row.wall_move_cells, res.flagged, row.probe, J0});
    if (res.flagged && may_redo) return std::nullopt;

    // 9. the commit: v^{n+1} = v^K, read above before the shell commits; w_c = tau (N v^{n+1}) (CM §5.5)
    std::vector<double> w_c(nws), J_felt(nws), J_c(nws);
    for (int f = 0; f < nw; ++f) {
        w_c[size_t(f)] = walls[size_t(f)].tau * Nv[size_t(f)];
        // the impulse the last shell solve felt (CM §10, App. A.4); J^0 when K = 0
        J_felt[size_t(f)] = K == 0 ? J0[size_t(f)] : J_in[size_t(f)] - beta[size_t(f)] * (Nv[size_t(f)] - nu_in[size_t(f)]);
    }
    {
        AIR_NVTX_RANGE("commit.shell");   // S7 section 4.4
        stepper->commit();
    }
    {   // S7 D6 (the plan's Task 17): the reference's sheet record is 83a5db6's runner's, from the downloaded state
        Eigen::Matrix3Xd X, V;
        stepper->positions(X);
        stepper->velocities(V);
        last_sheet = sheet_record(X.data(), V.data(), stepper->scene().mass.data(), nf);
    }
    // the step's energy (the last solve's final energy) and shell time (every solve and the commit), GPU-event milliseconds, from the
    // commit's step-end readback (S7 S1; section 9.4)
    shell_sum.energy = stepper->last_stats().energy;
    shell_sum.time_ms = stepper->step_time_ms();
    // the debug sweep (logging.debug_check_penetration) runs in the commit, after the last solve's statistics were copied: its
    // value is the step's (S3 follow-up F3; -1e30 when the step has no candidate pair, as cs_run's stats.csv)
    shell_sum.max_penetration = stepper->last_stats().max_penetration;
    const auto t_commit = Clock::now();
    const CommitInfo ci = air->commit(w_c.data(), J_c.data());
    row.commit_ms = ms_since(t_commit);
    commit_monitors(res, row, info, ci, h, t_n);

    // the ledger (S3 §4.7; CM §10)
    std::vector<double> diff(nws);
    for (int f = 0; f < nw; ++f) diff[size_t(f)] = J_felt[size_t(f)] - J_c[size_t(f)];
    const double mom_err = nw > 0 ? norm_NT(diff) : 0.0;
    const double J_c_norm = nw > 0 ? norm_NT(J_c) : 0.0;
    // the bound's mass per wall (S3 §4.7 as amended): J_felt - J_c = (A - beta)(N v^K - nu^K), whose vector is r_p plus r_d:
    // beta_f for the shell's part, the added mass m_a,f for the air's where the wall has an estimate (none where not)
    double bound_mass = 0.0, J_norm = 0.0;
    double tan[3] = {0, 0, 0};
    const std::vector<double>& normals = ops->wall_normals();
    for (int f = 0; f < nw; ++f) {
        bound_mass += beta[size_t(f)] + (has_m_a[size_t(f)] ? m_a[size_t(f)] : 0.0);
        const double jc = J_c[size_t(f)];
        J_norm += std::fabs(jc);
        for (int c = 0; c < 3; ++c) tan[c] += jc * normals[3 * size_t(f) + size_t(c)];
        const int axis = walls[size_t(f)].axis;
        if (axis >= 0 && axis < 3) tan[axis] -= jc / clamped_tau(walls[size_t(f)].tau, cfg.tau_min);
    }
    res.sweeps = K;
    res.capped = nw > 0 && !converged;
    res.r_p = r_p;
    res.r_d = r_d;
    res.dv = dv;
    res.mom_err = mom_err;
    res.mom_err_bound = 2.0 * bound_mass * (cfg.eps_a + cfg.eps_r * dv);
    row.flagged = res.flagged ? 1 : 0;
    row.sweeps = K;
    row.capped = res.capped ? 1 : 0;
    row.r_p = r_p;
    row.r_d = r_d;
    row.dv = dv;
    row.J_norm = J_norm;
    row.mom_err = mom_err;
    row.mom_err_rel = J_c_norm > 0.0 ? mom_err / J_c_norm : 0.0;
    row.mom_err_bound = res.mom_err_bound;
    row.mom_tan = std::sqrt(tan[0] * tan[0] + tan[1] * tan[1] + tan[2] * tan[2]);
    row.leak_sum_m3 = ci.leak_sum_m3;
    row.leak_max_m3 = ci.leak_max_m3;
    if (!iters.empty()) {
        row.poisson_iters_min = *std::min_element(iters.begin(), iters.end());
        row.poisson_iters_max = *std::max_element(iters.begin(), iters.end());
        double s = 0.0;
        for (int it : iters) s += it;
        row.poisson_iters_mean = s / double(iters.size());
    }
    row.poisson_resid_max = std::max(resid_max, ci.solve.residual);
    row.commit_iters = ci.solve.iters;
    row.shell_solves = solves;
    row.shell_outer_iters = shell_sum.outer_iters;
    row.shell_newton = shell_sum.inner_newton;
    row.shell_pcg_iters = shell_sum.pcg_iters_total;
    row.shell_ms = shell_sum.time_ms;
    row.air_ms = air_ms;
    row.robin_ms = robin_ms;
    row.total_ms = ms_since(t_step);
    row.pcg_fused_solves = shell_sum.pcg_fused_solves;
    row.pcg_unfused_solves = shell_sum.pcg_unfused_solves;
    row.factor_age = stepper->factor_age();   // S7 phase 2 Task 7 (P2-RA17): the committed attempt's
    append_factor_crosscheck(row.step);       // S7 phase 2 Task 7 (P2-RA14, test-only): the step's crosscheck rows, when any
    row.growth_calls = cs::growth_tally().calls - growth_calls_seen;   // S7 P1 (Task 16)
    growth_calls_seen = cs::growth_tally().calls;
    if (step_end_hook) step_end_hook(row);
    ledger.append(row);

    detail.walls = std::move(walls);
    detail.normals = normals;
    detail.m_f = std::move(m_f);
    detail.m_a = std::move(m_a);
    detail.has_m_a = std::move(has_m_a);
    detail.beta = std::move(beta);
    detail.J0 = std::move(J0);
    detail.J_felt = std::move(J_felt);
    detail.w_c = std::move(w_c);
    detail.J_c = std::move(J_c);
    detail.n_interface = ops->n_interface();

    h_prev = h;
    dx_band_prev = info.dx_band;
    held_prev = held;
    ++step_index;
    return res;
}

// the sweep's packed words to the host: one pinned copy and one synchronisation (S7 D1, P2), and a failed nu check thrown with the
// air's message (P-R22)
void AeroSimulator::Impl::read_sweep() {
    CS_CUDA_CHECK(cudaMemcpyAsync(h_sweep, d_sweep.data(), sizeof(SweepReadback), cudaMemcpyDeviceToHost, 0));
    CS_CUDA_CHECK(cudaStreamSynchronize(0));
    if (h_sweep->robin.nu_bad_wall != kNoWall) throw_nu_check(h_sweep->robin);
}

// S7 D1-D5, D7 (the plan's Task 16): the attempt on the device. The reference's statements in its order (run_step_reference), every
// per-wall array on the device (adm, the step's set adm.kept[step_index % 2]), one pinned copy a regular sweep (and sweep 0's when no
// regular sweep follows), the wall check on the last copy's move before the shell's commit (P-R23), and the step's one readback after
// the commits: the ledger's sums and counts (StepReadback), the air's record and the shell's step-end words in one synchronisation
std::optional<StepResult> AeroSimulator::Impl::run_step_device(double h, double hp, int redo, bool may_redo, Clock::time_point t_step) {
    cs::WallTerm& wall = *stepper->wall_term();
    const double t_n = stepper->time();
    attempt_h = h;   // S7 phase 2 Task 1: the sweep crosscheck's tolerance

    StepResult res;
    res.h = h;
    res.redo = redo;
    LedgerRow row;
    init_row(row, h, hp, redo, t_n);
    // per attempt: a redone step's shell statistics (shell_stats(), stats.csv) and the ledger's shell columns are its committed
    // attempt's; only the ledger's total_ms covers the discarded attempts (ledger.h)
    shell_sum = cs::StepStats{};
    sweeps.clear();
    sweep_stats.clear();
    int solves = 0;
    events.clear();
    arena.reset();   // the attempt's scans (the previous attempt's consumers are kernels on this stream, queued before)
    v_max_next_valid = false;   // this attempt's walls replace the interface set; the commit below sets it again
    DeviceStepArrays& S = adm.kept[step_index & 1];
    launch_sweep_reset(d_sweep.data());
    launch_step_reset(d_step.data());
    if (acc.anderson > 0) aa.reset();   // S7 7.4 (P2-RC3): the history restarts at every attempt (a redo included)

    // 2. the sheet at t^n (S3 P6; D3): known = prescribed or held at t^n + h from the stepper's held mask on the device (S7 S7:
    // prepare_targets uploaded it with the targets), with the scripted velocity
    {
        AIR_NVTX_RANGE("sheet_state");   // S7 section 4.4
        stepper->prepare_targets();
        held = stepper->held_host();   // empty without held regions (a scene with none): the release test below
        if (nv > 0) {
            launch_known(nv, nf, stepper->device_held(), known_d.data());
            k_sheet_state<<<grid_for(nv), kBlock>>>(nv, stepper->device_x_prev(), stepper->device_v(), stepper->device_targets(),
                                                    known_d.data(), 1.0 / h, x_state.data(), v_state.data());
            CS_CUDA_KERNEL_CHECK();
        }
    }
    bool released = false;
    for (size_t i = 0; i < held_prev.size() && i < held.size(); ++i) released = released || (held_prev[i] && !held[i]);

    // 3. the air's step begins; the walls on the device (walls_device) and on the host (the attempt's and last_step()'s record)
    events.start(StageEvents::kBegin);
    SheetState state;
    state.d_x = reinterpret_cast<const double*>(x_state.data());
    state.d_v = reinterpret_cast<const double*>(v_state.data());
    state.d_known = known_d.data();
    const StepInfo info = air->begin_step(t_n, h, state);
    const DeviceWallList dwl = air->walls_device();
    const WallList wl = air->walls();
    std::vector<Wall> walls(wl.host_walls, wl.host_walls + wl.n);
    const int nw = dwl.n;
    if (wl.n != nw) throw std::logic_error("AeroSimulator: the air's device walls (" + std::to_string(nw) + ") are not its walls() (" +
                                           std::to_string(wl.n) + ")");
    const size_t nws = size_t(nw);
    row.air_phase = air->flowmap_phase();
    events.stop(StageEvents::kBegin);
    row.n_walls = nw;
    row.n_components = info.n_components;
    row.n_pockets = info.n_pockets;
    row.graphs |= info.labelling_graph ? kGraphLabelling : 0;   // S7 A10 (Task 9), as the reference

    // 4. the operators and beta (D2: built from the device wall list, the counts on the device)
    adm.ensure(nws);
    if (calib_mode != 0) adm.nu_ref.loose_resize(nws);   // S7 phase 2 Task 3: the calibration's reference nu (test-only)
    S.ensure(nws);
    if (acc.anderson > 0) aa.ensure(nws);   // S7 7.4: the history's 2 n_walls columns
    ops->build_device(dwl, stepper->device_x_prev(), known_d.data(), &arena);
    wall_sheet_mass_device(dwl.d_walls, nw, adm.sigma_tri.data(), n_tri, cfg.tau_min, S.m_f.data(),
                           &d_step.data()->sums.sheet_mass_error_wall);
    probe_pending = probe_pending || released || last_probe < 0 || step_index - last_probe >= cfg.probe_stride;
    const WallOps::Csr tri_rows = ops->triangle_csr();
    const TriangleWalls rows{n_tri, tri_rows.ptr, tri_rows.wall};
    CarryDevice carry_d{n_tri, adm.m_a_tri.data(), adm.has_tri.data()};
    // S7 phase 2 Task 5b (spec 7.5's measured option): beside sweep 0's shell solve, the probe is launched after the warm start J^0 (which
    // writes the air's Robin sides too) and joined and folded after sweep 0's velocities, before its datum (launch_sigma) and its Robin
    // solve: under R0 beta does not read m_a (beta.cu's needs_m_a false for sheet_mass), and nothing before the fold reads S.m_a,
    // S.has_m_a or the carry, so the move changes no value
    const bool probe_beside = probe_pending && nw > 0 && probe_beside_shell;
    if (probe_pending && nw > 0 && !probe_beside) {
        events.start(StageEvents::kProbe);
        air->probe_device(adm.m_a_probe.data());
        events.stop(StageEvents::kProbe);
        carry_fold_device(carry_d, rows, dwl.d_walls, nw, S.m_f.data(), adm.m_a_probe.data(), S.m_a.data(), S.has_m_a.data());
        last_probe = step_index;
        probe_pending = false;
        row.probe = 1;
    } else if (!probe_beside) {
        carry_spread_device(carry_d, rows, nw, S.m_f.data(), S.m_a.data(), S.has_m_a.data());
    }
    const uint8_t* contact_tri = nullptr;
    if (rule == BetaRule::ContactAware) {   // R4: a triangle with a known vertex or a vertex of an active contact pair
        cs::ContactSystem::DevicePairVertices pairs;
        if (cs::ContactSystem* contact = stepper->contact_system()) pairs = contact->d_active_pair_vertices();
        launch_contact_flags(nv, known_d.data(), pairs.n_pairs, pairs.type, pairs.idx, n_tri, tris_d.data(), adm.vertex_flag.data(),
                             adm.contact_tri.data());
        contact_tri = adm.contact_tri.data();
    }
    wall_beta_device(rule, cfg.beta.alpha, cfg.tau_min, dwl.d_walls, nw, S.m_f.data(), S.m_a.data(), S.has_m_a.data(), contact_tri, n_tri,
                     S.beta.data());
    ops->assemble_K_device(S.beta.data());

    // 5. the warm start, an impulse over the previous step's length (S3 §4.2 step 5)
    if (nw > 0) {
        events.start(StageEvents::kWarm);
        air->warm_start_J_device(S.J0.data());
        events.stop(StageEvents::kWarm);
        launch_scale(nw, h / hp, S.J0.data());
    }
    if (probe_beside) {   // S7 phase 2 Task 5b: the probe on the air's own stream, fenced after the warm start (its pair ~0 ms: no legacy work)
        events.start(StageEvents::kProbe);
        air->probe_device(adm.m_a_probe.data());
        events.stop(StageEvents::kProbe);
        last_probe = step_index;
        probe_pending = false;
        row.probe = 1;
    }
    const size_t attempt = attempt_nw.size();   // this attempt's J^0 for last_attempts(), copied on the device
    if (attempt >= adm.attempt_J0.size()) adm.attempt_J0.resize(attempt + 1);
    adm.attempt_J0[attempt].loose_resize(nws);
    if (nw > 0)
        CS_CUDA_CHECK(cudaMemcpyAsync(adm.attempt_J0[attempt].data(), S.J0.data(), sizeof(double) * nws, cudaMemcpyDeviceToDevice, 0));
    attempt_nw.push_back(nw);

    // 6. sweep 0: the shell's step under the carried impulse N^T J^0, without the wall term (CM §5.1)
    std::optional<air::NvtxRange> sweep0_range(std::in_place, air::SweepRangeName(0));
    if (nw > 0 && nf > 0) {
        ops->apply_NT_device(S.J0.data(), nt_out.data());
        // on the legacy default stream, as set_impulse copies: load-bearing (Task 14's review M-2)
        k_to_real3<<<grid_for(nf), kBlock>>>(nf, nt_out.data(), impulse.data());
        CS_CUDA_KERNEL_CHECK();
        stepper->set_impulse(impulse.data());
    } else {
        stepper->set_impulse(nullptr);
    }
    wall.enable(false);
    solve_shell(solves);
    const double mu = stepper->last_stats().mu;   // estimated by the attempt's first solve
    stepper->set_impulse(nullptr);   // the regular sweeps feel the air through the wall term only
    double* d_Nv = adm.Nv.data();
    sweep_velocity_device_impl(h, d_Nv);
    if (probe_beside) {   // S7 phase 2 Task 5b: the legacy stream (the fold reads m_a_probe) and the air's stream wait for the probe's end
        air->join_probe_device();
        carry_fold_device(carry_d, rows, dwl.d_walls, nw, S.m_f.data(), adm.m_a_probe.data(), S.m_a.data(), S.has_m_a.data());
    }
    // the sweeps' J and nu: three buffers each, J_in, J, J_next rotated as the reference's swaps (J_in and nu_in are read only from
    // sweep 1 on, where they hold the previous sweep's J and nu)
    double* J = adm.J[0].data();
    double* J_next = adm.J[1].data();
    double* J_in = adm.J[2].data();
    double* nu = adm.nu[0].data();
    double* nu_next = adm.nu[1].data();
    double* nu_in = adm.nu[2].data();
    const RobinSweepWords* words = air->robin_sweep_words_device();   // nullptr: an air without device words (the mock)
    // S7 phase 2 Task 3 (spec 7.3 (i), (ii); P-RB1, P-RB4): the Robin solves warm under acceleration.robin_warm; sweep 0 at its host
    // tolerance (1e-4 under "adaptive", else acceleration.robin_tol); a regular sweep under "adaptive" at the device rule's tolerance (its
    // word adm.tol, written by launch_robin_tol before the call: no host round trip), else at acceleration.robin_tol. The legacy profile:
    // robin_solve_device(..., 1e-6, 0), 83a5db6's solves
    const int robin_warm = acc.robin_warm ? 1 : 0;
    const double sweep0_tol = acc.robin_tol_adaptive ? 1e-4 : acc.robin_tol;
    auto robin = [&](int k, double* J_out, double* nu_out) {
        const int pair = events.next_robin();
        events.start(pair);
        if (k >= 1 && acc.robin_tol_adaptive) air->robin_solve_device_at(adm.sigma.data(), S.beta.data(), J_out, nu_out, adm.tol.data(), robin_warm);
        else air->robin_solve_device(adm.sigma.data(), S.beta.data(), J_out, nu_out, k == 0 ? sweep0_tol : acc.robin_tol, robin_warm);
        events.stop(pair);
        if (words) launch_take_robin(words, d_sweep.data());
    };
    double tol_max = 1e-6;   // the ledger's robin_tol_max (P-RB19): the largest of the step's Robin solves' tolerances (init_row's 1e-6 without)
    if (nw > 0) {
        launch_sigma(nw, d_Nv, S.J0.data(), S.beta.data(), adm.sigma.data());
        robin(0, J, nu);
        tol_max = sweep0_tol;
        launch_residual_maxima(nw, d_Nv, nu, nullptr, d_sweep.data());   // the staggered scheme's |N v^0 - nu^1| (S3 §4.3)
    }
    const bool regular_sweeps = cfg.k_max >= 1 && nw > 0;
    double r_p = 0.0, r_d = 0.0, dv = 0.0, move = 0.0;
    // sweep 0's own copy: no regular sweep follows (or the test's record, or the calibration's rows: the next sweep's r_p_prev)
    if (!regular_sweeps || record_sweeps || calib_mode != 0) {
        read_sweep();
        r_p = h_sweep->r_p, dv = h_sweep->dv, move = h_sweep->move;
        if (record_sweeps)
            sweeps.push_back(SweepRecord{0, r_p, 0.0, dv, download_vector(d_Nv, nws), download_vector(J, nws), download_vector(nu, nws), sweep0_tol, 1,
                                         0.0});
        sweep_stats.push_back(SweepStat{0, r_p, 0.0, dv});
    }
    sweep0_range.reset();

    // 7. the regular sweeps (CM §5.1, §5.2): one packed copy each
    int K = 0;
    bool converged = false;
    int refused_prev = 0;   // S7 phase 2 Task 3 (P-RB3): the sweep before was refused by the stop guard
    for (int k = 1; k <= cfg.k_max && nw > 0; ++k) {
        AIR_NVTX_RANGE(air::SweepRangeName(k));   // S7 section 4.4
        if (k == 1)   // the wall triangles' count from build_device's pinned copy (the shell's solve between passed its event)
            wall.set_walls(ops->counts_host(0), ops->d_wall_triangle_ids(), ops->d_wall_triangle_normals(), ops->d_K());
        launch_nu_hat(nw, nu, J, S.beta.data(), adm.nu_hat.data());
        ops->assemble_g_device(adm.nu_hat.data());
        wall.set_targets(ops->d_g());
        wall.enable(true);
        solve_shell(solves);
        sweep_velocity_device_impl(h, d_Nv);
        // S7 7.4 (phase 2 Task 2, P2-RC1): the datum from xi = nu^k + alpha (N v^k - nu^k) (nu is nu^k here: the swaps follow);
        // relax exactly 1 runs phase 1's kernel (its bits)
        if (acc.relax == 1.0) launch_sigma(nw, d_Nv, J, S.beta.data(), adm.sigma.data());
        else launch_sigma_relaxed(nw, d_Nv, nu, J, S.beta.data(), acc.relax, adm.sigma.data());
        // S7 phase 2 Task 3 (spec 7.3 (ii), P-RB1, P-RB3): the sweep's tolerance from this sweep's sigma~ (S_sigma), the previous sweep's r_p,
        // r_d (the readback's, not yet overwritten) and this sweep's dv, with the guard's verdict, on the device
        if (acc.robin_tol_adaptive)
            launch_robin_tol(nw, adm.sigma.data(), d_sweep.data(), RobinTolRule{0.1, cfg.eps_a, cfg.eps_r}, refused_prev, adm.tol_scratch.data(),
                             adm.tol.data());
        // the calibration (test-only): the same Robin problem at 1e-6 from x = 0 first (the air's step as it was after it)
        if (calib_mode != 0) air->robin_reference_device(adm.sigma.data(), S.beta.data(), adm.nu_ref.data(), &d_sweep.data()->calib_ref_iters);
        robin(k, J_next, nu_next);
        if (calib_mode != 0) launch_calib_dnu(nw, nu_next, adm.nu_ref.data(), d_sweep.data());
        launch_residual_maxima(nw, d_Nv, nu_next, nu, d_sweep.data());
        std::swap(J_in, J);   // J_in <- J, J <- J_next, J_next <- the old J_in (the reference's three swaps)
        std::swap(J, J_next);
        std::swap(nu_in, nu);
        std::swap(nu, nu_next);
        K = k;
        const double r_p_prev = r_p, r_d_prev = r_d;   // S7 phase 2 Task 3: the calibration's row
        read_sweep();   // the sweep's one copy and synchronisation; a failed nu check thrown here
        r_p = h_sweep->r_p, r_d = h_sweep->r_d, dv = h_sweep->dv, move = h_sweep->move;
        const double tol_k = acc.robin_tol_adaptive ? h_sweep->tol : acc.robin_tol;   // S7 phase 2 Task 3
        const int tol_ok_k = acc.robin_tol_adaptive ? h_sweep->tol_ok : 1;
        const double S_k = acc.robin_tol_adaptive ? h_sweep->S_sigma : 0.0;
        tol_max = std::max(tol_max, tol_k);
        if (record_sweeps)
            sweeps.push_back(SweepRecord{k, r_p, r_d, dv, download_vector(d_Nv, nws), download_vector(J, nws), download_vector(nu, nws), tol_k,
                                         tol_ok_k, S_k});
        sweep_stats.push_back(SweepStat{k, r_p, r_d, dv});
        if (calib_mode != 0) {   // spec 7.3 (ii)'s inexactness ratio max_f |nu - nu(1e-6)| / r^{k-1}
            const double r_prev = std::max(r_p_prev, r_d_prev), dnu = h_sweep->calib_dnu;
            calib_csv.row({double(step_index), double(k), tol_k, double(tol_ok_k), double(h_sweep->robin.solve.iters), double(h_sweep->calib_ref_iters),
                           r_p_prev, r_d_prev, S_k, dv, dnu,
                           r_prev > 0 ? dnu / r_prev : (dnu > 0 ? std::numeric_limits<double>::infinity() : 0.0)});
        }
        const double tol = cfg.eps_a + cfg.eps_r * dv;
        if (r_p <= tol && r_d <= tol && k >= cfg.min_sweeps) {
            // S7 phase 2 Task 3 (spec 7.3 (ii), P-RB3): under "adaptive" only a sweep whose tolerance met the guard ends the step; otherwise
            // the next sweep runs at the stop-compatible tolerance (launch_robin_tol's refused_prev)
            if (!acc.robin_tol_adaptive || h_sweep->tol_ok) {
                converged = true;
                break;
            }
            refused_prev = 1;
        } else {
            refused_prev = 0;
        }
        // S7 7.4 (phase 2 Task 2, P2-RC3): Anderson's mixing for the next sweep: after a failed stop test, never after the last allowed
        // sweep; nu_in, J_in the iterate this sweep's shell solve was given, nu, J its output (the swaps above). The mixed iterate
        // overwrites nu, J: the next sweep's nu_hat and datum, and the commit's (J_in, nu_in), are the iterate the shell was given
        if (acc.anderson > 0 && k < cfg.k_max) aa.step(nw, nu_in, J_in, nu, J, S.beta.data(), &d_step.data()->sums.anderson_accepted);
    }

    // 8. the wall check (CM §9.2) on the last copy's move (P-R23): a failure is redone by the caller when may_redo, else flagged
    row.wall_move_cells = info.dx_band > 0.0 ? move / info.dx_band : 0.0;
    res.flagged = info.dx_band > 0.0 && move > info.dx_band;
    attempts.push_back(AttemptRecord{h, mu, row.wall_move_cells, res.flagged, row.probe, {}});   // J^0 on demand (last_attempts)
    attempts_pending = true;
    if (res.flagged && may_redo) return std::nullopt;

    // 9. the commit: w_c = tau (N v^{n+1}) and the felt impulse on the device (CM §5.5, §10), the shell's commit enqueued, the air's
    // commit on the device arrays, the ledger's sums (D5) and the next step's speed (D4), then the step's one readback
    launch_commit_inputs(nw, dwl.d_walls, d_Nv, S.J0.data(), J_in, nu_in, S.beta.data(), K, S.w_c.data(), S.J_felt.data());
    {
        AIR_NVTX_RANGE("commit.shell");   // S7 section 4.4
        stepper->commit_enqueue();
    }
    events.start(StageEvents::kCommit);
    air->commit_device(S.w_c.data(), S.J_c.data());
    events.stop(StageEvents::kCommit);
    StepReadback* d_end = d_step.data();
    launch_ledger_sums(nw, dwl.d_walls, S.beta.data(), S.m_a.data(), S.has_m_a.data(), S.J_c.data(), ops->d_wall_normals(), cfg.tau_min,
                       ops->d_counts(), d_end);
    if (nw > 0 && nf > 0) {   // norm_NT's statements on device inputs: the reference's kernels on the same values, the same bits
        launch_diff(nw, S.J_felt.data(), S.J_c.data(), adm.diff.data());
        ops->apply_NT_device(adm.diff.data(), nt_out.data());
        k_norm2<<<grid_for(nf), kBlock>>>(nf, nt_out.data(), scratch_a.data());
        CS_CUDA_KERNEL_CHECK();
        k_reduce<<<1, kBlock>>>(nf, scratch_a.data(), &d_end->sums.mom_err2, 0);
        CS_CUDA_KERNEL_CHECK();
        ops->apply_NT_device(S.J_c.data(), nt_out.data());
        k_norm2<<<grid_for(nf), kBlock>>>(nf, nt_out.data(), scratch_a.data());
        CS_CUDA_KERNEL_CHECK();
        k_reduce<<<1, kBlock>>>(nf, scratch_a.data(), &d_end->sums.J_c_norm2, 0);
        CS_CUDA_KERNEL_CHECK();
    }
    if (nw > 0) CS_CUDA_CHECK(cudaMemcpyAsync(S.normals.data(), ops->d_wall_normals(), sizeof(double3) * nws, cudaMemcpyDeviceToDevice, 0));
    if (nf > 0) {   // D4: step_size's reduction for the next step, on v^{n+1} (k_finish ran above, on this stream) and this interface set
        k_speed<<<grid_for(nf), kBlock>>>(nf, nw > 0 ? ops->d_interface() : nullptr, stepper->device_v(), scratch_a.data());
        CS_CUDA_KERNEL_CHECK();
        k_reduce<<<1, kBlock>>>(nf, scratch_a.data(), &d_end->sums.v_max_next, 1);
        CS_CUDA_KERNEL_CHECK();
    }
    // S7 D6 (the plan's Task 17): the sheet record of x^{n+1}, v^{n+1} (k_finish ran in commit_enqueue, on this stream), read with the
    // copy below: the runner downloads no position or velocity a step
    sheet_record_device(stepper->device_x_prev(), stepper->device_v(), stepper->device_mass(), nf, &d_end->sheet);
    // the step's one synchronisation (P2): the driver's words, the air's record, and the shell's step-end copies (commit_enqueue's)
    CS_CUDA_CHECK(cudaMemcpyAsync(h_step, d_end, sizeof(StepReadback), cudaMemcpyDeviceToHost, 0));
    if (air_record_bytes > 0)
        CS_CUDA_CHECK(cudaMemcpyAsync(pinned_record.p, air->step_record_device(), air_record_bytes, cudaMemcpyDeviceToHost, 0));
    CS_CUDA_CHECK(cudaStreamSynchronize(0));
    last_sheet = to_sheet_record(h_step->sheet);   // S7 D6: the committed state's record
    stepper->commit_finish();
    // the step's energy (the last solve's final energy) and shell time (every solve and the commit), GPU-event milliseconds, from the
    // commit's step-end readback (S7 S1; section 9.4), and the debug sweep's value (S3 follow-up F3)
    shell_sum.energy = stepper->last_stats().energy;
    shell_sum.time_ms = stepper->step_time_ms();
    shell_sum.max_penetration = stepper->last_stats().max_penetration;
    const LedgerSums& sums = h_step->sums;
    // the deferred refusals (A2's rule), with 83a5db6's messages, WallOps::build's first as there
    if (sums.build_error_wall != kNoWall) {
        const int f = sums.build_error_wall;
        throw std::invalid_argument("WallOps::build: wall " + std::to_string(f) + " crosses triangle " + std::to_string(walls[size_t(f)].triangle) +
                                    ", not one of the sheet's " + std::to_string(n_tri));
    }
    if (sums.sheet_mass_error_wall != kNoWall) {
        const int f = sums.sheet_mass_error_wall;   // the first refused wall: the host's loop over walls 0..f throws its message at f
        std::vector<double> m(size_t(f) + 1);
        wall_sheet_mass(walls.data(), f + 1, sigma_tri, cfg.tau_min, m.data());
        throw std::logic_error("wall_sheet_mass: wall " + std::to_string(f) + " refused on the device but not on the host");
    }
    const CommitInfo ci = air->finish_step(air_record_bytes > 0 ? pinned_record.p : nullptr);
    commit_monitors(res, row, info, ci, h, t_n);

    // the ledger (S3 §4.7; CM §10) from the step's readback
    row.n_interface = sums.n_interface;
    row.m_a_trace = sums.m_a_trace;
    const double mom_err = std::sqrt(sums.mom_err2);
    const double J_c_norm = std::sqrt(sums.J_c_norm2);
    res.sweeps = K;
    res.capped = nw > 0 && !converged;
    res.r_p = r_p;
    res.r_d = r_d;
    res.dv = dv;
    res.mom_err = mom_err;
    res.mom_err_bound = 2.0 * sums.bound_mass * (cfg.eps_a + cfg.eps_r * dv);
    row.flagged = res.flagged ? 1 : 0;
    row.sweeps = K;
    row.capped = res.capped ? 1 : 0;
    row.anderson_accepted = sums.anderson_accepted;   // S7 7.4 (phase 2 Task 2): the step's mixed sweeps (0 when off)
    row.r_p = r_p;
    row.r_d = r_d;
    row.dv = dv;
    row.J_norm = sums.J_norm;
    row.mom_err = mom_err;
    row.mom_err_rel = J_c_norm > 0.0 ? mom_err / J_c_norm : 0.0;
    row.mom_err_bound = res.mom_err_bound;
    row.mom_tan = std::sqrt(sums.tan[0] * sums.tan[0] + sums.tan[1] * sums.tan[1] + sums.tan[2] * sums.tan[2]);
    row.leak_sum_m3 = ci.leak_sum_m3;
    row.leak_max_m3 = ci.leak_max_m3;
    // the Robin solves' iterations and residuals from the air's record (P-R19; the mock air's: its host SolveInfos)
    SolveInfo solves_info[64];
    const int n_solves = std::min(air->record_solves(air_record_bytes > 0 ? pinned_record.p : nullptr, solves_info, 64), 64);
    double resid_max = 0.0;
    if (n_solves > 0) {
        int lo = solves_info[0].iters, hi = solves_info[0].iters;
        double s = 0.0;
        for (int k = 0; k < n_solves; ++k) {
            lo = std::min(lo, solves_info[k].iters), hi = std::max(hi, solves_info[k].iters);
            s += solves_info[k].iters;
            resid_max = std::max(resid_max, solves_info[k].residual);
        }
        row.poisson_iters_min = lo;
        row.poisson_iters_max = hi;
        row.poisson_iters_mean = s / double(n_solves);
    }
    row.poisson_resid_max = std::max(resid_max, ci.solve.residual);
    row.commit_iters = ci.solve.iters;
    // S7 phase 2 Task 3 (section 9.4, P-RB19): the largest Robin tolerance of the step (init_row's 1e-6 without a Robin solve) and its
    // warm-started solves (the Robin solves and the commit; the air's record's count, 0 for an air without a record)
    if (nw > 0) row.robin_tol_max = tol_max;
    row.poisson_warm = air_record_bytes > 0 ? air->record_warm_solves(pinned_record.p) : 0;
    if (calib_mode != 0) {   // the calibration's step row (and, mode 2, the walls' J_c): downloads, untimed
        const std::vector<double> J_c = download_vector(S.J_c.data(), nws);
        const std::vector<double3> n_f = download_vector(S.normals.data(), nws);
        double I[3] = {0, 0, 0};
        for (size_t f = 0; f < nws; ++f) I[0] += J_c[f] * n_f[f].x, I[1] += J_c[f] * n_f[f].y, I[2] += J_c[f] * n_f[f].z;
        int robin_iters = 0;
        for (int k = 0; k < n_solves; ++k) robin_iters += solves_info[k].iters;
        calib_steps_csv.row({double(step_index), double(K), double(row.capped), row.J_norm, I[0], I[1], I[2],
                             n_solves > 0 ? double(solves_info[0].iters) : 0.0, double(robin_iters), double(ci.solve.iters)});
        if (calib_mode == 2) {
            const int32_t head[2] = {int32_t(step_index), int32_t(nw)};
            calib_jc.write(reinterpret_cast<const char*>(head), sizeof head);
            for (size_t f = 0; f < nws; ++f) {
                const int32_t ids[4] = {int32_t(walls[f].triangle), int32_t(walls[f].tile), int32_t(walls[f].cell), int32_t(walls[f].axis)};
                calib_jc.write(reinterpret_cast<const char*>(ids), sizeof ids);
                calib_jc.write(reinterpret_cast<const char*>(&J_c[f]), sizeof(double));
            }
            if (!calib_jc) throw std::runtime_error("AeroSimulator: robin_calibration_jc.bin: a write failed");
        }
    }
    row.shell_solves = solves;
    row.shell_outer_iters = shell_sum.outer_iters;
    row.shell_newton = shell_sum.inner_newton;
    row.shell_pcg_iters = shell_sum.pcg_iters_total;
    row.shell_ms = shell_sum.time_ms;
    // D7: the event intervals at the host clocks' boundaries (the air's begin_step with its walls, probe and warm start; its Robin
    // solves; its commit), read after the step's synchronisation; total_ms stays the step's host clock
    row.air_ms = events.ms(StageEvents::kBegin) + events.ms(StageEvents::kProbe) + events.ms(StageEvents::kWarm);
    row.robin_ms = events.robin_ms();
    row.commit_ms = events.ms(StageEvents::kCommit);
    row.total_ms = ms_since(t_step);
    row.pcg_fused_solves = shell_sum.pcg_fused_solves;
    row.pcg_unfused_solves = shell_sum.pcg_unfused_solves;
    row.factor_age = stepper->factor_age();   // S7 phase 2 Task 7 (P2-RA17): the committed attempt's
    append_factor_crosscheck(row.step);       // S7 phase 2 Task 7 (P2-RA14, test-only): the step's crosscheck rows, when any
    row.growth_calls = cs::growth_tally().calls - growth_calls_seen;   // S7 P1: the shell's and the driver's noted growths
    growth_calls_seen = cs::growth_tally().calls;
    if (step_end_hook) step_end_hook(row);
    ledger.append(row);

    // D4: the next step's speed; last_step()'s arrays stay in this step's set until a later step of the same parity
    v_max_next = sums.v_max_next;
    v_max_next_valid = true;
    detail_pending = true;
    detail_set = step_index & 1;
    detail_nw = nw;
    detail_n_interface = sums.n_interface;
    detail_walls = std::move(walls);

    h_prev = h;
    dx_band_prev = info.dx_band;
    held_prev = held;
    ++step_index;
    return res;
}

// last_step() of the device algebra: the committed step's kept arrays downloaded (one synchronisation, at the first call)
void AeroSimulator::Impl::materialize_detail() {
    if (!detail_pending) return;
    detail_pending = false;
    const DeviceStepArrays& S = adm.kept[detail_set];
    const size_t n = size_t(detail_nw);
    detail.walls = detail_walls;
    const std::vector<double3> normals = download_vector(S.normals.data(), n);
    detail.normals.resize(3 * n);
    for (size_t f = 0; f < n; ++f) detail.normals[3 * f] = normals[f].x, detail.normals[3 * f + 1] = normals[f].y, detail.normals[3 * f + 2] = normals[f].z;
    detail.m_f = download_vector(S.m_f.data(), n);
    detail.m_a = download_vector(S.m_a.data(), n);
    detail.has_m_a = download_vector(S.has_m_a.data(), n);
    detail.beta = download_vector(S.beta.data(), n);
    detail.J0 = download_vector(S.J0.data(), n);
    detail.J_felt = download_vector(S.J_felt.data(), n);
    detail.w_c = download_vector(S.w_c.data(), n);
    detail.J_c = download_vector(S.J_c.data(), n);
    detail.n_interface = detail_n_interface;
}

// last_attempts() of the device algebra: each attempt's J^0 downloaded at the first call
void AeroSimulator::Impl::materialize_attempts() {
    if (!attempts_pending) return;
    attempts_pending = false;
    for (size_t k = 0; k < attempts.size() && k < attempt_nw.size(); ++k)
        attempts[k].J0 = download_vector(adm.attempt_J0[k].data(), size_t(attempt_nw[k]));
}

AeroSimulator::AeroSimulator(const cs::SceneDesc& desc, std::unique_ptr<AirModel> air)
    : AeroSimulator(desc, std::move(air), cs::resolve_acceleration(desc, cs::Profile::Legacy)) {}
AeroSimulator::AeroSimulator(const cs::SceneDesc& desc, std::unique_ptr<AirModel> air, const cs::AccelerationSettings& acceleration)
    : impl_(new Impl(desc, std::move(air), acceleration)) {}
AeroSimulator::~AeroSimulator() = default;
StepResult AeroSimulator::step(std::optional<double> t_stop) { return impl_->step(t_stop); }
const Ledger& AeroSimulator::ledger() const { return impl_->ledger; }
void AeroSimulator::set_step_end_hook(std::function<void(LedgerRow&)> hook) { impl_->step_end_hook = std::move(hook); }
void AeroSimulator::write_ledger(const std::string& csv_path) {
    impl_->ledger.open(csv_path);
    // S7 phase 2 Task 1: the sweep crosscheck's rows beside the ledger (opened here when the crosscheck is on, else at its first row)
    impl_->ledger_dir = std::filesystem::path(csv_path).parent_path().string();
    if (impl_->ledger_dir.empty()) impl_->ledger_dir = ".";
    if (impl_->xcheck_from >= 0.0) impl_->open_crosscheck_csv();
}
void AeroSimulator::set_sweep_crosscheck(double t_from) { impl_->xcheck_from = t_from; }
const SweepCrosscheckSummary& AeroSimulator::sweep_crosscheck_summary() const { return impl_->xsum; }

const std::vector<std::string>& factor_crosscheck_columns() {   // S7 phase 2 Task 7 (P2-RA14)
    static const std::vector<std::string> c = {"step", "solve", "newton", "on_factor", "factor_age", "stale", "iters_run", "iters_bj",
                                               "conv_run", "conv_bj", "ms_run", "ms_bj", "rd_ratio_run", "rd_ratio_bj"};
    return c;
}

const std::vector<std::string>& sweep_crosscheck_columns() {
    static const std::vector<std::string> c = {"step",       "t",          "h",        "sweep",       "d_warm_cold", "d_cold_inner",
                                               "d_cold_pcg", "d_cold_path", "tol_state", "e_warm",      "e_cold",      "de",
                                               "tol_energy", "newton_warm", "newton_cold", "pcg_warm",  "pcg_cold"};
    return c;
}

std::string sweep_crosscheck_text(const SweepCrosscheckSummary& s) {
    if (s.solves == 0) return "";
    char buf[512];
    std::snprintf(buf, sizeof buf,
                  "sweep crosscheck summary: %lld later solves compared, %lld over the state tolerance, %lld over the energy tolerance; "
                  "the largest d / tol %.4g (step %lld, sweep %d), the largest dE / tol_E %.4g",
                  s.solves, s.over_state, s.over_energy, s.worst_ratio, s.worst_step, s.worst_sweep, s.worst_energy_ratio);
    return buf;
}
cs::Stepper& AeroSimulator::stepper() { return *impl_->stepper; }
AirModel& AeroSimulator::air() { return *impl_->air; }
const cs::StepStats& AeroSimulator::shell_stats() const { return impl_->shell_sum; }
void AeroSimulator::set_record_sweeps(bool on) { impl_->record_sweeps = on; }
const std::vector<SweepRecord>& AeroSimulator::last_sweeps() const { return impl_->sweeps; }
const std::vector<SweepStat>& AeroSimulator::last_sweep_stats() const { return impl_->sweep_stats; }
const StepDetail& AeroSimulator::last_step() const {
    impl_->materialize_detail();
    return impl_->detail;
}
const std::vector<AttemptRecord>& AeroSimulator::last_attempts() const {
    impl_->materialize_attempts();
    return impl_->attempts;
}
void AeroSimulator::set_reference_algebra(bool on) {
    if (impl_->step_index > 0 || !impl_->ledger.empty())
        throw std::logic_error("AeroSimulator::set_reference_algebra: a step has been taken (the two algebras keep their own carry)");
    const cs::AccelerationSettings& acc = impl_->acc;
    if (on && (acc.relax != 1.0 || acc.anderson != 0))   // S7 7.4, P2-RC6
        throw std::logic_error("AeroSimulator::set_reference_algebra: the reference algebra is 83a5db6's (relax 1, anderson 0); this "
                               "simulator has relax " + g17(acc.relax) + ", anderson " + std::to_string(acc.anderson));
    if (on && acc.probe_stream)   // S7 phase 2 Task 5b, P-RB20: its probe is 83a5db6's, in place
        throw std::logic_error("AeroSimulator::set_reference_algebra: the reference algebra is 83a5db6's (its probe in place); this simulator "
                               "has acceleration.probe_stream true");
    if (on && (acc.robin_warm || acc.robin_tol_adaptive || acc.robin_tol != 1e-6))   // S7 phase 2 Task 3, P-RB20: its Robin solves are cold at 1e-6
        throw std::logic_error("AeroSimulator::set_reference_algebra: the reference algebra is 83a5db6's (its Robin solves cold at 1e-6); this "
                               "simulator has acceleration.robin_warm " + std::string(acc.robin_warm ? "true" : "false") + ", robin_tol " +
                               (acc.robin_tol_adaptive ? std::string("adaptive") : g17(acc.robin_tol)));
    impl_->reference = on;
}
const cs::AccelerationSettings& AeroSimulator::acceleration() const { return impl_->acc; }
const AeroSimulator::StepMonitors& AeroSimulator::monitors() const { return impl_->monitors; }
double AeroSimulator::fixed_step() const { return impl_->fixed_h; }
void AeroSimulator::ledger_flush() {
    impl_->ledger.flush();
    if (impl_->xcsv.is_open()) impl_->xcsv.flush();   // S7 phase 2 Task 1: the sweep crosscheck's rows with the ledger's
    if (impl_->fcsv.is_open()) impl_->fcsv.flush();   // S7 phase 2 Task 7: the factor crosscheck's rows with the ledger's
    if (impl_->calib_csv.is_open()) impl_->calib_csv.flush();   // S7 phase 2 Task 3: the calibration's rows with the ledger's
    if (impl_->calib_steps_csv.is_open()) impl_->calib_steps_csv.flush();
    if (impl_->calib_jc.is_open()) impl_->calib_jc.flush();
}

void AeroSimulator::set_robin_calibration(const std::string& dir, int mode) {
    if (mode < 0 || mode > 2) throw std::invalid_argument("AeroSimulator::set_robin_calibration: mode " + std::to_string(mode) + " (expected 0, 1 or 2)");
    Impl& m = *impl_;
    m.calib_mode = mode;
    if (mode == 0) return;
    const std::filesystem::path d(dir);
    m.calib_csv.open((d / "robin_calibration.csv").string(),
                     {"step", "k", "tol", "tol_ok", "iters", "ref_iters", "r_p_prev", "r_d_prev", "S_sigma", "dv", "dnu", "ratio"});
    m.calib_steps_csv.open((d / "robin_calibration_steps.csv").string(),
                           {"step", "sweeps", "capped", "J_norm", "I_x", "I_y", "I_z", "sweep0_iters", "robin_iters", "commit_iters"});
    if (mode == 2) {
        m.calib_jc.open(d / "robin_calibration_jc.bin", std::ios::binary | std::ios::trunc);
        if (!m.calib_jc) throw std::runtime_error("AeroSimulator::set_robin_calibration: cannot open " + (d / "robin_calibration_jc.bin").string());
    }
    // the reference nu (adm.nu_ref) is sized at each attempt with the walls (run_step_device)
}
const SheetRecord& AeroSimulator::last_sheet_record() const { return impl_->last_sheet; }

}  // namespace couple
