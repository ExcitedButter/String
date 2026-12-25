// Time stepper: math spec §6 (outer loop), §7 (subproblem), §8 (multipliers), §11 (penalty
// stiffness), §15 (termination). Host control flow plus the vertex-wise kernels; elasticity is
// in fem/, the linear system in linsys/, contact and friction in contact/.
#include "solver/stepper.h"
#include "core/typedef.cuh"
#include "core/device_arena.cuh"
#include "core/device_buffer.cuh"
#include "core/cuda_check.h"
#include "core/timer.h"
#include "core/log.h"
#include "gpu/scene_buffers.cuh"
#include "fem/fem.cuh"
#include "linsys/bsr.cuh"
#include "linsys/pcg.cuh"
#include "linsys/reduce.cuh"
#include "contact/contact_system.cuh"
#include "fem/bending.cuh"
#include "fem/wall_term.cuh"
#include "linsys/shell_factor.h"   // S7 phase 2 Task 6: FactorSources (debug_factor_sources); Task 7: ShellFactor, RefactorRule
#include "linsys/factor_device.h"  // S7 phase 2 Task 7: the device factor PcgOptions::factor points at
#include "solver/newton_device.cuh"
#include "air/air_nvtx.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace cs {

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }

// A CUDA event (timing enabled), created on construction and destroyed with its owner (S7 S1: the solves' and the commit's
// intervals are read from events at the step's end).
class GpuEvent {
public:
    GpuEvent() { CS_CUDA_CHECK(cudaEventCreate(&e_)); }
    GpuEvent(const GpuEvent&) = delete;
    GpuEvent& operator=(const GpuEvent&) = delete;
    GpuEvent(GpuEvent&& o) noexcept : e_(o.e_) { o.e_ = nullptr; }
    GpuEvent& operator=(GpuEvent&& o) noexcept {
        std::swap(e_, o.e_);
        return *this;
    }
    ~GpuEvent() {
        if (e_) (void)cudaEventDestroy(e_);
    }
    void record() const { CS_CUDA_CHECK(cudaEventRecord(e_, 0)); }   // on the legacy default stream: the shell's and the driver's
    void record_on(cudaStream_t s) const { CS_CUDA_CHECK(cudaEventRecord(e_, s)); }   // S7 phase 2 Task 7: the factor crosscheck's
    static float ms(const GpuEvent& a, const GpuEvent& b) {
        float t = 0.f;
        CS_CUDA_CHECK(cudaEventElapsedTime(&t, a.e_, b.e_));
        return t;
    }

private:
    cudaEvent_t e_ = nullptr;
};

// x_tilde (free), x_hat (free: x_prev; prescribed: target), x_anchor = x_prev (all). impulse (n_free,
// S3 §3.2) is null unless Stepper::set_impulse set one; a null impulse is the uncoupled prediction.
__global__ void k_predict(int n_vertices, int n_free, real h, real3 g,
                          const real3* __restrict__ x_prev, const real3* __restrict__ vel,
                          const real3* __restrict__ target, const int* __restrict__ held,
                          const real* __restrict__ mass, const real3* __restrict__ impulse,
                          real3* __restrict__ x_tilde, real3* __restrict__ x_hat, real3* __restrict__ x_anchor) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_vertices) return;
    const real3 xp = x_prev[i];
    x_anchor[i] = xp;
    // IS §5.x: a held free vertex is predicted onto its target like a prescribed one
    if (i < n_free && !(held != nullptr && held[i] != 0)) {
        x_tilde[i] = xp + h * vel[i] + (h * h) * g;
        // a free vertex in no triangle has m = 0 (mesh.cpp, shell_lumped_masses) and gets no impulse
        if (impulse && mass[i] > real(0)) x_tilde[i] += (h / mass[i]) * impulse[i];   // CM §6.2: the f_ext path
        x_hat[i] = xp;
    } else {
        x_tilde[i] = target[i];
        x_hat[i] = target[i];   // MS §12: every iterate satisfies the boundary condition exactly
    }
}

// CM §6.3's option (S3 §3.3, resolve_from_iterate): a later solve's x̂ starts at the previous
// solve's anchor on the rows k_predict started at x_prev (free, not held).
__global__ void k_start_at(int n_free, const int* __restrict__ held, const real3* __restrict__ x_start,
                           real3* __restrict__ x_hat) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_free) return;
    if (held != nullptr && held[i] != 0) return;
    x_hat[i] = x_start[i];
}

__global__ void k_inertia_gradient(int n_free, const real* __restrict__ mass, const real3* __restrict__ x_hat,
                                   const real3* __restrict__ x_tilde, real3* __restrict__ G) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_free) return;
    G[i] = mass[i] * (x_hat[i] - x_tilde[i]);
}

__global__ void k_inertia_energy(int n_free, const real* __restrict__ mass, const real3* __restrict__ x_hat,
                                 const real3* __restrict__ x_tilde, real* __restrict__ out) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_free) return;
    const real3 d = x_hat[i] - x_tilde[i];
    out[i] = real(0.5) * mass[i] * dot(d, d);
}

// x_hat = x0 + r p: the one expression of the device line search's trial and restore kernels too (newton_device.cuh), so that nvcc
// contracts it alike in every kernel (S7 S2)
__global__ void k_axpy_free(int n_free, real r, const real3* __restrict__ x0, const real3* __restrict__ p,
                            real3* __restrict__ x_hat) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_free) return;
    x_hat[i] = axpy_free_value(r, x0[i], p[i]);
}

__global__ void k_mask_held(int n, const int* __restrict__ held, real3* __restrict__ g) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    if (held[i] != 0) g[i] = make_real3(real(0), real(0), real(0));
}

// MS §6 line 6.6: x += α (x̂ - x) for every vertex (prescribed included, MS §12).
__global__ void k_blend(int n, real alpha, const real3* __restrict__ x_hat, real3* __restrict__ x_anchor) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    x_anchor[i] = x_anchor[i] + alpha * (x_hat[i] - x_anchor[i]);
}

__global__ void k_finish(int n, real inv_h, const real3* __restrict__ x_anchor, real3* __restrict__ x_prev,
                         real3* __restrict__ vel) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const real3 x = x_anchor[i];
    vel[i] = (x - x_prev[i]) * inv_h;
    x_prev[i] = x;
}

__global__ void k_negate(int n, real3* __restrict__ p) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    p[i] = -p[i];
}

__global__ void k_displacement(int n, const real3* __restrict__ a, const real3* __restrict__ b, real3* __restrict__ d) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    d[i] = b[i] - a[i];
}

// The debug sweep's minimum word decoded as ContactSystem::debug_min_distance decodes it: the bits of distance + 1 (non-negative,
// so their unsigned order is the order of the values), 1e30 when no candidate pair was seen.
double sweep_distance(unsigned long long bits) {
    double shifted;
    std::memcpy(&shifted, &bits, sizeof(shifted));
    return shifted >= 1e29 ? 1e30 : shifted - 1.0;
}
unsigned long long sweep_bits(double distance) {   // the inverse, clamped at 0 as the sweep's kernel clamps (fmax(0, d + 1))
    const double shifted = std::fmax(0.0, distance + 1.0);
    unsigned long long bits;
    std::memcpy(&bits, &shifted, sizeof(bits));
    return bits;
}
// Test-only (Stepper::debug_inject_violation): after the commit's sweep, on its stream, `count` violations added and the
// minimum lowered to `bits` (the words are ContactSystem's: written here through the pointers it hands out for the readback).
__global__ void k_inject_violation(unsigned long long* __restrict__ min_bits, int* __restrict__ violations, int count,
                                   unsigned long long bits) {
    if (bits < *min_bits) *min_bits = bits;
    *violations += count;
}

// A = BSR (mass + elasticity) + the matrix-free contact/friction terms (§6.5) + the
// Gauss-Newton bending of cloth (MS §3.7), which rides the same rank-one path, + the wall term of
// the coupled step (S3 §3.1), matrix-free the same way.
struct ContactAugmentedOperator final : LinearOperator {
    const BsrMatrix* A = nullptr;
    ContactSystem* contact = nullptr;   // may be null (elastic-only path)
    BendingSystem* bending = nullptr;   // may be null (no cloth with k_bend > 0)
    WallTerm* wall = nullptr;           // null unless the coupled runner enabled the wall term
    real h2 = real(0);
    ContactAugmentedOperator(const BsrMatrix& m, ContactSystem* c, BendingSystem* b, WallTerm* w, real h2_)
        : A(&m), contact(c), bending(b), wall(w), h2(h2_) {}
    void apply(const real3* x, real3* y, cudaStream_t stream, const int* skip) const override {
        bsr_spmv(*A, x, y, stream, skip);
        if (contact) contact->spmv_add(x, y, stream, skip);
        if (bending) bending->spmv_add(h2, x, y, stream, skip);
        if (wall) wall->spmv_add(x, y, stream, skip);
    }
    int rows() const override { return A->n_rows(); }
    bool fused_views(FusedViews& v) const override {
        v = FusedViews{};
        v.n_rows = A->n_rows();
        v.row_ptr = A->pattern->row_ptr.data();
        v.col_idx = A->pattern->col_idx.data();
        v.blocks = A->blocks.data();
        if (contact) { v.has_contact = true; v.contact = contact->spmv_view(); }
        if (bending) { v.has_bending = true; v.bending = bending->spmv_view(h2); }
        if (wall) { v.has_wall = true; v.wall = wall->spmv_view(); }   // k_pcg_fused<true>
        return true;
    }
};

}  // namespace

// ---------------------------------------------------------------------------------------
// Impl
// ---------------------------------------------------------------------------------------
struct Stepper::Impl {
    Scene scene;
    SceneBuffers sb;
    BsrPattern pattern;
    BsrMatrix A;
    ElementCache cache;
    Pcg pcg;
    // S7 S9, P1 (the plan's P-R20): the temporaries of the thrust scans of the incidence builds and the wall term, a per-solver
    // bump allocator reset at each step's first solve; the contact system and the wall term hold a pointer to it
    DeviceArena arena_;
    // contact.inversion_free: "on" guards every body, "auto" NH bodies only, "off" nothing.
    // Mirrors Scene::body_needs_inversion_guard, which is a pure function of this mode.
    bool guard_all_bodies = false;
    std::unique_ptr<ContactSystem> contact;
    // Sphere colliders (MS §12.3): radius at the step's target, and the ANCHOR radius, which
    // is blended toward the target with every accepted alpha exactly as k_blend moves the
    // vertices, so each CCD interpolates from where the wall actually is.
    std::vector<real> sphere_rt, sphere_ra;
    std::unique_ptr<BendingSystem> bending;   // cloth bending (MS §3.7), null when there is none
    std::unique_ptr<WallTerm> wall;           // the coupled step's wall term (S3 §3.1), null unless enabled
    DeviceArray<real> extra_diag;             // contact + bending + wall diagonal blocks for the preconditioner

    DeviceArray<real3> G, p, dx;
    DeviceArray<real> scratch_r;
    DeviceArray<double> scratch_d;
    static constexpr int kBatchMaxRows = 100000;   // batched line-search trials below this many free vertices

    Eigen::Matrix3Xd target_host;
    std::vector<real3> target_r;
    std::vector<int> held_host;       // IS §5.x held free vertices of the current step
    // S7 S7: (t + h, h) on the time-based path, (frame, h) on the frame-indexed one, for which target_host / the device targets /
    // held_host / held_ptr hold the step's inputs; cleared by commit(), set_step() and set_time_based()
    std::optional<std::pair<double, real>> targets_key_;
    const int* held_ptr = nullptr;
    const real3* impulse_ptr = nullptr;   // S3 §3.2: sb.impulse while an impulse is set, null otherwise

    int frame = 0;
    double sim_time = 0.0;       // t: the time of x^n (s), advanced by commit()
    real h = 0, h2 = 0;          // simulation.dt until set_step (S3 §3.4)
    // S3 §3.4 (P1): solve() and step() evaluate targets, the held mask and the sphere radii at t + h;
    // the scene's own mode (Scene::time_based()) until set_time_based
    bool time_based = false;
    bool frame_inputs = false;   // moving or held regions or sphere radius keyframes: what the frame path indexes by frame
    real mu = 0;                 // AL penalty stiffness of the current step
    real d_hat = 0;              // current offset (the stall rule shrinks it)
    int stall_counter = 0;
    int stall_adaptations = 0;
    StepStats stats;

    // re-solvable step (S3 §3.3, P2)
    bool step_open = false;               // from the first solve() of a step to commit() / discard()
    bool step_saved = false;              // the first solve() of the open step saved its start state
    bool solved = false;                  // a solve ran to its end and is not committed yet
    bool resolve_warm = true;             // later solves keep the contact set the previous solve left
    bool resolve_from_iterate = false;    // later solves start x̂ at the previous solve's anchor
    real saved_d_hat = 0, saved_mu = 0;   // with ContactSystem::save_set: the step-start state
    int saved_stall_adaptations = 0;
    std::vector<real> saved_sphere_ra;
    DeviceArray<real3> x_start;           // resolve_from_iterate: the previous solve's anchor
    // test-only (S7 phase 2 Task 1, the sweep crosscheck): debug_save_solve_state's copy of the completed solve's state, and the
    // variant of the next solve (debug_cold_variant) and the one the running solve took (active_variant_)
    DeviceArray<real3> dbg_anchor_;
    DeviceArray<double> dbg_final_parts_;
    bool dbg_saved_ = false;
    bool dbg_final_from_cache_ = false;
    double dbg_final_pos_cache_ = 0.0;
    double dbg_last_rms_v_ = 0.0;
    int dbg_n_solve_events_ = 0;
    StepStats dbg_stats_;
    Stepper::ColdVariant dbg_variant_ = Stepper::ColdVariant::None;
    Stepper::ColdVariant active_variant_ = Stepper::ColdVariant::None;
    bool plain_variant() const {
        return active_variant_ == Stepper::ColdVariant::PlainZero || active_variant_ == Stepper::ColdVariant::PerturbedPcg;
    }

    explicit Impl(const Scene& s) : scene(s) {
        h = real(scene.desc.simulation.dt);
        h2 = h * h;
        time_based = scene.time_based();
        for (const PrescribedRegion& r : scene.prescribed)
            if (r.motion.type != MotionDesc::Type::None || r.release_frame >= 0 || r.release_time >= 0) frame_inputs = true;
        for (const SphereDesc& q : scene.spheres)
            if (!q.radius_keyframes.empty()) frame_inputs = true;
        d_hat = real(scene.desc.contact.d_hat);
        sb.upload(scene);
        pattern = BsrPattern::build(scene);
        A.init(pattern);
        e_parts.resize(size_t(kParts) * kSlots);
        e_parts.zero();
        h_parts.assign(size_t(kParts) * kSlots, 0.0);
        final_parts_.resize(size_t(kParts));
        final_parts_.zero();
        d_newton_.resize(1);   // S7 S2: the device decisions' record and scalars, made once
        d_newton_.zero();
        d_t_inv_.resize(1);
        d_sum_.resize(1);
        d_outer_rms_.resize(1);   // S7 phase 2 Task 11
        cache.resize(scene.n_tets);
        pcg.resize(scene.n_free);
        guard_all_bodies = (scene.desc.contact.inversion_free == "on");
        G.resize(scene.n_free);
        p.resize(scene.n_free);
        dx.resize(scene.n_vertices);
        scratch_r.resize(std::max({scene.n_free, scene.n_tets, 1}) + 1);
        // Prescribed vertices that no region drives simply hold their initial position, so the
        // target buffer starts as x0 and evaluate_targets only overwrites the driven columns.
        target_host = scene.x0;
        target_r.resize(scene.n_vertices);
        const bool want_contact = scene.desc.contact.enable &&
                                  (!scene.surf_tris.empty() || !scene.surf_edges.empty() || !scene.planes.empty() ||
                                   !scene.spheres.empty());
        if (want_contact) {
            contact.reset(new ContactSystem(sb, scene, scene.desc.contact));
            contact->set_arena(&arena_);   // S7 S9: the incidence scans' temporaries
        }
        {
            std::unique_ptr<BendingSystem> b(new BendingSystem(scene));
            if (!b->empty()) bending = std::move(b);
        }
        extra_diag.resize(9 * size_t(std::max(scene.n_free, 1)));
        log().info("Stepper: {} vertices ({} free), {} tets, {} BSR blocks, contact {}", scene.n_vertices,
                   scene.n_free, scene.n_tets, pattern.n_blocks, want_contact ? "on" : "off");
        // S7 phase 2 Task 7 (P2-RA14): CS_FACTOR_CROSSCHECK=1, read once
        static const bool xc_env = [] {
            const char* e = std::getenv("CS_FACTOR_CROSSCHECK");
            return e != nullptr && std::strcmp(e, "1") == 0;
        }();
        xc_on_ = xc_env;
        if (xc_on_) {
            static bool said = false;
            if (!said) {
                said = true;
                log().warn("factor crosscheck (CS_FACTOR_CROSSCHECK=1): every Newton step on the host path, its system solved by the run's "
                           "preconditioner and by the classic fused block-Jacobi kernel (test-only: the run's times are not a measurement)");
            }
        }
    }

    // ---- energies (MS §5.5: the line-search model with the slack frozen) ----------------
    // The model energy splits into a part that depends on the positions alone (inertia,
    // elasticity, bending) and the contact part (contact and friction), which also depends on
    // the anchor, the slack and the multipliers. The positional part of the last evaluated
    // line-search trial is the positional part at the current x_hat until the step ends, so it
    // is kept and reused as the next Newton step's start energy (IS §12.3 item 12): one fewer
    // elastic-energy pass, which for the corotated model is an SVD per tet, per Newton step.
    // Exact: the same kernels at the same positions give the same bits.
    double e_pos_cache = 0.0;
    bool e_pos_valid = false;

    // Energy parts on the device (IS §12.3 item 10): six doubles per slot -- inertia, elastic
    // (unscaled), bending (unscaled), contact pairs, friction, and the wall term (S3 §3.1; in the
    // solver's units, never scaled) -- written by the components' device-output reductions and
    // read back with one copy per evaluation (the M1 path did one synchronising readback per
    // component). The host combines them in the order and with the scaling the M1 code used, so
    // every energy is bitwise the same as before.
    static constexpr int kParts = 6;
    static constexpr int kSlots = 3;
    DeviceArray<double> e_parts;
    std::vector<double> h_parts;

    // ---- the step's end (S7 S1): the final energy launched at each solve's end and read once, with the wall term's deferred
    // check, by commit(); the solves' and the commit's times from events read in the same readback ----
    struct StepEnd {             // the step-end readback (pinned): the last solve's energy parts, the wall term's bad count
        double parts[kParts];
        unsigned long long dcd_min_bits;   // S7 S6: the debug sweep's minimum, d2bits(distance + 1) (1e30's bits: no candidate)
        int wall_bad;
        int dcd_violations;                // ... and its violation count
        int dcd_pending;                   // host flag: the commit launched the sweep, its two words ride this readback
    };
    // The pinned host copy of StepEnd (cudaMallocHost once)
    struct PinnedStepEnd {
        StepEnd* p = nullptr;
        PinnedStepEnd() { CS_CUDA_CHECK(cudaMallocHost(reinterpret_cast<void**>(&p), sizeof(StepEnd))); }
        PinnedStepEnd(const PinnedStepEnd&) = delete;
        PinnedStepEnd& operator=(const PinnedStepEnd&) = delete;
        ~PinnedStepEnd() {
            if (p) (void)cudaFreeHost(p);
        }
    };
    DeviceArray<double> final_parts_;   // kParts: the last solve's energy parts, the slot layout of e_parts
    PinnedStepEnd h_end_;
    bool final_from_cache_ = false;     // the last solve's positional energy was the line search's cached one
    double final_pos_cache_ = 0.0;
    // a start and an end event per solve of the open step, created on first use and kept: no event is created after a run's
    // first steps; n_solve_events_ counts the pairs of the open step whose end is recorded
    std::vector<std::array<GpuEvent, 2>> solve_events_;
    int n_solve_events_ = 0;
    GpuEvent ev_commit_start_, ev_commit_end_;
    double step_ms_ = 0.0;              // the committed step's shell time (every solve and the commit), GPU-event ms
    double gpu_mem_mb_ = 0.0;           // cudaMemGetInfo, once a step (a step's first solve)
    // S7 S6, R8: the stepper's commits so far (a violation line names the committed step's 0-based index, steps_committed_ - 1)
    // and the step of the last such line (-1: none)
    long long steps_committed_ = 0;
    long long last_violation_step_ = -1;
    // test-only (debug_inject_violation): the next commit's sweep words raised after the sweep
    bool inject_pending_ = false;
    int inject_count_ = 0;
    unsigned long long inject_bits_ = 0;

    // ---- S7 S2 (acceleration.newton_on_device, s7's default): the Newton step's decisions on the device, one packed readback a
    // Newton step, its launches a graph per generation on the PCG's blocking stream (newton_device.cuh) ----
    template <class T>
    struct PinnedOne {   // one T in pinned host memory (cudaMallocHost once)
        T* p = nullptr;
        PinnedOne() { CS_CUDA_CHECK(cudaMallocHost(reinterpret_cast<void**>(&p), sizeof(T))); }
        PinnedOne(const PinnedOne&) = delete;
        PinnedOne& operator=(const PinnedOne&) = delete;
        ~PinnedOne() {
            if (p) (void)cudaFreeHost(p);
        }
    };
    bool newton_on_device_ = false;
    bool cg_pipelined_ = false;   // S7 S3 (acceleration.cg): the pipelined fused CG kernel on both paths (by the key), the classic (default)
    bool debug_grow_armed_ = false;                         // Task 14's review M-1: debug_grow_between_replays
    int debug_grows_ = 0, debug_grow_recaptures_ = 0;
    NewtonSequence seq_;
    DeviceArray<NewtonRecord> d_newton_;   // the Newton step's record (one)
    PinnedOne<NewtonRecord> h_newton_;     // ... and its pinned copy
    DeviceArray<real> d_t_inv_;            // the inversion guard's bound (one), fem_inversion_toi_to's
    DeviceArray<double> d_sum_;            // the velocity test's sum of squares (one), reduce_sum_sq_to's
    DeviceArray<double> d_outer_rms_;      // S7 phase 2 Task 11: the outer loop's moving test's sum of squares (one), ridden on the CCD's status
    NewtonCounts sized_;                   // the counts the buffers were grown for by a direct run (P4: zero until the first)
    std::uint64_t outer_serial_ = 0;       // ++ at every solve_subproblem: a graph per outer iteration (S2)
    bool device_decided_ = false;          // the last newton_step decided on the device (solve_subproblem reads device_stop_)
    bool device_stop_ = false;
    double last_rms_v_ = std::numeric_limits<double>::quiet_NaN();   // the last velocity test's RMS (both paths)
    bool poison_ = false;                  // test-only (debug_poison_energy): every positional energy's part 0 a quiet NaN

    // ---- S7 phase 2 Task 7 (spec 7.2): the factor preconditioner's path, the refactor rule, the superseded selectors ----
    bool selectors_superseded_ = false;    // s7: linear_solver's graph, fused, check_interval, fused_max_rows superseded (P2-RA15)
    std::unique_ptr<ShellFactor> factor_;  // the factor (null: block-Jacobi for the run)
    std::unique_ptr<ShellFactor> factor0_; // the sweep-0 factor without K_wall (P2-RA24's option, adopted by Task 8: hard-wired)
    RefactorRule rule_;
    bool factor_path_ = false;             // the factor built and under the cap
    bool sweep0_ = false;                  // a wall term, CS_FACTOR_SWEEP0 not 0, the sweep-0 factor under the cap
    bool solve_started_ = false;           // a solve has run: set_shell_preconditioner refuses
    RefactorRule::Plan factor_plan_{};     // the running solve's
    const ShellFactor* active_ = nullptr;  // the factor the running solve's Newton steps use (null: block-Jacobi)
    bool expected_factor_ = false;         // the plan meant the running solve for a factor (P2-RA16: none in use counts unfused)
    bool sample_pending_ = false;          // the running solve's first Newton step samples the factor
    bool sample0_pending_ = false;         // ... the sweep-0 factor
    bool sweep0_owed_ = false;             // a request made since the sweep-0 factor's last sample
    RefactorRule::Reason prev_reason_ = RefactorRule::None;   // the previous solve's pending request (a new one owes the sweep-0 factor)
    bool attempt_used_factor_ = false;     // a Newton step of the open attempt ran on a factor (factor_age, P2-RA17)
    int factor_age_ = -1;                  // the committed attempt's
    bool factor_frozen_ = false, force_bj_ = false;   // test-only switches
    int factor_trsv_ = -1;                 // S7 phase 2 Task 9 (test-only, debug_factor_trsv): ShellFactor::Config::trsv
    std::vector<int> sampled_held_;        // the newest sample's held mask (in flight or in use): rule (1)'s held change
    bool sampled_any_ = false;
    int solve_in_step_ = 0, newton_in_solve_ = 0;
    // the factor crosscheck (CS_FACTOR_CROSSCHECK, P2-RA14)
    bool xc_on_ = false;
    std::vector<Stepper::FactorCrosscheckRow> xc_rows_;
    long long xc_count_ = 0, xc_on_factor_ = 0, xc_it_run_ = 0, xc_it_bj_ = 0;
    double xc_ms_run_ = 0.0, xc_ms_bj_ = 0.0;
    DeviceArray<real3> xc_x_, xc_ax_;
    std::vector<GpuEvent> xc_ev_;   // four, created at the first crosschecked Newton step (no event of a run without the crosscheck)

    void begin_solve_event() {   // the start of a solve; its end event is end_solve_event()'s
        if (size_t(n_solve_events_) >= solve_events_.size()) solve_events_.emplace_back();
        solve_events_[size_t(n_solve_events_)][0].record();
    }
    void end_solve_event() {
        solve_events_[size_t(n_solve_events_)][1].record();
        ++n_solve_events_;
    }

    // launch_positional with the output base given: the six-part slot at `base` (device), written by device-output reductions.
    // S7 P3: every launch on `stream` (the PCG's under the device decisions; 0, the legacy default stream, on the host path)
    void launch_positional_to(const real3* x, double* base, cudaStream_t stream = 0) {
        const int n = sb.n_free;
        if (n) {
            k_inertia_energy<<<grid_for(n), kBlock, 0, stream>>>(n, sb.mass.data(), x, sb.x_tilde.data(), scratch_r.data());
            CS_CUDA_KERNEL_CHECK();
        }
        reduce_sum_to(scratch_r.data(), n, scratch_d, base + 0, stream);
        fem_elastic_energy_to(sb, x, scratch_r, base + 1, stream);
        if (bending) bending->energy_to(x, base + 2, stream);
        if (wall) wall->energy_to(x, sb.x_prev.data(), base + 5, stream);
    }
    void launch_positional(const real3* x, int slot, cudaStream_t stream = 0) {
        double* base = e_parts.data() + kParts * slot;
        launch_positional_to(x, base, stream);
        if (poison_) {   // test-only (debug_poison_energy, section 11.2 mode 2): the inertia part a quiet NaN, on both paths
            k_poison<<<1, 1, 0, stream>>>(base);
            CS_CUDA_KERNEL_CHECK();
        }
    }
    void launch_contact(const real3* x, int slot, cudaStream_t stream = 0) {
        double* base = e_parts.data() + kParts * slot;
        if (contact) contact->energy_to(x, sb.x_anchor.data(), base + 3, base + 4, stream);
    }
    void read_parts(int slots) {
        CS_CUDA_CHECK(cudaMemcpy(h_parts.data(), e_parts.data(), sizeof(double) * kParts * slots, cudaMemcpyDeviceToHost));
    }
    // The combinations of a six-part slot read to the host (h points at the slot's first part): the same statements in the
    // same order whether the slot came from h_parts (a line-search evaluation) or from the step-end readback, so every energy
    // is bit for bit the one the M1 code produced
    double combine_positional_parts(const double* h) const {
        double e = h[0];
        e += double(h2) * h[1];
        if (bending) e += double(h2) * h[2];
        if (wall) e += h[5];   // kg m^2 already (CM §6.1): no h2
        return e;
    }
    double combine_contact_parts(const double* h) const {
        double e = 0.0;
        if (contact) { e += h[3]; e += h[4]; }
        return e;
    }
    double combine_positional(int slot) const { return combine_positional_parts(h_parts.data() + kParts * slot); }
    double combine_contact(int slot) const { return combine_contact_parts(h_parts.data() + kParts * slot); }
    // Both parts at x, no cache (the public incremental potential).
    double model_energy(const real3* x) {
        launch_positional(x, 0);
        launch_contact(x, 0);
        read_parts(1);
        return combine_positional(0) + combine_contact(0);
    }
    // The model energy at the current x_hat, the positional part from the cache when the line
    // search left it valid; refreshes the cache otherwise.
    double model_energy_at_x_hat() {
        if (!e_pos_valid) launch_positional(sb.x_hat.data(), 0);
        launch_contact(sb.x_hat.data(), 0);
        read_parts(1);
        if (!e_pos_valid) {
            e_pos_cache = combine_positional(0);
            e_pos_valid = true;
        }
        return e_pos_cache + combine_contact(0);
    }

    void gradient(const real3* x_hat, cudaStream_t stream = 0) {
        const int n = sb.n_free;
        if (!n) return;
        k_inertia_gradient<<<grid_for(n), kBlock, 0, stream>>>(n, sb.mass.data(), x_hat, sb.x_tilde.data(), G.data());
        CS_CUDA_KERNEL_CHECK();
        fem_add_gradient(sb, cache, h2, G.data(), stream);
        if (bending) bending->add_gradient(h2, G.data(), stream);
        if (contact) contact->add_gradient(x_hat, sb.x_anchor.data(), G.data(), stream);
        if (wall) wall->add_gradient(x_hat, sb.x_prev.data(), G.data(), stream);
    }

    void assemble_matrix(cudaStream_t stream = 0) {
        A.zero(stream);
        bsr_add_scaled_identity(A, sb.mass.data(), stream);
        fem_assemble_bsr(sb, cache, h2, A, stream);
        // Contact, bending and wall blocks stay matrix-free; only their diagonals enter the
        // preconditioner (§6.5, MS §3.7, S3 §3.1).
        const real* extra = contact ? contact->diagonal_blocks() : nullptr;
        if (bending || wall) {
            const size_t bytes = 9 * size_t(sb.n_free) * sizeof(real);
            // S7 P3: the same bytes on the given stream (a captured graph's memcpy and memset nodes under the device decisions)
            if (extra) CS_CUDA_CHECK(cudaMemcpyAsync(extra_diag.data(), extra, bytes, cudaMemcpyDeviceToDevice, stream));
            else CS_CUDA_CHECK(cudaMemsetAsync(extra_diag.data(), 0, bytes, stream));
            if (bending) bending->add_diagonal_blocks(h2, extra_diag.data(), stream);
            if (wall) wall->add_diagonal_blocks(extra_diag.data(), stream);
            extra = extra_diag.data();
        }
        bsr_build_block_jacobi(A, extra, stream);
    }

    // ---- the Newton step's settings, shared by the host path and the device decisions ----
    PcgOptions pcg_options() const {
        PcgOptions opt;
        opt.rel_tol = real(scene.desc.linear_solver.rel_tol);
        opt.max_iters = scene.desc.linear_solver.max_iters;
        opt.check_interval = scene.desc.linear_solver.check_interval;
        opt.use_graph = scene.desc.linear_solver.graph;
        opt.use_fused = scene.desc.linear_solver.fused;
        opt.held = held_ptr;
        opt.fused_max_rows = scene.desc.linear_solver.fused_max_rows;
        opt.pipelined = cg_pipelined_;   // S7 S3: the fused kernel acceleration.cg chooses (launch_fused: both paths take it)
        if (selectors_superseded_) {     // S7 phase 2 Task 7 (P2-RA15): s7 supersedes the scene's linear_solver selectors
            opt.use_graph = true;
            opt.use_fused = true;
            opt.check_interval = 8;
            opt.fused_max_rows = 65536;
        }
        opt.factor = active_ ? &active_->device() : nullptr;   // S7 phase 2 Task 7: the running solve's factor (null: block-Jacobi)
        // The spectrum estimate is a diagnostic for debugging conditioning; it rides on the
        // debug log level so that production runs pay nothing for it.
        opt.estimate_spectrum = log().should_log(spdlog::level::debug);
        if (plain_variant()) {   // test-only (S7 phase 2 Task 1, P2-RA2): the plain loop, from zero or from the perturbed start
            opt.use_graph = false;
            opt.use_fused = false;
            opt.debug_x0_rel = active_variant_ == Stepper::ColdVariant::PerturbedPcg ? 1e-3 : 0.0;   // P2-RA3
            opt.factor = nullptr;   // the plain loop is block-Jacobi's
        }
        return opt;
    }
    // IS §12.3 item 10: on a small system the three trials r, r/2, r/4 are evaluated back to back and read with one copy
    bool batched_line_search() const {
        return scene.desc.newton.line_search.batched && sb.n_free <= kBatchMaxRows && scene.desc.newton.line_search.max_halvings >= 2;
    }
    NewtonConstants newton_constants() const {
        NewtonConstants c{};
        c.h2 = double(h2);
        c.tol = scene.desc.newton.line_search.energy_tolerance;
        c.vtol = scene.desc.newton.increment_velocity_tol;
        c.h = double(h);
        c.n_free = sb.n_free;
        c.bending = bending ? 1 : 0;
        c.wall = wall ? 1 : 0;
        c.contact = contact ? 1 : 0;
        c.max_halvings = scene.desc.newton.line_search.max_halvings;
        return c;
    }
    // the counts that size the Newton step's launches and buffers, from the views prepare_async took (pcg_fused.cu's grid rule)
    NewtonCounts newton_counts() const {
        const FusedViews& v = pcg.async_views();
        NewtonCounts k;
        k.rows = v.n_rows;
        k.pairs = v.has_contact ? v.contact.n_pairs : 0;
        k.friction = v.has_contact ? v.contact.n_fr : 0;
        k.hinges = v.has_bending ? v.bending.n : 0;
        k.wall = v.has_wall ? v.wall.n : 0;
        k.blocks = pcg.async_blocks();
        return k;
    }
    // P4's generation of the Newton step's graph: the outer iteration's serial (S2's "a graph per outer iteration", which also
    // covers every value a recorder passes by value that changes only between outer iterations: mu, the contact arrays' pointers
    // after the union's swaps, the walls), the counts (the CCD and the union change them every outer iteration), the held mask's
    // pointer, the batched choice, the bits of h, and the allocation epoch (a DeviceArray growth anywhere moves a pointer a graph
    // holds)
    std::uint64_t newton_generation(const NewtonCounts& k, bool batched) const {
        std::uint64_t g = 0xcbf29ce484222325ull;   // FNV-1a over 64-bit words
        const auto mix = [&g](std::uint64_t v) { g = (g ^ v) * 0x100000001b3ull; };
        mix(outer_serial_);
        for (long long v : {k.rows, k.pairs, k.friction, k.hinges, k.wall, k.blocks}) mix(std::uint64_t(v));
        mix(std::uint64_t(reinterpret_cast<std::uintptr_t>(held_ptr)));
        mix(batched ? 1u : 0u);
        mix(cg_pipelined_ ? 1u : 0u);   // S7 S3: the fused kernel the PCG recorder's cooperative node launches
        std::uint64_t hb = 0;
        std::memcpy(&hb, &h, sizeof(h));
        mix(hb);
        mix(detail::g_device_alloc_epoch.load(std::memory_order_relaxed));
        // S7 phase 2 Task 7: the factor in use (none, the factor, the sweep-0 factor) and its serial (a swap moves the values the
        // SpSV descriptors hold: the graph is re-captured, whatever kSpsvUpdateKeepsGraph says)
        mix(active_ == nullptr ? 0u : active_ == factor0_.get() ? 2u : 1u);
        mix(active_ ? std::uint64_t(active_->serial()) : 0u);
        return g;
    }

    // ---- one Newton step (MS §7); returns the accepted line-search factor -----------------
    // S7 S2: the device decisions under acceleration.newton_on_device (s7), the host's (83a5db6's) otherwise; either way the
    // same states, energies and decisions bit for bit (test_stepper_device_newton)
    real newton_step(int& pcg_iters, int& halvings) {
        AIR_NVTX_RANGE("newton");   // S7 section 4.4: both paths, the device path's run and readbacks included
        device_decided_ = false;
        // the plain-loop variants of the sweep crosscheck (test-only, S7 phase 2 Task 1) take the host decisions
        if (newton_on_device_ && !plain_variant() && !xc_on_) return newton_step_device(pcg_iters, halvings);
        return newton_step_host(pcg_iters, halvings);   // S7 phase 2 Task 7: the factor crosscheck's Newton steps too (P2-RA14)
    }

    // 83a5db6's Newton step: the host's decisions, one readback per evaluation, every launch on the legacy default stream
    real newton_step_host(int& pcg_iters, int& halvings) {
        const int n = sb.n_free;
        if (contact) {
            // MS §5.5: freeze the slack (and the friction Hessian) for this Newton step,
            // including its line search.
            ScopedTimer t("contact");
            contact->update_slack(sb.x_hat.data(), sb.x_anchor.data());
            contact->update_hessian(sb.x_hat.data());
        }
        {
            ScopedTimer t("elem_cache");
            fem_element_cache(sb, sb.x_hat.data(), cache, /*need_hessian=*/true);
            if (bending) bending->cache(sb.x_hat.data());
        }
        {
            ScopedTimer t("gradient");
            gradient(sb.x_hat.data());
            if (held_ptr != nullptr) {   // IS §5.x: held rows carry no residual
                k_mask_held<<<grid_for(n), kBlock>>>(n, held_ptr, G.data());
                CS_CUDA_KERNEL_CHECK();
            }
        }
        {
            ScopedTimer t("assemble");
            assemble_matrix();
        }
        if (sample_pending_ || sample0_pending_) take_samples(0);   // S7 phase 2 Task 7 (P2-RA7): on the legacy stream, after the matrix
        const PcgOptions opt = pcg_options();
        PcgStats ps;
        {
            AIR_NVTX_RANGE("pcg");   // S7 section 4.4
            ScopedTimer t("pcg");
            ContactAugmentedOperator op(A, contact.get(), bending.get(), wall.get(), h2);
            if (xc_on_) ps = crosschecked_solve(op, opt);   // S7 phase 2 Task 7 (P2-RA14, test-only)
            else ps = pcg.solve(op, A.diag_inv.data(), G.data(), p.data(), opt);
        }
        pcg_iters += ps.iterations;
        // S7 S3 (F3): on its intended path when it ran the fused kernel acceleration.cg asked for (the kernel's own word); off it
        // when it was meant for the fused kernel and did not run that one. S7 phase 2 Task 7 (P2-RA16): a factor-path solve counted
        // apart; a Newton step meant for a factor that has none (a swap point with a failed job) off its intended path
        if (ps.factor) ++stats.pcg_factor_solves;
        else if (expected_factor_) ++stats.pcg_unfused_solves;
        else if (ps.fused && ps.pipelined == opt.pipelined) ++stats.pcg_fused_solves;
        else if (opt.use_fused && n > 0 && n <= opt.fused_max_rows) ++stats.pcg_unfused_solves;   // meant for the fused kernel
        log().debug("  pcg n={} iters={} conv={} |r0|={:.4e} |r|={:.4e}  M^-1A spectrum ~[{:.3e}, {:.3e}] kappa>={:.3e}",
                    n, ps.iterations, ps.converged, ps.initial_residual, ps.final_residual, ps.lambda_min,
                    ps.lambda_max, ps.kappa);
        if (!ps.converged) {
            // A truncated CG iterate is still a descent direction (Galerkin: p^T G = -p^T H p),
            // so a cap hit is inexactness, not failure; report the preconditioned ratio, which
            // is the forcing term actually achieved, alongside the Euclidean one. A breakdown
            // that produced NO iterate is different: p = 0 makes the line search accept r = 1
            // with E == E0, the CCD of a zero motion returns alpha = 1, and the step silently
            // ends with x^{t+1} = x^t. That must not pass as a step.
            if (ps.iterations == 0) {
                throw std::runtime_error(fmt::format(
                    "frame {}: PCG produced no iterate (non-finite right-hand side or non-SPD operator); "
                    "the step cannot proceed", frame));
            }
            log().warn("frame {}: PCG hit the cap ({} iters): preconditioned ratio {:.3e} (criterion {:.1e}), "
                       "Euclidean ||r||/||b|| {:.3e}",
                       frame, ps.iterations, ps.preconditioned_ratio, std::sqrt(double(opt.rel_tol)),
                       ps.final_residual / std::max(ps.initial_residual, 1e-300));
        }
        k_negate<<<grid_for(n), kBlock>>>(n, p.data());   // p = -H^{-1} G
        CS_CUDA_KERNEL_CHECK();

        AIR_NVTX_RANGE("line_search");   // S7 section 4.4: to the end of newton_step
        ScopedTimer t("line_search");
        sb.x_ls0.copy_from(sb.x_hat);
        // x_ls0 == x_hat: the positional part is the previous trial's when one was evaluated
        const double E0 = model_energy_at_x_hat();
        const double tol = scene.desc.newton.line_search.energy_tolerance;
        const auto accepts = [&](double E) { return E <= E0 + tol * std::max(1.0, std::abs(E0)); };
        // MS §10.4: for non-invertible materials the Newton step itself must stay inversion free.
        real r = real(1);
        if (scene.desc.contact.inversion_free != "off") {
            const real t_inv = fem_inversion_toi(sb, sb.x_ls0.data(), p.data(), scratch_r, guard_all_bodies);
            r = std::min(r, t_inv);
        }
        int it = 0;
        // IS §12.3 item 10: on a small system the three trials r, r/2, r/4 are evaluated back to
        // back and read with one copy; the extra kernels cost less than the two readbacks they
        // replace there, and would cost more than that on a large one.
        const int max_halvings = scene.desc.newton.line_search.max_halvings;
        const bool batched = batched_line_search();
        if (batched) {
            real rk[kSlots];
            for (int k = 0; k < kSlots; ++k) {
                rk[k] = r * real(k == 0 ? 1.0 : k == 1 ? 0.5 : 0.25);
                k_axpy_free<<<grid_for(n), kBlock>>>(n, rk[k], sb.x_ls0.data(), p.data(), sb.x_hat.data());
                CS_CUDA_KERNEL_CHECK();
                launch_positional(sb.x_hat.data(), k);
                launch_contact(sb.x_hat.data(), k);
            }
            read_parts(kSlots);
            for (int k = 0; k < kSlots; ++k) {
                const double pos = combine_positional(k);
                if (accepts(pos + combine_contact(k))) {
                    if (k != kSlots - 1) {   // x_hat holds the last trial: restore trial k (same bits)
                        k_axpy_free<<<grid_for(n), kBlock>>>(n, rk[k], sb.x_ls0.data(), p.data(), sb.x_hat.data());
                        CS_CUDA_KERNEL_CHECK();
                    }
                    e_pos_cache = pos;
                    e_pos_valid = true;
                    halvings += k;
                    return rk[k];
                }
            }
            // none accepted: x_hat holds the last trial and so must the cache
            e_pos_cache = combine_positional(kSlots - 1);
            e_pos_valid = true;
            r = rk[kSlots - 1] * real(0.5);
            halvings += kSlots;
            it = kSlots;
        }
        for (; it <= max_halvings; ++it) {
            k_axpy_free<<<grid_for(n), kBlock>>>(n, r, sb.x_ls0.data(), p.data(), sb.x_hat.data());
            CS_CUDA_KERNEL_CHECK();
            // the slack stays frozen at its start-of-step value (MS §5.5)
            launch_positional(sb.x_hat.data(), 0);
            launch_contact(sb.x_hat.data(), 0);
            read_parts(1);
            e_pos_cache = combine_positional(0);
            e_pos_valid = true;   // x_hat now holds this trial, accepted or not
            if (accepts(e_pos_cache + combine_contact(0))) return r;
            r *= real(0.5);
            ++halvings;
        }
        log().warn("frame {}: line search exhausted; keeping r = {:.3e}", frame, double(r));
        return r;
    }

    // S7 S2: the same Newton step with its decisions on the device, in the host's order (newton_device.cu's kernels), its
    // launches on the PCG's blocking stream (P3) as a graph per generation (P4, NewtonSequence), one packed readback (the record)
    // a Newton step; the halving fallback inside the graph's WHILE node, or driven by the host after the record's readback when the
    // step ran directly (a generation's first step that may grow its buffers) or Task 4 refused the node. Not on the fused path
    // (the system too large, the grid not co-resident, linear_solver.fused off), the host path runs it; so it does while
    // CS_PCG_VERIFY or CS_PCG_CROSSCHECK is set (Pcg::prepare_async, Task 14's review M-3).
    real newton_step_device(int& pcg_iters, int& halvings) {
        const int n = sb.n_free;
        ContactAugmentedOperator op(A, contact.get(), bending.get(), wall.get(), h2);
        PcgOptions opt = pcg_options();
        opt.estimate_spectrum = false;   // reads the CG's histories back: the host path's diagnostic
        // S7 phase 2 Task 7: the factor's own path (prepare_factor_async sizes its arrays, outside any capture) or the fused kernel
        const bool on_factor = opt.factor != nullptr;
        if (on_factor) (void)pcg.prepare_factor_async(op, opt);
        else if (!pcg.prepare_async(op, opt)) return newton_step_host(pcg_iters, halvings);   // counted unfused there (F3)
        // a sample's Newton step runs directly (P2-RA7: its D2H copies and event outside any capture); so does a factor step without a
        // WHILE node for its PCG (the probe's while_body false, or the node switched off): the direct loop, one readback a pass
        const bool force_direct = sample_pending_ || sample0_pending_ || (on_factor && (!kSpsvInWhileBody || !seq_.while_in_graph));
        sb.x_ls0.resize(sb.x_hat.size());   // copy_from's resize, outside any capture (sized at the upload: nothing grows)
        const cudaStream_t s = pcg.stream();
        const NewtonConstants c = newton_constants();
        NewtonRecord* rec = d_newton_.data();
        const NewtonCounts k = newton_counts();
        const bool batched = batched_line_search();
        // no ScopedTimer inside a recorder (with logging.timing a timer synchronises the device, which a capture refuses); this
        // one is outside the capture
        ScopedTimer timer("newton_device");
        seq_.run(
            s, newton_generation(k, batched), k.within(sized_),
            [&](cudaStream_t q) {   // before: the slack, the caches, the gradient and the matrix (newton_step_host's first part)
                if (contact) {
                    contact->update_slack(sb.x_hat.data(), sb.x_anchor.data(), q);
                    contact->update_hessian(sb.x_hat.data(), q);
                }
                fem_element_cache(sb, sb.x_hat.data(), cache, /*need_hessian=*/true, q);
                if (bending) bending->cache(sb.x_hat.data(), q);
                gradient(sb.x_hat.data(), q);
                if (held_ptr != nullptr) {   // IS §5.x: held rows carry no residual
                    k_mask_held<<<grid_for(n), kBlock, 0, q>>>(n, held_ptr, G.data());
                    CS_CUDA_KERNEL_CHECK();
                }
                assemble_matrix(q);
                if (sample_pending_ || sample0_pending_) take_samples(q);   // S7 phase 2 Task 7: a direct run (force_direct)
            },
            [&](cudaStream_t q) {   // pcg: the fused solve without its readback, its outcome into the record
                if (on_factor) {   // S7 phase 2 Task 7: the factor PCG, a WHILE node in the capture (P2-RA13) or the direct loop
                    pcg.solve_factor_async(op, A.diag_inv.data(), G.data(), p.data(), opt, &seq_);
                    k_newton_pcg_outcome<<<1, 1, 0, q>>>(pcg.device_state(), rec, 0, 1);
                } else {
                    pcg.solve_async(A.diag_inv.data(), G.data(), p.data(), opt);
                    k_newton_pcg_outcome<<<1, 1, 0, q>>>(pcg.device_state(), rec, 1, 0);   // the kernel's own pipelined word (S7 S3)
                }
                CS_CUDA_KERNEL_CHECK();
            },
            [&](cudaStream_t q) {   // after: the line search and the velocity test (newton_step_host's second part, solve_subproblem's)
                k_negate<<<grid_for(n), kBlock, 0, q>>>(n, p.data());   // p = -H^{-1} G
                CS_CUDA_KERNEL_CHECK();
                if (!sb.x_hat.empty())   // x_ls0 = x_hat (copy_from's bytes; x_ls0 was sized before the run)
                    CS_CUDA_CHECK(cudaMemcpyAsync(sb.x_ls0.data(), sb.x_hat.data(), sizeof(real3) * sb.x_hat.size(),
                                                  cudaMemcpyDeviceToDevice, q));
                const real* t_inv = nullptr;
                if (scene.desc.contact.inversion_free != "off") {   // MS §10.4
                    fem_inversion_toi_to(sb, sb.x_ls0.data(), p.data(), scratch_r, guard_all_bodies, d_t_inv_.data(), q);
                    t_inv = d_t_inv_.data();
                }
                launch_positional(sb.x_hat.data(), 0, q);
                launch_contact(sb.x_hat.data(), 0, q);
                k_newton_E0<<<1, 1, 0, q>>>(e_parts.data(), t_inv, rec, c);
                CS_CUDA_KERNEL_CHECK();
                if (batched) {
                    for (int slot = 0; slot < kSlots; ++slot) {
                        const real scale = real(slot == 0 ? 1.0 : slot == 1 ? 0.5 : 0.25);
                        k_axpy_free_dev<<<grid_for(n), kBlock, 0, q>>>(n, rec, scale, sb.x_ls0.data(), p.data(), sb.x_hat.data());
                        CS_CUDA_KERNEL_CHECK();
                        launch_positional(sb.x_hat.data(), slot, q);
                        launch_contact(sb.x_hat.data(), slot, q);
                    }
                    k_newton_batched<<<1, 1, 0, q>>>(e_parts.data(), rec, c);
                    CS_CUDA_KERNEL_CHECK();
                    k_newton_restore<<<grid_for(n), kBlock, 0, q>>>(n, rec, sb.x_ls0.data(), p.data(), sb.x_hat.data());
                    CS_CUDA_KERNEL_CHECK();
                }
                seq_.capture_while(
                    q,
                    [&](cudaStream_t w, cudaGraphConditionalHandle hc) {
                        k_newton_fallback_start<<<1, 1, 0, w>>>(rec, c, hc);
                        CS_CUDA_KERNEL_CHECK();
                    },
                    [&](cudaStream_t w, cudaGraphConditionalHandle hc) { fallback_trial(w, rec, c, hc, 1); });
                reduce_sum_sq_to(p.data(), n, scratch_d, d_sum_.data(), q);
                k_newton_stop<<<1, 1, 0, q>>>(d_sum_.data(), rec, c);
                CS_CUDA_KERNEL_CHECK();
                CS_CUDA_CHECK(cudaMemcpyAsync(h_newton_.p, rec, sizeof(NewtonRecord), cudaMemcpyDeviceToHost, q));
            },
            force_direct);
        if (seq_.last_direct()) sized_ = sized_.max_with(k);   // every buffer the recorders size has grown for these counts
        // Task 14's review M-2, the ordering this wait closes (I-3 of Task 4's review), an argument rather than a test: the Newton
        // step's launches run on the PCG's stream, created cudaStreamDefault (blocking: it orders with the legacy default stream
        // both ways, Pcg::stream()); the air's work runs on the per-thread default stream, also blocking (src/air's
        // --default-stream=per-thread); every datum of the air reaches the shell through a legacy-stream operation (the driver's
        // k_to_real3 and the set_impulse / set_walls / set_targets copies, aero_simulator.cu) and every solve opens with legacy
        // work (k_predict, the targets) before its first Newton step, so the air's writes are ordered before this stream's work;
        // the other way, this host wait ends the Newton step before any later launch. It holds while cs_device and aero_couple are
        // compiled for the legacy default stream: pcg.cu and aero_simulator.cu refuse to compile otherwise (#error).
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        NewtonRecord r = *h_newton_.p;
        if (r.accepted == 0 && r.it <= c.max_halvings) {   // the WHILE node did not run (a direct run, or refused): the host drives it
            do {
                seq_.count_host_trial();   // Task 14's review I-1: the host-driven trials, counted apart from the WHILE node's
                fallback_trial(s, rec, c, cudaGraphConditionalHandle{}, 0);
                CS_CUDA_CHECK(cudaMemcpyAsync(h_newton_.p, rec, sizeof(NewtonRecord), cudaMemcpyDeviceToHost, s));
                CS_CUDA_CHECK(cudaStreamSynchronize(s));
                r = *h_newton_.p;
            } while (r.accepted == 0 && r.it <= c.max_halvings);
            reduce_sum_sq_to(p.data(), n, scratch_d, d_sum_.data(), s);
            k_newton_stop<<<1, 1, 0, s>>>(d_sum_.data(), rec, c);
            CS_CUDA_KERNEL_CHECK();
            CS_CUDA_CHECK(cudaMemcpyAsync(h_newton_.p, rec, sizeof(NewtonRecord), cudaMemcpyDeviceToHost, s));
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            r = *h_newton_.p;
        }
        return apply_newton_record(r, c, opt, pcg_iters, halvings);
    }
    // One fallback trial at the record's r (newton_step_host's loop body): the trial, its two energy parts, the decision
    void fallback_trial(cudaStream_t q, NewtonRecord* rec, const NewtonConstants& c, cudaGraphConditionalHandle hc, int use_handle) {
        const int n = sb.n_free;
        k_axpy_free_dev<<<grid_for(n), kBlock, 0, q>>>(n, rec, real(1), sb.x_ls0.data(), p.data(), sb.x_hat.data());
        CS_CUDA_KERNEL_CHECK();
        launch_positional(sb.x_hat.data(), 0, q);   // the slack stays frozen at its start-of-step value (MS §5.5)
        launch_contact(sb.x_hat.data(), 0, q);
        k_newton_halving<<<1, 1, 0, q>>>(e_parts.data(), rec, c, hc, use_handle);
        CS_CUDA_KERNEL_CHECK();
    }
    // The host path's bookkeeping on the record's values, in its order: the PCG's counts, path and error paths (S2: a PCG that
    // produced no iterate is thrown here, at the Newton step's readback, after the device line search ran, which the throw makes
    // moot), the line search's cache and halvings, the exhausted warning, the velocity test's RMS and the stop
    real apply_newton_record(const NewtonRecord& r, const NewtonConstants& c, const PcgOptions& opt, int& pcg_iters, int& halvings) {
        const int n = sb.n_free;
        pcg_iters += r.pcg_iters;
        // F3: the path counters count under s7 too; S7 S3: on its intended path when the kernel's own word is acceleration.cg's.
        // S7 phase 2 Task 7 (P2-RA16): a factor-path solve counted apart; meant for a factor that has none: off its intended path
        if (r.pcg_factor) ++stats.pcg_factor_solves;
        else if (r.pcg_fused && r.pcg_pipelined == int(opt.pipelined) && !expected_factor_) ++stats.pcg_fused_solves;
        else ++stats.pcg_unfused_solves;
        log().debug("  pcg n={} iters={} conv={} |r0|={:.4e} |r|={:.4e} (decided on the device{})", n, r.pcg_iters,
                    r.pcg_converged != 0, r.pcg_r0, r.pcg_r, r.pcg_pipelined ? ", pipelined" : "");
        if (!r.pcg_converged) {   // newton_step_host's two cases, read from the record
            if (r.pcg_iters == 0) {
                throw std::runtime_error(fmt::format(
                    "frame {}: PCG produced no iterate (non-finite right-hand side or non-SPD operator); "
                    "the step cannot proceed", frame));
            }
            log().warn("frame {}: PCG hit the cap ({} iters): preconditioned ratio {:.3e} (criterion {:.1e}), "
                       "Euclidean ||r||/||b|| {:.3e}",
                       frame, r.pcg_iters, r.pcg_pratio, std::sqrt(double(opt.rel_tol)),
                       r.pcg_r / std::max(r.pcg_r0, 1e-300));
        }
        e_pos_cache = r.e_pos_cache;   // x_hat holds the last trial (accepted, restored, or the last halved one)
        e_pos_valid = true;
        halvings += r.halvings;
        if (!r.accepted) log().warn("frame {}: line search exhausted; keeping r = {:.3e}", frame, double(r.r));
        if (r.r == real(1) && c.vtol > 0.0 && n > 0) last_rms_v_ = r.rms_v;   // where the host path computes its rms_v
        device_decided_ = true;
        device_stop_ = r.stop != 0;
        return r.r;
    }

    // MS §7: Newton steps until a full step is accepted (or the inner cap).
    void solve_subproblem() {
        ++outer_serial_;   // S7 S2: the Newton graph's generation is per outer iteration
        const double vtol = scene.desc.newton.increment_velocity_tol;
        // test-only (S7 phase 2 Task 1, P2-RA2): the crosscheck's InnerPlusOne variant runs one Newton step more at most
        const int inner_max = scene.desc.newton.inner_max_iters + (active_variant_ == Stepper::ColdVariant::InnerPlusOne ? 1 : 0);
        for (int it = 0; it < inner_max; ++it) {
            int pcg_iters = 0, halvings = 0;
            // Task 14's review M-1 (test-only, debug_grow_between_replays): a DeviceArray growth between two Newton steps of one
            // outer iteration after a graph launch, where the graph would otherwise replay; the allocation epoch in the generation
            // forces a re-capture (the host path never launches a graph: last_direct() stays false there)
            const bool grow = debug_grow_armed_ && it >= 1 && !seq_.last_direct();
            const int captures0 = seq_.captures();
            if (grow) pcg.debug_grow_partials();
            const real r = newton_step(pcg_iters, halvings);
            if (factor_path_) {   // S7 phase 2 Task 7: rule (2)'s iterations, the attempt's factor use (P2-RA17)
                rule_.newton_step(pcg_iters, active_ != nullptr);
                attempt_used_factor_ = attempt_used_factor_ || active_ != nullptr;
            }
            ++newton_in_solve_;
            if (grow) {
                debug_grow_armed_ = false;
                debug_grow_recaptures_ += seq_.captures() - captures0;
                ++debug_grows_;
            }
            stats.inner_newton += 1;
            stats.pcg_iters_total += pcg_iters;
            stats.line_search_halvings += halvings;
            if (device_decided_) {   // S7 S2: the velocity test ran on the device, in the host's order below
                if (device_stop_) break;
                continue;
            }
            if (r != real(1)) continue;
            if (vtol <= 0.0 || sb.n_free == 0) break;
            // MS §7 optional rule (C-IPC's PNTol): the accepted increment is p; keep iterating
            // while its RMS velocity over the free vertices is above the tolerance.
            const double rms_v =
                std::sqrt(reduce_sum_sq(p.data(), sb.n_free, scratch_d) / double(sb.n_free)) / double(h);
            last_rms_v_ = rms_v;
            if (rms_v < vtol) break;
        }
    }

    // ---- penalty stiffness (MS §11.1) -----------------------------------------------------
    real estimate_mu() {
        const auto& cd = scene.desc.contact;
        if (cd.mu_mode == "fixed" && cd.mu_fixed) return real(*cd.mu_fixed);
        fem_element_cache(sb, sb.x_prev.data(), cache, /*need_hessian=*/true);
        const real dmax = fem_max_diagonal(sb, cache, h2, scratch_r);
        return real(cd.mu_scale) * dmax;
    }

    // ---- the start state of a re-solvable step (S3 §3.3, P2) ------------------------------
    // What a solve changes and the next solve reads: the active set (contents, multipliers,
    // inactivity counters), d_hat and the stall adaptation count; and what the first solve fixes
    // for the step: μ (CM §6.3) and the sphere anchor radii. Everything else a solve writes it also
    // rebuilds from x^n, v^n, the masses, the scene and the frame number, which no solve changes.
    void save_step_start() {
        if (contact) contact->save_set();
        saved_d_hat = d_hat;
        saved_stall_adaptations = stall_adaptations;
        saved_mu = mu;
        saved_sphere_ra = sphere_ra;
    }

    // ---- the step (MS §6) -------------------------------------------------------------------
    void step() {
        if (step_open) throw std::logic_error("Stepper::step: a step is open (commit() or discard() it first)");
        solve_impl(/*resolvable=*/false);
        end_solve_event();   // S7 S1: the solve's interval, read by commit()
        commit();
    }
    void solve() {
        AIR_NVTX_RANGE("shell.solve");   // S7 section 4.4
        solve_impl(/*resolvable=*/true);
        // S7 S1: no synchronisation here: the solve ends on an event (its interval is read by commit()'s step-end readback);
        // last_stats() describes this solve from here on, its energy and time_ms excepted (the commit fills them)
        end_solve_event();
        stats.stage_ms.clear();
        for (const auto& [name, e] : TimerRegistry::report()) stats.stage_ms[name] = e.total_ms;   // host enqueue times
        stats.time_ms = 0.0;
    }
    // 7. close the step (MS §14). S7 D1, P2 (the plan's Task 16): commit_enqueue, the synchronisation, commit_finish; the coupled
    // driver calls the two halves around its own step readback's synchronisation
    void commit() {
        AIR_NVTX_RANGE("commit.shell");   // S7 section 4.4 (inside the coupled driver's range of the same name)
        commit_enqueue();
        CS_CUDA_CHECK(cudaStreamSynchronize(0));
        commit_finish();
    }
    // the half the driver's readback finishes: closed and was_open of the commit enqueued, for commit_finish
    bool commit_pending_ = false;
    int pending_closed_ = 0;
    bool pending_was_open_ = false;
    void commit_enqueue() {
        if (!solved) throw std::logic_error("Stepper::commit: there is no completed solve to commit");
        ev_commit_start_.record();   // the commit's own time starts here: the driver's air work before it is not counted
        const int n = sb.n_vertices;
        k_finish<<<grid_for(n), kBlock>>>(n, real(1) / h, sb.x_anchor.data(), sb.x_prev.data(), sb.v.data());
        CS_CUDA_KERNEL_CHECK();
        // x^n and v^n have advanced: the step is closed here, before the debug check, which can
        // throw. A second commit() must not finish the same solve again (it would find the anchor
        // on x^n and set every velocity to zero).
        const int closed = frame;
        const bool was_open = step_open;
        // S7 phase 2 Task 7 (P2-RA17): the committed attempt's factor age (its step minus the factor's sampled step), -1 without a factor
        factor_age_ = (attempt_used_factor_ && factor_ && factor_->has_factor()) ? int(frame - factor_->factor_step()) : -1;
        ++frame;
        ++steps_committed_;
        sim_time += double(h);
        step_open = false;
        step_saved = false;
        solved = false;
        dbg_saved_ = false;     // test-only (S7 phase 2 Task 1): a crosscheck snapshot is the open step's
        targets_key_.reset();   // S7 S7: the next step's inputs are at the next t + h

        // S7 S6: the debug sweep (logging.debug_check_penetration) from the last CCD pass's ranges, launched and not read: its two
        // words ride the step-end readback below
        StepEnd& end = *h_end_.p;
        end.dcd_pending = 0;
        if (contact && scene.desc.logging.debug_check_penetration) {
            contact->debug_sweep_async(sb.x_prev.data());
            if (inject_pending_) {   // test-only: the words raised after the sweep, on its stream
                k_inject_violation<<<1, 1>>>(const_cast<unsigned long long*>(contact->d_debug_min_bits()),
                                             const_cast<int*>(contact->d_debug_violations()), inject_count_, inject_bits_);
                CS_CUDA_KERNEL_CHECK();
                inject_pending_ = false;
            }
            end.dcd_pending = 1;
        }
        // S7 S1: the step's one readback replaces the commit's synchronisation: the last solve's final energy parts, the wall
        // term's deferred check (S8), the debug sweep's words (S6) and the events' times
        ev_commit_end_.record();
        CS_CUDA_CHECK(cudaMemcpyAsync(end.parts, final_parts_.data(), sizeof(double) * kParts, cudaMemcpyDeviceToHost, 0));
        end.wall_bad = 0;
        if (wall) CS_CUDA_CHECK(cudaMemcpyAsync(&end.wall_bad, wall->d_bad(), sizeof(int), cudaMemcpyDeviceToHost, 0));
        if (end.dcd_pending) {
            CS_CUDA_CHECK(cudaMemcpyAsync(&end.dcd_min_bits, contact->d_debug_min_bits(), sizeof(unsigned long long),
                                          cudaMemcpyDeviceToHost, 0));
            CS_CUDA_CHECK(cudaMemcpyAsync(&end.dcd_violations, contact->d_debug_violations(), sizeof(int), cudaMemcpyDeviceToHost, 0));
        }
        pending_closed_ = closed;
        pending_was_open_ = was_open;
        commit_pending_ = true;
    }
    // after the caller's synchronisation of the legacy default stream (commit(): its own): what the step-end readback carries
    void commit_finish() {
        if (!commit_pending_) throw std::logic_error("Stepper::commit_finish: no commit_enqueue before it");
        commit_pending_ = false;
        const int closed = pending_closed_;
        const bool was_open = pending_was_open_;
        StepEnd& end = *h_end_.p;
        // A diagnostic for ids the caller vouches for (P-R24; wall_term.cuh): a genuinely bad id was read out of range by the
        // term's kernels during the solve, so this throw is reached only when those reads did not fault (or the term was off);
        // throw_if_bad() repeats the count's read and throws set_walls' message of 83a5db6
        if (end.wall_bad != 0) wall->throw_if_bad();
        const double e = final_from_cache_ ? final_pos_cache_ : combine_positional_parts(end.parts);
        stats.energy = e + combine_contact_parts(end.parts);
        if (end.dcd_pending) {
            stats.max_penetration = -sweep_distance(end.dcd_min_bits);
            if (end.dcd_violations) {
                // R8: the line names the step (83a5db6's text with the step added): the 0-based index of the step just committed,
                // the coupled ledger's `step` column and cs_run's stats.csv `frame` row, so that a reader joins the line to its
                // row (equal to `frame`, the stepper's counter before the commit, since only the commit advances that counter);
                // the readers in tool/ (check_teaser, check_throw, relax_plane, aero_v6) take both this and 83a5db6's form
                const long long step = steps_committed_ - 1;
                log().error("frame {} (step {}): {} pairs violate the minimum separation", closed, step, end.dcd_violations);
                last_violation_step_ = step;
            }
            end.dcd_pending = 0;
        }
        double solves_ms = 0.0, last_ms = 0.0;
        for (int k = 0; k < n_solve_events_; ++k) {
            const float ms = GpuEvent::ms(solve_events_[size_t(k)][0], solve_events_[size_t(k)][1]);
            solves_ms += double(ms), last_ms = double(ms);
        }
        const double commit_ms = double(GpuEvent::ms(ev_commit_start_, ev_commit_end_));
        stats.time_ms = last_ms + commit_ms;   // as before: the last solve's time plus the commit's own
        step_ms_ = solves_ms + commit_ms;      // the step's shell time: every solve of the step and the commit
        // step() has no solve() to fill the stage timings
        if (!was_open) {
            stats.stage_ms.clear();
            for (const auto& [name, e2] : TimerRegistry::report()) stats.stage_ms[name] = e2.total_ms;
        }
    }
    void discard() {
        if (!step_open) throw std::logic_error("Stepper::discard: no step is open");
        // Without a saved state the first solve() failed before saving, before it changed
        // anything a solve reads: there is nothing to put back.
        if (step_saved) {
            if (contact) contact->restore_set();
            d_hat = saved_d_hat;
            stall_adaptations = saved_stall_adaptations;
            mu = saved_mu;
            sphere_ra = saved_sphere_ra;
        }
        sb.x_anchor.copy_from(sb.x_prev);
        sb.x_hat.copy_from(sb.x_prev);
        e_pos_valid = false;
        step_open = false;
        step_saved = false;
        solved = false;
        dbg_saved_ = false;   // test-only (S7 phase 2 Task 1)
        // Derived data consistent with the restored state, for whatever reads them between steps
        // (incremental_potential(), the hooks of a driver): the spheres at their x^n radius, the
        // restored set linearized at x^n with the restored d_hat and μ.
        if (!sphere_ra.empty()) {
            sphere_rt = sphere_ra;
            sb.set_sphere_radii(sphere_ra, sphere_rt);
        }
        if (contact) {
            contact->set_d_hat(d_hat);
            contact->set_mu(mu);
            contact->linearize(sb.x_anchor.data());
            contact->update_slack(sb.x_hat.data(), sb.x_anchor.data());
        }
        // S7 S1: no synchronisation: the next solve's own readbacks order after this work on the legacy stream
    }

    // S3 §3.2: the carried impulse, copied into sb.impulse (n_free, allocated by SceneBuffers::upload);
    // nullptr zeroes it and puts k_predict back on its uncoupled path.
    // (S7 D1, the plan's Task 16: the zeroing and the copy asynchronous on the legacy default stream, which orders them before the
    // next solve's k_predict on either stream as the synchronous calls did; cs_run never sets an impulse)
    void set_impulse(const real3* d_I) {
        if (d_I == nullptr) {
            sb.impulse.zero(cudaStream_t(0));
            impulse_ptr = nullptr;
            return;
        }
        const int nf = sb.n_free;
        if (nf > 0)
            CS_CUDA_CHECK(cudaMemcpyAsync(sb.impulse.data(), d_I, sizeof(real3) * size_t(nf), cudaMemcpyDeviceToDevice, 0));
        impulse_ptr = sb.impulse.data();
    }

    // S3 §3.4 (P1): the step size. Nothing caches a quantity derived from it: k_predict, k_finish,
    // the energies, gradients and Hessians, estimate_mu and the CG's operator (built per Newton step,
    // the graph re-captured per CG solve) read h or h2 when they run, the friction kernels compute
    // eps_v·sb.dt at every launch (contact_system.cu), and the wall term gets h at every solve.
    void set_step(double h_new) {
        if (step_open) throw std::logic_error("Stepper::set_step: a step is open (commit() or discard() it first)");
        if (!(h_new > 0.0) || !std::isfinite(h_new))
            throw std::invalid_argument("Stepper::set_step: h must be finite and > 0");
        h = real(h_new);
        h2 = h * h;
        sb.dt = real(h_new);
        if (wall) wall->set_h(double(h));
        targets_key_.reset();   // S7 S7: the targets are at t + h
    }

    // S7 S7: the targets of the prescribed vertices and the held mask of the open step, at t + h on the time-based path (the
    // frame counter on the frame-indexed one), evaluated and uploaded once for (t, h); a later solve of the step and the coupled
    // driver's sheet state (which calls this before its own work) find them done. The key is cleared by commit(), set_step() and
    // set_time_based(); the sphere radii are not part of it (a solve blends the anchor radii, so each solve starts them again).
    void prepare_targets() {
        const bool by_time = time_based;
        const double t_end = sim_time + double(h);
        const std::pair<double, real> key(by_time ? t_end : double(frame), h);
        if (targets_key_ && *targets_key_ == key) return;
        if (by_time) scene.evaluate_targets_at(t_end, target_host);
        else scene.evaluate_targets(frame, target_host);
        const int n = sb.n_vertices;
        for (int i = 0; i < n; ++i) target_r[i] = to_real3(target_host.col(i));
        sb.upload_targets(target_r);
        // IS §5.x held free regions: the mask of this step (empty pointer when the scene has none)
        held_ptr = nullptr;
        if (scene.has_held_regions()) {
            if (by_time) scene.held_mask_at(t_end, held_host);
            else scene.held_mask(frame, held_host);
            sb.upload_held(held_host);
            held_ptr = sb.held.data();
        }
        targets_key_ = key;
    }

    // MS §6 up to the solved state (S3 §3.3). resolvable (solve()): the step stays open and its
    // first solve saves the start state; without it (the first half of step()) nothing is saved.
    void solve_impl(bool resolvable) {
        // test-only (S7 phase 2 Task 1): the variant debug_cold_variant set, for this solve only (reset however it ends)
        active_variant_ = dbg_variant_;
        dbg_variant_ = Stepper::ColdVariant::None;
        struct VariantReset {
            Impl* impl;
            ~VariantReset() { impl->active_variant_ = Stepper::ColdVariant::None; }
        } variant_reset{this};
        // S3 §3.4: the frame-indexed path evaluates the scene's motions, held regions and sphere radii
        // at frames of simulation.dt; at another step size they would drift from the clock (advanced
        // by h), so it refuses before the step opens (nothing has changed when this throws)
        if (!time_based && frame_inputs && h != real(scene.desc.simulation.dt))
            throw std::logic_error(fmt::format(
                "Stepper: a step of h = {} s on the frame-indexed path, which evaluates the scene's motions, held regions "
                "and sphere radii at frames of simulation.dt = {} s; call set_time_based(true) to evaluate them at t + h",
                double(h), scene.desc.simulation.dt));
        const bool later = resolvable && step_saved;   // a later solve of the open step
        if (resolvable) {
            // The step is open from here on, whatever throws below: discard() works after every
            // solve() that failed.
            step_open = true;
            if (later) {
                d_hat = saved_d_hat;
                stall_adaptations = saved_stall_adaptations;
                if (contact && !resolve_warm) contact->restore_set();
            }
        }
        solved = false;
        TimerRegistry::reset();
        stats = StepStats{};
        stats.frame = frame;
        // S7 S1: the solve's start event (solve() and step() record its end); a step's first solve starts its list of pairs
        if (!later) n_solve_events_ = 0;
        begin_solve_event();
        // S7 S9, P1: the arena serves the scans of the step; a step's first solve resets it (the next step's reset grows it to
        // this step's total demand)
        if (!later) arena_.reset();

        const int n = sb.n_vertices, nf = sb.n_free;
        const auto& cd = scene.desc.contact;
        const double vtol = scene.desc.newton.increment_velocity_tol;   // MS §7 / §15.4
        if (wall) wall->set_h(double(h));   // S3 §3.1: the -h g_t terms use this step's h

        // 1-3. targets, prediction, μ
        // S3 §3.4 (P1): on the time-based path (a scene given in seconds, or set_time_based(true))
        // solve() and step() evaluate the targets, the held mask and the sphere radii at the step's
        // end t + h; on the frame-indexed path by the frame counter.
        const bool by_time = time_based;
        const double t_end = sim_time + double(h);
        if (!scene.spheres.empty()) {
            // MS §12.3: the sphere's radius is prescribed like a vertex target -- r0 at the
            // anchor, r1 at the end of the step; constraints see r1, the CCD interpolates.
            // (Every solve starts the anchor radii again: a solve blends them toward the targets.)
            const double t0 = by_time ? sim_time : double(frame) * double(h), t1 = by_time ? t_end : t0 + double(h);
            sphere_ra.resize(scene.spheres.size());
            sphere_rt.resize(scene.spheres.size());
            for (size_t q = 0; q < scene.spheres.size(); ++q) {
                sphere_ra[q] = real(scene.sphere_radius(int(q), t0));
                sphere_rt[q] = real(scene.sphere_radius(int(q), t1));
            }
            sb.set_sphere_radii(sphere_ra, sphere_rt);
        }
        // S7 S7: the targets (evaluated, uploaded) and the held mask once for the step's (t + h, h); held_ptr is set there
        prepare_targets();
        solve_started_ = true;
        begin_factor_solve(later);   // S7 phase 2 Task 7: the refactor rule's plan of this solve (P2-RA8), the swap at a step's first solve
        const bool from_iterate = later && resolve_from_iterate;
        if (from_iterate) x_start.copy_from(sb.x_anchor);   // the previous solve's anchor, before k_predict resets it
        // the carried impulse (S3 §3.2) when one is set; impulse_ptr null is the uncoupled prediction
        k_predict<<<grid_for(n), kBlock>>>(n, nf, h, sb.gravity, sb.x_prev.data(), sb.v.data(), sb.x_target.data(),
                                           held_ptr, sb.mass.data(), impulse_ptr, sb.x_tilde.data(), sb.x_hat.data(),
                                           sb.x_anchor.data());
        CS_CUDA_KERNEL_CHECK();
        if (from_iterate && nf) {
            k_start_at<<<grid_for(nf), kBlock>>>(nf, held_ptr, x_start.data(), sb.x_hat.data());
            CS_CUDA_KERNEL_CHECK();
        }
        e_pos_valid = false;   // x_hat re-initialised for the step
        // μ is a deterministic function of x^n, h, the masses and the materials: a later solve
        // takes the first solve's value, which is what a re-estimate would give (and which drops
        // a stall adaptation of the previous solve, S3 §3.3)
        mu = later ? saved_mu : estimate_mu();
        stats.mu = double(mu);
        stall_counter = 0;
        if (resolvable && !later) {   // the first solve of the step saves, after the μ estimate
            save_step_start();
            step_saved = true;
        }

        // 4. contact: trees from the first (largest) sweep, friction snapshot from C^t, both once
        // per step (a later solve refits the trees and keeps the snapshot, CM §6.3)
        if (contact) {
            contact->set_d_hat(d_hat);
            contact->begin_step(sb.x_anchor.data(), sb.x_hat.data(), mu, /*take_snapshot=*/!later);
        }

        // 5. outer loop
        double beta = 1.0;
        int k = 0;
        double alpha_sum = 0.0;
        while (true) {
            if (contact) contact->linearize(sb.x_anchor.data());   // MS §6 line 6.1
            solve_subproblem();                                     // §6.2
            if (contact) contact->update_multipliers(sb.x_hat.data(), sb.x_anchor.data());  // §6.3

            double alpha = 1.0;
            // S7 phase 2 Task 11: the accepted step of this outer iteration (MS 15.4) formed before the CCD (which reads x_anchor and x_hat
            // and writes neither, so dx holds the same values), its squared sum launched on the legacy stream and read with the CCD's
            // status copy instead of reduce_sum_sq's own readback; reduce_sum_sq_to is reduce_sum_sq's kernels and layout (the same bits)
            const bool rms_wanted = vtol > 0.0 && nf > 0 && stats.outer_continued < cd.K_min;
            bool rms_ridden = false;
            double rms_sum = 0.0;
            if (vtol > 0.0) {
                k_displacement<<<grid_for(n), kBlock>>>(n, sb.x_anchor.data(), sb.x_hat.data(), dx.data());
                CS_CUDA_KERNEL_CHECK();
            }
            if (contact) {
                // §6.4-6.5: one CCD from the anchor to x̂ gives α and the new candidates.
                double alpha_cap = 1.0;
                if (scene.desc.contact.inversion_free != "off") {
                    if (!(vtol > 0.0)) {   // (with vtol > 0 dx holds the displacement already: the same kernel on the same inputs)
                        k_displacement<<<grid_for(n), kBlock>>>(n, sb.x_anchor.data(), sb.x_hat.data(), dx.data());
                        CS_CUDA_KERNEL_CHECK();
                    }
                    alpha_cap = double(fem_inversion_toi(sb, sb.x_anchor.data(), dx.data(), scratch_r, guard_all_bodies));
                }
                if (rms_wanted) reduce_sum_sq_to(dx.data(), nf, scratch_d, d_outer_rms_.data(), 0);
                std::optional<air::NvtxRange> ccd_range(std::in_place, "ccd");   // S7 section 4.4 (r outlives it)
                const CcdResult r = contact->ccd_and_update(sb.x_anchor.data(), sb.x_hat.data(), alpha_cap,
                                                            rms_wanted ? d_outer_rms_.data() : nullptr);
                ccd_range.reset();
                rms_ridden = rms_wanted;
                rms_sum = r.rider;
                alpha = r.alpha;
                stats.candidates += r.candidates;
                stats.hits += r.hits;
                stats.prescribed_hits += r.prescribed_hits;
                stats.ccd_filtered += r.filtered_passes;
                stats.kept += r.kept;
                stats.removed += r.removed;
                stats.pairs_pt = r.n_pt;
                stats.pairs_ee = r.n_ee;
                stats.pairs_ph = r.n_ph;
            }

            // §6.6: advance the anchor only when the step is meaningful.
            if (alpha > cd.alpha_lower_bound) {
                k_blend<<<grid_for(n), kBlock>>>(n, real(alpha), sb.x_hat.data(), sb.x_anchor.data());
                CS_CUDA_KERNEL_CHECK();
                if (!sphere_ra.empty()) {
                    // MS §12.3: the wall's anchor radius advances with the same alpha.
                    for (size_t q = 0; q < sphere_ra.size(); ++q)
                        sphere_ra[q] += real(alpha) * (sphere_rt[q] - sphere_ra[q]);
                    sb.set_sphere_radii(sphere_ra, sphere_rt);
                }
                stall_counter = 0;
            } else {
                alpha = 0.0;
                ++stall_counter;
            }
            ++k;
            alpha_sum += alpha;
            stats.alpha_min = std::min(stats.alpha_min, alpha);

            if (k >= cd.K_min) beta *= (1.0 - alpha);            // §6.7 / §15.1

            // §6.8 / §11.2: stall adaptation (never triggered in the paper's experiments).
            if (contact && alpha < cd.stall.alpha && stall_counter >= cd.stall.iters &&
                stall_adaptations < cd.stall.max_adaptations) {
                mu *= real(cd.stall.mu_factor);
                d_hat *= real(cd.stall.d_hat_factor);
                contact->set_mu(mu);
                contact->set_d_hat(d_hat);
                stall_counter = 0;
                ++stall_adaptations;
                stats.mu = double(mu);
                log().warn("frame {}: stall adaptation {} -> mu {:.3e}, d_hat {:.3e}", frame, stall_adaptations,
                           double(mu), double(d_hat));
            }

            // MS §15.4 (optional, newton.increment_velocity_tol > 0): a step accepted in full is
            // not converged while the subproblem's solution still moved the free vertices faster
            // than the tolerance; another outer iteration re-linearizes the contact set at the
            // new anchor. Needed where a pair's normal rotates within the step (a card's row
            // sliding past a held neighbour's row); the β rule alone stops after K_min iterations.
            // Bounded to K_min extra iterations per step: a scene that keeps creeping or
            // oscillating (the physical card packets) would otherwise run to max_outer_iters.
            bool moving = false;
            if (vtol > 0.0 && nf > 0 && alpha > cd.alpha_lower_bound && stats.outer_continued < cd.K_min) {
                // S7 phase 2 Task 11: the sum ridden on the CCD's status (stats.outer_continued did not change since the CCD, so rms_wanted
                // equals this test's last clause); the elastic-only path (no contact) reads it here
                const double sum = rms_ridden ? rms_sum : reduce_sum_sq(dx.data(), nf, scratch_d);
                const double rms_v = std::sqrt(sum / double(nf)) / double(h);
                moving = rms_v >= vtol;
                if (moving && beta <= cd.epsilon) ++stats.outer_continued;
            }
            if (beta <= cd.epsilon && !moving) break;
            if (k >= cd.max_outer_iters) {
                stats.hit_iteration_cap = true;
                log().warn("frame {}: outer iteration cap {} reached (beta {:.3e})", frame, cd.max_outer_iters, beta);
                break;
            }
        }
        stats.outer_iters = k;
        if (stats.prescribed_hits)
            log().warn("frame {}: {} CCD hits between prescribed primitives only (a prescribed motion is driven into a "
                       "collider or another prescribed region; such pairs have no free DOF, are not contact candidates "
                       "and pass through; IS §5.x)", frame, stats.prescribed_hits);
        stats.alpha_mean = alpha_sum / std::max(1, k);
        stats.beta_final = beta;
        stats.pcg_iters_avg = stats.inner_newton ? double(stats.pcg_iters_total) / stats.inner_newton : 0.0;
        stats.stall_adaptations = stall_adaptations;
        // S7 S1: the device memory in use is read once a step (a step's first solve) and copied into every solve's statistics
        if (!later) {
            std::size_t mem_free = 0, mem_total = 0;
            if (cudaMemGetInfo(&mem_free, &mem_total) == cudaSuccess)
                gpu_mem_mb_ = double(mem_total - mem_free) / (1024.0 * 1024.0);
        }
        stats.gpu_mem_mb = gpu_mem_mb_;
        // The reported energy is the incremental potential of the step's final state under the
        // final constraint set. The last CCD merged new pairs into C after the last
        // linearization, so the per-pair gap, gradient, coefficient and slack arrays are re-derived
        // at the final anchor first (the same two calls the next outer iteration would open with);
        // without them the energy kernel would read the previous set's arrays against the new
        // pair indices. Also keeps `incremental_potential()` consistent after step().
        if (contact) {
            contact->linearize(sb.x_anchor.data());
            contact->update_slack(sb.x_hat.data(), sb.x_anchor.data());
        }
        // S7 S1: the step's final energy launched here (the same kernels, the same slot layout), read by commit()'s step-end
        // readback; the positional part comes from the line search's cache when it is valid, as model_energy_at_x_hat() took it
        final_from_cache_ = e_pos_valid;
        final_pos_cache_ = e_pos_cache;
        if (!e_pos_valid) launch_positional_to(sb.x_hat.data(), final_parts_.data());
        if (contact) contact->energy_to(sb.x_hat.data(), sb.x_anchor.data(), final_parts_.data() + 3, final_parts_.data() + 4);
        stats.energy = std::numeric_limits<double>::quiet_NaN();   // filled at the step's end
        solved = true;
    }

    // ---- test-only (S7 phase 2 Task 1): the sweep crosscheck's snapshot of a completed solve, and its final energy ----
    // What a later solve reads that a solve writes: the anchor (x_start under resolve_from_iterate; k_predict restarts x-hat and the
    // anchor from x^n, so nothing else of them is read) and the contact set (resolve_warm); d_hat, the stall count and mu come from the
    // step's saved state (save_step_start), the friction snapshot is kept and the trees refit from the new anchor. The final energy
    // parts, the statistics, the RMS velocity and the solve-event count are saved beside, so that after a restore the stepper reads as
    // after the saved solve (its energy, last_stats(), and a step time that counts the restored solves only).
    void debug_save_solve_state() {
        if (!(step_open && solved))
            throw std::logic_error("Stepper::debug_save_solve_state: no completed solve in an open step");
        dbg_anchor_.copy_from(sb.x_anchor);
        if (contact) contact->save_set(1);
        dbg_final_parts_.copy_from(final_parts_);
        dbg_final_from_cache_ = final_from_cache_;
        dbg_final_pos_cache_ = final_pos_cache_;
        dbg_stats_ = stats;
        dbg_last_rms_v_ = last_rms_v_;
        dbg_n_solve_events_ = n_solve_events_;
        dbg_saved_ = true;
    }
    void debug_restore_solve_state() {
        if (!(dbg_saved_ && step_open))
            throw std::logic_error("Stepper::debug_restore_solve_state: no debug_save_solve_state in the open step");
        sb.x_anchor.copy_from(dbg_anchor_);
        if (contact) contact->restore_set(1);
        final_parts_.copy_from(dbg_final_parts_);
        final_from_cache_ = dbg_final_from_cache_;
        final_pos_cache_ = dbg_final_pos_cache_;
        stats = dbg_stats_;
        last_rms_v_ = dbg_last_rms_v_;
        n_solve_events_ = dbg_n_solve_events_;
        solved = true;   // the anchor is again the completed solve's state: device_x_solved() reads it
    }
    double debug_solve_energy() {
        if (!solved) return std::numeric_limits<double>::quiet_NaN();
        double parts[kParts];
        CS_CUDA_CHECK(cudaMemcpy(parts, final_parts_.data(), sizeof(double) * kParts, cudaMemcpyDeviceToHost));
        const double e = final_from_cache_ ? final_pos_cache_ : combine_positional_parts(parts);
        return e + combine_contact_parts(parts);
    }
    // ---- S7 phase 2 Task 7 (spec 7.2): the factor path's per-solve plan, its samples, the crosscheck ----
    // A_P's ingredients as they stand after assemble_matrix (the double build only: a float build never reaches it, the factor path
    // refusing it at set_shell_preconditioner)
#ifndef CS_USE_DOUBLE
    FactorSources factor_sources() const {
        throw std::logic_error("Stepper: the shell factor's sources need the double build (CS_USE_DOUBLE)");
    }
#else
    FactorSources factor_sources() const {
        static_assert(std::is_same_v<real, double>, "the shell factor's sources are double (the factor path needs CS_USE_DOUBLE)");
        FactorSources s;
        s.bsr_blocks = A.blocks.data();
        // assemble_matrix's extra: the contact's diagonal blocks alone, or extra_diag with the bending's and the wall term's added
        s.extra_diag = (bending || wall) ? extra_diag.data() : (contact ? contact->diagonal_blocks() : nullptr);
        if (bending) {
            const BendingSpmvView v = bending->spmv_view(h2);
            s.n_hinges = v.n;
            s.hinge_grad = reinterpret_cast<const double*>(v.grad);   // real3 = double3: 3 doubles a vertex slot, 12 a hinge
            s.hinge_coeff = v.coeff;
            s.h2 = double(v.h2);
        }
        if (wall) {
            const WallSpmvView v = wall->spmv_view();   // n = 0 while the term is off
            s.n_wall = v.n;
            s.wall_ids = reinterpret_cast<const int*>(v.ids);
            s.wall_normal = reinterpret_cast<const double*>(v.normal);
            s.wall_K = v.K;
        }
        return s;
    }
#endif

    static const char* reason_name(RefactorRule::Reason r) {
        switch (r) {
            case RefactorRule::First: return "first";
            case RefactorRule::HeldChanged: return "held";
            case RefactorRule::Iterations: return "iterations";
            case RefactorRule::Age: return "age";
            default: return "none";
        }
    }

    // At each solve's start, after the targets and the held mask (P2-RA6's held test here, against the newest sample's mask): the rule's
    // plan; the swap at a step's first solve only (P2-RA8); the factor this solve uses; the samples its first Newton step takes
    void begin_factor_solve(bool later) {
        factor_plan_ = {};
        active_ = nullptr;
        expected_factor_ = false;
        sample_pending_ = sample0_pending_ = false;
        newton_in_solve_ = 0;
        if (!later) {
            solve_in_step_ = 0;
            attempt_used_factor_ = false;
        } else {
            ++solve_in_step_;
        }
        if (!factor_path_) return;
        const bool wall_on = wall && wall->enabled();
        const bool held_changed = sampled_any_ && sampled_held_ != held_host;
        factor_plan_ = rule_.begin_solve(frame, !later, wall_on, double(h), held_changed, factor_->job_in_flight(), factor_->job_step(),
                                         factor_->has_factor(), factor_->factor_step(), factor_->factor_h());
        if (factor_plan_.swap) {
            const ShellFactor::Stats before = factor_->stats();
            const long long job_step = factor_->job_step();
            if (factor_->swap(pcg.stream())) {
                rule_.swapped(frame);
                const ShellFactor::Stats now = factor_->stats();
                log().info("shell factor: swapped at step {} (sampled at step {}; the worker {:.1f} ms, factorize {:.1f} ms; {})", frame,
                           factor_->factor_step(), now.worker_ms_sum - before.worker_ms_sum,
                           now.factorize_ms_sum - before.factorize_ms_sum,
                           now.waits > before.waits ? fmt::format("waited {:.1f} ms", now.wait_ms - before.wait_ms) : std::string("no wait"));
            } else {
                log().warn("shell factor: the job sampled at step {} failed at its swap (step {}): {}", job_step, frame,
                           factor_->has_factor() ? "the previous factor stays" : "block-Jacobi until the next factor");
            }
            if (factor0_ && factor0_->job_in_flight()) {   // P2-RA24: swapped with the first, waiting for its own worker if late
                const ShellFactor::Stats before0 = factor0_->stats();
                if (factor0_->swap(pcg.stream())) {
                    const ShellFactor::Stats now0 = factor0_->stats();
                    log().info("shell factor: the sweep-0 factor swapped at step {} (sampled at step {}; the worker {:.1f} ms, factorize {:.1f} "
                               "ms; {})", frame, factor0_->factor_step(), now0.worker_ms_sum - before0.worker_ms_sum,
                               now0.factorize_ms_sum - before0.factorize_ms_sum,
                               now0.waits > before0.waits ? fmt::format("waited {:.1f} ms", now0.wait_ms - before0.wait_ms)
                                                          : std::string("no wait"));
                }
            }
        }
        expected_factor_ = factor_plan_.use_factor && !force_bj_;
        const ShellFactor* f = factor_.get();
        if (sweep0_ && !wall_on && factor0_->has_factor() && factor0_->factor_h() > 0.0 &&
            std::abs(double(h) / factor0_->factor_h() - 1.0) <= rule_.config().h_rel)
            f = factor0_.get();   // P2-RA24: a solve with the wall term off on the factor without K_wall
        active_ = (expected_factor_ && f->has_factor()) ? f : nullptr;
        // P2-RA24: a new request (pending now, none at the previous solve) owes the sweep-0 factor one sample, taken at the first solve
        // with the wall term off and no sweep-0 job in flight; a request seen again at the next solves is the same request
        if (sweep0_ && factor_plan_.reason != RefactorRule::None && prev_reason_ == RefactorRule::None) sweep0_owed_ = true;
        prev_reason_ = factor_plan_.reason;
        if (factor_frozen_) return;   // test-only: no request served while frozen
        sample_pending_ = factor_plan_.sample;
        if (sweep0_) sample0_pending_ = sweep0_owed_ && !wall_on && !factor0_->job_in_flight();
    }

    // The samples of the solve's first Newton step, after assemble_matrix, on q (the legacy stream on the host path, the PCG's under the
    // device decisions' direct run): A_P's ingredients D2H, the job handed to the worker (P2-RA5, P2-RA7)
    void take_samples(cudaStream_t q) {
        const FactorSources src = factor_sources();
        FactorJob job;
        job.step = frame;
        job.h = double(h);
        job.held = held_host;
        const bool wall_on = wall && wall->enabled();
        if (sample_pending_) {
            factor_->sample(src, q, job);
            log().info("shell factor: sampled at step {} (sweep wall {}; request: {})", frame, wall_on ? "on" : "off",
                       reason_name(factor_plan_.reason));
            rule_.sampled(frame);
            sampled_held_ = held_host;
            sampled_any_ = true;
            sample_pending_ = false;
        }
        if (sample0_pending_) {
            factor0_->sample(src, q, job);
            log().info("shell factor: the sweep-0 factor sampled at step {} (sweep wall {})", frame, wall_on ? "on" : "off");
            sweep0_owed_ = false;
            sample0_pending_ = false;
        }
    }

    // P2-RA14 (test-only): the run's solve (into p) and the classic fused block-Jacobi kernel's (into scratch), each between events on
    // the PCG's stream, their order alternating Newton step by Newton step; r = b - A x and r'(D r) / b'(D b) on the host for each
    PcgStats crosschecked_solve(const ContactAugmentedOperator& op, const PcgOptions& run_opt) {
        const int n = sb.n_free;
        PcgOptions bj = run_opt;
        bj.factor = nullptr;
        bj.use_fused = true;
        bj.use_graph = true;
        bj.pipelined = false;
        bj.estimate_spectrum = false;
        bj.fused_max_rows = 65536;
        xc_x_.resize(size_t(std::max(n, 1)));
        xc_ax_.resize(size_t(std::max(n, 1)));
        while (xc_ev_.size() < 4) xc_ev_.emplace_back();   // the crosscheck's events, made once
        const cudaStream_t s = pcg.stream();
        PcgStats ps, pb;
        const auto run = [&] {
            xc_ev_[0].record_on(s);
            ps = pcg.solve(op, A.diag_inv.data(), G.data(), p.data(), run_opt);
            xc_ev_[1].record_on(s);
        };
        const auto blockj = [&] {
            xc_ev_[2].record_on(s);
            pb = pcg.solve(op, A.diag_inv.data(), G.data(), xc_x_.data(), bj);
            xc_ev_[3].record_on(s);
        };
        if (xc_count_ % 2 == 0) run(), blockj();   // the run's first on even crosschecked Newton steps (Task 15's launch order)
        else blockj(), run();
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        const double ms_run = GpuEvent::ms(xc_ev_[0], xc_ev_[1]), ms_bj = GpuEvent::ms(xc_ev_[2], xc_ev_[3]);
        const int order = GpuEvent::ms(xc_ev_[1], xc_ev_[2]) >= 0.0f ? 0 : 1;   // Task 9 (M3 (iv)): the order from the events
        // r = b - A x by the operator, rd = r'(D r) over the free, not held rows, against b'(D b)
        std::vector<real3> hb(static_cast<size_t>(n)), hx(static_cast<size_t>(n));
        std::vector<real> hD(size_t(9) * size_t(n));
        if (n > 0) {
            CS_CUDA_CHECK(cudaMemcpy(hb.data(), G.data(), sizeof(real3) * size_t(n), cudaMemcpyDeviceToHost));
            CS_CUDA_CHECK(cudaMemcpy(hD.data(), A.diag_inv.data(), sizeof(real) * 9 * size_t(n), cudaMemcpyDeviceToHost));
        }
        const auto weighted = [&](const std::vector<real3>& v, int i) {
            const real* d = hD.data() + 9 * size_t(i);
            const double a[3] = {double(v[size_t(i)].x), double(v[size_t(i)].y), double(v[size_t(i)].z)};
            double s2 = 0.0;
            for (int r = 0; r < 3; ++r) s2 += a[r] * (double(d[3 * r]) * a[0] + double(d[3 * r + 1]) * a[1] + double(d[3 * r + 2]) * a[2]);
            return s2;
        };
        const auto held_row = [&](int i) { return !held_host.empty() && held_host[size_t(i)] != 0; };
        double rd0 = 0.0;
        for (int i = 0; i < n; ++i)
            if (!held_row(i)) rd0 += weighted(hb, i);
        const auto ratio = [&](const real3* x) {
            if (n == 0) return 0.0;
            op.apply(x, xc_ax_.data(), 0, nullptr);
            CS_CUDA_CHECK(cudaMemcpy(hx.data(), xc_ax_.data(), sizeof(real3) * size_t(n), cudaMemcpyDeviceToHost));
            std::vector<real3> r(static_cast<size_t>(n));
            for (int i = 0; i < n; ++i)
                r[size_t(i)] = make_real3(hb[size_t(i)].x - hx[size_t(i)].x, hb[size_t(i)].y - hx[size_t(i)].y, hb[size_t(i)].z - hx[size_t(i)].z);
            double rd = 0.0;
            for (int i = 0; i < n; ++i)
                if (!held_row(i)) rd += weighted(r, i);
            return rd0 > 0.0 ? rd / rd0 : 0.0;
        };
        Stepper::FactorCrosscheckRow row{};
        row.solve = solve_in_step_;
        row.newton = newton_in_solve_;
        row.on_factor = ps.factor ? 1 : 0;
        row.factor_age = (ps.factor && active_) ? int(frame - active_->factor_step()) : -1;
        row.stale = (ps.factor && (rule_.pending() != RefactorRule::None || factor_->job_in_flight())) ? 1 : 0;
        row.iters_run = ps.iterations, row.iters_bj = pb.iterations;
        row.conv_run = ps.converged ? 1 : 0, row.conv_bj = pb.converged ? 1 : 0;
        row.ms_run = ms_run, row.ms_bj = ms_bj;
        row.rd_ratio_run = ratio(p.data());
        row.rd_ratio_bj = ratio(xc_x_.data());
        row.order = order;
        xc_rows_.push_back(row);
        ++xc_count_;
        xc_on_factor_ += row.on_factor;
        xc_it_run_ += ps.iterations, xc_it_bj_ += pb.iterations;
        xc_ms_run_ += ms_run, xc_ms_bj_ += ms_bj;
        return ps;
    }

    void set_shell_preconditioner(ShellPreconditioner pc) {
        if (solve_started_) throw std::logic_error("Stepper::set_shell_preconditioner: after the first solve (set it before)");
        factor_.reset();
        factor0_.reset();
        factor_path_ = sweep0_ = false;
        if (pc == ShellPreconditioner::BlockJacobi) return;
#ifndef CS_USE_DOUBLE
        throw std::logic_error("Stepper::set_shell_preconditioner: the factor path needs the double build (CS_USE_DOUBLE)");
#else
        const std::vector<int> hinges = bending ? bending->hinge_vertices_host() : std::vector<int>{};
        ShellFactor::Config cfg;
        cfg.nnz_cap = 8000000;   // spec 7.2's fallback
        cfg.max_wall_triangles = int(scene.cloth_triangles().size());
        cfg.trsv = factor_trsv_;   // S7 phase 2 Task 9: (b2) unless CS_FACTOR_TRSV=spsv (the run's), or a test's choice
        factor_ = std::make_unique<ShellFactor>(sb.n_free, pattern.h_row_ptr, pattern.h_col_idx, hinges, cfg);   // logs its symbolic line
        factor_path_ = factor_->usable();
        if (!factor_path_) return;   // over the cap: logged by the factor, block-Jacobi for the run
        Pcg::preload_factor_kernels();   // folds-t7.md F1
        // folds-t9.md M6 (Task 7's review): the operator's apply kernels too, which the fused block-Jacobi kernel never launches, so that
        // the swap step's first factor Newton step carries no module load (Task 6's lazy-loading finding)
        bsr_preload_spmv_kernels();
        ContactSystem::preload_spmv_kernels();
        BendingSystem::preload_spmv_kernels();
        WallTerm::preload_spmv_kernels();
        // P2-RA24's option, adopted by Task 8 (2026-10-28: E4's first 0.2 s, paired, T_r 8.860 and 8.855 ms a Newton step with it
        // against 10.090 and 10.072 without, a fall of 1.22 ms against the two runs' spread of 0.017 ms; sweep 0's iterations a Newton
        // step 3.66 -> 2.37) and hard-wired under the factor path: a second factor of the first's ordering, without K_wall, for the
        // solves with the wall term off. CS_FACTOR_SWEEP0=0 (read once) turns it off, for tests (Task 7's switch, now the off-switch)
        static const bool sweep0_off = [] {
            const char* e = std::getenv("CS_FACTOR_SWEEP0");
            return e != nullptr && std::strcmp(e, "0") == 0;
        }();
        if (!sweep0_off && wall) {
            cfg.ordering = int(factor_->report().used);
            factor0_ = std::make_unique<ShellFactor>(sb.n_free, pattern.h_row_ptr, pattern.h_col_idx, hinges, cfg);
            sweep0_ = factor0_->usable();
            log().info("shell factor: a second factor without K_wall for the solves with the wall term off (P2-RA24, adopted by Task 8){}",
                       sweep0_ ? "" : ": over the cap, not used");
        } else if (sweep0_off && wall) {
            log().warn("shell factor: CS_FACTOR_SWEEP0=0: no sweep-0 factor (the solves with the wall term off on the first factor)");
        }
#endif
    }

    std::string factor_crosscheck_text() const {
        if (xc_count_ == 0) return "";
        char b[320];
        std::snprintf(b, sizeof b, "factor crosscheck summary: %lld Newton steps (%lld on the factor); the run %lld iterations in %.3f ms, "
                      "block-Jacobi %lld in %.3f ms; T_r / T_j = %.4f", xc_count_, xc_on_factor_, xc_it_run_, xc_ms_run_, xc_it_bj_,
                      xc_ms_bj_, xc_ms_bj_ > 0.0 ? xc_ms_run_ / xc_ms_bj_ : 0.0);
        return b;
    }

    std::string factor_stats_text() const {
        if (!factor_) return "";
        const ShellFactor::Stats st = factor_->stats();
        std::vector<double> f = st.factorize_ms_each;
        std::sort(f.begin(), f.end());
        char b[400];
        std::snprintf(b, sizeof b, "shell factor: %lld jobs, %lld failures, %lld waits (%.1f ms); the worker's factorize %.1f / %.1f / %.1f ms "
                      "(min / median / max); %lld refactor requests by reason (first %lld, held %lld, iterations %lld, age %lld)",
                      st.jobs, st.failures, st.waits, st.wait_ms, f.empty() ? 0.0 : f.front(), f.empty() ? 0.0 : f[f.size() / 2],
                      f.empty() ? 0.0 : f.back(),
                      rule_.triggers(RefactorRule::First) + rule_.triggers(RefactorRule::HeldChanged) +
                          rule_.triggers(RefactorRule::Iterations) + rule_.triggers(RefactorRule::Age),
                      rule_.triggers(RefactorRule::First), rule_.triggers(RefactorRule::HeldChanged),
                      rule_.triggers(RefactorRule::Iterations), rule_.triggers(RefactorRule::Age));
        std::string out = b;
        if (factor0_) {   // P2-RA24's sweep-0 factor (Task 8): its own jobs and waits (the lag's reading, P2-RA8)
            const ShellFactor::Stats s0 = factor0_->stats();
            std::vector<double> f0 = s0.factorize_ms_each;
            std::sort(f0.begin(), f0.end());
            std::snprintf(b, sizeof b, "; the sweep-0 factor: %lld jobs, %lld failures, %lld waits (%.1f ms), its factorize %.1f / %.1f / %.1f ms",
                          s0.jobs, s0.failures, s0.waits, s0.wait_ms, f0.empty() ? 0.0 : f0.front(), f0.empty() ? 0.0 : f0[f0.size() / 2],
                          f0.empty() ? 0.0 : f0.back());
            out += b;
        }
        return out;
    }

    // test-only (S7 phase 2 Task 6): newton_step_host's statements up to assemble_matrix at the current x_hat (stepper.cu's
    // newton_step_host, without its stage timers; the legacy default stream), then A_P's ingredients as device pointers. The double
    // build only (the factor path needs CS_USE_DOUBLE, P2-RA15): a float build compiles a refusal instead, so that the static_assert
    // beside the casts below cannot break that build's stepper
#ifndef CS_USE_DOUBLE
    FactorSources debug_factor_sources() {
        throw std::logic_error("Stepper::debug_factor_sources: the shell factor's sources need the double build (CS_USE_DOUBLE)");
    }
#else
    FactorSources debug_factor_sources() {
        static_assert(std::is_same_v<real, double>, "the shell factor's sources are double (the factor path needs CS_USE_DOUBLE)");
        const int n = sb.n_free;
        if (contact) {
            contact->update_slack(sb.x_hat.data(), sb.x_anchor.data());
            contact->update_hessian(sb.x_hat.data());
        }
        fem_element_cache(sb, sb.x_hat.data(), cache, /*need_hessian=*/true);
        if (bending) bending->cache(sb.x_hat.data());
        gradient(sb.x_hat.data());
        if (held_ptr != nullptr) {
            k_mask_held<<<grid_for(n), kBlock>>>(n, held_ptr, G.data());
            CS_CUDA_KERNEL_CHECK();
        }
        assemble_matrix();
        return factor_sources();   // S7 phase 2 Task 7: the production sample's sources (take_samples) are the same statements
    }
#endif
};

// ---------------------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------------------
Stepper::Stepper(const Scene& scene) : impl_(new Impl(scene)) {}
Stepper::~Stepper() {
    // S7 S2: the device decisions' graph counts over the stepper's life, once (doc/aero-s7-measurements.md section 2.3 reads them)
    try {
        const NewtonSequence& q = impl_->seq_;
        if (impl_->newton_on_device_ && q.direct_runs() + q.replays() > 0)
            log().info("newton graph (S7 S2): {} direct runs, {} captures ({} refreshed by cudaGraphExecUpdate), {} replays; "
                       "captures with their updates or instantiations {:.1f} ms in all; host-driven fallback trials {} ({} after a "
                       "graph launch); refused captures {}",
                       q.direct_runs(), q.captures(), q.updates(), q.replays(), q.capture_ms(), q.host_fallback_trials(),
                       q.host_fallback_trials_after_graph(), q.capture_refusals());   // Task 14's review I-1, M-6
    } catch (...) {
    }
}

void Stepper::step() { impl_->step(); }
void Stepper::solve() { impl_->solve(); }
void Stepper::commit() { impl_->commit(); }
void Stepper::commit_enqueue() { impl_->commit_enqueue(); }
void Stepper::commit_finish() { impl_->commit_finish(); }
void Stepper::discard() { impl_->discard(); }
bool Stepper::step_open() const { return impl_->step_open; }
void Stepper::set_resolve_warm(bool warm) { impl_->resolve_warm = warm; }
void Stepper::set_resolve_from_iterate(bool on) { impl_->resolve_from_iterate = on; }
bool Stepper::resolve_from_iterate() const { return impl_->resolve_from_iterate; }
void Stepper::debug_save_solve_state() { impl_->debug_save_solve_state(); }
void Stepper::debug_restore_solve_state() { impl_->debug_restore_solve_state(); }
void Stepper::debug_cold_variant(ColdVariant v) { impl_->dbg_variant_ = v; }
double Stepper::debug_solve_energy() { return impl_->debug_solve_energy(); }
FactorSources Stepper::debug_factor_sources() { return impl_->debug_factor_sources(); }
std::vector<int> Stepper::debug_hinge_vertices() const {
    return impl_->bending ? impl_->bending->hinge_vertices_host() : std::vector<int>{};
}
void Stepper::set_step(double h) { impl_->set_step(h); }
void Stepper::set_time_based(bool on) {
    if (impl_->step_open)
        throw std::logic_error("Stepper::set_time_based: a step is open (commit() or discard() it first)");
    impl_->time_based = on;
    impl_->targets_key_.reset();   // S7 S7: the key's first part is t + h or the frame, whichever path is on
}
void Stepper::set_impulse(const real3* d_I) { impl_->set_impulse(d_I); }
void Stepper::enable_wall_term() {
    Impl& I = *impl_;
    if (I.wall) return;
    I.wall.reset(new WallTerm(I.sb.n_free, I.sb.n_vertices));
    I.wall->set_h(double(I.h));
    I.wall->set_arena(&I.arena_);   // S7 S8, S9: the scan of set_walls
}
WallTerm* Stepper::wall_term() { return impl_->wall.get(); }
int Stepper::frame() const { return impl_->frame; }
double Stepper::time() const { return impl_->sim_time; }
const StepStats& Stepper::last_stats() const { return impl_->stats; }
double Stepper::step_time_ms() const { return impl_->step_ms_; }
void Stepper::prepare_targets() { impl_->prepare_targets(); }
const real3* Stepper::device_targets() const { return impl_->sb.x_target.data(); }
const std::vector<int>& Stepper::held_host() const { return impl_->held_host; }

const real3* Stepper::device_x_prev() const { return impl_->sb.x_prev.data(); }
const real3* Stepper::device_x_solved() const {
    // The anchor holds the solved state of the open step after a completed solve. Otherwise x^n
    // is the array to read: the anchor equals it after commit() and discard() and at the start,
    // and is a mid-iteration state while a solve() that threw keeps the step open.
    const Impl& I = *impl_;
    return I.step_open && I.solved ? I.sb.x_anchor.data() : I.sb.x_prev.data();
}
const real3* Stepper::device_v() const { return impl_->sb.v.data(); }
const real* Stepper::device_mass() const { return impl_->sb.mass.data(); }
const int* Stepper::device_held() const { return impl_->held_ptr; }
int Stepper::n_free() const { return impl_->sb.n_free; }
int Stepper::n_vertices() const { return impl_->sb.n_vertices; }

ContactSystem* Stepper::contact_system() { return impl_->contact.get(); }
const Scene& Stepper::scene() const { return impl_->scene; }

int Stepper::debug_sweep_now(const real3* d_x, double& min_distance) {
    Impl& I = *impl_;
    if (!I.contact) throw std::logic_error("Stepper::debug_sweep_now: no contact system");
    I.contact->debug_sweep_async(d_x);   // throws before any CCD
    Impl::StepEnd& end = *I.h_end_.p;
    CS_CUDA_CHECK(cudaMemcpyAsync(&end.dcd_min_bits, I.contact->d_debug_min_bits(), sizeof(unsigned long long),
                                  cudaMemcpyDeviceToHost, 0));
    CS_CUDA_CHECK(cudaMemcpyAsync(&end.dcd_violations, I.contact->d_debug_violations(), sizeof(int), cudaMemcpyDeviceToHost, 0));
    CS_CUDA_CHECK(cudaStreamSynchronize(0));
    min_distance = sweep_distance(end.dcd_min_bits);
    return end.dcd_violations;
}
void Stepper::debug_inject_violation(int count, double distance) {
    Impl& I = *impl_;
    I.inject_pending_ = true;
    I.inject_count_ = count;
    I.inject_bits_ = sweep_bits(distance);
}
long long Stepper::last_violation_step() const { return impl_->last_violation_step_; }

void Stepper::set_newton_on_device(bool on) { impl_->newton_on_device_ = on; }
bool Stepper::newton_on_device() const { return impl_->newton_on_device_; }
void Stepper::set_cg_pipelined(bool on) { impl_->cg_pipelined_ = on; }
bool Stepper::cg_pipelined() const { return impl_->cg_pipelined_; }
void Stepper::debug_grow_between_replays() { impl_->debug_grow_armed_ = true; }
int Stepper::debug_grows() const { return impl_->debug_grows_; }
int Stepper::debug_grow_recaptures() const { return impl_->debug_grow_recaptures_; }
NewtonSequence& Stepper::newton_sequence() { return impl_->seq_; }
double Stepper::last_rms_v() const { return impl_->last_rms_v_; }
void Stepper::debug_poison_energy(bool on) { impl_->poison_ = on; }

// ---- S7 phase 2 Task 7 ----
void Stepper::set_shell_preconditioner(ShellPreconditioner p) { impl_->set_shell_preconditioner(p); }
void Stepper::set_solver_selectors_superseded(bool on) { impl_->selectors_superseded_ = on; }
int Stepper::factor_age() const { return impl_->factor_age_; }
const ShellFactor* Stepper::shell_factor() const { return impl_->factor_.get(); }
const RefactorRule* Stepper::refactor_rule() const { return impl_->factor_ ? &impl_->rule_ : nullptr; }
void Stepper::debug_factor_freeze(bool on) { impl_->factor_frozen_ = on; }
void Stepper::debug_factor_request() { impl_->rule_.request(RefactorRule::First, impl_->frame); }
void Stepper::debug_force_block_jacobi(bool on) { impl_->force_bj_ = on; }
std::vector<Stepper::FactorCrosscheckRow> Stepper::take_factor_crosscheck_rows() {
    std::vector<FactorCrosscheckRow> r;
    r.swap(impl_->xc_rows_);
    return r;
}
void Stepper::debug_factor_crosscheck(bool on) { impl_->xc_on_ = on; }
std::string Stepper::factor_crosscheck_text() const { return impl_->factor_crosscheck_text(); }
std::string Stepper::factor_stats_text() const { return impl_->factor_stats_text(); }

// ---- S7 phase 2 Task 9 (test-only) ----
void Stepper::debug_factor_trsv(int trsv) { impl_->factor_trsv_ = trsv; }
void Stepper::debug_factor_fail_next(int kind) {
    if (!impl_->factor_) throw std::logic_error("Stepper::debug_factor_fail_next: no factor (set_shell_preconditioner(Factor) first)");
    impl_->factor_->debug_fail_next(kind);
}
const ShellFactor* Stepper::sweep0_factor() const { return impl_->factor0_.get(); }
int Stepper::debug_last_solve_factor() const {
    const ShellFactor* a = impl_->active_;
    return a == nullptr ? 0 : a == impl_->factor_.get() ? 1 : 2;
}
void Stepper::debug_pcg_vectors(std::vector<real3>& r, std::vector<real3>& z, std::vector<real3>& p) const {
    impl_->pcg.debug_vectors(r, z, p);
}

void Stepper::positions(Eigen::Matrix3Xd& X) const {
    std::vector<real3> x;
    impl_->sb.download_positions(x);
    X.resize(3, int(x.size()));
    for (size_t i = 0; i < x.size(); ++i)
        X.col(int(i)) = Eigen::Vector3d(double(x[i].x), double(x[i].y), double(x[i].z));
}

void Stepper::velocities(Eigen::Matrix3Xd& V) const {
    std::vector<real3> v;
    impl_->sb.download_velocities(v);
    V.resize(3, int(v.size()));
    for (size_t i = 0; i < v.size(); ++i)
        V.col(int(i)) = Eigen::Vector3d(double(v[i].x), double(v[i].y), double(v[i].z));
}

double Stepper::incremental_potential() const { return impl_->model_energy(impl_->sb.x_hat.data()); }
double Stepper::elastic_energy() const {
    return double(fem_elastic_energy(impl_->sb, impl_->sb.x_hat.data(), impl_->scratch_r));
}

const std::vector<std::string>& step_stats_columns() {
    static const std::vector<std::string> cols = {
        "frame", "outer_iters", "inner_newton", "ls_halvings", "pcg_iters_total", "pcg_iters_avg",
        "pairs_pt", "pairs_ee", "pairs_ph", "candidates", "hits", "kept", "removed",
        "alpha_min", "alpha_mean", "beta_final", "mu", "stall_adaptations", "energy",
        "max_penetration", "time_ms", "ms_elem_cache", "ms_gradient", "ms_assemble", "ms_pcg",
        "ms_line_search", "ms_ccd", "ms_active_set", "ms_contact", "hit_cap", "gpu_mem_mb", "ccd_filtered", "outer_continued",
        "prescribed_hits"};
    return cols;
}

std::vector<double> step_stats_row(const StepStats& s) {
    auto ms = [&](const char* k) {
        auto it = s.stage_ms.find(k);
        return it == s.stage_ms.end() ? 0.0 : it->second;
    };
    return {double(s.frame), double(s.outer_iters), double(s.inner_newton), double(s.line_search_halvings),
            double(s.pcg_iters_total), s.pcg_iters_avg, double(s.pairs_pt), double(s.pairs_ee), double(s.pairs_ph),
            double(s.candidates), double(s.hits), double(s.kept), double(s.removed), s.alpha_min, s.alpha_mean,
            s.beta_final, s.mu, double(s.stall_adaptations), s.energy, s.max_penetration, s.time_ms,
            ms("elem_cache"), ms("gradient"), ms("assemble"), ms("pcg"), ms("line_search"), ms("ccd"),
            ms("active_set"), ms("contact"), s.hit_iteration_cap ? 1.0 : 0.0, s.gpu_mem_mb, double(s.ccd_filtered), double(s.outer_continued),
            double(s.prescribed_hits)};
}

}  // namespace cs
