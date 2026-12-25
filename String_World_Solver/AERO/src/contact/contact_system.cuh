#pragma once
// The contact stage (doc/al-ipc-implementation-spec.md §4.4-4.5, §6.2, §6.3, §6.5, §6.8-6.10;
// math spec §4-§5, §8-§10, §13). Owns the active set C, the candidate/hit buffers, the
// per-outer-iteration precompute (incidence CSR, vp_grad, contact diagonal) and the friction
// snapshot. The stepper calls it in the order of math spec §6; every method launches on the
// default stream and checks errors.
//
// Pair layout (SoA, capacity-managed, permanently sorted by `key`):
//   type 0 = PT (p, t0, t1, t2), 1 = EE (a0, a1, b0, b1), 2 = PH (p, -, -, -; plane id in
//   `plane`). Gradient blocks are stored per vertex slot (4 x real3). Prescribed slots carry
//   their gradient too (needed for c_i) but never receive matrix/gradient contributions.
#include "core/typedef.cuh"
#include "contact/contact_spmv_view.cuh"
#include "core/device_buffer.cuh"
#include "gpu/scene_buffers.cuh"
#include "libculbvh/stacklessbvh_lite.cuh"
#include "scene/scene_desc.h"
#include <memory>
#include <vector>

namespace cs {

class DeviceArena;   // core/device_arena.cuh

struct ContactParams {
    real d_hat = real(1e-3);            // δ̂ (adapted by the stall rule)
    real mu = real(0);                  // AL penalty stiffness (per step)
    real gamma_factor = real(0.9);      // Γ
    int remove_after = 44;              // n_i above which a pair is dropped (γ < γ_min)
    real accd_s = real(0.1);
    int accd_max_iter = 100;
    real toi_tie_tol = real(1e-6);
    bool toi_filter_all = false;        // MS §9: false = paper (new hits only), true = fork
    // MS §16. exclude_one_ring is not implemented (scene_desc rejects true). drop_parallel_ee
    // drops edge-edge pairs whose edges are within parallel_ee_eps of parallel, both when a hit
    // would admit them and when a member pair becomes parallel (it is then made inert until the
    // decay removes it): a folded sheet's parallel edge pairs have no separating direction and
    // lock the outer loop; their contact is carried by the point-triangle pairs (M12).
    bool exclude_one_ring = false;
    bool drop_parallel_ee = false;
    real parallel_ee_eps = real(1e-3);   // |ea x eb|^2 < eps |ea|^2 |eb|^2
    real rebuild_quality_ratio = real(1.5);
    bool friction_enable = true;
    real eps_v = real(1e-3);
    bool friction_normal_force_lambda = false; // false = paper (MS §13), true = λ_i
};

struct CcdResult {
    double alpha = 1.0;      // step bound (min over hits and the inversion guard supplied by the caller)
    long long candidates = 0;  // broad-phase pairs after leaf-side admissibility (64-bit: see StepStats)
    int hits = 0;            // ACCD hits (t < 1) not already in C
    int kept = 0;            // hits admitted by the earliest-impact filter
    int removed = 0;         // pairs removed by decay
    int filtered_passes = 0; // CCD passes repeated with the tie filter at report time (hit storage cap)
    long long prescribed_hits = 0; // hits between prescribed-only primitives: counted, never admitted (IS §5.x diagnostic)
    int n_pt = 0, n_ee = 0, n_ph = 0; // |C| by type after the update
    double rider = 0.0;      // S7 phase 2 Task 11: *d_rider read with the CCD's status copy (0 without one)
};

class ContactSystem {
public:
    ContactSystem(const SceneBuffers& sb, const Scene& scene, const ContactDesc& desc);
    ~ContactSystem();
    ContactSystem(const ContactSystem&) = delete;
    ContactSystem& operator=(const ContactSystem&) = delete;

    ContactParams& params();
    const ContactParams& params() const;

    // S7 S9, P1: the stepper's arena (core/device_arena.cuh), set at its construction. The incidence builds' scans take their
    // temporary storage from it (thrust::cuda::par_nosync) and the stepper resets it once per step; without one (the system
    // used on its own) the scan is the synchronous thrust::device one.
    void set_arena(DeviceArena* arena);

    // ---- per step ------------------------------------------------------------------------
    // Called after the stepper set x_anchor = x_prev and x_hat (prescribed = targets), with the
    // step's μ. With take_snapshot (every step(), and the first solve() of a step): takes the
    // friction snapshot (MS §13) from the carried-over active set at the anchor and rebuilds the
    // trees' structure from the first sweep [x_anchor, x_hat]. Without it (a later solve() of the
    // same step, S3 §3.3): sets μ and refits the trees only; the fr_* arrays stay the step's, so
    // every solve of a step sees the same friction problem (CM §6.3).
    void begin_step(const real3* x_anchor, const real3* x_hat, real mu, bool take_snapshot);

    // ---- per outer iteration -------------------------------------------------------------
    // MS §5.1 line 6.1: (g_i, ∇d_i) at the anchor for every pair; then the per-outer-iteration
    // precompute (§6.5): incidence CSR, vp_grad, c_i = γ_i μ, contact diagonal blocks.
    void linearize(const real3* x_anchor);

    // ---- per Newton step -----------------------------------------------------------------
    // MS §7 first lines: s_i and the folded gap at the current x_hat. The slack is frozen for
    // the whole Newton step, line search included (MS §5.5), so call this once per step.
    // S7 P3: update_slack, update_hessian, add_gradient and energy_to launch on `stream` (the PCG's under s7's device decisions;
    // 0, the legacy default stream, for every other caller).
    void update_slack(const real3* x_hat, const real3* x_anchor, cudaStream_t stream = 0);
    // Rebuilds the preconditioner diagonal (contact, plus the re-projected friction Hessian).
    // Also once per Newton step, before assembling.
    void update_hessian(const real3* x_hat, cudaStream_t stream = 0);
    // G_v += contact gradient (folded gap model) for free vertices.
    void add_gradient(const real3* x_hat, const real3* x_anchor, real3* G, cudaStream_t stream = 0);
    // 9 per free vertex, row-major: Σ γ_i μ (∇d_i)_v (∇d_i)_v^T (+ friction), valid after linearize().
    const real* diagonal_blocks() const;
    // y += H_contact x (two-pass rank-one product) and y += H_friction x.
    // Kernels launch on `stream`; `skip` is the PCG graph's early-exit flag (may be null).
    void spmv_add(const real3* x_in, real3* y, cudaStream_t stream = 0, const int* skip = nullptr) const;
    // S7 phase 2 Task 9 (folds-t9.md M6): spmv_add's four kernels loaded now (cudaFuncGetAttributes: CUDA's lazy module loading would
    // load each at its first launch, which waits for the running work); the factor path calls it where it loads its own kernels
    static void preload_spmv_kernels();
    // POD view of the SpMV data for the fused CG kernel (IS §12.3 item 14); valid until the next merge/linearize.
    struct ContactSpmvView spmv_view() const;
    // Σ_i 1/2 γ_i μ (g̃_i + ∇d_i^T (x̂ - x))^2 with the frozen slack, plus the friction potential.
    double energy(const real3* x_hat, const real3* x_anchor);
    // The pair and friction sums written to two device doubles, no host synchronisation.
    void energy_to(const real3* x_hat, const real3* x_anchor, double* d_pairs, double* d_friction, cudaStream_t stream = 0);

    // ---- after the subproblem ------------------------------------------------------------
    // MS §8 at the final x_hat.
    void update_multipliers(const real3* x_hat, const real3* x_anchor);
    // MS §9-§10: refit trees (or rebuild on the quality trigger), sweep [x_anchor, x_hat],
    // ACCD, earliest-impact filter, merge into C, decay removal. `alpha_cap` is the caller's
    // inversion-guard bound (1 if none). Returns alpha and the counts.
    // S7 phase 2 Task 11: d_rider, a device double the caller wrote on the legacy stream before the call (null: none), is read once
    // with the status (CcdResult::rider), no synchronisation of its own (the outer loop's RMS sum rides it)
    CcdResult ccd_and_update(const real3* x_anchor, const real3* x_hat, double alpha_cap, const double* d_rider = nullptr);

    // Stall rule support (MS §11.2): change δ̂ and μ; the caller must call linearize() again.
    void set_d_hat(real d_hat);
    void set_mu(real mu);

    // ---- re-solvable step (S3 §3.3, P2) --------------------------------------------------
    // Saves the active set's contents: |C| and its counts by type; per pair the key, type,
    // vertex indices, thickness sum, multiplier and inactivity counter. The contents are copied,
    // not the buffers (ActiveSetUnion::unite swaps them). d_hat and μ are the stepper's to save.
    // The stepper calls it at the first solve() of a step. Two slots (S7 phase 2 Task 1): slot 0 is
    // the step's saved set (Stepper's save_step_start and discard, unchanged); slot 1 is test-only
    // (the sweep crosscheck's, Stepper::debug_save_solve_state), and save_set(1) never touches
    // slot 0. A slot outside {0, 1} throws std::out_of_range.
    void save_set(int slot = 0);
    // Puts the saved contents back and sizes the per-pair scratch for them. The linearization,
    // the incidence and the friction snapshot are derived data and are not restored: the caller
    // calls linearize() before anything reads them, and begin_step(..., true) retakes the
    // snapshot. Throws std::logic_error when the slot holds nothing; any number of times per save.
    void restore_set(int slot = 0);
    // The vertex ids of the active set's pairs, global, sorted, each once: the four vertices of a
    // PT or EE pair, the point of a PH or PS pair (S3 §3.5; the contact-aware β rule R4).
    void active_pair_vertices(std::vector<int>& out) const;
    // S7 D1 (the plan's Task 16): the same pairs on the device, for the coupled driver's R4 flags without a download: the count
    // (host), each pair's type (0 PT, 1 EE: the four vertices of idx; 2 PH, 3 PS: idx.x, the point) and vertex ids, valid until the
    // active set changes (the next solve)
    struct DevicePairVertices {
        int n_pairs = 0;
        const unsigned char* type = nullptr;
        const int4* idx = nullptr;
    };
    DevicePairVertices d_active_pair_vertices() const;

    int n_pairs() const;
    // |C| by type: PT, EE, and PH + PS together (as the merge counts them).
    void pair_counts(int& n_pt, int& n_ee, int& n_ph) const;
    int n_free() const;
    bool has_friction_pairs() const;
    // Test/debug: the friction snapshot (MS §13) of the current step, written only by
    // begin_step(..., true): n_fr pairs, device arrays idx (n_fr), weight (n_fr), basis (2 n_fr),
    // force (n_fr). Read only; valid until the next begin_step(..., true).
    struct FrictionSnapshotView {
        int n_fr = 0;
        const int4* idx = nullptr;
        const real4* weight = nullptr;
        const real3* basis = nullptr;
        const real* force = nullptr;
    };
    FrictionSnapshotView friction_snapshot_view() const;

    // Debug: exact minimum unsigned distance over all candidate pairs at x (DCD sweep), and the
    // number of pairs with d < ξ. Expensive; 83a5db6's synchronous sweep, kept as the reference of the asynchronous one
    // (P-R11; tests only since S7 S6). Leaves the CCD's chunk length as it found it.
    double debug_min_distance(const real3* x, int& n_violations);
    // S7 S6: the same sweep without a synchronisation (Stepper::commit's, logging.debug_check_penetration): the minimum distance
    // and the violations at x into the device words below, from the last CCD's pt ranges (the same boxes and tree, so the same
    // candidates, and none of its ranges overflows): nothing is read back. Throws std::logic_error before any CCD.
    // Unlike 83a5db6's sweep it does not double the CCD's chunk length: after an overflow (the chunk below the query count;
    // never in the committed scenes at their sizes) the chunk grows back by the CCD's own doubling alone. The hit set, the
    // candidates and the states do not depend on the chunking; only the `hits` statistic of an overflowing scene may differ.
    void debug_sweep_async(const real3* x);
    // Its words: d2bits(distance + 1) of the minimum (the bits of 1e30 without a candidate; read by the stepper's step-end
    // readback, as debug_min_distance decodes them), and the violation count. Written by the sweep on the default stream.
    const unsigned long long* d_debug_min_bits() const;
    const int* d_debug_violations() const;
    // Debug/test: cap of the CCD hit storage in entries (IS §12.3 item 15); passes past it are
    // repeated with the tie filter at report time. Default 4 M.
    void debug_set_hit_capacity(int entries);
    // Test-only (S7 S5, test_debug_sweep_async; nothing in the solver calls them): the broad phase's raw buffer entries a chunk
    // may fill before it counts as overflowed and is redone in halves (default and maximum 16 M), so that a small scene takes
    // the overflow's path; the passes' current chunk lengths (query objects; 0 before the first pass), which an overflow
    // halves; and the CCD calls so far that read their passes with the status (S5) and per pass (CS_CCD_PASS_READBACK=1), and
    // the status path's passes that overflowed (the rare path that downloads the pass's counts).
    void debug_set_raw_capacity(int entries);
    void debug_chunk_lengths(int& pt, int& ee) const;
    void debug_ccd_paths(long long& status_path, long long& per_pass_path, long long& overflowed_passes) const;

    struct Impl;
    Impl& impl() { return *impl_; }

private:
    std::unique_ptr<Impl> impl_;
};

}  // namespace cs
