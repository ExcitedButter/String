#pragma once
// A test air for the coupled step (S3 §4.1, §7; CM App. B, §4): an AirModel whose step energy is the quadratic
//
//     e_a(nu) = 1/2 (nu - s)^T A (nu - s)
//
// over a fixed list of walls, with A = diag(b_air) (the per-wall scalar model of CM App. B: e_a = 1/2 sum_f b_f (nu_f - s_f)^2)
// or a dense SPD added-mass matrix (the oracles of CM §14.3, §14.5). Every step reports the same walls. robin_solve solves
// min_nu e_a(nu) + 1/2 sum_f beta_f (nu_f - sigma_f)^2 exactly in double: (A + B) y = -A (sigma - s), J = B y, nu = sigma + y,
// so J = -A (nu - s) = C^T q and nu - sigma = J / beta as for the facade. commit(w_c) closes the walls at nu_c = w_c / tau
// (the beta -> infinity limit, CM §5.5): J_c = -A (nu_c - s). probe returns the row sums of A clamped at 0 (the heave mode's
// added mass of a flat plate, CM §7.6); warm_start_J the previous commit's J_c (the configured J0 at the first step).
//
// It checks the facade's call order (std::logic_error) and counts the calls, for the driver's tests. It reports every wall of its
// list at every step (the facade turns the crossings of a triangle whose vertices are all known into solid faces; the tests hold
// no whole triangle); dump and ledger_row write nothing. snapshot/restore/discard keep s, the warm start and the step count, with
// the facade's rules (S2 §4.9, §8): snapshot() only before begin_step, and (MockAirConfig::snapshot_after) only once the steps of
// the facade's flow-map ring have passed, refused before with the facade's std::logic_error; discard() only inside a step; restore()
// and discard() need a snapshot and go back one step at most (a second begin_step since the snapshot is refused); the snapshot
// stays, so that a redo can be discarded again. For the redo's tests the configuration can also shrink dx_band at chosen steps,
// take every wall away at chosen steps, scale each probe call's values, and make one Robin solve or one commit throw.
#include "couple/air_model.h"
#include <vector>

namespace couple {

struct MockAirConfig {
    std::vector<Wall> walls;            // the walls of every step, in this order; tau != 0 and area > 0
    std::vector<double> s;              // the free wall speed s_f (m/s); empty = 0
    std::vector<double> b_air;          // the scalar model's added mass per wall (kg), A = diag(b_air) ...
    std::vector<double> A;              // ... or a dense SPD added-mass matrix (kg), n_walls x n_walls row-major; exactly one is set
    std::vector<double> J0;             // the warm start of the first step (kg m/s); empty = 0
    bool carry_s = false;               // true: after every commit s <- nu_c (the air moves with the committed walls)
    double dt_cfl = 1.0;                // s: initial_dt_cfl() and every commit's dt_cfl ...
    std::vector<double> dt_cfl_by_step; // ... except the commit of step n < size(), which returns dt_cfl_by_step[n]
    double dx_band = 1.0;               // m: StepInfo.dx_band ...
    std::vector<double> dx_band_by_step; // ... except step n < size() (n the steps committed before its begin_step): dx_band_by_step[n]
    int snapshot_after = 0;             // snapshot() is refused before this many steps have committed (std::logic_error, the facade's
                                        // message): the facade's flow-map ring of flowmap_stride + 2 grids is full after
                                        // flowmap_stride + 1 steps (S2 §4.9); 0: never refused
    std::vector<double> probe_scale;    // the values of probe() call n (from 0, over the run) are scaled by probe_scale[n] (1 beyond)
    int fail_robin_solve = -1;          // robin_solve call n (from 0, over the run) throws std::runtime_error instead; -1: none
    int fail_commit = -1;               // commit call n (from 0, over the run) throws std::runtime_error before it changes anything
                                        // (the step stays open, as a commit that fails part way); -1: none
    std::vector<int> no_walls_at;       // the steps n (the steps committed before its begin_step) without walls, as a sheet whose
                                        // triangles are all held has none (solid faces): walls() and every per-wall call see none,
                                        // and the commit leaves the air's state as it is
    // S7 section 5.1, the step policy's inputs: max_boundary_speed(), floor_z() and driver_cfl() return these, dx_band() the
    // dx_band above (never a step's dx_band_by_step)
    double max_boundary_speed = 0, floor_z = 0, driver_cfl = 1.0;
    int trace_no_predecessor = 0, trace_shared_face = 0;   // StepInfo's at every step (S7 section 5.4's monitors)
};

class MockAir final : public AirModel {
public:
    explicit MockAir(MockAirConfig config);   // throws std::invalid_argument on an inconsistent configuration

    void set_sheet(const SheetMesh& mesh) override;
    double initial_dt_cfl() const override;
    using AirModel::begin_step;   // the three-argument call (h_band = h)
    StepInfo begin_step(double t, double h, const SheetState& at_tn, double h_band) override;   // S7 section 9.2: h_band unused
    WallList walls() const override;
    int components(Component* out, int max) const override;
    void robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info) override;
    void probe(double* m_a_out) override;
    void warm_start_J(double* J0_out) const override;
    int flowmap_phase() const override;
    CommitInfo commit(const double* w_c, double* J_c_out) override;
    void snapshot() override;
    void restore() override;
    void discard() override;
    void dump(const char* path) const override;
    void ledger_row(const char* csv_path) const override;
    double max_boundary_speed() const override { return cfg_.max_boundary_speed; }
    double floor_z() const override { return cfg_.floor_z; }
    double dx_band() const override { return cfg_.dx_band; }
    double driver_cfl() const override { return cfg_.driver_cfl; }

    // ---- for the tests ----
    int n_walls() const { return int(cfg_.walls.size()); }
    int committed_steps() const { return committed_; }
    int robin_solves() const { return robin_solves_; }   // the solves done (an injected failure is not one)
    int probes() const { return probes_; }
    int snapshots() const { return snapshots_; }                 // the snapshots taken ...
    int snapshot_refusals() const { return snapshot_refusals_; } // ... and the snapshot() calls refused before snapshot_after steps
    int discards() const { return discards_; }
    int restores() const { return restores_; }                   // restore() calls (a discard is not counted here)
    const std::vector<double>& s() const { return s_; }
    double last_t() const { return last_t_; }
    double last_h() const { return last_h_; }
    // the SheetState of the last begin_step, copied to the host (3 per vertex; 1 per vertex)
    const std::vector<double>& last_x() const { return last_x_; }
    const std::vector<double>& last_v() const { return last_v_; }
    const std::vector<uint8_t>& last_known() const { return last_known_; }

private:
    // y = A x (n_walls)
    void apply_A(const double* x, double* y) const;
    void require_open(const char* call) const;
    void restore_snapshot(const char* call);   // restore()'s and discard()'s common part
    int step_walls() const { return walls_off_ ? 0 : n_walls(); }   // the open (or last) step's walls

    MockAirConfig cfg_;
    int n_vertices_ = -1;           // of set_sheet
    std::vector<double> s_;         // the current free wall speed
    std::vector<double> J_prev_;    // the last commit's J_c (the warm start)
    bool open_ = false;             // between begin_step and commit/discard
    bool has_walls_ = false;        // walls() reports the walls: from begin_step until a discard or restore
    bool walls_off_ = false;        // the step has none (no_walls_at)
    bool probed_ = false;
    int committed_ = 0;
    int robin_solves_ = 0, robin_calls_ = 0, probes_ = 0, snapshots_ = 0, snapshot_refusals_ = 0, discards_ = 0, restores_ = 0;
    int commit_calls_ = 0;
    double last_t_ = 0, last_h_ = 0;
    std::vector<double> last_x_, last_v_;
    std::vector<uint8_t> last_known_;
    struct Saved {
        std::vector<double> s, J_prev;
        int committed = 0;
    };
    bool has_snapshot_ = false;
    int begin_steps_since_snapshot_ = 0;   // steps begun since the snapshot or the last restore (the facade restores one at most)
    Saved saved_;
};

}  // namespace couple
