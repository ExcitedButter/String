#pragma once
// The air of a coupled run (S3 §4.1, P7): FacadeAir, the AirModel over S2's facade air::Air (src/air/air_facade.h, S2 §8). A
// pass-through: AirModel's calls and plain structs mirror the facade's field for field (air_model.h), so every call forwards with
// its arguments, the structs are copied member by member (the static_asserts in facade_air.cu stop the build when one side gains
// a field the other lacks), and nothing is translated: SI units and the per-wall host arrays on both sides, the sheet's device
// arrays (the driver's SheetState: x^n, v, known over the shell's vertices) handed on as they are, and the facade's exceptions
// (std::logic_error for the call order, std::invalid_argument, std::runtime_error, nlohmann's json exceptions for a scene text
// that is not JSON) passed through unchanged. walls() and components() copy the facade's arrays into the adapter, so the
// WallList it returns points into the adapter until the next walls() call (the facade's own list: until the next begin_step,
// discard or restore). discard() is the facade's: the air goes back to the snapshot taken before the step's begin_step (the
// redo policy that decides when is S3 Task 7's). The adapter owns no pinned host buffers (S3 §4.1 sketched them): the facade
// reads and writes the per-wall host arrays on the host and uploads copies of its own, so a staging buffer here would only add
// a copy per call.
//
// This header includes nothing of src/air, so that a consumer of aero_couple (which links air_facade PRIVATE) needs no air
// include directory; facade_air.cu is the one translation unit of aero_couple that includes air_facade.h, and it includes no
// Cirrus header (DS §7).
#include "couple/air_model.h"
#include <memory>
#include <string>
#include <vector>

namespace air {
class Air;
}

namespace couple {

class FacadeAir final : public AirModel {
public:
    // air::Air built from S2's box scene as JSON text ("driver", "scene" with "test": "box", "simulator"; no scene.box.sheets:
    // the sheet comes through set_sheet): cs::SceneDesc::air->json_text. Throws what air::Air's constructor throws.
    explicit FacadeAir(const std::string& scene_json);
    ~FacadeAir() override;
    FacadeAir(const FacadeAir&) = delete;
    FacadeAir& operator=(const FacadeAir&) = delete;

    void set_sheet(const SheetMesh& mesh) override;
    double initial_dt_cfl() const override;
    using AirModel::begin_step;   // the three-argument call (h_band = h)
    StepInfo begin_step(double t, double h, const SheetState& at_tn, double h_band) override;   // S7 section 9.2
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
    void flush_ledger() override;             // S7 A14
    void set_sync_timers(bool on) override;   // S7 P5
    void set_cg_graph(bool on) override;      // S7 A4
    void set_probe_tol(double tol) override;   // S7 phase 2 Task 5
    void set_multigrid(int level_iters, int cycle, int coarsest_iters) override;   // S7 phase 2 Task 4
    void set_probe_stream(bool on) override;   // S7 phase 2 Task 5b
    void join_probe_device() override;         // S7 phase 2 Task 5b
    void set_labelling_graph(bool on) override;   // S7 Task 10 (Task 9's review M-5)
    double max_boundary_speed() const override;
    double floor_z() const override;
    double dx_band() const override;
    double driver_cfl() const override;
    // S7 section 9.2, P-R19, P-R22 (the plan's Task 10): the facade's device calls, forwarded; the device pointers of the facade's structs
    // passed as this side's (the layouts asserted equal in facade_air.cu)
    DeviceWallList walls_device() const override;
    void robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm) override;
    void warm_start_J_device(double* d_J0) const override;
    void probe_device(double* d_m_a) override;
    // S7 phase 2 Task 3 (spec 7.3 (i), (ii)): the warm start's and the device tolerance's calls, forwarded
    void robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm) override;
    void set_robin_warm(bool on) override;
    void robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters) override;
    int record_warm_solves(const void* host_record) const override;
    const void* step_record_device() const override;
    size_t step_record_bytes() const override;
    const RobinSweepWords* robin_sweep_words_device() const override;
    int record_solves(const void* host_record, SolveInfo* out, int cap) const override;
    StepLimitCounts step_limit_counts() const override;   // S7 A15 (the plan's Task 11)
    // S7 D1, P-R19 (the plan's Task 16): the facade's commit_device and finish_step, forwarded
    void commit_device(const double* d_w_c, double* d_J_c) override;
    CommitInfo finish_step(const void* host_record) override;

private:
    std::unique_ptr<air::Air> air_;
    mutable std::vector<Wall> walls_;   // the copy walls() returns
};

}  // namespace couple
