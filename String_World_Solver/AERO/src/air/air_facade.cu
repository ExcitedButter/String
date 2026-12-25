// air::Air (air_facade.h; doc/aero-s2-spec.md section 8, P15): the Impl holds one air::AirSolver and every call forwards to it.
// AirSolver checks the call order of S2 section 8 (a failed begin_step's refusal of every call but discard and restore among them)
// and the arrays it is given; the facade adds the checks AirSolver leaves to it: the scene's text parsed and its "sheets" refused;
// the sheet state's device pointers checked before begin_step (AirSolver checks them once the step has begun, where a null one
// would leave a failed step); the null host pointers AirSolver would dereference (the scene's text, the paths, the components'
// output). Every forwarded call runs through Forward, which rethrows Cirrus's errors, a thrown std::string, as
// std::runtime_error: S3 catches std::exception. The one translation unit of the target air_facade, the only one that includes
// both air_facade.h and air_solver.h; it includes no Cirrus header either.
#include "air_facade.h"
#include "air_solver.h"
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace air {

struct Air::Impl {
    explicit Impl(const nlohmann::json& scene) : solver(scene) {}
    AirSolver solver;
};

namespace {

// f(), with Cirrus's errors (common/Common.h: Error() and Assert throw their message as a std::string, as the scene's parser does
// for an unknown key) rethrown as std::runtime_error with the same message; every other exception passes unchanged
// (std::logic_error and std::invalid_argument, the solver's std::runtime_error, json's exceptions)
template <class F>
auto Forward(F&& f) {
    try {
        return f();
    } catch (const std::string& message) {
        throw std::runtime_error(message);
    }
}

// the scene's JSON from its text (a parse error is a json exception, a scene error); "sheets" refused: S3's sheet comes through
// set_sheet (S2 section 4.12), and a scene sheet would make set_sheet throw
nlohmann::json ParseScene(const SceneDesc& desc) {
    if (desc.json_text == nullptr) throw std::invalid_argument("air::Air: SceneDesc::json_text is null");
    nlohmann::json scene = nlohmann::json::parse(desc.json_text);
    // (contains is false on a value that is not an object: the scene's own parser reports a malformed scene)
    if (scene.contains("scene") && scene.at("scene").contains("box") && scene.at("scene").at("box").contains("sheets"))
        throw std::invalid_argument("air::Air: the scene has scene.box.sheets: the facade's sheet comes through set_sheet (S2 section 8)");
    return scene;
}

}  // namespace

Air::Air(const SceneDesc& desc) : impl_(Forward([&] { return new Impl(ParseScene(desc)); })) {}

Air::~Air() { delete impl_; }

void Air::set_sheet(const SheetMesh& mesh) {
    Forward([&] { impl_->solver.set_sheet(mesh.n_vertices, mesh.n_triangles, mesh.triangles); });
}

double Air::initial_dt_cfl() const {
    return Forward([&] { return impl_->solver.initial_dt_cfl(); });
}

double Air::max_boundary_speed() const {
    return Forward([&] { return impl_->solver.max_boundary_speed(); });
}

double Air::floor_z() const {
    return Forward([&] { return impl_->solver.layer_top_z(); });   // S7 section 5.1: the bottom coarse cell's top, open sides too
}

double Air::dx_band() const {
    return Forward([&] { return impl_->solver.dx_band(); });
}

double Air::driver_cfl() const {
    return Forward([&] { return impl_->solver.driver_cfl(); });
}

StepInfo Air::begin_step(double t, double h, const SheetState& at_tn) { return begin_step(t, h, at_tn, h); }

StepInfo Air::begin_step(double t, double h, const SheetState& at_tn, double h_band) {
    (void)h_band;   // S7 section 9.2: the band's motion horizon, unused in phase 1 (the band moves over h)
    if (at_tn.d_x == nullptr || at_tn.d_v == nullptr || at_tn.d_known == nullptr)
        throw std::invalid_argument("air::Air::begin_step: the sheet state's d_x, d_v and d_known (device arrays) must all be given; no step began");
    return Forward([&] { return impl_->solver.begin_step(t, h, at_tn.d_x, at_tn.d_v, at_tn.d_known); });
}

WallList Air::walls() const {
    return Forward([&] { return impl_->solver.walls(); });
}

int Air::components(Component* out, int max) const {
    if (out == nullptr && max > 0) throw std::invalid_argument("air::Air::components: out is null and max > 0");
    return Forward([&] { return impl_->solver.components(out, max); });
}

void Air::robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info) {
    Forward([&] { impl_->solver.robin_solve(sigma_tilde, beta, J_out, nu_out, info); });
}

void Air::probe(double* m_a_out) {
    Forward([&] { impl_->solver.probe(m_a_out); });   // S2 section 8 returns nothing: the ProbeInfo's sums are in the ledger row
}

void Air::warm_start_J(double* J0_out) const {
    Forward([&] { impl_->solver.warm_start_J(J0_out); });
}

int Air::flowmap_phase() const {
    return Forward([&] { return impl_->solver.flowmap_phase(); });
}

CommitInfo Air::commit(const double* w_c, double* J_c_out) {
    return Forward([&] { return impl_->solver.commit(w_c, J_c_out); });
}

void Air::snapshot() {
    Forward([&] { impl_->solver.snapshot(); });
}

void Air::restore() {
    Forward([&] { impl_->solver.restore(); });
}

void Air::discard() {
    Forward([&] { impl_->solver.discard(); });
}

void Air::dump(const char* path) const {
    if (path == nullptr) throw std::invalid_argument("air::Air::dump: path is null");
    Forward([&] { impl_->solver.dump(path); });   // format 0: the scene's dump_format
}

void Air::ledger_row(const char* csv_path) const {
    if (csv_path == nullptr) throw std::invalid_argument("air::Air::ledger_row: csv_path is null");
    Forward([&] { impl_->solver.ledger_row(csv_path); });
}

void Air::flush_ledger() {
    Forward([&] { impl_->solver.flush_ledger(); });
}

void Air::set_sync_timers(bool on) {
    Forward([&] { impl_->solver.set_sync_timers(on); });
}

void Air::set_cg_graph(bool on) {
    Forward([&] { impl_->solver.set_cg_graph(on); });
}

void Air::set_probe_tol(double tol) { Forward([&] { impl_->solver.set_probe_tol(tol); }); }

void Air::set_multigrid(int level_iters, int cycle, int coarsest_iters) {   // S7 phase 2 Task 4
    Forward([&] { impl_->solver.set_multigrid(level_iters, cycle, coarsest_iters); });
}

void Air::set_labelling_graph(bool on) {
    Forward([&] { impl_->solver.set_labelling_graph(on); });
}

DeviceWallList Air::walls_device() const {
    return Forward([&] { return impl_->solver.walls_device(); });
}

void Air::robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm) {
    Forward([&] { impl_->solver.robin_solve_device(d_sigma, d_beta, d_J, d_nu, tol, warm); });
}

void Air::warm_start_J_device(double* d_J0) const {
    Forward([&] { impl_->solver.warm_start_J_device(d_J0); });
}

void Air::probe_device(double* d_m_a) {
    Forward([&] { impl_->solver.probe_device(d_m_a); });
}

// S7 phase 2 Task 3 (spec 7.3 (i), (ii))
void Air::robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm) {
    Forward([&] { impl_->solver.robin_solve_device_at(d_sigma, d_beta, d_J, d_nu, d_tol, warm); });
}

void Air::set_robin_warm(bool on) { Forward([&] { impl_->solver.set_robin_warm(on); }); }

void Air::robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters) {
    Forward([&] { impl_->solver.robin_reference_device(d_sigma, d_beta, d_nu_ref, d_iters); });
}

int Air::record_warm_solves(const void* host_record) const {
    return Forward([&] { return impl_->solver.record_warm_solves(host_record); });
}

void Air::set_probe_stream(bool on) { Forward([&] { impl_->solver.set_probe_stream(on); }); }   // S7 phase 2 Task 5b

void Air::join_probe_device() { Forward([&] { impl_->solver.join_probe_device(); }); }

const void* Air::step_record_device() const {
    return Forward([&] { return impl_->solver.step_record_device(); });
}

std::size_t Air::step_record_bytes() const {
    return Forward([&] { return impl_->solver.step_record_bytes(); });
}

const RobinSweepWords* Air::robin_sweep_words_device() const {
    return Forward([&] { return impl_->solver.robin_sweep_words_device(); });
}

void Air::commit_device(const double* d_w_c, double* d_J_c) {
    Forward([&] { impl_->solver.commit_device(d_w_c, d_J_c); });
}

CommitInfo Air::finish_step(const void* host_record) {
    return Forward([&] { return impl_->solver.finish_step(host_record); });
}

int Air::record_solves(const void* host_record, SolveInfo* out, int cap) const {
    return Forward([&] { return impl_->solver.record_solves(host_record, out, cap); });
}

StepLimitCounts Air::step_limit_counts() const {   // S7 A15 (Task 11)
    return Forward([&] { return impl_->solver.step_limit_counts(); });
}

}  // namespace air
