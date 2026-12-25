// facade_air.cu - the AirModel over S2's facade air::Air; see facade_air.h. The one translation unit of aero_couple that includes
// air_facade.h (and through it air_types.h, the standard library only: no Cirrus header, DS §7).
#include "couple/facade_air.h"
#include "air/air_facade.h"
#include <algorithm>
#include <cstddef>
#include <vector>

namespace couple {

namespace {

// ---- the mirror (air_model.h against air_types.h) ----
// Each pair has the same size, and a structured binding names every member of both sides: a member added to, or taken from,
// either side without the other stops the build here, before the member-by-member copies below could drop it.
static_assert(sizeof(SheetMesh) == sizeof(air::SheetMesh) && sizeof(SheetState) == sizeof(air::SheetState));
static_assert(sizeof(Wall) == sizeof(air::Wall) && sizeof(WallList) == sizeof(air::WallList));
static_assert(sizeof(Component) == sizeof(air::Component) && sizeof(SolveInfo) == sizeof(air::SolveInfo));
static_assert(sizeof(StepInfo) == sizeof(air::StepInfo) && sizeof(CommitInfo) == sizeof(air::CommitInfo));

[[maybe_unused]] void mirror_member_counts(const SheetMesh& m, const air::SheetMesh& am, const SheetState& s, const air::SheetState& as,
                                           const Wall& w, const air::Wall& aw, const WallList& l, const air::WallList& al,
                                           const Component& c, const air::Component& ac, const SolveInfo& i, const air::SolveInfo& ai,
                                           const StepInfo& t, const air::StepInfo& at, const CommitInfo& k, const air::CommitInfo& ak) {
    [[maybe_unused]] const auto& [m0, m1, m2] = m;
    [[maybe_unused]] const auto& [am0, am1, am2] = am;
    [[maybe_unused]] const auto& [s0, s1, s2] = s;
    [[maybe_unused]] const auto& [as0, as1, as2] = as;
    [[maybe_unused]] const auto& [w0, w1, w2, w3, w4, w5, w6, w7] = w;
    [[maybe_unused]] const auto& [aw0, aw1, aw2, aw3, aw4, aw5, aw6, aw7] = aw;
    [[maybe_unused]] const auto& [l0, l1] = l;
    [[maybe_unused]] const auto& [al0, al1] = al;
    [[maybe_unused]] const auto& [c0, c1, c2, c3, c4, c5] = c;
    [[maybe_unused]] const auto& [ac0, ac1, ac2, ac3, ac4, ac5] = ac;
    [[maybe_unused]] const auto& [i0, i1, i2] = i;
    [[maybe_unused]] const auto& [ai0, ai1, ai2] = ai;
    [[maybe_unused]] const auto& [t0, t1, t2, t3, t4, t5, t6, t7, t8, t9, t10, t11, t12, t13, t14, t15] = t;
    [[maybe_unused]] const auto& [at0, at1, at2, at3, at4, at5, at6, at7, at8, at9, at10, at11, at12, at13, at14, at15] = at;
    [[maybe_unused]] const auto& [k0, k1, k2, k3] = k;
    [[maybe_unused]] const auto& [ak0, ak1, ak2, ak3] = ak;
}

// S7 section 9.2, P-R19 (the plan's Task 10): the device calls pass device pointers to the facade's structs as this side's (the walls on
// the device, the sweep words; Task 16 copies the record by size), so these layouts must be equal byte for byte: the sizes and every
// member's offset of Wall, DeviceWallList, SolveSlot and RobinSweepWords on both sides, and their member counts
static_assert(sizeof(DeviceWallList) == sizeof(air::DeviceWallList) && sizeof(SolveSlot) == sizeof(air::SolveSlot) &&
              sizeof(RobinSweepWords) == sizeof(air::RobinSweepWords));
static_assert(offsetof(Wall, tile) == offsetof(air::Wall, tile) && offsetof(Wall, cell) == offsetof(air::Wall, cell) &&
              offsetof(Wall, axis) == offsetof(air::Wall, axis) && offsetof(Wall, triangle) == offsetof(air::Wall, triangle) &&
              offsetof(Wall, b) == offsetof(air::Wall, b) && offsetof(Wall, tau) == offsetof(air::Wall, tau) &&
              offsetof(Wall, area) == offsetof(air::Wall, area) && offsetof(Wall, pocket_side) == offsetof(air::Wall, pocket_side));
static_assert(offsetof(DeviceWallList, n) == offsetof(air::DeviceWallList, n) && offsetof(DeviceWallList, d_walls) == offsetof(air::DeviceWallList, d_walls));
static_assert(offsetof(SolveSlot, iters) == offsetof(air::SolveSlot, iters) && offsetof(SolveSlot, converged) == offsetof(air::SolveSlot, converged) &&
              offsetof(SolveSlot, residual) == offsetof(air::SolveSlot, residual));
static_assert(offsetof(RobinSweepWords, solve) == offsetof(air::RobinSweepWords, solve) &&
              offsetof(RobinSweepWords, nu_bad_wall) == offsetof(air::RobinSweepWords, nu_bad_wall) &&
              offsetof(RobinSweepWords, pad) == offsetof(air::RobinSweepWords, pad) &&
              offsetof(RobinSweepWords, nu_bad) == offsetof(air::RobinSweepWords, nu_bad));

// S7 A15 (the plan's Task 11): StepLimitCounts is copied member by member (from_air below); its size, every member's offset and its member
// count asserted equal on both sides as the device structs' are
static_assert(sizeof(StepLimitCounts) == sizeof(air::StepLimitCounts));
static_assert(offsetof(StepLimitCounts, particles_erased_level) == offsetof(air::StepLimitCounts, particles_erased_level) &&
              offsetof(StepLimitCounts, particles_erased_outside) == offsetof(air::StepLimitCounts, particles_erased_outside) &&
              offsetof(StepLimitCounts, particles_removed_at_walls) == offsetof(air::StepLimitCounts, particles_removed_at_walls) &&
              offsetof(StepLimitCounts, nfm_samples) == offsetof(air::StepLimitCounts, nfm_samples) &&
              offsetof(StepLimitCounts, nfm_samples_unresolved) == offsetof(air::StepLimitCounts, nfm_samples_unresolved) &&
              offsetof(StepLimitCounts, nfm_samples_coarser) == offsetof(air::StepLimitCounts, nfm_samples_coarser));

[[maybe_unused]] void step_limit_member_counts(const StepLimitCounts& c, const air::StepLimitCounts& ac) {
    [[maybe_unused]] const auto& [c0, c1, c2, c3, c4, c5] = c;
    [[maybe_unused]] const auto& [ac0, ac1, ac2, ac3, ac4, ac5] = ac;
}

[[maybe_unused]] void device_mirror_member_counts(const DeviceWallList& d, const air::DeviceWallList& ad, const SolveSlot& s, const air::SolveSlot& as,
                                                  const RobinSweepWords& r, const air::RobinSweepWords& ar) {
    [[maybe_unused]] const auto& [d0, d1] = d;
    [[maybe_unused]] const auto& [ad0, ad1] = ad;
    [[maybe_unused]] const auto& [s0, s1, s2] = s;
    [[maybe_unused]] const auto& [as0, as1, as2] = as;
    [[maybe_unused]] const auto& [r0, r1, r2, r3] = r;
    [[maybe_unused]] const auto& [ar0, ar1, ar2, ar3] = ar;
}

// ---- the copies, member by member ----
air::SheetMesh to_air(const SheetMesh& m) {
    air::SheetMesh a;
    a.n_vertices = m.n_vertices;
    a.n_triangles = m.n_triangles;
    a.triangles = m.triangles;
    return a;
}

air::SheetState to_air(const SheetState& s) {
    air::SheetState a;
    a.d_x = s.d_x;
    a.d_v = s.d_v;
    a.d_known = s.d_known;
    return a;
}

Wall from_air(const air::Wall& a) {
    Wall w;
    w.tile = a.tile;
    w.cell = a.cell;
    w.axis = a.axis;
    w.triangle = a.triangle;
    for (int j = 0; j < 3; ++j) w.b[j] = a.b[j];
    w.tau = a.tau;
    w.area = a.area;
    w.pocket_side = a.pocket_side;
    return w;
}

Component from_air(const air::Component& a) {
    Component c;
    c.cells = a.cells;
    c.open = a.open;
    c.area_W = a.area_W;
    c.area_internal = a.area_internal;
    c.Q = a.Q;
    c.mean_x = a.mean_x;
    return c;
}

SolveInfo from_air(const air::SolveInfo& a) {
    SolveInfo s;
    s.iters = a.iters;
    s.residual = a.residual;
    s.converged = a.converged;
    return s;
}

StepInfo from_air(const air::StepInfo& a) {
    StepInfo s;
    s.dx_band = a.dx_band;
    s.n_leaf_cells = a.n_leaf_cells;
    s.n_particles = a.n_particles;
    s.n_band_tiles = a.n_band_tiles;
    s.n_walls = a.n_walls;
    s.n_components = a.n_components;
    s.n_pockets = a.n_pockets;
    s.n_solid_faces = a.n_solid_faces;
    s.particles_removed_at_walls = a.particles_removed_at_walls;
    s.faces_replaced_sl = a.faces_replaced_sl;
    s.scatter_skips = a.scatter_skips;
    s.snapshot_ms = a.snapshot_ms;
    s.restore_ms = a.restore_ms;
    s.trace_no_predecessor = a.trace_no_predecessor;
    s.trace_shared_face = a.trace_shared_face;
    s.labelling_graph = a.labelling_graph;   // S7 A10 (Task 9)
    return s;
}

StepLimitCounts from_air(const air::StepLimitCounts& a) {   // S7 A15 (the plan's Task 11)
    StepLimitCounts c;
    c.particles_erased_level = a.particles_erased_level;
    c.particles_erased_outside = a.particles_erased_outside;
    c.particles_removed_at_walls = a.particles_removed_at_walls;
    c.nfm_samples = a.nfm_samples;
    c.nfm_samples_unresolved = a.nfm_samples_unresolved;
    c.nfm_samples_coarser = a.nfm_samples_coarser;
    return c;
}

CommitInfo from_air(const air::CommitInfo& a) {
    CommitInfo c;
    c.solve = from_air(a.solve);
    c.dt_cfl = a.dt_cfl;
    c.leak_sum_m3 = a.leak_sum_m3;
    c.leak_max_m3 = a.leak_max_m3;
    return c;
}

}  // namespace

FacadeAir::FacadeAir(const std::string& scene_json) {
    air::SceneDesc desc;
    desc.json_text = scene_json.c_str();   // parsed by the constructor, which keeps no reference to the text
    air_ = std::make_unique<air::Air>(desc);
}

FacadeAir::~FacadeAir() = default;

void FacadeAir::set_sheet(const SheetMesh& mesh) { air_->set_sheet(to_air(mesh)); }

double FacadeAir::initial_dt_cfl() const { return air_->initial_dt_cfl(); }

StepInfo FacadeAir::begin_step(double t, double h, const SheetState& at_tn, double h_band) {
    begin_step_hook();   // S7 (the plan's Task 10): AirModel's own SolveInfos (unused here: record_solves is the facade's)
    return from_air(air_->begin_step(t, h, to_air(at_tn), h_band));
}

WallList FacadeAir::walls() const {
    const air::WallList list = air_->walls();
    walls_.resize(size_t(std::max(list.n, 0)));
    for (size_t f = 0; f < walls_.size(); ++f) walls_[f] = from_air(list.host_walls[f]);
    WallList out;
    out.n = list.n;
    out.host_walls = walls_.empty() ? nullptr : walls_.data();
    return out;
}

int FacadeAir::components(Component* out, int max) const {
    // the facade's own contract on (out, max), its refusal of a null out with max > 0 included; the first min(count, max) copied
    std::vector<air::Component> buffer(size_t(std::max(max, 0)));
    const int count = air_->components(out == nullptr ? nullptr : buffer.data(), max);
    if (out != nullptr)
        for (int k = 0; k < std::min(count, max); ++k) out[k] = from_air(buffer[size_t(k)]);
    return count;
}

void FacadeAir::robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info) {
    air::SolveInfo solve;
    air_->robin_solve(sigma_tilde, beta, J_out, nu_out, info != nullptr ? &solve : nullptr);
    if (info != nullptr) *info = from_air(solve);
}

void FacadeAir::probe(double* m_a_out) { air_->probe(m_a_out); }

void FacadeAir::warm_start_J(double* J0_out) const { air_->warm_start_J(J0_out); }

int FacadeAir::flowmap_phase() const { return air_->flowmap_phase(); }

CommitInfo FacadeAir::commit(const double* w_c, double* J_c_out) { return from_air(air_->commit(w_c, J_c_out)); }

void FacadeAir::snapshot() { air_->snapshot(); }

void FacadeAir::restore() { air_->restore(); }

void FacadeAir::discard() { air_->discard(); }

void FacadeAir::dump(const char* path) const { air_->dump(path); }

void FacadeAir::ledger_row(const char* csv_path) const { air_->ledger_row(csv_path); }

void FacadeAir::flush_ledger() { air_->flush_ledger(); }

void FacadeAir::set_sync_timers(bool on) { air_->set_sync_timers(on); }

void FacadeAir::set_cg_graph(bool on) { air_->set_cg_graph(on); }

void FacadeAir::set_probe_tol(double tol) { air_->set_probe_tol(tol); }

void FacadeAir::set_multigrid(int level_iters, int cycle, int coarsest_iters) {   // S7 phase 2 Task 4
    air_->set_multigrid(level_iters, cycle, coarsest_iters);
}

void FacadeAir::set_probe_stream(bool on) { air_->set_probe_stream(on); }   // S7 phase 2 Task 5b

void FacadeAir::join_probe_device() { air_->join_probe_device(); }

void FacadeAir::set_labelling_graph(bool on) { air_->set_labelling_graph(on); }

double FacadeAir::max_boundary_speed() const { return air_->max_boundary_speed(); }

double FacadeAir::floor_z() const { return air_->floor_z(); }

double FacadeAir::dx_band() const { return air_->dx_band(); }

double FacadeAir::driver_cfl() const { return air_->driver_cfl(); }

DeviceWallList FacadeAir::walls_device() const {
    const air::DeviceWallList list = air_->walls_device();
    DeviceWallList out;
    out.n = list.n;
    out.d_walls = reinterpret_cast<const Wall*>(list.d_walls);   // the same layout (the static_asserts above)
    return out;
}

void FacadeAir::robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm) {
    air_->robin_solve_device(d_sigma, d_beta, d_J, d_nu, tol, warm);
}

void FacadeAir::warm_start_J_device(double* d_J0) const { air_->warm_start_J_device(d_J0); }

void FacadeAir::probe_device(double* d_m_a) { air_->probe_device(d_m_a); }

// S7 phase 2 Task 3 (spec 7.3 (i), (ii))
void FacadeAir::robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm) {
    air_->robin_solve_device_at(d_sigma, d_beta, d_J, d_nu, d_tol, warm);
}

void FacadeAir::set_robin_warm(bool on) { air_->set_robin_warm(on); }

void FacadeAir::robin_reference_device(const double* d_sigma, const double* d_beta, double* d_nu_ref, int* d_iters) {
    air_->robin_reference_device(d_sigma, d_beta, d_nu_ref, d_iters);
}

int FacadeAir::record_warm_solves(const void* host_record) const { return air_->record_warm_solves(host_record); }

const void* FacadeAir::step_record_device() const { return air_->step_record_device(); }

size_t FacadeAir::step_record_bytes() const { return air_->step_record_bytes(); }

const RobinSweepWords* FacadeAir::robin_sweep_words_device() const {
    return reinterpret_cast<const RobinSweepWords*>(air_->robin_sweep_words_device());   // the same layout (the static_asserts above)
}

StepLimitCounts FacadeAir::step_limit_counts() const { return from_air(air_->step_limit_counts()); }   // S7 A15 (Task 11)
void FacadeAir::commit_device(const double* d_w_c, double* d_J_c) { air_->commit_device(d_w_c, d_J_c); }

CommitInfo FacadeAir::finish_step(const void* host_record) { return from_air(air_->finish_step(host_record)); }

int FacadeAir::record_solves(const void* host_record, SolveInfo* out, int cap) const {
    // the facade's own contract on (out, cap); the first min(count, cap) copied member by member
    std::vector<air::SolveInfo> buffer(size_t(std::max(cap, 0)));
    const int count = air_->record_solves(host_record, out == nullptr ? nullptr : buffer.data(), cap);
    if (out != nullptr)
        for (int k = 0; k < std::min(count, cap); ++k) out[k] = from_air(buffer[size_t(k)]);
    return count;
}

}  // namespace couple
