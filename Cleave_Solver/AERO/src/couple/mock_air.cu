// mock_air.cu - the test air of the coupled step; see mock_air.h.
#include "couple/mock_air.h"
#include "core/cuda_check.h"
#include <Eigen/Dense>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace couple {

namespace {
bool finite(double x) { return std::isfinite(x); }
}  // namespace

MockAir::MockAir(MockAirConfig config) : cfg_(std::move(config)) {
    const size_t n = cfg_.walls.size();
    const bool diag = !cfg_.b_air.empty(), dense = !cfg_.A.empty();
    if (diag == dense && n > 0)
        throw std::invalid_argument("MockAir: give exactly one of b_air (per wall) and A (dense)");
    if (diag && cfg_.b_air.size() != n) throw std::invalid_argument("MockAir: b_air needs one value per wall");
    if (dense && cfg_.A.size() != n * n) throw std::invalid_argument("MockAir: A needs n_walls^2 values");
    if (!cfg_.s.empty() && cfg_.s.size() != n) throw std::invalid_argument("MockAir: s needs one value per wall");
    if (!cfg_.J0.empty() && cfg_.J0.size() != n) throw std::invalid_argument("MockAir: J0 needs one value per wall");
    for (size_t f = 0; f < n; ++f) {
        const Wall& w = cfg_.walls[f];
        if (!(w.area > 0) || !finite(w.area) || !finite(w.tau) || w.tau == 0.0)
            throw std::invalid_argument("MockAir: wall " + std::to_string(f) + " needs area > 0 and tau != 0");
    }
    if (!(cfg_.dt_cfl > 0)) throw std::invalid_argument("MockAir: dt_cfl must be > 0");
    if (!(cfg_.driver_cfl > 0)) throw std::invalid_argument("MockAir: driver_cfl must be > 0");
    s_ = cfg_.s.empty() ? std::vector<double>(n, 0.0) : cfg_.s;
    J_prev_ = cfg_.J0.empty() ? std::vector<double>(n, 0.0) : cfg_.J0;
}

void MockAir::apply_A(const double* x, double* y) const {
    const int n = n_walls();
    if (!cfg_.b_air.empty()) {
        for (int f = 0; f < n; ++f) y[f] = cfg_.b_air[size_t(f)] * x[f];
        return;
    }
    for (int f = 0; f < n; ++f) {
        double acc = 0.0;
        for (int g = 0; g < n; ++g) acc += cfg_.A[size_t(f) * size_t(n) + size_t(g)] * x[g];
        y[f] = acc;
    }
}

void MockAir::require_open(const char* call) const {
    if (!open_) throw std::logic_error(std::string("MockAir::") + call + ": no step is open (begin_step first)");
}

void MockAir::set_sheet(const SheetMesh& mesh) {
    if (n_vertices_ >= 0) throw std::logic_error("MockAir::set_sheet: the sheet is set already");
    if (mesh.n_vertices < 0 || mesh.n_triangles < 0 || (mesh.n_triangles > 0 && mesh.triangles == nullptr))
        throw std::invalid_argument("MockAir::set_sheet: bad mesh");
    for (const Wall& w : cfg_.walls)
        if (w.triangle < 0 || w.triangle >= mesh.n_triangles)
            throw std::invalid_argument("MockAir::set_sheet: a wall's triangle " + std::to_string(w.triangle) +
                                        " is not in the sheet's " + std::to_string(mesh.n_triangles));
    n_vertices_ = mesh.n_vertices;
}

double MockAir::initial_dt_cfl() const { return cfg_.dt_cfl; }

StepInfo MockAir::begin_step(double t, double h, const SheetState& at_tn, double h_band) {
    (void)h_band;   // S7 section 9.2: the band's motion horizon; the mock has no band
    if (n_vertices_ < 0) throw std::logic_error("MockAir::begin_step: set_sheet first");
    if (open_) throw std::logic_error("MockAir::begin_step: a step is open (commit or discard it first)");
    if (at_tn.d_x == nullptr || at_tn.d_v == nullptr || at_tn.d_known == nullptr)
        throw std::invalid_argument("MockAir::begin_step: a null array in the sheet state");
    if (!(h > 0) || !finite(h) || !finite(t)) throw std::invalid_argument("MockAir::begin_step: bad t or h");
    const size_t nv = size_t(n_vertices_);
    last_x_.resize(3 * nv);
    last_v_.resize(3 * nv);
    last_known_.resize(nv);
    if (nv > 0) {
        CS_CUDA_CHECK(cudaMemcpy(last_x_.data(), at_tn.d_x, sizeof(double) * 3 * nv, cudaMemcpyDeviceToHost));
        CS_CUDA_CHECK(cudaMemcpy(last_v_.data(), at_tn.d_v, sizeof(double) * 3 * nv, cudaMemcpyDeviceToHost));
        CS_CUDA_CHECK(cudaMemcpy(last_known_.data(), at_tn.d_known, nv, cudaMemcpyDeviceToHost));
    }
    last_t_ = t;
    last_h_ = h;
    open_ = true;
    has_walls_ = true;
    probed_ = false;
    begin_step_hook();   // S7 (the plan's Task 10): the default record_solves' SolveInfos of the step
    walls_off_ = std::find(cfg_.no_walls_at.begin(), cfg_.no_walls_at.end(), committed_) != cfg_.no_walls_at.end();
    if (has_snapshot_) ++begin_steps_since_snapshot_;
    StepInfo info;
    info.dx_band = size_t(committed_) < cfg_.dx_band_by_step.size() ? cfg_.dx_band_by_step[size_t(committed_)] : cfg_.dx_band;
    info.n_walls = step_walls();
    info.n_components = 1;
    info.trace_no_predecessor = cfg_.trace_no_predecessor;
    info.trace_shared_face = cfg_.trace_shared_face;
    return info;
}

WallList MockAir::walls() const {
    WallList w;
    if (!has_walls_) return w;   // the last step's until a discard or restore, as the facade's
    w.n = step_walls();
    w.host_walls = w.n > 0 ? cfg_.walls.data() : nullptr;
    return w;
}

int MockAir::components(Component* out, int max) const {
    if (out != nullptr && max > 0) {
        Component c;
        c.open = 1;
        for (const Wall& w : cfg_.walls) c.area_W += w.area;
        out[0] = c;
    }
    return 1;
}

void MockAir::robin_solve(const double* sigma_tilde, const double* beta, double* J_out, double* nu_out, SolveInfo* info) {
    require_open("robin_solve");
    if (robin_calls_++ == cfg_.fail_robin_solve)
        throw std::runtime_error("MockAir::robin_solve: the injected failure of call " + std::to_string(cfg_.fail_robin_solve));
    const int n = step_walls();
    const size_t ns = size_t(n);
    if (n == 0) {   // no walls this step: nothing to solve
        if (info) *info = SolveInfo{1, 0.0, 1};
        ++robin_solves_;
        return;
    }
    if (n > 0 && (sigma_tilde == nullptr || beta == nullptr))
        throw std::invalid_argument("MockAir::robin_solve: null sigma_tilde or beta");
    for (int f = 0; f < n; ++f)
        if (!(beta[f] > 0) || !finite(beta[f]) || !finite(sigma_tilde[f]))
            throw std::invalid_argument("MockAir::robin_solve: wall " + std::to_string(f) + " has beta " +
                                        std::to_string(beta[f]) + ", sigma_tilde " + std::to_string(sigma_tilde[f]));
    // (A + B) y = -A (sigma - s), J = B y, nu = sigma + y
    std::vector<double> d(ns), rhs(ns), y(ns);
    for (int f = 0; f < n; ++f) d[size_t(f)] = sigma_tilde[f] - s_[size_t(f)];
    apply_A(d.data(), rhs.data());
    if (!cfg_.b_air.empty()) {
        for (int f = 0; f < n; ++f) y[size_t(f)] = -rhs[size_t(f)] / (cfg_.b_air[size_t(f)] + beta[f]);
    } else if (n > 0) {
        Eigen::MatrixXd K(n, n);
        Eigen::VectorXd r(n);
        for (int f = 0; f < n; ++f) {
            for (int g = 0; g < n; ++g) K(f, g) = cfg_.A[size_t(f) * size_t(n) + size_t(g)];
            K(f, f) += beta[f];
            r(f) = -rhs[size_t(f)];
        }
        const Eigen::LLT<Eigen::MatrixXd> llt(K);
        if (llt.info() != Eigen::Success) throw std::runtime_error("MockAir::robin_solve: A + B is not SPD");
        const Eigen::VectorXd x = llt.solve(r);
        for (int f = 0; f < n; ++f) y[size_t(f)] = x(f);
    }
    for (int f = 0; f < n; ++f) {
        if (J_out) J_out[f] = beta[f] * y[size_t(f)];
        if (nu_out) nu_out[f] = sigma_tilde[f] + y[size_t(f)];
    }
    if (info) *info = SolveInfo{1, 0.0, 1};
    ++robin_solves_;
}

void MockAir::probe(double* m_a_out) {
    require_open("probe");
    if (probed_) throw std::logic_error("MockAir::probe: a second probe in the step");
    const int n = step_walls();
    const size_t ns = size_t(n);
    std::vector<double> ones(ns, 1.0), row(ns);
    if (n > 0) apply_A(ones.data(), row.data());
    const double scale = size_t(probes_) < cfg_.probe_scale.size() ? cfg_.probe_scale[size_t(probes_)] : 1.0;
    for (int f = 0; f < n; ++f) m_a_out[f] = scale * std::max(0.0, row[size_t(f)]);
    probed_ = true;
    ++probes_;
}

void MockAir::warm_start_J(double* J0_out) const {
    require_open("warm_start_J");
    std::copy_n(J_prev_.begin(), step_walls(), J0_out);
}

int MockAir::flowmap_phase() const { return 0; }

CommitInfo MockAir::commit(const double* w_c, double* J_c_out) {
    require_open("commit");
    if (commit_calls_++ == cfg_.fail_commit)
        throw std::runtime_error("MockAir::commit: the injected failure of call " + std::to_string(cfg_.fail_commit));
    const int n = step_walls();
    const size_t ns = size_t(n);
    if (n > 0 && w_c == nullptr) throw std::invalid_argument("MockAir::commit: null w_c");
    if (n > 0) {   // a step without walls leaves the air's state (s, the warm start) as it is
        std::vector<double> nu_c(ns), d(ns), Ad(ns);
        for (int f = 0; f < n; ++f) {
            if (!finite(w_c[f])) throw std::invalid_argument("MockAir::commit: w_c of wall " + std::to_string(f) + " is not finite");
            nu_c[size_t(f)] = w_c[f] / cfg_.walls[size_t(f)].tau;
            d[size_t(f)] = nu_c[size_t(f)] - s_[size_t(f)];
        }
        apply_A(d.data(), Ad.data());
        for (int f = 0; f < n; ++f) J_prev_[size_t(f)] = -Ad[size_t(f)];
        if (J_c_out) std::copy(J_prev_.begin(), J_prev_.end(), J_c_out);
        if (cfg_.carry_s) s_ = nu_c;
    }
    CommitInfo ci;
    ci.solve = SolveInfo{1, 0.0, 1};
    ci.dt_cfl = size_t(committed_) < cfg_.dt_cfl_by_step.size() ? cfg_.dt_cfl_by_step[size_t(committed_)] : cfg_.dt_cfl;
    ++committed_;
    open_ = false;
    return ci;
}

void MockAir::snapshot() {
    if (open_) throw std::logic_error("MockAir::snapshot: a step is open (snapshot before begin_step)");
    if (committed_ < cfg_.snapshot_after) {
        // the facade's refusal (AirSolver::snapshot) with the numbers of its ring: 1 + committed of snapshot_after + 1 grids
        ++snapshot_refusals_;
        const std::string capacity = std::to_string(cfg_.snapshot_after + 1);
        throw std::logic_error("MockAir::snapshot: before step " + std::to_string(committed_ + 1) + " the flow-map ring holds " +
                               std::to_string(committed_ + 1) + " of its " + capacity + " grids (each of the first " +
                               std::to_string(cfg_.snapshot_after) + " steps adds one, which a restore cannot take back): a snapshot " +
                               "needs the full ring, before step " + capacity + " or later");
    }
    saved_ = Saved{s_, J_prev_, committed_};
    has_snapshot_ = true;
    begin_steps_since_snapshot_ = 0;
    ++snapshots_;
}

void MockAir::restore_snapshot(const char* call) {
    if (!has_snapshot_) throw std::logic_error(std::string("MockAir::") + call + ": restore without snapshot");
    if (begin_steps_since_snapshot_ > 1)
        throw std::logic_error(std::string("MockAir::") + call + ": the snapshot is from before step " +
                               std::to_string(saved_.committed + 1) + ", and " + std::to_string(begin_steps_since_snapshot_) +
                               " steps have begun since: a restore goes back one step");
    s_ = saved_.s;
    J_prev_ = saved_.J_prev;
    committed_ = saved_.committed;
    open_ = false;
    has_walls_ = false;
    probed_ = false;
    begin_steps_since_snapshot_ = 0;
}

void MockAir::restore() {
    restore_snapshot("restore");
    ++restores_;
}

void MockAir::discard() {
    if (!open_) throw std::logic_error("MockAir::discard: no step in progress (discard without begin_step)");
    restore_snapshot("discard");
    ++discards_;
}

void MockAir::dump(const char*) const {}

void MockAir::ledger_row(const char*) const {}

}  // namespace couple
