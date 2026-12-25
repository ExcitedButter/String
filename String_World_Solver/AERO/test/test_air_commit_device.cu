// S7 phase 2 Task 10 (the hand-off's addition, doc/aero-s7-measurements.md section 2.7; the plan's P-RB14, P-RB15): the air's commit on the
// device for a step without a pocket (AirSolver::commit_device's device path: the datum, the solve, the gauge field, the gradient, the
// readouts J_x, J_c, D and the air ledger's two sums by kernels, its CommitInfo's solve in the step record, no w_c download) against the
// host commit (commit(w_c, J_c), 83a5db6's statements):
// (a) the plate normal to z (test_air_probe's scene: V2's set-up at fine_level 5, no particles, oscillating 2 mm at 2 Hz), three solvers
//     stepped alike for 4 steps of 5 ms on the CG graph: A commits with commit(w_c, J_c), B with commit_device(d_w_c, d_J_c) and
//     finish_step on its record's download, C as B under the test hook ForceHostCommit (commit_device's host path); J_c (A's host array,
//     B's and C's d_J_c), channels 4 to 8 of the leaf cells, last_commit_J(), the CommitInfo (the solve's iterations, residual and
//     convergence, the leak 0, 0, dt_cfl), the ledger rows' J_norm, mom_tan, commit_iters, poisson_iters, poisson_residual,
//     leak_sum_m3, leak_max_m3 and components()' Q and mean_x bit for bit; B's record's commit_on_device 1, C's 0;
// (b) the plate tilted to the normal (1, 2, 3)/sqrt(14): A and B the same on the loop CG (the legacy profile's solve), mom_tan > 0;
// (c) a pocket takes the host path: the closed box's two pockets (air_test::PocketScene), one step with a Robin solve on host arrays
//     (robin_solve), then commit_device: the record's commit_on_device 0, the leak h A v per pocket (test_air_robin (e)'s), the step's
//     end clean;
// (d) the deferred input check: (a)'s B stepped on until its flow-map ring is full, a snapshot, then a step whose d_w_c holds a NaN at
//     wall 3: commit_device returns, finish_step throws std::invalid_argument "AirSolver::commit: wall 3: w_c nan (must be finite)",
//     the step stays in progress (ledger_row refuses it), the discard() after it throws nothing more (the record was read), and the
//     step redone with the right w_c commits;
// (e) the crosscheck (kCheckCommitDevice) on v6b's air moving (air_test::V6bAirMoving: particles, so one solver), 20 steps with
//     commit_device on the CG graph: the device datum u_f, J_x, J_c, D, J_norm and mom's three sums against 83a5db6's host loops on
//     downloads of the same sides and normals: N comparisons, 0 mismatches.
// (f) S7 phase 2 Task 5 (Task 10 review M2): the triangle check through a hook (air_test::SetCommitTriangleCount): a readout given fewer
//     triangles than the sheet has, finish_step throws "air robin: mom_tan: wall N ... has no triangle of the sheet" with the smallest such wall,
//     the discard after it silent (a snapshot taken, as (d)).
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// test_air_probe.cu's kOut-style paths, WritePlate, Scene, Oscillate and CommitDatum (its lines 60-119 at 6ce7072) and
// test_air_facade_device.cu's ToDevice and CheckCuda (its lines 42-45 and 95-101) copied verbatim (P-R11)
#include "Common.h"   // json
#include "air_crosscheck.h"
#include "air_ledger.h"
#include "air_solver.h"
#include "air_step_record.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"
#include "sheets.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cuda_runtime.h>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_commit_device";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
constexpr double kStep = 1.0 / 200;
constexpr double kRho = 1.2, kSigma = 0.08;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// the plate `asset` (centred at (0.5, 0.5, 0.5), normal +z) rotated about its centre so that its normal is n (unit), then moved
// to the centre c, written as kOut / name; returns its path
static fs::path WritePlate(const fs::path& asset, const double n[3], const double c[3], const std::string& name) {
    const air::ObjMesh mesh = air::ReadObj(asset.string());
    const double s = std::sqrt(n[0] * n[0] + n[1] * n[1]);   // sin of the angle between e_z and n
    const double k[3] = {s > 0 ? -n[1] / s : 1.0, s > 0 ? n[0] / s : 0.0, 0.0};   // the rotation's axis, e_z x n normalised
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v) {
        const double p[3] = {mesh.x[3 * v] - 0.5, mesh.x[3 * v + 1] - 0.5, mesh.x[3 * v + 2] - 0.5};
        const double kxp[3] = {k[1] * p[2] - k[2] * p[1], k[2] * p[0] - k[0] * p[2], k[0] * p[1] - k[1] * p[0]};
        const double kp = k[0] * p[0] + k[1] * p[1] + k[2] * p[2];
        double q[3];
        for (int a = 0; a < 3; ++a) q[a] = p[a] * n[2] + kxp[a] * s + k[a] * kp * (1 - n[2]);   // Rodrigues
        std::fprintf(f, "v %.17g %.17g %.17g\n", c[0] + q[0], c[1] + q[1], c[2] + q[2]);
    }
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

// a 1 m box scene at fine_level: one plate sheet (mesh at path, the motion), the sides open or (with only_top_open) all neumann but z+
static json Scene(const fs::path& mesh, const json& motion, int fine_level, bool only_top_open, const std::string& tag) {
    const char* other = only_top_open ? "neumann" : "open";
    const json sides = {{"x-", other}, {"x+", other}, {"y-", other}, {"y+", other}, {"z-", other}, {"z+", "open"}};
    const json sheet = {{"mesh", mesh.string()}, {"sigma_s", kSigma}, {"motion", motion}};
    const json box = {{"domain_tiles", {1, 1, 1}}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"boundary", sides}, {"rho", kRho}, {"band_cells", 2},
                      {"sheets", json::array({sheet})}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

static json Oscillate(const double n[3]) {
    return {{"type", "oscillate"}, {"axis", {n[0], n[1], n[2]}}, {"amplitude", 0.002}, {"frequency", 2.0}};
}

// w_c = tau N v of the last begin_prescribed (step_prescribed's commit datum)
static std::vector<double> CommitDatum(air::AirSolver& solver) {
    const air::WallList walls = solver.walls();
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    assert(int(nv.size()) == walls.n);
    std::vector<double> w(walls.n);
    for (int f = 0; f < walls.n; ++f) w[f] = walls.host_walls[f].tau * nv[f];
    return w;
}

static void CheckCuda(cudaError_t e, const char* what) {
    if (e != cudaSuccess) std::fprintf(stderr, "%s: %s\n", what, cudaGetErrorString(e));
    assert(e == cudaSuccess);
}

// a device copy of n values
template <class T> static T* ToDevice(const std::vector<T>& host) {
    T* d = nullptr;
    CheckCuda(cudaMalloc(&d, host.size() * sizeof(T)), "cudaMalloc");
    CheckCuda(cudaMemcpy(d, host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice), "cudaMemcpy");
    return d;
}

// ------------------------------------------------------------------------------------------------------------ a step's outcome

template <class T> static bool SameBits(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}
static bool SameBits(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }

// what (a) and (b) compare after a step's commit: J_c, channels 4 to 8, last_commit_J, the CommitInfo, the ledger row's columns of the
// commit, the components' Q and mean_x, and (a device commit) the step record
struct Outcome {
    std::vector<double> J_c, last_J, Q, mean_x;
    std::vector<float> channel[5];   // channels 4 (x_c), 5 (P), 6 to 8 (u^{n+1})
    air::CommitInfo ci;
    air::LedgerRow row;
    air::StepRecord rec{};
    bool has_rec = false;
};

static void Finish(air::AirSolver& s, Outcome& o) {
    o.last_J = s.last_commit_J();
    for (int c = 0; c < 5; ++c) o.channel[c] = air::ReadLeafChannel(s, 4 + c);
    o.row = s.ledger_values();
    const int n = s.components(nullptr, 0);
    std::vector<air::Component> comps(size_t(n > 0 ? n : 0));
    if (n > 0) assert(s.components(comps.data(), n) == n);
    for (const air::Component& c : comps) o.Q.push_back(c.Q), o.mean_x.push_back(c.mean_x);
}

// the host commit of the step begun at t (commit(w_c, J_c))
static Outcome CommitHost(air::AirSolver& s, const std::vector<double>& w_c) {
    Outcome o;
    o.J_c.assign(w_c.size(), kNaN);
    o.ci = s.commit(w_c.data(), o.J_c.data());
    Finish(s, o);
    return o;
}

// the record copied as the driver copies it (step_record_bytes() bytes of step_record_device(), after the commit, synchronised)
static air::StepRecord RecordOf(air::AirSolver& s) {
    air::StepRecord rec;
    assert(s.step_record_bytes() == sizeof(air::StepRecord));
    CheckCuda(cudaMemcpy(&rec, s.step_record_device(), sizeof(rec), cudaMemcpyDeviceToHost), "the step record");
    return rec;
}

// the device commit of the step begun: commit_device(d_w_c, d_J_c), the record's copy, finish_step
static Outcome CommitDevice(air::AirSolver& s, const std::vector<double>& w_c) {
    Outcome o;
    double* d_w = ToDevice(w_c.empty() ? std::vector<double>(1, 0.0) : w_c);
    double* d_J = ToDevice(std::vector<double>(w_c.empty() ? 1 : w_c.size(), kNaN));
    s.commit_device(d_w, d_J);
    o.rec = RecordOf(s);
    o.has_rec = true;
    o.ci = s.finish_step(&o.rec);
    o.J_c.assign(w_c.size(), kNaN);
    if (!w_c.empty()) CheckCuda(cudaMemcpy(o.J_c.data(), d_J, sizeof(double) * w_c.size(), cudaMemcpyDeviceToHost), "d_J_c");
    CheckCuda(cudaFree(d_w), "cudaFree"), CheckCuda(cudaFree(d_J), "cudaFree");
    Finish(s, o);
    return o;
}

// a against b bit for bit; what names the pair
static void SameOutcome(const Outcome& a, const Outcome& b, const char* what, int step) {
    bool ok = SameBits(a.J_c, b.J_c) && SameBits(a.last_J, b.last_J) && SameBits(a.Q, b.Q) && SameBits(a.mean_x, b.mean_x) && SameBits(a.J_c, a.last_J);
    for (int c = 0; c < 5; ++c) ok = ok && SameBits(a.channel[c], b.channel[c]);
    ok = ok && a.ci.solve.iters == b.ci.solve.iters && SameBits(a.ci.solve.residual, b.ci.solve.residual) && a.ci.solve.converged == b.ci.solve.converged;
    ok = ok && SameBits(a.ci.dt_cfl, b.ci.dt_cfl) && SameBits(a.ci.leak_sum_m3, b.ci.leak_sum_m3) && SameBits(a.ci.leak_max_m3, b.ci.leak_max_m3);
    ok = ok && a.ci.leak_sum_m3 == 0 && a.ci.leak_max_m3 == 0;   // no pocket: no leak
    ok = ok && SameBits(a.row.J_norm, b.row.J_norm) && SameBits(a.row.mom_tan, b.row.mom_tan) && a.row.commit_iters == b.row.commit_iters &&
         a.row.poisson_iters == b.row.poisson_iters && SameBits(a.row.poisson_residual, b.row.poisson_residual) &&
         SameBits(a.row.leak_sum_m3, b.row.leak_sum_m3) && SameBits(a.row.leak_max_m3, b.row.leak_max_m3);
    if (!ok) {
        std::fflush(stdout);
        std::fprintf(stderr, "(%s) step %d: the commits differ: J_c %d, last_J %d, Q %d, mean_x %d, channels %d %d %d %d %d; iters %d / %d, residual %.17g / %.17g, "
                             "dt_cfl %.17g / %.17g, leak %.3g / %.3g; J_norm %.17g / %.17g, mom_tan %.17g / %.17g, commit_iters %d / %d, poisson_iters %d / %d\n",
                     what, step, int(SameBits(a.J_c, b.J_c)), int(SameBits(a.last_J, b.last_J)), int(SameBits(a.Q, b.Q)), int(SameBits(a.mean_x, b.mean_x)),
                     int(SameBits(a.channel[0], b.channel[0])), int(SameBits(a.channel[1], b.channel[1])), int(SameBits(a.channel[2], b.channel[2])),
                     int(SameBits(a.channel[3], b.channel[3])), int(SameBits(a.channel[4], b.channel[4])), a.ci.solve.iters, b.ci.solve.iters,
                     a.ci.solve.residual, b.ci.solve.residual, a.ci.dt_cfl, b.ci.dt_cfl, a.ci.leak_sum_m3, b.ci.leak_sum_m3, a.row.J_norm, b.row.J_norm,
                     a.row.mom_tan, b.row.mom_tan, int(a.row.commit_iters), int(b.row.commit_iters), int(a.row.poisson_iters), int(b.row.poisson_iters));
        assert(false);
    }
}

// (a), (b): the plate at mesh (normal n), steps steps of kStep: A on the host commit, B on the device commit, C (when with_c) on
// commit_device's host path (ForceHostCommit); returns B's solver for (d) (nullptr when keep is false) and the last step's mom_tan
struct PairResult {
    double mom_tan = 0, J_norm = 0;
    int walls = 0, iters = 0;
};
static PairResult RunPlate(const fs::path& mesh, const double n[3], const std::string& tag, bool graph, bool with_c, int steps,
                           std::unique_ptr<air::AirSolver>* keep_b = nullptr) {
    air::AirSolver A(Scene(mesh, Oscillate(n), 5, false, tag + "_A"));
    auto B = std::make_unique<air::AirSolver>(Scene(mesh, Oscillate(n), 5, false, tag + "_B"));
    std::unique_ptr<air::AirSolver> C;
    if (with_c) C = std::make_unique<air::AirSolver>(Scene(mesh, Oscillate(n), 5, false, tag + "_C"));
    A.set_cg_graph(graph), B->set_cg_graph(graph);
    if (C) C->set_cg_graph(graph), air::ForceHostCommit(*C, true);
    PairResult out;
    for (int k = 0; k < steps; ++k) {
        const double t = k * kStep;
        const air::StepInfo sa = A.begin_prescribed(t, kStep), sb = B->begin_prescribed(t, kStep);
        assert(sa.n_walls == sb.n_walls && sa.n_walls > 0 && sa.n_pockets == 0 && sb.n_pockets == 0);
        const std::vector<double> w = CommitDatum(A);
        assert(SameBits(w, CommitDatum(*B)));
        const Outcome a = CommitHost(A, w);
        const Outcome b = CommitDevice(*B, w);
        assert(b.has_rec && b.rec.commit_on_device == 1);
        assert(b.rec.commit.iters == b.ci.solve.iters && SameBits(b.rec.commit.residual, b.ci.solve.residual) && b.rec.commit.converged == b.ci.solve.converged);
        SameOutcome(a, b, tag.c_str(), k + 1);
        if (C) {
            const air::StepInfo sc = C->begin_prescribed(t, kStep);
            assert(sc.n_walls == sa.n_walls);
            const Outcome c = CommitDevice(*C, w);
            assert(c.rec.commit_on_device == 0);   // ForceHostCommit: commit_device's host path
            SameOutcome(a, c, (tag + ", ForceHostCommit").c_str(), k + 1);
        }
        assert(a.ci.solve.converged == 1 && a.row.J_norm > 0);
        out.mom_tan = a.row.mom_tan, out.J_norm = a.row.J_norm, out.walls = sa.n_walls, out.iters = a.ci.solve.iters;
    }
    if (keep_b) *keep_b = std::move(B);
    return out;
}

// test_air_robin (e)'s default beta: sigma_s A |tau|, closed (infinite) for a wall of tau 0
static std::vector<double> DefaultBeta(const air::WallList& walls) {
    std::vector<double> beta(walls.n);
    for (int w = 0; w < walls.n; ++w)
        beta[w] = walls.host_walls[w].tau == 0 ? std::numeric_limits<double>::infinity() : kSigma * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
    return beta;
}

int main() {
    fs::remove_all(kOut);
    fs::create_directories(kOut);
    const double centre[3] = {0.5, 0.5, 0.5}, ez[3] = {0, 0, 1};
    const double r14 = std::sqrt(14.0), tilt[3] = {1 / r14, 2 / r14, 3 / r14};
    const fs::path flat = WritePlate(kPlate10, ez, centre, "plate_flat.obj"), tilted = WritePlate(kPlate10, tilt, centre, "plate_tilted.obj");

    // (a) the flat plate, the CG graph; B kept for (d)
    std::unique_ptr<air::AirSolver> B;
    const PairResult ra = RunPlate(flat, ez, "a_flat", true, true, 4, &B);
    assert(ra.mom_tan == 0);   // every wall a z face with tau n = e_z
    std::printf("(a) the flat plate, 4 steps on the CG graph, %d walls: the device commit and commit_device's host path (ForceHostCommit) bit for bit "
                "the host commit (J_c, channels 4-8, last_commit_J, the CommitInfo, the ledger's J_norm %.6e, mom_tan %g, commit_iters %d, the "
                "components' Q and mean_x); the record's commit_on_device 1 and 0\n",
                ra.walls, ra.J_norm, ra.mom_tan, ra.iters);

    // (b) the tilted plate, the loop CG
    const PairResult rb = RunPlate(tilted, tilt, "b_tilted", false, false, 4);
    assert(rb.mom_tan > 0);
    std::printf("(b) the tilted plate, 4 steps on the loop CG, %d walls: the device commit bit for bit the host commit (J_norm %.6e, mom_tan %.6e, "
                "commit_iters %d)\n",
                rb.walls, rb.J_norm, rb.mom_tan, rb.iters);

    // (c) a pocket: commit_device takes the host path
    {
        air::AirSolver s(air_test::PocketScene());
        const double h = 1e-3;
        const air::StepInfo step = s.begin_prescribed(0.0, h);
        assert(step.n_pockets == 2 && step.n_components == 2);
        const air::WallList walls = s.walls();
        const std::vector<double> nv = air::PrescribedNormalSpeeds(s);
        const std::vector<double> w_c = CommitDatum(s);
        double flux = 0;   // the walls' flux out of the air below the plate (every wall's c- is below it: s = +1)
        for (int w = 0; w < walls.n; ++w) flux += walls.host_walls[w].area * w_c[w];
        assert(flux > 0);
        const std::vector<double> beta = DefaultBeta(walls);
        air::SolveInfo info;
        s.robin_solve(nv.data(), beta.data(), nullptr, nullptr, &info);   // the pockets' level
        assert(info.converged == 1);
        double* d_w = ToDevice(w_c);
        s.commit_device(d_w, nullptr);
        const air::StepRecord rec = RecordOf(s);
        const air::CommitInfo ci = s.finish_step(&rec);   // the step's end clean
        assert(rec.commit_on_device == 0);
        const double leak = h * flux;
        if (!(std::abs(ci.leak_max_m3 - leak) <= 1e-9 * leak && std::abs(ci.leak_sum_m3 - 2 * leak) <= 1e-9 * leak))
            std::fflush(stdout), std::fprintf(stderr, "(c) leak sum %.12e max %.12e, h |Q| %.12e\n", ci.leak_sum_m3, ci.leak_max_m3, leak);
        assert(std::abs(ci.leak_max_m3 - leak) <= 1e-9 * leak && std::abs(ci.leak_sum_m3 - 2 * leak) <= 1e-9 * leak);
        assert(ci.solve.converged == 1 && s.ledger_values().leak_sum_m3 == ci.leak_sum_m3);
        CheckCuda(cudaFree(d_w), "cudaFree");
        std::printf("(c) the closed box's two pockets: commit_device took the host path (commit_on_device 0), the leak %.6e m^3 = h A v per pocket (sum "
                    "%.6e for two), the step's end clean\n",
                    ci.leak_max_m3, ci.leak_sum_m3);
    }

    // (d) the deferred input check, on (a)'s B: its ring full (flowmap_stride + 2 grids), a snapshot, a NaN at wall 3
    {
        air::AirSolver& s = *B;
        double t = 4 * kStep;
        for (int k = 0; k < 2; ++k, t += kStep) {
            (void)s.begin_prescribed(t, kStep);
            (void)CommitDevice(s, CommitDatum(s));
        }
        s.snapshot();
        (void)s.begin_prescribed(t, kStep);
        std::vector<double> w_c = CommitDatum(s);
        assert(w_c.size() > 3);
        std::vector<double> bad = w_c;
        bad[3] = kNaN;
        double* d_bad = ToDevice(bad);
        s.commit_device(d_bad, nullptr);   // returns: the check is deferred to the step's end
        const air::StepRecord rec = RecordOf(s);
        assert(rec.error[air::kErrCommitInput] == 3);
        std::string thrown;
        try {
            (void)s.finish_step(&rec);
        } catch (const std::invalid_argument& e) {
            thrown = e.what();
        }
        std::printf("(d) the deferred input check: %s\n", thrown.c_str());
        assert(thrown == "AirSolver::commit: wall 3: w_c nan (must be finite)");
        bool refused = false;   // the step stays in progress: no row to write
        try {
            s.ledger_row((kOut / "d.csv").string());
        } catch (const std::logic_error& e) {
            refused = std::string(e.what()).find("in progress") != std::string::npos;
        }
        assert(refused);
        s.discard();   // nothing more thrown: the record was read
        (void)s.begin_prescribed(t, kStep);   // the step redone
        assert(SameBits(CommitDatum(s), w_c));
        const Outcome redo = CommitDevice(s, w_c);
        assert(redo.rec.commit_on_device == 1 && redo.rec.error[air::kErrCommitInput] == air::kNoStepError && redo.ci.solve.converged == 1);
        CheckCuda(cudaFree(d_bad), "cudaFree");
        std::printf("(d) the step stayed in progress, the discard threw nothing more, the redo committed (%d iterations)\n", redo.ci.solve.iters);
    }
    B.reset();

    // (f) the triangle check (Task 10 review M2): a hook gives the readout fewer triangles than the sheet has, so that the walls of the
    // largest triangle index fire kErrCommitTriangle; finish_step throws with the smallest such wall, the discard after it silent
    {
        air::AirSolver s(Scene(flat, Oscillate(ez), 5, false, "f_flat"));
        s.set_cg_graph(true);
        double t = 0;   // as (d): the flow-map ring full and a snapshot taken, so that the discard after the throw has one to restore
        for (int k = 0; k < 6; ++k, t += kStep) {
            (void)s.begin_prescribed(t, kStep);
            (void)CommitDevice(s, CommitDatum(s));
        }
        s.snapshot();
        (void)s.begin_prescribed(t, kStep);
        const air::WallList walls = s.walls();
        int max_tri = 0;
        for (int w = 0; w < walls.n; ++w) max_tri = std::max(max_tri, int(walls.host_walls[w].triangle));
        int first = -1;
        for (int w = 0; w < walls.n && first < 0; ++w)
            if (walls.host_walls[w].triangle >= max_tri) first = w;
        assert(first >= 0);
        air::SetCommitTriangleCount(s, max_tri);
        const std::vector<double> w_c = CommitDatum(s);
        double* d_w = ToDevice(w_c);
        s.commit_device(d_w, nullptr);   // returns: the check is deferred to the step's end
        const air::StepRecord rec = RecordOf(s);
        assert(rec.commit_on_device == 1 && rec.error[air::kErrCommitTriangle] == first);
        std::string thrown;
        try {
            (void)s.finish_step(&rec);
        } catch (const std::logic_error& e) {
            thrown = e.what();
        }
        const std::string prefix = "air robin: mom_tan: wall " + std::to_string(first) + " (";
        assert(thrown.rfind(prefix, 0) == 0 && thrown.find(") has no triangle of the sheet") != std::string::npos);
        s.discard();   // nothing more thrown: the record was read
        CheckCuda(cudaFree(d_w), "cudaFree");
        std::printf("(f) the triangle check: %s\n", thrown.c_str());
    }

    // (e) the crosscheck on v6b's air moving, 20 steps with commit_device on the CG graph
    {
        air::AirSolver s(air_test::V6bAirMoving());
        s.set_cg_graph(true);
        s.crosscheck().flags |= air::kCheckCommitDevice;
        int on_device = 0;
        for (int k = 0; k < 20; ++k) {
            (void)s.begin_prescribed(k * 2.5e-4, 2.5e-4);
            const Outcome o = CommitDevice(s, CommitDatum(s));
            on_device += o.rec.commit_on_device;
        }
        const air::Crosscheck& c = s.crosscheck();
        std::printf("(e) v6b's air, 20 steps (%d on the device path): %lld comparisons, %lld mismatches%s%s\n", on_device, c.checks, c.mismatches,
                    c.first.empty() ? "" : ": ", c.first.c_str());
        assert(on_device > 0 && c.checks > 0 && c.mismatches == 0);
    }
    std::printf("test_air_commit_device: OK\n");
    return 0;
}
