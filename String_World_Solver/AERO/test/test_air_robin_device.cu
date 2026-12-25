// S7 A11, A13 (the plan's Task 10): the Robin solve's, the warm start's and the probe's host side on the device against 83a5db6's host
// loops on the same downloads, in one process (the crosscheck kCheckRobinDevice, P-R11: sigma~_air, u_f, gamma_f, J_x, J, nu per wall;
// the probe's nu^(d), its right-hand side's pairs, (C^T q^(d)), m_a, M[d] and sum m_a; the warm start's J0; every value bit for bit):
// (a) the plate scene (V2's, its paths absolute: air_test_scenes.h's PlateScene), 3 steps with probes (the plate box has no pocket, so
//     step_prescribed runs no Robin solve there: the probe's readouts are compared), and a fourth step with the warm start from the
//     third commit's P;
// (b) the closed box's two pockets (test_air_robin (e)'s 90 x 90 cm plate): the recentring flags from the downloaded gammas, ReadQ and
//     the means at the call, the commit;
// (c) 20 steps of v6b's air moving (P-R12), a probe every 5 steps;
// (d) (b) with the CG graph (set_cg_graph: the device path without a readback; each Robin solve's slot also against CgResult of the
//     graph's record on the host) and a probe each step (the pockets' mask, the probe's solves on the graph);
// (e) a device Robin solve's deferred input check: a beta of 0 on wall 3 throws nothing at the call and std::invalid_argument with
//     robin_solve's message at the step's end (the commit's read of the record).
// S7 Task 11, folded from Task 10's review:
// (f) M-2, the recentring flags' skip (Task 10's ruling 7): on (b)'s pockets, after the labelling the state of the components' groups
//     and flags is word for word what SetRecentreFlags without gammas writes (air::RecentreFlagsMatchSkipped), and the solver skips
//     that call (identity_flags); after a Robin solve with gammas (the plate's Robin walls join the two pockets) it is not, and the
//     solver no longer skips; after the commit it is again, and the solver skips again;
// (g) M-3, the test gaps: on the plate scene with the CG graph, a snapshot after the ring is full, (e)'s deferred throw at the commit,
//     then discard() and the same step redone from the snapshot with good inputs: device Robin solves at the tolerances 1e-6 and 1e-3
//     (the second converged within 1e-3 in fewer iterations; their slots read back through record_solves), 62 more at 1e-2 (64 in
//     the step), the 65th refused with std::logic_error naming kMaxRobinSolves, and the step commits.
#undef NDEBUG
#include "Common.h"
#include "air_crosscheck.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"   // Task 7
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cuda_runtime.h>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void check(air::AirSolver& s, const char* what) {
    const air::Crosscheck& c = s.crosscheck();
    std::printf("%s: %lld comparisons, %lld mismatches%s%s\n", what, c.checks, c.mismatches, c.first.empty() ? "" : ": ", c.first.c_str());
    assert(c.checks > 0 && c.mismatches == 0);
}

// w_c = tau N v of the last begin_prescribed (step_prescribed's commit datum)
std::vector<double> CommitDatum(air::AirSolver& s) {
    const air::WallList walls = s.walls();
    const std::vector<double> nv = air::PrescribedNormalSpeeds(s);
    std::vector<double> w(walls.n);
    for (int f = 0; f < walls.n; ++f) w[f] = walls.host_walls[f].tau * nv[f];
    return w;
}

// a host array on the device (cudaMalloc; the caller frees it)
double* ToDevice(const std::vector<double>& v) {
    double* d = nullptr;
    assert(cudaMalloc(&d, sizeof(double) * (v.empty() ? 1 : v.size())) == cudaSuccess);
    if (!v.empty()) assert(cudaMemcpy(d, v.data(), sizeof(double) * v.size(), cudaMemcpyHostToDevice) == cudaSuccess);
    return d;
}
}  // namespace

int main() {
    {
        air::AirSolver s(air_test::PlateScene());
        s.crosscheck().flags |= air::kCheckRobinDevice;
        for (int k = 0; k < 3; ++k) {
            air::ProbeInfo p;
            (void)s.step_prescribed(k * 1e-3, 1e-3, &p);
        }
        const long long probe_checks = s.crosscheck().checks;
        (void)s.begin_prescribed(3e-3, 1e-3);   // the warm start from the third commit's P
        std::vector<double> J0(size_t(s.walls().n));
        s.warm_start_J(J0.data());
        assert(s.crosscheck().checks == probe_checks + 1);
        const std::vector<double> w_c = CommitDatum(s);
        (void)s.commit(w_c.data(), nullptr);
        check(s, "(a) the plate");
    }
    {
        air::AirSolver s(air_test::PocketScene());
        s.crosscheck().flags |= air::kCheckRobinDevice;
        for (int k = 0; k < 3; ++k) (void)s.step_prescribed(k * 1e-3, 1e-3);
        check(s, "(b) the closed box's two pockets");
    }
    {
        air::AirSolver s(air_test::V6bAirMoving());
        s.crosscheck().flags |= air::kCheckRobinDevice;
        for (int k = 0; k < 20; ++k) {
            air::ProbeInfo p;
            (void)s.step_prescribed(k * 2.5e-4, 2.5e-4, k % 5 == 0 ? &p : nullptr);
        }
        check(s, "(c) v6b's air, 20 steps");
    }
    {
        air::AirSolver s(air_test::PocketScene());
        s.set_cg_graph(true);
        s.crosscheck().flags |= air::kCheckRobinDevice;
        for (int k = 0; k < 3; ++k) {
            air::ProbeInfo p;
            (void)s.step_prescribed(k * 1e-3, 1e-3, &p);
        }
        check(s, "(d) the closed box's two pockets, the CG graph");
    }
    {
        air::AirSolver s(air_test::PlateScene());
        s.set_cg_graph(true);
        (void)s.begin_prescribed(0.0, 1e-3);
        const air::WallList walls = s.walls();
        const int n = walls.n;
        assert(n > 3);
        std::vector<double> sigma(n), beta(n);
        for (int w = 0; w < n; ++w) sigma[w] = 0.0, beta[w] = 0.08 * walls.host_walls[w].area * std::fabs(walls.host_walls[w].tau) + 1e-9;
        beta[3] = 0.0;
        double *d_sigma = nullptr, *d_beta = nullptr;
        assert(cudaMalloc(&d_sigma, sizeof(double) * n) == cudaSuccess && cudaMalloc(&d_beta, sizeof(double) * n) == cudaSuccess);
        assert(cudaMemcpy(d_sigma, sigma.data(), sizeof(double) * n, cudaMemcpyHostToDevice) == cudaSuccess);
        assert(cudaMemcpy(d_beta, beta.data(), sizeof(double) * n, cudaMemcpyHostToDevice) == cudaSuccess);
        s.robin_solve_device(d_sigma, d_beta, nullptr, nullptr, 1e-6, 0);   // deferred: no throw here
        const std::vector<double> w_c = CommitDatum(s);
        std::string message;
        try {
            (void)s.commit(w_c.data(), nullptr);
        } catch (const std::invalid_argument& e) {
            message = e.what();
        }
        std::printf("(e) the deferred input check: %s\n", message.c_str());
        assert(message.find("AirSolver::robin_solve: wall 3: beta 0 (must be > 0)") != std::string::npos);
        assert(cudaFree(d_sigma) == cudaSuccess && cudaFree(d_beta) == cudaSuccess);
    }
    {   // (f) Task 10's review M-2: the recentring flags' skip on (b)'s two pockets
        air::AirSolver s(air_test::PocketScene());
        (void)s.step_prescribed(0.0, 1e-3);
        (void)s.begin_prescribed(1e-3, 1e-3);   // the labelling: every component a group of its own, every pocket flagged
        bool skip_labelled = false, skip_solved = true, skip_committed = false;
        const bool labelled = air::RecentreFlagsMatchSkipped(s, &skip_labelled);
        const air::WallList walls = s.walls();
        const std::vector<double> nv = air::PrescribedNormalSpeeds(s);
        std::vector<double> beta(walls.n);
        for (int w = 0; w < walls.n; ++w)
            beta[w] = walls.host_walls[w].tau == 0 ? std::numeric_limits<double>::infinity()
                                                   : 0.08 * walls.host_walls[w].area * std::fabs(walls.host_walls[w].tau);
        s.robin_solve(nv.data(), beta.data(), nullptr, nullptr, nullptr);   // with gammas: the plate's Robin walls join the pockets
        const bool solved = air::RecentreFlagsMatchSkipped(s, &skip_solved);
        const std::vector<double> w_c = CommitDatum(s);
        (void)s.commit(w_c.data(), nullptr);
        const bool committed = air::RecentreFlagsMatchSkipped(s, &skip_committed);
        std::printf("(f) the recentring flags' skip: after the labelling %s (skipped %d); after a solve with gammas %s (skipped %d); after the "
                    "commit %s (skipped %d)\n", labelled ? "equal" : "differ", int(skip_labelled), solved ? "equal" : "differ", int(skip_solved),
                    committed ? "equal" : "differ", int(skip_committed));
        assert(labelled && skip_labelled && !solved && !skip_solved && committed && skip_committed);
    }
    {   // (g) Task 10's review M-3: a discard and a redo after the deferred throw, two tolerances, the 65th solve
        air::AirSolver s(air_test::PlateScene());
        s.set_cg_graph(true);
        const double h = 1e-3;
        double t = 0;
        for (int k = 0; k < 6; ++k, t += h) (void)s.step_prescribed(t, h);   // the ring full: flowmap_stride + 2 grids
        s.snapshot();
        (void)s.begin_prescribed(t, h);
        const air::WallList walls = s.walls();
        const int n = walls.n;
        assert(n > 3);
        std::vector<double> sigma(n, 0.0), beta(n);
        for (int w = 0; w < n; ++w) beta[w] = 0.08 * walls.host_walls[w].area * std::fabs(walls.host_walls[w].tau) + 1e-9;
        std::vector<double> bad = beta;
        bad[3] = 0.0;
        double* d_sigma = ToDevice(sigma);
        double* d_bad = ToDevice(bad);
        s.robin_solve_device(d_sigma, d_bad, nullptr, nullptr, 1e-6, 0);   // deferred: thrown at the commit
        std::string thrown;
        try {
            const std::vector<double> w_c = CommitDatum(s);
            (void)s.commit(w_c.data(), nullptr);
        } catch (const std::invalid_argument& e) {
            thrown = e.what();
        }
        assert(thrown.find("wall 3: beta 0 (must be > 0)") != std::string::npos);
        s.discard();   // back to the snapshot: the step is redone
        (void)s.begin_prescribed(t, h);
        assert(s.walls().n == n);
        double* d_beta = ToDevice(beta);
        s.robin_solve_device(d_sigma, d_beta, nullptr, nullptr, 1e-6, 0);
        s.robin_solve_device(d_sigma, d_beta, nullptr, nullptr, 1e-3, 0);
        for (int k = 2; k < 64; ++k) s.robin_solve_device(d_sigma, d_beta, nullptr, nullptr, 1e-2, 0);
        std::string refused;
        try {
            s.robin_solve_device(d_sigma, d_beta, nullptr, nullptr, 1e-2, 0);
        } catch (const std::logic_error& e) {
            refused = e.what();
        }
        assert(refused.find("Robin solve 65 (a step holds at most 64: kMaxRobinSolves)") != std::string::npos);
        std::vector<unsigned char> record(s.step_record_bytes());
        assert(cudaDeviceSynchronize() == cudaSuccess);
        assert(cudaMemcpy(record.data(), s.step_record_device(), record.size(), cudaMemcpyDeviceToHost) == cudaSuccess);
        std::vector<air::SolveInfo> solves(64);
        const int count = s.record_solves(record.data(), solves.data(), 64);
        assert(count == 64);
        const air::SolveInfo& tight = solves[0];
        const air::SolveInfo& loose = solves[1];
        assert(tight.converged == 1 && tight.residual <= 1e-6 && loose.converged == 1 && loose.residual <= 1e-3 && loose.iters < tight.iters);
        for (int k = 2; k < 64; ++k) assert(solves[k].converged == 1 && solves[k].residual <= 1e-2 && solves[k].iters == solves[2].iters);
        const std::vector<double> w_c = CommitDatum(s);
        const air::CommitInfo ci = s.commit(w_c.data(), nullptr);
        assert(ci.solve.converged == 1);
        std::printf("(g) the redo after the deferred throw (%s): committed; tol 1e-6: %d iterations, residual %.3g; tol 1e-3: %d, %.3g; 62 at 1e-2: "
                    "%d each; the 65th: %s\n", thrown.c_str(), tight.iters, tight.residual, loose.iters, loose.residual, solves[2].iters, refused.c_str());
        assert(cudaFree(d_sigma) == cudaSuccess && cudaFree(d_bad) == cudaSuccess && cudaFree(d_beta) == cudaSuccess);
    }
    std::printf("test_air_robin_device: OK\n");
    return 0;
}
