// S7 phase 2 Task 7 (spec 7.2; section 3.4's 7.2 row: "both satisfy the same criterion, r'D^-1r <= rel_tol r0'D^-1r0 in the block-Jacobi
// norm; Newton states within the Newton tolerance; the release step and a 100-step-stale factor converge"; section 11.2 modes 2 and 3).
// (a) the criterion: the plane, 12 steps on the factor path with debug_factor_crosscheck(true) (sampled at step 0, swapped at step 3):
//     every row's converged solves have rd_ratio <= rel_tol (1 + 1e-12) on both sides; on the factor's rows iters_run <= iters_bj
//     (amended by the controller on 2026-10-27: on every factor row whose iters_bj >= 20, and the sum of iters_run over the factor's
//     rows <= 0.5 x the sum of iters_bj; the rows exempted counted and printed).
// (b) a factor from before the first floor pairs (11.2 mode 3): v6a_landing.json's shell alone (no air) falling from rest at h =
//     1.28205e-4 s; a request at step 1,400, frozen after its swap; from the first step with a floor pair (stats pairs_ph > 0) for 20
//     steps: solve on the factor -> x_f, discard; block-Jacobi -> x_j, discard; block-Jacobi with debug_cold_variant(PerturbedPcg) ->
//     x_p, discard; then the factor's solve again and the commit; |x_f - x_j|_inf <= max(4 h vtol, 3 |x_j - x_p|_inf) at every step;
//     triggers(Iterations) >= 1 over the 20 steps.
// (c) the release (11.2 mode 3): cloth_hang.json with its corner regions held, the first released at step 10 (release_time edited in the
//     description: 10.5 h), the second held throughout; a factor sampled at step 2, frozen: at step 10 the solve converges (no cap, no
//     "PCG produced no iterate"), the still-held corner's solved positions equal its targets bit for bit (device_x_solved against
//     device_targets), triggers(HeldChanged) 1 at step 10; unfrozen: the swap of a factor with the new mask at step 13.
// (d) a 100-step-stale factor: twisting_cloth_easy.json (or, without its keyframes, cloth_hang.json's corners translating at 0.5 m/s
//     along y, test_stepper_solve_commit (g)'s motion) frozen on its step-0 factor for 100 steps: every solve converged, no cap;
//     triggers(Iterations) >= 1; the iterations a Newton step at steps 5 and 100 printed. Amended by the controller on 2026-10-27 (the
//     twist's stiffness rotates with the cloth: a frozen factor degrades below block-Jacobi and hit the PCG cap at step 76): strict on
//     cloth_hang's translating corners, always run; on twisting_cloth_easy.json (its keyframes generated when absent, with
//     test_stepper_device_newton's generator call) the rule as wired equal to the rule as defined (its first Iterations request at
//     the step the definition gives from the run's own per-Newton-step iterations, the crosscheck's rows) and that request's factor
//     in use (lag steps later) before the frozen path's first cap, asserted (no numeric step bound: the controller's ruling of
//     2026-10-28); the frozen factor's iterations and caps reported ("reported") beside a block-Jacobi twin's, every 10 steps.
// (e) 11.2 mode 2 on the factor PCG (Pcg on a BSR system of test_bsr_pcg's make_spd_blocks, copied verbatim, P-R11, its factor from a
//     ShellFactor sampled on its blocks): rel_tol 0 -> exactly max_iters (50) iterations, not converged; a NaN in b -> stopped at once,
//     not converged; b = 0 -> zero iterations, converged; on both the host path (solve_factor) and a captured WHILE graph.
// (f) the device decisions equal the host's on the factor path: two steppers (newton_on_device true, false) on the plane, 20 steps, the
//     same requests: the states bit for bit when s7_spsv_capture.json says "deterministic" (else max |dx| / max |x| <= 1e-12, printed),
//     inner_newton, pcg_iters_total and pcg_factor_solves equal.
// (g) a swap re-captures: on (f)'s device stepper, the Newton graph's captures at the swap step exceed the outer iterations' (the serial
//     in the generation), and the states after the swap equal the host stepper's (which calls swap_in directly).
// (h) the rule, host only: a scripted run of begin_solve / newton_step / sampled / swapped (step 0 First; the sample at sweep 1; the swap
//     at step 3; the window [5,6,5,7,5,6,5,6,5,6] -> T = max(10, 3 x 5.5) = 16.5; [17, 12, 17, 17] -> one Iterations request at the 4th;
//     a held change while a job is in flight -> served after the swap; a redo at h/2 -> use_factor false, no swap; age 200 -> Age; a
//     request finding no solve with the wall on -> sampled at the next step's first solve): every Plan field as scripted.
// How the cases are run, beyond the plan's lines (the implementer's choices, named in Task 7's report): the plane, cloth_hang (c) and
// (d) carry the wall term on all their cloth triangles (K_t = m_t I, n_t at x0, targets 0: test_shell_factor's walls), so that a request
// is served at the solve that makes it (P2-RA7: a sample waits for a solve with the wall term on, or the next step) and (c)'s swap lands
// at step 13; v6a's shell (b) has none (its fall would be slowed by the term's normal inertia): its request at step 1,400 is served
// there because it was made at step 0 (frozen until then). "s7_spsv_capture.json says deterministic" is the probe's recorded answer,
// the constant kSpsvDeterministic (folds-t7.md M10: the constants from section 3's record, not the JSON on disk). (g)'s "exceed" is read
// as "at least one capture an outer iteration at the swap step" (every outer iteration a new generation; the factor's serial in it).
// (e) also times the first launches after the factor's construction (folds-t7.md F1: the SpSV kernels loaded by the constructor).
// S7 phase 2 Task 9 (spec 7.2's (b2); folds-t9.md, Task 7's review M1-M3): the factor path's triangular solve is the supernodal one
// (b2) unless chosen otherwise (ShellFactor::Config::trsv, CS_FACTOR_TRSV=spsv): every case but (e) runs on it; (e) runs on (b2) and on
// (b1) in turn, and adds M1 (an indefinite operator: the breakdown inside a pass, on the host path and in the captured WHILE graph) and
// M2 (held rows with a factor sampled without them: r, z, p zero there after the solve; b's held rows ignored bit for bit); (c) adds M2's
// assertion on the release step's device state (the held rows of r, z and p 0); (a) asserts M3 (iv), the alternation from the
// crosscheck rows' order (read from the events); (g) adds M3 (i), a second swap (requested at step 8, swapped at step 11) and the
// captures counted there; (j) is new: M3 (ii) pcg_unfused_solves at a swap with a failed job, (iii) the superseded selectors in the
// stepper, (v) the sweep-0 factor's sample and use.
#undef NDEBUG
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <fem/wall_term.cuh>
#include <linsys/bsr.cuh>
#include <linsys/factor_device.h>
#include <linsys/pcg.cuh>
#include <linsys/shell_factor.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/newton_device.cuh>
#include <solver/stepper.h>
#include <Eigen/Geometry>   // cross()
#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace {

using cs::real;
using cs::real3;
static_assert(std::is_same_v<real, double>, "the factor path needs the double build (P2-RA15)");
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }
using Rule = cs::RefactorRule;

constexpr double kH = 1.28205e-4;

template <class T>
std::vector<T> down(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(T) * n, cudaMemcpyDeviceToHost));
    return h;
}
double max_abs_diff(const std::vector<real3>& a, const std::vector<real3>& b) {
    double d = 0;
    for (size_t i = 0; i < a.size(); ++i)
        d = std::max({d, std::abs(a[i].x - b[i].x), std::abs(a[i].y - b[i].y), std::abs(a[i].z - b[i].z)});
    return d;
}
bool same_bits(const std::vector<real3>& a, const std::vector<real3>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), sizeof(real3) * a.size()) == 0;
}

// The wall term on all the scene's cloth triangles (test_shell_factor's walls: K_t = m_t I, n_t at x0, targets 0); the arrays outlive
// the stepper's use of them
struct Walls {
    cs::DeviceArray<int3> ids;
    cs::DeviceArray<real3> normals;
    cs::DeviceArray<real> K, g;
    int n = 0;
};
std::unique_ptr<Walls> add_walls(cs::Stepper& st, const cs::Scene& sc) {
    auto W = std::make_unique<Walls>();
    st.enable_wall_term();
    const std::vector<real> mass = down(st.device_mass(), size_t(sc.n_vertices));
    std::vector<int3> h_ids;
    std::vector<real3> h_n;
    std::vector<real> h_K;
    for (size_t f = 0; f < sc.surf_tris.size(); ++f) {
        const cs::BodyInfo& bi = sc.bodies[size_t(sc.surf_tri_body[f])];
        if (bi.kind != cs::BodyKind::Deformable || bi.material_id < 0) continue;
        if (!cs::is_cloth_model(sc.materials[size_t(bi.material_id)].model)) continue;
        const auto& t = sc.surf_tris[f];
        const Eigen::Vector3d a = sc.x0.col(t[0]), b = sc.x0.col(t[1]), c = sc.x0.col(t[2]);
        const Eigen::Vector3d nn = (b - a).cross(c - a).normalized();
        const double m = (mass[size_t(t[0])] + mass[size_t(t[1])] + mass[size_t(t[2])]) / 3.0;
        h_ids.push_back(make_int3(t[0], t[1], t[2]));
        h_n.push_back(real3{nn.x(), nn.y(), nn.z()});
        for (double v : {m, 0.0, 0.0, m, 0.0, m}) h_K.push_back(v);
    }
    W->n = int(h_ids.size());
    W->ids.upload(h_ids);
    W->normals.upload(h_n);
    W->K.upload(h_K);
    W->g.resize(size_t(3) * size_t(std::max(W->n, 1)));
    W->g.zero();
    cs::WallTerm* w = st.wall_term();
    w->set_walls(W->n, W->ids.data(), W->normals.data(), W->K.data());
    w->throw_if_bad();
    w->set_targets(W->g.data());
    assert(w->enabled());
    return W;
}

cs::SceneDesc scene_desc(const std::string& config) {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + config);
    d.air.reset();   // the shell alone (a coupled config's bodies)
    d.simulation.save_bgeo = false;
    return d;
}

std::vector<real3> positions(const cs::Stepper& st) { return down(st.device_x_prev(), size_t(st.n_vertices())); }
std::vector<real3> solved(const cs::Stepper& st) { return down(st.device_x_solved(), size_t(st.n_vertices())); }

// ---------------------------------------------------------------------------------------------------------------------------------
// (a) the criterion on both sides of the crosscheck
void case_a() {
    const cs::Scene scene = cs::build_scene(scene_desc("aero/launch_e4.json"));
    cs::Stepper st(scene);
    st.set_time_based(true);
    st.set_step(kH);
    auto walls = add_walls(st, scene);
    st.set_shell_preconditioner(cs::ShellPreconditioner::Factor);
    st.debug_factor_crosscheck(true);
    const double rel = scene.desc.linear_solver.rel_tol;
    int rows = 0, on_factor = 0, worse = 0, exempt = 0;
    double worst_run = 0, worst_bj = 0;
    long long it_run = 0, it_bj = 0;
    for (int k = 0; k < 12; ++k) {
        st.step();
        for (const cs::Stepper::FactorCrosscheckRow& r : st.take_factor_crosscheck_rows()) {
            // folds-t9.md M3 (iv) (P2-RA14's alternation): the order the events show, the run's first on even crosschecked Newton steps
            if (r.order != rows % 2)
                std::printf("(a) crosschecked Newton step %d: the events' order %d, expected %d\n", rows, r.order, rows % 2);
            assert(r.order == rows % 2);
            ++rows;
            if (r.conv_run) {
                worst_run = std::max(worst_run, r.rd_ratio_run / rel);
                assert(r.rd_ratio_run <= rel * (1 + 1e-12));
            }
            if (r.conv_bj) {
                worst_bj = std::max(worst_bj, r.rd_ratio_bj / rel);
                assert(r.rd_ratio_bj <= rel * (1 + 1e-12));
            }
            if (r.on_factor) {
                ++on_factor;
                it_run += r.iters_run, it_bj += r.iters_bj;
                if (r.iters_bj < 20) ++exempt;   // the controller's amended clause: the per-row test where block-Jacobi needs >= 20
                if (r.iters_bj >= 20 && r.iters_run > r.iters_bj) {
                    ++worse;
                    std::printf("(a) step %d solve %d Newton step %d: the factor %d iterations (factor_age %d, stale %d), block-Jacobi %d; "
                                "rd/rd0 %.3e and %.3e\n", k, r.solve, r.newton, r.iters_run, r.factor_age, r.stale, r.iters_bj,
                                r.rd_ratio_run, r.rd_ratio_bj);
                }
                assert(k >= 3);   // swapped at step 3
            }
        }
        if (k == 0) assert(st.shell_factor()->job_in_flight() && st.shell_factor()->job_step() == 0);   // sampled at step 0
        if (k == 3) assert(st.shell_factor()->has_factor() && st.shell_factor()->factor_step() == 0 && st.factor_age() == 3);
    }
    std::printf("(a) the plane, 12 steps under the crosscheck: %d Newton steps (%d on the factor, from step 3); the largest rd/rd0 over "
                "rel_tol %.6f on the run's converged solves, %.6f on block-Jacobi's (bound 1 + 1e-12); on the factor's rows %lld "
                "iterations against block-Jacobi's %lld (bound 0.5 x: %.3f), %d rows with more among those where block-Jacobi took >= 20 "
                "(%d rows exempted, block-Jacobi < 20)\n", rows, on_factor, worst_run, worst_bj, it_run, it_bj,
                it_bj > 0 ? double(it_run) / double(it_bj) : 0.0, worse, exempt);
    std::printf("(a) %s\n", st.factor_crosscheck_text().c_str());
    std::printf("(a) the alternation (folds-t9.md M3 (iv)): the events' order on all %d crosschecked Newton steps the run's first on the "
                "even ones, block-Jacobi's first on the odd ones\n", rows);
    // the controller's amended clause (2026-10-27): per row where block-Jacobi took >= 20 iterations, and the sums within 0.5 x
    assert(rows > 0 && on_factor > 0 && worse == 0 && 2 * it_run <= it_bj);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (b) a factor from before the first floor pairs
void case_b() {
    const cs::SceneDesc desc = scene_desc("aero/v6a_landing.json");
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper st(scene);
    st.set_time_based(true);
    st.set_step(kH);
    st.set_shell_preconditioner(cs::ShellPreconditioner::Factor);
    st.debug_factor_freeze(true);   // the step-0 request held until step 1,400
    const auto t0 = Clock::now();
    for (int k = 0; k < 1400; ++k) st.step();
    st.debug_factor_freeze(false);
    st.step();   // step 1,400: the sample
    st.debug_factor_freeze(true);
    assert(st.shell_factor()->job_in_flight() && st.shell_factor()->job_step() == 1400);
    int k = 1401;
    for (; k < 4000; ++k) {
        st.step();
        if (st.last_stats().pairs_ph > 0) break;
    }
    assert(k < 4000 && k >= 1403 && st.shell_factor()->factor_step() == 1400);
    const int first_pair = k;
    const double h = kH, vtol = desc.newton.increment_velocity_tol;
    const Rule& rule = *st.refactor_rule();
    const long long it0 = rule.triggers(Rule::Iterations);
    double worst = 0, d_max = 0, dp_max = 0;
    for (int s = 0; s < 20; ++s) {
        st.solve();
        const std::vector<real3> x_f = solved(st);
        const int it_f = st.last_stats().pcg_iters_total, fs = st.last_stats().pcg_factor_solves;
        st.discard();
        st.debug_force_block_jacobi(true);
        st.solve();
        const std::vector<real3> x_j = solved(st);
        st.discard();
        st.debug_cold_variant(cs::Stepper::ColdVariant::PerturbedPcg);
        st.solve();
        const std::vector<real3> x_p = solved(st);
        st.discard();
        st.debug_force_block_jacobi(false);
        st.solve();
        const std::vector<real3> x_f2 = solved(st);
        st.commit();
        assert(same_bits(x_f, x_f2) && fs > 0);   // the same inputs, the same bits
        const double d = max_abs_diff(x_f, x_j), dp = max_abs_diff(x_j, x_p);
        const double tol = std::max(4 * h * vtol, 3 * dp);
        worst = std::max(worst, d / tol);
        d_max = std::max(d_max, d), dp_max = std::max(dp_max, dp);
        if (s == 0 || s == 19)
            std::printf("(b) step %d: |x_f - x_j| %.3e m, |x_j - x_p| %.3e m, tol %.3e m; the factor's PCG %d iterations\n",
                        first_pair + 1 + s, d, dp, tol, it_f);
        assert(d <= tol);
    }
    const long long it1 = rule.triggers(Rule::Iterations);
    std::printf("(b) v6a's shell: the first floor pair at step %d (the factor sampled at step 1,400, swapped at 1,403, frozen); 20 steps: "
                "the largest |x_f - x_j| / max(4 h vtol, 3 |x_j - x_p|) %.3f (|x_f - x_j| up to %.3e m, |x_j - x_p| up to %.3e m, "
                "4 h vtol %.3e m); triggers(Iterations) %lld -> %lld; %.1f s\n", first_pair, worst, d_max, dp_max, 4 * h * vtol, it0, it1,
                ms_since(t0) / 1000.0);
    assert(it1 - it0 >= 1);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (c) the release step on a pre-release factor
void case_c() {
    for (int run = 0; run < 2; ++run) {   // 0: frozen through step 12; 1: unfrozen at step 10
        cs::SceneDesc desc = scene_desc("cloth_hang.json");
        const double h = desc.simulation.dt;
        assert(desc.bodies[0].dirichlet.size() == 2);
        desc.bodies[0].dirichlet[0].release_time = 10.5 * h;   // released at step 10 (t_end = 11 h)
        desc.bodies[0].dirichlet[1].release_time = 1e9;        // held throughout
        const cs::Scene scene = cs::build_scene(desc);
        cs::Stepper st(scene);
        st.set_time_based(true);
        auto walls = add_walls(st, scene);
        st.set_shell_preconditioner(cs::ShellPreconditioner::Factor);
        st.debug_factor_freeze(true);
        const int max_iters = desc.linear_solver.max_iters;
        const Rule& rule = *st.refactor_rule();
        const cs::ShellFactor& F = *st.shell_factor();
        std::vector<int> pre_mask;
        for (int k = 0; k <= 13; ++k) {
            if (k == 2) st.debug_factor_freeze(false);
            if (k == 10 && run == 1) st.debug_factor_freeze(false);
            st.solve();
            const cs::StepStats s = st.last_stats();
            assert(!s.hit_iteration_cap && s.pcg_iters_total < s.inner_newton * max_iters);
            if (k == 2) pre_mask = st.held_host();
            if (k == 10) {
                const std::vector<int> held = st.held_host();
                const std::vector<real3> x = solved(st), tg = down(st.device_targets(), size_t(st.n_vertices()));
                int still = 0, bad = 0;
                for (size_t v = 0; v < held.size(); ++v)
                    if (held[v]) {
                        ++still;
                        if (std::memcmp(&x[v], &tg[v], sizeof(real3)) != 0) ++bad;
                    }
                std::printf("(c) run %d (%s): step 10, the release: the solve converged on the factor sampled at step %lld (its mask "
                            "%s the step's), %d Newton steps, %d PCG iterations (%d on the factor's path); the %d still-held vertices' "
                            "solved positions %s their targets; triggers(HeldChanged) %lld\n", run, run ? "unfrozen at step 10" : "frozen",
                            F.factor_step(), F.factor_held() == held ? "EQUALS" : "differs from", s.inner_newton, s.pcg_iters_total,
                            s.pcg_factor_solves, still, bad ? "DIFFER FROM" : "equal bit for bit", rule.triggers(Rule::HeldChanged));
                assert(still > 0 && bad == 0 && F.factor_step() == 2 && F.factor_held() == pre_mask && F.factor_held() != held &&
                       s.pcg_factor_solves > 0 && rule.triggers(Rule::HeldChanged) == 1);
                // folds-t9.md M2: the PCG's device state after the solve, the held rows of r, z and p exactly 0
                std::vector<real3> r, z, p;
                st.debug_pcg_vectors(r, z, p);
                int nonzero = 0, rows_held = 0;
                for (size_t v = 0; v < held.size() && v < r.size(); ++v)
                    if (held[v]) {
                        ++rows_held;
                        for (const real3* q : {&r[v], &z[v], &p[v]})
                            if (q->x != 0 || q->y != 0 || q->z != 0) ++nonzero;
                    }
                std::printf("(c) run %d: the PCG's last solve left r, z and p %s on the %d held rows (folds-t9.md M2)\n", run,
                            nonzero ? "NON-ZERO" : "exactly 0", rows_held);
                assert(rows_held > 0 && nonzero == 0);
            }
            st.commit();
            if (k == 2) st.debug_factor_freeze(true);   // after the sample at step 2
            if (run == 0 && k > 10) assert(rule.triggers(Rule::HeldChanged) == 1 && F.factor_step() == 2);
        }
        if (run == 1) {
            std::printf("(c) run 1: after step 13 the factor in use was sampled at step %lld, its mask the released one: %s\n",
                        F.factor_step(), F.factor_held() == st.held_host() ? "yes" : "NO");
            assert(F.factor_step() == 10 && F.factor_held() == st.held_host() && st.factor_age() == 3);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (d) a 100-step-stale factor. One scene a run, beside a block-Jacobi twin stepped in lockstep (the same scene and walls, no factor):
// every 10 steps both PCGs' iterations a Newton step printed; the factor's caps (outer, PCG) counted; the step of rule (2)'s first
// Iterations request. `strict`: every solve converged, no cap, asserted (the controller's ruling of 2026-10-27: on a translating scene)
struct StaleResult {
    int caps = 0, first_cap = -1, first_request = -1, defined_request = -1;
    double per5 = 0, per100 = 0;
    long long iterations_requests = 0;
};
StaleResult run_stale(cs::SceneDesc desc, const char* what, bool strict) {
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper st(scene), bj(scene);
    st.set_time_based(true);
    bj.set_time_based(true);
    auto walls = add_walls(st, scene);
    auto walls_bj = add_walls(bj, scene);
    st.set_shell_preconditioner(cs::ShellPreconditioner::Factor);
    // the crosscheck's rows give every Newton step's iterations (the run's own solve, its solution kept; test-only): rule (2)'s
    // definition recomputed from them below
    st.debug_factor_crosscheck(true);
    const int max_iters = desc.linear_solver.max_iters;
    st.step();   // step 0: the sample
    bj.step();
    (void)st.take_factor_crosscheck_rows();
    st.debug_factor_freeze(true);
    StaleResult res;
    std::vector<std::pair<int, int>> on_factor;   // (step, iterations) of every Newton step on the factor, in order
    const char* tag = strict ? "" : " (reported)";
    for (int k = 1; k <= 103; ++k) {
        st.step();
        bj.step();
        for (const cs::Stepper::FactorCrosscheckRow& r : st.take_factor_crosscheck_rows())
            if (r.on_factor) on_factor.emplace_back(k, r.iters_run);
        const cs::StepStats s = st.last_stats();
        const cs::StepStats b = bj.last_stats();
        const bool cap = s.hit_iteration_cap || s.pcg_iters_total >= s.inner_newton * max_iters;
        if (cap) {
            ++res.caps;
            if (res.first_cap < 0) res.first_cap = k;
        }
        if (res.first_request < 0 && st.refactor_rule()->triggers(Rule::Iterations) > 0) res.first_request = k;
        if (k % 10 == 0 || (cap && res.caps <= 3))
            std::printf("(d) %s%s, step %d: the factor (age %d) %.2f PCG iterations a Newton step over %d Newton steps%s; block-Jacobi %.2f "
                        "over %d\n", what, tag, k, st.factor_age(), s.pcg_iters_avg, s.inner_newton,
                        cap ? (s.hit_iteration_cap ? " (THE OUTER CAP)" : " (A PCG CAP)") : "", b.pcg_iters_avg, b.inner_newton);
        if (strict) assert(!cap);
        if (k >= 3) assert(s.pcg_factor_solves == s.inner_newton);   // every Newton step on the step-0 factor
        if (k == 5) res.per5 = s.pcg_iters_avg;
        if (k == 100) res.per100 = s.pcg_iters_avg;
    }
    res.iterations_requests = st.refactor_rule()->triggers(Rule::Iterations);
    // rule (2) as defined (spec 7.2, the controller's ruling of 2026-10-27 on (d)): T = max(t_min, t_factor x the median of the first
    // `window` Newton steps on the factor), the first request at the second of two consecutive Newton steps above T
    const Rule::Config rc{};
    double T = -1;
    if (int(on_factor.size()) >= rc.window) {
        std::vector<int> w;
        for (int i = 0; i < rc.window; ++i) w.push_back(on_factor[size_t(i)].second);
        std::sort(w.begin(), w.end());
        const size_t m = w.size();
        const double med = (m % 2) ? double(w[m / 2]) : 0.5 * (double(w[m / 2 - 1]) + double(w[m / 2]));
        T = std::max(rc.t_min, rc.t_factor * med);
        int above = 0;
        for (size_t i = size_t(rc.window); i < on_factor.size() && res.defined_request < 0; ++i) {
            above = double(on_factor[i].second) > T ? above + 1 : 0;
            if (above >= 2) res.defined_request = on_factor[i].first;
        }
    }
    std::printf("(d) %s%s, frozen on its step-0 factor for 100 steps (to step 103, factor_age %d): %d steps with a cap (the first at step %d); "
                "the PCG iterations a Newton step %.2f at step 5, %.2f at step 100; rule (2)'s first Iterations request at step %d (as "
                "defined, T = %.1f from the first %d Newton steps on the factor: step %d), %lld in all\n", what, tag, st.factor_age(),
                res.caps, res.first_cap, res.per5, res.per100, res.first_request, T, rc.window, res.defined_request,
                res.iterations_requests);
    assert(st.shell_factor()->factor_step() == 0 && st.factor_age() == 103 && res.iterations_requests >= 1);
    assert(res.first_request >= 1 && res.first_request == res.defined_request);   // the rule as wired is the rule as defined
    return res;
}

// test_stepper_device_newton's generator call, copied (Task 15's review M-3; P-R11): the twisting cloth's keyframes (gitignored) made
// once when absent, the committed OBJ the generator rewrites unchanged; false when the generator cannot run. The generator runs through
// uv in tool/plane's environment (Task 7's review M5, folded into Task 8): a bare `python` is the Microsoft Store stub on this machine,
// and a twist half that could not run makes the test exit 77 (ctest's SKIP_RETURN_CODE), never 0
int g_skipped = 0;
std::string file_bytes(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
bool generate_keyframes() {
    static int done = -1;
    if (done >= 0) return done == 1;
    const std::string asset = CS_TEST_ASSET_DIR, obj = asset + "twisting_cloth/sheet_50x50.obj";
    const std::string before = file_bytes(obj);
    const std::string cmd = "uv run --frozen --project \"" + asset + "../tool/plane\" python \"" + asset + "../tool/gen_twisting_cloth.py\"";
    std::printf("the twisting cloth's keyframes are absent: %s\n", cmd.c_str());
    std::fflush(stdout);
    const int rc = std::system(cmd.c_str());
    const std::string after = file_bytes(obj);
    if (rc == 0 && !before.empty() && after != before) {
        std::fprintf(stderr, "test_shell_factor_pcg: the generator rewrote %s with other bytes than the committed file's\n", obj.c_str());
        std::exit(1);
    }
    done = rc == 0 ? 1 : 0;
    if (rc != 0) std::printf("the generator exited with %d\n", rc);
    return done == 1;
}
bool keyframes_present(const cs::SceneDesc& d) {
    for (const cs::BodyDesc& b : d.bodies)
        for (const cs::DirichletDesc& dc : b.dirichlet)
            if (!dc.motion.keyframe_file.empty() && !std::filesystem::exists(dc.motion.keyframe_file)) return false;
    return true;
}

void case_d() {
    // the controller's ruling of 2026-10-27 on (d): strict on cloth_hang.json's corners translating at 0.5 m/s along y (test_stepper_
    // solve_commit (g)'s motion), always run
    cs::SceneDesc hang = scene_desc("cloth_hang.json");
    for (cs::DirichletDesc& r : hang.bodies[0].dirichlet) {
        r.motion.type = cs::MotionDesc::Type::Translation;
        r.motion.velocity = cs::Vec3(0.0, 0.5, 0.0);
    }
    (void)run_stale(hang, "cloth_hang.json, its corners translating", /*strict=*/true);
    // ... and on twisting_cloth_easy.json (its keyframes generated when absent, as test_stepper_device_newton does): rule (2)'s first
    // Iterations request where its definition fires (asserted in run_stale) and its factor in use before the frozen path's first cap;
    // the frozen factor's iterations and its caps reported beside block-Jacobi's, the measured degradation of a frozen factor under
    // rotation
    cs::SceneDesc twist = scene_desc("twisting_cloth_easy.json");
    if (!keyframes_present(twist)) (void)generate_keyframes();
    if (!keyframes_present(twist)) {
        std::printf("(d) twisting_cloth_easy.json: SKIPPED (its keyframes are absent and the generator could not make them)\n");
        ++g_skipped;
        return;
    }
    const StaleResult r = run_stale(twist, "twisting_cloth_easy.json", /*strict=*/false);
    // the controller's ruling: a refactor the rule requested would be in use (lag steps after the request) before the frozen path fails
    const int lag = Rule::Config{}.lag;
    std::printf("(d) twisting_cloth_easy.json: rule (2)'s first Iterations request at step %d, its factor in use from step %d at the latest, "
                "the frozen factor's first cap at step %d\n", r.first_request, r.first_request + lag, r.first_cap);
    assert(r.first_cap < 0 || r.first_request + lag < r.first_cap);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (e) section 11.2 mode 2 on the factor PCG. test_bsr_pcg's scene and blocks, copied verbatim (P-R11)
cs::Scene make_random_scene(int n_vertices, int n_free, int n_tets, std::uint64_t seed)
{
    cs::Scene s;
    s.n_vertices = n_vertices;
    s.n_free = n_free;
    s.n_body_vertices = n_vertices;
    s.n_tets = n_tets;
    s.tets.resize(static_cast<std::size_t>(n_tets));
    std::mt19937_64 rng(seed);
    std::uniform_int_distribution<int> pick(0, n_vertices - 1);
    for (int t = 0; t < n_tets; ++t) {
        std::array<int, 4> v{};
        for (int a = 0; a < 4; ++a) {
            bool dup = true;
            while (dup) {
                v[a] = pick(rng);
                dup = false;
                for (int k = 0; k < a; ++k) dup = dup || (v[k] == v[a]);
            }
        }
        s.tets[static_cast<std::size_t>(t)] = v;
    }
    return s;
}

std::vector<real> make_spd_blocks(const cs::BsrPattern& P, std::uint64_t seed, double margin = 0.10)
{
    const int n = P.n_rows;
    const std::vector<int> mirror = P.slot_mirror.download();
    const std::vector<int> diag = P.diag_slot.download();
    std::vector<real> blk(9 * static_cast<std::size_t>(P.n_blocks), real(0));
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);

    for (int r = 0; r < n; ++r)
        for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s) {
            const int c = P.h_col_idx[s];
            if (c < r) continue;  // written through its mirror
            if (c == r) {         // symmetric, diagonal entries filled in below
                const double x01 = u(rng), x02 = u(rng), x12 = u(rng);
                blk[9 * s + 1] = blk[9 * s + 3] = static_cast<real>(x01);
                blk[9 * s + 2] = blk[9 * s + 6] = static_cast<real>(x02);
                blk[9 * s + 5] = blk[9 * s + 7] = static_cast<real>(x12);
            } else {
                const int m = mirror[s];
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j) {
                        const real v = static_cast<real>(u(rng));
                        blk[9 * s + 3 * i + j] = v;
                        blk[9 * m + 3 * j + i] = v;  // transpose into the mirror
                    }
            }
        }

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    for (int r = 0; r < n; ++r)
        for (int i = 0; i < 3; ++i) {
            double abs_sum = 0.0;
            for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s)
                for (int j = 0; j < 3; ++j) abs_sum += std::fabs(static_cast<double>(blk[9 * s + 3 * i + j]));
            blk[9 * diag[r] + 3 * i + i] = static_cast<real>(abs_sum * (1.0 + margin * (0.5 + u01(rng))) + 1e-3);
        }
    return blk;
}

// S7 phase 2 Task 9: run for each triangular solve, (b2) the supernodal one (the run's default) and (b1) SpSV; and the folds:
// M1 (folds-t9.md): an indefinite operator (one diagonal block negated and scaled by 1e4 after the block-Jacobi weight was built on the
//     SPD blocks, so that r0'D r0 > 0 and r.z > 0 hold and the stop comes from p.Ap <= 0 inside a pass) on the host path and in the
//     captured WHILE graph: stopped with breakdown within max_iters passes (a pass entering done must write the condition, or the WHILE
//     node loops for ever);
// M2: held rows (every seventh row held through PcgOptions::held, the factor sampled without a held mask, so that P^-1 couples them):
//     after the solve, on the host path and in the WHILE graph, the held rows of r, z and p exactly 0 (Pcg::debug_vectors), and b's held
//     rows ignored: the solve with them random equals the solve with them 0 bit for bit (x and the iterations).
void case_e_one(int trsv) {
    const char* kind = trsv ? "(b2)" : "(b1)";
    const cs::Scene scene = make_random_scene(700, 600, 1800, 0x7E57u);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    const int n = P.n_rows;
    // the factor of another SPD matrix on the same pattern (a stale preconditioner: the PCG takes iterations)
    cs::BsrMatrix B;
    B.init(P);
    B.blocks.upload(make_spd_blocks(P, 0xB0B0u));
    cs::ShellFactor::Config cfg;
    cfg.trsv = trsv;
    const auto t_ctor = Clock::now();
    cs::ShellFactor F(n, P.h_row_ptr, P.h_col_idx, {}, cfg);
    const double ctor_ms = ms_since(t_ctor);
    cs::FactorSources src;
    src.bsr_blocks = B.blocks.data();
    cs::FactorJob job;
    job.step = 0;
    job.h = kH;
    cs::Pcg pcg;
    F.sample(src, 0, job);
    assert(F.swap(pcg.stream()));
    // F1: the first launches after the construction (the SpSV kernels loaded by the constructor's solve pair; the factor PCG's by
    // Pcg::preload_factor_kernels), each timed on the host around a synchronisation, against the second
    cs::Pcg::preload_factor_kernels();
    const cs::FactorDevice& D = F.device();
    double first_ms = 0, second_ms = 0;
    for (int k = 0; k < 2; ++k) {
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        const auto t0 = Clock::now();
        D.solve_permuted(pcg.stream());
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg.stream()));
        (k == 0 ? first_ms : second_ms) = ms_since(t0);
    }
    assert(D.supernodal() == (trsv == 1));
    std::printf("(e) %s F1: the ShellFactor's construction %.1f ms; the first solve_permuted after it %.3f ms, the second %.3f ms (the "
                "solve kernels loaded by the constructor)\n", kind, ctor_ms, first_ms, second_ms);

    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(make_spd_blocks(P, 0x1234u));
    cs::bsr_build_block_jacobi(A, nullptr);
    cs::BsrOperator op(A);
    std::mt19937_64 rng(42);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<real3> hb(static_cast<size_t>(n));
    for (real3& v : hb) v = real3{u(rng), u(rng), u(rng)};
    cs::DeviceArray<real3> b, x;
    x.resize(size_t(n));
    struct Case {
        const char* what;
        double rel_tol;
        int nan_row;     // -1: none
        bool zero_b;
        int iters;       // expected
        bool converged;
    };
    const Case cases[3] = {{"rel_tol 0", 0.0, -1, false, 50, false}, {"a NaN in b", 1e-4, 17, false, 0, false},
                           {"b = 0", 1e-4, -1, true, 0, true}};
    for (const Case& c : cases) {
        std::vector<real3> hb_c = hb;
        if (c.nan_row >= 0) hb_c[size_t(c.nan_row)].y = std::numeric_limits<double>::quiet_NaN();
        if (c.zero_b) std::fill(hb_c.begin(), hb_c.end(), real3{0, 0, 0});
        b.upload(hb_c);
        cs::PcgOptions opt;
        opt.rel_tol = c.rel_tol;
        opt.max_iters = 50;
        opt.factor = &D;
        // the host path: solve_factor through Pcg::solve (solve_dispatch sends opt.factor there first)
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), b.data(), x.data(), opt);
        // a captured WHILE graph: NewtonSequence (the stepper's GraphWhileHost) captures the factor PCG's prologue and WHILE node
        assert(pcg.prepare_factor_async(op, opt));
        cs::NewtonSequence seq;
        seq.run(pcg.stream(), 0x5EEDu, /*sized=*/true, [](cudaStream_t) {},
                [&](cudaStream_t) { pcg.solve_factor_async(op, A.diag_inv.data(), b.data(), x.data(), opt, &seq); },
                [](cudaStream_t) {});
        assert(seq.captures() == 1 && seq.replays() == 1 && seq.direct_runs() == 0);
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg.stream()));
        cs::PcgDeviceState S{};
        CS_CUDA_CHECK(cudaMemcpy(&S, pcg.device_state(), sizeof S, cudaMemcpyDeviceToHost));
        std::printf("(e) %s %s: the host path %d iterations, converged %s, breakdown %s, factor %s; the WHILE graph %d iterations, converged "
                    "%s (expected %d, %s)\n", kind, c.what, st.iterations, st.converged ? "true" : "false", st.breakdown ? "true" : "false",
                    st.factor ? "true" : "false", S.iter, S.converged ? "true" : "false", c.iters, c.converged ? "converged" : "not");
        assert(st.factor && st.iterations == c.iters && st.converged == c.converged);
        assert(S.iter == c.iters && (S.converged != 0) == c.converged && S.done == 1 && S.use_rd == 1);
        // the controller's ruling on F3: one pair of triangular solves a pass, the passes the iterations (no pair in the prologue)
        assert(st.factor_pairs == c.iters && S.passes == c.iters);
    }
    // the direct loop (a run outside any capture, one readback an iteration) against the host path, bit for bit
    {
        b.upload(hb);
        cs::PcgOptions opt;
        opt.rel_tol = 1e-10;
        opt.max_iters = 200;
        opt.factor = &D;
        cs::DeviceArray<real3> x2;
        x2.resize(size_t(n));
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), b.data(), x.data(), opt);
        assert(pcg.prepare_factor_async(op, opt));
        pcg.solve_factor_async(op, A.diag_inv.data(), b.data(), x2.data(), opt, nullptr);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        cs::PcgDeviceState S{};
        CS_CUDA_CHECK(cudaMemcpy(&S, pcg.device_state(), sizeof S, cudaMemcpyDeviceToHost));
        const std::vector<real3> a = down(x.data(), size_t(n)), c = down(x2.data(), size_t(n));
        std::printf("(e) %s rel_tol 1e-10: the host path %d iterations (converged %s, sqrt(rd/rd0) %.3e), the direct loop %d iterations: "
                    "x %s\n", kind, st.iterations, st.converged ? "true" : "false", st.preconditioned_ratio, S.iter,
                    same_bits(a, c) ? "bit for bit" : "DIFFERS");
        std::printf("(e) %s the pairs of triangular solves: the host path %d, the direct loop %d (one a pass, the iterations)\n", kind,
                    st.factor_pairs, S.passes);
        assert(st.converged && S.iter == st.iterations && same_bits(a, c) && st.factor_pairs == st.iterations && S.passes == S.iter);
    }
    // the WHILE graph of a solve: the prologue and the WHILE node captured by NewtonSequence, launched once; its device state
    const auto graph_solve = [&](const cs::LinearOperator& o, const real3* bb, real3* xx, const cs::PcgOptions& opt) {
        assert(pcg.prepare_factor_async(o, opt));
        cs::NewtonSequence seq;
        seq.run(pcg.stream(), 0x5EEDu, /*sized=*/true, [](cudaStream_t) {},
                [&](cudaStream_t) { pcg.solve_factor_async(o, A.diag_inv.data(), bb, xx, opt, &seq); }, [](cudaStream_t) {});
        assert(seq.captures() == 1 && seq.replays() == 1 && seq.direct_runs() == 0);
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg.stream()));
        cs::PcgDeviceState S{};
        CS_CUDA_CHECK(cudaMemcpy(&S, pcg.device_state(), sizeof S, cudaMemcpyDeviceToHost));
        return S;
    };
    // folds-t9.md M1: an indefinite operator, the breakdown inside a pass
    {
        std::vector<real> blk = make_spd_blocks(P, 0x1234u);   // A's blocks; A.diag_inv (D) stays the SPD one's
        const std::vector<int> diag = P.diag_slot.download();
        for (int e = 0; e < 9; ++e) blk[9 * size_t(diag[17]) + size_t(e)] *= real(-1e4);
        cs::BsrMatrix Ai;
        Ai.init(P);
        Ai.blocks.upload(blk);
        cs::BsrOperator opi(Ai);
        b.upload(hb);
        cs::PcgOptions opt;
        opt.rel_tol = 1e-10;
        opt.max_iters = 50;
        opt.factor = &D;
        const cs::PcgStats st = pcg.solve(opi, A.diag_inv.data(), b.data(), x.data(), opt);
        const cs::PcgDeviceState S = graph_solve(opi, b.data(), x.data(), opt);
        std::printf("(e) %s an indefinite operator (one diagonal block negated, x 1e4; folds-t9.md M1): the host path stopped after %d "
                    "iterations and %d passes, breakdown %s, converged %s; the WHILE graph %d iterations and %d passes, breakdown %s, done "
                    "%d\n", kind, st.iterations, st.factor_pairs, st.breakdown ? "true" : "false", st.converged ? "true" : "false", S.iter,
                    S.passes, S.breakdown ? "true" : "false", S.done);
        // the breakdown inside a pass: the pass counted (its pair of solves spent), no iteration completed by it
        assert(st.breakdown && !st.converged && st.iterations < 50 && st.factor_pairs == st.iterations + 1);
        assert(S.breakdown == 1 && S.done == 1 && S.converged == 0 && S.iter == st.iterations && S.passes == S.iter + 1);
    }
    // folds-t9.md M2: the held rows
    {
        std::vector<int> hheld(static_cast<size_t>(n), 0);
        for (int i = 0; i < n; i += 7) hheld[size_t(i)] = 1;
        cs::DeviceArray<int> held;
        held.upload(hheld);
        std::vector<real3> hb0 = hb;
        for (int i = 0; i < n; ++i)
            if (hheld[size_t(i)]) hb0[size_t(i)] = real3{0, 0, 0};
        cs::PcgOptions opt;
        opt.rel_tol = 1e-8;
        opt.max_iters = 200;
        opt.factor = &D;
        opt.held = held.data();
        cs::DeviceArray<real3> b0, x0, xg;
        b0.upload(hb0);
        x0.resize(size_t(n));
        xg.resize(size_t(n));
        b.upload(hb);
        int bad = 0;
        const auto held_zero = [&](const char* where) {
            std::vector<real3> r, z, p;
            pcg.debug_vectors(r, z, p);
            int nz = 0;
            for (int i = 0; i < n; ++i)
                if (hheld[size_t(i)])
                    for (const real3* q : {&r[size_t(i)], &z[size_t(i)], &p[size_t(i)]})
                        if (q->x != 0 || q->y != 0 || q->z != 0) ++nz;
            if (nz) std::printf("(e) %s %s: %d held-row entries of r, z, p NOT 0\n", kind, where, nz);
            bad += nz;
        };
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), b.data(), x.data(), opt);
        held_zero("the host path");
        const cs::PcgStats st0 = pcg.solve(op, A.diag_inv.data(), b0.data(), x0.data(), opt);
        const cs::PcgDeviceState S = graph_solve(op, b.data(), xg.data(), opt);
        held_zero("the WHILE graph");
        const std::vector<real3> xa = down(x.data(), size_t(n)), xb = down(x0.data(), size_t(n)), xc = down(xg.data(), size_t(n));
        std::printf("(e) %s every seventh row held, the factor sampled without a mask (folds-t9.md M2): r, z, p on the held rows %s after the "
                    "host path and the WHILE graph; b's held rows random against 0: %d and %d iterations, x %s; the WHILE graph %d "
                    "iterations, x %s\n", kind, bad ? "NOT 0" : "exactly 0", st.iterations, st0.iterations,
                    same_bits(xa, xb) ? "bit for bit" : "DIFFERS", S.iter, same_bits(xa, xc) ? "bit for bit the host path's" : "DIFFERS");
        assert(st.converged && st0.converged && bad == 0 && st.iterations == st0.iterations && same_bits(xa, xb));
        assert(S.converged == 1 && S.iter == st.iterations && same_bits(xa, xc));
    }
}

void case_e() {
    case_e_one(1);   // (b2), the run's default (Task 9)
    case_e_one(0);   // (b1)
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (f), (g) the device decisions against the host's on the factor path
void case_fg() {
    const cs::Scene scene = cs::build_scene(scene_desc("aero/launch_e4.json"));
    cs::Stepper host(scene), dev(scene), refused(scene);
    for (cs::Stepper* s : {&host, &dev, &refused}) {
        s->set_time_based(true);
        s->set_step(kH);
    }
    auto wh = add_walls(host, scene);
    auto wd = add_walls(dev, scene);
    auto wr = add_walls(refused, scene);
    dev.set_newton_on_device(true);
    // the refused branches forced (Task 4's switches): two graphs around the PCG's launch, no WHILE node; the factor's Newton steps then
    // run directly (the direct loop, one readback a pass)
    refused.set_newton_on_device(true);
    refused.newton_sequence().cooperative_in_graph = false;
    refused.newton_sequence().while_in_graph = false;
    for (cs::Stepper* s : {&host, &dev, &refused}) s->set_shell_preconditioner(cs::ShellPreconditioner::Factor);
    double worst = 0;
    long long factor_solves = 0;
    for (int k = 0; k < 20; ++k) {
        const int cap0 = dev.newton_sequence().captures();
        // folds-t9.md M3 (i): a second factor (requested at step 8, sampled there, swapped at step 11): the generation's serial past the
        // first swap
        if (k == 8)
            for (cs::Stepper* s : {&host, &dev, &refused}) s->debug_factor_request();
        host.step();
        dev.step();
        refused.step();
        assert(same_bits(positions(host), positions(refused)) && refused.last_stats().pcg_factor_solves == host.last_stats().pcg_factor_solves);
        const cs::StepStats& a = host.last_stats();
        const cs::StepStats& b = dev.last_stats();
        const std::vector<real3> xa = positions(host), xb = positions(dev);
        double xm = 0;
        for (const real3& v : xa) xm = std::max({xm, std::abs(v.x), std::abs(v.y), std::abs(v.z)});
        worst = std::max(worst, max_abs_diff(xa, xb) / xm);
        if (cs::kSpsvDeterministic) assert(same_bits(xa, xb));
        else assert(max_abs_diff(xa, xb) <= 1e-12 * xm);
        assert(a.inner_newton == b.inner_newton && a.pcg_iters_total == b.pcg_iters_total && a.pcg_factor_solves == b.pcg_factor_solves);
        assert(host.factor_age() == dev.factor_age());
        factor_solves += a.pcg_factor_solves;
        if (k == 3) {   // (g): the swap step
            const int captures = dev.newton_sequence().captures() - cap0;
            std::printf("(g) the swap at step 3: the device stepper's Newton graph captured %d times over the step's %d outer iterations "
                        "(%d Newton steps, all on the factor: %d); the states equal the host stepper's (swap_in on its own path): %s\n",
                        captures, b.outer_iters, b.inner_newton, b.pcg_factor_solves, same_bits(xa, xb) ? "bit for bit" : "within 1e-12");
            assert(captures >= b.outer_iters && b.pcg_factor_solves == b.inner_newton && dev.factor_age() == 3);
            assert(dev.shell_factor()->serial() == 1 && host.shell_factor()->serial() == 1);
        }
        if (k == 11) {   // folds-t9.md M3 (i): the second swap
            const int captures = dev.newton_sequence().captures() - cap0;
            std::printf("(g) the second swap at step 11 (the factor sampled at step 8, serial %d): the Newton graph captured %d times over "
                        "the step's %d outer iterations (%d Newton steps on the factor of %d); the states %s the host stepper's\n",
                        dev.shell_factor()->serial(), captures, b.outer_iters, b.pcg_factor_solves, b.inner_newton,
                        same_bits(xa, xb) ? "bit for bit" : "within 1e-12 of");
            assert(dev.shell_factor()->serial() == 2 && host.shell_factor()->serial() == 2 && dev.shell_factor()->factor_step() == 8);
            assert(captures >= b.outer_iters && b.pcg_factor_solves == b.inner_newton && dev.factor_age() == 3);
        }
    }
    std::printf("(f) the plane, 20 steps, newton_on_device true against false: the states %s (the largest max|dx|/max|x| %.3e), "
                "inner_newton, pcg_iters_total and pcg_factor_solves equal at every step (%lld Newton steps on the factor); the swaps "
                "at steps 3 and later, factor_age %d; the refused branches (no WHILE node: the factor's Newton steps direct, %d direct "
                "runs) bit for bit the host's\n", cs::kSpsvDeterministic ? "bit for bit" : "within 1e-12", worst, factor_solves,
                dev.factor_age(), refused.newton_sequence().direct_runs());
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (j) S7 phase 2 Task 9, folds-t9.md M3 (ii), (iii), (v): the factor path's paths no case ran (Task 7's review M3), on the plane with
// its walls. (ii) P2-RA16: a swap point reached with a failed job (debug_factor_fail_next(1): the step-0 job not positive definite) -
// the step-3 solve meant for the factor runs without it, its Newton steps counted in pcg_unfused_solves (>= 1), none before step 3.
// (iii) P2-RA15: a scene whose linear_solver says fused false - under s7's superseded selectors the stepper's record shows the fused
// kernel's solves anyway (pcg_fused_solves > 0), without them none. (v) P2-RA24: steps of two solves, the wall term off (sweep 0) then on
// (sweep 1): the sweep-0 factor sampled at step 0's sweep 0 and the first factor at its sweep 1, both swapped at step 3; from step 3 the
// wall-off solve on the sweep-0 factor, the wall-on solve on the first (Stepper::debug_last_solve_factor), block-Jacobi before.
void case_j() {
    {   // (ii)
        const cs::Scene scene = cs::build_scene(scene_desc("aero/launch_e4.json"));
        cs::Stepper st(scene);
        st.set_time_based(true);
        st.set_step(kH);
        auto walls = add_walls(st, scene);
        st.set_shell_preconditioner(cs::ShellPreconditioner::Factor);
        st.debug_factor_fail_next(1);
        long long before = 0, at3 = 0;
        int newton3 = 0;
        for (int k = 0; k < 4; ++k) {
            st.step();
            if (k < 3) before += st.last_stats().pcg_unfused_solves;
            else at3 = st.last_stats().pcg_unfused_solves, newton3 = st.last_stats().inner_newton;
        }
        const cs::ShellFactor& F = *st.shell_factor();
        std::printf("(j) (ii) the step-0 job failed at its swap (step 3; failures %lld, a factor in use %s): pcg_unfused_solves %lld at "
                    "step 3 (of its %d Newton steps), %lld at steps 0-2\n", F.stats().failures, F.has_factor() ? "yes" : "no", at3,
                    newton3, before);
        assert(F.stats().failures == 1 && !F.has_factor() && at3 >= 1 && before == 0);
    }
    {   // (iii)
        cs::SceneDesc d = scene_desc("aero/launch_e4.json");
        d.linear_solver.fused = false;
        const cs::Scene scene = cs::build_scene(d);
        cs::Stepper s7(scene), plain(scene);
        for (cs::Stepper* s : {&s7, &plain}) {
            s->set_time_based(true);
            s->set_step(kH);
        }
        auto w7 = add_walls(s7, scene);
        auto wp = add_walls(plain, scene);
        s7.set_solver_selectors_superseded(true);   // what the driver sets under s7 (P2-RA15)
        s7.step();
        plain.step();
        std::printf("(j) (iii) linear_solver.fused false: the superseded selectors (s7) %d fused solves of %d Newton steps; not superseded "
                    "%d fused, %d unfused of %d\n", s7.last_stats().pcg_fused_solves, s7.last_stats().inner_newton,
                    plain.last_stats().pcg_fused_solves, plain.last_stats().pcg_unfused_solves, plain.last_stats().inner_newton);
        assert(s7.last_stats().pcg_fused_solves > 0 && plain.last_stats().pcg_fused_solves == 0);
    }
    {   // (v)
        const cs::Scene scene = cs::build_scene(scene_desc("aero/launch_e4.json"));
        cs::Stepper st(scene);
        st.set_time_based(true);
        st.set_step(kH);
        auto walls = add_walls(st, scene);
        st.set_shell_preconditioner(cs::ShellPreconditioner::Factor);
        assert(st.sweep0_factor() != nullptr);
        cs::WallTerm* w = st.wall_term();
        int used[6][2] = {};
        for (int k = 0; k < 6; ++k) {
            w->enable(false);
            st.solve();
            used[k][0] = st.debug_last_solve_factor();
            w->enable(true);
            st.solve();
            used[k][1] = st.debug_last_solve_factor();
            st.commit();
            if (k == 0)
                assert(st.sweep0_factor()->job_in_flight() && st.sweep0_factor()->job_step() == 0 && st.shell_factor()->job_in_flight() &&
                       st.shell_factor()->job_step() == 0);
        }
        const cs::ShellFactor& F0 = *st.sweep0_factor();
        std::printf("(j) (v) the sweep-0 factor sampled at step 0 (in use: sampled at step %lld, serial %d; the first factor's %lld, serial "
                    "%d); the factor each solve used (0 none, 1 the first, 2 the sweep-0), wall off / on: ", F0.factor_step(), F0.serial(),
                    st.shell_factor()->factor_step(), st.shell_factor()->serial());
        for (int k = 0; k < 6; ++k) std::printf("step %d %d/%d%s", k, used[k][0], used[k][1], k < 5 ? ", " : "\n");
        assert(F0.factor_step() == 0 && F0.serial() == 1 && st.shell_factor()->factor_step() == 0);
        for (int k = 0; k < 6; ++k) assert(k < 3 ? (used[k][0] == 0 && used[k][1] == 0) : (used[k][0] == 2 && used[k][1] == 1));
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (h) the rule, scripted
void case_h() {
    const double h = kH;
    Rule R;
    auto plan = [&](long long step, bool first, bool wall, double hh, bool held, bool inflight, long long jstep, bool has, long long fstep,
                    double fh) { return R.begin_solve(step, first, wall, hh, held, inflight, jstep, has, fstep, fh); };
    auto expect = [](const Rule::Plan& p, bool swap, bool use, bool sample, Rule::Reason reason, const char* where) {
        if (p.swap != swap || p.use_factor != use || p.sample != sample || p.reason != reason) {
            std::fprintf(stderr, "(h) %s: plan swap %d use %d sample %d reason %d, expected %d %d %d %d\n", where, p.swap, p.use_factor,
                         p.sample, int(p.reason), swap, use, sample, int(reason));
            assert(false);
        }
    };
    // step 0: First at sweep 0 (wall off): not sampled; sweep 1 (wall on): sampled
    expect(plan(0, true, false, h, false, false, -1, false, -1, 0), false, false, false, Rule::First, "step 0 sweep 0");
    expect(plan(0, false, true, h, false, false, -1, false, -1, 0), false, false, true, Rule::First, "step 0 sweep 1");
    R.sampled(0);
    assert(R.triggers(Rule::First) == 1 && R.pending() == Rule::None);
    // steps 1, 2: the job in flight, block-Jacobi
    for (long long s = 1; s <= 2; ++s) {
        expect(plan(s, true, false, h, false, true, 0, false, -1, 0), false, false, false, Rule::None, "steps 1-2 sweep 0");
        expect(plan(s, false, true, h, false, true, 0, false, -1, 0), false, false, false, Rule::None, "steps 1-2 sweep 1");
    }
    // step 3: the swap at the step's first solve, the factor used from it
    expect(plan(3, true, false, h, false, true, 0, false, -1, 0), true, true, false, Rule::None, "step 3 sweep 0");
    R.swapped(3);
    expect(plan(3, false, true, h, false, false, -1, true, 0, h), false, true, false, Rule::None, "step 3 sweep 1");
    // rule (2): the window [5,6,5,7,5,6,5,6,5,6] -> T = max(10, 3 x 5.5) = 16.5
    for (int it : {5, 6, 5, 7, 5, 6, 5, 6, 5, 6}) R.newton_step(it, true);
    R.newton_step(100, false);   // a Newton step off the factor counts for nothing
    assert(R.threshold() == 16.5);
    // [17, 12, 17, 17] -> one Iterations request at the 4th
    R.newton_step(17, true), R.newton_step(12, true), R.newton_step(17, true);
    assert(R.triggers(Rule::Iterations) == 0);
    R.newton_step(17, true);
    assert(R.triggers(Rule::Iterations) == 1 && R.pending() == Rule::Iterations);
    // served at the next solve with the wall on (step 3's next sweep)
    expect(plan(3, false, true, h, false, false, -1, true, 0, h), false, true, true, Rule::Iterations, "step 3 sweep 2");
    R.sampled(3);
    // a held change while the job (step 3's) is in flight -> held, served after the swap at step 6
    expect(plan(4, true, false, h, true, true, 3, true, 0, h), false, true, false, Rule::HeldChanged, "step 4: held change, job in flight");
    expect(plan(4, false, true, h, true, true, 3, true, 0, h), false, true, false, Rule::HeldChanged, "step 4 sweep 1");
    expect(plan(5, true, false, h, true, true, 3, true, 0, h), false, true, false, Rule::HeldChanged, "step 5");
    assert(R.triggers(Rule::HeldChanged) == 1);   // one request until a sample takes the new mask
    expect(plan(6, true, false, h, true, true, 3, true, 0, h), true, true, false, Rule::HeldChanged, "step 6: the swap (wall off)");
    R.swapped(6);
    expect(plan(6, false, true, h, true, false, -1, true, 3, h), false, true, true, Rule::HeldChanged, "step 6 sweep 1: served");
    R.sampled(6);
    assert(R.triggers(Rule::HeldChanged) == 1);
    // a redo at h / 2 at step 9 (the job's swap step): the first attempt swapped; the redo's solve uses block-Jacobi and swaps nothing
    expect(plan(9, true, false, h, false, true, 6, true, 3, h), true, true, false, Rule::None, "step 9: the swap");
    R.swapped(9);
    expect(plan(9, true, false, 0.5 * h, false, false, -1, true, 6, h), false, false, false, Rule::None, "step 9: the redo at h/2");
    expect(plan(9, false, true, 0.5 * h, false, false, -1, true, 6, h), false, false, false, Rule::None, "step 9: the redo's sweep 1");
    // a frame's landing moves h by round-off: the factor stays (P2-RA18)
    expect(plan(10, true, false, h * (1 + 1e-9), false, false, -1, true, 6, h), false, true, false, Rule::None, "step 10: landing h");
    // age 200 -> Age (the factor sampled at step 6)
    expect(plan(205, true, false, h, false, false, -1, true, 6, h), false, true, false, Rule::None, "step 205: 199 steps old");
    expect(plan(206, true, false, h, false, false, -1, true, 6, h), false, true, false, Rule::Age, "step 206: 200 steps old (wall off)");
    assert(R.triggers(Rule::Age) == 1);
    // a request finding no solve with the wall on in its step -> sampled at the next step's first solve
    expect(plan(206, false, false, h, false, false, -1, true, 6, h), false, true, false, Rule::Age, "step 206: no wall");
    expect(plan(207, true, false, h, false, false, -1, true, 6, h), false, true, true, Rule::Age, "step 207: the next step's first solve");
    R.sampled(207);
    expect(plan(208, true, false, h, false, true, 207, true, 6, h), false, true, false, Rule::None, "step 208");
    assert(R.triggers(Rule::Age) == 1 && R.triggers(Rule::First) == 1 && R.triggers(Rule::Iterations) == 1);
    std::printf("(h) the rule: step 0 First, the sample at sweep 1, the swap at step 3; T = %.1f from the window; one Iterations request "
                "at the 4th of [17, 12, 17, 17]; a held change while a job is in flight served after its swap (step 6, sweep 1); a redo "
                "at h/2: block-Jacobi, no swap; a landing's round-off h keeps the factor; Age at 200 steps; a request without a wall-on "
                "solve sampled at the next step's first solve: every Plan field as scripted\n", 16.5);
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const std::string only = argc > 1 ? argv[1] : "";   // a case's letter to run that case alone
    const auto run = [&](const char* letter, void (*f)()) {
        if (only.empty() || only == letter) f();
    };
    run("h", case_h);
    run("e", case_e);
    run("a", case_a);
    run("c", case_c);
    run("d", case_d);
    run("f", case_fg);
    run("j", case_j);
    run("b", case_b);
    if (g_skipped) {   // Task 7's review M5: a clause that did not run is reported as a skip (SKIP_RETURN_CODE 77), not as a pass
        std::printf("test_shell_factor_pcg: SKIPPED %d clause(s): the twisting cloth's keyframes are absent and the generator did not run\n",
                    g_skipped);
        return 77;
    }
    std::printf("test_shell_factor_pcg: OK\n");
    return 0;
}
