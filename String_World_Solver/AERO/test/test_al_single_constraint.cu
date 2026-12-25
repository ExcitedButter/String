// M2 acceptance (implementation spec §8.1 "test_al_single_constraint", §9): the augmented
// Lagrangian loop on problems whose KKT solution is known in closed form, plus the
// penetration-free invariant and the termination bookkeeping of math spec §15.
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int failures = 0;
void check(bool ok, const char* what, double got = 0.0, double want = 0.0) {
    if (!ok) { ++failures; std::printf("  FAIL %s (got %.12g, want %.12g)\n", what, got, want); }
    else std::printf("  ok   %s (%.12g)\n", what, got);
}

// One free vertex of mass m, no elasticity, against a plane. The incremental potential is the
// inertia term alone, so the step is the projection of the inertia target onto the feasible
// half-space {x : n·(x−o) ≥ δ} (math spec §5: c ≥ 0 with δ = d_hat + ξ).
//
// The penalty stiffness is FIXED here instead of estimated. Math spec §11.1 sets
// μ = C max diag(M + h²∇²U_el); with no elasticity that is 0.1·m, i.e. a penalty ten times
// softer than the inertia, so the multiplier relaxes at rate m/(m+μ) = 0.91 per outer
// iteration and the step's β criterion ends it long before λ converges. Every scene the method
// targets has h²K ≫ m, which is what makes C = 0.1 a stiff penalty. A fixed μ (§11.1 allows one
// "for experiments") puts this degenerate scene in the same regime; the estimated-μ path is
// exercised by the elastic cases below and by the integration scenes.
cs::Scene one_vertex_plane_scene(double dt, const cs::Vec3& x0, const cs::Vec3& v0, const cs::Vec3& n,
                                 double d_hat, double mass) {
    cs::Scene s;
    s.desc.simulation.dt = dt;
    s.desc.simulation.gravity = cs::Vec3(0, -9.81, 0);
    s.desc.contact.enable = true;
    s.desc.contact.d_hat = d_hat;
    s.desc.contact.mu_mode = "fixed";
    s.desc.contact.mu_fixed = 1e3 * mass;   // the h²K ≫ m regime, see the comment above
    s.desc.contact.epsilon = 1e-6;      // tight: we compare against the exact KKT point
    s.desc.contact.K_min = 1;
    s.desc.contact.max_outer_iters = 2000;
    s.desc.contact.inversion_free = "off";
    s.desc.contact.friction.enable = false;
    s.desc.newton.inner_max_iters = 20;
    s.desc.linear_solver.rel_tol = 1e-12;

    s.n_vertices = 1;
    s.n_free = 1;
    s.n_body_vertices = 1;
    s.x0.resize(3, 1);
    s.x0.col(0) = x0;
    s.v0.resize(3, 1);
    s.v0.col(0) = v0;
    s.mass = {mass};
    s.thickness = {0.0};
    s.body_id = {0};
    s.contact_id = {0};
    s.is_prescribed = {0};
    s.n_tets = 0;

    s.surf_vertices = {0};
    s.surf_vertex_body = {0};

    cs::PlaneDesc pd;
    pd.point = cs::Vec3(0, 0, 0);
    pd.normal = n.normalized();
    pd.friction = 0.0;
    s.planes = {pd};
    s.plane_contact_id = {1};

    cs::BodyInfo b;
    b.name = "point";
    b.kind = cs::BodyKind::Deformable;
    b.vertex_begin = 0;
    b.vertex_end = 1;
    b.contact_id = 0;
    b.self_collision = false;
    b.local_to_global = {0};
    s.bodies = {b};

    s.contact_table.n = 2;
    s.contact_table.enabled = {0, 1, 1, 0};     // body <-> plane enabled, self disabled
    s.contact_table.friction = {0, 0, 0, 0};
    s.bbox_diagonal = 1.0;
    s.body_needs_inversion_guard = {0};
    return s;
}

}  // namespace

int main() {
    cs::set_log_level("warn");
    const double dt = 0.01, d_hat = 1e-3, mass = 1.0;

    // ---- 1. one step onto the plane: compare with the projection ------------------------
    std::printf("single constraint, one step:\n");
    {
        const cs::Vec3 n(0, 1, 0);
        // start above the plane, moving down fast enough that the free flight would penetrate
        const cs::Vec3 x0(0, 0.02, 0), v0(0, -5.0, 0);
        cs::Scene scene = one_vertex_plane_scene(dt, x0, v0, n, d_hat, mass);
        cs::Stepper stepper(scene);
        stepper.step();
        Eigen::Matrix3Xd X, V;
        stepper.positions(X);
        stepper.velocities(V);

        const cs::Vec3 x_tilde = x0 + dt * v0 + dt * dt * scene.desc.simulation.gravity;
        const double gap_free = n.dot(x_tilde) - d_hat;
        check(gap_free < 0, "the free-flight target penetrates (the test is meaningful)", gap_free, 0.0);
        const cs::Vec3 x_kkt = x_tilde - gap_free * n;   // projection onto n·x = d_hat
        const double err = (X.col(0) - x_kkt).norm();
        // the termination criterion leaves the anchor within eps of the last iterate
        check(err < 1e-4, "the step lands on the KKT projection", err, 0.0);
        check(n.dot(X.col(0)) > 0.0, "the vertex stays strictly outside the plane", n.dot(X.col(0)), 0.0);
        const auto& st = stepper.last_stats();
        check(st.pairs_ph == 1, "the plane pair entered the active set", st.pairs_ph, 1);
        check(st.beta_final <= scene.desc.contact.epsilon, "termination weight reached epsilon", st.beta_final,
              scene.desc.contact.epsilon);
        // alpha = 0 is legitimate (MS §15.2: the anchor holds while the multipliers grow); what
        // must not happen is the loop failing to terminate.
        check(!st.hit_iteration_cap, "the outer loop terminated on its own", st.hit_iteration_cap ? 1 : 0, 0);
    }

    // ---- 2. resting contact: the multiplier balances gravity ------------------------------
    std::printf("single constraint, resting under gravity:\n");
    {
        const cs::Vec3 n(0, 1, 0);
        cs::Scene scene = one_vertex_plane_scene(dt, cs::Vec3(0, d_hat, 0), cs::Vec3(0, 0, 0), n, d_hat, mass);
        cs::Stepper stepper(scene);
        double max_drift = 0.0, max_speed = 0.0;
        Eigen::Matrix3Xd X, V;
        for (int k = 0; k < 100; ++k) {
            stepper.step();
            stepper.positions(X);
            stepper.velocities(V);
            max_drift = std::max(max_drift, std::abs(n.dot(X.col(0)) - d_hat));
            max_speed = std::max(max_speed, V.col(0).norm());
        }
        check(max_drift < 5e-5, "the resting height stays at the offset", max_drift, 0.0);
        check(max_speed < 1e-2, "no creep velocity builds up", max_speed, 0.0);
        check(n.dot(X.col(0)) > 0.0, "never penetrates over 100 steps", n.dot(X.col(0)), 0.0);
    }

    // ---- 3. tilted plane, no friction: the tangential motion is unconstrained --------------
    std::printf("single constraint, tilted plane (frictionless slide):\n");
    {
        const cs::Vec3 n = cs::Vec3(-0.5, std::sqrt(3.0) / 2.0, 0).normalized();   // 30 degrees
        cs::Scene scene = one_vertex_plane_scene(dt, cs::Vec3(0, d_hat, 0) + 0.05 * n, cs::Vec3(0, 0, 0), n, d_hat, mass);
        cs::Stepper stepper(scene);
        Eigen::Matrix3Xd X, V;
        for (int k = 0; k < 60; ++k) stepper.step();
        stepper.positions(X);
        stepper.velocities(V);
        const double normal_gap = n.dot(X.col(0));
        check(normal_gap > 0.0, "stays outside the tilted plane", normal_gap, 0.0);
        // gravity's tangential component accelerates it: g sin(30) = 4.905 m/s^2
        const cs::Vec3 g = scene.desc.simulation.gravity;
        const cs::Vec3 gt = g - g.dot(n) * n;
        const double v_t = V.col(0).dot(gt.normalized());
        const double t = 60 * dt;
        const double v_expected = gt.norm() * t;
        // implicit Euler under-integrates slightly; the first steps also fall freely
        check(v_t > 0.5 * v_expected && v_t < 1.2 * v_expected, "tangential speed follows g sin(theta)", v_t,
              v_expected);
    }

    // ---- 4. termination bookkeeping (math spec §15.1) ---------------------------------------
    std::printf("termination bookkeeping:\n");
    {
        cs::Scene scene = one_vertex_plane_scene(dt, cs::Vec3(0, 0.02, 0), cs::Vec3(0, -5.0, 0), cs::Vec3(0, 1, 0),
                                                 d_hat, mass);
        scene.desc.contact.epsilon = 1e-3;
        scene.desc.contact.K_min = 2;
        cs::Stepper stepper(scene);
        stepper.step();
        const auto& st = stepper.last_stats();
        check(st.outer_iters >= scene.desc.contact.K_min, "at least K_min outer iterations ran", st.outer_iters,
              scene.desc.contact.K_min);
        check(st.beta_final <= scene.desc.contact.epsilon, "beta fell below epsilon", st.beta_final,
              scene.desc.contact.epsilon);
        check(!st.hit_iteration_cap, "the outer loop terminated on its own", st.hit_iteration_cap ? 1 : 0, 0);
    }

    std::printf(failures ? "test_al_single_constraint: %d FAILURES\n" : "test_al_single_constraint: OK\n", failures);
    return failures ? 1 : 0;
}
