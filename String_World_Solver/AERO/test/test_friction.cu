// M4 acceptance (math spec §17.4, §13; [Z25] Fig. 9): semi-implicit Coulomb friction on a
// 30-degree incline. Below the threshold tan(30) = 0.5774 the body slides with acceleration
// g(sin t - mu_f cos t); above it, static friction holds it.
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

struct SlideResult {
    double tangential_speed = 0.0;   // at the end of the run, along the downhill direction
    double accel = 0.0;              // measured over a window inside the sliding phase
    double normal_clearance = 0.0;   // minimum over the run
    int max_pairs = 0;
    bool finite = true;
};

// Runs the slope scene with the given friction coefficient and returns the motion along the
// incline. Friction is applied to both the body and the plane, so the pair coefficient (their
// geometric mean) equals mu_f.
SlideResult run_slope(double mu_f, int frames) {
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cube_on_slope.json");
    desc.simulation.frames = frames;
    desc.simulation.save_bgeo = false;
    desc.bodies[0].friction = mu_f;
    desc.planes[0].friction = mu_f;
    cs::Scene scene = cs::build_scene(desc);

    const Eigen::Vector3d n = scene.planes[0].normal.normalized();
    const Eigen::Vector3d g = scene.desc.simulation.gravity;
    const Eigen::Vector3d down = (g - g.dot(n) * n).normalized();   // downhill unit vector

    // mass-weighted mean velocity along the incline
    auto downhill_speed = [&](const Eigen::Matrix3Xd& Vel) {
        double m_tot = 0.0, p = 0.0;
        for (int i = 0; i < scene.n_free; ++i) {
            m_tot += scene.mass[i];
            p += scene.mass[i] * Vel.col(i).dot(down);
        }
        return m_tot > 0 ? p / m_tot : 0.0;
    };

    cs::Stepper stepper(scene);
    Eigen::Matrix3Xd X, V;
    SlideResult r;
    r.normal_clearance = 1e300;
    // Sample inside the sliding phase but while the per-step slip is still small. Friction is
    // semi-implicit (math spec §13): the normal force, the tangent basis and the closest-point
    // weights are frozen from the previous step, so the model is accurate while |u| = v*h stays
    // within a few multiples of the contact offset. Late in this run the cube reaches ~6 m/s,
    // i.e. 0.06 m of slip per step (60x d_hat and comparable to the body itself), where the
    // frozen linearization measurably under-resists; that is a property of the model at a fixed
    // time step, not of the contact solver. [Z25] Fig. 9 likewise measures near the threshold,
    // where speeds stay small.
    const int k0 = frames / 10, k1 = frames / 5;
    double v0 = 0.0, v1 = 0.0;
    for (int k = 0; k < frames; ++k) {
        stepper.step();
        stepper.positions(X);
        r.max_pairs = std::max(r.max_pairs, stepper.last_stats().pairs_ph);
        for (int i = 0; i < scene.n_vertices; ++i) r.normal_clearance = std::min(r.normal_clearance, n.dot(X.col(i)));
        if (!X.allFinite()) r.finite = false;
        if (k == k0 || k == k1) {
            stepper.velocities(V);
            (k == k0 ? v0 : v1) = downhill_speed(V);
        }
    }
    stepper.velocities(V);
    r.tangential_speed = downhill_speed(V);
    r.accel = (v1 - v0) / ((k1 - k0) * scene.desc.simulation.dt);
    return r;
}

}  // namespace

int main() {
    cs::set_log_level("warn");
    const double theta = M_PI / 6.0;                 // the config's incline
    const double g = 9.81;
    const double threshold = std::tan(theta);        // 0.5774
    const int frames = 150;
    const double dt = 0.01;

    std::printf("cube on a 30 degree incline, threshold mu_f = %.4f:\n", threshold);

    // ---- sliding: mu_f well below the threshold ---------------------------------------
    {
        const double mu_f = 0.2;
        const SlideResult r = run_slope(mu_f, frames);
        check(r.finite, "positions stay finite");
        check(r.max_pairs > 0, "the cube is in contact with the incline", r.max_pairs, 1);
        check(r.normal_clearance > 0.0, "never penetrates the incline", r.normal_clearance, 0.0);
        // measured inside the sliding phase, so the free-fall transient does not bias it
        const double a = g * (std::sin(theta) - mu_f * std::cos(theta));
        std::printf("       mu_f %.2f: a = %.4f m/s^2, analytic %.4f m/s^2 (v_end %.3f m/s)\n", mu_f, r.accel, a,
                    r.tangential_speed);
        check(r.accel > 0.85 * a && r.accel < 1.15 * a, "slides at g(sin t - mu cos t)", r.accel, a);
    }

    // ---- sticking: mu_f above the threshold -----------------------------------------------
    {
        const double mu_f = 0.9;
        const SlideResult r = run_slope(mu_f, frames);
        check(r.finite, "positions stay finite (sticking)");
        check(r.normal_clearance > 0.0, "never penetrates the incline (sticking)", r.normal_clearance, 0.0);
        const double a_slide = g * (std::sin(theta) - 0.2 * std::cos(theta));
        std::printf("       mu_f %.2f: v = %.4f m/s\n", mu_f, r.tangential_speed);
        check(std::abs(r.tangential_speed) < 0.1 * a_slide * (frames * dt),
              "static friction holds the cube (no sustained slide)", std::abs(r.tangential_speed), 0.0);
    }

    // ---- monotonicity: more friction, less sliding ------------------------------------------
    {
        const SlideResult lo = run_slope(0.1, frames);
        const SlideResult hi = run_slope(0.45, frames);
        std::printf("       v(0.10) = %.4f m/s, v(0.45) = %.4f m/s\n", lo.tangential_speed, hi.tangential_speed);
        check(lo.tangential_speed > hi.tangential_speed + 1e-3, "a larger coefficient slides more slowly",
              lo.tangential_speed - hi.tangential_speed, 0.0);
    }

    std::printf(failures ? "test_friction: %d FAILURES\n" : "test_friction: OK\n", failures);
    return failures ? 1 : 0;
}
