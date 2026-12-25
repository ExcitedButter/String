// M7 acceptance (math spec §4.1 PS, §10.1, §12.3; implementation spec §9): analytic sphere
// colliders. A soft tet sphere is dropped inside an inverted analytic sphere and must come to
// rest against its wall without ever crossing it; then the wall's radius is scheduled to shrink
// past the body's size and grow back, and the body must be compressed without ever crossing
// the moving wall either. The penetration check is done on the host from the positions, with
// the radius the wall had at the end of each step (the value the constraints were linearized
// against), so it does not rely on the solver's own bookkeeping.
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <algorithm>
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

struct RunResult {
    double min_wall_gap = 1e300;    // min over frames and vertices of r(t_end) - |x - c|
    double min_body_extent = 1e300; // min over frames of the body's max distance from its centroid
    double final_rest_gap = 0.0;    // wall gap of the lowest vertex at the last frame
    int max_pairs = 0;
    bool finite = true;
};

RunResult run(cs::SceneDesc desc) {
    const cs::Scene scene = cs::build_scene(desc);
    const Eigen::Vector3d c = scene.spheres[0].center;
    const double h = desc.simulation.dt;
    cs::Stepper stepper(scene);
    Eigen::Matrix3Xd X;
    RunResult r;
    for (int k = 0; k < desc.simulation.frames; ++k) {
        stepper.step();
        stepper.positions(X);
        if (!X.allFinite()) { r.finite = false; break; }
        const double rad = scene.sphere_radius(0, double(k + 1) * h);   // radius at the step's end
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        for (int i = 0; i < scene.n_free; ++i) centroid += X.col(i);
        centroid /= double(std::max(scene.n_free, 1));
        double extent = 0.0, lowest = 1e300;
        for (int i = 0; i < scene.n_free; ++i) {
            const double gap = rad - (X.col(i) - c).norm();
            r.min_wall_gap = std::min(r.min_wall_gap, gap);
            extent = std::max(extent, (X.col(i) - centroid).norm());
            if (X(1, i) < lowest) { lowest = X(1, i); r.final_rest_gap = gap; }
        }
        r.min_body_extent = std::min(r.min_body_extent, extent);
        r.max_pairs = std::max(r.max_pairs, stepper.last_stats().pairs_ph);   // analytic pairs
    }
    return r;
}

}  // namespace

int main() {
    cs::set_log_level("warn");
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "sphere_in_sphere.json");
    desc.simulation.save_bgeo = false;
    const double d_hat = desc.contact.d_hat;

    std::printf("static inverted sphere, radius %.2f:\n", desc.spheres[0].radius);
    {
        const RunResult r = run(desc);
        check(r.finite, "positions stay finite");
        check(r.max_pairs > 0, "the ball makes contact with the wall", r.max_pairs, 1);
        check(r.min_wall_gap >= 0.0, "never crosses the wall (min gap over the run)", r.min_wall_gap, 0.0);
        // At rest the lowest vertex sits at a gap of the order of d_hat (the AL constraint is
        // active there); the guarantee is only that it is non-negative.
        std::printf("       rest gap of the lowest vertex %.3e m (%.2f d_hat)\n", r.final_rest_gap,
                    r.final_rest_gap / d_hat);
        check(r.final_rest_gap > 0.0 && r.final_rest_gap < 20.0 * d_hat, "rests within a few d_hat of the wall",
              r.final_rest_gap / d_hat, 1.0);
    }

    std::printf("shrinking wall, 0.5 -> 0.08 -> 0.5 over 1.5 s (the body is 0.1 across):\n");
    {
        cs::SceneDesc squeeze = desc;
        squeeze.spheres[0].radius_keyframes = {{0.0, 0.5}, {0.75, 0.08}, {1.5, 0.5}};
        const RunResult r = run(squeeze);
        check(r.finite, "positions stay finite (squeeze)");
        check(r.min_wall_gap >= 0.0, "never crosses the moving wall (min gap over the run)", r.min_wall_gap, 0.0);
        // A 0.1-radius body inside an 0.08 wall must be deformed: its extent has to drop below its
        // rest radius by a clear margin.
        std::printf("       smallest body extent during the squeeze %.4f m (rest ~0.1)\n", r.min_body_extent);
        check(r.min_body_extent < 0.09, "the body is compressed by the shrinking wall", r.min_body_extent, 0.09);
    }

    std::printf(failures ? "test_sphere_contact: %d FAILURES\n" : "test_sphere_contact: OK\n", failures);
    return failures ? 1 : 0;
}
