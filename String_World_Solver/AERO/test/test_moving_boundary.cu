// M5 acceptance (math spec §12, §17.6; implementation spec §9): penalty-free moving boundaries.
// A kinematic plate is driven into a soft block resting on a plane. Every iterate satisfies the
// boundary condition exactly, so the plate's end-of-step position lags its target by at most
// eps*h*v_boundary, and the block stays penetration-free while being compressed.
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

}  // namespace

int main() {
    cs::set_log_level("warn");

    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "press.json");
    desc.simulation.save_bgeo = false;
    cs::Scene scene = cs::build_scene(desc);

    const double h = desc.simulation.dt;
    const double eps = desc.contact.epsilon;
    const Eigen::Vector3d v_bnd = desc.colliders[0].motion.velocity;
    const Eigen::Vector3d plane_n = scene.planes[0].normal.normalized();

    check(scene.n_free < scene.n_vertices, "the plate's vertices are prescribed", scene.n_vertices - scene.n_free,
          1.0);
    check(!scene.prescribed.empty(), "the plate has a prescribed region", double(scene.prescribed.size()), 1.0);

    cs::Stepper stepper(scene);
    Eigen::Matrix3Xd X, Target(3, scene.n_vertices);
    double worst_lag = 0.0, lowest = 1e300, max_compression = 0.0;
    int max_pairs = 0;
    bool finite = true;

    Eigen::Matrix3Xd X0;
    stepper.positions(X0);
    double block_top0 = -1e300;
    for (int i = 0; i < scene.n_vertices; ++i)
        if (!scene.is_prescribed[i]) block_top0 = std::max(block_top0, X0(1, i));

    for (int k = 0; k < desc.simulation.frames; ++k) {
        stepper.step();
        stepper.positions(X);
        if (!X.allFinite()) { finite = false; break; }

        // the target the boundary should have reached at the end of this step
        Target = X0;
        scene.evaluate_targets(k, Target);
        double block_top = -1e300;
        for (int i = 0; i < scene.n_vertices; ++i) {
            if (scene.is_prescribed[i]) worst_lag = std::max(worst_lag, (X.col(i) - Target.col(i)).norm());
            else {
                lowest = std::min(lowest, plane_n.dot(X.col(i)));
                block_top = std::max(block_top, X(1, i));
            }
        }
        max_compression = std::max(max_compression, block_top0 - block_top);
        max_pairs = std::max(max_pairs, stepper.last_stats().pairs_pt + stepper.last_stats().pairs_ee +
                                            stepper.last_stats().pairs_ph);
    }

    check(finite, "positions stay finite");
    check(max_pairs > 0, "the plate made contact with the block", max_pairs, 1);
    check(lowest > 0.0, "the block never crosses the ground plane", lowest, 0.0);
    check(max_compression > 1e-3, "the block is actually compressed by the plate", max_compression, 1e-3);

    // math spec §12: |x_P^{t+1} - x_P^*| <= eps*h*|v_boundary| / (1 - eps)
    const double bound = eps * h * v_bnd.norm() / (1.0 - eps);
    std::printf("       boundary lag %.3e m, bound %.3e m\n", worst_lag, bound);
    check(worst_lag <= bound * 1.001 + 1e-15, "the moving boundary tracks its target within the spec bound",
          worst_lag, bound);

    std::printf(failures ? "test_moving_boundary: %d FAILURES\n" : "test_moving_boundary: OK\n", failures);
    return failures ? 1 : 0;
}
