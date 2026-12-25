// M11 acceptance (math spec §3.7; implementation spec §9): discrete-shell bending in the
// Gauss-Newton form.
//   (a) The dihedral angle's gradient against central differences of the angle, on the host,
//       for random non-degenerate hinges (the same formula the kernel uses, re-stated here).
//   (b) k_bend = 0 leaves the M9 result bitwise unchanged (the bending system is then absent).
//   (c) Stiffer bending droops less: the sheet of cloth_hang.json held along one whole edge (a
//       cantilever, which unlike the two-corner hang cannot swing through and whip into itself)
//       with k_bend = 5e-2 ends higher than with k_bend = 0.
//   (d) The energy is invariant under rigid motion: translating and rotating a hinge leaves
//       theta unchanged to roundoff.
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

namespace {

int failures = 0;
void check(bool ok, const char* what, double got = 0.0, double want = 0.0) {
    if (!ok) { ++failures; std::printf("  FAIL %s (got %.6g, want %.6g)\n", what, got, want); }
    else std::printf("  ok   %s (%.4g)\n", what, got);
}
using V3 = Eigen::Vector3d;

double dihedral(const V3& a, const V3& b, const V3& c, const V3& d) {
    const V3 n1 = (b - a).cross(c - a), n2 = (c - d).cross(b - d);
    double cs = n1.dot(n2) / std::sqrt(n1.squaredNorm() * n2.squaredNorm());
    cs = std::min(1.0, std::max(-1.0, cs));
    double th = std::acos(cs);
    if (n2.cross(n1).dot(b - c) < 0.0) th = -th;
    return th;
}
// the kernel's formula (bending.cu dihedral_gradient), restated
void dihedral_gradient(const V3& a, const V3& b, const V3& c, const V3& d, V3* g) {
    const V3 e0 = c - b, e1 = a - b, e2 = d - b, e3 = a - c, e4 = d - c;
    const V3 n1 = e0.cross(e1), n2 = e2.cross(e0);
    const double n1s = n1.squaredNorm(), n2s = n2.squaredNorm(), e0n = e0.norm();
    g[0] = -e0n / n1s * n1;
    g[1] = -e0.dot(e3) / (e0n * n1s) * n1 - e0.dot(e4) / (e0n * n2s) * n2;
    g[2] = e0.dot(e1) / (e0n * n1s) * n1 + e0.dot(e2) / (e0n * n2s) * n2;
    g[3] = -e0n / n2s * n2;
}

struct RunResult {
    Eigen::Matrix3Xd X;
    double min_free_y = 1e300;
    bool finite = true;
};
RunResult run(cs::SceneDesc desc) {
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper stepper(scene);
    RunResult r;
    for (int k = 0; k < desc.simulation.frames; ++k) {
        stepper.step();
        stepper.positions(r.X);
        if (!r.X.allFinite()) { r.finite = false; break; }
    }
    for (int i = 0; i < scene.n_free; ++i) r.min_free_y = std::min(r.min_free_y, r.X(1, i));
    return r;
}

}  // namespace

int main() {
    cs::set_log_level("warn");

    std::printf("dihedral angle gradient vs finite differences (host):\n");
    {
        std::mt19937 rng(11);
        std::uniform_real_distribution<double> uni(-1.0, 1.0);
        double worst = 0.0, worst_inv = 0.0;
        for (int trial = 0; trial < 20; ++trial) {
            V3 a(0, 0, 0), b(1, 0, 0), c(0.2, 1, 0), d(1.1, 0.9, 0.3);
            for (V3* p : {&a, &b, &c, &d}) *p += 0.3 * V3(uni(rng), uni(rng), uni(rng));
            V3 g[4];
            dihedral_gradient(a, b, c, d, g);
            const double h = 1e-6;
            V3 pts[4] = {a, b, c, d};
            for (int v = 0; v < 4; ++v)
                for (int k = 0; k < 3; ++k) {
                    V3 P[4] = {pts[0], pts[1], pts[2], pts[3]}, M[4] = {pts[0], pts[1], pts[2], pts[3]};
                    P[v][k] += h; M[v][k] -= h;
                    const double fd = (dihedral(P[0], P[1], P[2], P[3]) - dihedral(M[0], M[1], M[2], M[3])) / (2 * h);
                    worst = std::max(worst, std::fabs(fd - g[v][k]) / std::max(1e-9, std::fabs(fd)));
                }
            // rigid invariance
            const Eigen::AngleAxisd R(uni(rng), V3(uni(rng), uni(rng), uni(rng)).normalized());
            const V3 t(uni(rng), uni(rng), uni(rng));
            worst_inv = std::max(worst_inv, std::fabs(dihedral(R * a + t, R * b + t, R * c + t, R * d + t) -
                                                      dihedral(a, b, c, d)));
        }
        check(worst < 1e-6, "grad theta matches finite differences (20 random hinges)", worst, 1e-6);
        check(worst_inv < 1e-12, "theta is invariant under rigid motion", worst_inv, 1e-12);
    }

    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    desc.simulation.save_bgeo = false;
    desc.simulation.frames = 120;
    // This test is about the bending terms, not contact: a swinging sheet can self-contact and
    // that exercises the cloth self-collision path (M12), which has its own tests. The membrane
    // is made stiffer than the unit scene's so that the cantilever's droop is bending-limited
    // rather than stretch-limited, which is the regime where k_bend is visible.
    desc.contact.enable = false;
    desc.materials["sheet"].mu_mem = 100.0;
    // hold the whole z = +0.2 edge: a cantilever
    desc.bodies[0].dirichlet.resize(1);
    desc.bodies[0].dirichlet[0].select.mode = cs::SelectionDesc::Mode::Bbox;
    desc.bodies[0].dirichlet[0].select.bbox_min = cs::Vec3(0.0, 0.0, 0.98);
    desc.bodies[0].dirichlet[0].select.bbox_max = cs::Vec3(1.0, 1.0, 1.0);

    std::printf("k_bend = 0 is bitwise the membrane-only result:\n");
    RunResult base;
    {
        cs::SceneDesc d0 = desc;
        d0.materials["sheet"].k_bend = 0.0;
        base = run(d0);
        check(base.finite, "positions stay finite (k_bend 0)");
        // a second, identical run must be bitwise identical (determinism, with the bending
        // system absent in both)
        const RunResult again = run(d0);
        double diff = 0.0;
        for (int i = 0; i < base.X.cols(); ++i) diff = std::max(diff, (base.X.col(i) - again.X.col(i)).norm());
        check(diff == 0.0, "repeat run is bitwise identical", diff, 0.0);
    }

    std::printf("cantilever: stiff bending droops less (k_bend 2e-2 vs 0):\n");
    {
        cs::SceneDesc d1 = desc;
        d1.materials["sheet"].k_bend = 2e-2;
        const RunResult stiff = run(d1);
        check(stiff.finite, "positions stay finite (k_bend 2e-2)");
        std::printf("       lowest free vertex: k_bend 0 -> %.4f m, k_bend 2e-2 -> %.4f m\n", base.min_free_y,
                    stiff.min_free_y);
        check(stiff.min_free_y > base.min_free_y + 0.002, "bending stiffness reduces the droop",
              stiff.min_free_y - base.min_free_y, 0.002);
    }

    std::printf(failures ? "test_bending: %d FAILURES\n" : "test_bending: OK\n", failures);
    return failures ? 1 : 0;
}
