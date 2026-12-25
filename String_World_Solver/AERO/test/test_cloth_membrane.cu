// M9 acceptance (math spec §3.5, §3.6, §3.8; implementation spec §9): cloth membranes.
//
//   (a) Element oracle, on the host in double through the same CUDA_INLINE_CALLABLE code the
//       kernels run: for each cloth model and a set of deformed triangles, the analytic gradient
//       t A P a_a against central differences of the energy, and the 9x9 Hessian assembled from
//       the PADDED eigen-system through elem_block (unprojected) against central differences of
//       the analytic gradient. This checks the whole MS §3.6 reuse argument at once: the padded
//       U, V, the nine eigenvalue slots, and the zero third shape-gradient component.
//   (b) Integration: a sheet held at two corners hangs under gravity; a free sheet drops onto a
//       plane and must stay above it. Both through the Stepper on the real config.
#include <core/log.h>
#include <core/typedef.cuh>
#include <fem/elastic_models.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <fem/fem.cuh>
#include <gpu/scene_buffers.cuh>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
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

using Vec3d = Eigen::Vector3d;
using Mat9 = Eigen::Matrix<double, 9, 9>;
using Vec9 = Eigen::Matrix<double, 9, 1>;

// One shell element on the host: rest X0..X2, padded DmInv, t*A.
struct Shell {
    std::array<Vec3d, 3> X;
    double DmInv[9];
    double tA;
    void build(double thickness) {
        const Vec3d d1 = X[1] - X[0], d2 = X[2] - X[0];
        const Vec3d n = d1.cross(d2);
        const Vec3d e1 = d1.normalized(), e2 = n.normalized().cross(e1);
        Eigen::Matrix2d Dm;
        Dm << e1.dot(d1), e1.dot(d2), 0.0, e2.dot(d2);
        const Eigen::Matrix2d inv = Dm.inverse();
        for (int i = 0; i < 9; ++i) DmInv[i] = 0.0;
        DmInv[0] = inv(0, 0); DmInv[1] = inv(1, 0); DmInv[3] = inv(0, 1); DmInv[4] = inv(1, 1);
        tA = thickness * 0.5 * n.norm();
    }
    // padded F at positions x
    void F(const std::array<Vec3d, 3>& x, double* Fout) const {
        double Ds[9];
        for (int r = 0; r < 3; ++r) { Ds[r] = x[1][r] - x[0][r]; Ds[3 + r] = x[2][r] - x[0][r]; Ds[6 + r] = 0.0; }
        cs::fem::m3_mul(Ds, DmInv, Fout);
    }
};

double energy(const Shell& sh, const cs::fem::ModelParams<double>& mp, const std::array<Vec3d, 3>& x) {
    double F[9], U[9], S[3], V[9];
    sh.F(x, F);
    cs::fem::shell_svd(F, U, S, V);
    return sh.tA * cs::fem::psi2_sigma(mp, S[0], S[1]);
}

Vec9 gradient(const Shell& sh, const cs::fem::ModelParams<double>& mp, const std::array<Vec3d, 3>& x) {
    double F[9], U[9], S[3], V[9], eig[9], q[9], dpsi[2], P[9];
    sh.F(x, F);
    cs::fem::shell_svd(F, U, S, V);
    cs::fem::shell_eigen_system(mp, S[0], S[1], eig, q, dpsi);
    cs::fem::shell_pk1(U, dpsi, V, P);
    Vec9 g;
    for (int a = 0; a < 3; ++a) {
        double aa[3], Pa[3];
        cs::fem::shape_gradient(sh.DmInv, a, aa);
        cs::fem::m3_mulvec(P, aa, Pa);
        for (int r = 0; r < 3; ++r) g[3 * a + r] = sh.tA * Pa[r];
    }
    return g;
}

// The 9x9 Hessian assembled from the padded eigen-system through elem_block (UNprojected).
Mat9 hessian(const Shell& sh, const cs::fem::ModelParams<double>& mp, const std::array<Vec3d, 3>& x) {
    double F[9], U[9], S[3], V[9], eig[9], q[9], dpsi[2];
    sh.F(x, F);
    cs::fem::shell_svd(F, U, S, V);
    cs::fem::shell_eigen_system(mp, S[0], S[1], eig, q, dpsi);
    Mat9 H = Mat9::Zero();
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) {
            double aa[3], ab[3], ba[3], bb[3], blk[9];
            cs::fem::shape_gradient(sh.DmInv, a, aa);
            cs::fem::shape_gradient(sh.DmInv, b, ab);
            cs::fem::m3_mulvec_t(V, aa, ba);
            cs::fem::m3_mulvec_t(V, ab, bb);
            cs::fem::elem_block(U, eig, q, ba, bb, sh.tA, blk);   // row-major 3x3
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) H(3 * a + r, 3 * b + c) = blk[3 * r + c];
        }
    return H;
}

bool element_oracle() {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> uni(-1.0, 1.0);
    struct Case { const char* name; int model; double mu, lambda; };
    const Case cases[] = {{"cloth_stvk", cs::fem::kClothStVK, 1000.0, 857.1},
                          {"cloth_cor", cs::fem::kClothCOR, 1000.0, 857.1},
                          {"cloth_snh", cs::fem::kClothSNH, 1000.0, 857.1}};
    bool all_ok = true;
    for (const Case& c : cases) {
        cs::fem::ModelParams<double> mp;
        mp.model = c.model; mp.mu = c.mu; mp.lambda = c.lambda;
        mp.lambda_hat = c.lambda + c.mu; mp.alpha_hat = 1.0 + c.mu / mp.lambda_hat;
        double worst_g = 0.0, worst_h = 0.0;
        for (int trial = 0; trial < 6; ++trial) {
            Shell sh;
            sh.X = {Vec3d(0, 0, 0), Vec3d(0.1, 0, 0), Vec3d(0.03, 0, 0.09)};
            for (auto& X : sh.X) X += 0.01 * Vec3d(uni(rng), uni(rng), uni(rng));
            sh.build(1e-3);
            // deformed: stretch, shear, out-of-plane bend, rotation -- strictly non-degenerate
            std::array<Vec3d, 3> x = sh.X;
            for (auto& p : x) p += 0.02 * Vec3d(uni(rng), uni(rng), uni(rng));
            const Eigen::AngleAxisd R(0.7 * uni(rng), Vec3d(uni(rng), uni(rng), uni(rng)).normalized());
            for (auto& p : x) p = R * p;
            const double h = 1e-5;
            // gradient vs FD of the energy
            const Vec9 g = gradient(sh, mp, x);
            Vec9 gfd;
            for (int k = 0; k < 9; ++k) {
                auto xp = x, xm = x;
                xp[k / 3][k % 3] += h; xm[k / 3][k % 3] -= h;
                gfd[k] = (energy(sh, mp, xp) - energy(sh, mp, xm)) / (2 * h);
            }
            worst_g = std::max(worst_g, (g - gfd).norm() / std::max(1e-12, gfd.norm()));
            // Hessian vs FD of the gradient
            const Mat9 H = hessian(sh, mp, x);
            Mat9 Hfd;
            for (int k = 0; k < 9; ++k) {
                auto xp = x, xm = x;
                xp[k / 3][k % 3] += h; xm[k / 3][k % 3] -= h;
                Hfd.col(k) = (gradient(sh, mp, xp) - gradient(sh, mp, xm)) / (2 * h);
            }
            worst_h = std::max(worst_h, (H - Hfd).norm() / std::max(1e-12, Hfd.norm()));
        }
        std::printf("  %-10s gradient rel err %.2e, padded-eigen Hessian rel err %.2e\n", c.name, worst_g, worst_h);
        check(worst_g < 1e-6, (std::string(c.name) + ": gradient matches finite differences").c_str(), worst_g, 1e-6);
        check(worst_h < 1e-5, (std::string(c.name) + ": padded eigen-system Hessian matches finite differences").c_str(),
              worst_h, 1e-5);
        all_ok = all_ok && worst_g < 1e-6 && worst_h < 1e-5;
    }
    return all_ok;
}

struct RunResult {
    double min_y = 1e300, min_free_y_final = 1e300;
    int max_pairs = 0;
    bool finite = true;
};

RunResult run(const cs::SceneDesc& desc) {
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper stepper(scene);
    Eigen::Matrix3Xd X;
    RunResult r;
    for (int k = 0; k < desc.simulation.frames; ++k) {
        stepper.step();
        stepper.positions(X);
        if (!X.allFinite()) { r.finite = false; break; }
        for (int i = 0; i < scene.n_vertices; ++i) r.min_y = std::min(r.min_y, X(1, i));
        const auto& st = stepper.last_stats();
        r.max_pairs = std::max(r.max_pairs, st.pairs_pt + st.pairs_ee + st.pairs_ph);
        if (k + 1 == desc.simulation.frames)
            for (int i = 0; i < scene.n_free; ++i) r.min_free_y_final = std::min(r.min_free_y_final, X(1, i));
    }
    return r;
}

}  // namespace

int main() {
    cs::set_log_level("warn");
    std::printf("element oracle (host, double, the kernels' own code):\n");
    element_oracle();

    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    desc.simulation.save_bgeo = false;

    std::printf("device material and rest energy of the cloth body:\n");
    {
        // The host oracle above cannot see the device's material table: the enum must arrive on
        // the GPU as a cloth model, and a flat sheet at rest must carry ~zero membrane energy
        // there. (Tet SNH on the padded F, the failure this guards against, gives a pre-tension
        // energy of order mu_mem * area.)
        const cs::Scene scene = cs::build_scene(desc);
        cs::SceneBuffers sb;
        sb.upload(scene);
        std::vector<cs::MaterialParams> mats;
        sb.materials.download(mats);
        check(!mats.empty() && mats[0].model == cs::fem::kClothStVK, "the device material is a cloth model",
              mats.empty() ? -1.0 : double(mats[0].model), double(cs::fem::kClothStVK));
        cs::DeviceArray<cs::real> scratch;
        const double e_rest = double(cs::fem_elastic_energy(sb, sb.x_prev.data(), scratch));
        const double scale = desc.materials["sheet"].mu_mem.value_or(1.0) * 0.4 * 0.4;   // mu_mem * area
        check(std::fabs(e_rest) < 1e-9 * std::max(1.0, scale), "the flat sheet has zero membrane energy at rest",
              e_rest, 0.0);
    }

    std::printf("hanging sheet, two corners held, 0.4 m span, mu_mem 1e3:\n");
    {
        const RunResult r = run(desc);
        check(r.finite, "positions stay finite");
        // The free vertices must sag below the held corners (0.5 m) by a clear margin, and the
        // sheet, which starts 0.5 m above the plane with a 0.4 m span, cannot reach the plane.
        std::printf("       lowest free vertex at the end: %.4f m (corners at 0.5)\n", r.min_free_y_final);
        check(r.min_free_y_final < 0.45, "the sheet sags under gravity", r.min_free_y_final, 0.45);
        // a 1 N/m StVK sheet stretches a great deal: the bound is only that it stays clear of the
        // plane at y = 0 (its corners are 0.5 m up and the plane is not reached)
        check(r.min_free_y_final > 0.01, "the sag is bounded (membrane stiffness acts)", r.min_free_y_final, 0.01);
    }

    std::printf("free sheet dropped onto a plane from 5 cm:\n");
    {
        cs::SceneDesc drop = desc;
        drop.bodies[0].dirichlet.clear();
        drop.bodies[0].placement.translation = cs::Vec3(0, 0.05, 0);
        drop.simulation.frames = 80;
        const RunResult r = run(drop);
        check(r.finite, "positions stay finite (drop)");
        check(r.max_pairs > 0, "the sheet makes contact with the plane", r.max_pairs, 1);
        check(r.min_y >= 0.0, "never crosses the plane (min y over the run)", r.min_y, 0.0);
    }

    std::printf(failures ? "test_cloth_membrane: %d FAILURES\n" : "test_cloth_membrane: OK\n", failures);
    return failures ? 1 : 0;
}
