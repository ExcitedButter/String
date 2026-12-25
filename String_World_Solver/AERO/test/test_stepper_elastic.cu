// M1 acceptance (implementation spec §9): the elastic-only stepper against an independent
// host Newton solve of the same incremental potential (math spec §2, §3), plus the hanging-bar
// scene from app/config. No contact is involved.
#include <core/log.h>
#include <core/typedef.cuh>
#include <fem/elastic_models.cuh>
#include <geometry/mesh.h>
#include <io/mesh_io.h>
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
    if (!ok) {
        ++failures;
        std::printf("  FAIL %s (got %.12g, want %.12g)\n", what, got, want);
    } else {
        std::printf("  ok   %s\n", what);
    }
}

// ---------------------------------------------------------------------------------------
// Host reference: implicit Euler with stable Neo-Hookean, dense Newton with line search.
// Independent of the device code path; only the material constants come from the scene.
// ---------------------------------------------------------------------------------------
struct HostRef {
    const cs::Scene& scene;
    double h;
    Eigen::VectorXd x, v, x_tilde;   // 3 * n_vertices
    int n_free3 = 0;

    explicit HostRef(const cs::Scene& s) : scene(s), h(s.desc.simulation.dt) {
        const int n = scene.n_vertices;
        x.resize(3 * n);
        v.resize(3 * n);
        for (int i = 0; i < n; ++i) {
            x.segment<3>(3 * i) = scene.x0.col(i);
            v.segment<3>(3 * i) = scene.v0.col(i);
        }
        n_free3 = 3 * scene.n_free;
        x_tilde = x;
    }

    // Ψ and its derivatives for stable Neo-Hookean (math spec §3.2).
    static double snh_energy(const Eigen::Matrix3d& F, double mu, double lam, double alpha) {
        const double Ic = F.squaredNorm();
        const double J = F.determinant();
        return 0.5 * mu * (Ic - 3.0) + 0.5 * lam * (J - alpha) * (J - alpha);
    }
    static Eigen::Matrix3d snh_pk1(const Eigen::Matrix3d& F, double mu, double lam, double alpha) {
        Eigen::Matrix3d pJpF;
        pJpF.col(0) = F.col(1).cross(F.col(2));
        pJpF.col(1) = F.col(2).cross(F.col(0));
        pJpF.col(2) = F.col(0).cross(F.col(1));
        return mu * F + lam * (F.determinant() - alpha) * pJpF;
    }

    double energy(const Eigen::VectorXd& xx) const {
        double e = 0.0;
        for (int i = 0; i < scene.n_free; ++i) {
            const Eigen::Vector3d d = xx.segment<3>(3 * i) - x_tilde.segment<3>(3 * i);
            e += 0.5 * scene.mass[i] * d.squaredNorm();
        }
        for (int t = 0; t < scene.n_tets; ++t) {
            const auto& tet = scene.tets[t];
            Eigen::Matrix3d Ds;
            for (int k = 0; k < 3; ++k) Ds.col(k) = xx.segment<3>(3 * tet[k + 1]) - xx.segment<3>(3 * tet[0]);
            Eigen::Matrix3d DmInv;
            for (int c = 0; c < 3; ++c)
                for (int r = 0; r < 3; ++r) DmInv(r, c) = scene.DmInv[9 * t + 3 * c + r];
            const Eigen::Matrix3d F = Ds * DmInv;
            const auto& m = scene.materials[scene.tet_material[t]];
            e += h * h * scene.volume[t] * snh_energy(F, m.mu_lame, m.lambda_hat, m.alpha_hat);
        }
        return e;
    }

    // Gradient and (finite-difference) Hessian on the free DOFs.
    Eigen::VectorXd gradient(const Eigen::VectorXd& xx) const {
        Eigen::VectorXd g = Eigen::VectorXd::Zero(xx.size());
        for (int i = 0; i < scene.n_free; ++i)
            g.segment<3>(3 * i) = scene.mass[i] * (xx.segment<3>(3 * i) - x_tilde.segment<3>(3 * i));
        for (int t = 0; t < scene.n_tets; ++t) {
            const auto& tet = scene.tets[t];
            Eigen::Matrix3d Ds, DmInv;
            for (int k = 0; k < 3; ++k) Ds.col(k) = xx.segment<3>(3 * tet[k + 1]) - xx.segment<3>(3 * tet[0]);
            for (int c = 0; c < 3; ++c)
                for (int r = 0; r < 3; ++r) DmInv(r, c) = scene.DmInv[9 * t + 3 * c + r];
            const Eigen::Matrix3d F = Ds * DmInv;
            const auto& m = scene.materials[scene.tet_material[t]];
            const Eigen::Matrix3d P = snh_pk1(F, m.mu_lame, m.lambda_hat, m.alpha_hat);
            const Eigen::Matrix3d H = h * h * scene.volume[t] * P * DmInv.transpose();
            Eigen::Vector3d f0 = Eigen::Vector3d::Zero();
            for (int k = 0; k < 3; ++k) {
                g.segment<3>(3 * tet[k + 1]) += H.col(k);
                f0 -= H.col(k);
            }
            g.segment<3>(3 * tet[0]) += f0;
        }
        for (int i = scene.n_free; i < scene.n_vertices; ++i) g.segment<3>(3 * i).setZero();
        return g;
    }

    Eigen::MatrixXd hessian_fd(const Eigen::VectorXd& xx) const {
        const int n = n_free3;
        Eigen::MatrixXd H(n, n);
        const double eps = 1e-6;
        for (int j = 0; j < n; ++j) {
            Eigen::VectorXd xp = xx, xm = xx;
            xp[j] += eps;
            xm[j] -= eps;
            const Eigen::VectorXd gp = gradient(xp), gm = gradient(xm);
            H.col(j) = (gp.head(n) - gm.head(n)) / (2.0 * eps);
        }
        return 0.5 * (H + H.transpose());
    }

    void step() {
        const Eigen::VectorXd x_prev = x;
        x_tilde = x;
        const Eigen::Vector3d g = scene.desc.simulation.gravity;
        for (int i = 0; i < scene.n_free; ++i)
            x_tilde.segment<3>(3 * i) += h * v.segment<3>(3 * i) + h * h * g;
        // prescribed vertices hold their positions in this test (zero-velocity Dirichlet)
        Eigen::VectorXd xx = x;
        for (int it = 0; it < 50; ++it) {
            const Eigen::VectorXd gr = gradient(xx);
            if (gr.head(n_free3).norm() < 1e-12) break;
            const Eigen::MatrixXd H = hessian_fd(xx);
            const Eigen::VectorXd p = H.ldlt().solve(-gr.head(n_free3));
            double r = 1.0;
            const double E0 = energy(xx);
            for (int ls = 0; ls < 30; ++ls) {
                Eigen::VectorXd xt = xx;
                xt.head(n_free3) += r * p;
                if (energy(xt) <= E0) { xx = xt; break; }
                r *= 0.5;
            }
        }
        for (int i = 0; i < scene.n_free; ++i)
            v.segment<3>(3 * i) = (xx.segment<3>(3 * i) - x_prev.segment<3>(3 * i)) / h;
        x = xx;
    }
};

// A single tet: three vertices prescribed, one free, under gravity.
cs::Scene single_tet_scene(double dt) {
    cs::Scene s;
    s.desc.simulation.dt = dt;
    s.desc.simulation.gravity = cs::Vec3(0, -9.81, 0);
    s.desc.contact.enable = false;
    s.desc.newton.inner_max_iters = 20;
    s.desc.linear_solver.rel_tol = 1e-12;
    s.desc.contact.K_min = 1;
    s.desc.contact.epsilon = 1e-3;
    s.desc.contact.inversion_free = "off";

    s.n_vertices = 4;
    s.n_free = 1;
    s.n_body_vertices = 4;
    s.x0.resize(3, 4);
    s.x0.col(0) = cs::Vec3(0.3, 0.9, 0.25);   // free
    s.x0.col(1) = cs::Vec3(0, 0, 0);
    s.x0.col(2) = cs::Vec3(1, 0, 0);
    s.x0.col(3) = cs::Vec3(0, 0, 1);
    s.v0.setZero(3, 4);
    s.mass = {0.5, 0.0, 0.0, 0.0};
    s.thickness.assign(4, 0.0);
    s.body_id.assign(4, 0);
    s.contact_id.assign(4, 0);
    s.is_prescribed = {0, 1, 1, 1};

    s.n_tets = 1;
    s.tets = {{0, 1, 2, 3}};
    // rest shape = the initial configuration, so the first step starts stress free
    Eigen::Matrix3d Dm;
    for (int k = 0; k < 3; ++k) Dm.col(k) = s.x0.col(k + 1) - s.x0.col(0);
    const Eigen::Matrix3d DmInv = Dm.inverse();
    s.DmInv.resize(9);
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) s.DmInv[3 * c + r] = DmInv(r, c);
    s.volume = {std::abs(Dm.determinant()) / 6.0};
    s.tet_material = {0};

    cs::MaterialDesc m;
    m.name = "soft";
    m.model = cs::MaterialModel::SNH;
    m.E = 1e5;
    m.nu = 0.3;
    m.density = 1000.0;
    m.mu_lame = m.E / (2.0 * (1.0 + m.nu));
    m.lambda_lame = m.E * m.nu / ((1.0 + m.nu) * (1.0 - 2.0 * m.nu));
    m.lambda_hat = m.lambda_lame + m.mu_lame;
    m.alpha_hat = 1.0 + m.mu_lame / m.lambda_hat;
    s.materials = {m};

    cs::BodyInfo b;
    b.name = "tet";
    b.kind = cs::BodyKind::Deformable;
    b.vertex_begin = 0;
    b.vertex_end = 4;
    b.material_id = 0;
    b.local_to_global = {0, 1, 2, 3};
    s.bodies = {b};
    s.contact_table.n = 1;
    s.contact_table.enabled = {0};
    s.contact_table.friction = {0.0};
    s.bbox_diagonal = 1.7;
    s.body_needs_inversion_guard = {0};
    return s;
}

}  // namespace

int main() {
    cs::set_log_level("warn");

    // ---- 1. single tet: GPU stepper vs the host Newton reference -----------------------
    std::printf("single tet, 10 steps, GPU vs host Newton:\n");
    {
        const double dt = 0.005;
        cs::Scene scene = single_tet_scene(dt);
        cs::Stepper stepper(scene);
        HostRef ref(scene);
        Eigen::Matrix3Xd X;
        double worst = 0.0;
        for (int k = 0; k < 10; ++k) {
            stepper.step();
            ref.step();
            stepper.positions(X);
            const Eigen::Vector3d gpu = X.col(0);
            const Eigen::Vector3d host = ref.x.segment<3>(0);
            worst = std::max(worst, (gpu - host).norm());
        }
        check(worst < 1e-9, "free vertex matches the host Newton solve after 10 steps", worst, 0.0);
        // the vertex must fall, and stay above the fixed face
        stepper.positions(X);
        check(X(1, 0) < scene.x0(1, 0), "the free vertex fell under gravity", X(1, 0), scene.x0(1, 0));
    }

    // ---- 2. hanging bar from the config ------------------------------------------------
    std::printf("hanging bar (app/config/hanging_bar.json):\n");
    {
        cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "hanging_bar.json");
        desc.simulation.frames = 30;
        cs::Scene scene = cs::build_scene(desc);
        check(scene.n_free > 0 && scene.n_free < scene.n_vertices, "the bar has both free and pinned vertices",
              scene.n_free, scene.n_vertices);
        cs::Stepper stepper(scene);
        Eigen::Matrix3Xd X0, X;
        stepper.positions(X0);
        double prev_energy = 1e300;
        bool finite = true;
        for (int k = 0; k < desc.simulation.frames; ++k) {
            stepper.step();
            const auto& s = stepper.last_stats();
            if (!std::isfinite(s.energy)) finite = false;
            prev_energy = s.energy;
        }
        stepper.positions(X);
        check(finite, "the incremental potential stays finite", prev_energy, 0.0);
        check(X.allFinite(), "positions stay finite");
        // the pinned end must not move, the free end must sag
        double pinned_move = 0.0, free_sag = 0.0;
        for (int i = 0; i < scene.n_vertices; ++i) {
            if (scene.is_prescribed[i]) pinned_move = std::max(pinned_move, (X.col(i) - X0.col(i)).norm());
            else free_sag = std::max(free_sag, X0(1, i) - X(1, i));
        }
        check(pinned_move < 1e-12, "pinned vertices do not move", pinned_move, 0.0);
        check(free_sag > 1e-4, "the free end sags under gravity", free_sag, 0.0);
    }

    std::printf(failures ? "test_stepper_elastic: %d FAILURES\n" : "test_stepper_elastic: OK\n", failures);
    return failures ? 1 : 0;
}
