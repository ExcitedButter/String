// M11: BendingSystem kernels against a host reference on a randomly deformed sheet -- energy,
// gradient (through finite differences of theta, independent of the analytic formula), and the
// symmetry and positive semi-definiteness of the Gauss-Newton SpMV. S3 follow-up F1: a hinge across
// the branch cut of theta (rest +175 deg, theta -175 deg) is driven the short way (+10 deg), its energy
// continuous through 180 deg and its gradient consistent with finite differences there.
#include <core/log.h>
#include <core/typedef.cuh>
#include <core/device_buffer.cuh>
#include <fem/bending.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <vector>
using V3 = Eigen::Vector3d;
static double dihedral(const V3& a, const V3& b, const V3& c, const V3& d) {
    const V3 n1 = (b - a).cross(c - a), n2 = (c - d).cross(b - d);
    double cs = n1.dot(n2) / std::sqrt(n1.squaredNorm() * n2.squaredNorm());
    cs = std::min(1.0, std::max(-1.0, cs));
    double th = std::acos(cs);
    if (n2.cross(n1).dot(b - c) < 0.0) th = -th;
    return th;
}
// theta - theta_rest taken the short way, to (-pi, pi], as the kernels do (both angles lie in [-pi, pi])
static double wrap_pi(double d) {
    const double pi = 3.14159265358979323846;
    if (d > pi) d -= 2.0 * pi;
    else if (d <= -pi) d += 2.0 * pi;
    return d;
}
int main() {
    cs::set_log_level("warn");
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    desc.materials["sheet"].k_bend = 5e-2;
    desc.bodies[0].dirichlet.clear();
    const cs::Scene scene = cs::build_scene(desc);
    cs::BendingSystem bend(scene);
    std::printf("hinges %d, free %d\n", bend.n_hinges(), scene.n_free);
    // deformed positions: rest + random out-of-plane and in-plane noise
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> uni(-1.0, 1.0);
    Eigen::Matrix3Xd X = scene.x0;
    for (int i = 0; i < X.cols(); ++i) X.col(i) += 0.004 * V3(uni(rng), uni(rng), uni(rng));
    std::vector<cs::real3> hx(X.cols());
    for (int i = 0; i < X.cols(); ++i) hx[i] = cs::make_real3(cs::real(X(0, i)), cs::real(X(1, i)), cs::real(X(2, i)));
    cs::DeviceArray<cs::real3> dx(hx);
    const double h2 = 1e-4;
    // ---- host reference: rebuild the same hinge set from surf_tris (same rule as the Impl)
    const cs::MaterialDesc& mat = scene.materials[0];
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> ef;
    for (size_t f = 0; f < scene.surf_tris.size(); ++f) {
        const auto& t = scene.surf_tris[f];
        for (int k = 0; k < 3; ++k) {
            int u = t[k], w = t[(k + 1) % 3], o = t[(k + 2) % 3];
            if (u > w) std::swap(u, w);
            ef[{u, w}].push_back({int(f), o});
        }
    }
    double E_host = 0.0;
    Eigen::Matrix3Xd G_host = Eigen::Matrix3Xd::Zero(3, scene.n_free);
    int nh = 0;
    for (const auto& [edge, faces] : ef) {
        if (faces.size() != 2) continue;
        const int a = faces[0].second, b = edge.first, c = edge.second, d = faces[1].second;
        const V3 A = scene.x0.col(a), B = scene.x0.col(b), C = scene.x0.col(c), D = scene.x0.col(d);
        const double len = (C - B).norm();
        const double area1 = 0.5 * ((B - A).cross(C - A)).norm(), area2 = 0.5 * ((C - D).cross(B - D)).norm();
        const double hbar = (area1 + area2) / (3.0 * len);
        const double coeff = 2.0 * mat.k_bend * len / hbar;
        const double rest = dihedral(A, B, C, D);
        const V3 xa = X.col(a), xb = X.col(b), xc = X.col(c), xd = X.col(d);
        const double th = dihedral(xa, xb, xc, xd);
        const double dr = wrap_pi(th - rest);
        E_host += h2 * 0.5 * coeff * dr * dr;
        // gradient by central FD of theta (independent of the analytic formula)
        const int ids[4] = {a, b, c, d};
        for (int v = 0; v < 4; ++v)
            for (int k = 0; k < 3; ++k) {
                V3 P[4] = {xa, xb, xc, xd}, M[4] = {xa, xb, xc, xd};
                const double hh = 1e-6;
                P[v][k] += hh; M[v][k] -= hh;
                const double dth = (dihedral(P[0], P[1], P[2], P[3]) - dihedral(M[0], M[1], M[2], M[3])) / (2 * hh);
                if (ids[v] < scene.n_free) G_host(k, ids[v]) += h2 * coeff * dr * dth;
            }
        ++nh;
    }
    // ---- device
    bend.cache(dx.data());
    const double E_dev = bend.energy(dx.data(), cs::real(h2));
    cs::DeviceArray<cs::real3> G(size_t(scene.n_free));
    G.zero();
    bend.add_gradient(cs::real(h2), G.data());
    std::vector<cs::real3> hg;
    G.download(hg);
    double worst = 0.0, gnorm = 0.0;
    for (int i = 0; i < scene.n_free; ++i) {
        const V3 g(hg[i].x, hg[i].y, hg[i].z);
        worst = std::max(worst, (g - G_host.col(i)).norm());
        gnorm = std::max(gnorm, G_host.col(i).norm());
    }
    std::printf("host hinges %d | energy host %.6e device %.6e | max|dG| %.3e (max |G| %.3e)\n", nh, E_host, E_dev,
                worst, gnorm);
    int failures = 0;
    if (nh != bend.n_hinges()) { ++failures; std::printf("  FAIL hinge count\n"); }
    if (std::fabs(E_host - E_dev) > 1e-9 * std::max(1.0, std::fabs(E_host))) { ++failures; std::printf("  FAIL energy\n"); }
    if (worst > 1e-6 * std::max(1.0, gnorm)) { ++failures; std::printf("  FAIL gradient\n"); }
    // ---- SpMV symmetry and consistency with the diagonal
    cs::DeviceArray<cs::real3> p(size_t(scene.n_free)), q(size_t(scene.n_free)), Ap(size_t(scene.n_free)), Aq(size_t(scene.n_free));
    std::vector<cs::real3> hp(scene.n_free), hq(scene.n_free);
    for (int i = 0; i < scene.n_free; ++i) { hp[i] = cs::make_real3(uni(rng), uni(rng), uni(rng)); hq[i] = cs::make_real3(uni(rng), uni(rng), uni(rng)); }
    p.upload(hp); q.upload(hq); Ap.zero(); Aq.zero();
    bend.spmv_add(cs::real(h2), p.data(), Ap.data());
    bend.spmv_add(cs::real(h2), q.data(), Aq.data());
    std::vector<cs::real3> hAp, hAq; Ap.download(hAp); Aq.download(hAq);
    double qAp = 0, pAq = 0, pAp = 0;
    for (int i = 0; i < scene.n_free; ++i) {
        qAp += hq[i].x * hAp[i].x + hq[i].y * hAp[i].y + hq[i].z * hAp[i].z;
        pAq += hp[i].x * hAq[i].x + hp[i].y * hAq[i].y + hp[i].z * hAq[i].z;
        pAp += hp[i].x * hAp[i].x + hp[i].y * hAp[i].y + hp[i].z * hAp[i].z;
    }
    std::printf("SpMV: q.Ap = %.6e  p.Aq = %.6e  (symmetry rel %.2e)  p.Ap = %.6e (%s)\n", qAp, pAq,
                std::fabs(qAp - pAq) / std::max(1e-300, std::fabs(qAp)), pAp, pAp >= 0 ? "PSD ok" : "NOT PSD");
    if (std::fabs(qAp - pAq) > 1e-10 * std::max(1.0, std::fabs(qAp))) { ++failures; std::printf("  FAIL SpMV symmetry\n"); }
    if (pAp < 0) { ++failures; std::printf("  FAIL SpMV not PSD\n"); }
    // ---- the branch cut (S3 follow-up F1, found by S4 Task 4). theta = +-acos(.) lies in [-pi, pi], so a crease folded near
    // 180 deg that folds on past 180 deg reads theta = -175 deg against its rest +175 deg. theta - theta_rest must then be taken
    // the short way, +10 deg; unwrapped it is -350 deg, and the energy drives the crease the long way round.
    // One hinge (a, b, c, d) = vertices (0, 1, 2, 3): the edge b-c on the x axis, a in the z = 0 plane, and d turned by phi
    // about the x axis from the flat position (phi = 0), so that theta = phi wrapped to (-pi, pi]. The rest is phi = 175 deg.
    {
        const double deg = 3.14159265358979323846 / 180.0;
        auto d_at = [](double phi) { return V3(0.5, -std::cos(phi), -std::sin(phi)); };
        auto dd_dphi = [](double phi) { return V3(0.0, std::sin(phi), -std::cos(phi)); };
        cs::Scene s1;
        s1.n_vertices = s1.n_free = s1.n_body_vertices = 4;
        s1.x0.resize(3, 4);
        s1.x0.col(0) = V3(0.5, 1.0, 0.0);
        s1.x0.col(1) = V3(0.0, 0.0, 0.0);
        s1.x0.col(2) = V3(1.0, 0.0, 0.0);
        s1.x0.col(3) = d_at(175.0 * deg);
        s1.is_prescribed.assign(4, 0);
        cs::MaterialDesc m1;
        m1.model = cs::MaterialModel::ClothStVK;
        m1.k_bend = 1e-3;
        s1.materials.push_back(m1);
        cs::BodyInfo b1;
        b1.material_id = 0;
        s1.bodies.push_back(b1);
        s1.surf_tris = {{0, 1, 2}, {2, 1, 3}};
        s1.surf_tri_body = {0, 0};
        cs::BendingSystem one(s1);
        const double c1 = 6.0 * m1.k_bend;   // c = 2 k_b |e| / hbar, |e| = 1 and hbar = (1/2 + 1/2) / 3 at the rest
        cs::DeviceArray<cs::real3> x1(size_t(4)), g1(size_t(4));
        auto upload = [&](const Eigen::Matrix3Xd& Y) {
            std::vector<cs::real3> h(size_t(Y.cols()));
            for (int i = 0; i < Y.cols(); ++i) h[i] = cs::make_real3(cs::real(Y(0, i)), cs::real(Y(1, i)), cs::real(Y(2, i)));
            x1.upload(h);
        };
        auto energy_at = [&](const Eigen::Matrix3Xd& Y) { upload(Y); return one.energy(x1.data(), cs::real(1)); };
        auto gradient_at = [&](const Eigen::Matrix3Xd& Y) {
            upload(Y);
            one.cache(x1.data());
            g1.zero();
            one.add_gradient(cs::real(1), g1.data());
            std::vector<cs::real3> h;
            g1.download(h);
            Eigen::Matrix3Xd G1(3, 4);
            for (int i = 0; i < 4; ++i) G1.col(i) = V3(h[i].x, h[i].y, h[i].z);
            return G1;
        };
        auto at_phi = [&](double phi) { Eigen::Matrix3Xd Y = s1.x0; Y.col(3) = d_at(phi); return Y; };
        if (one.n_hinges() != 1) { ++failures; std::printf("  FAIL the branch-cut scene has %d hinges, not 1\n", one.n_hinges()); }
        // theta = -175 deg: the energy says |dth| = 10 deg, and dE/dphi = c (theta - theta_rest) dtheta/dphi = c x (+10 deg)
        // (dtheta/dphi = 1): positive, the energy grows as the crease folds on, and the force turns it back through 180 deg
        const Eigen::Matrix3Xd Xc = at_phi(185.0 * deg);
        const double th_c = dihedral(Xc.col(0), Xc.col(1), Xc.col(2), Xc.col(3));
        const double E_c = energy_at(Xc);
        const double dth_c = std::sqrt(2.0 * E_c / c1);
        const Eigen::Matrix3Xd Gc = gradient_at(Xc);
        const double slope_c = Gc.col(3).dot(dd_dphi(185.0 * deg));
        std::printf("branch cut: one hinge, rest +175 deg, theta %.6f deg | |dth| from the energy %.9f deg (unwrapped: 350) | "
                    "dE/dphi / c %.9f deg (want +10)\n", th_c / deg, dth_c / deg, slope_c / c1 / deg);
        if (std::fabs(th_c / deg + 175.0) > 1e-9) { ++failures; std::printf("  FAIL the setup's theta is not -175 deg\n"); }
        if (std::fabs(dth_c - 10.0 * deg) > 1e-9 * 10.0 * deg) { ++failures; std::printf("  FAIL |dth| is not the short way (10 deg)\n"); }
        if (std::fabs(slope_c - c1 * 10.0 * deg) > 1e-9 * c1 * 10.0 * deg) { ++failures; std::printf("  FAIL the gradient's sign or size (want c x +10 deg)\n"); }
        // the device gradient against central differences of the device energy, every coordinate, at theta = -175 deg
        {
            double worst_fd = 0.0, gmax = 0.0;
            const double hh = 1e-6;
            for (int v = 0; v < 4; ++v)
                for (int k = 0; k < 3; ++k) {
                    Eigen::Matrix3Xd P = Xc, M = Xc;
                    P(k, v) += hh;
                    M(k, v) -= hh;
                    const double fd = (energy_at(P) - energy_at(M)) / (2.0 * hh);
                    worst_fd = std::max(worst_fd, std::fabs(fd - Gc(k, v)));
                    gmax = std::max(gmax, std::fabs(Gc(k, v)));
                }
            std::printf("            gradient vs central differences of the energy at theta = -175 deg: max|dG| %.3e (max |G| %.3e)\n",
                        worst_fd, gmax);
            if (worst_fd > 1e-6 * gmax) { ++failures; std::printf("  FAIL gradient vs finite differences at -175 deg\n"); }
        }
        // through the cut: for phi = 170..190 deg the energy is c/2 (phi - 175 deg)^2 (theta jumps from +180 to -180 deg at
        // phi = 180 deg; the energy must not), and at phi = 180 deg (theta = 180 deg) the central difference in phi that
        // straddles the cut matches the gradient, c x 5 deg
        {
            double worst_e = 0.0;
            for (int p = 170; p <= 190; ++p) {
                const double want = 0.5 * c1 * std::pow((p - 175.0) * deg, 2);
                worst_e = std::max(worst_e, std::fabs(energy_at(at_phi(p * deg)) - want) / (0.5 * c1 * std::pow(15.0 * deg, 2)));
            }
            const double dphi = 1e-3;
            const double fd = (energy_at(at_phi(180.0 * deg + dphi)) - energy_at(at_phi(180.0 * deg - dphi))) / (2.0 * dphi);
            const double an = gradient_at(at_phi(180.0 * deg)).col(3).dot(dd_dphi(180.0 * deg));
            std::printf("            phi 170..190 deg: energy vs c/2 (phi - 175 deg)^2, worst rel %.3e | at the cut dE/dphi: "
                        "FD %.9e, gradient %.9e (c x 5 deg = %.9e)\n", worst_e, fd, an, c1 * 5.0 * deg);
            if (worst_e > 1e-9) { ++failures; std::printf("  FAIL the energy is not c/2 (phi - 175 deg)^2 through the cut\n"); }
            if (std::fabs(fd - c1 * 5.0 * deg) > 1e-6 * c1 * 5.0 * deg) { ++failures; std::printf("  FAIL finite differences across the cut\n"); }
            if (std::fabs(an - c1 * 5.0 * deg) > 1e-9 * c1 * 5.0 * deg) { ++failures; std::printf("  FAIL the gradient at the cut\n"); }
        }
    }
    std::printf(failures ? "test_bending_device: %d FAILURES\n" : "test_bending_device: OK\n", failures);
    return failures ? 1 : 0;
}
