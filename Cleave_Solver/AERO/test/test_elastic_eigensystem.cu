// test_elastic_eigensystem: the analytic eigen-system of d^2 Psi / dF^2 (math spec 3.3, the
// per-model table) and the first Piola-Kirchhoff stress (3.4) of src/fem/elastic_models.cuh.
//
// Oracles, per model (0 SNH, 1 NH, 2 COR) and per test matrix F:
//   * the 9x9 F-Hessian by central finite differences of Psi, its eigenvalues from
//     Eigen::SelfAdjointEigenSolver, compared with the analytic set {a_s, tau_ij, phi_ij};
//   * the same 9x9 matrix rebuilt from the analytic eigenpairs (Q_k = U D_k V^T) and compared
//     entry by entry - this also checks the eigenVECTORS, which a spectrum comparison misses;
//   * P against central differences of Psi;
//   * for SNH, the eigen-system of coupled_solver's libcwheels/energy/stable_neohookean_tet.h
//     (HOBAK's buildEigensystem), ported below.
// Matrix families: well conditioned, stretched, inverted (det < 0), near-degenerate singular
// values, exact rest state and exact rotations.
#include <core/cuda_check.h>
#include <core/svd3.cuh>
#include <core/typedef.cuh>
#include <fem/elastic_models.cuh>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace {

using cs::fem::ModelParams;
using Mat9 = Eigen::Matrix<double, 9, 9>;
using Vec9 = Eigen::Matrix<double, 9, 1>;
using Mat3 = Eigen::Matrix3d;
using Vec3d = Eigen::Vector3d;

int g_failures = 0;

void fail(const std::string& what, double got, double tol)
{
    std::printf("  FAIL %-58s  err %.3e  tol %.1e\n", what.c_str(), got, tol);
    ++g_failures;
}
void check(bool ok, const std::string& what, double got, double tol)
{
    if (!ok) fail(what, got, tol);
}

// --------------------------------------------------------------------------------------------
// Conversions: our matrices are column-major arrays of 9, index 3*c + r.
// --------------------------------------------------------------------------------------------
Mat3 to_eigen(const double* M)
{
    Mat3 A;
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) A(r, c) = M[3 * c + r];
    return A;
}
void from_eigen(const Mat3& A, double* M)
{
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) M[3 * c + r] = A(r, c);
}
// flatten(M)[3*c + r] = M(r, c) - the column-major flatten of both libcwheels and this file.
Vec9 flatten(const Mat3& A)
{
    Vec9 v;
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) v[3 * c + r] = A(r, c);
    return v;
}

// --------------------------------------------------------------------------------------------
// Finite differences of Psi(F)
// --------------------------------------------------------------------------------------------
double psi_of(const ModelParams<double>& p, const double* F) { return cs::fem::psi_F(p, F); }

double fd_step(const double* F)
{
    double m = 1.0;
    for (int i = 0; i < 9; ++i) m = std::max(m, std::fabs(F[i]));
    return 1e-4 * m;
}

// dPsi/dF by central differences (step tuned for the value, not the second difference).
void fd_gradient(const ModelParams<double>& p, const double* F, double* G)
{
    const double h = 1e-6 * fd_step(F) / 1e-4;  // = 1e-6 * scale
    for (int i = 0; i < 9; ++i) {
        double Fp[9], Fm[9];
        for (int k = 0; k < 9; ++k) Fp[k] = Fm[k] = F[k];
        Fp[i] += h;
        Fm[i] -= h;
        G[i] = (psi_of(p, Fp) - psi_of(p, Fm)) / (2.0 * h);
    }
}

Mat9 fd_hessian(const ModelParams<double>& p, const double* F)
{
    const double h = fd_step(F);
    Mat9 H;
    for (int i = 0; i < 9; ++i) {
        for (int j = i; j < 9; ++j) {
            double Fpp[9], Fpm[9], Fmp[9], Fmm[9];
            for (int k = 0; k < 9; ++k) Fpp[k] = Fpm[k] = Fmp[k] = Fmm[k] = F[k];
            Fpp[i] += h; Fpp[j] += h;
            Fpm[i] += h; Fpm[j] -= h;
            Fmp[i] -= h; Fmp[j] += h;
            Fmm[i] -= h; Fmm[j] -= h;
            const double v =
                (psi_of(p, Fpp) - psi_of(p, Fpm) - psi_of(p, Fmp) + psi_of(p, Fmm)) / (4.0 * h * h);
            H(i, j) = v;
            H(j, i) = v;
        }
    }
    return H;
}

// --------------------------------------------------------------------------------------------
// The analytic eigen-system as a dense 9x9: H = sum_k lambda_k q_k q_k^T with the eigenvectors
// of MS 3.3 (Q_s = U diag(q_s) V^T, twist / flip from the canonical basis).
// --------------------------------------------------------------------------------------------
void analytic_eigenvectors(const double* U, const double* V, const double* q, Mat9& Q)
{
    const Mat3 Um = to_eigen(U), Vm = to_eigen(V), qm = to_eigen(q);
    const double inv_sqrt2 = 1.0 / std::sqrt(2.0);
    for (int s = 0; s < 3; ++s) Q.col(s) = flatten(Um * qm.col(s).asDiagonal() * Vm.transpose());
    for (int pr = 0; pr < 3; ++pr) {
        const int i = cs::fem::pair_i(pr), j = cs::fem::pair_j(pr);
        Mat3 T = Mat3::Zero(), L = Mat3::Zero();
        T(i, j) = 1.0; T(j, i) = -1.0;
        L(i, j) = 1.0; L(j, i) = 1.0;
        Q.col(3 + pr) = inv_sqrt2 * flatten(Um * T * Vm.transpose());
        Q.col(6 + pr) = inv_sqrt2 * flatten(Um * L * Vm.transpose());
    }
}

Mat9 analytic_hessian(const double* eig, const Mat9& Q)
{
    Mat9 H = Mat9::Zero();
    for (int k = 0; k < 9; ++k) H += eig[k] * Q.col(k) * Q.col(k).transpose();
    return H;
}

// --------------------------------------------------------------------------------------------
// CPU oracle: coupled_solver/src/libcwheels/energy/stable_neohookean_tet.h buildEigensystem
// (HOBAK SNH), verbatim in structure. Its (mu, lambda) are our (mu, lambda_hat) and its
// alpha = 1 + mu/lambda is our alpha_hat.
// --------------------------------------------------------------------------------------------
void hobak_snh_eigensystem(double mu, double lambda, const Mat3& U, const Vec3d& Sigma, const Mat3& V,
                           Vec9& evals, Mat9& evecs)
{
    const double J = Sigma[0] * Sigma[1] * Sigma[2];
    const double front = lambda * (J - 1.0) - mu;
    evals[0] = front * Sigma[0] + mu;   // twist, third index 0  -> our tau_12
    evals[1] = front * Sigma[1] + mu;   //                    1  -> our tau_02
    evals[2] = front * Sigma[2] + mu;   //                    2  -> our tau_01
    evals[3] = -front * Sigma[0] + mu;  // flip                0  -> our phi_12
    evals[4] = -front * Sigma[1] + mu;
    evals[5] = -front * Sigma[2] + mu;

    Mat3 A;
    A(0, 0) = mu + lambda * Sigma[1] * Sigma[1] * Sigma[2] * Sigma[2];
    A(1, 1) = mu + lambda * Sigma[0] * Sigma[0] * Sigma[2] * Sigma[2];
    A(2, 2) = mu + lambda * Sigma[0] * Sigma[0] * Sigma[1] * Sigma[1];
    const double frontOffDiag = lambda * (2.0 * J - 1.0) - mu;
    A(0, 1) = A(1, 0) = frontOffDiag * Sigma[2];
    A(0, 2) = A(2, 0) = frontOffDiag * Sigma[1];
    A(1, 2) = A(2, 1) = frontOffDiag * Sigma[0];
    const Eigen::SelfAdjointEigenSolver<Mat3> Aeigs(A);
    for (int x = 0; x < 3; ++x) evals[x + 6] = Aeigs.eigenvalues()[x];

    // buildTwistAndFlipEigenvectors: T0/T1/T2 are the x/y/z twists, L0/L1/L2 the flips.
    const double s = 1.0 / std::sqrt(2.0);
    for (int axis = 0; axis < 3; ++axis) {
        const int i = (axis + 1) % 3, j = (axis + 2) % 3;
        Mat3 T = Mat3::Zero(), L = Mat3::Zero();
        T(i, j) = -1.0; T(j, i) = 1.0;
        L(i, j) = 1.0; L(j, i) = 1.0;
        evecs.col(axis) = s * flatten(U * T * V.transpose());
        evecs.col(3 + axis) = s * flatten(U * L * V.transpose());
    }
    // buildScalingEigenvectors
    for (int x = 0; x < 3; ++x)
        evecs.col(6 + x) = flatten(U * Aeigs.eigenvectors().col(x).asDiagonal() * V.transpose());
}

// --------------------------------------------------------------------------------------------
// One (model, F) case
// --------------------------------------------------------------------------------------------
struct Tol {
    double eig = 1e-5;   // eigenvalue set, relative to max |lambda|
    double hess = 1e-5;  // 9x9 entries, relative to max |H|
    double pk1 = 1e-6;   // P, relative to max |P|
};

void run_case(const std::string& label, const ModelParams<double>& p, const double* F, const Tol& tol)
{
    double U[9], S[3], V[9];
    cs::svd3(F, U, S, V);

    double eig[9], q[9];
    cs::fem::eigen_system(p, S, eig, q);

    Mat9 Q;
    analytic_eigenvectors(U, V, q, Q);
    const Mat9 Ha = analytic_hessian(eig, Q);
    const Mat9 Hn = fd_hessian(p, F);

    // The eigenvectors must be an orthonormal basis of R^9 for the reconstruction to mean
    // anything; check it explicitly.
    const double orth = (Q.transpose() * Q - Mat9::Identity()).cwiseAbs().maxCoeff();
    check(orth < 1e-12, label + " eigenvector orthonormality", orth, 1e-12);

    // (a) spectra
    const Eigen::SelfAdjointEigenSolver<Mat9> es(Hn);
    std::array<double, 9> num{}, ana{};
    for (int k = 0; k < 9; ++k) {
        num[k] = es.eigenvalues()[k];
        ana[k] = eig[k];
    }
    std::sort(num.begin(), num.end());
    std::sort(ana.begin(), ana.end());
    double scale = 1e-30, emax = 0.0;
    for (int k = 0; k < 9; ++k) scale = std::max(scale, std::fabs(ana[k]));
    for (int k = 0; k < 9; ++k) emax = std::max(emax, std::fabs(num[k] - ana[k]));
    check(emax <= tol.eig * scale, label + " eigenvalues vs FD Hessian", emax / scale, tol.eig);

    // (b) the full matrix (catches wrong eigenvectors / a wrong pairing of value and vector)
    const double hscale = std::max(1e-30, Ha.cwiseAbs().maxCoeff());
    const double herr = (Ha - Hn).cwiseAbs().maxCoeff();
    check(herr <= tol.hess * hscale, label + " Hessian vs FD, entrywise", herr / hscale, tol.hess);

    // (c) PK1
    double P[9], Pn[9];
    cs::fem::pk1(p, F, U, V, P);
    fd_gradient(p, F, Pn);
    // At the rest state and at pure rotations P is exactly zero, so the comparison is scaled by
    // the natural stress unit mu * max(1, |F|) rather than by |P| itself.
    double pscale = 1e-30, perr = 0.0, fmax = 1.0;
    for (int i = 0; i < 9; ++i) fmax = std::max(fmax, std::fabs(F[i]));
    pscale = std::max(pscale, p.mu * fmax);
    for (int i = 0; i < 9; ++i) pscale = std::max(pscale, std::fabs(P[i]));
    for (int i = 0; i < 9; ++i) perr = std::max(perr, std::fabs(P[i] - Pn[i]));
    check(perr <= tol.pk1 * pscale, label + " PK1 vs FD gradient", perr / pscale, tol.pk1);

    // (d) SNH against the libcwheels / HOBAK eigen-system
    if (p.model == cs::fem::kSNH) {
        Vec9 oev;
        Mat9 oevec;
        hobak_snh_eigensystem(p.mu, p.lambda_hat, to_eigen(U), Vec3d(S[0], S[1], S[2]), to_eigen(V), oev, oevec);
        std::array<double, 9> ov{};
        for (int k = 0; k < 9; ++k) ov[k] = oev[k];
        std::sort(ov.begin(), ov.end());
        double oerr = 0.0;
        for (int k = 0; k < 9; ++k) oerr = std::max(oerr, std::fabs(ov[k] - ana[k]));
        check(oerr <= 1e-11 * scale, label + " eigenvalues vs libcwheels SNH", oerr / scale, 1e-11);

        Mat9 Ho = Mat9::Zero();
        for (int k = 0; k < 9; ++k) Ho += oev[k] * oevec.col(k) * oevec.col(k).transpose();
        const double oherr = (Ho - Ha).cwiseAbs().maxCoeff();
        check(oherr <= 1e-11 * hscale, label + " Hessian vs libcwheels SNH", oherr / hscale, 1e-11);
    }
}

// --------------------------------------------------------------------------------------------
// Test matrices
// --------------------------------------------------------------------------------------------
Mat3 random_rotation(std::mt19937_64& rng)
{
    std::normal_distribution<double> nd(0.0, 1.0);
    Mat3 A;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) A(i, j) = nd(rng);
    Eigen::HouseholderQR<Mat3> qr(A);
    Mat3 Q = qr.householderQ();
    if (Q.determinant() < 0) Q.col(2) *= -1.0;
    return Q;
}

struct Case {
    std::string name;
    double F[9];
    bool nh_ok;  // NH is undefined for J <= 0
};

std::vector<Case> make_cases()
{
    std::mt19937_64 rng(20260901u);
    std::vector<Case> out;
    auto push = [&](const std::string& name, const Vec3d& s, bool nh_ok) {
        const Mat3 R1 = random_rotation(rng), R2 = random_rotation(rng);
        Case c;
        c.name = name;
        from_eigen(R1 * s.asDiagonal() * R2.transpose(), c.F);
        c.nh_ok = nh_ok;
        out.push_back(c);
    };

    // rest state and pure rotations: twist eigenvalues must vanish (MS 3.3 sanity check)
    {
        Case c;
        c.name = "rest";
        from_eigen(Mat3::Identity(), c.F);
        c.nh_ok = true;
        out.push_back(c);
    }
    for (int k = 0; k < 3; ++k) push("rotation", Vec3d(1.0, 1.0, 1.0), true);

    std::uniform_real_distribution<double> ud(0.6, 1.6);
    for (int k = 0; k < 8; ++k) {
        Vec3d s(ud(rng), ud(rng), ud(rng));
        std::sort(s.data(), s.data() + 3, std::greater<double>());
        push("well-conditioned", s, true);
    }
    std::uniform_real_distribution<double> us(0.25, 4.0);
    for (int k = 0; k < 8; ++k) {
        Vec3d s(us(rng), us(rng), us(rng));
        std::sort(s.data(), s.data() + 3, std::greater<double>());
        push("stretched", s, true);
    }
    // inverted: sigma_3 < 0 and |sigma_3| kept away from sigma_2 (COR's twist eigenvalue
    // 2mu - 4mu/(sigma_i + sigma_j) is genuinely singular at sigma_i = -sigma_j).
    push("inverted", Vec3d(1.30, 0.90, -0.55), false);
    push("inverted", Vec3d(2.40, 1.10, -0.30), false);
    push("inverted", Vec3d(1.05, 0.95, -0.60), false);
    // near-degenerate singular values: the sigma_i -> sigma_j limit of the flip eigenvalue
    for (double gap : {1e-3, 1e-6, 1e-9, 0.0}) {
        push("near-degenerate(12)", Vec3d(1.4, 0.9 + gap, 0.9), true);
        push("near-degenerate(01)", Vec3d(1.1 + gap, 1.1, 0.7), true);
        push("near-degenerate(all)", Vec3d(1.2 + gap, 1.2, 1.2 - gap), true);
    }
    return out;
}

}  // namespace

int main()
{
    std::printf("test_elastic_eigensystem: analytic eigen-system and PK1 vs finite differences\n");

    struct Mat {
        const char* name;
        ModelParams<double> p;
    };
    const double mu1 = 1.0, la1 = 1.7;
    const double mu2 = 3.85e5, la2 = 5.77e5;  // E = 1e6, nu = 0.3
    std::vector<Mat> materials;
    for (int scaled = 0; scaled < 2; ++scaled) {
        const double mu = scaled ? mu2 : mu1, la = scaled ? la2 : la1;
        const char* sfx = scaled ? " (E=1e6)" : "";
        materials.push_back({scaled ? "SNH (E=1e6)" : "SNH", {cs::fem::kSNH, mu, la, la, 1.0 + mu / la}});
        materials.push_back({scaled ? "NH (E=1e6)" : "NH", {cs::fem::kNH, mu, la, la, 0.0}});
        materials.push_back({scaled ? "COR (E=1e6)" : "COR", {cs::fem::kCOR, mu, la, la, 0.0}});
        (void)sfx;
    }

    const std::vector<Case> cases = make_cases();
    int n_checked = 0;
    for (const Mat& m : materials) {
        for (std::size_t ci = 0; ci < cases.size(); ++ci) {
            const Case& c = cases[ci];
            if (m.p.model == cs::fem::kNH && !c.nh_ok) continue;
            Tol tol;
            run_case(std::string(m.name) + " / " + c.name + " #" + std::to_string(ci), m.p, c.F, tol);
            ++n_checked;
        }
    }
    std::printf("  %d (model, F) cases checked\n", n_checked);

    // Rest-state sanity: every twist eigenvalue vanishes for a rotation-invariant model.
    for (const Mat& m : materials) {
        const double S[3] = {1.0, 1.0, 1.0};
        double eig[9], q[9];
        cs::fem::eigen_system(m.p, S, eig, q);
        for (int k = 3; k < 6; ++k) {
            const double ref = std::max(1.0, std::fabs(m.p.mu));
            check(std::fabs(eig[k]) <= 1e-12 * ref, std::string(m.name) + " rest twist eigenvalue = 0",
                  std::fabs(eig[k]) / ref, 1e-12);
        }
    }

    // The PSD projection must clamp exactly and leave everything else untouched.
    {
        double e[9] = {-1.0, 0.0, 2.0, -1e-30, 5.0, -7.0, 3.0, -0.0, 1.0};
        double ref[9];
        for (int i = 0; i < 9; ++i) ref[i] = e[i] > 0.0 ? e[i] : 0.0;
        cs::fem::project_eig(e);
        for (int i = 0; i < 9; ++i)
            check(e[i] == ref[i], "project_eig clamps to max(., 0)", std::fabs(e[i] - ref[i]), 0.0);
    }

    if (g_failures != 0) {
        std::printf("test_elastic_eigensystem: %d FAILURES\n", g_failures);
        return 1;
    }
    std::printf("test_elastic_eigensystem: OK\n");
    return 0;
}
