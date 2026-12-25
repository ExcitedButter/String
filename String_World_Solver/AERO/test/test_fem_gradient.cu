// test_fem_gradient: fem_elastic_energy and fem_add_gradient (src/fem/fem.cu, implementation
// spec 6.4) on a hand-built SceneBuffers.
//
// Fixture: 6 vertices, 3 tets, one prescribed vertex (index 5, outside [0, n_free)), one
// material per tet so SNH, NH and COR are all exercised, and one tet with det(Dm) < 0.
// Oracles:
//   * fem_elastic_energy vs a host evaluation of sum_e V_e Psi(F_e);
//   * fem_add_gradient vs central differences of h2 * fem_elastic_energy in every free DOF;
//   * the gradient must be untouched on the prescribed vertex and additive (it accumulates).
// Ends with the fem_element_cache timing on 1M synthetic tets.
#include "fem_test_scene.cuh"

#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <fem/elastic_models.cuh>
#include <fem/fem.cuh>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what, double err, double tol)
{
    if (!ok) {
        std::printf("  FAIL %-56s  err %.3e  tol %.1e\n", what.c_str(), err, tol);
        ++g_failures;
    }
}

cs::fem::ModelParams<double> host_params(const cs::MaterialParams& m)
{
    return {m.model, double(m.mu), double(m.lambda), double(m.lambda_hat), double(m.alpha_hat)};
}

double host_energy(const cstest::HostMesh& m, const std::vector<Eigen::Vector3d>& p)
{
    double sum = 0.0;
    for (int e = 0; e < m.n_tets(); ++e) {
        const Eigen::Matrix3d Fm = m.F(e, p);
        double F[9];
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) F[3 * c + r] = Fm(r, c);
        sum += m.volume(e) * cs::fem::psi_F(host_params(m.materials[m.tet_material[e]]), F);
    }
    return sum;
}

}  // namespace

int main()
{
    std::printf("test_fem_gradient: elastic energy and gradient vs host oracle / finite differences\n");

    cstest::HostMesh m = cstest::tiny_mesh();
    cs::SceneBuffers sb;
    cstest::upload_scene(m, sb);
    cs::DeviceArray<cs::real3> x;
    cstest::upload_positions(m.x, x);

    cs::DeviceArray<cs::real> scratch;
    cs::ElementCache cache;

    // ---- energy vs host ----------------------------------------------------------------
    {
        const double dev = double(cs::fem_elastic_energy(sb, x.data(), scratch));
        const double ref = host_energy(m, m.x);
        const double rel = std::fabs(dev - ref) / std::max(1e-30, std::fabs(ref));
        check(rel < 1e-12, "fem_elastic_energy vs host", rel, 1e-12);
        std::printf("  energy = %.15g (host %.15g)\n", dev, ref);
        check(ref > host_energy(m, m.X), "fixture is deformed (energy above the rest value)",
              ref - host_energy(m, m.X), 0.0);
    }

    // ---- per-tet energies of the cache -------------------------------------------------
    {
        cs::fem_element_cache(sb, x.data(), cache, true);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real> ce;
        cache.energy.download(ce);
        double sum = 0.0;
        for (int e = 0; e < m.n_tets(); ++e) {
            const Eigen::Matrix3d Fm = m.F(e, m.x);
            double F[9];
            for (int c = 0; c < 3; ++c)
                for (int r = 0; r < 3; ++r) F[3 * c + r] = Fm(r, c);
            const double ref = m.volume(e) * cs::fem::psi_F(host_params(m.materials[m.tet_material[e]]), F);
            const double rel = std::fabs(double(ce[e]) - ref) / std::max(1e-30, std::fabs(ref));
            check(rel < 1e-12, "ElementCache::energy[" + std::to_string(e) + "]", rel, 1e-12);
            sum += double(ce[e]);
        }
        (void)sum;
    }

    // ---- gradient vs central differences of h2 * energy ---------------------------------
    const double h2 = 0.7;  // an arbitrary h^2 so the scaling is checked too
    {
        cs::DeviceArray<cs::real3> G;
        G.resize(std::size_t(m.n_vertices()));
        G.zero();
        cs::fem_add_gradient(sb, cache, cs::real(h2), G.data());
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real3> g;
        G.download(g);

        const double eps = 1e-6;
        double gmax = 0.0;
        for (int v = 0; v < m.n_free; ++v)
            gmax = std::max(gmax, std::max(std::fabs(double(g[v].x)),
                                           std::max(std::fabs(double(g[v].y)), std::fabs(double(g[v].z)))));
        for (int v = 0; v < m.n_free; ++v) {
            const double gv[3] = {double(g[v].x), double(g[v].y), double(g[v].z)};
            for (int c = 0; c < 3; ++c) {
                std::vector<Eigen::Vector3d> pp = m.x, pm = m.x;
                pp[v][c] += eps;
                pm[v][c] -= eps;
                cstest::upload_positions(pp, x);
                const double ep = double(cs::fem_elastic_energy(sb, x.data(), scratch));
                cstest::upload_positions(pm, x);
                const double em = double(cs::fem_elastic_energy(sb, x.data(), scratch));
                const double fd = h2 * (ep - em) / (2.0 * eps);
                const double err = std::fabs(gv[c] - fd);
                check(err <= 1e-6 * gmax, "gradient vs FD, vertex " + std::to_string(v) + " comp " +
                                              std::to_string(c),
                      err / gmax, 1e-6);
            }
        }
        cstest::upload_positions(m.x, x);

        // prescribed vertices are not DOFs: their gradient slot is never written
        check(double(g[5].x) == 0.0 && double(g[5].y) == 0.0 && double(g[5].z) == 0.0,
              "prescribed vertex gradient untouched", std::fabs(double(g[5].x)), 0.0);

        // fem_add_gradient accumulates
        cs::fem_add_gradient(sb, cache, cs::real(h2), G.data());
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real3> g2;
        G.download(g2);
        double add_err = 0.0;
        for (int v = 0; v < m.n_free; ++v) {
            add_err = std::max(add_err, std::fabs(double(g2[v].x) - 2.0 * double(g[v].x)));
            add_err = std::max(add_err, std::fabs(double(g2[v].y) - 2.0 * double(g[v].y)));
            add_err = std::max(add_err, std::fabs(double(g2[v].z) - 2.0 * double(g[v].z)));
        }
        check(add_err == 0.0, "fem_add_gradient accumulates (bitwise)", add_err, 0.0);
    }

    // ---- the gradient must vanish at the rest state --------------------------------------
    {
        cs::DeviceArray<cs::real3> xr, G;
        cstest::upload_positions(m.X, xr);
        cs::ElementCache c0;
        cs::fem_element_cache(sb, xr.data(), c0, true);
        G.resize(std::size_t(m.n_vertices()));
        G.zero();
        cs::fem_add_gradient(sb, c0, cs::real(1), G.data());
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real3> g;
        G.download(g);
        double gm = 0.0;
        for (int v = 0; v < m.n_free; ++v)
            gm = std::max(gm, std::max(std::fabs(double(g[v].x)),
                                       std::max(std::fabs(double(g[v].y)), std::fabs(double(g[v].z)))));
        check(gm < 1e-13, "rest state is stress free (gradient = 0)", gm, 1e-13);
        // SNH is stress free but not energy free at rest (its offset is V_e mu^2 / (2 lambda_hat)),
        // so the rest energy is compared with the host evaluation, not with zero.
        const double er = double(cs::fem_elastic_energy(sb, xr.data(), scratch));
        const double err_ref = host_energy(m, m.X);
        check(std::fabs(er - err_ref) <= 1e-12 * std::max(1.0, std::fabs(err_ref)),
              "rest state energy vs host", std::fabs(er - err_ref), 1e-12);
    }

    // ---- timing: fem_element_cache on 1M synthetic tets ----------------------------------
    {
        const int n_tets = 1000000;
        cstest::HostMesh big = cstest::lattice_mesh(n_tets);
        cs::SceneBuffers bs;
        cstest::upload_scene(big, bs);
        cs::DeviceArray<cs::real3> bx;
        cstest::upload_positions(big.x, bx);
        cs::ElementCache bc;
        bc.resize(n_tets);

        cudaEvent_t t0, t1;
        CS_CUDA_CHECK(cudaEventCreate(&t0));
        CS_CUDA_CHECK(cudaEventCreate(&t1));
        for (int hess = 0; hess < 2; ++hess) {
            const bool need_hessian = hess != 0;
            cs::fem_element_cache(bs, bx.data(), bc, need_hessian);  // warm up
            CS_CUDA_CHECK(cudaDeviceSynchronize());
            const int reps = 10;
            CS_CUDA_CHECK(cudaEventRecord(t0));
            for (int r = 0; r < reps; ++r) cs::fem_element_cache(bs, bx.data(), bc, need_hessian);
            CS_CUDA_CHECK(cudaEventRecord(t1));
            CS_CUDA_CHECK(cudaEventSynchronize(t1));
            float ms = 0.0f;
            CS_CUDA_CHECK(cudaEventElapsedTime(&ms, t0, t1));
            std::printf("  timing: fem_element_cache(need_hessian=%d) %d tets: %.3f ms  (%.1f M tets/s)\n",
                        int(need_hessian), n_tets, ms / reps, double(n_tets) / (ms / reps) * 1e-3);
        }
        // the cache must be finite everywhere
        std::vector<cs::real> ev;
        bc.eig.download(ev);
        bool finite = true;
        for (std::size_t i = 0; i < ev.size(); ++i) finite = finite && std::isfinite(double(ev[i])) && ev[i] >= 0;
        check(finite, "1M-tet cache: projected eigenvalues finite and >= 0", finite ? 0.0 : 1.0, 0.0);
        CS_CUDA_CHECK(cudaEventDestroy(t0));
        CS_CUDA_CHECK(cudaEventDestroy(t1));
    }

    if (g_failures != 0) {
        std::printf("test_fem_gradient: %d FAILURES\n", g_failures);
        return 1;
    }
    std::printf("test_fem_gradient: OK\n");
    return 0;
}
