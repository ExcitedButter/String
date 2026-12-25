// test_block_assembly: fem_assemble_bsr (math spec Appendix B, implementation spec 6.4),
// fem_diagonal_blocks, fem_max_diagonal and fem_inversion_toi (MS 10.4).
//
// Oracles:
//   * every BSR block against the dense projected element Hessian assembled on the host,
//     H_e^+ = V_e sum_k max(lambda_k, 0) g_k g_k^T with (g_k)_a = Q_k a_a and the analytic
//     eigenpairs of MS 3.3 - i.e. the closed form of Appendix B is checked against the
//     definition it is derived from;
//   * bitwise symmetry of the assembled matrix (slot vs slot_mirror);
//   * fem_diagonal_blocks against the assembled diagonal slots, fem_max_diagonal against
//     max_v,c (mass_v + diag);
//   * fem_inversion_toi against the analytically known theta of a tet driven to det D_s = 0,
//     for both orientations of D_m, and on a safe motion (must return 1).
// Ends with the fem_assemble_bsr timing on a ~50k-tet synthetic pattern.
#include "fem_test_scene.cuh"

#include <core/cuda_check.h>
#include <core/timer.h>
#include <core/device_buffer.cuh>
#include <core/svd3.cuh>
#include <core/typedef.cuh>
#include <fem/elastic_models.cuh>
#include <fem/fem.cuh>
#include <linsys/bsr.cuh>

#include <Eigen/Dense>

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

// The nine eigenmatrices of MS 3.3 for one element, in the cache's order
// {a_0, a_1, a_2, tau_01, tau_02, tau_12, phi_01, phi_02, phi_12}.
void element_eigenpairs(const cstest::HostMesh& m, int e, const std::vector<Eigen::Vector3d>& p,
                        double eig[9], Eigen::Matrix3d Q[9])
{
    const Eigen::Matrix3d Fm = m.F(e, p);
    double F[9];
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) F[3 * c + r] = Fm(r, c);
    double U[9], S[3], V[9], q[9];
    cs::svd3(F, U, S, V);
    cs::fem::eigen_system(host_params(m.materials[m.tet_material[e]]), S, eig, q);
    cs::fem::project_eig(eig);

    Eigen::Matrix3d Um, Vm, qm;
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) {
            Um(r, c) = U[3 * c + r];
            Vm(r, c) = V[3 * c + r];
            qm(r, c) = q[3 * c + r];
        }
    const double s = 1.0 / std::sqrt(2.0);
    for (int k = 0; k < 3; ++k) Q[k] = Um * qm.col(k).asDiagonal() * Vm.transpose();
    for (int pr = 0; pr < 3; ++pr) {
        const int i = cs::fem::pair_i(pr), j = cs::fem::pair_j(pr);
        Eigen::Matrix3d T = Eigen::Matrix3d::Zero(), L = Eigen::Matrix3d::Zero();
        T(i, j) = 1.0; T(j, i) = -1.0;
        L(i, j) = 1.0; L(j, i) = 1.0;
        Q[3 + pr] = s * (Um * T * Vm.transpose());
        Q[6 + pr] = s * (Um * L * Vm.transpose());
    }
}

// Dense (3 n_free)^2 reference of h2 * sum_e H_e^+.
std::vector<double> host_dense_hessian(const cstest::HostMesh& m, const std::vector<Eigen::Vector3d>& p,
                                       double h2)
{
    const int n = 3 * m.n_free;
    std::vector<double> A(std::size_t(n) * n, 0.0);
    for (int e = 0; e < m.n_tets(); ++e) {
        double eig[9];
        Eigen::Matrix3d Q[9];
        element_eigenpairs(m, e, p, eig, Q);
        Eigen::Vector3d g[9][4];
        for (int k = 0; k < 9; ++k)
            for (int a = 0; a < 4; ++a) g[k][a] = Q[k] * m.shape_gradient(e, a);
        const double Ve = m.volume(e);
        for (int a = 0; a < 4; ++a) {
            const int va = m.tets[e][a];
            if (va >= m.n_free) continue;
            for (int b = 0; b < 4; ++b) {
                const int vb = m.tets[e][b];
                if (vb >= m.n_free) continue;
                Eigen::Matrix3d blk = Eigen::Matrix3d::Zero();
                for (int k = 0; k < 9; ++k) blk += eig[k] * g[k][a] * g[k][b].transpose();
                blk *= h2 * Ve;
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) A[std::size_t(3 * va + r) * n + (3 * vb + c)] += blk(r, c);
            }
        }
    }
    return A;
}

// ------------------------------------------------------------------------------------------
// Inversion guard fixture: one tet, vertex 3 driven along -z. det D_s(theta) = +-(1 - 2 theta).
// ------------------------------------------------------------------------------------------
double run_inversion(int model, bool flip_orientation, double dz, bool all_bodies = false)
{
    cstest::HostMesh m;
    m.X = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    m.x = m.X;
    m.tets = {flip_orientation ? std::array<int, 4>{0, 2, 1, 3} : std::array<int, 4>{0, 1, 2, 3}};
    m.tet_material = {0};
    m.n_free = 4;
    m.mass = {1.0, 1.0, 1.0, 1.0};
    m.materials = {cs::MaterialParams{model, cs::real(1.0), cs::real(1.0), cs::real(1.0), cs::real(2.0)}};

    cs::SceneBuffers sb;
    cstest::upload_scene(m, sb);
    cs::DeviceArray<cs::real3> x, dx;
    cstest::upload_positions(m.x, x);
    std::vector<Eigen::Vector3d> d(4, Eigen::Vector3d::Zero());
    d[3] = Eigen::Vector3d(0.0, 0.0, dz);
    cstest::upload_positions(d, dx);
    cs::DeviceArray<cs::real> scratch;
    return double(cs::fem_inversion_toi(sb, x.data(), dx.data(), scratch, all_bodies));
}

}  // namespace

int main()
{
    std::printf("test_block_assembly: Appendix-B block assembly, diagonal blocks, inversion guard\n");

    cstest::HostMesh m = cstest::tiny_mesh();
    cs::SceneBuffers sb;
    cstest::upload_scene(m, sb);
    cs::DeviceArray<cs::real3> x;
    cstest::upload_positions(m.x, x);

    cstest::HostPattern hp = cstest::build_pattern(m);
    cs::BsrPattern pat;
    cstest::upload_pattern(hp, pat);
    std::printf("  pattern: %d rows, %d blocks, %d upper slots, %d contributions\n", hp.n_rows, hp.n_blocks,
                hp.n_upper, int(hp.contrib_tet.size()));
    check(hp.contrib_ptr.back() == int(hp.contrib_tet.size()), "contrib_ptr terminates the map", 0.0, 0.0);
    for (int s = 0; s < hp.n_blocks; ++s)
        check(hp.slot_mirror[s] >= 0 && hp.slot_mirror[hp.slot_mirror[s]] == s, "slot_mirror is an involution",
              0.0, 0.0);

    cs::BsrMatrix A;
    A.pattern = &pat;
    A.blocks.resize(std::size_t(9) * hp.n_blocks);
    A.blocks.zero();

    cs::ElementCache cache;
    cs::fem_element_cache(sb, x.data(), cache, true);

    const double h2 = 0.7;
    cs::fem_assemble_bsr(sb, cache, cs::real(h2), A);
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    std::vector<cs::real> blocks;
    A.blocks.download(blocks);

    // ---- every block against the dense host reference ------------------------------------
    const std::vector<double> dense = host_dense_hessian(m, m.x, h2);
    const int n = 3 * m.n_free;
    double scale = 0.0;
    for (double v : dense) scale = std::max(scale, std::fabs(v));
    double worst = 0.0;
    for (int v = 0; v < hp.n_rows; ++v)
        for (int s = hp.row_ptr[v]; s < hp.row_ptr[v + 1]; ++s) {
            const int c = hp.col_idx[s];
            for (int r = 0; r < 3; ++r)
                for (int cc = 0; cc < 3; ++cc) {
                    const double got = double(blocks[9 * s + 3 * r + cc]);
                    const double ref = dense[std::size_t(3 * v + r) * n + (3 * c + cc)];
                    worst = std::max(worst, std::fabs(got - ref));
                }
        }
    check(worst <= 1e-10 * scale, "BSR blocks vs dense projected element Hessians", worst / scale, 1e-10);
    std::printf("  block error %.3e (scale %.3e)\n", worst, scale);

    // ---- two-phase assembly against the direct kernel (IS §12.3 item 11) ---------------------
    // The scene fits one staging chunk, so the per-contribution blocks and their summation
    // order are those of the direct kernel; the result agrees to rounding (see below).
    {
        cs::BsrMatrix Ad;
        Ad.pattern = &pat;
        Ad.blocks.resize(std::size_t(9) * hp.n_blocks);
        Ad.blocks.zero();
        cs::fem_assemble_bsr_direct(sb, cache, cs::real(h2), Ad);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real> direct;
        Ad.blocks.download(direct);
        double diff = 0.0;
        for (std::size_t i = 0; i < direct.size(); ++i) diff = std::max(diff, std::fabs(double(direct[i]) - double(blocks[i])));
        check(cs::fem_assembly_chunk_tets(sb.n_tets) >= sb.n_tets, "test scene fits one assembly chunk", 0.0, 0.0);
        // Same arithmetic and summation order; the one-ulp differences are the compiler's
        // multiply-add contraction across the inlined element block, which the staged (stored,
        // hence rounded) block cannot share.
        check(diff <= 4.0 * 2.220446e-16 * scale, "two-phase assembly agrees with the direct kernel to rounding",
              diff / scale, 4.0 * 2.220446e-16);
        std::printf("  two-phase vs direct: max difference %.3e (scale %.3e)\n", diff, scale);
    }

    // Every dense entry outside the pattern must be zero (the pattern covers the operator).
    {
        std::vector<unsigned char> covered(std::size_t(m.n_free) * m.n_free, 0);
        for (int v = 0; v < hp.n_rows; ++v)
            for (int s = hp.row_ptr[v]; s < hp.row_ptr[v + 1]; ++s)
                covered[std::size_t(v) * m.n_free + hp.col_idx[s]] = 1;
        double outside = 0.0;
        for (int v = 0; v < m.n_free; ++v)
            for (int c = 0; c < m.n_free; ++c) {
                if (covered[std::size_t(v) * m.n_free + c]) continue;
                for (int r = 0; r < 3; ++r)
                    for (int cc = 0; cc < 3; ++cc)
                        outside = std::max(outside, std::fabs(dense[std::size_t(3 * v + r) * n + (3 * c + cc)]));
            }
        check(outside == 0.0, "pattern covers every non-zero block", outside, 0.0);
    }

    // ---- bitwise symmetry ------------------------------------------------------------------
    {
        int asym = 0;
        for (int s = 0; s < hp.n_blocks; ++s) {
            const int t = hp.slot_mirror[s];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    if (!(blocks[9 * s + 3 * r + c] == blocks[9 * t + 3 * c + r])) ++asym;
        }
        check(asym == 0, "assembled matrix is bitwise symmetric", double(asym), 0.0);
    }

    // ---- fem_assemble_bsr accumulates (it must not zero the matrix) -------------------------
    {
        cs::fem_assemble_bsr(sb, cache, cs::real(h2), A);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real> twice;
        A.blocks.download(twice);
        double err = 0.0;
        for (std::size_t i = 0; i < blocks.size(); ++i)
            err = std::max(err, std::fabs(double(twice[i]) - 2.0 * double(blocks[i])));
        check(err == 0.0, "fem_assemble_bsr accumulates (bitwise)", err, 0.0);
        A.blocks.zero();
        cs::fem_assemble_bsr(sb, cache, cs::real(h2), A);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
    }

    // ---- fem_diagonal_blocks vs the assembled diagonal --------------------------------------
    {
        cs::DeviceArray<cs::real> diag;
        diag.resize(std::size_t(9) * m.n_free);
        cs::fem_diagonal_blocks(sb, cache, cs::real(h2), diag.data());
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        std::vector<cs::real> d;
        diag.download(d);
        double err = 0.0;
        for (int v = 0; v < m.n_free; ++v) {
            const int s = hp.diag_slot[v];
            for (int i = 0; i < 9; ++i) err = std::max(err, std::fabs(double(d[9 * v + i]) - double(blocks[9 * s + i])));
        }
        check(err <= 1e-12 * scale, "fem_diagonal_blocks vs assembled diagonal", err / scale, 1e-12);

        // ---- fem_max_diagonal (MS 11.1) ----
        double ref = -1e300;
        for (int v = 0; v < m.n_free; ++v)
            for (int c = 0; c < 3; ++c) ref = std::max(ref, m.mass[v] + double(d[9 * v + 4 * c]));
        cs::DeviceArray<cs::real> scratch;
        const double got = double(cs::fem_max_diagonal(sb, cache, cs::real(h2), scratch));
        check(std::fabs(got - ref) <= 1e-12 * std::fabs(ref), "fem_max_diagonal vs host max",
              std::fabs(got - ref) / std::fabs(ref), 1e-12);
        std::printf("  max diagonal entry = %.15g\n", got);
    }

    // ---- inversion guard --------------------------------------------------------------------
    {
        // det D_s(theta) = 1 - 2 theta -> theta = 0.5, the guard returns 0.9 theta.
        for (int flip = 0; flip < 2; ++flip) {
            const double toi = run_inversion(cs::fem::kNH, flip != 0, -2.0);
            check(std::fabs(toi - 0.45) < 1e-9,
                  std::string("fem_inversion_toi, det Dm ") + (flip ? "< 0" : "> 0"), std::fabs(toi - 0.45), 1e-9);
        }
        // exactly reaching det D_s = 0 at theta = 1
        check(std::fabs(run_inversion(cs::fem::kNH, false, -1.0) - 0.9) < 1e-9, "fem_inversion_toi at theta = 1",
              std::fabs(run_inversion(cs::fem::kNH, false, -1.0) - 0.9), 1e-9);
        // safe motions and non-NH materials must return 1
        check(run_inversion(cs::fem::kNH, false, -0.5) == 1.0, "fem_inversion_toi, safe motion", 0.0, 0.0);
        check(run_inversion(cs::fem::kNH, false, +3.0) == 1.0, "fem_inversion_toi, expanding motion", 0.0, 0.0);
        check(run_inversion(cs::fem::kSNH, false, -2.0) == 1.0, "fem_inversion_toi ignores non-NH", 0.0, 0.0);
        // contact.inversion_free = "on": every body is guarded, whatever its energy
        check(std::fabs(run_inversion(cs::fem::kSNH, false, -1.0, true) - 0.9) < 1e-9,
              "fem_inversion_toi guards non-NH when forced", run_inversion(cs::fem::kSNH, false, -1.0, true), 0.9);
        check(run_inversion(cs::fem::kNH, false, 0.0) == 1.0, "fem_inversion_toi, no motion", 0.0, 0.0);
    }

    // ---- timing: ~50k tets ------------------------------------------------------------------
    {
        const int n_tets = 50000;
        cstest::HostMesh big = cstest::lattice_mesh(n_tets);
        cs::SceneBuffers bs;
        cstest::upload_scene(big, bs);
        cs::DeviceArray<cs::real3> bx;
        cstest::upload_positions(big.x, bx);
        cstest::HostPattern bhp = cstest::build_pattern(big);
        cs::BsrPattern bpat;
        cstest::upload_pattern(bhp, bpat);
        cs::BsrMatrix bA;
        bA.pattern = &bpat;
        bA.blocks.resize(std::size_t(9) * bhp.n_blocks);
        bA.blocks.zero();
        cs::ElementCache bc;
        cs::fem_element_cache(bs, bx.data(), bc, true);
        CS_CUDA_CHECK(cudaDeviceSynchronize());

        cudaEvent_t t0, t1;
        CS_CUDA_CHECK(cudaEventCreate(&t0));
        CS_CUDA_CHECK(cudaEventCreate(&t1));
        cs::fem_assemble_bsr(bs, bc, cs::real(h2), bA);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        const int reps = 20;        {
            // chunked path (IS §12.3 item 11): the lattice assembled in chunks of 4097 tets must
            // agree with the direct kernel to rounding and stay bitwise symmetric
            cs::BsrMatrix Ad, Ac;
            Ad.pattern = bA.pattern; Ac.pattern = bA.pattern;
            Ad.blocks.resize(bA.blocks.size()); Ac.blocks.resize(bA.blocks.size());
            Ad.blocks.zero(); Ac.blocks.zero();
            cs::fem_assemble_bsr_direct(bs, bc, cs::real(h2), Ad);
            cs::fem_assemble_bsr_chunked(bs, bc, cs::real(h2), Ac, 4097);
            CS_CUDA_CHECK(cudaDeviceSynchronize());
            std::vector<cs::real> d, c;
            Ad.blocks.download(d); Ac.blocks.download(c);
            double diff = 0.0, scale = 0.0;
            for (std::size_t i = 0; i < d.size(); ++i) { diff = std::max(diff, std::fabs(double(d[i]) - double(c[i]))); scale = std::max(scale, std::fabs(double(d[i]))); }
            check(diff <= 16.0 * 2.220446e-16 * scale, "chunked two-phase assembly (4097-tet chunks) agrees with the direct kernel to rounding", diff / scale, 16.0 * 2.220446e-16);
            const std::vector<int> mir = bA.pattern->slot_mirror.download();
            int asym = 0;
            for (int sl = 0; sl < bA.pattern->n_blocks; ++sl) {
                const int mm = mir[sl];
                for (int r = 0; r < 3; ++r) for (int cc = 0; cc < 3; ++cc) if (c[9 * sl + 3 * r + cc] != c[9 * mm + 3 * cc + r]) ++asym;
            }
            check(asym == 0, "chunked assembly is bitwise symmetric", double(asym), 0.0);
            std::printf("  chunked vs direct: max difference %.3e (scale %.3e), %d chunks\n", diff, scale, (bs.n_tets + 4096) / 4097);
        }
        {
            cs::ScopedTimer td("assemble_direct", true);
            for (int r = 0; r < reps; ++r) cs::fem_assemble_bsr_direct(bs, bc, cs::real(h2), bA);
            std::printf("  direct (M1) kernel: %.3f ms per assembly\n", td.stop() / reps);
        }

        CS_CUDA_CHECK(cudaEventRecord(t0));
        for (int r = 0; r < reps; ++r) cs::fem_assemble_bsr(bs, bc, cs::real(h2), bA);
        CS_CUDA_CHECK(cudaEventRecord(t1));
        CS_CUDA_CHECK(cudaEventSynchronize(t1));
        float ms = 0.0f;
        CS_CUDA_CHECK(cudaEventElapsedTime(&ms, t0, t1));
        std::printf("  timing: fem_assemble_bsr %d tets / %d rows / %d blocks / %d upper slots / %d contribs:"
                    " %.3f ms\n",
                    n_tets, bhp.n_rows, bhp.n_blocks, bhp.n_upper, int(bhp.contrib_tet.size()), ms / reps);

        std::vector<cs::real> bb;
        bA.blocks.download(bb);
        bool finite = true;
        for (std::size_t i = 0; i < bb.size(); ++i) finite = finite && std::isfinite(double(bb[i]));
        check(finite, "50k-tet assembly is finite", finite ? 0.0 : 1.0, 0.0);
        int asym = 0;
        for (int s = 0; s < bhp.n_blocks && asym == 0; ++s) {
            const int t = bhp.slot_mirror[s];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    if (!(bb[9 * s + 3 * r + c] == bb[9 * t + 3 * c + r])) ++asym;
        }
        check(asym == 0, "50k-tet assembly is bitwise symmetric", double(asym), 0.0);
        CS_CUDA_CHECK(cudaEventDestroy(t0));
        CS_CUDA_CHECK(cudaEventDestroy(t1));
    }

    if (g_failures != 0) {
        std::printf("test_block_assembly: %d FAILURES\n", g_failures);
        return 1;
    }
    std::printf("test_block_assembly: OK\n");
    return 0;
}
