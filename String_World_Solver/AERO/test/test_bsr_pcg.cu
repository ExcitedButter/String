// test_bsr_pcg: the BSR pattern, the assembly helpers, the gather SpMV, the block-Jacobi
// preconditioner and the PCG solve (src/linsys/*, spec §4.3, §6.4, §6.6, MS §7).
//
//   (a) pattern invariants on a synthetic scene with prescribed vertices, against an
//       independently built reference (sorted CSR, symmetric pattern, diagonal present,
//       mirror involution, upper slots and their (tet, a, b) contributions)
//   (b) SpMV against a dense multiply of bsr_to_dense
//   (c) PCG against Eigen's dense LDLT
//   (d) PCG with a matrix-free rank-one term on top of the BSR operator, again vs dense
//   (e) two identical solves are bitwise identical
//   (f) block-Jacobi vs identity preconditioner iteration counts
//   (g) SpMV and per-iteration timings on a ~300 k-row pattern
//   (p1)-(p3) the pipelined fused kernel (S7 S3)
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/timer.h>
#include <core/typedef.cuh>
#include <linsys/bsr.cuh>
#include <linsys/pcg.cuh>
#include <linsys/reduce.cuh>
#include <scene/scene.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <vector>

#define CHECK(cond)                                                                            \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            return false;                                                                      \
        }                                                                                      \
    } while (0)

namespace {

using cs::real;
using cs::real3;

// ------------------------------------------------------------------------------------------
// Scenes (only n_vertices, n_free and tets are read by BsrPattern::build)
// ------------------------------------------------------------------------------------------
cs::Scene make_random_scene(int n_vertices, int n_free, int n_tets, std::uint64_t seed)
{
    cs::Scene s;
    s.n_vertices = n_vertices;
    s.n_free = n_free;
    s.n_body_vertices = n_vertices;
    s.n_tets = n_tets;
    s.tets.resize(static_cast<std::size_t>(n_tets));
    std::mt19937_64 rng(seed);
    std::uniform_int_distribution<int> pick(0, n_vertices - 1);
    for (int t = 0; t < n_tets; ++t) {
        std::array<int, 4> v{};
        for (int a = 0; a < 4; ++a) {
            bool dup = true;
            while (dup) {
                v[a] = pick(rng);
                dup = false;
                for (int k = 0; k < a; ++k) dup = dup || (v[k] == v[a]);
            }
        }
        s.tets[static_cast<std::size_t>(t)] = v;
    }
    return s;
}

// Regular lattice, 5 tets per cell (Freudenthal): a tet-mesh-like sparsity (~15 blocks/row).
cs::Scene make_grid_scene(int side)
{
    cs::Scene s;
    const int n = side * side * side;
    s.n_vertices = n;
    s.n_free = n;
    s.n_body_vertices = n;
    const auto vid = [side](int i, int j, int k) { return (i * side + j) * side + k; };
    const int cells = (side - 1) * (side - 1) * (side - 1);
    s.tets.reserve(static_cast<std::size_t>(cells) * 5);
    for (int i = 0; i + 1 < side; ++i)
        for (int j = 0; j + 1 < side; ++j)
            for (int k = 0; k + 1 < side; ++k) {
                const int c000 = vid(i, j, k), c100 = vid(i + 1, j, k), c010 = vid(i, j + 1, k);
                const int c001 = vid(i, j, k + 1), c110 = vid(i + 1, j + 1, k), c101 = vid(i + 1, j, k + 1);
                const int c011 = vid(i, j + 1, k + 1), c111 = vid(i + 1, j + 1, k + 1);
                s.tets.push_back({c000, c100, c010, c001});
                s.tets.push_back({c110, c100, c010, c111});
                s.tets.push_back({c101, c100, c001, c111});
                s.tets.push_back({c011, c010, c001, c111});
                s.tets.push_back({c100, c010, c001, c111});
            }
    s.n_tets = static_cast<int>(s.tets.size());
    return s;
}

// ------------------------------------------------------------------------------------------
// Pattern invariants, checked against an independently built reference
// ------------------------------------------------------------------------------------------
bool check_pattern(const cs::Scene& scene, const cs::BsrPattern& P)
{
    const int n = scene.n_free;
    CHECK(P.n_rows == n);
    CHECK(static_cast<int>(P.h_row_ptr.size()) == n + 1);
    CHECK(P.h_row_ptr[0] == 0);
    CHECK(P.h_row_ptr[n] == P.n_blocks);
    CHECK(static_cast<int>(P.h_col_idx.size()) == P.n_blocks);

    // Reference pattern: the diagonal of every free row plus every free ordered pair of a tet.
    std::set<std::pair<int, int>> expect;
    for (int r = 0; r < n; ++r) expect.insert({r, r});
    const auto free_v = [n](int g) { return g >= 0 && g < n; };
    for (const auto& g : scene.tets)
        for (int a = 0; a < 4; ++a) {
            if (!free_v(g[a])) continue;
            for (int b = 0; b < 4; ++b)
                if (free_v(g[b])) expect.insert({g[a], g[b]});
        }
    CHECK(static_cast<std::size_t>(P.n_blocks) == expect.size());

    // rows ascending, columns strictly ascending inside a row, and the same set as the reference
    for (int r = 0; r < n; ++r) {
        CHECK(P.h_row_ptr[r] <= P.h_row_ptr[r + 1]);
        CHECK(P.h_row_ptr[r + 1] - P.h_row_ptr[r] >= 1);  // at least the diagonal
        for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s) {
            const int c = P.h_col_idx[s];
            CHECK(c >= 0 && c < n);
            if (s > P.h_row_ptr[r]) CHECK(P.h_col_idx[s - 1] < c);
            CHECK(expect.count({r, c}) == 1);
        }
    }

    // row of a slot (for the mirror check)
    std::vector<int> row_of(static_cast<std::size_t>(P.n_blocks), -1);
    for (int r = 0; r < n; ++r)
        for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s) row_of[s] = r;

    const std::vector<int> diag = P.diag_slot.download();
    const std::vector<int> mirror = P.slot_mirror.download();
    const std::vector<int> upper = P.upper_slot.download();
    CHECK(static_cast<int>(diag.size()) == n);
    CHECK(static_cast<int>(mirror.size()) == P.n_blocks);
    CHECK(static_cast<int>(upper.size()) == P.n_upper);

    for (int r = 0; r < n; ++r) {
        CHECK(diag[r] >= P.h_row_ptr[r] && diag[r] < P.h_row_ptr[r + 1]);
        CHECK(P.h_col_idx[diag[r]] == r);
        CHECK(mirror[diag[r]] == diag[r]);
    }
    for (int s = 0; s < P.n_blocks; ++s) {
        const int m = mirror[s];
        CHECK(m >= 0 && m < P.n_blocks);
        CHECK(row_of[m] == P.h_col_idx[s]);
        CHECK(P.h_col_idx[m] == row_of[s]);
        CHECK(mirror[m] == s);  // involution
    }

    // upper slots: exactly the slots with col >= row, in ascending slot order
    std::vector<int> upper_ref;
    std::vector<int> slot_to_upper(static_cast<std::size_t>(P.n_blocks), -1);
    for (int s = 0; s < P.n_blocks; ++s)
        if (P.h_col_idx[s] >= row_of[s]) {
            slot_to_upper[s] = static_cast<int>(upper_ref.size());
            upper_ref.push_back(s);
        }
    CHECK(P.n_upper == static_cast<int>(upper_ref.size()));
    CHECK(upper == upper_ref);
    CHECK(2 * P.n_upper - n == P.n_blocks);  // symmetric pattern: |upper| = (|blocks| + n) / 2

    // contributions: (upper, tet, a*4+b) for every free pair with g[b] >= g[a], exactly once,
    // ordered by (tet, a, b) inside a slot's list
    const std::vector<int> cptr = P.contrib_ptr.download();
    const std::vector<int> ctet = P.contrib_tet.download();
    const std::vector<unsigned char> cab = P.contrib_ab.download();
    CHECK(static_cast<int>(cptr.size()) == P.n_upper + 1);
    CHECK(cptr.front() == 0);
    CHECK(static_cast<int>(ctet.size()) == cptr.back());
    CHECK(static_cast<int>(cab.size()) == cptr.back());

    std::vector<std::tuple<int, int, int>> expect_c, got_c;
    for (std::size_t t = 0; t < scene.tets.size(); ++t) {
        const auto& g = scene.tets[t];
        for (int a = 0; a < 4; ++a) {
            if (!free_v(g[a])) continue;
            for (int b = 0; b < 4; ++b) {
                if (!free_v(g[b]) || g[b] < g[a]) continue;
                int slot = -1;
                for (int s = P.h_row_ptr[g[a]]; s < P.h_row_ptr[g[a] + 1]; ++s)
                    if (P.h_col_idx[s] == g[b]) slot = s;
                CHECK(slot >= 0 && slot_to_upper[slot] >= 0);
                expect_c.emplace_back(slot_to_upper[slot], static_cast<int>(t), a * 4 + b);
            }
        }
    }
    std::sort(expect_c.begin(), expect_c.end());
    for (int u = 0; u < P.n_upper; ++u) {
        CHECK(cptr[u] <= cptr[u + 1]);
        for (int k = cptr[u]; k < cptr[u + 1]; ++k) {
            if (k > cptr[u])  // strictly increasing (tet, ab) inside the slot
                CHECK(std::make_pair(ctet[k - 1], static_cast<int>(cab[k - 1])) <
                      std::make_pair(ctet[k], static_cast<int>(cab[k])));
            got_c.emplace_back(u, ctet[k], static_cast<int>(cab[k]));
        }
    }
    CHECK(got_c.size() == expect_c.size());
    CHECK(got_c == expect_c);  // already sorted by (upper, tet, ab) by construction
    return true;
}

// ------------------------------------------------------------------------------------------
// A symmetric, strictly diagonally dominant (hence SPD) filling of the pattern: every upper
// slot gets a random block and its mirror the transpose, then each scalar row's diagonal is
// set above its off-diagonal absolute row sum.
// ------------------------------------------------------------------------------------------
std::vector<real> make_spd_blocks(const cs::BsrPattern& P, std::uint64_t seed, double margin = 0.10)
{
    const int n = P.n_rows;
    const std::vector<int> mirror = P.slot_mirror.download();
    const std::vector<int> diag = P.diag_slot.download();
    std::vector<real> blk(9 * static_cast<std::size_t>(P.n_blocks), real(0));
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);

    for (int r = 0; r < n; ++r)
        for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s) {
            const int c = P.h_col_idx[s];
            if (c < r) continue;  // written through its mirror
            if (c == r) {         // symmetric, diagonal entries filled in below
                const double x01 = u(rng), x02 = u(rng), x12 = u(rng);
                blk[9 * s + 1] = blk[9 * s + 3] = static_cast<real>(x01);
                blk[9 * s + 2] = blk[9 * s + 6] = static_cast<real>(x02);
                blk[9 * s + 5] = blk[9 * s + 7] = static_cast<real>(x12);
            } else {
                const int m = mirror[s];
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j) {
                        const real v = static_cast<real>(u(rng));
                        blk[9 * s + 3 * i + j] = v;
                        blk[9 * m + 3 * j + i] = v;  // transpose into the mirror
                    }
            }
        }

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    for (int r = 0; r < n; ++r)
        for (int i = 0; i < 3; ++i) {
            double abs_sum = 0.0;
            for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s)
                for (int j = 0; j < 3; ++j) abs_sum += std::fabs(static_cast<double>(blk[9 * s + 3 * i + j]));
            blk[9 * diag[r] + 3 * i + i] = static_cast<real>(abs_sum * (1.0 + margin * (0.5 + u01(rng))) + 1e-3);
        }
    return blk;
}

std::vector<real3> random_vectors(int n, std::uint64_t seed)
{
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<real3> v(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i)
        v[i] = cs::make_real3(static_cast<real>(u(rng)), static_cast<real>(u(rng)), static_cast<real>(u(rng)));
    return v;
}

double rel_error(const std::vector<real3>& a, const Eigen::VectorXd& ref)
{
    double num = 0.0, den = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const double dx[3] = {static_cast<double>(a[i].x) - ref[3 * i + 0],
                              static_cast<double>(a[i].y) - ref[3 * i + 1],
                              static_cast<double>(a[i].z) - ref[3 * i + 2]};
        for (int c = 0; c < 3; ++c) num += dx[c] * dx[c];
        for (int c = 0; c < 3; ++c) den += ref[3 * i + c] * ref[3 * i + c];
    }
    return std::sqrt(num) / (std::sqrt(den) + 1e-300);
}

double rel_diff(const std::vector<real3>& a, const std::vector<real3>& b)   // |a - b| / |b| over all components
{
    double num = 0.0, den = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const double d[3] = {static_cast<double>(a[i].x) - static_cast<double>(b[i].x), static_cast<double>(a[i].y) - static_cast<double>(b[i].y),
                             static_cast<double>(a[i].z) - static_cast<double>(b[i].z)};
        const double e[3] = {static_cast<double>(b[i].x), static_cast<double>(b[i].y), static_cast<double>(b[i].z)};
        for (int c = 0; c < 3; ++c) num += d[c] * d[c], den += e[c] * e[c];
    }
    return std::sqrt(num) / (std::sqrt(den) + 1e-300);
}

// ------------------------------------------------------------------------------------------
// Matrix-free rank-one term on top of the BSR operator: y = A x + u (u . x).
// ------------------------------------------------------------------------------------------
__global__ void k_axpy(int n, double s, const real3* __restrict__ u, real3* __restrict__ y)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const real3 ui = u[i], yi = y[i];
    y[i] = cs::make_real3(static_cast<real>(static_cast<double>(yi.x) + s * static_cast<double>(ui.x)),
                          static_cast<real>(static_cast<double>(yi.y) + s * static_cast<double>(ui.y)),
                          static_cast<real>(static_cast<double>(yi.z) + s * static_cast<double>(ui.z)));
}

struct RankOneOperator final : cs::LinearOperator {
    const cs::BsrMatrix* A = nullptr;
    const real3* u = nullptr;
    mutable cs::DeviceArray<double> scratch;

    // Uses a host-side reduction, so it is a plain-path operator only (PcgOptions::use_graph =
    // false); the stream and the early-exit flag are ignored.
    void apply(const real3* x, real3* y, cudaStream_t, const int*) const override
    {
        const int n = rows();
        cs::bsr_spmv(*A, x, y);
        const double s = cs::reduce_dot(u, x, n, scratch);
        k_axpy<<<static_cast<unsigned>((n + 255) / 256), 256>>>(n, s, u, y);
        CS_CUDA_KERNEL_CHECK();
    }
    int rows() const override { return A->n_rows(); }
};

std::vector<real> identity_blocks(int n)
{
    std::vector<real> d(9 * static_cast<std::size_t>(n), real(0));
    for (int i = 0; i < n; ++i) {
        d[9 * i + 0] = real(1);
        d[9 * i + 4] = real(1);
        d[9 * i + 8] = real(1);
    }
    return d;
}

// ------------------------------------------------------------------------------------------
// (a) pattern
// ------------------------------------------------------------------------------------------
bool test_pattern()
{
    const cs::Scene scene = make_random_scene(2000, 1800, 6000, 0xC0FFEEu);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    std::printf("      pattern: %d rows, %d blocks (%.1f per row), %d upper slots, %d contributions\n", P.n_rows,
                P.n_blocks, static_cast<double>(P.n_blocks) / P.n_rows, P.n_upper,
                P.contrib_ptr.download().back());
    CHECK(check_pattern(scene, P));

    // A scene whose tets are all prescribed: rows exist but only the diagonal is stored.
    cs::Scene only_prescribed = make_random_scene(200, 50, 100, 7u);
    for (auto& t : only_prescribed.tets)
        for (int a = 0; a < 4; ++a) t[a] = 50 + (t[a] % 150);
    const cs::BsrPattern Q = cs::BsrPattern::build(only_prescribed);
    CHECK(Q.n_rows == 50 && Q.n_blocks == 50 && Q.n_upper == 50);
    CHECK(Q.contrib_ptr.download().back() == 0);
    CHECK(check_pattern(only_prescribed, Q));

    // A scene without free vertices at all: an empty pattern, and the operations are no-ops.
    cs::Scene no_free = make_random_scene(100, 0, 50, 11u);
    const cs::BsrPattern E = cs::BsrPattern::build(no_free);
    CHECK(E.n_rows == 0 && E.n_blocks == 0 && E.n_upper == 0);
    CHECK(check_pattern(no_free, E));
    cs::BsrMatrix Z;
    Z.init(E);
    Z.zero();
    cs::bsr_spmv(Z, nullptr, nullptr);
    cs::bsr_build_block_jacobi(Z, nullptr);
    cs::DeviceArray<real> empty_scratch;
    CHECK(cs::bsr_max_diagonal_entry(Z, empty_scratch) == 0.0);
    return true;
}

// ------------------------------------------------------------------------------------------
// (b) SpMV, assembly helpers and the block-Jacobi inverse
// ------------------------------------------------------------------------------------------
bool test_spmv_and_jacobi()
{
    const cs::Scene scene = make_random_scene(2000, 1800, 6000, 0xC0FFEEu);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    const int n = P.n_rows;
    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(make_spd_blocks(P, 0x1234u));

    // bsr_add_scaled_identity and bsr_add_diagonal_blocks land on the diagonal blocks.
    std::vector<real> lumped(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) lumped[i] = real(0.5) + real(i % 7);
    std::vector<real> extra(9 * static_cast<std::size_t>(n));
    for (int i = 0; i < 9 * n; ++i) extra[i] = real(0.01) * real((i % 5) - 2);
    for (int i = 0; i < n; ++i) {  // keep it symmetric
        extra[9 * i + 3] = extra[9 * i + 1];
        extra[9 * i + 6] = extra[9 * i + 2];
        extra[9 * i + 7] = extra[9 * i + 5];
    }
    const std::vector<real> before = A.blocks.download();
    cs::DeviceArray<real> d_lumped(lumped), d_extra(extra);
    cs::bsr_add_scaled_identity(A, d_lumped.data());
    cs::bsr_add_diagonal_blocks(A, d_extra.data());
    {
        const std::vector<real> after = A.blocks.download();
        const std::vector<int> diag = P.diag_slot.download();
        std::vector<char> is_diag(static_cast<std::size_t>(P.n_blocks), 0);
        for (int r = 0; r < n; ++r) is_diag[diag[r]] = 1;
        for (int s = 0; s < P.n_blocks; ++s)
            if (!is_diag[s])
                for (int k = 0; k < 9; ++k) CHECK(after[9 * s + k] == before[9 * s + k]);
        for (int r = 0; r < n; ++r) {
            const int s = diag[r];
            for (int k = 0; k < 9; ++k) {
                const double add = static_cast<double>(extra[9 * r + k]) +
                                   ((k == 0 || k == 4 || k == 8) ? static_cast<double>(lumped[r]) : 0.0);
                CHECK(std::fabs(static_cast<double>(after[9 * s + k]) -
                                (static_cast<double>(before[9 * s + k]) + add)) <= 1e-12 * (1.0 + std::fabs(add)));
            }
        }
    }

    // Dense reference; the matrix must be exactly symmetric (mirror writes).
    std::vector<double> dense;
    cs::bsr_to_dense(A, dense);
    const std::size_t N = 3 * static_cast<std::size_t>(n);
    CHECK(dense.size() == N * N);
    for (std::size_t i = 0; i < N; ++i)
        for (std::size_t j = i + 1; j < N; ++j) CHECK(dense[i * N + j] == dense[j * N + i]);

    const std::vector<real3> x = random_vectors(n, 0x5150u);
    cs::DeviceArray<real3> d_x(x), d_y(static_cast<std::size_t>(n));
    cs::bsr_spmv(A, d_x.data(), d_y.data());
    const std::vector<real3> y = d_y.download();

    double num = 0.0, den = 0.0;
    for (std::size_t i = 0; i < N; ++i) {
        double acc = 0.0;
        for (std::size_t j = 0; j < N; ++j) {
            const real3& xv = x[j / 3];
            const double xc = (j % 3 == 0) ? static_cast<double>(xv.x)
                                           : (j % 3 == 1 ? static_cast<double>(xv.y) : static_cast<double>(xv.z));
            acc += dense[i * N + j] * xc;
        }
        const real3& yv = y[i / 3];
        const double yc = (i % 3 == 0) ? static_cast<double>(yv.x)
                                       : (i % 3 == 1 ? static_cast<double>(yv.y) : static_cast<double>(yv.z));
        num += (yc - acc) * (yc - acc);
        den += acc * acc;
    }
    const double spmv_err = std::sqrt(num / den);
    std::printf("      spmv relative error vs dense: %.3e\n", spmv_err);
    CHECK(spmv_err <= 1e-12);

    // Two SpMVs of the same input are bitwise identical.
    cs::DeviceArray<real3> d_y2(static_cast<std::size_t>(n));
    cs::bsr_spmv(A, d_x.data(), d_y2.data());
    const std::vector<real3> y2 = d_y2.download();
    CHECK(std::memcmp(y.data(), y2.data(), y.size() * sizeof(real3)) == 0);

    // Block-Jacobi: diag_inv * diag = I, and diag_inv is exactly symmetric.
    cs::bsr_build_block_jacobi(A, nullptr);
    {
        const std::vector<real> dinv = A.diag_inv.download();
        const std::vector<real> blocks = A.blocks.download();
        const std::vector<int> diag = P.diag_slot.download();
        double worst = 0.0;
        for (int r = 0; r < n; ++r) {
            const real* Bi = dinv.data() + 9 * r;
            const real* B = blocks.data() + 9 * diag[r];
            CHECK(Bi[1] == Bi[3] && Bi[2] == Bi[6] && Bi[5] == Bi[7]);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) {
                    double acc = 0.0;
                    for (int k = 0; k < 3; ++k) acc += static_cast<double>(Bi[3 * i + k]) * static_cast<double>(B[3 * k + j]);
                    worst = std::fmax(worst, std::fabs(acc - (i == j ? 1.0 : 0.0)));
                }
        }
        std::printf("      block-Jacobi |D^-1 D - I|_max: %.3e\n", worst);
        CHECK(worst <= 1e-10);
    }

    // A singular diagonal block falls back to the identity.
    {
        cs::BsrMatrix S;
        S.init(P);
        S.blocks.upload(make_spd_blocks(P, 0x99u));
        S.zero();  // zero() clears every block, not only the diagonal
        const std::vector<real> cleared = S.blocks.download();
        for (const real v : cleared) CHECK(v == real(0));
        cs::bsr_build_block_jacobi(S, nullptr);
        const std::vector<real> dinv = S.diag_inv.download();
        for (int r = 0; r < n; ++r) {
            const real* B = dinv.data() + 9 * r;
            CHECK(B[0] == real(1) && B[4] == real(1) && B[8] == real(1));
            CHECK(B[1] == real(0) && B[2] == real(0) && B[3] == real(0));
        }
    }

    // The extra diagonal argument of the preconditioner: (diag + extra)^-1.
    {
        cs::bsr_build_block_jacobi(A, d_extra.data());
        const std::vector<real> dinv = A.diag_inv.download();
        const std::vector<real> blocks = A.blocks.download();
        const std::vector<int> diag = P.diag_slot.download();
        double worst = 0.0;
        for (int r = 0; r < n; ++r) {
            double B[9];
            for (int k = 0; k < 9; ++k)
                B[k] = static_cast<double>(blocks[9 * diag[r] + k]) + static_cast<double>(extra[9 * r + k]);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) {
                    double acc = 0.0;
                    for (int k = 0; k < 3; ++k) acc += static_cast<double>(dinv[9 * r + 3 * i + k]) * B[3 * k + j];
                    worst = std::fmax(worst, std::fabs(acc - (i == j ? 1.0 : 0.0)));
                }
        }
        CHECK(worst <= 1e-10);
    }

    // bsr_max_diagonal_entry
    {
        const std::vector<real> blocks = A.blocks.download();
        const std::vector<int> diag = P.diag_slot.download();
        double m = -1e300;
        for (int r = 0; r < n; ++r)
            for (int k : {0, 4, 8}) m = std::fmax(m, static_cast<double>(blocks[9 * diag[r] + k]));
        cs::DeviceArray<real> scratch;
        CHECK(cs::bsr_max_diagonal_entry(A, scratch) == m);
    }
    return true;
}

// ------------------------------------------------------------------------------------------
// (c), (d), (f) PCG against Eigen's dense LDLT, with and without the rank-one term
// ------------------------------------------------------------------------------------------
bool test_pcg_vs_dense()
{
    const cs::Scene scene = make_random_scene(560, 500, 1500, 0xBEEFu);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    const int n = P.n_rows;
    const int N = 3 * n;
    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(make_spd_blocks(P, 0x777u));
    cs::bsr_build_block_jacobi(A, nullptr);

    std::vector<double> dense;
    cs::bsr_to_dense(A, dense);
    Eigen::MatrixXd M(N, N);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) M(i, j) = dense[static_cast<std::size_t>(i) * N + j];

    const std::vector<real3> b = random_vectors(n, 0x99u);
    Eigen::VectorXd bv(N);
    for (int i = 0; i < n; ++i) {
        bv[3 * i + 0] = static_cast<double>(b[i].x);
        bv[3 * i + 1] = static_cast<double>(b[i].y);
        bv[3 * i + 2] = static_cast<double>(b[i].z);
    }

    cs::DeviceArray<real3> d_b(b), d_x(static_cast<std::size_t>(n));
    cs::BsrOperator op(A);
    cs::Pcg pcg;
    cs::PcgOptions opt;
    opt.rel_tol = real(1e-8);
    // These cases check the solve against a dense factorization, so they ask for the tight
    // absolute-residual criterion rather than the solver's default preconditioned one.
    opt.criterion = cs::PcgCriterion::AbsoluteResidual;
    opt.max_iters = 2000;
    opt.check_interval = 8;

    const Eigen::VectorXd ref = M.ldlt().solve(bv);

    // (c) plain BSR operator
    {
        CHECK((M * ref - bv).norm() <= 1e-9 * bv.norm());
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_x.data(), opt);
        const std::vector<real3> x = d_x.download();
        const double err = rel_error(x, ref);
        std::printf("      pcg(bsr, block-Jacobi): %d iterations, ||r||/||b|| = %.3e, error vs LDLT = %.3e\n",
                    st.iterations, st.final_residual / st.initial_residual, err);
        CHECK(st.converged);
        CHECK(st.final_residual <= 1e-8 * st.initial_residual);
        CHECK(err <= 1e-6);
    }

    // (f) identity preconditioner: same answer, more iterations
    {
        cs::DeviceArray<real> ident(identity_blocks(n));
        cs::DeviceArray<real3> d_x2(static_cast<std::size_t>(n));
        const cs::PcgStats st = pcg.solve(op, ident.data(), d_b.data(), d_x2.data(), opt);
        const std::vector<real3> x = d_x2.download();
        std::printf("      pcg(bsr, identity):     %d iterations, ||r||/||b|| = %.3e, error vs LDLT = %.3e\n",
                    st.iterations, st.final_residual / st.initial_residual, rel_error(x, ref));
        CHECK(st.converged);
        CHECK(rel_error(x, ref) <= 1e-6);
    }

    // (d) matrix-free rank-one term u u^T on top of the BSR operator
    {
        const std::vector<real3> u = random_vectors(n, 0xABCu);
        cs::DeviceArray<real3> d_u(u);
        Eigen::VectorXd uv(N);
        for (int i = 0; i < n; ++i) {
            uv[3 * i + 0] = static_cast<double>(u[i].x);
            uv[3 * i + 1] = static_cast<double>(u[i].y);
            uv[3 * i + 2] = static_cast<double>(u[i].z);
        }
        const Eigen::MatrixXd M1 = M + uv * uv.transpose();
        const Eigen::VectorXd ref = M1.ldlt().solve(bv);
        CHECK((M1 * ref - bv).norm() <= 1e-9 * bv.norm());

        // preconditioner: the BSR diagonal augmented with the rank-one diagonal blocks
        std::vector<real> extra(9 * static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const double c[3] = {static_cast<double>(u[i].x), static_cast<double>(u[i].y),
                                 static_cast<double>(u[i].z)};
            for (int a = 0; a < 3; ++a)
                for (int bb2 = 0; bb2 < 3; ++bb2) extra[9 * i + 3 * a + bb2] = static_cast<real>(c[a] * c[bb2]);
        }
        cs::DeviceArray<real> d_extra(extra);
        cs::bsr_build_block_jacobi(A, d_extra.data());

        RankOneOperator rop;
        rop.A = &A;
        rop.u = d_u.data();
        cs::DeviceArray<real3> d_x3(static_cast<std::size_t>(n));
        cs::PcgOptions ropt = opt;
        ropt.use_graph = false;   // the rank-one operator reduces on the host
        const cs::PcgStats st = pcg.solve(rop, A.diag_inv.data(), d_b.data(), d_x3.data(), ropt);
        const std::vector<real3> x = d_x3.download();
        const double err = rel_error(x, ref);
        std::printf("      pcg(bsr + u u^T):       %d iterations, ||r||/||b|| = %.3e, error vs LDLT = %.3e\n",
                    st.iterations, st.final_residual / st.initial_residual, err);
        CHECK(st.converged);
        CHECK(err <= 1e-6);
    }

    // b = 0 is solved exactly, without iterating
    {
        cs::DeviceArray<real3> d_zero(static_cast<std::size_t>(n)), d_x4(static_cast<std::size_t>(n));
        d_zero.zero();
        cs::bsr_build_block_jacobi(A, nullptr);
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), d_zero.data(), d_x4.data(), opt);
        CHECK(st.converged && st.iterations == 0 && st.initial_residual == 0.0);
        const std::vector<real3> x = d_x4.download();
        for (const real3& v : x) CHECK(v.x == real(0) && v.y == real(0) && v.z == real(0));
    }
    return true;
}

// ------------------------------------------------------------------------------------------
// (d2) graph path (IS §6.6 as built): solves the dense reference, is bitwise reproducible, and
// reports a breakdown on an indefinite operator.
// ------------------------------------------------------------------------------------------
bool test_graph_path()
{
    const cs::Scene scene = make_random_scene(560, 500, 1500, 0xC0DEu);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    const int n = P.n_rows;
    const int N = 3 * n;
    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(make_spd_blocks(P, 0x555u));
    cs::bsr_build_block_jacobi(A, nullptr);
    std::vector<double> dense;
    cs::bsr_to_dense(A, dense);
    Eigen::MatrixXd M(N, N);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) M(i, j) = dense[static_cast<std::size_t>(i) * N + j];
    const std::vector<real3> b = random_vectors(n, 0x31u);
    Eigen::VectorXd bv(N);
    for (int i = 0; i < n; ++i) {
        bv[3 * i + 0] = static_cast<double>(b[i].x);
        bv[3 * i + 1] = static_cast<double>(b[i].y);
        bv[3 * i + 2] = static_cast<double>(b[i].z);
    }
    const Eigen::VectorXd ref = M.ldlt().solve(bv);
    cs::DeviceArray<real3> d_b(b), x_plain(static_cast<std::size_t>(n)), x_g1(static_cast<std::size_t>(n)),
        x_g2(static_cast<std::size_t>(n));
    cs::BsrOperator op(A);
    cs::Pcg pcg;
    cs::PcgOptions opt;
    opt.rel_tol = real(1e-8);
    opt.criterion = cs::PcgCriterion::AbsoluteResidual;
    opt.max_iters = 2000;
    opt.check_interval = 8;
    opt.estimate_spectrum = true;

    opt.use_fused = false;
    opt.use_graph = false;
    const cs::PcgStats sp = pcg.solve(op, A.diag_inv.data(), d_b.data(), x_plain.data(), opt);
    opt.use_graph = true;
    const cs::PcgStats sg = pcg.solve(op, A.diag_inv.data(), d_b.data(), x_g1.data(), opt);
    const cs::PcgStats sg2 = pcg.solve(op, A.diag_inv.data(), d_b.data(), x_g2.data(), opt);
    // the fused cooperative solve (IS §12.3 item 14): same reference, reproducible, flagged
    {
        cs::DeviceArray<real3> x_f1(static_cast<std::size_t>(n)), x_f2(static_cast<std::size_t>(n));
        cs::PcgOptions fopt = opt;
        fopt.use_fused = true;
        const cs::PcgStats sf = pcg.solve(op, A.diag_inv.data(), d_b.data(), x_f1.data(), fopt);
        const cs::PcgStats sf2 = pcg.solve(op, A.diag_inv.data(), d_b.data(), x_f2.data(), fopt);
        const double ef = rel_error(x_f1.download(), ref);
        std::printf("      fused: %d iterations, error %.3e, fused flag %d, kappa >= %.3g\n", sf.iterations, ef, int(sf.fused), sf.kappa);
        CHECK(sf.fused && sf.converged && !sf.breakdown && ef <= 1e-6);
        CHECK(sf.iterations <= sp.iterations && sf.kappa > 1.0);
        const std::vector<real3> a = x_f1.download(), c = x_f2.download();
        bool same = sf.iterations == sf2.iterations;
        for (int i = 0; i < n && same; ++i) same = a[i].x == c[i].x && a[i].y == c[i].y && a[i].z == c[i].z;
        CHECK(same);
        // b = 0 and the negated matrix through the fused path
        cs::DeviceArray<real3> d_zero(static_cast<std::size_t>(n)), x_z(static_cast<std::size_t>(n));
        d_zero.zero();
        const cs::PcgStats sz = pcg.solve(op, A.diag_inv.data(), d_zero.data(), x_z.data(), fopt);
        CHECK(sz.converged && sz.iterations == 0);
    }
    const double ep = rel_error(x_plain.download(), ref), eg = rel_error(x_g1.download(), ref);
    std::printf("      plain: %d iterations, error %.3e | graph: %d iterations, error %.3e, kappa >= %.3g\n",
                sp.iterations, ep, sg.iterations, eg, sg.kappa);
    CHECK(sp.converged && sg.converged && sg2.converged);
    CHECK(ep <= 1e-6 && eg <= 1e-6);
    CHECK(!sg.breakdown);
    // the graph path tests the absolute criterion every iteration, the plain loop every
    // check_interval, so the graph never needs more iterations
    CHECK(sg.iterations <= sp.iterations);
    CHECK(sg.kappa > 1.0 && sg.lambda_min > 0.0);
    // bitwise reproducible: the graph path twice
    {
        const std::vector<real3> a = x_g1.download(), c = x_g2.download();
        bool same = sg.iterations == sg2.iterations;
        for (int i = 0; i < n && same; ++i) same = a[i].x == c[i].x && a[i].y == c[i].y && a[i].z == c[i].z;
        CHECK(same);
    }
    // an operator that is not SPD on the residual (the negated matrix) must end in a breakdown
    // flag, not a hang or a cap hit
    {
        std::vector<real> neg = make_spd_blocks(P, 0x555u);
        for (real& v : neg) v = -v;
        cs::BsrMatrix Aneg;
        Aneg.init(P);
        Aneg.blocks.upload(neg);
        cs::bsr_build_block_jacobi(Aneg, nullptr);
        cs::BsrOperator nop(Aneg);
        cs::DeviceArray<real3> x_n(static_cast<std::size_t>(n));
        const cs::PcgStats sn = pcg.solve(nop, Aneg.diag_inv.data(), d_b.data(), x_n.data(), opt);
        std::printf("      negated matrix: breakdown %d after %d iterations\n", int(sn.breakdown), sn.iterations);
        CHECK(sn.breakdown && !sn.converged);
        cs::PcgOptions fopt = opt;
        fopt.use_fused = true;
        const cs::PcgStats snf = pcg.solve(nop, Aneg.diag_inv.data(), d_b.data(), x_n.data(), fopt);
        std::printf("      negated matrix, fused: breakdown %d after %d iterations\n", int(snf.breakdown), snf.iterations);
        CHECK(snf.fused && snf.breakdown && !snf.converged);
    }
    return true;
}

// ------------------------------------------------------------------------------------------
// (e) determinism: two identical solves are bitwise identical, on the larger system
// ------------------------------------------------------------------------------------------
// Held rows (IS §5.x): PcgOptions::held marks rows whose residual and update are zeroed, so the
// solve is of the free-free block with the held displacements pinned at zero. All three paths
// must honour the mask (the graph path once captured a null mask and moved the held rows) and
// agree with a dense solve of the reduced system.
// ------------------------------------------------------------------------------------------
bool test_held_rows()
{
    const cs::Scene scene = make_random_scene(560, 500, 1500, 0xC0DEu);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    const int n = P.n_rows;
    const int N = 3 * n;
    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(make_spd_blocks(P, 0x555u));
    cs::bsr_build_block_jacobi(A, nullptr);
    std::vector<int> held(static_cast<std::size_t>(n), 0);
    int n_held = 0;
    for (int i = 0; i < n; i += 5) { held[static_cast<std::size_t>(i)] = 1; ++n_held; }
    std::vector<real3> b = random_vectors(n, 0x31u);
    for (int i = 0; i < n; ++i)
        if (held[static_cast<std::size_t>(i)]) b[static_cast<std::size_t>(i)] = cs::make_real3(real(0), real(0), real(0));
    // dense reference of the reduced system: held rows/columns replaced by the identity
    std::vector<double> dense;
    cs::bsr_to_dense(A, dense);
    Eigen::MatrixXd M(N, N);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) M(i, j) = dense[static_cast<std::size_t>(i) * N + j];
    for (int i = 0; i < n; ++i) {
        if (!held[static_cast<std::size_t>(i)]) continue;
        for (int k = 0; k < 3; ++k) {
            M.row(3 * i + k).setZero();
            M.col(3 * i + k).setZero();
            M(3 * i + k, 3 * i + k) = 1.0;
        }
    }
    Eigen::VectorXd bv(N);
    for (int i = 0; i < n; ++i) {
        bv[3 * i + 0] = static_cast<double>(b[static_cast<std::size_t>(i)].x);
        bv[3 * i + 1] = static_cast<double>(b[static_cast<std::size_t>(i)].y);
        bv[3 * i + 2] = static_cast<double>(b[static_cast<std::size_t>(i)].z);
    }
    const Eigen::VectorXd ref = M.ldlt().solve(bv);
    cs::DeviceArray<real3> d_b(b);
    cs::DeviceArray<int> d_held(held);
    cs::BsrOperator op(A);
    cs::Pcg pcg;
    cs::PcgOptions opt;
    opt.rel_tol = real(1e-10);
    opt.criterion = cs::PcgCriterion::AbsoluteResidual;
    opt.max_iters = 4000;
    opt.check_interval = 8;
    opt.held = d_held.data();
    const char* names[3] = {"plain", "graph", "fused"};
    std::vector<real3> sol[3];
    for (int path = 0; path < 3; ++path) {
        cs::DeviceArray<real3> x(static_cast<std::size_t>(n));
        cs::PcgOptions o = opt;
        o.use_graph = (path >= 1);
        o.use_fused = (path == 2);
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), d_b.data(), x.data(), o);
        sol[path] = x.download();
        int moved = 0;
        for (int i = 0; i < n; ++i)
            if (held[static_cast<std::size_t>(i)] &&
                (sol[path][static_cast<std::size_t>(i)].x != real(0) || sol[path][static_cast<std::size_t>(i)].y != real(0) ||
                 sol[path][static_cast<std::size_t>(i)].z != real(0)))
                ++moved;
        const double e = rel_error(sol[path], ref);
        std::printf("      %s: %d iterations, converged %d, fused %d, held rows moved %d of %d, error vs reduced dense %.3e\n",
                    names[path], st.iterations, int(st.converged), int(st.fused), moved, n_held, e);
        CHECK(st.converged && !st.breakdown);
        CHECK(moved == 0);
        CHECK(e <= 1e-6);
        if (path == 2) CHECK(st.fused);
    }
    return true;
}

// ------------------------------------------------------------------------------------------
bool test_determinism()
{
    const cs::Scene scene = make_random_scene(2000, 1800, 6000, 0xC0FFEEu);
    const cs::BsrPattern P = cs::BsrPattern::build(scene);
    const int n = P.n_rows;
    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(make_spd_blocks(P, 0x2468u));
    cs::bsr_build_block_jacobi(A, nullptr);

    // Manufactured solution: b = A x_exact with the (already verified) SpMV.
    const std::vector<real3> x_exact = random_vectors(n, 0x1357u);
    cs::DeviceArray<real3> d_xe(x_exact), d_b(static_cast<std::size_t>(n));
    cs::bsr_spmv(A, d_xe.data(), d_b.data());

    cs::BsrOperator op(A);
    cs::PcgOptions opt;
    opt.rel_tol = real(1e-8);
    // These cases check the solve against a dense factorization, so they ask for the tight
    // absolute-residual criterion rather than the solver's default preconditioned one.
    opt.criterion = cs::PcgCriterion::AbsoluteResidual;
    opt.max_iters = 2000;

    cs::Pcg pcg1, pcg2;
    cs::DeviceArray<real3> d_x1(static_cast<std::size_t>(n)), d_x2(static_cast<std::size_t>(n));
    const cs::PcgStats s1 = pcg1.solve(op, A.diag_inv.data(), d_b.data(), d_x1.data(), opt);
    const cs::PcgStats s2 = pcg2.solve(op, A.diag_inv.data(), d_b.data(), d_x2.data(), opt);
    const std::vector<real3> x1 = d_x1.download(), x2 = d_x2.download();
    CHECK(s1.iterations == s2.iterations);
    CHECK(s1.final_residual == s2.final_residual);
    CHECK(std::memcmp(x1.data(), x2.data(), x1.size() * sizeof(real3)) == 0);

    // The same solver object, run again, must also reproduce the result bitwise.
    cs::DeviceArray<real3> d_x3(static_cast<std::size_t>(n));
    const cs::PcgStats s3 = pcg1.solve(op, A.diag_inv.data(), d_b.data(), d_x3.data(), opt);
    const std::vector<real3> x3 = d_x3.download();
    CHECK(s3.iterations == s1.iterations);
    CHECK(std::memcmp(x1.data(), x3.data(), x1.size() * sizeof(real3)) == 0);

    double num = 0.0, den = 0.0;
    for (int i = 0; i < n; ++i) {
        const double d[3] = {static_cast<double>(x1[i].x) - static_cast<double>(x_exact[i].x),
                             static_cast<double>(x1[i].y) - static_cast<double>(x_exact[i].y),
                             static_cast<double>(x1[i].z) - static_cast<double>(x_exact[i].z)};
        const double e[3] = {static_cast<double>(x_exact[i].x), static_cast<double>(x_exact[i].y),
                             static_cast<double>(x_exact[i].z)};
        for (int c = 0; c < 3; ++c) {
            num += d[c] * d[c];
            den += e[c] * e[c];
        }
    }
    const double err = std::sqrt(num / den);
    std::printf("      pcg(1800 rows): %d iterations, error vs manufactured solution = %.3e\n", s1.iterations, err);
    CHECK(s1.converged);
    CHECK(err <= 1e-6);
    return true;
}

// ------------------------------------------------------------------------------------------
// (g) timings on a ~300 k-row lattice pattern (blocks filled on the device: -c I off the
//     diagonal, a dominant diagonal, so the matrix is SPD without a host-side copy)
// ------------------------------------------------------------------------------------------
__global__ void k_fill_pattern(int n_rows, const int* __restrict__ row_ptr, const int* __restrict__ col_idx,
                               real c, real* __restrict__ blocks)
{
    const int r = blockIdx.x * blockDim.x + threadIdx.x;
    if (r >= n_rows) return;
    for (int s = row_ptr[r]; s < row_ptr[r + 1]; ++s) {
        real* b = blocks + 9 * static_cast<std::size_t>(s);
        for (int k = 0; k < 9; ++k) b[k] = real(0);
        if (col_idx[s] != r) {
            b[0] = -c;
            b[4] = -c;
            b[8] = -c;
        }
    }
}

bool test_timing()
{
    const int side = 67;  // 300 763 vertices, 1 437 480 tets
    cs::Scene scene;
    double build_ms = 0.0;
    cs::BsrPattern P;
    {
        cs::ScopedTimer t("scene");
        scene = make_grid_scene(side);
        t.stop();
    }
    {
        cs::ScopedTimer t("pattern");
        P = cs::BsrPattern::build(scene);
        build_ms = t.stop();
    }
    const int n = P.n_rows;
    std::printf("      %d rows, %d tets, %d blocks (%.1f/row), pattern build %.0f ms\n", n, scene.n_tets, P.n_blocks,
                static_cast<double>(P.n_blocks) / n, build_ms);

    cs::BsrMatrix A;
    A.init(P);
    const real c = real(0.1);
    k_fill_pattern<<<static_cast<unsigned>((n + 255) / 256), 256>>>(n, P.row_ptr.data(), P.col_idx.data(), c,
                                                                   A.blocks.data());
    CS_CUDA_KERNEL_CHECK();
    std::vector<real> lumped(static_cast<std::size_t>(n));
    for (int r = 0; r < n; ++r)
        lumped[r] = real(0.1) * static_cast<real>(P.h_row_ptr[r + 1] - P.h_row_ptr[r] - 1) * real(1.05) + real(1);
    cs::DeviceArray<real> d_lumped(lumped);
    cs::bsr_add_scaled_identity(A, d_lumped.data());
    cs::bsr_build_block_jacobi(A, nullptr);

    cs::DeviceArray<real3> d_x(random_vectors(n, 0x31337u)), d_y(static_cast<std::size_t>(n));
    cs::bsr_spmv(A, d_x.data(), d_y.data());  // warm-up
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    const int reps = 20;
    double spmv_ms = 0.0;
    {
        cs::ScopedTimer t("spmv", true);
        for (int i = 0; i < reps; ++i) cs::bsr_spmv(A, d_x.data(), d_y.data());
        spmv_ms = t.stop() / reps;
    }
    const double bytes = static_cast<double>(P.n_blocks) * (9 * sizeof(real) + sizeof(int)) +
                         static_cast<double>(n) * 2 * sizeof(real3);
    std::printf("      spmv: %.3f ms (%.0f GB/s of matrix+vector traffic)\n", spmv_ms, bytes / spmv_ms * 1e-6);

    cs::DeviceArray<real3> d_b(random_vectors(n, 0x424242u)), d_sol(static_cast<std::size_t>(n));
    cs::BsrOperator op(A);
    cs::Pcg pcg;
    pcg.resize(n);
    cs::PcgOptions opt;
    opt.rel_tol = real(1e-14);  // run the iteration cap, not the tolerance
    opt.criterion = cs::PcgCriterion::AbsoluteResidual;
    opt.max_iters = 50;
    opt.check_interval = 8;
    // Two variants of the same 50 iterations: the plain launch loop and the captured graph (IS §6.6).
    cs::PcgStats st;
    const char* names[2] = {"plain loop", "graph"};
    for (int variant = 0; variant < 2; ++variant) {
        opt.use_graph = variant >= 1;
        st = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_sol.data(), opt);  // warm-up (captures the graph)
        double pcg_ms = 1e300;   // best of five, so that a scheduling hiccup does not decide the comparison
        for (int rep = 0; rep < 5; ++rep) {
            cs::ScopedTimer t("pcg", true);
            st = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_sol.data(), opt);
            pcg_ms = std::min(pcg_ms, t.stop());
        }
        std::printf("      pcg %-26s %d iterations in %.1f ms = %.3f ms/iteration (||r||/||b|| = %.2e)\n",
                    names[variant], st.iterations, pcg_ms, pcg_ms / std::max(st.iterations, 1),
                    st.final_residual / st.initial_residual);
        CHECK(st.iterations >= 8);
        CHECK(st.final_residual < st.initial_residual);
    }
    return true;
}

// ------------------------------------------------------------------------------------------
// (p1) the pipelined fused kernel (PcgOptions::pipelined) on two systems with a manufactured solution (the (c) and the determinism
//      cases' matrices): x within 1e-6 relative of it, as the classic kernel; (p2) run to run: the same solve twice gives x bit for bit
//      and the same iteration count, and solve_async with the same options gives the same x (the kernel choice sits in launch_fused,
//      which both paths call); (p3) the classic and the pipelined iteration counts differ by at most 2, and on a lattice solve of more
//      than 50 iterations the residual replacements run every 50 (replacements == (iterations - 1) / 50) and x stays within 1e-6
//      relative of the classic's.
// ------------------------------------------------------------------------------------------
bool test_pipelined()
{
    struct System { int nv, nf, nt; std::uint64_t scene_seed, block_seed; };
    const System systems[2] = {{560, 500, 1500, 0xBEEFu, 0x777u}, {2000, 1800, 6000, 0xC0FFEEu, 0x2468u}};
    for (const System& sys : systems) {
        const cs::Scene scene = make_random_scene(sys.nv, sys.nf, sys.nt, sys.scene_seed);
        const cs::BsrPattern P = cs::BsrPattern::build(scene);
        const int n = P.n_rows;
        cs::BsrMatrix A;
        A.init(P);
        A.blocks.upload(make_spd_blocks(P, sys.block_seed));
        cs::bsr_build_block_jacobi(A, nullptr);
        const std::vector<real3> x_exact = random_vectors(n, 0x1357u);
        cs::DeviceArray<real3> d_xe(x_exact), d_b(static_cast<std::size_t>(n));
        cs::bsr_spmv(A, d_xe.data(), d_b.data());   // b = A x_exact
        cs::BsrOperator op(A);
        cs::Pcg pcg;
        cs::PcgOptions opt;
        opt.rel_tol = real(1e-8);
        opt.criterion = cs::PcgCriterion::AbsoluteResidual;
        opt.max_iters = 2000;
        const std::size_t sz = static_cast<std::size_t>(n);
        cs::DeviceArray<real3> d_xc(sz), d_xp(sz), d_xp2(sz), d_xa(sz);
        opt.pipelined = false;
        const cs::PcgStats sc = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_xc.data(), opt);
        opt.pipelined = true;
        const cs::PcgStats sp = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_xp.data(), opt);
        const cs::PcgStats sp2 = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_xp2.data(), opt);
        CHECK(pcg.prepare_async(op, opt));
        pcg.solve_async(A.diag_inv.data(), d_b.data(), d_xa.data(), opt);
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg.stream()));
        const std::vector<real3> xc = d_xc.download(), xp = d_xp.download(), xp2 = d_xp2.download(), xa = d_xa.download();
        const double ec = rel_diff(xc, x_exact), ep = rel_diff(xp, x_exact);
        std::printf("      (p1) %d rows: classic %d iterations, pipelined %d (%d replacements); error vs exact %.3e, %.3e\n", n,
                    sc.iterations, sp.iterations, sp.replacements, ec, ep);
        CHECK(sc.fused && !sc.pipelined && sp.fused && sp.pipelined);
        CHECK(sc.converged && sp.converged && ec <= 1e-6 && ep <= 1e-6);                                                  // (p1)
        CHECK(sp2.iterations == sp.iterations && std::memcmp(xp.data(), xp2.data(), sz * sizeof(real3)) == 0);           // (p2)
        CHECK(std::memcmp(xp.data(), xa.data(), sz * sizeof(real3)) == 0);
        CHECK(std::abs(sp.iterations - sc.iterations) <= 2);                                                                // (p3)
    }
    {   // (p3) the long solve: (g)'s lattice at side 14 (2744 rows, 172 blocks of the fused grid), near-singular, rel_tol 1e-10
        const cs::Scene scene = make_grid_scene(14);
        const cs::BsrPattern P = cs::BsrPattern::build(scene);
        const int n = P.n_rows;
        cs::BsrMatrix A;
        A.init(P);
        const real c = real(0.1);
        k_fill_pattern<<<static_cast<unsigned>((n + 255) / 256), 256>>>(n, P.row_ptr.data(), P.col_idx.data(), c, A.blocks.data());
        CS_CUDA_KERNEL_CHECK();
        std::vector<real> lumped(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) lumped[r] = c * static_cast<real>(P.h_row_ptr[r + 1] - P.h_row_ptr[r] - 1) + real(1e-3);
        cs::DeviceArray<real> d_lumped(lumped);
        cs::bsr_add_scaled_identity(A, d_lumped.data());
        cs::bsr_build_block_jacobi(A, nullptr);
        cs::DeviceArray<real3> d_b(random_vectors(n, 0x424242u)), d_xc(static_cast<std::size_t>(n)), d_xp(static_cast<std::size_t>(n));
        cs::BsrOperator op(A);
        cs::Pcg pcg;
        cs::PcgOptions opt;
        opt.rel_tol = real(1e-10);
        opt.criterion = cs::PcgCriterion::AbsoluteResidual;
        opt.max_iters = 2000;
        opt.pipelined = false;
        const cs::PcgStats sc = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_xc.data(), opt);
        opt.pipelined = true;
        const cs::PcgStats sp = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_xp.data(), opt);
        const double d = rel_diff(d_xp.download(), d_xc.download());
        std::printf("      (p3) lattice %d rows: classic %d iterations, pipelined %d, %d replacements, |x_p - x_c| / |x_c| = %.3e\n", n,
                    sc.iterations, sp.iterations, sp.replacements, d);
        CHECK(sc.fused && sp.fused && sp.pipelined && sc.converged && sp.converged);
        CHECK(sp.iterations > 50 && sp.replacements == (sp.iterations - 1) / 50);
        CHECK(std::abs(sp.iterations - sc.iterations) <= 2 && d <= 1e-6);
    }
    return true;
}

}  // namespace

int main()
{
    try {
        struct {
            const char* name;
            bool (*fn)();
        } tests[] = {
            {"pattern invariants", test_pattern},
            {"spmv, assembly helpers, block-Jacobi", test_spmv_and_jacobi},
            {"pcg vs dense LDLT (bsr, identity precond, rank-one)", test_pcg_vs_dense},
            {"graph path, determinism, breakdown flag", test_graph_path},
            {"held rows on the plain, graph and fused paths", test_held_rows},
            {"determinism and manufactured solution", test_determinism},
            {"pipelined fused kernel (S7 S3): (p1)-(p3)", test_pipelined},
            {"timings (~300 k rows)", test_timing},
        };
        int failed = 0;
        for (const auto& t : tests) {
            const bool ok = t.fn();
            std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name);
            if (!ok) ++failed;
        }
        if (failed) {
            std::printf("test_bsr_pcg: %d test(s) FAILED\n", failed);
            return 1;
        }
        std::printf("test_bsr_pcg: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_bsr_pcg: exception: %s\n", e.what());
        return 2;
    }
}
