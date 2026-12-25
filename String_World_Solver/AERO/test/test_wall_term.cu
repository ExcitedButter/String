// S3 Task 3 (P4; S3 §3.1, §7 test 2; CM §6.1, §6.2): the per-triangle wall term WallTerm (src/fem/wall_term.cuh),
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// W = sum_t 1/2 s_t^T K_t s_t - h g_t^T s_t with s_{t,j} = n_t . (x_hat[i_j] - x^n[i_j]), in the double build.
// The patch: a 6 x 3 grid of vertices 2 cm apart, bent out of its plane, cut into 20 triangles (shuffled, each with its vertex
// order rotated); its first column is prescribed (ids 16-18, past n_free = 16) and one free vertex is in no triangle. Per
// triangle K_t = sum_k beta_k b_k b_k^T and g_t = sum_k beta_k nu_k b_k from 3 random walls (barycentric b_k, beta_k in
// [0.01, 0.1] kg, nu_k in [-1, 1] m/s), n_t from x^n, h = 1e-3 s; x_hat = x^n + up to 1 mm on every vertex, prescribed ones
// included (their displacement enters s_t). Where a product reads p, the prescribed rows of p hold 1e3: a product that read
// them (a missing id < n_free test) would be visibly wrong.
// (a) the central finite-difference gradient (1e-6 m) of energy_to against add_gradient: 1e-6 relative; no gradient on the
//     free vertex in no triangle; add_gradient accumulates (from a random G it adds, bit for bit, what it gives from zero);
// (b) spmv_add on the 3 n_free unit vectors against the dense host Hessian sum_t K_t (x) n_t n_t^T on the free vertices:
//     1e-10 relative, symmetric to 1e-10, eigenvalues >= -1e-12; the host energy whose Hessian that is equals energy_to to
//     1e-12 relative;
// (c) add_diagonal_blocks, accumulated onto a random array, against the dense Hessian's diagonal blocks: 1e-12 relative; the
//     free vertex in no triangle untouched;
// (d) PCG solves of (M + A_wall) x = b (BSR mass blocks plus the term, the block-Jacobi with the term's diagonal) on the plain,
//     graph and fused paths (the fused one through k_pcg_fused<true>): each within 1e-6 of a dense solve, fused against plain
//     within 1e-6 relative (the check of test_bsr_pcg.cu); the term's spmv_add is bitwise the accumulation of the view's
//     device functions run in a test kernel on the same input; with *skip != 0 it leaves y untouched;
// (e) enable(false): energy_to writes 0, add_gradient, spmv_add and add_diagonal_blocks leave their outputs untouched, the
//     view's n is 0; enable(true) gives the energy back bit for bit; a term without walls behaves as a disabled one; an id
//     outside [0, n_vertices) is refused with std::invalid_argument and leaves the term without walls: not by set_walls
//     (S7 S8: its check is deferred, its fill skips the triangle) but by the throw_if_bad() that follows it;
// (f) beyond the brief's list, the stepper's hooks end to end: a unit square of cloth (two triangles, no gravity, a membrane
//     of 1e-3 N/m, contact off, h = 0.01 s) with Stepper::enable_wall_term() and walls on both triangles: one solve() on each
//     CG path (fused, graph, plain) lands on the minimizer of 1/2 d^T M d + W(d) (a dense host solve) within 1e-6 relative
//     with no line-search halving, and incremental_potential() is that model's energy (plus the stepper's own h^2 elastic
//     energy) to 1e-12 relative; with the term present but disabled a solve gives the positions of a stepper without the
//     term, value for value, on each path;
// (g) S7 S8, P-R24 (Task 12's review M-1): the stepper's commit-time check: a bad id given through the stepper's term (disabled,
//     so that nothing reads it) makes commit() throw set_walls' message from the step-end readback, the step closed; the next
//     step() commits.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/log.h>
#include <core/typedef.cuh>
#include <fem/wall_spmv_view.cuh>
#include <fem/wall_term.cuh>
#include <linsys/bsr.cuh>
#include <linsys/pcg.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using cs::real;
using cs::real3;
using V3 = Eigen::Vector3d;
using json = nlohmann::json;

constexpr double kH = 1e-3;   // s

real3 r3(const V3& v) { return cs::make_real3(real(v[0]), real(v[1]), real(v[2])); }
double comp(const real3& v, int c) { return c == 0 ? double(v.x) : c == 1 ? double(v.y) : double(v.z); }
void set_comp(real3& v, int c, real x) {
    if (c == 0) v.x = x;
    else if (c == 1) v.y = x;
    else v.z = x;
}

std::vector<real3> to_r3(const std::vector<V3>& v) {
    std::vector<real3> r(v.size());
    for (size_t i = 0; i < v.size(); ++i) r[i] = r3(v[i]);
    return r;
}
std::vector<real3> random_r3(size_t n, std::mt19937_64& rng, double scale) {
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<real3> v(n);
    for (real3& x : v) x = cs::make_real3(real(scale * u(rng)), real(scale * u(rng)), real(scale * u(rng)));
    return v;
}
template <typename T>
bool same_bits(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), sizeof(T) * a.size()) == 0);
}
std::vector<real3> to_host(const real3* d, int n) {
    std::vector<real3> h(static_cast<size_t>(n));
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(real3) * h.size(), cudaMemcpyDeviceToHost));
    return h;
}

// ---- the patch -------------------------------------------------------------------------------------------------------
struct Patch {
    int n_vertices = 0, n_free = 0, n_tri = 0;
    std::vector<int3> ids;
    std::vector<V3> normal;
    std::vector<double> K;   // 6 per triangle: K00 K01 K02 K11 K12 K22
    std::vector<double> g;   // 3 per triangle
    std::vector<V3> x_prev, x_hat;
    int isolated = -1;       // the free vertex in no triangle
};

// K_t and g_t from three random walls on the triangle (CM §6.1)
void random_walls(std::mt19937_64& rng, std::vector<double>& K6, std::vector<double>& g3) {
    std::uniform_real_distribution<double> u01(0.0, 1.0), ubeta(0.01, 0.1), unu(-1.0, 1.0);
    Eigen::Matrix3d K = Eigen::Matrix3d::Zero();
    V3 g = V3::Zero();
    for (int k = 0; k < 3; ++k) {
        V3 b(u01(rng), u01(rng), u01(rng));
        b /= b.sum();
        const double beta = ubeta(rng), nu = unu(rng);
        K += beta * b * b.transpose();
        g += beta * nu * b;
    }
    K6.insert(K6.end(), {K(0, 0), K(0, 1), K(0, 2), K(1, 1), K(1, 2), K(2, 2)});
    g3.insert(g3.end(), {g[0], g[1], g[2]});
}

Patch make_patch(std::uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> uni(-1.0, 1.0);
    constexpr int nx = 6, ny = 3;
    Patch P;
    P.n_vertices = nx * ny + 1;
    P.n_free = P.n_vertices - ny;   // the first column is prescribed
    std::vector<int> free_ids(static_cast<size_t>(P.n_free)), pres_ids;
    std::iota(free_ids.begin(), free_ids.end(), 0);
    std::shuffle(free_ids.begin(), free_ids.end(), rng);
    for (int k = P.n_free; k < P.n_vertices; ++k) pres_ids.push_back(k);
    std::shuffle(pres_ids.begin(), pres_ids.end(), rng);
    std::vector<int> id_of(nx * ny);
    size_t fi = 0, pi = 0;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) id_of[size_t(j * nx + i)] = (i == 0) ? pres_ids[pi++] : free_ids[fi++];
    P.isolated = free_ids[fi++];
    assert(fi == free_ids.size() && pi == pres_ids.size());
    P.x_prev.assign(size_t(P.n_vertices), V3::Zero());
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            P.x_prev[size_t(id_of[size_t(j * nx + i)])] =
                V3(0.02 * i, 0.004 * std::sin(1.3 * i + 0.7 * j) + 0.002 * uni(rng), 0.02 * j);
    P.x_prev[size_t(P.isolated)] = V3(0.05, 0.03, 0.05);
    P.x_hat = P.x_prev;
    for (V3& x : P.x_hat) x += 1e-3 * V3(uni(rng), uni(rng), uni(rng));
    std::vector<std::array<int, 3>> tris;
    for (int j = 0; j + 1 < ny; ++j)
        for (int i = 0; i + 1 < nx; ++i) {
            const int a = id_of[size_t(j * nx + i)], b = id_of[size_t(j * nx + i + 1)];
            const int c = id_of[size_t((j + 1) * nx + i + 1)], d = id_of[size_t((j + 1) * nx + i)];
            if ((i + j) % 2 == 0) {
                tris.push_back({a, b, c});
                tris.push_back({a, c, d});
            } else {
                tris.push_back({a, b, d});
                tris.push_back({b, c, d});
            }
        }
    std::shuffle(tris.begin(), tris.end(), rng);
    for (auto& t : tris) std::rotate(t.begin(), t.begin() + int(rng() % 3), t.end());
    P.n_tri = int(tris.size());
    assert(P.n_tri == 20);
    for (const auto& t : tris) {
        P.ids.push_back(make_int3(t[0], t[1], t[2]));
        const V3 x0 = P.x_prev[size_t(t[0])], x1 = P.x_prev[size_t(t[1])], x2 = P.x_prev[size_t(t[2])];
        P.normal.push_back((x1 - x0).cross(x2 - x0).normalized());
        random_walls(rng, P.K, P.g);
    }
    return P;
}

Eigen::Matrix3d k_matrix(const std::vector<double>& K6, int t) {
    const double* k = K6.data() + 6 * size_t(t);
    Eigen::Matrix3d K;
    K << k[0], k[1], k[2], k[1], k[3], k[4], k[2], k[4], k[5];
    return K;
}
int id_at(const int3& id, int j) { return j == 0 ? id.x : j == 1 ? id.y : id.z; }

// The host model: the energy, and its Hessian on the free vertices (3 n_free square).
double host_energy(const Patch& P, const std::vector<V3>& xh) {
    double e = 0.0;
    for (int t = 0; t < P.n_tri; ++t) {
        V3 s;
        for (int j = 0; j < 3; ++j) {
            const int v = id_at(P.ids[size_t(t)], j);
            s[j] = P.normal[size_t(t)].dot(xh[size_t(v)] - P.x_prev[size_t(v)]);
        }
        const V3 g(P.g[3 * size_t(t)], P.g[3 * size_t(t) + 1], P.g[3 * size_t(t) + 2]);
        e += 0.5 * s.dot(k_matrix(P.K, t) * s) - kH * g.dot(s);
    }
    return e;
}
Eigen::MatrixXd host_hessian(const Patch& P) {
    const int N = 3 * P.n_free;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(N, N);
    for (int t = 0; t < P.n_tri; ++t) {
        const Eigen::Matrix3d K = k_matrix(P.K, t);
        const Eigen::Matrix3d nn = P.normal[size_t(t)] * P.normal[size_t(t)].transpose();
        for (int j = 0; j < 3; ++j)
            for (int l = 0; l < 3; ++l) {
                const int a = id_at(P.ids[size_t(t)], j), b = id_at(P.ids[size_t(t)], l);
                if (a < P.n_free && b < P.n_free) H.block<3, 3>(3 * a, 3 * b) += K(j, l) * nn;
            }
    }
    return H;
}

// The patch's walls on the device in the term's formats.
struct DeviceWalls {
    cs::DeviceArray<int3> ids;
    cs::DeviceArray<real3> normal;
    cs::DeviceArray<real> K, g;
    explicit DeviceWalls(const Patch& P) {
        ids.upload(P.ids);
        normal.upload(to_r3(P.normal));
        K.upload(std::vector<real>(P.K.begin(), P.K.end()));
        g.upload(std::vector<real>(P.g.begin(), P.g.end()));
    }
};

void load(cs::WallTerm& W, const DeviceWalls& D, int n_tri) {
    W.set_walls(n_tri, D.ids.data(), D.normal.data(), D.K.data());
    W.set_targets(D.g.data());
    W.set_h(kH);
}

double device_energy(const cs::WallTerm& W, const cs::DeviceArray<real3>& xh, const cs::DeviceArray<real3>& xp) {
    cs::DeviceVar<double> out(-1.0);
    W.energy_to(xh.data(), xp.data(), out.data(), 0);
    return out.get();
}

// p over all vertices: `free_part` on the free rows, 1e3 on the prescribed ones
std::vector<real3> with_garbage(const Patch& P, const std::vector<real3>& free_part) {
    std::vector<real3> p(size_t(P.n_vertices), cs::make_real3(real(1e3), real(-1e3), real(1e3)));
    std::copy(free_part.begin(), free_part.end(), p.begin());
    return p;
}

// ---- (a) -------------------------------------------------------------------------------------------------------------
void test_gradient(const Patch& P, const cs::WallTerm& W) {
    const int nf = P.n_free;
    const cs::DeviceArray<real3> xp(to_r3(P.x_prev)), xh(to_r3(P.x_hat));
    cs::DeviceArray<real3> G(static_cast<size_t>(nf));
    G.zero();
    W.add_gradient(xh.data(), xp.data(), G.data(), 0);
    const std::vector<real3> g = G.download();
    const double eps = 1e-6;
    std::vector<V3> xs = P.x_hat;
    cs::DeviceArray<real3> xd(to_r3(xs));
    double num = 0.0, den = 0.0, worst = 0.0;
    for (int v = 0; v < nf; ++v)
        for (int c = 0; c < 3; ++c) {
            xs[size_t(v)][c] = P.x_hat[size_t(v)][c] + eps;
            xd.upload(to_r3(xs));
            const double ep = device_energy(W, xd, xp);
            xs[size_t(v)][c] = P.x_hat[size_t(v)][c] - eps;
            xd.upload(to_r3(xs));
            const double em = device_energy(W, xd, xp);
            xs[size_t(v)][c] = P.x_hat[size_t(v)][c];
            const double fd = (ep - em) / (2.0 * eps), dev = comp(g[size_t(v)], c);
            num += (fd - dev) * (fd - dev);
            den += dev * dev;
            worst = std::max(worst, std::fabs(fd - dev));
        }
    const double rel = std::sqrt(num / den);
    const real3 gi = g[size_t(P.isolated)];
    std::printf("(a) gradient: |G| %.3e, finite differences (1e-6 m) off by %.3e relative (max %.3e); vertex %d in no "
                "triangle: (%g, %g, %g)\n", std::sqrt(den), rel, worst, P.isolated, double(gi.x), double(gi.y), double(gi.z));
    assert(den > 0.0 && rel <= 1e-6);
    assert(gi.x == real(0) && gi.y == real(0) && gi.z == real(0));
    // add_gradient accumulates: onto a random G it adds, bit for bit, what it gives from zero
    std::mt19937_64 rng(11);
    const std::vector<real3> base = random_r3(size_t(nf), rng, 1e-4);
    cs::DeviceArray<real3> G2(base);
    W.add_gradient(xh.data(), xp.data(), G2.data(), 0);
    const std::vector<real3> acc = G2.download();
    for (int v = 0; v < nf; ++v)
        for (int c = 0; c < 3; ++c) assert(comp(acc[size_t(v)], c) == comp(base[size_t(v)], c) + comp(g[size_t(v)], c));
    std::printf("(a) onto a random G: G + (the gradient from zero), bit for bit\n");
}

// ---- (b) -------------------------------------------------------------------------------------------------------------
void test_hessian(const Patch& P, const cs::WallTerm& W) {
    const int nf = P.n_free, N = 3 * nf;
    const Eigen::MatrixXd H = host_hessian(P);
    Eigen::MatrixXd A(N, N);
    std::vector<real3> unit(static_cast<size_t>(nf));
    cs::DeviceArray<real3> p(static_cast<size_t>(P.n_vertices)), y(static_cast<size_t>(nf));
    for (int k = 0; k < N; ++k) {
        std::fill(unit.begin(), unit.end(), cs::make_real3(real(0), real(0), real(0)));
        set_comp(unit[size_t(k / 3)], k % 3, real(1));
        p.upload(with_garbage(P, unit));
        y.zero();
        W.spmv_add(p.data(), y.data(), 0, nullptr);
        const std::vector<real3> hy = y.download();
        for (int v = 0; v < nf; ++v)
            for (int c = 0; c < 3; ++c) A(3 * v + c, k) = comp(hy[size_t(v)], c);
    }
    const double scale = H.cwiseAbs().maxCoeff();
    const double err = (A - H).cwiseAbs().maxCoeff() / scale;
    const double asym = (A - A.transpose()).cwiseAbs().maxCoeff() / scale;
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(0.5 * (A + A.transpose()));
    const double lmin = es.eigenvalues().minCoeff(), lmax = es.eigenvalues().maxCoeff();
    const cs::DeviceArray<real3> xp(to_r3(P.x_prev)), xh(to_r3(P.x_hat));
    const double e_host = host_energy(P, P.x_hat), e_dev = device_energy(W, xh, xp);
    const double e_rel = std::fabs(e_host - e_dev) / std::fabs(e_host);
    std::printf("(b) Hessian (%d x %d): spmv_add vs the dense host Hessian %.3e relative (max entry %.3e), asymmetry %.3e, "
                "eigenvalues [%.3e, %.3e]; energy host %.12e device %.12e (%.3e relative)\n",
                N, N, err, scale, asym, lmin, lmax, e_host, e_dev, e_rel);
    assert(err <= 1e-10);
    assert(asym <= 1e-10);
    assert(lmin >= -1e-12);
    assert(e_rel <= 1e-12);
}

// ---- (c) -------------------------------------------------------------------------------------------------------------
void test_diagonal(const Patch& P, const cs::WallTerm& W) {
    const int nf = P.n_free;
    const Eigen::MatrixXd H = host_hessian(P);
    std::mt19937_64 rng(13);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<real> base(9 * size_t(nf));
    for (real& b : base) b = real(u(rng));
    cs::DeviceArray<real> d(base);
    W.add_diagonal_blocks(d.data(), 0);
    const std::vector<real> got = d.download();
    double worst = 0.0, scale = 0.0;
    for (int v = 0; v < nf; ++v)
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) {
                const size_t k = 9 * size_t(v) + 3 * size_t(r) + size_t(c);
                const double want = H(3 * v + r, 3 * v + c);
                scale = std::max(scale, std::fabs(want));
                worst = std::max(worst, std::fabs(double(got[k]) - (double(base[k]) + want)));
            }
    bool iso_same = true;
    for (int i = 0; i < 9; ++i) iso_same = iso_same && got[9 * size_t(P.isolated) + size_t(i)] == base[9 * size_t(P.isolated) + size_t(i)];
    std::printf("(c) diagonal blocks: off the dense Hessian's by %.3e relative (max entry %.3e); vertex in no triangle %s\n",
                worst / scale, scale, iso_same ? "untouched" : "CHANGED");
    assert(worst <= 1e-12 * scale);
    assert(iso_same);
}

// ---- (d) -------------------------------------------------------------------------------------------------------------
// (M + A_wall) as a CG operator: the BSR mass blocks and the term, on every path; the fused one with the wall view.
struct WallOperator final : cs::LinearOperator {
    const cs::BsrMatrix* A = nullptr;
    const cs::WallTerm* W = nullptr;
    WallOperator(const cs::BsrMatrix& a, const cs::WallTerm& w) : A(&a), W(&w) {}
    void apply(const real3* x, real3* y, cudaStream_t stream, const int* skip) const override {
        cs::bsr_spmv(*A, x, y, stream, skip);
        W->spmv_add(x, y, stream, skip);
    }
    int rows() const override { return A->n_rows(); }
    bool fused_views(cs::FusedViews& v) const override {
        v = cs::FusedViews{};
        v.n_rows = A->n_rows();
        v.row_ptr = A->pattern->row_ptr.data();
        v.col_idx = A->pattern->col_idx.data();
        v.blocks = A->blocks.data();
        v.has_wall = true;
        v.wall = W->spmv_view();
        return true;
    }
};

// the view's two passes, as the fused kernel runs them (phase 1, a grid-wide barrier, phase 2)
__global__ void k_view_sigma(cs::WallSpmvView V, const real3* __restrict__ p) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t < V.n) cs::wall_tri_sigma(V, t, p);
}
__global__ void k_view_gather(cs::WallSpmvView V, int n_rows, real3* __restrict__ y) {
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v < n_rows && V.n) cs::wall_vertex_gather(V, v, y);
}

double rel_error(const std::vector<real3>& a, const Eigen::VectorXd& ref) {
    double num = 0.0, den = 0.0;
    for (size_t i = 0; i < a.size(); ++i)
        for (int c = 0; c < 3; ++c) {
            const double d = comp(a[i], c) - ref[Eigen::Index(3 * i + size_t(c))];
            num += d * d;
            den += ref[Eigen::Index(3 * i + size_t(c))] * ref[Eigen::Index(3 * i + size_t(c))];
        }
    return std::sqrt(num) / (std::sqrt(den) + 1e-300);
}

void test_pcg(const Patch& P, const cs::WallTerm& W) {
    const int nf = P.n_free, N = 3 * nf;
    cs::Scene s;   // BsrPattern::build reads the counts and the (here absent) elements: mass blocks only
    s.n_vertices = P.n_vertices;
    s.n_free = nf;
    s.n_body_vertices = P.n_vertices;
    s.n_tets = 0;
    const cs::BsrPattern pat = cs::BsrPattern::build(s);
    cs::BsrMatrix A;
    A.init(pat);
    A.zero();
    std::mt19937_64 rng(17);
    std::uniform_real_distribution<double> um(0.02, 0.05);
    std::vector<real> m(static_cast<size_t>(nf));
    for (real& x : m) x = real(um(rng));
    const cs::DeviceArray<real> dm(m);
    cs::bsr_add_scaled_identity(A, dm.data());
    cs::DeviceArray<real> extra(9 * size_t(nf));
    extra.zero();
    W.add_diagonal_blocks(extra.data(), 0);
    cs::bsr_build_block_jacobi(A, extra.data());
    const WallOperator op(A, W);

    const std::vector<real3> b = random_r3(size_t(nf), rng, 1e-4);
    Eigen::MatrixXd Md = host_hessian(P);
    Eigen::VectorXd bv(N);
    for (int i = 0; i < nf; ++i)
        for (int c = 0; c < 3; ++c) {
            Md(3 * i + c, 3 * i + c) += double(m[size_t(i)]);
            bv[3 * i + c] = comp(b[size_t(i)], c);
        }
    const Eigen::VectorXd ref = Md.ldlt().solve(bv);

    const cs::DeviceArray<real3> db(b);
    cs::DeviceArray<real3> x_plain(static_cast<size_t>(nf)), x_graph(static_cast<size_t>(nf)), x_fused(static_cast<size_t>(nf));
    cs::Pcg pcg;
    cs::PcgOptions opt;
    opt.rel_tol = real(1e-12);
    opt.criterion = cs::PcgCriterion::AbsoluteResidual;
    opt.max_iters = 1000;
    opt.use_fused = false;
    opt.use_graph = false;
    const cs::PcgStats sp = pcg.solve(op, A.diag_inv.data(), db.data(), x_plain.data(), opt);
    opt.use_graph = true;
    const cs::PcgStats sg = pcg.solve(op, A.diag_inv.data(), db.data(), x_graph.data(), opt);
    opt.use_fused = true;
    const cs::PcgStats sf = pcg.solve(op, A.diag_inv.data(), db.data(), x_fused.data(), opt);
    const std::vector<real3> hp = x_plain.download(), hg = x_graph.download(), hf = x_fused.download();
    const double ep = rel_error(hp, ref), eg = rel_error(hg, ref), ef = rel_error(hf, ref);
    Eigen::VectorXd vp(N);
    for (int i = 0; i < nf; ++i)
        for (int c = 0; c < 3; ++c) vp[3 * i + c] = comp(hp[size_t(i)], c);
    const double efp = rel_error(hf, vp);
    std::printf("(d) PCG on (M + A_wall) x = b: plain %d iterations (error %.3e), graph %d (%.3e), fused %d (%.3e, fused flag "
                "%d); fused vs plain %.3e relative\n",
                sp.iterations, ep, sg.iterations, eg, sf.iterations, ef, int(sf.fused), efp);
    assert(sp.converged && sg.converged && sf.converged);
    assert(!sp.fused && !sg.fused && sf.fused);
    assert(ep <= 1e-6 && eg <= 1e-6 && ef <= 1e-6);
    assert(efp <= 1e-6);

    // the term's own product, bitwise: spmv_add against the view's device functions on the same input
    const std::vector<real3> pin = with_garbage(P, random_r3(size_t(nf), rng, 1.0));
    const std::vector<real3> base = random_r3(size_t(nf), rng, 1.0);
    const cs::DeviceArray<real3> dp(pin);
    cs::DeviceArray<real3> y1(base), y2(base), y3(base);
    W.spmv_add(dp.data(), y1.data(), 0, nullptr);
    const cs::WallSpmvView V = W.spmv_view();
    assert(V.n == P.n_tri && V.n_free == nf);
    k_view_sigma<<<unsigned((V.n + 255) / 256), 256>>>(V, dp.data());
    CS_CUDA_KERNEL_CHECK();
    k_view_gather<<<unsigned((nf + 255) / 256), 256>>>(V, nf, y2.data());
    CS_CUDA_KERNEL_CHECK();
    const std::vector<real3> h1 = y1.download(), h2 = y2.download();
    int changed = 0;
    for (int v = 0; v < nf; ++v) changed += std::memcmp(&h1[size_t(v)], &base[size_t(v)], sizeof(real3)) != 0;
    // *skip != 0: every kernel returns at once
    const cs::DeviceVar<int> skip(1);
    W.spmv_add(dp.data(), y3.data(), 0, skip.data());
    const std::vector<real3> h3 = y3.download();
    std::printf("(d) spmv_add vs the view's device functions in a test kernel: %s (%d of %d rows changed); with *skip = 1: "
                "%s\n", same_bits(h1, h2) ? "bitwise identical" : "DIFFERENT", changed, nf,
                same_bits(h3, base) ? "y untouched" : "y CHANGED");
    assert(same_bits(h1, h2));
    assert(changed == nf - 1);   // every free vertex but the one in no triangle
    assert(same_bits(h3, base));
}

// ---- (e) -------------------------------------------------------------------------------------------------------------
void test_disabled(const Patch& P, cs::WallTerm& W, const DeviceWalls& D) {
    const int nf = P.n_free;
    const cs::DeviceArray<real3> xp(to_r3(P.x_prev)), xh(to_r3(P.x_hat));
    std::mt19937_64 rng(19);
    const std::vector<real3> gbase = random_r3(size_t(nf), rng, 1.0), ybase = random_r3(size_t(nf), rng, 1.0);
    const std::vector<real3> pin = with_garbage(P, random_r3(size_t(nf), rng, 1.0));
    std::vector<real> dbase(9 * size_t(nf));
    for (real& x : dbase) x = real(std::uniform_real_distribution<double>(-1.0, 1.0)(rng));
    const cs::DeviceArray<real3> dp(pin);
    // all four outputs of a term that should contribute nothing: true when none changed
    const auto contributes_nothing = [&](const cs::WallTerm& T, double& e) {
        cs::DeviceArray<real3> G(gbase), y(ybase);
        cs::DeviceArray<real> d(dbase);
        e = device_energy(T, xh, xp);
        T.add_gradient(xh.data(), xp.data(), G.data(), 0);
        T.spmv_add(dp.data(), y.data(), 0, nullptr);
        T.add_diagonal_blocks(d.data(), 0);
        return same_bits(G.download(), gbase) && same_bits(y.download(), ybase) && same_bits(d.download(), dbase) &&
               T.spmv_view().n == 0;
    };
    const double e_on = device_energy(W, xh, xp);
    assert(e_on != 0.0);
    W.enable(false);
    double e_off = -1.0;
    const bool none = contributes_nothing(W, e_off);
    W.enable(true);
    const double e_again = device_energy(W, xh, xp);
    std::printf("(e) enable(false): energy %g, gradient, product and diagonal %s; enable(true): energy %s\n", e_off,
                none ? "untouched" : "CHANGED", e_again == e_on ? "bit for bit the same" : "DIFFERENT");
    assert(e_off == 0.0 && none);
    assert(e_again == e_on);

    // a term without walls behaves as a disabled one; so does one given no walls
    cs::WallTerm W0(P.n_free, P.n_vertices);
    W0.set_h(kH);
    double e0 = -1.0;
    const bool none0 = contributes_nothing(W0, e0);
    W0.set_walls(0, nullptr, nullptr, nullptr);
    W0.set_targets(nullptr);
    double e00 = -1.0;
    const bool none00 = contributes_nothing(W0, e00);
    assert(e0 == 0.0 && none0 && e00 == 0.0 && none00);
    // an id outside [0, n_vertices) is refused and leaves the term without walls
    int refused = 0;
    for (const int bad : {P.n_vertices, -1}) {
        load(W0, D, P.n_tri);
        std::vector<int3> ids = P.ids;
        ids[7].y = bad;
        const cs::DeviceArray<int3> dbad(ids);
        W0.set_walls(P.n_tri, dbad.data(), D.normal.data(), D.K.data());   // S7 S8: no longer throws, the check is deferred
        try {
            W0.throw_if_bad();   // the refusal, with set_walls' message at 83a5db6
            assert(false && "throw_if_bad() must refuse the bad id");
        } catch (const std::invalid_argument& e) {
            ++refused;
            if (bad == -1) std::printf("(e) refused: %s\n", e.what());
        }
        double eb = -1.0;
        assert(contributes_nothing(W0, eb) && eb == 0.0);
    }
    assert(refused == 2);
    load(W0, D, P.n_tri);
    const double e_reload = device_energy(W0, xh, xp);
    std::printf("(e) a term without walls, or given none, or given an id outside [0, %d) (refused twice): nothing; the walls "
                "again: energy %s\n", P.n_vertices, e_reload == e_on ? "bit for bit" : "DIFFERENT");
    assert(e_reload == e_on);
}

// ---- (f) the stepper's hooks -------------------------------------------------------------------------------------------
std::string write_quad_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "wall_term_quad.obj";
    std::ofstream f(path);
    f << "# test_wall_term: a unit square in z = 0; the first edge of each triangle is axis-aligned (exact rest frame)\n"
         "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3\nf 3 4 1\n";
    f.close();
    assert(f.good());
    return path;
}

cs::Scene make_quad_scene(const std::string& obj, const json& linear_solver) {
    const json body = {{"name", "quad"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"}};
    const json j = {
        {"simulation", {{"dt", 0.01}, {"gravity", json::array({0.0, 0.0, 0.0})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"linear_solver", linear_solver},
        {"materials",
         {{"sheet",
           {{"model", "cloth_stvk"}, {"mu_mem", 1e-3}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({body})},
    };
    cs::Scene s = cs::build_scene(cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR));
    assert(s.n_free == 4 && s.n_vertices == 4);
    return s;
}

// The quad's walls: the cloth triangles with their normals at x0 and random K_t, g_t.
struct QuadWalls {
    std::vector<int3> ids;
    std::vector<V3> normal;
    std::vector<double> K, g;
    cs::DeviceArray<int3> d_ids;
    cs::DeviceArray<real3> d_normal;
    cs::DeviceArray<real> d_K, d_g;
};
void make_quad_walls(const cs::Scene& scene, std::uint64_t seed, QuadWalls& Q) {
    std::mt19937_64 rng(seed);
    Q.ids = scene.cloth_triangles();
    assert(Q.ids.size() == 2);
    for (const int3& t : Q.ids) {
        const V3 x0 = scene.x0.col(t.x), x1 = scene.x0.col(t.y), x2 = scene.x0.col(t.z);
        Q.normal.push_back((x1 - x0).cross(x2 - x0).normalized());
        random_walls(rng, Q.K, Q.g);
    }
    Q.d_ids.upload(Q.ids);
    Q.d_normal.upload(to_r3(Q.normal));
    Q.d_K.upload(std::vector<real>(Q.K.begin(), Q.K.end()));
    Q.d_g.upload(std::vector<real>(Q.g.begin(), Q.g.end()));
}
void set_quad_walls(cs::WallTerm& W, const QuadWalls& Q) {
    W.set_walls(int(Q.ids.size()), Q.d_ids.data(), Q.d_normal.data(), Q.d_K.data());
    W.set_targets(Q.d_g.data());
}

std::vector<real> masses(const cs::Stepper& S) {
    std::vector<real> m(static_cast<size_t>(S.n_vertices()));
    CS_CUDA_CHECK(cudaMemcpy(m.data(), S.device_mass(), sizeof(real) * m.size(), cudaMemcpyDeviceToHost));
    return m;
}

// The quadratic model of the solve (no gravity, v = 0, so x_tilde = x^n): E(d) = 1/2 d^T M d + W(d).
Eigen::MatrixXd quad_hessian(const std::vector<real>& m, const QuadWalls& Q) {
    const int N = 3 * int(m.size());
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(N, N);
    for (int i = 0; i < int(m.size()); ++i) H.block<3, 3>(3 * i, 3 * i) += double(m[size_t(i)]) * Eigen::Matrix3d::Identity();
    for (int t = 0; t < int(Q.ids.size()); ++t) {
        const Eigen::Matrix3d K = k_matrix(Q.K, t), nn = Q.normal[size_t(t)] * Q.normal[size_t(t)].transpose();
        for (int j = 0; j < 3; ++j)
            for (int l = 0; l < 3; ++l)
                H.block<3, 3>(3 * id_at(Q.ids[size_t(t)], j), 3 * id_at(Q.ids[size_t(t)], l)) += K(j, l) * nn;
    }
    return H;
}
Eigen::VectorXd quad_force(int n, const QuadWalls& Q, double h) {   // -grad E(0) = h sum_t (g_t)_j n_t on i_j
    Eigen::VectorXd f = Eigen::VectorXd::Zero(3 * n);
    for (int t = 0; t < int(Q.ids.size()); ++t)
        for (int j = 0; j < 3; ++j) f.segment<3>(3 * id_at(Q.ids[size_t(t)], j)) += h * Q.g[3 * size_t(t) + size_t(j)] * Q.normal[size_t(t)];
    return f;
}

void test_stepper_hooks() {
    const std::string obj = write_quad_obj();
    const char* names[3] = {"fused", "graph", "plain"};
    const json paths[3] = {
        json{{"rel_tol", 1e-16}},
        json{{"rel_tol", 1e-16}, {"fused", false}},
        json{{"rel_tol", 1e-16}, {"fused", false}, {"graph", false}},
    };
    for (int k = 0; k < 3; ++k) {
        const cs::Scene scene = make_quad_scene(obj, paths[k]);
        const double h = scene.desc.simulation.dt;
        cs::Stepper S(scene);
        assert(S.wall_term() == nullptr);
        S.enable_wall_term();
        cs::WallTerm* W = S.wall_term();
        assert(W != nullptr);
        S.enable_wall_term();   // a second call keeps the term
        assert(S.wall_term() == W);
        QuadWalls Q;
        make_quad_walls(scene, 23, Q);
        set_quad_walls(*W, Q);   // no set_h: the stepper gives the term its own h
        const std::vector<real> m = masses(S);
        const Eigen::MatrixXd Hq = quad_hessian(m, Q);
        const Eigen::VectorXd d = Hq.ldlt().solve(quad_force(4, Q, h));
        S.solve();
        const std::vector<real3> xs = to_host(S.device_x_solved(), 4);
        Eigen::VectorXd ds(12);
        for (int i = 0; i < 4; ++i)
            for (int c = 0; c < 3; ++c) ds[3 * i + c] = comp(xs[size_t(i)], c) - scene.x0(c, i);
        const double err = (ds - d).cwiseAbs().maxCoeff() / d.cwiseAbs().maxCoeff();
        // incremental_potential() at the solved state: inertia + h^2 elastic (the stepper's own) + W, W unscaled
        const double e_model = 0.5 * ds.dot(Hq * ds) - quad_force(4, Q, h).dot(ds) + h * h * S.elastic_energy();
        const double e_step = S.incremental_potential();
        const double e_rel = std::fabs(e_step - e_model) / std::fabs(e_model);
        const int halvings = S.last_stats().line_search_halvings;
        std::printf("(f) %s: max |d| %.3e m, solve off the minimizer by %.3e relative, %d line-search halvings, %d Newton "
                    "steps, %d PCG iterations; incremental_potential %.12e vs the model %.12e (%.3e relative)\n",
                    names[k], d.cwiseAbs().maxCoeff(), err, halvings, S.last_stats().inner_newton,
                    S.last_stats().pcg_iters_total, e_step, e_model, e_rel);
        assert(err <= 1e-6);
        assert(halvings == 0);
        assert(e_rel <= 1e-12);
        S.discard();

        // the term present but disabled: the positions of a stepper without it, value for value (with impulses on two
        // vertices, so that the membrane works)
        cs::Stepper S0(scene), S1(scene);
        S1.enable_wall_term();
        set_quad_walls(*S1.wall_term(), Q);
        S1.wall_term()->enable(false);
        std::vector<real3> I(4, cs::make_real3(real(0), real(0), real(0)));
        I[0] = cs::make_real3(real(0.01) * m[0], real(0), real(0.5) * m[0]);
        I[2] = cs::make_real3(real(0), real(-0.02) * m[2], real(-0.3) * m[2]);
        const cs::DeviceArray<real3> dI(I);
        S0.set_impulse(dI.data());
        S1.set_impulse(dI.data());
        S0.solve();
        S1.solve();
        const std::vector<real3> a = to_host(S0.device_x_solved(), 4), b = to_host(S1.device_x_solved(), 4);
        bool same = true;
        for (int i = 0; i < 4; ++i)
            for (int c = 0; c < 3; ++c) same = same && comp(a[size_t(i)], c) == comp(b[size_t(i)], c);
        double moved = 0.0;
        for (int i = 0; i < 4; ++i)
            for (int c = 0; c < 3; ++c) moved = std::max(moved, std::fabs(comp(a[size_t(i)], c) - scene.x0(c, i)));
        std::printf("(f) %s: the term disabled: %s the stepper without it (moved up to %.3e m, %d PCG iterations)\n", names[k],
                    same ? "value for value" : "DIFFERENT from", moved, S1.last_stats().pcg_iters_total);
        assert(same && moved > 0.0);
        S0.discard();
        S1.discard();
    }
}

// ---- (g) the stepper's commit-time check (Task 12's review M-1) -------------------------------------------------------------
// The quad's walls with one id outside [0, n_vertices), given through the stepper's term, which is then disabled so that none of
// its kernels reads the bad id (the commit's throw is a diagnostic for ids the caller vouches for, P-R24: an enabled term would
// read x[id] out of range during the solve): solve() runs, commit() closes the step and throws throw_if_bad()'s message from
// the step-end readback's bad count; the term is left without walls, and the next step() commits without a throw.
void test_commit_check() {
    const cs::Scene scene = make_quad_scene(write_quad_obj(), json{{"rel_tol", 1e-16}});
    cs::Stepper S(scene);
    S.enable_wall_term();
    cs::WallTerm* W = S.wall_term();
    QuadWalls Q;
    make_quad_walls(scene, 29, Q);
    std::vector<int3> ids = Q.ids;
    ids[1].z = scene.n_vertices;   // one past the last vertex
    const cs::DeviceArray<int3> d_ids(ids);
    W->set_walls(int(ids.size()), d_ids.data(), Q.d_normal.data(), Q.d_K.data());   // S7 S8: no throw here
    W->set_targets(Q.d_g.data());
    W->enable(false);
    S.solve();
    std::string what;
    try {
        S.commit();
        assert(false && "commit() must throw the deferred check's message");
    } catch (const std::invalid_argument& e) {
        what = e.what();
    }
    std::printf("(g) commit() refused: %s\n", what.c_str());
    assert(what.find("WallTerm::set_walls: a vertex id outside [0, 4) in 1 of 2 triangles") != std::string::npos);
    assert(!S.step_open() && S.frame() == 1);   // the step was closed before the readback
    S.step();                                   // the term without walls: the stale count is not thrown again
    assert(S.frame() == 2 && std::isfinite(S.last_stats().energy));
    std::printf("(g) the next step() commits (the term left without walls)\n");
}

}  // namespace

int main() {
    try {
        cs::set_log_level("warn");
        const Patch P = make_patch(0x5EED5u);
        std::printf("patch: %d triangles, %d vertices (%d free; vertex %d in no triangle)\n", P.n_tri, P.n_vertices, P.n_free,
                    P.isolated);
        const DeviceWalls D(P);
        cs::WallTerm W(P.n_free, P.n_vertices);
        load(W, D, P.n_tri);
        test_gradient(P, W);
        test_hessian(P, W);
        test_diagonal(P, W);
        test_pcg(P, W);
        test_disabled(P, W, D);
        test_stepper_hooks();
        test_commit_check();
    } catch (const std::exception& e) {
        std::printf("test_wall_term: FAILED: %s\n", e.what());
        return 1;
    }
    std::printf("test_wall_term: OK\n");
    return 0;
}
