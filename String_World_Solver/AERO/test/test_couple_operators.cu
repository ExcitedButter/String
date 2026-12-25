// S3 Task 5 (S3 §7 test 6; CM §1.2, §3.4, §6.1): the wall operators of the coupled step, couple::WallOps
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (src/couple/wall_ops.h), against host references in double.
// The patch: a 6 x 3 grid of vertices 2 cm apart, bent out of its plane, cut into 20 triangles (in a shuffled order, each with its
// vertex order rotated); its first column is prescribed (ids 15-17, past n_free = 15) and two free vertices are held (known);
// 40 random walls on 14 of the 20 triangles (some with one wall, some with several; random barycentric weights, tau, area, axis).
// (a) the wall triangles: the triangles with a wall, in sheet order, with their ids and the unit normal (B - A) x (C - A) / |.| at
//     x^n: 1e-14; the interface set: the free, not known vertices of wall triangles (count and mask exact);
// (b) N on a random velocity of every vertex (known ones included: their velocity enters N as a constant): 1e-12 relative to max |N v|;
// (c) N^T on a random J: 1e-12 relative to max |N^T J|, exactly 0 off the interface set;
// (d) adjointness on v supported on the interface set: |<N v, J> - <v, N^T J>| <= 1e-12 |N v| |J|;
// (e) K_t = sum_f beta_f b_f b_f^T and g_t = sum_f beta_f nu_hat_f b_f against a host assembly: 1e-12 relative;
// (f) a second build of the same walls gives the same bits in every operator; both CSRs are the host's incidence with every row
//     sorted by wall (the canonical gather order: the fill with integer atomics is not, e.g. a vertex in slot 2 of one wall and
//     slot 0 of a later one);
// (g) a wall on a triangle outside the sheet is refused with std::invalid_argument and leaves the operators without walls;
//     a build without walls gives N^T = 0.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <couple/wall_ops.h>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using cs::real;
using cs::real3;
using V3 = Eigen::Vector3d;

struct Patch {
    int n_vertices = 0, n_free = 0;
    std::vector<int3> tris;
    std::vector<V3> x;
    std::vector<uint8_t> known;
    std::vector<couple::Wall> walls;
};

Patch make_patch(std::uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0), um1(-1.0, 1.0);
    constexpr int nx = 6, ny = 3;
    constexpr double L = 0.02;
    Patch P;
    P.n_vertices = nx * ny;
    P.n_free = P.n_vertices - ny;   // the first column is prescribed
    std::vector<int> free_ids(static_cast<size_t>(P.n_free));
    std::iota(free_ids.begin(), free_ids.end(), 0);
    std::shuffle(free_ids.begin(), free_ids.end(), rng);
    std::vector<int> id_of(static_cast<size_t>(nx * ny));
    int pres = P.n_free;
    size_t fi = 0;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) id_of[size_t(j * nx + i)] = (i == 0) ? pres++ : free_ids[fi++];
    P.x.assign(size_t(P.n_vertices), V3::Zero());
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            P.x[size_t(id_of[size_t(j * nx + i)])] = V3(i * L, j * L, 0.004 * std::sin(1.3 * i + 0.7 * j) + 0.001 * um1(rng));
    for (int j = 0; j + 1 < ny; ++j)
        for (int i = 0; i + 1 < nx; ++i) {
            const int a = id_of[size_t(j * nx + i)], b = id_of[size_t(j * nx + i + 1)];
            const int c = id_of[size_t((j + 1) * nx + i)], d = id_of[size_t((j + 1) * nx + i + 1)];
            P.tris.push_back(int3{a, b, d});
            P.tris.push_back(int3{a, d, c});
        }
    {   // a shuffled order (through indices: core/vector_type_t.h's swap template makes std::swap on int3 ambiguous)
        std::vector<int> perm(P.tris.size());
        std::iota(perm.begin(), perm.end(), 0);
        std::shuffle(perm.begin(), perm.end(), rng);
        std::vector<int3> shuffled;
        for (int p : perm) shuffled.push_back(P.tris[size_t(p)]);
        P.tris = shuffled;
    }
    for (int3& t : P.tris) {   // rotate the vertex order (the orientation is kept)
        const int r = int(rng() % 3);
        for (int k = 0; k < r; ++k) t = int3{t.y, t.z, t.x};
    }
    assert(P.tris.size() == 20);
    P.known.assign(size_t(P.n_vertices), 0);
    for (int i = P.n_free; i < P.n_vertices; ++i) P.known[size_t(i)] = 1;
    P.known[size_t(free_ids[3])] = 1;   // two held free vertices
    P.known[size_t(free_ids[8])] = 1;
    // 40 walls on 14 of the 20 triangles
    std::vector<int> wall_tris(20);
    std::iota(wall_tris.begin(), wall_tris.end(), 0);
    std::shuffle(wall_tris.begin(), wall_tris.end(), rng);
    wall_tris.resize(14);
    for (int f = 0; f < 40; ++f) {
        couple::Wall w;
        w.triangle = f < 14 ? wall_tris[size_t(f)] : wall_tris[size_t(rng() % 14)];
        double b[3] = {0.05 + u01(rng), 0.05 + u01(rng), 0.05 + u01(rng)};
        const double s = b[0] + b[1] + b[2];
        for (int j = 0; j < 3; ++j) w.b[j] = b[j] / s;
        w.axis = int(rng() % 3);
        w.tau = (0.1 + 0.9 * u01(rng)) * (u01(rng) < 0.5 ? -1.0 : 1.0);
        w.area = L * L * (0.2 + u01(rng));
        w.tile = f;
        w.cell = 7 * f;
        P.walls.push_back(w);
    }
    return P;
}

V3 normal_of(const Patch& P, int t) {
    const int3 id = P.tris[size_t(t)];
    const V3 m = (P.x[size_t(id.y)] - P.x[size_t(id.x)]).cross(P.x[size_t(id.z)] - P.x[size_t(id.x)]);
    return m / m.norm();
}

template <typename T>
std::vector<T> download(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(T) * n, cudaMemcpyDeviceToHost));
    return h;
}

V3 d3(const double3& v) { return V3(v.x, v.y, v.z); }

struct Device {
    cs::DeviceArray<real3> x;
    cs::DeviceArray<uint8_t> known;
};

Device upload(const Patch& P) {
    Device D;
    std::vector<real3> xr(P.x.size());
    for (size_t i = 0; i < P.x.size(); ++i) xr[i] = cs::make_real3(real(P.x[i][0]), real(P.x[i][1]), real(P.x[i][2]));
    D.x.upload(xr);
    D.known.upload(P.known);
    return D;
}

}  // namespace

int main() {
    try {
        static_assert(sizeof(real) == sizeof(double), "the operators' tolerances are for the double build");
        const Patch P = make_patch(20261005);
        const int nw = int(P.walls.size()), nf = P.n_free, nv = P.n_vertices;
        Device D = upload(P);
        couple::WallOps ops(nv, nf, P.tris);
        ops.build(P.walls.data(), nw, D.x.data(), D.known.data());
        std::mt19937_64 rng(7);
        std::uniform_real_distribution<double> um1(-1.0, 1.0), u01(0.0, 1.0);

        // (a) the wall triangles, their normals and the interface set
        std::set<int> with_walls;
        for (const couple::Wall& w : P.walls) with_walls.insert(w.triangle);
        const std::vector<int> wt_expect(with_walls.begin(), with_walls.end());   // sheet order
        assert(ops.n_walls() == nw);
        assert(ops.n_wall_triangles() == int(wt_expect.size()));
        const int nwt = ops.n_wall_triangles();
        const std::vector<int> wt_sheet = download(ops.d_wall_triangle_sheet_index(), size_t(nwt));
        const std::vector<int3> wt_ids = download(ops.d_wall_triangle_ids(), size_t(nwt));
        const std::vector<real3> wt_n = download(ops.d_wall_triangle_normals(), size_t(nwt));
        double n_err = 0.0;
        for (int c = 0; c < nwt; ++c) {
            assert(wt_sheet[size_t(c)] == wt_expect[size_t(c)]);
            const int3 a = wt_ids[size_t(c)], b = P.tris[size_t(wt_expect[size_t(c)])];
            assert(a.x == b.x && a.y == b.y && a.z == b.z);
            const V3 n = normal_of(P, wt_expect[size_t(c)]);
            n_err = std::max(n_err, (V3(double(wt_n[size_t(c)].x), double(wt_n[size_t(c)].y), double(wt_n[size_t(c)].z)) - n).norm());
        }
        const std::vector<double>& wn = ops.wall_normals();
        assert(wn.size() == 3 * size_t(nw));
        for (int f = 0; f < nw; ++f) {
            const V3 n = normal_of(P, P.walls[size_t(f)].triangle);
            n_err = std::max(n_err, (V3(wn[3 * size_t(f)], wn[3 * size_t(f) + 1], wn[3 * size_t(f) + 2]) - n).norm());
        }
        std::vector<uint8_t> iface_expect(size_t(nf), 0);
        for (int t : wt_expect) {
            const int3 id = P.tris[size_t(t)];
            for (int v : {id.x, id.y, id.z})
                if (v < nf && !P.known[size_t(v)]) iface_expect[size_t(v)] = 1;
        }
        const std::vector<uint8_t> iface = download(ops.d_interface(), size_t(nf));
        const int n_iface = int(std::count(iface_expect.begin(), iface_expect.end(), 1));
        assert(iface == iface_expect);
        assert(ops.n_interface() == n_iface);
        std::printf("(a) %d walls on %d wall triangles of 20; normals within %.3e (tolerance 1e-14); interface set %d of %d free "
                    "vertices, mask exact\n", nw, nwt, n_err, n_iface, nf);
        assert(n_err <= 1e-14);

        // (b) N on a random velocity of every vertex
        std::vector<double3> v(static_cast<size_t>(nv));
        for (double3& u : v) u = make_double3(um1(rng), um1(rng), um1(rng));
        cs::DeviceArray<double3> d_v;
        d_v.upload(v);
        std::vector<double> Nv(static_cast<size_t>(nw));
        ops.apply_N(d_v.data(), Nv.data());
        double n_ref_max = 0.0, n_diff = 0.0;
        std::vector<double> Nv_ref(static_cast<size_t>(nw));
        for (int f = 0; f < nw; ++f) {
            const couple::Wall& w = P.walls[size_t(f)];
            const int3 id = P.tris[size_t(w.triangle)];
            const V3 s = w.b[0] * d3(v[size_t(id.x)]) + w.b[1] * d3(v[size_t(id.y)]) + w.b[2] * d3(v[size_t(id.z)]);
            Nv_ref[size_t(f)] = normal_of(P, w.triangle).dot(s);
            n_ref_max = std::max(n_ref_max, std::fabs(Nv_ref[size_t(f)]));
            n_diff = std::max(n_diff, std::fabs(Nv[size_t(f)] - Nv_ref[size_t(f)]));
        }
        std::printf("(b) N: max |N v - host| = %.3e, max |N v| = %.3e, relative %.3e (tolerance 1e-12)\n", n_diff, n_ref_max,
                    n_diff / n_ref_max);
        assert(n_diff <= 1e-12 * n_ref_max);

        // (c) N^T on a random J
        std::vector<double> J(static_cast<size_t>(nw));
        for (double& j : J) j = um1(rng);
        cs::DeviceArray<double3> d_nt(static_cast<size_t>(nf));
        ops.apply_NT(J.data(), d_nt.data());
        const std::vector<double3> NT = download(d_nt.data(), size_t(nf));
        std::vector<V3> NT_ref(size_t(nf), V3::Zero());
        for (int f = 0; f < nw; ++f) {
            const couple::Wall& w = P.walls[size_t(f)];
            const int3 id = P.tris[size_t(w.triangle)];
            const int vv[3] = {id.x, id.y, id.z};
            for (int j = 0; j < 3; ++j)
                if (vv[j] < nf && !P.known[size_t(vv[j])]) NT_ref[size_t(vv[j])] += w.b[j] * J[size_t(f)] * normal_of(P, w.triangle);
        }
        double t_max = 0.0, t_diff = 0.0;
        for (int i = 0; i < nf; ++i) {
            t_max = std::max(t_max, NT_ref[size_t(i)].norm());
            t_diff = std::max(t_diff, (d3(NT[size_t(i)]) - NT_ref[size_t(i)]).norm());
            if (!iface_expect[size_t(i)]) assert(NT[size_t(i)].x == 0.0 && NT[size_t(i)].y == 0.0 && NT[size_t(i)].z == 0.0);
        }
        std::printf("(c) N^T: max |N^T J - host| = %.3e, max |N^T J| = %.3e, relative %.3e (tolerance 1e-12); 0 off the interface "
                    "set\n", t_diff, t_max, t_diff / t_max);
        assert(t_diff <= 1e-12 * t_max);

        // (d) adjointness on v supported on the interface set
        std::vector<double3> v_i(size_t(nv), make_double3(0, 0, 0));
        for (int i = 0; i < nf; ++i)
            if (iface_expect[size_t(i)]) v_i[size_t(i)] = v[size_t(i)];
        d_v.upload(v_i);
        ops.apply_N(d_v.data(), Nv.data());
        double lhs = 0.0, rhs = 0.0, nv2 = 0.0, j2 = 0.0;
        for (int f = 0; f < nw; ++f) {
            lhs += Nv[size_t(f)] * J[size_t(f)];
            nv2 += Nv[size_t(f)] * Nv[size_t(f)];
            j2 += J[size_t(f)] * J[size_t(f)];
        }
        for (int i = 0; i < nf; ++i) rhs += d3(v_i[size_t(i)]).dot(d3(NT[size_t(i)]));
        const double adj = std::fabs(lhs - rhs) / (std::sqrt(nv2) * std::sqrt(j2));
        std::printf("(d) <N v, J> = %.15e, <v, N^T J> = %.15e: relative %.3e (tolerance 1e-12)\n", lhs, rhs, adj);
        assert(adj <= 1e-12);

        // (e) K_t and g_t against a host assembly
        std::vector<double> beta(static_cast<size_t>(nw)), nu_hat(static_cast<size_t>(nw));
        for (int f = 0; f < nw; ++f) {
            beta[size_t(f)] = 1e-4 * (0.1 + u01(rng));
            nu_hat[size_t(f)] = um1(rng);
        }
        ops.assemble_K(beta.data());
        ops.assemble_g(nu_hat.data());
        const std::vector<real> K = download(ops.d_K(), 6 * size_t(nwt));
        const std::vector<real> g = download(ops.d_g(), 3 * size_t(nwt));
        double k_diff = 0.0, k_max = 0.0, g_diff = 0.0, g_max = 0.0;
        for (int c = 0; c < nwt; ++c) {
            Eigen::Matrix3d Kr = Eigen::Matrix3d::Zero();
            V3 gr = V3::Zero();
            for (int f = 0; f < nw; ++f) {
                const couple::Wall& w = P.walls[size_t(f)];
                if (w.triangle != wt_expect[size_t(c)]) continue;
                const V3 b(w.b[0], w.b[1], w.b[2]);
                Kr += beta[size_t(f)] * b * b.transpose();
                gr += beta[size_t(f)] * nu_hat[size_t(f)] * b;
            }
            const double ks[6] = {Kr(0, 0), Kr(0, 1), Kr(0, 2), Kr(1, 1), Kr(1, 2), Kr(2, 2)};
            for (int e = 0; e < 6; ++e) {
                k_diff = std::max(k_diff, std::fabs(double(K[6 * size_t(c) + size_t(e)]) - ks[e]));
                k_max = std::max(k_max, std::fabs(ks[e]));
            }
            for (int e = 0; e < 3; ++e) {
                g_diff = std::max(g_diff, std::fabs(double(g[3 * size_t(c) + size_t(e)]) - gr[e]));
                g_max = std::max(g_max, std::fabs(gr[e]));
            }
        }
        std::printf("(e) K_t: max error %.3e of max %.3e (relative %.3e); g_t: %.3e of %.3e (relative %.3e); tolerance 1e-12\n", k_diff,
                    k_max, k_diff / k_max, g_diff, g_max, g_diff / g_max);
        assert(k_diff <= 1e-12 * k_max && g_diff <= 1e-12 * g_max);

        // (f) a second build of the same walls: the same bits
        {
            couple::WallOps ops2(nv, nf, P.tris);
            ops2.build(P.walls.data(), nw, D.x.data(), D.known.data());
            d_v.upload(v);
            std::vector<double> a(static_cast<size_t>(nw)), b(static_cast<size_t>(nw));
            ops.apply_N(d_v.data(), a.data());
            ops2.apply_N(d_v.data(), b.data());
            assert(std::memcmp(a.data(), b.data(), sizeof(double) * a.size()) == 0);
            cs::DeviceArray<double3> d_nt2(static_cast<size_t>(nf));
            ops2.apply_NT(J.data(), d_nt2.data());
            const std::vector<double3> NT2 = download(d_nt2.data(), size_t(nf));
            assert(std::memcmp(NT.data(), NT2.data(), sizeof(double3) * NT.size()) == 0);
            ops2.assemble_K(beta.data());
            ops2.assemble_g(nu_hat.data());
            assert(download(ops2.d_K(), 6 * size_t(nwt)) == K);
            assert(download(ops2.d_g(), 3 * size_t(nwt)) == g);
            std::printf("(f) a second build of the same walls: N, N^T, K_t, g_t bitwise equal\n");
        }

        // (f) the CSRs in canonical order: every vertex row is its (wall, slot) pairs by ascending wall, every triangle row its walls
        {
            const couple::WallOps::Csr vc = ops.vertex_csr(), tc = ops.triangle_csr();
            assert(vc.rows == nf && tc.rows == 20);
            const std::vector<int> vptr = download(vc.ptr, size_t(nf) + 1), tptr = download(tc.ptr, size_t(21));
            const std::vector<int> vwall = download(vc.wall, size_t(vptr[size_t(nf)])), twall = download(tc.wall, size_t(tptr[20]));
            const std::vector<unsigned char> vslot = download(vc.slot, size_t(vptr[size_t(nf)]));
            int rows_with_several = 0;
            for (int v = 0; v < nf; ++v) {
                std::vector<std::pair<int, int>> expect;   // (wall, slot), walls ascending
                if (iface_expect[size_t(v)])
                    for (int f = 0; f < nw; ++f) {
                        const int3 id = P.tris[size_t(P.walls[size_t(f)].triangle)];
                        const int vv[3] = {id.x, id.y, id.z};
                        for (int j = 0; j < 3; ++j)
                            if (vv[j] == v) expect.push_back({f, j});
                    }
                assert(vptr[size_t(v) + 1] - vptr[size_t(v)] == int(expect.size()));
                for (size_t k = 0; k < expect.size(); ++k) {
                    const size_t e = size_t(vptr[size_t(v)]) + k;
                    assert(vwall[e] == expect[k].first && int(vslot[e]) == expect[k].second);
                }
                rows_with_several += expect.size() > 1 ? 1 : 0;
            }
            for (int t = 0; t < 20; ++t) {
                std::vector<int> expect;
                for (int f = 0; f < nw; ++f)
                    if (P.walls[size_t(f)].triangle == t) expect.push_back(f);
                assert(tptr[size_t(t) + 1] - tptr[size_t(t)] == int(expect.size()));
                for (size_t k = 0; k < expect.size(); ++k) assert(twall[size_t(tptr[size_t(t)]) + k] == expect[k]);
            }
            std::printf("(f) the CSRs: %d vertex rows (%d with several walls) and 20 triangle rows, each the host's incidence by "
                        "ascending wall\n", nf, rows_with_several);
        }

        // (g) a bad triangle index; no walls
        {
            std::vector<couple::Wall> bad = P.walls;
            bad[5].triangle = 20;
            bool threw = false;
            try {
                ops.build(bad.data(), nw, D.x.data(), D.known.data());
            } catch (const std::invalid_argument& e) {
                threw = true;
                std::printf("(g) refused: %s\n", e.what());
            }
            assert(threw);
            assert(ops.n_walls() == 0 && ops.n_wall_triangles() == 0 && ops.n_interface() == 0);
            ops.build(nullptr, 0, D.x.data(), D.known.data());
            ops.apply_NT(nullptr, d_nt.data());
            const std::vector<double3> zero = download(d_nt.data(), size_t(nf));
            for (const double3& z : zero) assert(z.x == 0.0 && z.y == 0.0 && z.z == 0.0);
            std::printf("(g) without walls: N^T J = 0 on every free vertex\n");
        }
        std::printf("test_couple_operators: PASS\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_operators: exception: %s\n", e.what());
        return 1;
    }
}
