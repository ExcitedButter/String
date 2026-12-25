#pragma once
// fem_test_scene.cuh - hand-built SceneBuffers and BsrPattern for the FEM unit tests.
//
// SceneBuffers::upload and BsrPattern::build are owned by other modules and are not linked
// here, so these helpers fill the DeviceArrays the elasticity kernels read (implementation
// spec 4.2 / 4.3) directly:
//   scene : tet, DmInv, volume, tet_material, materials, vt_* CSR, mass
//   BSR   : row_ptr, col_idx, diag_slot, slot_mirror, upper_slot, contrib_*
// Everything is built on the host in double and uploaded once.
#ifndef CS_TEST_FEM_TEST_SCENE_CUH
#define CS_TEST_FEM_TEST_SCENE_CUH

#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <fem/fem.cuh>
#include <gpu/scene_buffers.cuh>
#include <linsys/bsr.cuh>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <set>
#include <vector>

namespace cstest {

// --------------------------------------------------------------------------------------------
// Host mesh
// --------------------------------------------------------------------------------------------
struct HostMesh {
    std::vector<Eigen::Vector3d> X;        // rest positions, n_vertices
    std::vector<Eigen::Vector3d> x;        // deformed positions, n_vertices
    std::vector<std::array<int, 4>> tets;  // global vertex ids
    std::vector<int> tet_material;
    std::vector<cs::MaterialParams> materials;
    std::vector<double> mass;  // n_vertices, 0 for prescribed
    int n_free = 0;

    int n_vertices() const { return static_cast<int>(X.size()); }
    int n_tets() const { return static_cast<int>(tets.size()); }

    // Dm = [X1-X0, X2-X0, X3-X0] of tet e.
    Eigen::Matrix3d Dm(int e) const
    {
        const std::array<int, 4>& t = tets[e];
        Eigen::Matrix3d M;
        M.col(0) = X[t[1]] - X[t[0]];
        M.col(1) = X[t[2]] - X[t[0]];
        M.col(2) = X[t[3]] - X[t[0]];
        return M;
    }
    Eigen::Matrix3d DmInv(int e) const { return Dm(e).inverse(); }
    double volume(int e) const { return std::fabs(Dm(e).determinant()) / 6.0; }

    // Ds and F of tet e at positions p.
    Eigen::Matrix3d F(int e, const std::vector<Eigen::Vector3d>& p) const
    {
        const std::array<int, 4>& t = tets[e];
        Eigen::Matrix3d Ds;
        Ds.col(0) = p[t[1]] - p[t[0]];
        Ds.col(1) = p[t[2]] - p[t[0]];
        Ds.col(2) = p[t[3]] - p[t[0]];
        return Ds * DmInv(e);
    }
    // Shape gradient a_a (MS 3.1).
    Eigen::Vector3d shape_gradient(int e, int a) const
    {
        const Eigen::Matrix3d Mi = DmInv(e);
        if (a == 0) return -(Mi.row(0) + Mi.row(1) + Mi.row(2)).transpose();
        return Mi.row(a - 1).transpose();
    }
};

// --------------------------------------------------------------------------------------------
// Scene upload (only the arrays the elasticity kernels read)
// --------------------------------------------------------------------------------------------
inline void upload_scene(const HostMesh& m, cs::SceneBuffers& sb)
{
    const int nv = m.n_vertices(), nt = m.n_tets();
    sb.n_vertices = nv;
    sb.n_free = m.n_free;
    sb.n_body_vertices = nv;
    sb.n_tets = nt;
    sb.n_materials = static_cast<int>(m.materials.size());

    std::vector<int4> tet(nt);
    std::vector<cs::real> dminv(9 * nt), vol(nt);
    for (int e = 0; e < nt; ++e) {
        tet[e] = make_int4(m.tets[e][0], m.tets[e][1], m.tets[e][2], m.tets[e][3]);
        const Eigen::Matrix3d Mi = m.DmInv(e);
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) dminv[9 * e + 3 * c + r] = static_cast<cs::real>(Mi(r, c));
        vol[e] = static_cast<cs::real>(m.volume(e));
    }
    sb.tet.upload(tet);
    sb.DmInv.upload(dminv);
    sb.volume.upload(vol);
    sb.tet_material.upload(m.tet_material);
    sb.materials.upload(m.materials);

    std::vector<cs::real> mass(nv);
    for (int v = 0; v < nv; ++v) mass[v] = static_cast<cs::real>(m.mass[v]);
    sb.mass.upload(mass);

    // vertex -> incident tets CSR over the FREE vertices (counting sort; the fill walks the
    // tets in ascending order, so each row ends up ordered by (tet, slot)).
    std::vector<int> ptr(m.n_free + 1, 0);
    for (int e = 0; e < nt; ++e)
        for (int a = 0; a < 4; ++a) {
            const int v = m.tets[e][a];
            if (v >= 0 && v < m.n_free) ptr[v + 1]++;
        }
    for (int v = 0; v < m.n_free; ++v) ptr[v + 1] += ptr[v];
    std::vector<int> vt_tet(ptr[m.n_free]), vt_slot(ptr[m.n_free]), cursor(ptr.begin(), ptr.end() - 1);
    for (int e = 0; e < nt; ++e)
        for (int a = 0; a < 4; ++a) {
            const int v = m.tets[e][a];
            if (v < 0 || v >= m.n_free) continue;   // -1 = a shell's empty fourth slot
            vt_tet[cursor[v]] = e;
            vt_slot[cursor[v]] = a;
            ++cursor[v];
        }
    sb.vt_ptr.upload(ptr);
    sb.vt_tet.upload(vt_tet);
    sb.vt_slot.upload(vt_slot);
}

inline void upload_positions(const std::vector<Eigen::Vector3d>& p, cs::DeviceArray<cs::real3>& d)
{
    std::vector<cs::real3> h(p.size());
    for (std::size_t i = 0; i < p.size(); ++i)
        h[i] = cs::make_real3(static_cast<cs::real>(p[i].x()), static_cast<cs::real>(p[i].y()),
                              static_cast<cs::real>(p[i].z()));
    d.upload(h);
}

// --------------------------------------------------------------------------------------------
// BSR pattern (implementation spec 4.3): vertex-vertex adjacency over the free vertices from
// the tet list, both triangles + diagonal stored, rows and columns ascending. The elasticity
// gather map lists the (tet, a, b) contributions of every UPPER slot, ordered by (tet, a, b).
// --------------------------------------------------------------------------------------------
struct HostPattern {
    int n_rows = 0, n_blocks = 0, n_upper = 0;
    std::vector<int> row_ptr, col_idx, diag_slot, slot_mirror, upper_slot, contrib_ptr, contrib_tet;
    std::vector<unsigned char> contrib_ab;

    // col_idx is ascending inside a row, so a slot lookup is a binary search.
    int slot_of(int row, int col) const
    {
        const std::vector<int>::const_iterator b = col_idx.begin() + row_ptr[row];
        const std::vector<int>::const_iterator e = col_idx.begin() + row_ptr[row + 1];
        const std::vector<int>::const_iterator it = std::lower_bound(b, e, col);
        if (it == e || *it != col) return -1;
        return static_cast<int>(it - col_idx.begin());
    }
};

inline HostPattern build_pattern(const HostMesh& m)
{
    HostPattern p;
    p.n_rows = m.n_free;
    const int nt = m.n_tets();

    // (row, col) of every vertex pair of every tet, both triangles, plus the diagonal.
    std::vector<std::pair<int, int>> rc;
    rc.reserve(static_cast<std::size_t>(nt) * 16 + m.n_free);
    for (int v = 0; v < m.n_free; ++v) rc.push_back({v, v});
    // (row, col, tet, a*4+b) of every upper contribution.
    std::vector<std::array<int, 4>> contrib;
    contrib.reserve(static_cast<std::size_t>(nt) * 10);
    for (int e = 0; e < nt; ++e)
        for (int a = 0; a < 4; ++a) {
            const int va = m.tets[e][a];
            if (va >= m.n_free) continue;
            for (int b = 0; b < 4; ++b) {
                const int vb = m.tets[e][b];
                if (vb >= m.n_free) continue;
                rc.push_back({va, vb});
                if (vb >= va) contrib.push_back({va, vb, e, a * 4 + b});
            }
        }
    std::sort(rc.begin(), rc.end());
    rc.erase(std::unique(rc.begin(), rc.end()), rc.end());

    p.row_ptr.assign(m.n_free + 1, 0);
    p.col_idx.reserve(rc.size());
    for (const std::pair<int, int>& e : rc) {
        p.row_ptr[e.first + 1]++;
        p.col_idx.push_back(e.second);
    }
    for (int v = 0; v < m.n_free; ++v) p.row_ptr[v + 1] += p.row_ptr[v];
    p.n_blocks = static_cast<int>(p.col_idx.size());

    p.diag_slot.assign(m.n_free, -1);
    p.slot_mirror.assign(p.n_blocks, -1);
    for (int v = 0; v < m.n_free; ++v)
        for (int s = p.row_ptr[v]; s < p.row_ptr[v + 1]; ++s) {
            const int c = p.col_idx[s];
            if (c == v) p.diag_slot[v] = s;
            p.slot_mirror[s] = p.slot_of(c, v);
        }

    // upper slots in ascending slot order; contributions ordered by (tet, a, b)
    std::sort(contrib.begin(), contrib.end());
    p.contrib_ptr.push_back(0);
    std::size_t k = 0;
    for (int v = 0; v < m.n_free; ++v)
        for (int s = p.row_ptr[v]; s < p.row_ptr[v + 1]; ++s) {
            const int c = p.col_idx[s];
            if (c < v) continue;
            p.upper_slot.push_back(s);
            while (k < contrib.size() && contrib[k][0] == v && contrib[k][1] == c) {
                p.contrib_tet.push_back(contrib[k][2]);
                p.contrib_ab.push_back(static_cast<unsigned char>(contrib[k][3]));
                ++k;
            }
            p.contrib_ptr.push_back(static_cast<int>(p.contrib_tet.size()));
        }
    p.n_upper = static_cast<int>(p.upper_slot.size());
    return p;
}

inline void upload_pattern(const HostPattern& hp, cs::BsrPattern& p)
{
    p.n_rows = hp.n_rows;
    p.n_blocks = hp.n_blocks;
    p.n_upper = hp.n_upper;
    p.row_ptr.upload(hp.row_ptr);
    p.col_idx.upload(hp.col_idx);
    p.diag_slot.upload(hp.diag_slot);
    p.slot_mirror.upload(hp.slot_mirror);
    p.upper_slot.upload(hp.upper_slot);
    p.contrib_ptr.upload(hp.contrib_ptr);
    p.contrib_tet.upload(hp.contrib_tet);
    p.contrib_ab.upload(hp.contrib_ab);
    p.h_row_ptr = hp.row_ptr;
    p.h_col_idx = hp.col_idx;
}

// --------------------------------------------------------------------------------------------
// The tiny fixture: 6 vertices, 3 tets, one prescribed vertex, one material per tet.
// Tet 2 has det(Dm) < 0 on purpose (the volume must use |det| and the inversion guard must be
// oriented by sign(det Dm)).
// --------------------------------------------------------------------------------------------
inline HostMesh tiny_mesh(double deform = 0.12)
{
    HostMesh m;
    m.X = {{0.0, 0.0, 0.0},  {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
           {0.0, 0.0, 1.0},  {1.0, 1.0, 1.0}, {1.6, 0.3, 1.2}};
    m.tets = {{0, 1, 2, 3}, {1, 2, 3, 4}, {2, 3, 4, 5}};
    m.tet_material = {0, 1, 2};
    m.n_free = 5;  // vertex 5 is prescribed
    m.mass = {1.0, 2.0, 1.5, 0.75, 3.0, 0.0};

    // 0 = SNH, 1 = NH, 2 = COR (MaterialParams of gpu/scene_buffers.cuh)
    const double mu = 1.4, la = 2.3;
    cs::MaterialParams snh{0, cs::real(mu), cs::real(la), cs::real(la), cs::real(1.0 + mu / la)};
    cs::MaterialParams nh{1, cs::real(mu), cs::real(la), cs::real(la), cs::real(0)};
    cs::MaterialParams cor{2, cs::real(mu), cs::real(la), cs::real(la), cs::real(0)};
    m.materials = {snh, nh, cor};

    // A mild, non-affine deformation: every tet stays far from inversion (NH needs J > 0).
    std::mt19937_64 rng(1234567u);
    std::uniform_real_distribution<double> ud(-1.0, 1.0);
    m.x.resize(m.X.size());
    for (std::size_t i = 0; i < m.X.size(); ++i) {
        const Eigen::Vector3d& X = m.X[i];
        Eigen::Vector3d d(0.10 * X.y() - 0.06 * X.z(), -0.08 * X.x() + 0.05 * X.z(), 0.07 * X.x() - 0.04 * X.y());
        for (int k = 0; k < 3; ++k) d[k] += deform * ud(rng);
        m.x[i] = X + d;
    }
    return m;
}

// --------------------------------------------------------------------------------------------
// Synthetic mesh for the timing runs: a jittered lattice with tets (i, i+1, i+N, i+N*N).
// --------------------------------------------------------------------------------------------
inline HostMesh lattice_mesh(int n_tets, int N = 128, unsigned seed = 99u)
{
    HostMesh m;
    const int nv = n_tets + N * N + 1;
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> jit(-0.15, 0.15);
    m.X.resize(nv);
    m.x.resize(nv);
    for (int i = 0; i < nv; ++i) {
        const double gx = double(i % N), gy = double((i / N) % N), gz = double(i / (N * N));
        m.X[i] = Eigen::Vector3d(gx + jit(rng), gy + jit(rng), gz + jit(rng));
        m.x[i] = m.X[i] + Eigen::Vector3d(0.03 * jit(rng), 0.03 * jit(rng), 0.03 * jit(rng)) +
                 Eigen::Vector3d(0.02 * m.X[i].y(), -0.01 * m.X[i].z(), 0.015 * m.X[i].x());
    }
    m.tets.resize(n_tets);
    for (int e = 0; e < n_tets; ++e) m.tets[e] = {e, e + 1, e + N, e + N * N};
    m.tet_material.assign(n_tets, 0);
    m.n_free = nv;
    m.mass.assign(nv, 1.0);
    const double mu = 1.4, la = 2.3;
    m.materials = {cs::MaterialParams{0, cs::real(mu), cs::real(la), cs::real(la), cs::real(1.0 + mu / la)}};
    return m;
}

}  // namespace cstest

#endif  // CS_TEST_FEM_TEST_SCENE_CUH
