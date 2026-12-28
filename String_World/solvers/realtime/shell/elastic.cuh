#pragma once
#include "forces.cuh"
#include <Eigen/Geometry>
namespace rt {
// The pinned solver constructs the rest mesh, volumes and hinges. Use
// its shell SVD, StVK derivatives, projected eigenvalues and element
// blocks directly. Accumulate into the PCG tiles without an intermediate
// tetrahedral BSR assembly.
struct Sheet {
    int nt, nb;
    const int4 *tri, *hinge;
    const double *dm, *vol, *kb, *rest;
    const MaterialParams *material;
    const int *id;
    Sheet(SceneBuffers &sb, BendingSpmvView h, const double *angle)
        : nt(sb.n_tets), nb(h.n), tri(sb.tet.data()), hinge(h.idx), dm(sb.DmInv.data()), vol(sb.volume.data()),
          kb(h.coeff), rest(angle), material(sb.materials.data()), id(sb.tet_material.data()) {}
};
inline void rest_angles(const Scene &s, BendingSpmvView h, Array<double> &angle) {
    std::vector<int4> hinges(h.n);
    CHECK(cudaMemcpy(hinges.data(), h.idx, h.n * sizeof(int4), cudaMemcpyDeviceToHost));
    std::vector<double> ref;
    ref.reserve(h.n);
    for (int4 v : hinges) {
        Vec3 a = s.x0.col(v.x), b = s.x0.col(v.y), c = s.x0.col(v.z), d = s.x0.col(v.w);
        Vec3 t = (b - a).cross(c - a), u = (c - d).cross(b - d);
        double phi = std::acos(std::clamp(t.dot(u) / sqrt(t.squaredNorm() * u.squaredNorm()), -1., 1.));
        ref.push_back(u.cross(t).dot(b - c) < 0. ? -phi : phi);
    }
    angle.upload(ref);
}
DEV double angle_at(V a, V b, V c, V d) {
    V l = cross(b - a, c - a), r = cross(c - d, b - d);
    double den = sqrt(norm2(l) * norm2(r));
    double cs = den > 0. ? dot(l, r) / den : 1.;
    double phi = acos(fmax(-1., fmin(1., cs)));
    return dot(cross(r, l), b - c) < 0. ? -phi : phi;
}
// Signed dihedral and Gauss–Newton bending as in FEM section 3.7.
DEV V angle_grad(int q, V a, V b, V c, V d) {
    V e = c - b, u = cross(e, a - b), v = cross(d - b, e);
    double len = fmax(sqrt(norm2(e)), 1.e-150);
    double l = fmax(norm2(u), 1.e-300), r = fmax(norm2(v), 1.e-300);
    if (q == 0) return (-len / l) * u;
    if (q == 3) return (-len / r) * v;
    V base = q == 1 ? c : b;
    double f = q == 1 ? -1. : 1.;
    return (f * dot(e, a - base) / (len * l)) * u + (f * dot(e, d - base) / (len * r)) * v;
}
DEV int corner(int4 v, int i) {
    return i == 0 ? v.x : i == 1 ? v.y : i == 2 ? v.z : v.w;
}
DEV void deform(const V *x, int4 id, const double *dm, double *U, double *S, double *R) {
    V p = x[id.y] - x[id.x], q = x[id.z] - x[id.x];
    double ds[9] = {p.x, p.y, p.z, q.x, q.y, q.z, 0., 0., 0.}, F[9];
    fem::m3_mul(ds, dm, F);
    fem::shell_svd(F, U, S, R);
}
__global__ void stvk_blocks(State st, Matrix m, Sheet s, double *E) {
    int k = blockIdx.x * blockDim.x + threadIdx.x, t = k / 9;
    if (t >= s.nt) return;
    int a = k % 9 / 3, b = k % 3;
    int4 id = s.tri[t];
    int i = corner(id, a), j = corner(id, b);
    double U[9], S[3], R[9], eig[9], Q[9], dpsi[2];
    auto mp = fem::model_params<double>(s.material[s.id[t]]);
    const double *dm = s.dm + 9 * t;
    double volume = s.vol[t];
    deform(st.x, id, dm, U, S, R);
    if (!a && !b) atomicAdd(E, volume * fem::psi2_sigma(mp, S[0], S[1]));
    if (m.held[i]) return;
    fem::shell_eigen_system(mp, S[0], S[1], eig, Q, dpsi);
    double va[3], vb[3], wa[3], wb[3], aa[9];
    fem::shape_gradient(dm, a, va);
    double f = st.h * st.h * volume;
    if (a == b) {
        double P[9], g[3];
        fem::shell_pk1(U, dpsi, R, P);
        fem::m3_mulvec(P, va, g);
        m.add_g(i, make_real3(f * g[0], f * g[1], f * g[2]));
    }
    if (m.held[j]) return;
    fem::project_eig(eig);
    fem::shape_gradient(dm, b, vb);
    fem::m3_mulvec_t(R, va, wa);
    fem::m3_mulvec_t(R, vb, wb);
    fem::elem_block(U, eig, Q, wa, wb, f, aa);
    link(m, i, j);
    double *dst = m.a + m.index(i, j);
#pragma unroll
    for (int l = 0; l < 9; l++)
        m.add_h(dst + 32 * (l / 3) + l % 3, aa[l]);
}
__global__ void hinge_blocks(State st, Matrix m, Sheet s, double *E) {
    int k = blockIdx.x * blockDim.x + threadIdx.x;
    int t = k / 16;
    if (t >= s.nb) return;
    int4 v = s.hinge[t];
    int r = k / 4 % 4, z = k % 4;
    int i = corner(v, r), j = corner(v, z);
    V a = st.x[v.x], b = st.x[v.y], c = st.x[v.z], d = st.x[v.w];
    double coeff = s.kb[t], scale = st.h * st.h * coeff;
    V g = angle_grad(r, a, b, c, d);
    if (r == z) {
        double q = angle_at(a, b, c, d) - s.rest[t];
        if (!r) atomicAdd(E, .5 * coeff * q * q);
        if (!st.held[i]) m.add_g(i, (q * scale) * g);
    }
    if (!st.held[i] && !st.held[j]) {
        link(m, i, j);
        m.outer(i, j, g, angle_grad(z, a, b, c, d), scale);
    }
}
__global__ void elastic_cost(Sheet s, const V *x, double *e) {
    int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k < s.nt) {
        double U[9], S[3], R[9];
        auto mp = fem::model_params<double>(s.material[s.id[k]]);
        deform(x, s.tri[k], s.dm + 9 * k, U, S, R);
        atomicAdd(e, s.vol[k] * fem::psi2_sigma(mp, S[0], S[1]));
    } else if (k < s.nt + s.nb) {
        k -= s.nt;
        int4 i = s.hinge[k];
        double q = angle_at(x[i.x], x[i.y], x[i.z], x[i.w]) - s.rest[k];
        atomicAdd(e + 1, .5 * s.kb[k] * q * q);
    }
}
} // namespace rt
