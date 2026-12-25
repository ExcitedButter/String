// bending.cu - discrete-shell bending, Gauss-Newton form (math spec §3.7). The dihedral angle
// and its gradient follow Codim-IPC's DIHEDRAL_ANGLE.h as distilled in libuipc's
// dihedral_angle.h: hinge (a, b, c, d) with mid-edge b-c and opposite vertices a and d.
// Plastic bending (MS §3.7b) lives at the end of the file: the state, the return-map kernels
// and the per-face curvature tensors of the tensor representation.
#include "fem/bending.cuh"
#include <Eigen/Geometry>
#include "core/cuda_check.h"
#include "core/log.h"

#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cs {

namespace {

constexpr int kBlock = 256;
inline unsigned grid_for(int n) { return unsigned(std::max(1, (n + kBlock - 1) / kBlock)); }

__device__ __forceinline__ real3 cross3(const real3& u, const real3& v) {
    return make_real3(u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x);
}
__device__ __forceinline__ real dot3(const real3& u, const real3& v) { return u.x * v.x + u.y * v.y + u.z * v.z; }
__device__ __forceinline__ real3 scale3(const real3& u, real s) { return make_real3(u.x * s, u.y * s, u.z * s); }
__device__ __forceinline__ real3 sub3(const real3& u, const real3& v) { return make_real3(u.x - v.x, u.y - v.y, u.z - v.z); }
__device__ __forceinline__ real3 add3(const real3& u, const real3& v) { return make_real3(u.x + v.x, u.y + v.y, u.z + v.z); }

// Signed dihedral angle of the hinge (a, b, c, d): 0 when flat, sign by the side d bends to.
__device__ __forceinline__ real dihedral(const real3& a, const real3& b, const real3& c, const real3& d) {
    const real3 n1 = cross3(sub3(b, a), sub3(c, a));
    const real3 n2 = cross3(sub3(c, d), sub3(b, d));
    const real den = sqrt(dot3(n1, n1) * dot3(n2, n2));
    real cs = den > real(0) ? dot3(n1, n2) / den : real(1);
    cs = fmin(real(1), fmax(real(-1), cs));
    real th = acos(cs);
    if (dot3(cross3(n2, n1), sub3(b, c)) < real(0)) th = -th;
    return th;
}

// grad theta with respect to a, b, c, d.
__device__ __forceinline__ void dihedral_gradient(const real3& a, const real3& b, const real3& c, const real3& d,
                                                  real3* g) {
    const real3 e0 = sub3(c, b), e1 = sub3(a, b), e2 = sub3(d, b), e3 = sub3(a, c), e4 = sub3(d, c);
    const real3 n1 = cross3(e0, e1), n2 = cross3(e2, e0);
    const real n1s = fmax(dot3(n1, n1), real(1e-300)), n2s = fmax(dot3(n2, n2), real(1e-300));
    const real e0n = fmax(sqrt(dot3(e0, e0)), real(1e-150));
    g[0] = scale3(n1, -e0n / n1s);
    g[1] = add3(scale3(n1, -dot3(e0, e3) / (e0n * n1s)), scale3(n2, -dot3(e0, e4) / (e0n * n2s)));
    g[2] = add3(scale3(n1, dot3(e0, e1) / (e0n * n1s)), scale3(n2, dot3(e0, e2) / (e0n * n2s)));
    g[3] = scale3(n2, -e0n / n2s);
}

__global__ void k_cache(int n, const int4* __restrict__ idx, const real3* __restrict__ x, real* __restrict__ theta,
                        real3* __restrict__ grad) {
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    const int4 id = idx[h];
    const real3 a = x[id.x], b = x[id.y], c = x[id.z], d = x[id.w];
    theta[h] = dihedral(a, b, c, d);
    dihedral_gradient(a, b, c, d, grad + 4 * h);
}

__global__ void k_energy(int n, const int4* __restrict__ idx, const real* __restrict__ coeff,
                         const real* __restrict__ ref, const real3* __restrict__ x, double* __restrict__ out) {
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    const int4 id = idx[h];
    const double dth = double(dihedral(x[id.x], x[id.y], x[id.z], x[id.w])) - double(ref[h]);
    out[h] = 0.5 * double(coeff[h]) * dth * dth;   // c_h/2 (theta - ref)^2 = k_b |e|/h (..)^2
}

// pass 1 of the SpMV: s_h = c_h sum_w grad_{h,w} . p_w over free w
__global__ void k_sigma(const int* __restrict__ skip, int n, int n_free, const int4* __restrict__ idx, const real3* __restrict__ grad,
                        const real* __restrict__ coeff, const real3* __restrict__ p, real* __restrict__ sigma) {
    if (skip != nullptr && *skip) return;
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    const int4 id = idx[h];
    const int v[4] = {id.x, id.y, id.z, id.w};
    real s = real(0);
    for (int k = 0; k < 4; ++k)
        if (v[k] < n_free) s += dot3(grad[4 * h + k], p[v[k]]);
    sigma[h] = coeff[h] * s;
}

// gradient scalar: s_h = c_h (theta_h - ref_h)
__global__ void k_grad_scalar(int n, const real* __restrict__ theta, const real* __restrict__ ref,
                              const real* __restrict__ coeff, real* __restrict__ sigma) {
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    sigma[h] = coeff[h] * (theta[h] - ref[h]);
}

// pass 2: y_v += h2 sum_{k in row v} sigma[hinge(k)] grad[hinge(k), slot(k)]
__global__ void k_gather(const int* __restrict__ skip, int n_free, real h2, const int* __restrict__ ptr, const int* __restrict__ hinge,
                         const unsigned char* __restrict__ slot, const real3* __restrict__ grad,
                         const real* __restrict__ sigma, real3* __restrict__ y) {
    if (skip != nullptr && *skip) return;
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_free) return;
    const int b = ptr[v], e = ptr[v + 1];
    if (b == e) return;
    double ax = 0.0, ay = 0.0, az = 0.0;
    for (int k = b; k < e; ++k) {
        const int h = hinge[k];
        const double s = double(sigma[h]) * double(h2);
        const real3 g = grad[4 * h + slot[k]];
        ax += s * double(g.x);
        ay += s * double(g.y);
        az += s * double(g.z);
    }
    y[v] = add3(y[v], make_real3(real(ax), real(ay), real(az)));
}

__global__ void k_diag(int n_free, real h2, const int* __restrict__ ptr, const int* __restrict__ hinge,
                       const unsigned char* __restrict__ slot, const real3* __restrict__ grad,
                       const real* __restrict__ coeff, real* __restrict__ diag) {
    const int v = blockIdx.x * blockDim.x + threadIdx.x;
    if (v >= n_free) return;
    const int b = ptr[v], e = ptr[v + 1];
    if (b == e) return;
    double m[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    for (int k = b; k < e; ++k) {
        const int h = hinge[k];
        const double c = double(coeff[h]) * double(h2);
        const real3 g = grad[4 * h + slot[k]];
        const double gg[3] = {double(g.x), double(g.y), double(g.z)};
        for (int r = 0; r < 3; ++r)
            for (int cc = 0; cc < 3; ++cc) m[3 * r + cc] += c * gg[r] * gg[cc];
    }
    for (int i = 0; i < 9; ++i) diag[9 * v + i] += real(m[i]);
}

__global__ void k_reduce_sum(int n, const double* __restrict__ in, double* __restrict__ out) {
    // single block, fixed order: n is the hinge count of a cloth mesh (thousands to millions),
    // one thread walks a fixed stride and a shared tree folds the 256 partials
    __shared__ double sh[kBlock];
    double acc = 0.0;
    for (int i = threadIdx.x; i < n; i += kBlock) acc += in[i];
    sh[threadIdx.x] = acc;
    __syncthreads();
    for (int w = kBlock / 2; w > 0; w >>= 1) {
        if (threadIdx.x < w) sh[threadIdx.x] += sh[threadIdx.x + w];
        __syncthreads();
    }
    if (threadIdx.x == 0) *out = sh[0];
}

// ---- plasticity (MS §3.7b) ---------------------------------------------------------------
// Scalar representation: the 1D return map per hinge on the committed positions. The yield
// function is Y = |theta_ela| - (theta_Y + H alpha) with theta_ela = theta - rest - theta_p; past
// yield the plastic angle moves by Y / (1 + H) toward theta_ela and the hardening variable grows by
// the same amount. yield_theta < 0 marks an elastic hinge (no plastic material).
__global__ void k_plastic_scalar(int n, const int4* __restrict__ idx, const real3* __restrict__ x,
                                 const real* __restrict__ rest, const real* __restrict__ yield_theta,
                                 const real* __restrict__ hard, real* __restrict__ theta_p, real* __restrict__ alpha,
                                 real* __restrict__ ref, int* __restrict__ count) {
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    const real ty = yield_theta[h];
    if (ty < real(0)) return;
    const int4 id = idx[h];
    const real th = dihedral(x[id.x], x[id.y], x[id.z], x[id.w]);
    real tp = theta_p[h], al = alpha[h];
    const real ela = th - rest[h] - tp;
    const real H = hard[h];
    const real Y = fabs(ela) - (ty + H * al);
    if (Y <= real(0)) return;
    const real dg = Y / (real(1) + H);
    tp += (ela > real(0)) ? dg : -dg;
    al += dg;
    theta_p[h] = tp;
    alpha[h] = al;
    ref[h] = rest[h] + tp;
    atomicAdd(count, 1);   // an integer count: exact in any order
}

// Tensor representation, pass 1: the elastic angle of every hinge at the committed positions.
__global__ void k_hinge_ela(int n, const int4* __restrict__ idx, const real3* __restrict__ x, const real* __restrict__ ref,
                            real* __restrict__ ela) {
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    const int4 id = idx[h];
    ela[h] = dihedral(x[id.x], x[id.y], x[id.z], x[id.w]) - ref[h];
}

// Pass 2: per face, the elastic curvature tensor from its hinges' elastic angles through the
// discrete shape operator A_T = sum_e (s_e theta_e |e| / (2 A_T)) n_e n_e^T (the weights g hold
// s_e |e| / (2 A_T) (n_x^2, n_x n_y, n_y^2) per edge; s_e orients the hinge's angle to the face
// normal; a boundary edge contributes nothing), then the return map along the principal elastic
// curvature of largest magnitude, kappa_1 with direction c: Y = |kappa_1| - (kappa_Y + H alpha);
// past yield kappa_p += sign(kappa_1) Y / (1 + H) c c^T and alpha += Y / (1 + H).
__global__ void k_face_return(int nf, const int* __restrict__ face_hinge, const real* __restrict__ face_g,
                              const real* __restrict__ ela, const real* __restrict__ face_yield,
                              const real* __restrict__ face_hard, real* __restrict__ kappa_p, real* __restrict__ alpha,
                              int* __restrict__ count) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= nf) return;
    real a = real(0), b = real(0), c = real(0);   // elastic tensor [[a, b], [b, c]]
    for (int k = 0; k < 3; ++k) {
        const int h = face_hinge[3 * f + k];
        if (h < 0) continue;
        const real t = ela[h];
        a += face_g[9 * f + 3 * k + 0] * t;
        b += face_g[9 * f + 3 * k + 1] * t;
        c += face_g[9 * f + 3 * k + 2] * t;
    }
    // eigenpair of largest magnitude
    const real m = real(0.5) * (a + c), dl = real(0.5) * (a - c), r = sqrt(dl * dl + b * b);
    const real l1 = m + r, l2 = m - r;
    const real lam = (fabs(l1) >= fabs(l2)) ? l1 : l2;
    const real al = alpha[f];
    const real H = face_hard[f];
    const real Y = fabs(lam) - (face_yield[f] + H * al);
    if (Y <= real(0)) return;
    real vx = b, vy = lam - a;                   // (A - lam I) v = 0, first row
    const real wx = lam - c, wy = b;             // second row
    if (wx * wx + wy * wy > vx * vx + vy * vy) { vx = wx; vy = wy; }
    const real nv = sqrt(vx * vx + vy * vy);
    if (nv > real(0)) { vx /= nv; vy /= nv; } else { vx = real(1); vy = real(0); }   // isotropic: any direction
    const real dg = Y / (real(1) + H);
    const real s = (lam > real(0)) ? dg : -dg;
    kappa_p[3 * f + 0] += s * vx * vx;
    kappa_p[3 * f + 1] += s * vx * vy;
    kappa_p[3 * f + 2] += s * vy * vy;
    alpha[f] = al + dg;
    atomicAdd(count, 1);
}

// Pass 3: each plastic hinge's angle is the projection of its two faces' tensors, theta_p =
// sum_T w_T . (kappa_11, kappa_12, kappa_22)_T with the per-face weights of IS §6.4b (the
// linearised dihedral angle of the quadratic surface with that curvature, hinge sign included).
__global__ void k_hinge_project(int n, const int2* __restrict__ hinge_face, const real* __restrict__ hinge_w,
                                const real* __restrict__ kappa_p, const real* __restrict__ rest,
                                real* __restrict__ theta_p, real* __restrict__ ref) {
    const int h = blockIdx.x * blockDim.x + threadIdx.x;
    if (h >= n) return;
    const int2 fc = hinge_face[h];
    if (fc.x < 0) return;
    const real* w = hinge_w + 6 * h;
    const real* kb = kappa_p + 3 * fc.x;
    const real* kf = kappa_p + 3 * fc.y;
    const real tp = w[0] * kb[0] + w[1] * kb[1] + w[2] * kb[2] + w[3] * kf[0] + w[4] * kf[1] + w[5] * kf[2];
    theta_p[h] = tp;
    ref[h] = rest[h] + tp;
}

// Host replica of dihedral(), the same formula in double (rest angles, orientation signs).
double host_dihedral(const Vec3& A, const Vec3& B, const Vec3& C, const Vec3& D) {
    const Vec3 n1 = (B - A).cross(C - A), n2 = (C - D).cross(B - D);
    double cs = n1.dot(n2) / std::sqrt(n1.squaredNorm() * n2.squaredNorm());
    cs = std::min(1.0, std::max(-1.0, cs));
    double th = std::acos(cs);
    if (n2.cross(n1).dot(B - C) < 0.0) th = -th;
    return th;
}

}  // namespace

struct BendingSystem::Impl {
    int n = 0, n_free = 0;
    DeviceArray<int4> idx;
    DeviceArray<real> coeff, rest, ref, theta, sigma;   // ref = rest + theta_p; == rest without plasticity
    DeviceArray<real3> grad;                     // 4 per hinge
    DeviceArray<int> vh_ptr, vh_hinge;
    DeviceArray<unsigned char> vh_slot;
    DeviceArray<double> scratch;
    std::vector<int> hinge_verts;                // host copy of idx, 4 per hinge (tools)

    // plasticity (MS §3.7b)
    enum class Rep { None, Scalar, Tensor };
    Rep rep = Rep::None;
    int n_plastic_hinges = 0;
    std::vector<real> h_rest;                    // host copy of rest, for set_plastic_state (scalar)
    DeviceArray<real> theta_p, alpha_h;          // per hinge (scalar: state; tensor: theta_p derived)
    DeviceArray<real> yield_theta, hard_h;       // scalar: per hinge, yield_theta < 0 = elastic hinge
    DeviceArray<int> yielded;                    // one counter
    int last_yielded_count = 0;
    // tensor representation
    int nf = 0;                                  // plastic faces
    std::vector<int> face_verts;                 // 3 per face, global ids
    DeviceArray<int> face_hinge;                 // 3 per face, -1 = boundary edge / no hinge
    DeviceArray<real> face_g;                    // 9 per face: estimator weights per edge
    DeviceArray<real> face_kappa, face_alpha;    // 3 and 1 per face: the state
    DeviceArray<real> face_yield, face_hard;     // kappa_Y and H per face
    DeviceArray<int2> hinge_face;                // per hinge, (-1, -1) for non-plastic hinges
    DeviceArray<real> hinge_w;                   // 6 per hinge: projection weights (face b, face f)
    DeviceArray<real> ela;                       // scratch, per hinge

    explicit Impl(const Scene& scene) : n_free(scene.n_free) {
        // Hinges from each cloth body's triangles (its surf_tris are all of them, MS §4.1).
        std::vector<int4> hidx;
        std::vector<real> hcoeff, hrest;
        // plastic data gathered alongside
        std::vector<real> hyield, hhard;                 // scalar, per hinge
        std::vector<int2> hface;                         // tensor, per hinge
        std::vector<real> hw;                            // tensor, 6 per hinge
        std::vector<int> fhinge;                         // tensor, 3 per face
        std::vector<real> fg, fyield, fhard;             // tensor, 9 / 1 / 1 per face
        std::vector<int> face_slot(scene.surf_tris.size(), -1);   // global tri -> plastic face
        int orientation_conflicts = 0;
        for (size_t b = 0; b < scene.bodies.size(); ++b) {
            const BodyInfo& bi = scene.bodies[b];
            if (bi.kind != BodyKind::Deformable || bi.material_id < 0) continue;
            const MaterialDesc& mat = scene.materials[size_t(bi.material_id)];
            if (!is_cloth_model(mat.model) || mat.k_bend <= 0.0) continue;
            const PlasticDesc& pl = mat.plastic;
            const Rep body_rep = !pl.enable ? Rep::None : (pl.representation == "tensor" ? Rep::Tensor : Rep::Scalar);
            if (body_rep != Rep::None) {
                if (rep != Rep::None && rep != body_rep)
                    throw std::runtime_error("BendingSystem: body '" + bi.name + "' uses the " + pl.representation +
                                             " plastic representation while another body uses the other one; one "
                                             "scene takes one representation");
                rep = body_rep;
            }
            const double kappa_y = pl.enable ? 2.0 * pl.yield_strain / (pl.thickness ? *pl.thickness : mat.thickness) : 0.0;
            // edge (lo, hi) -> up to two (triangle index, opposite vertex)
            std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> edge_faces;
            for (size_t f = 0; f < scene.surf_tris.size(); ++f) {
                if (scene.surf_tri_body[f] != int(b)) continue;
                const auto& t = scene.surf_tris[f];
                for (int k = 0; k < 3; ++k) {
                    int u = t[size_t(k)], w = t[size_t((k + 1) % 3)], o = t[size_t((k + 2) % 3)];
                    if (u > w) std::swap(u, w);
                    edge_faces[{u, w}].push_back({int(f), o});
                }
                if (body_rep == Rep::Tensor) {   // every triangle of a tensor body is a plastic face
                    face_slot[f] = int(fyield.size());
                    for (int k = 0; k < 3; ++k) face_verts.push_back(t[size_t(k)]);
                    for (int k = 0; k < 3; ++k) fhinge.push_back(-1);
                    for (int k = 0; k < 9; ++k) fg.push_back(real(0));
                    fyield.push_back(real(kappa_y));
                    fhard.push_back(real(pl.hardening));
                }
            }
            // The 2D rest frame of a plastic face: origin p0, in-plane axes t1 (along p0->p1) and
            // t2 = N x t1 with N the winding normal; the curvature tensors live in it.
            auto face_frame = [&](int f, Vec3& p0, Vec3& t1, Vec3& t2, Vec3& N) {
                const auto& t = scene.surf_tris[size_t(f)];
                p0 = scene.x0.col(t[0]);
                const Vec3 p1 = scene.x0.col(t[1]), p2 = scene.x0.col(t[2]);
                t1 = (p1 - p0).normalized();
                N = (p1 - p0).cross(p2 - p0).normalized();
                t2 = N.cross(t1);
            };
            auto to2d = [&](const Vec3& p, const Vec3& p0, const Vec3& t1, const Vec3& t2) {
                return Eigen::Vector2d((p - p0).dot(t1), (p - p0).dot(t2));
            };
            for (const auto& [edge, faces] : edge_faces) {
                if (faces.size() != 2) continue;   // boundary edge (or non-manifold): no hinge
                const int a = faces[0].second, bb = edge.first, c = edge.second, d = faces[1].second;
                if (scene.is_prescribed[size_t(a)] && scene.is_prescribed[size_t(bb)] && scene.is_prescribed[size_t(c)] &&
                    scene.is_prescribed[size_t(d)])
                    continue;  // no free DOF: constant energy
                const Vec3 A = scene.x0.col(a), B = scene.x0.col(bb), C = scene.x0.col(c), D = scene.x0.col(d);
                const double len = (C - B).norm();
                const double area1 = 0.5 * ((B - A).cross(C - A)).norm();
                const double area2 = 0.5 * ((C - D).cross(B - D)).norm();
                const double hbar = (area1 + area2) / (3.0 * len);
                if (!(len > 0.0) || !(hbar > 0.0)) continue;
                const int h = int(hidx.size());
                hidx.push_back(make_int4(a, bb, c, d));
                hcoeff.push_back(real(2.0 * mat.k_bend * len / hbar));
                hrest.push_back(real(host_dihedral(A, B, C, D)));   // rest angle with the kernel's formula
                // ---- plastic data of this hinge ----
                if (body_rep == Rep::None) {
                    hyield.push_back(real(-1));
                    hhard.push_back(real(0));
                    hface.push_back(make_int2(-1, -1));
                    for (int k = 0; k < 6; ++k) hw.push_back(real(0));
                    continue;
                }
                ++n_plastic_hinges;
                // Yield angle: a cylindrical fold of curvature kappa aligned with the hinge opens it by
                // kappa (A_1 + A_2) / |e| (the two faces' secant slopes meet at half their altitudes), so
                // theta_Y = kappa_Y (A_1 + A_2) / |e|.
                const double ell = (area1 + area2) / len;
                hyield.push_back(real(body_rep == Rep::Scalar ? kappa_y * ell : -1.0));
                hhard.push_back(real(pl.hardening));
                if (body_rep == Rep::Scalar) {
                    hface.push_back(make_int2(-1, -1));
                    for (int k = 0; k < 6; ++k) hw.push_back(real(0));
                    continue;
                }
                // Tensor representation. Orientation sign s_e: the kernel's angle grows when a moves
                // along -n1 (n1 = normal of (a, b, c) in hinge order, grad theta_a = -|e| n1 / |n1|^2),
                // so s_e = -sign(n1 . N_b) makes s_e theta positive when the apexes move toward the
                // faces' winding normals ("valley" seen from the normal side). The d side must agree.
                const int fb = faces[0].first, ff = faces[1].first;
                Vec3 p0b, t1b, t2b, Nb, p0f, t1f, t2f, Nf;
                face_frame(fb, p0b, t1b, t2b, Nb);
                face_frame(ff, p0f, t1f, t2f, Nf);
                const Vec3 n1 = (B - A).cross(C - A), n2 = (D - B).cross(C - B);
                const double sa = -(n1.dot(Nb) < 0 ? -1.0 : 1.0), sd = -(n2.dot(Nf) < 0 ? -1.0 : 1.0);
                if (sa != sd) ++orientation_conflicts;
                const double s_e = sa;
                hface.push_back(make_int2(face_slot[size_t(fb)], face_slot[size_t(ff)]));
                // projection weights per face: W = sym((o - u)(o - w)^T) / (2 h_T), stored as
                // s_e (W11, 2 W12, W22) so that theta = w . (k11, k12, k22)
                const int apex[2] = {a, d};
                const int fidx[2] = {fb, ff};
                const Vec3* P0[2] = {&p0b, &p0f};
                const Vec3* T1[2] = {&t1b, &t1f};
                const Vec3* T2[2] = {&t2b, &t2f};
                const double areaT[2] = {area1, area2};
                for (int side = 0; side < 2; ++side) {
                    const Eigen::Vector2d u = to2d(B, *P0[side], *T1[side], *T2[side]);
                    const Eigen::Vector2d w = to2d(C, *P0[side], *T1[side], *T2[side]);
                    const Eigen::Vector2d o = to2d(scene.x0.col(apex[side]), *P0[side], *T1[side], *T2[side]);
                    const double hT = 2.0 * areaT[side] / len;
                    const Eigen::Matrix2d M = (o - u) * (o - w).transpose() / (2.0 * hT);
                    const Eigen::Matrix2d W = 0.5 * (M + M.transpose());
                    hw.push_back(real(s_e * W(0, 0)));
                    hw.push_back(real(s_e * 2.0 * W(0, 1)));
                    hw.push_back(real(s_e * W(1, 1)));
                    // estimator weights of this edge in face `side`: s_e |e| / (2 A_T) (n_x^2, n_x n_y, n_y^2)
                    const Eigen::Vector2d ev = w - u;
                    const Eigen::Vector2d nrm(ev.y() / len, -ev.x() / len);
                    const int fs = face_slot[size_t(fidx[side])];
                    const auto& tri = scene.surf_tris[size_t(fidx[side])];
                    int slot = -1;
                    for (int k = 0; k < 3; ++k) {
                        const int tu = tri[size_t(k)], tw = tri[size_t((k + 1) % 3)];
                        if ((tu == bb && tw == c) || (tu == c && tw == bb)) slot = k;
                    }
                    if (slot < 0) throw std::runtime_error("BendingSystem: hinge edge not found in its face (internal)");
                    fhinge[size_t(3 * fs + slot)] = h;
                    const double gsc = s_e * len / (2.0 * areaT[side]);
                    fg[size_t(9 * fs + 3 * slot + 0)] = real(gsc * nrm.x() * nrm.x());
                    fg[size_t(9 * fs + 3 * slot + 1)] = real(gsc * nrm.x() * nrm.y());
                    fg[size_t(9 * fs + 3 * slot + 2)] = real(gsc * nrm.y() * nrm.y());
                }
            }
        }
        n = int(hidx.size());
        if (n == 0) return;
        idx.upload(hidx);
        coeff.upload(hcoeff);
        rest.upload(hrest);
        ref.upload(hrest);
        h_rest = hrest;
        hinge_verts.resize(size_t(4) * n);
        for (int h = 0; h < n; ++h) {
            hinge_verts[size_t(4 * h) + 0] = hidx[size_t(h)].x;
            hinge_verts[size_t(4 * h) + 1] = hidx[size_t(h)].y;
            hinge_verts[size_t(4 * h) + 2] = hidx[size_t(h)].z;
            hinge_verts[size_t(4 * h) + 3] = hidx[size_t(h)].w;
        }
        theta.resize(size_t(n));
        sigma.resize(size_t(n));
        grad.resize(size_t(4) * n);
        // vertex -> hinge incidence over free vertices, counting sort in hinge order
        std::vector<int> ptr(size_t(n_free) + 1, 0);
        for (const int4& h : hidx) {
            const int v[4] = {h.x, h.y, h.z, h.w};
            for (int k = 0; k < 4; ++k)
                if (v[k] < n_free) ++ptr[size_t(v[k]) + 1];
        }
        for (int i = 0; i < n_free; ++i) ptr[size_t(i) + 1] += ptr[i];
        std::vector<int> fill(ptr.begin(), ptr.end() - 1);
        std::vector<int> hh;
        std::vector<unsigned char> hs;
        hh.resize(static_cast<size_t>(ptr[n_free]));
        hs.resize(static_cast<size_t>(ptr[n_free]));
        for (int h = 0; h < n; ++h) {
            const int v[4] = {hidx[h].x, hidx[h].y, hidx[h].z, hidx[h].w};
            for (int k = 0; k < 4; ++k)
                if (v[k] < n_free) {
                    const int pos = fill[v[k]]++;
                    hh[size_t(pos)] = h;
                    hs[size_t(pos)] = (unsigned char)k;
                }
        }
        vh_ptr.upload(ptr);
        vh_hinge.upload(hh);
        vh_slot.upload(hs);
        scratch.resize(size_t(n) + 1);
        log().info("BendingSystem: {} hinges over {} free vertices", n, n_free);
        if (rep == Rep::None) return;
        // ---- plastic state ----
        theta_p.resize(size_t(n));
        theta_p.zero();
        yielded.resize(1);
        yielded.zero();
        if (rep == Rep::Scalar) {
            alpha_h.resize(size_t(n));
            alpha_h.zero();
            yield_theta.upload(hyield);
            hard_h.upload(hhard);
            log().info("BendingSystem: plastic bending (scalar), {} plastic hinges", n_plastic_hinges);
        } else {
            nf = int(fyield.size());
            face_hinge.upload(fhinge);
            face_g.upload(fg);
            face_yield.upload(fyield);
            face_hard.upload(fhard);
            face_kappa.resize(size_t(3) * nf);
            face_kappa.zero();
            face_alpha.resize(size_t(nf));
            face_alpha.zero();
            hinge_face.upload(hface);
            hinge_w.upload(hw);
            ela.resize(size_t(n));
            log().info("BendingSystem: plastic bending (tensor), {} plastic hinges over {} faces", n_plastic_hinges, nf);
            if (orientation_conflicts)
                log().warn("BendingSystem: {} hinges join faces of opposite winding; the tensor representation needs a "
                           "consistently oriented mesh (the face normals decide the fold sign)", orientation_conflicts);
        }
    }
};

BendingSystem::BendingSystem(const Scene& scene) : impl_(new Impl(scene)) {}
BendingSystem::~BendingSystem() { delete impl_; }
int BendingSystem::n_hinges() const { return impl_->n; }

void BendingSystem::cache(const real3* x) {
    Impl& I = *impl_;
    if (!I.n) return;
    k_cache<<<grid_for(I.n), kBlock>>>(I.n, I.idx.data(), x, I.theta.data(), I.grad.data());
    CS_CUDA_KERNEL_CHECK();
}

void BendingSystem::energy_to(const real3* x, double* d_out) {
    Impl& I = *impl_;
    if (!I.n) {
        k_reduce_sum<<<1, kBlock>>>(0, nullptr, d_out);
        CS_CUDA_KERNEL_CHECK();
        return;
    }
    k_energy<<<grid_for(I.n), kBlock>>>(I.n, I.idx.data(), I.coeff.data(), I.ref.data(), x, I.scratch.data());
    CS_CUDA_KERNEL_CHECK();
    k_reduce_sum<<<1, kBlock>>>(I.n, I.scratch.data(), d_out);
    CS_CUDA_KERNEL_CHECK();
}

double BendingSystem::energy(const real3* x, real h2) {
    Impl& I = *impl_;
    if (!I.n) return 0.0;
    k_energy<<<grid_for(I.n), kBlock>>>(I.n, I.idx.data(), I.coeff.data(), I.ref.data(), x, I.scratch.data());
    CS_CUDA_KERNEL_CHECK();
    k_reduce_sum<<<1, kBlock>>>(I.n, I.scratch.data(), I.scratch.data() + I.n);
    CS_CUDA_KERNEL_CHECK();
    double e = 0.0;
    CS_CUDA_CHECK(cudaMemcpy(&e, I.scratch.data() + I.n, sizeof(double), cudaMemcpyDeviceToHost));
    return double(h2) * e;
}

void BendingSystem::add_gradient(real h2, real3* G) {
    Impl& I = *impl_;
    if (!I.n || !I.n_free) return;
    k_grad_scalar<<<grid_for(I.n), kBlock>>>(I.n, I.theta.data(), I.ref.data(), I.coeff.data(), I.sigma.data());
    CS_CUDA_KERNEL_CHECK();
    k_gather<<<grid_for(I.n_free), kBlock>>>(nullptr, I.n_free, h2, I.vh_ptr.data(), I.vh_hinge.data(), I.vh_slot.data(),
                                             I.grad.data(), I.sigma.data(), G);
    CS_CUDA_KERNEL_CHECK();
}

BendingSpmvView BendingSystem::spmv_view(real h2) const {
    const Impl& I = *impl_;
    BendingSpmvView v;
    v.n = I.n; v.n_free = I.n_free; v.h2 = h2;
    v.idx = I.idx.data(); v.grad = I.grad.data(); v.coeff = I.coeff.data();
    v.sigma = const_cast<real*>(I.sigma.data());
    v.vh_ptr = I.vh_ptr.data(); v.vh_hinge = I.vh_hinge.data(); v.vh_slot = I.vh_slot.data();
    return v;
}

void BendingSystem::spmv_add(real h2, const real3* p, real3* y, cudaStream_t stream, const int* skip) const {
    Impl& I = *impl_;
    if (!I.n || !I.n_free) return;
    k_sigma<<<grid_for(I.n), kBlock, 0, stream>>>(skip, I.n, I.n_free, I.idx.data(), I.grad.data(), I.coeff.data(), p, I.sigma.data());
    CS_CUDA_KERNEL_CHECK();
    k_gather<<<grid_for(I.n_free), kBlock, 0, stream>>>(skip, I.n_free, h2, I.vh_ptr.data(), I.vh_hinge.data(), I.vh_slot.data(),
                                             I.grad.data(), I.sigma.data(), y);
    CS_CUDA_KERNEL_CHECK();
}

void BendingSystem::add_diagonal_blocks(real h2, real* diag9) const {
    Impl& I = *impl_;
    if (!I.n || !I.n_free) return;
    k_diag<<<grid_for(I.n_free), kBlock>>>(I.n_free, h2, I.vh_ptr.data(), I.vh_hinge.data(), I.vh_slot.data(),
                                           I.grad.data(), I.coeff.data(), diag9);
    CS_CUDA_KERNEL_CHECK();
}

// ---- plasticity -----------------------------------------------------------------------------
bool BendingSystem::plastic() const { return impl_->rep != Impl::Rep::None; }
int BendingSystem::last_yielded() const { return impl_->last_yielded_count; }

void BendingSystem::plastic_update(const real3* x) {
    Impl& I = *impl_;
    if (I.rep == Impl::Rep::None || !I.n) return;
    I.yielded.zero();
    if (I.rep == Impl::Rep::Scalar) {
        k_plastic_scalar<<<grid_for(I.n), kBlock>>>(I.n, I.idx.data(), x, I.rest.data(), I.yield_theta.data(), I.hard_h.data(),
                                                    I.theta_p.data(), I.alpha_h.data(), I.ref.data(), I.yielded.data());
        CS_CUDA_KERNEL_CHECK();
    } else {
        k_hinge_ela<<<grid_for(I.n), kBlock>>>(I.n, I.idx.data(), x, I.ref.data(), I.ela.data());
        CS_CUDA_KERNEL_CHECK();
        k_face_return<<<grid_for(I.nf), kBlock>>>(I.nf, I.face_hinge.data(), I.face_g.data(), I.ela.data(), I.face_yield.data(),
                                                  I.face_hard.data(), I.face_kappa.data(), I.face_alpha.data(), I.yielded.data());
        CS_CUDA_KERNEL_CHECK();
        k_hinge_project<<<grid_for(I.n), kBlock>>>(I.n, I.hinge_face.data(), I.hinge_w.data(), I.face_kappa.data(), I.rest.data(),
                                                   I.theta_p.data(), I.ref.data());
        CS_CUDA_KERNEL_CHECK();
    }
    CS_CUDA_CHECK(cudaMemcpy(&I.last_yielded_count, I.yielded.data(), sizeof(int), cudaMemcpyDeviceToHost));
}

int BendingSystem::plastic_state_rows() const {
    const Impl& I = *impl_;
    return I.rep == Impl::Rep::None ? 0 : (I.rep == Impl::Rep::Scalar ? I.n : I.nf);
}
int BendingSystem::plastic_state_cols() const {
    const Impl& I = *impl_;
    return I.rep == Impl::Rep::None ? 0 : (I.rep == Impl::Rep::Scalar ? 2 : 4);
}

void BendingSystem::plastic_state(std::vector<double>& flat) const {
    const Impl& I = *impl_;
    flat.clear();
    if (I.rep == Impl::Rep::None) return;
    if (I.rep == Impl::Rep::Scalar) {
        std::vector<real> tp, al;
        I.theta_p.download(tp);
        I.alpha_h.download(al);
        flat.resize(size_t(2) * I.n);
        for (int h = 0; h < I.n; ++h) {
            flat[size_t(2 * h) + 0] = double(tp[size_t(h)]);
            flat[size_t(2 * h) + 1] = double(al[size_t(h)]);
        }
    } else {
        std::vector<real> kp, al;
        I.face_kappa.download(kp);
        I.face_alpha.download(al);
        flat.resize(size_t(4) * I.nf);
        for (int f = 0; f < I.nf; ++f) {
            for (int k = 0; k < 3; ++k) flat[size_t(4 * f) + size_t(k)] = double(kp[size_t(3 * f) + size_t(k)]);
            flat[size_t(4 * f) + 3] = double(al[size_t(f)]);
        }
    }
}

void BendingSystem::set_plastic_state(const std::vector<double>& flat, int rows, int cols) {
    Impl& I = *impl_;
    if (I.rep == Impl::Rep::None) throw std::runtime_error("BendingSystem::set_plastic_state: the scene has no plastic material");
    if (rows != plastic_state_rows() || cols != plastic_state_cols() || flat.size() != size_t(rows) * size_t(cols))
        throw std::runtime_error("BendingSystem::set_plastic_state: expected a [" + std::to_string(plastic_state_rows()) + ", " +
                                 std::to_string(plastic_state_cols()) + "] state, got [" + std::to_string(rows) + ", " +
                                 std::to_string(cols) + "]");
    if (I.rep == Impl::Rep::Scalar) {
        std::vector<real> tp(size_t(I.n)), al(size_t(I.n)), rf(size_t(I.n));
        for (int h = 0; h < I.n; ++h) {
            tp[size_t(h)] = real(flat[size_t(2 * h) + 0]);
            al[size_t(h)] = real(flat[size_t(2 * h) + 1]);
            rf[size_t(h)] = I.h_rest[size_t(h)] + tp[size_t(h)];
        }
        I.theta_p.upload(tp);
        I.alpha_h.upload(al);
        I.ref.upload(rf);
    } else {
        std::vector<real> kp(size_t(3) * I.nf), al(size_t(I.nf));
        for (int f = 0; f < I.nf; ++f) {
            for (int k = 0; k < 3; ++k) kp[size_t(3 * f) + size_t(k)] = real(flat[size_t(4 * f) + size_t(k)]);
            al[size_t(f)] = real(flat[size_t(4 * f) + 3]);
        }
        I.face_kappa.upload(kp);
        I.face_alpha.upload(al);
        k_hinge_project<<<grid_for(I.n), kBlock>>>(I.n, I.hinge_face.data(), I.hinge_w.data(), I.face_kappa.data(), I.rest.data(),
                                                   I.theta_p.data(), I.ref.data());
        CS_CUDA_KERNEL_CHECK();
    }
}

const std::vector<int>& BendingSystem::hinge_vertices() const { return impl_->hinge_verts; }
const std::vector<int>& BendingSystem::plastic_face_vertices() const { return impl_->face_verts; }

}  // namespace cs
