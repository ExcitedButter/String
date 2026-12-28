#pragma once
#include "grid.cuh"
#include <cufft.h>
namespace mac {
constexpr int G = 128, GH = G / 2 + 1;
static __global__ void symbol(cufftDoubleComplex *v) {
    int i = id();
    if (i >= GH * G * G) return;
    auto cost = [](int j) { return 2. * cospi(2. * j / G); };
    double x = 6. - cost(i % GH) - cost(i / GH % G) - cost(i / (G * GH));
    v[i] = {i ? 1. / (G * G * G * x) : 0., 0.};
}
struct Green {
    Buffer<double> val{G * G * G};
    Green() {
        Buffer<cufftDoubleComplex> w(G * G * GH);
        symbol<<<nb(G * G * GH), 256>>>(w.data);
        cufftHandle h;
        if (cufftPlan3d(&h, G, G, G, CUFFT_Z2D) != CUFFT_SUCCESS) throw std::runtime_error("3D Green plan failed");
        auto result = cufftExecZ2D(h, w.data, val.data);
        cufftDestroy(h);
        if (result != CUFFT_SUCCESS) throw std::runtime_error("3D Green inverse failed");
    }
};
// Inverse stencil of the fine uniform lattice. Mirror the source about the no-flow floor.
// Used to precondition the actual box projection, never as its final pressure.
MAC_DEV static double gh(const double *g, int3 a, int3 b, bool far) {
    int x = abs(a.x - b.x), y = abs(a.y - b.y), z = abs(a.z - b.z);
    double r2 = x * x + y * y + z * z;
    if (far) return .07957747154594767 * rsqrt(r2);
    return g[x + G * (y + G * z)] - r2 / (6. * G * G * G);
}
MAC_DEV static double dipole(const double *g, int3 l, int3 h, int3 m, int3 k) {
    int x = abs(l.x + h.x - m.x - k.x), y = abs(l.y + h.y - m.y - k.y), z = abs(l.z + h.z - m.z - k.z);
    bool far = max(x, max(y, z)) > G / 2;
    return (gh(g, l, m, far) + gh(g, h, k, far)) - (gh(g, l, k, far) + gh(g, h, m, far));
}
static __global__ void make_capacity(const double *g, int ns, int n, const Boundary *f, int ld, double *e,
                                     double *z, const double *beta, const couple::Wall *wall) {
    int t = id();
    if (t >= ld * ld) return;
    int i = t % ld, j = t / ld;
    double a = 0.;
    if (i < n && j < n) {
        auto u = f[i], v = f[j];
        auto h = u.hi, k = v.hi, l = plus(h, u.axis, -1), m = plus(k, v.axis, -1);
        a = dipole(g, l, h, m, k);
        m.z = 7 - m.z;
        k.z = 7 - k.z;
        a += dipole(g, l, h, m, k);
        if (i < ns && beta) a *= 1. - mf * wall[i].tau * wall[i].tau / beta[i];
        if (i >= ns && j >= ns) a -= u.orientation * v.orientation / (n - ns);
    }
    e[t] = a;
    z[t] = (i == j);
}
static __global__ void add_id(int n, double *x) {
    int i = id();
    if (i < n) x[i + i * n] += 1.;
}
static __global__ void symmetrize(int n, double *x) {
    int i = id();
    if (i >= n * n) return;
    int j = i / n + (i % n) * n;
    if (i < j) x[i] = x[j] = .5 * (x[i] + x[j]);
}
struct Capacity {

    Buffer<double> z{M * M}, r{M * M}, tmp{M * M};
    int ld;
    void factor(cublasHandle_t h, Green &g, FaceSet &faces, const double *beta = nullptr) {
        int n = ld = (faces.total() + 15) / 16 * 16;
        make_capacity<<<nb(n * n), 256>>>(g.val.data, faces.ns, faces.total(), faces.bc.data, n, r.data, z.data,
                                          beta, faces.wall.data);
        double one = 1., zero = 0.;
        // Factorized Neumann sum: H <- H (I + R), R <- R^2.
        int it = beta ? 10 : 12;
        for (int i = 0; i < it; i++) {
            if (i < it - 1)
                MAC_CK(cublasDgemm(h, CUBLAS_OP_N, CUBLAS_OP_N, n, n, n, &one, r.data, n, r.data, n, &zero,
                                   tmp.data, n));
            add_id<<<nb(n), 256>>>(n, r.data);
            MAC_CK(cublasDgemm(h, CUBLAS_OP_N, CUBLAS_OP_N, n, n, n, &one, z.data, n, r.data, n, &zero,
                               product.data, n));
            std::swap(z.data, product.data);
            std::swap(r.data, tmp.data);
        }
        if (!beta) symmetrize<<<nb(n * n), 256>>>(n, z.data);
    }
    Buffer<double> product{M * M};
};
} // namespace mac
