#pragma once
#include "common.cuh"
#include "fem/fem.cuh"
#include "fem/elastic_models.cuh"
#include "fem/bending.cuh"

namespace rt {
DEV void link(Matrix m, int i, int j) {
    if (i < m.n && j < m.n && i / m.group != j / m.group) atomicOr(m.links + i / m.group, 1ull << (j / m.group));
}
DEV double fr_energy(double y, double eps) {
    return y >= eps ? y : eps / 3. + y * y / eps * (1. - y / (3. * eps));
}
DEV double fr_d(double y, double eps) {
    return y >= eps ? 1. / y : (2. * eps - y) / (eps * eps);
}
DEV V tangent(V p, V n) {
    return p - dot(n, p) * n;
}
__global__ void pack_trial(State st, const V *origin, const V *step, V *x, double scale) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < st.n)
        x[i] = origin[i] + scale * step[i];
    else if (i < st.nv)
        x[i] = st.x[i];
}
__global__ void potential(State st, Contact c, const V *x, double decay, double *e) {
    double v = 0.;
    int nn = min(*c.size, CAP), nf = min(*c.fr_size, CAP);
    int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k < st.n && st.free(k)) v += .5 * st.mass[k] * norm2(x[k] - st.pred[k]);
    if (k < nn && c.c[k].decay >= 0) {
        Constraint p = c.c[k];
        double g = p.d + dot(p.norm, c.rel(p.pair, p.w, x, st.anchor)) - p.lambda / st.penalty() - p.slack;
        double coeff = st.penalty() * (p.decay ? pow(decay, p.decay) : 1.);
        v += .5 * coeff * g * g;
    }
    if (k < nf) {
        Friction p = c.fr[k];
        V u = tangent(c.rel(p.pair, p.w, x, st.prev), p.n);
        v += p.f * fr_energy(sqrt(dot(u, u)), st.epsV * st.h);
    }
    v = warp_sum(v);
    if (v != 0. && !(threadIdx.x % 32)) atomicAdd(e, v);
}
__global__ void initialize(State st, V gravity, double predict) {
    int v = blockDim.x * blockIdx.x + threadIdx.x;
    if (v >= st.nv) return;
    if (!v) {
        Report a{};
        a.amin = a.alpha = a.beta = 1.;
        a.mu = st.mu;
        *st.out = a;
    }
    V x = st.prev[v];
    st.anchor[v] = x;
    bool free = st.free(v);
#ifdef COUPLED_SHELL
    st.pred[v] = free ? x + st.h * (st.v[v] + st.h * gravity) : st.target[v];
#else
    st.pred[v] = free ? x + st.h * st.v[v] + (st.h * st.h) * gravity : st.target[v];
#endif
    st.x[v] = free ? x + (st.h * predict) * st.v[v] : st.target[v];
}
__global__ void reset_alpha(State st) {
    st.out->alpha = 1.;
    st.out->dx2 = 0.;
}
__global__ void advance(State st) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    double a = st.out->alpha;
    double dx = 0.;
    if (i < st.nv) {
        V d = st.x[i] - st.anchor[i];
        if (a > st.alpha_min) st.anchor[i] = a == 1. ? st.x[i] : st.anchor[i] + a * d;
        if (i < st.n) dx = norm2(d);
    }
    dx = warp_sum(dx);
    if (threadIdx.x % 32 == 0) atomicAdd(&st.out->dx2, dx);
}
__global__ void finish_step(State st) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < st.nv) {
        V x = st.anchor[i];
        st.v[i] = (1. / st.h) * (x - st.prev[i]);
        st.prev[i] = x;
        if (!isfinite(norm2(x))) atomicExch(&st.out->failed, 12);
    }
}

// Each lane assembles one vertex pair. For the Newton direction, blend
// the IPC friction Hessian with its upper bound (the tangent projector
// times the friction slope). Both use the full energy and gradient in
// the line search. The deck retains 3/4 of the radial correction.
__global__ void contact_blocks(State st, Contact c, Matrix m, double decay, double *e) {
    int k = (blockIdx.x * blockDim.x + threadIdx.x) / 16;
    const int a = threadIdx.x / 4 % 4, b = threadIdx.x % 4;
    int nn = min(*c.size, CAP), nf = min(*c.fr_size, CAP);
    for (; k < nn + nf; k += gridDim.x * blockDim.x / 16) {
        const bool fr = k >= nn;
        Near p;
        V w, n;
        if (!fr) {
            const Constraint &q = c.c[k];
            if (q.decay < 0) continue;
            p = q.pair;
            w = q.w;
            n = q.norm;
        } else {
            const Friction &q = c.fr[k - nn];
            p = q.pair;
            w = q.w;
            n = q.n;
        }
        int nv = c.count(p);
        if (a >= nv || b >= nv) continue;
        int i = c.idx(p.v, a), j = c.idx(p.v, b);
        double f = c.weight(w, a), g = c.weight(w, b);
        double factor = f * g;
        bool diag = a == b;
        bool calc = st.free(i) && st.free(j);
        if (!calc && !(a == 0 && b == 0)) continue;
        V motion = c.rel(p, w, st.x, fr ? st.prev : st.anchor);
        double *h = nullptr;
        if (calc) {
            link(m, i, j);
            h = m.a + m.index(i, j);
        }
        if (!fr) {
            Constraint &q = c.c[k];
            double gap = q.d + dot(n, motion) - q.lambda / st.penalty();
            double scale = st.penalty() * (q.decay ? pow(decay, q.decay) : 1.);
            double rhs = scale * fmin(gap, 0.);
            if (a == 0 && b == 0) {
                q.slack = fmax(0., gap);
                atomicAdd(e, .5 * rhs * fmin(gap, 0.));
            }
            if (calc) {
                if (diag) m.add_g(i, (rhs * f) * n);
#pragma unroll
                for (int l = 0; l < 9; l++)
                    m.add_h(h + 32 * (l / 3) + l % 3, factor * scale * at(n, l / 3) * at(n, l % 3));
            }
        } else {
            const Friction &q = c.fr[k - nn];
            V u = tangent(motion, n);
            double y = sqrt(dot(u, u)), eps = st.epsV * st.h;
            if (a == 0 && b == 0) atomicAdd(e, q.f * fr_energy(y, eps));
            if (calc) {
                double v = q.f * fr_d(y, eps);

                if (diag) m.add_g(i, (f * v) * u);
#pragma unroll
                for (int l = 0; l < 9; l++) {
                    int r = l / 3, z = l % 3;
                    double hij = v * ((r == z ? 1. : 0.) - at(n, r) * at(n, z));
#ifndef COUPLED_SHELL
                    double df = y >= eps ? -v / (y * y) : y > 1.e-25 ? -q.f / (eps * eps * y) : 0.;
                    hij += st.radial_weight * df * at(u, r) * at(u, z);
#endif
                    m.add_h(h + 32 * r + z, factor * hij);
                }
            }
        }
    }
}
__global__ void mass_energy(State st, double *e) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    double v = st.free(i) ? .5 * st.mass[i] * norm2(st.x[i] - st.pred[i]) : 0.;
    v = warp_sum(v);
    if (!(threadIdx.x % 32)) atomicAdd(e, v);
}
} // namespace rt
