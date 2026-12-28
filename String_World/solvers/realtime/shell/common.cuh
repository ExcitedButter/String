#pragma once
// GPU storage shared by the shell, collision and linear-solve kernels.
// Coordinates, local operators, reductions and line searches use binary64.
#include "gpu/scene_buffers.cuh"
#include "solver/stepper.h"
#include "core/cuda_check.h"
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <fstream>
#include <algorithm>

namespace rt {
using namespace cs;
static_assert(sizeof(real) == 8);
using V = real3;
using Clock = std::chrono::steady_clock;
using Tick = Clock::time_point;
inline double ms(Tick start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
inline int blocks(int n, int size = 128) {
    return (n + size - 1) / size;
}
using Bits = unsigned long long;
constexpr int WIDTH = 32, TILE = WIDTH * WIDTH, MAX_NB = 64;
constexpr int CAP = 32768;
#define DEV __device__ __forceinline__
#define CHECK CS_CUDA_CHECK
template <class T> using Array = cs::DeviceArray<T>;
DEV V zero() {
    return make_real3(0., 0., 0.);
}
DEV double at(V x, int c) {
    return c == 0 ? x.x : (c == 1 ? x.y : x.z);
}
DEV double norm2(V v) {
    return dot(v, v);
}
DEV double warp_sum(double x) {
    for (int i = 16; i; i >>= 1)
        x += __shfl_xor_sync(0xffffffff, x, i);
    return x;
}
// Split each assembled coefficient into two exact base-2 digits, with a
// double tail for tiny terms. Arrival order cannot affect the digit sums.
struct Wide {
    // Each low digit is bounded by 2^44. Even a full normal and
    // friction list at one entry cannot overflow its signed sum.
    Bits hi, lo;
    double tail;
    DEV void accumulate(double x, int *error) {
        if (!isfinite(x) || fabs(x) >= 0x1p21) {
            atomicExch(error, 20);
            return;
        }
        double a = nearbyint(x * 0x1p41);
        double r = x - a * 0x1p-41;
        double b = nearbyint(r * 0x1p86);
        double y = r - b * 0x1p-86;
        if (a != 0.) {
            Bits v = Bits((long long)a);
            Bits old = atomicAdd(&hi, v);
            if (((old ^ (old + v)) & (v ^ (old + v))) >> 63) atomicExch(error, 21);
        }
        if (b != 0.) atomicAdd(&lo, Bits((long long)b));
        if (y != 0.) atomicAdd(&tail, y);
    }
    DEV double extract() const {
        return double((long long)hi) * 0x1p-41 + (double((long long)lo) * 0x1p-86 + tail);
    }
};
struct Matrix {
    int nb, group, n;
    double *a, *inv, *p, *partial;
    Bits *links;
    int *held;
    V *g, *step;
    Wide *hess;
    Wide *grad;
    int *error;
#ifdef COUPLED_SHELL
    const double *added = nullptr, *forcing = nullptr;
#endif
    DEV void add_g(int i, V q) const {
#pragma unroll
        for (int r = 0; r < 3; r++)
            grad[3 * i + r].accumulate(at(q, r), error);
    }
    DEV void add_h(double *p, double x) const { hess[p - a].accumulate(x, error); }
    DEV int index(int i, int j) const {
        return ((i / group) * nb + j / group) * TILE + 3 * (i % group) * WIDTH + 3 * (j % group);
    }
    DEV void outer(int i, int j, V u, V v, double k) const {
        if (i >= n || j >= n || held[i] || held[j]) return;
        double *q = a + index(i, j);
#pragma unroll
        for (int x = 0; x < 3; x++) {
#pragma unroll
            for (int y = 0; y < 3; y++)
                add_h(q + x * WIDTH + y, k * at(u, x) * at(v, y));
        }
    }
};
struct Report {
    int inner, its, halves, unconverged, failed, done;
    int kept, hits, candidates, removed, pt, ee, ph;
    int outer, continued, complete, retry;
    double alpha, amin, sum, beta, dx2, p2, norm, maxResidual, lastE, mu;
};
struct State {
    V *prev, *v, *anchor, *x, *target, *pred;
    int *held;
    const double *mass, *thick;
    int n, nv;
    double h, mu, epsV, delta, lsTol, vtol, rtol, eps, alpha_min;
    int inner_max, outer_max, Kmin, pcg_max;
    Report *out;
    double radial_weight, predictor, anticipation;
    int refine_toi;

    DEV double penalty() const { return out->mu; }
    DEV bool free(int i) const { return i < n && !held[i]; }
};
struct LinSys {
    Array<double> a, inv, p, partial;
    Array<V> g, step;
    Array<Bits> links;
    Array<Wide> hess, grad;
    Matrix m;
#ifdef COUPLED_SHELL
    Array<double> dense, rhs, left, right;
#endif
    void init(int n, int group, int *mask);
    void start(State st, cudaStream_t stream = 0);
    void solve(State st, cudaStream_t stream = 0);
};
struct Near {
    int4 v;
    int type;
    int a, b;
    double xi, friction;
};
struct Constraint {
    Near pair;
    V w;
    V norm;
    double d, lambda, slack;
    int decay;
};
struct Friction {
    Near pair;
    V w, n;
    double f;
};
struct Contact {
    Constraint *c;
    Friction *fr;
    int *size, *fr_size;
    DEV int idx(int4 t, int j) const { return j == 0 ? t.x : j == 1 ? t.y : j == 2 ? t.z : t.w; }
    DEV int count(const Near &p) const { return p.type == 2 ? 1 : 4; }
    DEV double weight(V w, int j) const { return j == 0 ? w.x : j == 1 ? w.y : j == 2 ? w.z : -(w.x + w.y + w.z); }
    DEV V rel(const Near &p, V w, const V *pos, const V *ref) const {
        V u = zero();
        for (int j = 0; j < count(p); j++) {
            int i = idx(p.v, j);
            u = u + weight(w, j) * (pos[i] - ref[i]);
        }
        return u;
    }
};
struct Detector {
    Detector() = default;
    Detector(const Detector &) = delete;
    Detector &operator=(const Detector &) = delete;
    struct Impl;
    Impl *d = nullptr;
    Contact c;
    void init(const Scene &scene, SceneBuffers &sb);
    void begin(State st);
    void linearize(State st, Matrix m, cudaStream_t stream = 0);
    void update(State st, cudaStream_t stream = 0);
    void sweep(State st, int mode, cudaStream_t stream = 0);
    void finish(State st);
    ~Detector();
};
} // namespace rt
