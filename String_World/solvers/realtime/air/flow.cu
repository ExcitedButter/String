#include "flow.h"
namespace mac {
struct Sample {
    int i;
    float a;
};
MAC_DEV static Sample pair(const Axis &b, float x, bool normal = false) {
    int c = b.cell[min(b.extent - 1, max(b.origin, __float2int_rd(x)))];
    int l = normal ? c : max(0, min(b.n - 2, c - (x < b.center[c])));
    const float *p = normal ? b.edge : b.center;
    return {l, __saturatef((x - p[l]) / (p[l + 1] - p[l]))};
}
MAC_DEV static float mix(float a, float b, float t) {
    return fmaf(t, b - a, a);
}
MAC_DEV static float gather(Sample x, Sample y, Sample z, const float *q) {
    const float *p = q + slot(x.i, y.i, z.i);
    auto row = [&](int off) { return mix(p[off], p[off + 1], x.a); };
    return mix(mix(row(0), row(L), y.a), mix(row(LZ), row(LZ + L), y.a), z.a);
}
MAC_DEV static float3 interp(Grid g, const float *u, float3 p) {
    auto x = pair(*g.x, p.x), y = pair(*g.y, p.y), z = pair(*g.z, p.z);
    return {gather(pair(*g.x, p.x, true), y, z, u), gather(x, pair(*g.y, p.y, true), z, u + P),
            gather(x, y, pair(*g.z, p.z, true), u + 2 * P)};
}
MAC_DEV static float component(Grid g, const float *u, float3 p, int a) {
    return gather(pair(*g.x, p.x, a == 0), pair(*g.y, p.y, a == 1), pair(*g.z, p.z, a == 2), u + a * P);
}
MAC_DEV static float3 shift(float3 p, float t, float3 v) {
    return {p.x + t * v.x, p.y + t * v.y, p.z + t * v.z};
}
MAC_DEV static float mag(float3 x) {
    return sqrtf(x.x * x.x + x.y * x.y + x.z * x.z);
}
MAC_DEV static bool inside(int3 i) {
    return i.x >= 0 && i.x < 448 && i.y >= 0 && i.y < 256 && i.z >= 4 && i.z < 128;
}
MAC_DEV static int3 voxel(float3 p) {
    return {__float2int_rd(p.x), __float2int_rd(p.y), __float2int_rd(p.z)};
}
// Walk crossings in order; each substep has displacement bounded by half a finest cell.
MAC_DEV static bool clip(Grid g, const unsigned char *mask, float3 p, float3 &q) {
    int3 h = voxel(p), k = voxel(q);
    if (!inside(k) || !inside(h)) return false;
    bool clipped = false;
    // A quadratic particle stencil reaches up to two cells on each axis.
    for (int j = 0; j < 6; j++) {
        float t = 2;
        int a = -1, side = 0, edge = 0;
#pragma unroll
        for (int c = 0; c < 3; c++) {
            int d = comp(k, c) - comp(h, c);
            if (!d) continue;
            int e = comp(h, c) + (d > 0);
            float f = (e - comp(p, c)) / (comp(q, c) - comp(p, c));
            if (f < t) {
                a = c;
                t = f;
                edge = e;
                side = d > 0 ? 1 : -1;
            }
        }
        if (a < 0) return clipped;
        int3 face = side > 0 ? plus(h, a) : h;
        if (mask[sh(local(g, face)) + a * P]) {
            (a == 0 ? q.x : a == 1 ? q.y : q.z) = edge - side * .001f;
            k = voxel(q);
            clipped = true;
        } else
            h = plus(h, a, side);
    }
    return clipped || h.x != k.x || h.y != k.y || h.z != k.z;
}
MAC_DEV static void maxf(float *x, float y) {
    atomicMax(reinterpret_cast<unsigned *>(x), __float_as_uint(y));
}
struct Trace {
    Grid g;
    const float *u;
    const unsigned char *mask;
    GasAudit *counter;
    unsigned *cfl;
};
template <bool PARTICLE> MAC_DEV static bool march(Trace a, float3 &p, float3 u, float dt) {
    float t = fabsf(dt), cfl = 0.f;
    bool ok = true;
    for (int it = 0; t > 0; it++) {
        if (it == 64 || !isfinite(u.x + u.y + u.z)) {
            atomicExch(&a.counter->bad, 1);
            return false;
        }
        float h = fminf(t, .48f / fmaxf(1.e-4f, mag(u)));
        float3 mid = interp(a.g, a.u, shift(p, .5f * copysignf(h, dt), u));
        float norm = mag(mid);
        if (h * norm > .5f) {
            h = .495f / norm;
            mid = interp(a.g, a.u, shift(p, .5f * copysignf(h, dt), u));
            norm = mag(mid);
            h = fminf(h, .5f / fmaxf(norm, 1.e-4f));
        }
        float3 q = shift(p, copysignf(h, dt), mid);
        if (clip(a.g, a.mask, p, q)) {
            if (PARTICLE) return false;
            ok = false;
        }
        cfl = fmaxf(cfl, h * norm);
        p = q;
        t -= h;
        if (t > 0) u = interp(a.g, a.u, p);
    }
    unsigned mask = __activemask();
    unsigned bits = __reduce_max_sync(mask, __float_as_uint(cfl));
    if (threadIdx.x % 32 == __ffs(mask) - 1) atomicMax(&a.cfl[(id() / 32) % 4096], bits);
    return ok;
}
MAC_DEV static float3 face_location(Grid g, int3 h, int c) {
    return {c == 0 ? g.x->edge[h.x] : g.x->center[h.x], c == 1 ? g.y->edge[h.y] : g.y->center[h.y],
            c == 2 ? g.z->edge[h.z] : g.z->center[h.z]};
}
static __global__ void transport(Trace src, Grid dst, float dt, float *star, const longlong2 *blend) {
    int i = id();
    if (i >= 3 * P) return;
    int m = i % P, c = i / P;
    int3 j = {m % L, m / L % (Y + 1), m / LZ};
    if (j.x >= X + (c == 0) || j.y >= Y + (c == 1) || j.z >= Z + (c == 2)) return;
    if (c == 2 && j.z == 0) {
        star[i] = 0;
        return;
    }
    float3 p = face_location(dst, j, c);
    float3 v = interp(src.g, src.u, p);
    bool free = march<false>(src, p, v, -dt);
    float a = component(src.g, src.u, p, c);
    if (free && blend && blend[i].y > 0) {
        longlong2 b = blend[i];
        float w = fminf(1.f, float(b.y) * 0x1p-31f);
        a = mix(a, float(double(b.x) / b.y), w);
    }
    star[i] = a;
}

// Hybrid affine particle transport in the two-cell band and at the nozzle.
// The moving grid is addressed in world space. Walk the previous wall mask
// in its own coordinates during the transfer to the destination grid.
MAC_DEV static float product(float3 a, float3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
MAC_DEV static float spline(float x) {
    float y = fabsf(x), z = fmaxf(1.5f - y, 0.f);
    return y < .5f ? .75f - y * y : .5f * z * z;
}
MAC_DEV static float dspline(float x) {
    return fabsf(x) < .5f ? -2.f * x : copysignf(fmaxf(1.5f - fabsf(x), 0.f), -x);
}
MAC_DEV static int3 support(Grid g, float3 p, int a) {
    int3 h = voxel({p.x - (a == 0 ? .5f : 1.f), p.y - (a == 1 ? .5f : 1.f), p.z - (a == 2 ? .5f : 1.f)});
    h.x = min(447, max(0, h.x));
    h.y = min(255, max(0, h.y));
    h.z = min(127, max(4, h.z));
    return local(g, h);
}
template <bool SCATTER>
MAC_DEV static float3 transfer(Grid g, const float *q, longlong2 *buf, float3 p, int a, float u, float3 grad,
                               Grid old, const unsigned char *previous) {
    auto b = support(g, p, a);
    float3 r{};
    for (int s = 0; s < 27; s++) {
        int3 j = {b.x + s % 3, b.y + (s / 3) % 3, b.z + s / 9};
        if (j.x >= X + (a == 0) || j.y >= Y + (a == 1) || j.z >= Z + (a == 2)) continue;
        float3 dest = face_location(g, j, a), z = shift(p, -1.f, dest);
        float x = spline(z.x), y = spline(z.y), w = spline(z.z);
        int k = sh(j) + a * P;
        if constexpr (!SCATTER) {
            float v = q[k];
            r.x += dspline(z.x) * y * w * v;
            r.y += x * dspline(z.y) * w * v;
            r.z += x * y * dspline(z.z) * v;
        } else {
            double weight = x * y * w * 0x1p31;
            if (weight > .5) {
                if (clip(old, previous, p, dest)) continue;
                float vel = u - product(z, grad);
                atomicAdd((unsigned long long *)&buf[k].x, (unsigned long long)__double2ll_rn(vel * weight));
                atomicAdd((unsigned long long *)&buf[k].y, (unsigned long long)__double2ll_rn(weight));
            }
        }
    }
    return r;
}
static __global__ void affine(Trace src, Grid g, const Particle *p, int n, Particle *out, int *occupied,
                              longlong2 *blend, double t, float dt) {
    int i = id();
    if (i >= n) return;
    auto a = p[i];
    if (t - a.stamp >= .05 - 1.e-12) return;
    float3 start = a.x, u = interp(src.g, src.u, start);
    if (!march<true>(src, a.x, u, dt)) return;
    auto k = voxel(a.x);
    if (!inside(k)) return;
    int3 q = local(g, k);
    if (!fine(g, q)) return;
    unsigned j = atomicAdd(&src.counter->particles, 1u);
    if (j >= MP) {
        atomicExch(&src.counter->bad, 2);
        return;
    }
    out[j] = a;
    atomicExch(&occupied[flat(q)], 1);
// Quadratic basis gradients define the affine velocity about each
// particle. Fixed-point atomics make the order of deposits irrelevant.
#pragma unroll 1
    for (int c = 0; c < 3; c++) {
        auto row = transfer<false>(src.g, src.u, nullptr, start, c, 0., {}, src.g, nullptr);
        transfer<true>(g, nullptr, blend, a.x, c, comp(a.u, c), row, src.g, src.mask);
    }
}

static __global__ void tiles(int *mask, const double3 *x, const int3 *tr, int n) {
    int i = id();
    if (i >= n) return;
    auto b = tr[i];
    int3 lo, hi;
#pragma unroll
    for (int a = 0; a < 3; a++) {
        double u = comp(x[b.x], a), v = comp(x[b.y], a), w = comp(x[b.z], a);
        (a == 0 ? lo.x : a == 1 ? lo.y : lo.z) = int(floor((fmin(u, fmin(v, w)) * D - 2.) / 8));
        (a == 0 ? hi.x : a == 1 ? hi.y : hi.z) = int(floor((fmax(u, fmax(v, w)) * D + 2.) / 8));
    }
    for (int z = lo.z; z <= hi.z; z++)
        for (int y = lo.y; y <= hi.y; y++)
            for (int x = lo.x; x <= hi.x; x++)
                if (x >= 0 && x < 56 && y >= 0 && y < 32 && z >= 0 && z < 16)
                    atomicExch(mask + x + 56 * (y + 32 * z), 1);
}
static __global__ void spawn(Grid g, Dryer dryer, GasAudit *counter, const int *mask, const int *occupied,
                             Particle *out, double t) {
    int v = blockIdx.x;
    bool jet = v == 56 * 32 * 16;
    if (!jet && !mask[v]) return;
    for (int k = threadIdx.x; k < 512; k += blockDim.x) {
        int3 h = jet ? int3{int((dryer.x + .5 * dryer.length) * D) + (k & 7), int(dryer.y * D) - 4 + (k / 8 % 8),
                            int(dryer.z * D) - 4 + k / 64}
                     : int3{v % 56 * 8 + (k & 7), v / 56 % 32 * 8 + k / 8 % 8, v / (56 * 32) * 8 + k / 64};
        if (!inside(h)) continue;
        int3 b = local(g, h);
        if (!fine(g, b) || occupied[flat(b)]) continue;
        double u = (h.x + .5) * dx - dryer.x, y = (h.y + .5) * dx - dryer.y, z = (h.z + .5) * dx - dryer.z;
        bool duct = y * y + z * z <= dryer.r * dryer.r;
        if (duct && fabs(u) <= .5 * dryer.length) continue;
        if (jet &&
            (!duct || u > .5 * dryer.length + 4 * dryer.r || mask[h.x / 8 + 56 * (h.y / 8 + 32 * (h.z / 8))]))
            continue;
        unsigned r = atomicAdd(&counter->particles, 1u);
        if (r >= MP) {
            atomicExch(&counter->bad, 3);
            return;
        }
        out[r] = {{h.x + .5f, h.y + .5f, h.z + .5f}, {}, t};
    }
}
static __global__ void refresh(Grid g, const float *star, const float *next, GasAudit *audit, Particle *out,
                               double t, float flip) {
    int i = id();
    if (i >= MP || i >= audit->particles) return;
    Particle a = out[i];
    float3 pic = interp(g, next, a.x);
    if (a.stamp == t)
        a.u = pic;
    else {
        float3 b = interp(g, star, a.x);
        a.u = shift(pic, flip, {a.u.x - b.x, a.u.y - b.y, a.u.z - b.z});
    }
    if (!isfinite(mag(a.u)) || mag(a.u) > 100.f) atomicExch(&audit->bad, 4);
    out[i] = a;
}
static __global__ void advect_dye(Trace src, Grid dst, float dt, const float *dye, float *color) {
    int i = id();
    if (i >= N) return;
    auto j = xyz(i);
    float3 p = face_location(dst, j, -1);
    auto v = interp(src.g, src.u, p);
    march<false>(src, p, v, -dt);
    color[sh(j)] =
        inside(voxel(p)) ? gather(pair(*src.g.x, p.x), pair(*src.g.y, p.y), pair(*src.g.z, p.z), dye) : 0.f;
}
static __global__ void source_dye(int n, const Boundary *f, float *color) {
    int i = id();
    if (i >= n) return;
    if (f[i].orientation > 0 && f[i].axis == 0) color[f[i].face] = 1.f;
}
// The fictitious duct pressure decouples from the exterior. Restore the
// driver's exact prescribed interior velocities for interpolation.
static __global__ void duct(Grid g, int n, const Boundary *f, double scale, float *out, double *exact) {
    int i = id();
    if (i >= n) return;
    auto q = f[i];
    int slot = q.axis * P + sh(local(g, q.hi));
    exact[slot] = q.speed * scale;
    out[slot] = float(exact[slot]);
}
// Face-centered velocity and cell-centered dye across the four outlet
// streamlines, eight fine cells (125 mm) downstream.
static __global__ void sample(Grid g, const float *u, const float *dye, GasAudit *o) {
    double v = 0., d = 0.;
    for (int y = 63; y < 65; y++)
        for (int z = 63; z < 65; z++) {
            int k = sh(local(g, int3{64, y, z}));
            v += u[k];
            d += dye[k];
        }
    o->probe = .25 * v;
    o->dye = .25 * d;
}
void Flow::advect(Location dst, FaceSet &wall, const double3 *x, double t, double h) {
    if (!started) source = dst;
    counters.zero();
    cfl.zero();
    seed.zero();
    occupied.zero();
    blend.zero();
    Trace input{source.g, u.data, previous.data, counters.data, cfl.data};
    if (count)
        affine<<<nb(count, 128), 128>>>(input, dst.g, tracers.data, count, out.data, occupied.data, blend.data, t,
                                        float(h * D));
    tiles<<<nb(wall.nt), 256>>>(seed.data, x, wall.triangles.data, wall.nt);
    spawn<<<56 * 32 * 16 + 1, 128>>>(dst.g, wall.dryer, counters.data, seed.data, occupied.data, out.data, t);
    if (started)
        transport<<<nb(3 * P, 128), 128>>>(input, dst.g, float(h * D), star.data, blend.data);
    else
        star.zero();
    advect_dye<<<nb(N, 128), 128>>>(input, dst.g, float(h * D), dye.data, color.data);
    source_dye<<<nb(wall.nbc), 256>>>(wall.nbc, wall.bc.data + wall.ns, color.data);
    stamp = t;
}

MAC_DEV static double width(const Axis &b, int i) {
    return double(b.edge[i + 1] - b.edge[i]);
}
MAC_DEV static double invd(const Axis &b, int i, bool closed) {
    if (!i && closed) return 0.;
    return 2. / double(b.edge[min(i + 1, b.n)] - b.edge[max(0, i - 1)]);
}
static __global__ void divergence(Grid g, const float *v, double *b) {
    int j = id();
    if (j >= N) return;
    int3 h = xyz(j);
    int k = sh(h);
    double r = 0;
#pragma unroll
    for (int a = 0; a < 3; a++) {
        int i = k + a * P;
        r += (double(v[i]) - v[i + stride(a)]) / width(g.axis(a), comp(h, a));
    }
    b[j] = r;
}
static __global__ void gradient(Grid g, const float *v, float *out, double *exact, const double *p) {
    int i = id();
    if (i >= 3 * P) return;
    int m = i % P, c = i / P;
    int3 j = {m % L, m / L % (Y + 1), m / LZ};
    if (j.x >= X + (c == 0) || j.y >= Y + (c == 1) || j.z >= Z + (c == 2)) return;
    auto &b = g.axis(c);
    int t = comp(j, c);
    int h = flat(j);
    double dv = ((t ? p[h - pitch(c)] : 0.) - (t < b.n ? p[h] : 0.)) * invd(b, t, c == 2);
    exact[i] = double(v[i]) + dv;
    out[i] = float(exact[i]);
}
static __global__ void prescribe(int n, const Boundary *f, const double *w, float *out, double *exact) {
    int i = id();
    if (i < n) {
        out[f[i].face] = float(w[i]);
        exact[f[i].face] = w[i];
    }
}
static __global__ void flux(int n, const Boundary *f, const float *v, GasAudit *o) {
    int i = id();
    if (i >= n) return;
    double u = v[f[i].face];
    atomicAdd(&o->flux, u * f[i].orientation * dx * dx);
    atomicMax((unsigned long long *)&o->jet_max_err, __double_as_longlong(fabs(u - f[i].speed)));
}
static __global__ void audit(Grid g, const float *u, const double *exact, const unsigned char *fixed,
                             const float *star, Defect *partial) {
    static_assert(N % 32 == 0);
    int j = id();
    if (j >= N) return;
    int3 h = xyz(j);
    int k = sh(h);
    double r = 0, b = 0, hq = 0;
    float s = 0;
#pragma unroll
    for (int a = 0; a < 3; a++) {
        int i = k + a * P, l = i + stride(a);
        double t = 1. / width(g.axis(a), comp(h, a));
        r += (exact[i] - exact[l]) * t;
        hq += (double(u[i]) - u[l]) * t;
        b += ((fixed[i] ? exact[i] : double(star[i])) - (fixed[l] ? exact[l] : double(star[l]))) * t;
        float m = fmaxf(fabsf(u[i]), fabsf(u[l]));
        s = fmaxf(s, m);
    }
    r *= r;
    b *= b;
    hq *= hq;
    for (int k = 16; k; k /= 2) {
        r += __shfl_xor_sync(0xffffffff, r, k);
        b += __shfl_xor_sync(0xffffffff, b, k);
        hq += __shfl_xor_sync(0xffffffff, hq, k);
        s = fmaxf(s, __shfl_xor_sync(0xffffffff, s, k));
    }
    if (!(threadIdx.x % 32)) partial[j / 32] = {b, r, hq, s};
}
// A second pass prevents the diagnostic sums and the Courant number
// from serializing the full MAC grid on a single global memory address.
static __global__ void summarize(const Defect *partial, const unsigned *cfl, GasAudit *o) {
    int i = id();
    Defect v{};
    for (int j = i; j < N / 32; j += 4096) {
        Defect d = partial[j];
        v.rhs += d.rhs;
        v.stored += d.stored;
        v.projected += d.projected;
        v.speed = fmaxf(v.speed, d.speed);
    }
    for (int k = 16; k; k >>= 1) {
        v.rhs += __shfl_down_sync(0xffffffff, v.rhs, k);
        v.projected += __shfl_down_sync(0xffffffff, v.projected, k);
        v.stored += __shfl_down_sync(0xffffffff, v.stored, k);
        v.speed = fmaxf(v.speed, __shfl_down_sync(0xffffffff, v.speed, k));
    }
    unsigned m = __reduce_max_sync(0xffffffff, cfl[i]);
    if (i % 32 == 0) {
        atomicAdd(&o->reference, v.rhs);
        atomicAdd(&o->rounded, v.stored);
        atomicAdd(&o->defect, v.projected);
        maxf(&o->speed, v.speed);
        maxf(&o->sub_cfl, __uint_as_float(m));
    }
}
void Flow::open(Location dst) {
    divergence<<<nb(N), 256>>>(dst.g, star.data, rhs.data);
}
void Flow::project(Location dst, FaceSet &faces, const double *target, const double *q) {
    int n = faces.total();
    gradient<<<nb(3 * P), 256>>>(dst.g, star.data, next.data, exact.data, q);
    prescribe<<<nb(n), 256>>>(n, faces.bc.data, target, next.data, exact.data);
    duct<<<nb(faces.duct), 256>>>(dst.g, faces.duct, faces.solid.data + faces.nbc,
                                  std::min(1., stamp / faces.dryer.ramp), next.data, exact.data);
    sample<<<1, 1>>>(dst.g, next.data, color.data, counters.data);
    flux<<<nb(faces.nbc), 256>>>(faces.nbc, faces.bc.data + faces.ns, next.data, counters.data);
    audit<<<nb(N), 256>>>(dst.g, next.data, exact.data, faces.blocked.data, star.data, partial.data);
    summarize<<<16, 256>>>(partial.data, cfl.data, counters.data);
    refresh<<<nb(MP), 256>>>(dst.g, star.data, next.data, counters.data, out.data, stamp, flip);
    counters.get(&last);
    if (last.bad || !std::isfinite(last.defect) || !std::isfinite(last.speed))
        throw std::runtime_error("invalid fluid " + std::to_string(last.bad));
}
void Flow::commit(Location dst, FaceSet &faces) {
    std::swap(previous.data, faces.blocked.data);
    std::swap(dye.data, color.data);
    started = true;
    source = dst;
    count = int(last.particles);
    std::swap(tracers.data, out.data);
    std::swap(u.data, next.data);
}
} // namespace mac
