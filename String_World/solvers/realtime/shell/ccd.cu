#include "common.cuh"
#include "ccd/distance_gradient.cuh"
#include "ccd/accd.cuh"
#include "ccd/plane_ccd.cuh"

#include <vector>

namespace rt {
constexpr int G = 16, NG = 1 << 17, NP = 1 << 21, HASH = 1 << 17;
struct Primitive {
    int i, j, k, id;
};
// Swept xyz and x-z intervals. The extra axis is selective on the
// sloped packets. The float screen is expanded outwards by 2 microns
// on this metre-scale scene. Witnesses and distances are FP64.
struct Box {
    float4 lo, hi;
    DEV bool overlaps(const Box &b) const {
        return (lo.x <= b.hi.x) & (lo.y <= b.hi.y) & (lo.z <= b.hi.z) & (lo.w <= b.hi.w) & (hi.x >= b.lo.x) &
               (hi.y >= b.lo.y) & (hi.z >= b.lo.z) & (hi.w >= b.lo.w);
    }
    DEV void include(V x) {
        float w = float(x.x - x.z);
        lo.x = fminf(lo.x, x.x);
        lo.y = fminf(lo.y, x.y);
        lo.z = fminf(lo.z, x.z);
        lo.w = fminf(lo.w, w);
        hi.x = fmaxf(hi.x, x.x);
        hi.y = fmaxf(hi.y, x.y);
        hi.z = fmaxf(hi.z, x.z);
        hi.w = fmaxf(hi.w, w);
    }
};
struct Hit {
    Near pair;
    double time;
};
struct Search {
    Hit *hits;
    int *nHits;
    double *first;
    double tie;
    Primitive *prim;
    Box *box, *groups;
    int n, dc[3], count[3], offset[3];
    int *ng, *np;
    int2 *clusters, *pairs;
    Bits *keys;
    const V *floor_o, *floor_n;
    const double *friction;
    const unsigned char *allowed;
    int plane, ncid;
    int it;
    double s, decay;
    int expiry;
    // Apply the inactivity threshold after every multiplier update. Mark
    // the key in place so a later hit can create a fresh constraint during
    // this step, without breaking any open-addressing probe chains. Copy
    // out only live entries at the step boundary.
    static constexpr Bits retired = 1ull << 63;
    DEV static Bits key(const Near &e) { return (Bits(e.a + 1) << 32) | unsigned(e.b + 1); }
    DEV static unsigned bucket(Bits k) { return ((k * 0x9e3779b97f4a7c15ULL) >> 47) & (HASH - 1); }
    DEV bool retire(const Near &e) const {
        Bits k = key(e);
        unsigned slot = bucket(k);
        for (int i = 0; i < HASH; i++) {
            Bits old = atomicCAS(keys + slot, k, k | retired);
            if (old == k) return true;
            if (!old) return false;
            slot = (slot + 1) & (HASH - 1);
        }
        return false;
    }
    DEV bool insert(const Near &e) const {
        Bits k = key(e);
        unsigned slot = bucket(k);
        for (int i = 0; i < HASH; i++) {
            Bits old = atomicCAS(keys + slot, 0ull, k);
            if (!old) return true;
            if (old == k) return false;
            if (old == (k | retired)) return atomicCAS(keys + slot, old, k) == old;
            slot = (slot + 1) & (HASH - 1);
        }
        return false;
    }
};
DEV void point_info(const Near &e, const V *x, Search h, double &d, V &normal, V &w) {
    int4 i = e.v;
    if (e.type == 2) {
        normal = h.floor_n[0];
        d = dot(normal, x[i.x] - h.floor_o[0]);
        w = make_real3(1., 0., 0.);
        return;
    }
    V a = x[i.x], b = x[i.y], c = x[i.z], z = x[i.w];
    V o = .25 * (a + b + c + z);
    V g[4];
    bool deg = false;
    if (e.type == 0)
        pt_distance_gradient(a - o, b - o, c - o, z - o, d, g, normal, deg);
    else
        ee_distance_gradient(a - o, b - o, c - o, z - o, d, g, normal, deg);
    w = make_real3(dot(g[0], normal), dot(g[1], normal), dot(g[2], normal));
}
DEV void admit(State st, Search h, Contact c, const Near &p) {
    if (!h.insert(p)) return;
    int k = atomicAdd(c.size, 1);
    if (k >= CAP) {
        atomicExch(&st.out->failed, 3);
        return;
    }
    Constraint a{};
    a.pair = p;
    c.c[k] = a;
    atomicAdd(&st.out->kept, 1);
}
__global__ void make_boxes(State st, Search h, int mode) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= h.n) return;
    Box b{make_float4(1e20f, 1e20f, 1e20f, 1e20f), make_float4(-1e20f, -1e20f, -1e20f, -1e20f)};
    Primitive p = h.prim[i];
    if (p.i >= 0) {
        int id[3] = {p.i, p.j, p.k};
        for (int v : id) {
            if (v < 0) break;
            b.include(st.anchor[v]);
            if (mode != 2) b.include(st.x[v]);
        }
        float r = float(st.thick[p.i]) + 2e-6f;
        b.lo.x -= r;
        b.lo.y -= r;
        b.lo.z -= r;
        b.lo.w -= r * 1.415f;
        b.hi.x += r;
        b.hi.y += r;
        b.hi.z += r;
        b.hi.w += r * 1.415f;
    }
    h.box[i] = b;
    for (int s = G / 2; s; s /= 2) {
        unsigned mask = __activemask();
#define SH(v) __shfl_xor_sync(mask, v, s, G)
        b.lo.x = fminf(b.lo.x, SH(b.lo.x));
        b.hi.x = fmaxf(b.hi.x, SH(b.hi.x));
        b.lo.y = fminf(b.lo.y, SH(b.lo.y));
        b.hi.y = fmaxf(b.hi.y, SH(b.hi.y));
        b.lo.z = fminf(b.lo.z, SH(b.lo.z));
        b.hi.z = fmaxf(b.hi.z, SH(b.hi.z));
        b.lo.w = fminf(b.lo.w, SH(b.lo.w));
        b.hi.w = fmaxf(b.hi.w, SH(b.hi.w));
#undef SH
    }
    if (i % G == 0) h.groups[i / G] = b;
}
DEV int reserve(int *n) {
    unsigned mask = __activemask();
    int lane = threadIdx.x % 32, first = __ffs(mask) - 1;
    int pos = 0;
    if (lane == first) pos = atomicAdd(n, __popc(mask));
    return __shfl_sync(mask, pos, first) + __popc(mask & ((1u << lane) - 1));
}
__global__ void shortlist(State st, Search h) {
    int n = blockIdx.x * blockDim.x + threadIdx.x;
    int t = 0;
    for (; t < 3; t++) {
        int count = h.dc[t] * h.count[2 - t];
        if (n < count) break;
        n -= count;
    }
    if (t == 3) return;
    int a = h.offset[t] + n / h.count[2 - t], b = h.offset[2 - t] + n % h.count[2 - t];
    if ((t == 1 && a > b) || (t == 2 && b < h.dc[0])) return;
    if (!h.groups[a].overlaps(h.groups[b])) return;
    if (t == 2) {
        int x = a;
        a = b;
        b = x;
    }
    int k = reserve(h.ng);
    if (k >= NG) {
        atomicExch(&st.out->failed, 4);
        return;
    }
    h.clusters[k] = make_int2(a, b);
}
__global__ void expand(State st, Search h) {
    int stop = min(*h.ng, NG);
    for (int k = blockIdx.x; k < stop; k += gridDim.x) {
        int2 g = h.clusters[k];
        int a = g.x * G + threadIdx.x / G, b = g.y * G + threadIdx.x % G;
        if (g.x == g.y && a >= b) continue;
        if (!h.box[a].overlaps(h.box[b])) continue;
        Primitive p = h.prim[a], q = h.prim[b];
        if (p.i < 0 || q.i < 0 || !h.allowed[p.id * h.ncid + q.id]) continue;
        if (p.i == q.i || p.i == q.j || p.i == q.k || (p.j >= 0 && (p.j == q.i || p.j == q.j))) continue;
        int l = reserve(h.np);
        if (l >= NP) {
            atomicExch(&st.out->failed, 5);
            return;
        }
        h.pairs[l] = make_int2(a, b);
    }
}
DEV double projected(int4 i, int type, const V *x, V n) {
    double a = dot(x[i.x], n), b = dot(x[i.y], n), c = dot(x[i.z], n), d = dot(x[i.w], n);
    return type == 0 ? a - fmax(b, fmax(c, d)) : fmin(a, b) - fmax(c, d);
}
// Lower bound from the common separating direction at the start of
// the sweep. The support distance of two affine simplices along a
// fixed axis is a minimum of linear functions, hence concave.
DEV double support_t(int4 i, int type, const V *x, const V *y, V n, double goal) {
    double lo = projected(i, type, x, n), hi = projected(i, type, y, n);
    goal += 2e-13;
    return lo > goal ? (hi > goal ? 1. : (lo - goal) / (lo - hi)) : 0.;
}
DEV void limit(State st, double a) {
    atomicAdd(&st.out->hits, 1);
    atomicMin((Bits *)&st.out->alpha, __double_as_longlong(fmax(0., a)));
}
__global__ void reset_first(State st, Search h) {
    int i = blockDim.x * blockIdx.x + threadIdx.x;
    if (i < st.nv) h.first[i] = 1.;
    if (i == 0) *h.nHits = 0;
}
DEV void collision(State st, Search h, Contact c, const Near &p, double t) {
    limit(st, t);
    for (int i = 0; i < c.count(p); i++)
        atomicMin((Bits *)(h.first + c.idx(p.v, i)), __double_as_longlong(fmax(0., t)));
    int k = reserve(h.nHits);
    if (k < NP)
        h.hits[k] = {p, t};
    else
        atomicExch(&st.out->failed, 14);
}
__global__ void earliest(State st, Search h, Contact c) {
    int n = min(NP, *h.nHits);
    for (int k = blockDim.x * blockIdx.x + threadIdx.x; k < n; k += blockDim.x * gridDim.x) {
        Hit a = h.hits[k];
        Near p = a.pair;
        double first = 0.;
        for (int i = 0; i < c.count(p); i++)
            first = fmax(first, h.first[c.idx(p.v, i)]);
        if (a.time <= first + h.tie) admit(st, h, c, p);
    }
}
__global__ void check_pairs(State st, Search h, Contact c, int mode) {
    int stop = min(*h.np, NP);
    int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (!k) st.out->candidates += stop;
    for (; k < stop; k += gridDim.x * blockDim.x) {
        int2 l = h.pairs[k];
        Primitive a = h.prim[l.x], b = h.prim[l.y];
        int type = a.j < 0 ? 0 : 1;
        int4 i = type ? make_int4(a.i, a.j, b.i, b.j) : make_int4(a.i, b.i, b.j, b.k);
        double xi = st.thick[a.i] + st.thick[b.i];
        Near p{i, type, l.x, l.y, xi, h.friction[a.id * h.ncid + b.id]};
        double d;
        V n, w;
        point_info(p, st.anchor, h, d, n, w);
        if (!isfinite(d)) {
            atomicExch(&st.out->failed, 6);
            continue;
        }
        if (mode == 2) {
            if (d < xi) atomicExch(&st.out->failed, 7);
            continue;
        }
        // Optionally anticipate approach near the barrier. The
        // pair still goes through the continuous test and the dual update.
        if (st.anticipation >= 0. && d < xi + 2. * st.delta) {
            double end = d + dot(n, c.rel(p, w, st.x, st.anchor));
            if (end < xi + st.anticipation * st.delta) admit(st, h, c, p);
        }
        double goal = xi + h.s * (d - xi);
        if (projected(i, type, st.x, n) > goal + 1.e-11 && projected(i, type, st.anchor, n) > goal + 1.e-11)
            continue;
        const V *x = st.anchor, *y = st.x;
        V o = .25 * (x[i.x] + x[i.y] + x[i.z] + x[i.w]);
        double toi = 1.;
        bool hit = type ? ACCD::edge_edge_ccd(x[i.x] - o, x[i.y] - o, x[i.z] - o, x[i.w] - o, y[i.x] - o,
                                              y[i.y] - o, y[i.z] - o, y[i.w] - o, toi, h.it, xi, h.s)
                        : ACCD::vertex_triangle_ccd(x[i.x] - o, x[i.y] - o, x[i.z] - o, x[i.w] - o, y[i.x] - o,
                                                    y[i.y] - o, y[i.z] - o, y[i.w] - o, toi, h.it, xi, h.s);
        if (hit) {
            if (st.refine_toi) toi = fmax(toi, support_t(i, type, x, y, n, goal));
            if (toi < 1.) collision(st, h, c, p, toi);
        }
    }
}
__global__ void plane_pairs(State st, Search h, Contact c, int mode, const int *cid) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= st.n) return;
    if (!h.allowed[cid[i] * h.ncid + h.plane]) return;
    V n = h.floor_n[0], o = h.floor_o[0];
    double g = dot(st.anchor[i] - o, n) - st.thick[i], toi;
    Near p{make_int4(i, -1, -1, -1), 2, i, h.n, st.thick[i], h.friction[cid[i] * h.ncid + h.plane]};
    if (mode == 2) {
        if (g < 0) atomicExch(&st.out->failed, 8);
        return;
    }
    if (plane_toi(st.anchor[i], st.x[i] - st.anchor[i], o, n, st.thick[i], h.s, toi)) {
        collision(st, h, c, p, toi);
    }
}
__global__ void friction_snapshot(State st, Search h, Contact c) {
    int k = blockDim.x * blockIdx.x + threadIdx.x;
    if (k >= min(*c.size, CAP)) return;
    auto p = c.c[k];
    double d;
    V n, w;
    point_info(p.pair, st.prev, h, d, n, w);
    double f = (p.lambda - st.penalty() * (d - p.pair.xi - st.delta)) * p.pair.friction;
    if (f > 0) c.fr[atomicAdd(c.fr_size, 1)] = {p.pair, w, n, f};
}
__global__ void linearize_pairs(State st, Search h, Contact c, Matrix mat) {
    int k = blockDim.x * blockIdx.x + threadIdx.x;
    if (k >= min(*c.size, CAP)) return;
    auto &p = c.c[k];
    if (p.decay < 0) return;
    double d;
    V n, w;
    point_info(p.pair, st.anchor, h, d, n, w);
    p.d = d - p.pair.xi - st.delta;
    p.norm = n;
    p.w = w;
}
__global__ void multipliers(State st, Search h, Contact c) {
    int k = blockDim.x * blockIdx.x + threadIdx.x;
    if (k >= min(*c.size, CAP)) return;
    auto &p = c.c[k];
    if (p.decay < 0) return;
    double d = p.d + dot(p.norm, c.rel(p.pair, p.w, st.x, st.anchor));
    p.lambda = fmax(0., p.lambda - st.penalty() * d);
    p.decay = p.lambda > 0. ? 0 : p.decay + 1;
    if (p.decay > h.expiry) {
        if (!h.retire(p.pair)) atomicExch(&st.out->failed, 15);
        p.decay = -1;
    }
}
__global__ void compact_pairs(State st, Search h, Contact from, Contact to) {
    int k = blockDim.x * blockIdx.x + threadIdx.x;
    if (k >= min(*from.size, CAP)) return;
    auto p = from.c[k];
    if (p.decay < 0) {
        atomicAdd(&st.out->removed, 1);
        return;
    }
    if (!h.insert(p.pair)) {
        atomicExch(&st.out->failed, 9);
        return;
    }
    to.c[atomicAdd(to.size, 1)] = p;
    if (p.pair.type == 0)
        atomicAdd(&st.out->pt, 1);
    else if (p.pair.type == 1)
        atomicAdd(&st.out->ee, 1);
    else
        atomicAdd(&st.out->ph, 1);
}
struct Detector::Impl {
    Array<Primitive> primitives;
    Array<Box> bounds, group;
    Array<int> ns;
    Array<int2> clusters, pairs;
    Array<Bits> hash;
    Array<Hit> hits;
    Array<double> first;
    Array<Constraint> act[2];
    Array<Friction> fr;
    const int *cid;
    Search h{};
    Contact alt;
};
void Detector::init(const Scene &s, SceneBuffers &sb) {
    // Kinematic versus kinematic contacts are disabled by the scene.
    // A time-released grip remains a free row with a dynamic mask.
    for (int i = 0; i < s.n_free; ++i)
        if (s.is_prescribed[i]) throw std::runtime_error("unexpected prescribed shell row");
    for (int i = int(s.desc.bodies.size()); i < s.contact_table.n; i++)
        for (int j = int(s.desc.bodies.size()); j < s.contact_table.n; j++)
            if (s.contact_table.pair_enabled(i, j)) throw std::runtime_error("unexpected kinematic pair");

    d = new Impl;
    auto &h = d->h;
    h.floor_o = sb.plane_o.data();
    h.floor_n = sb.plane_n.data();
    h.ncid = sb.n_contact_ids;
    h.plane = s.plane_contact_id.at(0);
    h.allowed = sb.table_enabled.data();
    h.friction = sb.table_friction.data();
    h.it = s.desc.contact.ccd.max_iter;
    h.s = s.desc.contact.ccd.s;
    h.decay = s.desc.contact.decay_factor;
    h.expiry = int(ceil(log(s.desc.contact.decay_remove_threshold) / log(h.decay)));
    d->cid = sb.contact_id.data();
    std::vector<Primitive> p;
    for (int t = 0; t < 3; t++) {
        h.offset[t] = p.size() / G;
        for (int pass = 0; pass < 2; pass++) {
            std::vector<Primitive> q;
            auto put = [&](int i, int j, int k) {
                if (int(i >= s.n_free) == pass) q.push_back({i, j, k, s.contact_id[i]});
            };
            if (t == 0)
                for (int i : s.surf_vertices)
                    put(i, -1, -1);
            if (t == 1)
                for (auto e : s.surf_edges)
                    put(e[0], e[1], -1);
            if (t == 2)
                for (auto e : s.surf_tris)
                    put(e[0], e[1], e[2]);

            auto middle = [&](const Primitive &e) -> Vec3 {
                if (e.j < 0) return s.x0.col(e.i);
                if (e.k < 0) return .5 * (s.x0.col(e.i) + s.x0.col(e.j));
                return (s.x0.col(e.i) + s.x0.col(e.j) + s.x0.col(e.k)) / 3.;
            };
            auto partition = [&](auto &rec, int a, int b) -> void {
                if (b - a <= G) return;
                Vec3 lo = middle(q[a]), hi = lo;
                for (int k = a + 1; k < b; k++) {
                    Vec3 v = middle(q[k]);
                    lo = lo.cwiseMin(v);
                    hi = hi.cwiseMax(v);
                }
                int axis = 0;
                (hi - lo).maxCoeff(&axis);
                int m = a + ((b - a) / (2 * G)) * G;
                if (m == a) m += G;
                std::nth_element(q.begin() + a, q.begin() + m, q.begin() + b,
                                 [&](auto &l, auto &r) { return middle(l)[axis] < middle(r)[axis]; });
                rec(rec, a, m);
                rec(rec, m, b);
            };
            if (pass || s.desc.bodies.size() == 1) partition(partition, 0, int(q.size()));
            p.insert(p.end(), q.begin(), q.end());
            while (p.size() % G)
                p.push_back({-1, -1, -1, -1});
            if (!pass) h.dc[t] = p.size() / G - h.offset[t];
        }
        h.count[t] = p.size() / G - h.offset[t];
    }
    h.n = int(p.size());
    d->hits.resize(NP);
    d->first.resize(s.n_vertices);
    h.hits = d->hits.data();
    h.first = d->first.data();
    h.tie = s.desc.contact.toi_tie_tolerance;
    d->primitives.upload(p);
    d->bounds.resize(h.n);
    d->group.resize(h.n / G);
    d->ns.resize(6);
    h.nHits = d->ns.data() + 5;
    d->ns.zero();
    d->clusters.resize(NG);
    d->pairs.resize(NP);
    d->hash.resize(HASH);
    d->hash.zero();
    h.ng = d->ns.data();
    h.np = d->ns.data() + 1;
    h.clusters = d->clusters.data();
    h.pairs = d->pairs.data();
    h.box = d->bounds.data();
    h.groups = d->group.data();
    h.prim = d->primitives.data();
    h.keys = d->hash.data();
    d->act[0].resize(CAP);
    d->act[1].resize(CAP);
    d->fr.resize(CAP);
    c = {d->act[0].data(), d->fr.data(), d->ns.data() + 2, d->ns.data() + 4};
    d->alt = {d->act[1].data(), d->fr.data(), d->ns.data() + 3, d->ns.data() + 4};
}
Detector::~Detector() {
    delete d;
}
void Detector::begin(State st) {
    CHECK(cudaMemsetAsync(c.fr_size, 0, sizeof(int)));
    friction_snapshot<<<blocks(CAP), 128>>>(st, d->h, c);
}
void Detector::linearize(State st, Matrix m, cudaStream_t stream) {
    linearize_pairs<<<blocks(CAP), 128, 0, stream>>>(st, d->h, c, m);
}
void Detector::update(State st, cudaStream_t stream) {
    multipliers<<<blocks(CAP), 128, 0, stream>>>(st, d->h, c);
}
void Detector::sweep(State st, int mode, cudaStream_t stream) {
    Search h = d->h;
    CHECK(cudaMemsetAsync(h.ng, 0, 2 * sizeof(int), stream));
    make_boxes<<<blocks(h.n), 128, 0, stream>>>(st, h, mode);
    int cnt = 0;
    for (int i = 0; i < 3; i++)
        cnt += h.dc[i] * h.count[2 - i];
    shortlist<<<blocks(cnt), 128, 0, stream>>>(st, h);
    expand<<<1024, 256, 0, stream>>>(st, h);
    if (!mode) reset_first<<<blocks(st.nv), 128, 0, stream>>>(st, h);
    check_pairs<<<1024, 128, 0, stream>>>(st, h, c, mode);
    plane_pairs<<<blocks(st.n), 128, 0, stream>>>(st, h, c, mode, d->cid);
    if (!mode) earliest<<<256, 128, 0, stream>>>(st, h, c);
}
void Detector::finish(State st) {
    CHECK(cudaMemsetAsync(d->h.keys, 0, HASH * sizeof(Bits)));
    CHECK(cudaMemsetAsync(d->alt.size, 0, sizeof(int)));
    compact_pairs<<<blocks(CAP), 128>>>(st, d->h, c, d->alt);
    std::swap(c, d->alt);
}
} // namespace rt
