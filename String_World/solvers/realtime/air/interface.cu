#include "grid.cuh"
#include "air/wall_cross.cuh"
#include "air/boundaries.h"
#include <map>
#include <array>
#include <iostream>
namespace mac {
FaceSet::FaceSet(const std::vector<int3> &tri, Dryer dry)
    : triangles(tri.size()), order(tri.size()), nt(tri.size()), dryer(dry) {
    std::vector<int3> ranks(nt);
    std::map<std::pair<int, int>, std::vector<int>> edges;
    auto enumerate = [&](auto f) {
        for (int t = 0; t < nt; t++) {
            auto v = tri[t];
            int ids[] = {v.x, v.y, v.z};
            for (int j = 0; j < 3; j++)
                f(t, j, edges[std::minmax(ids[j], ids[(j + 1) % 3])]);
        }
    };
    enumerate([](int t, int j, auto &adj) { adj.push_back(t); });
    enumerate([&](int t, int j, auto &adj) {
        int k = (t == adj[0] ? (adj.size() > 1 ? adj[1] : INT_MAX) : adj[0]);
        (j == 0 ? ranks[t].x : j == 1 ? ranks[t].y : ranks[t].z) = k;
    });
    triangles.put(tri.data());
    order.put(ranks.data());
    BoxSolid b{};
    b.shape = kSolidCylinder;
    b.dryer = 1;
    b.dye = 1;
    b.center[0] = dry.x;
    b.center[1] = dry.y;
    b.center[2] = dry.z;
    b.axis[0] = 1.;
    b.radius = dry.r;
    b.half_length = dry.length * .5;
    b.speed = dry.speed;
    b.ramp = dry.ramp;
    b.intake_ratio = 1.;
    std::vector<Boundary> fixed, inside;
    for (int x = 0; x < 448; x++)
        for (int y = 0; y < 256; y++)
            for (int z = 4; z < 128; z++) {
                double pt[] = {(x + .5) * dx, (y + .5) * dx, (z + .5) * dx};
                if (!b.contains(pt)) continue;
                for (int c = 0; c < 3; c++)
                    for (int sign : {-1, 1}) {
                        double other[] = {pt[0], pt[1], pt[2]};
                        other[c] += sign * dx;
                        bool internal = b.contains(other);
                        if (internal && sign < 0) continue;
                        int d = sign > 0;
                        Boundary f{};
                        f.axis = c;
                        f.hi = {x + d * (c == 0), y + d * (c == 1), z + d * (c == 2)};
                        f.orientation = sign;
                        f.speed = b.faceVelocity(c, other, internal, dry.ramp);
                        if (internal) {
                            inside.push_back(f);
                            continue;
                        }
                        if (sign > 0 && f.speed > 0) ++nout;
                        fixed.push_back(f);
                    }
            }
    double flux = 0;
    for (auto &f : fixed)
        flux += f.orientation * f.speed;
    if (nout <= 0 || flux != 0 || fixed.size() >= M) throw std::runtime_error("empty or unbalanced dryer");
    nbc = int(fixed.size());
    duct = int(inside.size());
    solid.put(fixed.data(), nbc);
    if (!duct || nbc + duct > M) throw std::runtime_error("invalid duct");
    solid.put(inside.data(), duct, nbc);
    blocked.zero();
}
static __global__ void intersections(Contacts d, const int3 *tri, const int3 *rank, const double3 *x) {
    int t = blockIdx.x;
    int3 v = tri[t], r = rank[t];
    TriangleData data{{x[v.x], x[v.y], x[v.z]}, {v.x, v.y, v.z}, {r.x, r.y, r.z}};
    int origin[3], size[3], n = 1;
#pragma unroll
    for (int j = 0; j < 3; j++) {
        double a = comp(data.X[0], j), b = comp(data.X[1], j), c = comp(data.X[2], j);
        double lo = fmin(a, fmin(b, c)) * D, hi = fmax(a, fmax(b, c)) * D;
        int end = j == 0 ? 448 : j == 1 ? 256 : 128;
        origin[j] = max(j == 2 ? 4 : 0, int(ceil(lo - .5)));
        size[j] = min(end - 1, int(floor(hi + .5))) - origin[j] + 1;
        if (!isfinite(lo) || !isfinite(hi) || size[j] < 1 || size[j] > SIDE) {
            atomicExch(&d.count->error, 2);
            return;
        }
        n *= size[j];
    }
    for (int k = threadIdx.x; k < 3 * n; k += blockDim.x) {
        int a = k % 3, i = k / 3;
        int3 h = {origin[0] + i % size[0], origin[1] + i / size[0] % size[1], origin[2] + i / (size[0] * size[1])};
        if (comp(h, a) == (a == 2 ? 4 : 0)) continue;
        double3 Q = {(h.x + .5) * dx, (h.y + .5) * dx, (h.z + .5) * dx};
        double3 low = {Q.x - (a == 0 ? dx : 0), Q.y - (a == 1 ? dx : 0), Q.z - (a == 2 ? dx : 0)};
        auto c = CrossTriangle(low, Q, data, t);
        if (c.hit) {
            int u = atomicAdd(&d.count->hits, 1);
            if (u >= HIT) {
                atomicExch(&d.count->error, 3);
                return;
            }
            int key = a + 3 * (h.x + 448 * (h.y + 256 * h.z));
            d.cross[u] = {key, t, fabs(c.t - .5), {c.b[0], c.b[1], c.b[2]}, h};
        }
    }
}
static __global__ void nearest(Contacts d) {
    int i = id() / 32, lane = id() % 32, n = d.count->hits;
    if (i >= n || n > HIT) return;
    auto h = d.cross[i];
    bool closer = false;
    for (int j = lane; j < n; j += 32)
        if (j != i && d.cross[j].key == h.key) {
            auto t = d.cross[j];
            closer |= t.dist < h.dist || (t.dist == h.dist && t.triangle < h.triangle);
        }
    bool skip = __any_sync(0xffffffff, closer);
    if (lane == 0) d.count->keys[i] = skip ? -1 : h.key;
}
// One warp per candidate, in face order independently of atomic allocation.
static __global__ void collect(Contacts d, Grid g, const int3 *tri, const double3 *x, int nbc) {
    int t = id() / 32, lane = id() % 32, n = d.count->hits;
    if (t >= n || n > HIT) return;
    auto hit = d.cross[t];
    if (d.count->keys[t] < 0) return;
    int rank = 0;
    for (int i = lane; i < n; i += 32)
        rank += unsigned(d.count->keys[i]) < unsigned(hit.key);
    for (int k = 16; k; k /= 2)
        rank += __shfl_down_sync(0xffffffff, rank, k);
    if (lane) return;
    if (rank + nbc >= M) {
        atomicExch(&d.count->error, 4);
        return;
    }
    atomicMax(&d.count->ns, rank + 1);
    int j = hit.triangle;
    int3 v = tri[j];
    double3 a = x[v.x], b = x[v.y], c = x[v.z];
    double3 u = {b.x - a.x, b.y - a.y, b.z - a.z}, w = {c.x - a.x, c.y - a.y, c.z - a.z};
    double3 norm = {u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
    double inv = rsqrt(norm.x * norm.x + norm.y * norm.y + norm.z * norm.z);
    norm = {norm.x * inv, norm.y * inv, norm.z * inv};
    auto &f = d.bc[rank];
    f.axis = hit.key % 3;
    f.hi = hit.high;
    f.orientation = f.speed = 0.;
    box(f, g, d.count);
    for (int j = 0; j < 3; j++) {
        int u = comp(f.hi, j);
        atomicMax(d.count->hi + j, u + 1);
        atomicMax(d.count->lo + j, 512 - u + 1 + (j == f.axis));
    }
    d.link[rank] = {v, norm};
    d.blocked[f.face] = 1;
    d.wall[rank] = {0, f.r, f.axis, j, {hit.bary[0], hit.bary[1], hit.bary[2]}, comp(norm, f.axis), dx * dx, 0};
}
static __global__ void dryer_faces(Contacts d, Grid g, const Boundary *solid, int nbc, double scale) {
    int i = id();
    if (i >= nbc || d.count->error) return;
    auto &f = d.bc[d.count->ns + i];
    f = solid[i];
    f.speed *= scale;
    box(f, g, d.count);
    if (d.blocked[f.face]) atomicExch(&d.count->error, 5);
    d.blocked[f.face] = 1;
}
// Any enclosed air pocket lies in the tight fine-cell box around the
// sheet, padded by one layer. All its outer faces except the floor are
// connected through the rest of the domain. The dryer is disjoint.
// Join all open neighbors and reject any component missing the exterior.
struct Region {
    int3 lo, dim;
    MAC_DEV int size() const { return dim.x * dim.y * dim.z; }
    MAC_DEV int3 cell(int i) const { return {i % dim.x, i / dim.x % dim.y, i / (dim.x * dim.y)}; }
};
static __global__ void label(Region a, int *p) {
    int i = id();
    if (i >= a.size()) return;
    auto q = a.cell(i);
    bool exposed =
        !q.x || !q.y || (!q.z && a.lo.z > 4) || q.x + 1 == a.dim.x || q.y + 1 == a.dim.y || q.z + 1 == a.dim.z;
    p[i + 1] = exposed ? 0 : i + 1;
    if (!i) p[0] = 0;
}
MAC_DEV static int root(int *p, int i) {
    while (i) {
        int j = atomicAdd(p + i, 0);
        if (j == i) break;
        i = j;
    }
    return i;
}
static __global__ void join(Region a, int *p, Grid g, const unsigned char *mask) {
    int i = id();
    if (i >= a.size()) return;
    auto q = a.cell(i);
    int3 h = {q.x + a.lo.x, q.y + a.lo.y, q.z + a.lo.z};
    int k = sh(local(g, h));
    for (int c = 0; c < 3; c++) {
        if (!comp(q, c) || mask[k + c * P]) continue;
        int s = i + 1, t = s - (c == 0 ? 1 : c == 1 ? a.dim.x : a.dim.x * a.dim.y);
        while (true) {
            int u = root(p, s), v = root(p, t);
            if (u == v) break;
            int b = max(u, v);
            if (atomicCAS(p + b, b, min(u, v)) == b) break;
        }
    }
}
static __global__ void count_roots(int n, const int *p, int *total) {
    int i = id() + 1;
    if (i <= n && p[i] == i) atomicAdd(total, 1);
}
void FaceSet::build(Grid g, const double3 *pos, double t) {
    counter.zero();
    blocked.zero();
    Contacts d{bc.data, link.data, wall.data, hits.data, counter.data, blocked.data};
    intersections<<<nt, 96>>>(d, triangles.data, order.data, pos);
    nearest<<<HIT / 4, 128>>>(d);
    collect<<<HIT / 4, 128>>>(d, g, triangles.data, pos, nbc);
    dryer_faces<<<nb(nbc), 256>>>(d, g, solid.data, nbc, dryer.ramp > 0 ? std::min(1., t / dryer.ramp) : 1.);
    WallCount h;
    counter.get(&h);
    ns = h.ns;
    if (!ns || h.error)
        throw std::runtime_error("invalid MAC face set: " + std::to_string(h.error) + " hits " +
                                 std::to_string(h.hits));
    int3 lo = {512 - h.lo[0], 512 - h.lo[1], std::max(4, 512 - h.lo[2])};
    int3 hi = {h.hi[0], h.hi[1], h.hi[2]};
    Region region{lo, {hi.x - lo.x + 1, hi.y - lo.y + 1, hi.z - lo.z + 1}};
    int n = region.dim.x * region.dim.y * region.dim.z;
    if (n < 1 || n > KEY || lo.x < 0 || lo.y < 0 || hi.x >= 448 || hi.y >= 256 || hi.z >= 128)
        throw std::runtime_error("sheet outside MAC band");
    if (!(lo.x * dx > dryer.x + .5 * dryer.length || (hi.x + 1) * dx < dryer.x - .5 * dryer.length ||
          lo.y * dx > dryer.y + dryer.r || (hi.y + 1) * dx < dryer.y - dryer.r || lo.z * dx > dryer.z + dryer.r ||
          (hi.z + 1) * dx < dryer.z - dryer.r))
        throw std::runtime_error("overlapping sheet and nozzle regions");
    pockets.zero();
    label<<<nb(n), 256>>>(region, parent.data);
    join<<<nb(n), 256>>>(region, parent.data, g, blocked.data);
    count_roots<<<nb(n), 256>>>(n, parent.data, pockets.data);
}
} // namespace mac
