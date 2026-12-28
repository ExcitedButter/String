#pragma once
#include "spectral.cuh"
#include "couple/air_model.h"
namespace mac {
constexpr int M = 640, HIT = 2048;
constexpr int L = X + 8, LZ = L * (Y + 1), P = LZ * (Z + 1);
constexpr int SIDE = 48, KEY = SIDE * SIDE * SIDE;
constexpr double rho = 1.2, mf = rho * dx * dx * dx;
struct Boundary {
    int l, r, face, axis;
    int3 hi;
    double speed, orientation;
};
struct Link {
    int3 v;
    double3 normal;
    MAC_DEV int vertex(int j) const { return j == 0 ? v.x : j == 1 ? v.y : v.z; }
    MAC_DEV double component(int j) const { return j == 0 ? normal.x : j == 1 ? normal.y : normal.z; }
};
struct Intersection {
    int key = -1, triangle;
    double dist;
    double bary[3];
    int3 high;
};
struct WallCount {
    int hits, ns, error, lo[3], hi[3], keys[HIT];
};
struct Contacts {
    Boundary *bc;
    Link *link;
    couple::Wall *wall;
    Intersection *cross;
    WallCount *count;
    unsigned char *blocked;
};
struct Dryer {
    double x, y, z, r, length, speed, ramp;
};
struct FaceSet {
    Buffer<Boundary> bc{M}, solid{M};
    Buffer<Link> link{M};
    Buffer<couple::Wall> wall{M};
    Buffer<Intersection> hits{HIT};
    Buffer<WallCount> counter{1};
    Buffer<unsigned char> blocked{3 * P};
    Buffer<int3> triangles, order;
    Buffer<int> parent{KEY + 1}, pockets{1};
    int ns = 0, nbc = 0, nt = 0, nout = 0, duct = 0;
    Dryer dryer;
    FaceSet(const std::vector<int3> &tri, Dryer dry);
    void build(Grid g, const double3 *pos, double t);
    int total() const { return ns + nbc; }
};
MAC_DEV static int slot(int i, int j, int k) {
    return i + L * j + LZ * k;
}
MAC_DEV static int stride(int a) {
    return a == 0 ? 1 : a == 1 ? L : LZ;
}
MAC_DEV static int pitch(int a) {
    return a == 0 ? 1 : a == 1 ? X : X * Y;
}
template <class T> MAC_DEV static auto comp(T v, int a) {
    return a == 0 ? v.x : a == 1 ? v.y : v.z;
}
MAC_DEV static int3 plus(int3 v, int a, int d = 1) {
    return {v.x + (a == 0 ? d : 0), v.y + (a == 1 ? d : 0), v.z + (a == 2 ? d : 0)};
}
MAC_DEV static int sh(int3 v) {
    return slot(v.x, v.y, v.z);
}
MAC_DEV static int flat(int3 v) {
    return idx(v.x, v.y, v.z);
}
MAC_DEV static int3 local(Grid g, int3 q) {
    return {g.x->cell[q.x], g.y->cell[q.y], g.z->cell[q.z]};
}
MAC_DEV static bool fine(Grid g, int3 q) {
    return g.x->inv[q.x] == 1 && g.y->inv[q.y] == 1 && g.z->inv[q.z] == 1;
}
MAC_DEV static void box(Boundary &v, Grid g, WallCount *count) {
    int3 p = local(g, v.hi), prev = plus(p, v.axis, -1);
    v.r = flat(p);
    v.l = flat(prev);
    v.face = v.axis * P + sh(p);
    if (min(min(prev.x, prev.y), prev.z) < 0 || !fine(g, p) || !fine(g, prev)) atomicExch(&count->error, 1);
}
} // namespace mac
