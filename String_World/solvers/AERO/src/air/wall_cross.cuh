// The sheet's crossings (doc/aero-s2-spec.md sections 4.1 and 4.7, P9): the segment-triangle predicate of the wall build,
// the device lookup of the per-tile triangle lists, and what the advection tests at walls: the advection's view of the
// sheet at x^n (AdvectionWalls), the particle's segment against its tile's triangles, the voxel walk of a segment against a
// grid's wall bits and the semi-Lagrangian value of a band face whose back-march crossed a wall. A device header of air:
// the wall build (walls.cu) and the advection kernels of Cirrus (FMParticles.cu, FluidEuler.h) include it; a test_air_*
// test does not (src/air/README.md).
#pragma once
#include "PoissonGrid.h"     // HATileAccessor<Tile>, Tile, Vec, Coord, InterpolateFaceValue
#include "wall_block.cuh"    // isWallFace
#include <cstdint>

// the key of the tile (level, i, j, k) in the lists: level in bits 60-63, i, j, k in 20 bits each (non-negative, below 2^20)
__host__ __device__ inline unsigned long long TileListKey(int level, int i, int j, int k) {
    return (unsigned long long)level << 60 | (unsigned long long)(unsigned(i) & 0xFFFFFu) << 40 | (unsigned long long)(unsigned(j) & 0xFFFFFu) << 20 |
           (unsigned long long)(unsigned(k) & 0xFFFFFu);
}

// the index of key in the sorted keys (n of them), -1 if absent
__device__ __forceinline__ int FindKey(const unsigned long long* keys, int n, unsigned long long key) {
    int lo = 0, hi = n;
    while (lo < hi) {
        const int mid = (lo + hi) / 2;
        if (keys[mid] < key) lo = mid + 1;
        else hi = mid;
    }
    return lo < n && keys[lo] == key ? lo : -1;
}

// ------------------------------------------------------------------------------------------------- the predicate

// the sheet's triangles as the predicate reads them: 3 vertex ids per triangle, per triangle and edge (AB, BC, CA) the lowest
// index of the other triangles on that edge (INT_MAX on a boundary edge), the float positions
struct SheetTriangles {
    const int3* tris = nullptr;
    const int3* edge_rank = nullptr;
    const float3* x = nullptr;
};

__device__ __forceinline__ double3 ToDouble(const float3& v) { return make_double3(v.x, v.y, v.z); }

// det[q - p, r - p, s - p], each operation rounded on its own (no contraction into fma), so that the same operands give
// the same bits wherever the function is inlined
__device__ __forceinline__ double Orient3d(const double3& p, const double3& q, const double3& r, const double3& s) {
    const double ax = __dsub_rn(q.x, p.x), ay = __dsub_rn(q.y, p.y), az = __dsub_rn(q.z, p.z);
    const double bx = __dsub_rn(r.x, p.x), by = __dsub_rn(r.y, p.y), bz = __dsub_rn(r.z, p.z);
    const double cx = __dsub_rn(s.x, p.x), cy = __dsub_rn(s.y, p.y), cz = __dsub_rn(s.z, p.z);
    const double m0 = __dsub_rn(__dmul_rn(by, cz), __dmul_rn(bz, cy));
    const double m1 = __dsub_rn(__dmul_rn(bz, cx), __dmul_rn(bx, cz));
    const double m2 = __dsub_rn(__dmul_rn(bx, cy), __dmul_rn(by, cx));
    return __dadd_rn(__dadd_rn(__dmul_rn(ax, m0), __dmul_rn(ay, m1)), __dmul_rn(az, m2));
}

struct TriangleData {
    double3 X[3];   // A, B, C
    int id[3];      // their global vertex ids
    int rank[3];    // edges AB, BC, CA: the lowest index of the other triangles on the edge
};

__device__ __forceinline__ TriangleData LoadTriangle(const SheetTriangles& s, int t) {
    const int3 v = s.tris[t], r = s.edge_rank[t];
    TriangleData d;
    d.id[0] = v.x, d.id[1] = v.y, d.id[2] = v.z;
    d.rank[0] = r.x, d.rank[1] = r.y, d.rank[2] = r.z;
    for (int k = 0; k < 3; ++k) d.X[k] = ToDouble(s.x[d.id[k]]);
    return d;
}

struct Crossing {
    bool hit = false;
    double t = 0;                // the crossing point is P + t (Q - P)
    double b[3] = {0, 0, 0};     // its barycentric weights on A, B, C
};

// The crossing of the segment [P, Q] with triangle tri, whose index is `index` (S2 section 4.1; src/air/walls.h): the
// segment crosses the triangle's plane when the orientations of P and Q against (A, B, C), in double, are strictly of
// opposite signs, or Q's is exactly 0 and P's is not; the line PQ passes through the triangle when the orientations of
// (P, Q) against its three edges agree in sign, each edge's computed with its two vertices in ascending global id; an edge
// whose orientation is exactly 0 counts for the triangle only when its index is lower than every other triangle's on that
// edge. The wall build tests a face's segment (the lower neighbour's centre P to the cell's centre Q), the advection a
// particle's RK4 step (its start P to its end Q)
__device__ inline Crossing CrossTriangle(const double3& P, const double3& Q, const TriangleData& tri, int index) {
    Crossing c;
    const double sP = Orient3d(tri.X[0], tri.X[1], tri.X[2], P), sQ = Orient3d(tri.X[0], tri.X[1], tri.X[2], Q);
    // the plane: P and Q strictly on opposite sides, or Q (the cell's centre) exactly on it and P off it. A sheet through
    // a cell centre walls the face below that centre only, whichever way the triangle is oriented (CM section 3.1); the
    // face above it, whose P is that centre, does not count it, and the two faces evaluate that centre's orientation as
    // the same expression on the same operands. Signs, not the product, which could underflow to 0
    const bool crosses = (sP < 0 && sQ > 0) || (sP > 0 && sQ < 0) || (sQ == 0 && sP != 0);
    if (!crosses) return c;
    double e[3];
    for (int k = 0; k < 3; ++k) {   // edge k: (X_k, X_{k+1}) in the triangle's order; evaluated with the lower id first
        const int i = k, j = k == 2 ? 0 : k + 1;
        e[k] = tri.id[i] < tri.id[j] ? Orient3d(P, Q, tri.X[i], tri.X[j]) : -Orient3d(P, Q, tri.X[j], tri.X[i]);
    }
    const bool nonneg = e[0] >= 0 && e[1] >= 0 && e[2] >= 0, nonpos = e[0] <= 0 && e[1] <= 0 && e[2] <= 0;
    if (!(nonneg || nonpos)) return c;
    const double sum = e[0] + e[1] + e[2];
    if (sum == 0) return c;   // the segment lies in the triangle's plane, or the triangle is degenerate
    for (int k = 0; k < 3; ++k)
        if (e[k] == 0 && !(index < tri.rank[k])) return c;   // an exact 0 belongs to the edge's lowest triangle
    c.hit = true;
    c.t = sP / (sP - sQ);
    c.b[0] = e[1] / sum;   // A: the edge BC opposite it
    c.b[1] = e[2] / sum;   // B: CA
    c.b[2] = e[0] / sum;   // C: AB
    return c;
}

// ------------------------------------------------------------------------------- the advection at walls (S2 section 4.7)

// the step's counters of the advection at walls, AdvectionWalls::counters[...]
enum AdvectionWallCounter { kRemovedAtWalls = 0, kFacesReplacedSL = 1, kScatterSkips = 2, kAdvectionCounters = 3 };

// The advection's view of the sheet at x^n (S2 sections 3.2 and 4.7, P9), which air::AirSolver gives FluidEuler's step with a
// sheet (AdaptHooks::walls); without one (the Driver's Advance, a step without a sheet) the kernels get none and are upstream's.
// (a) a particle moved on last from t^n to t^{n+1} whose tile of fine_level has a list tests its segment against the list's
// triangles (SegmentCrossesSheet); (b) a band face of the new grid tests each stage of its back-march against that chain
// grid's wall bits (FirstWallCrossing) and takes SemiLagrangianAtWalls on a crossing; (c) the P2G skips a target across a
// wall bit of the new grid. Integer counters only (no float atomics)
struct AdvectionWalls {
    // the per-tile triangle lists at x^n (src/air/walls.h, TriangleTileLists): sorted keys (TileListKey), offsets (keys + 1)
    // and the triangles of key q, list_tris[offsets[q] .. offsets[q + 1])
    const unsigned long long* keys = nullptr;
    int n_keys = 0;
    const int* offsets = nullptr;
    const int* list_tris = nullptr;
    SheetTriangles sheet;                     // the sheet at x^n
    const float3* tri_lo = nullptr;           // per triangle its box at x^n, the minimum and the maximum of its float corners
    const float3* tri_hi = nullptr;
    int fine_level = 0;                       // L_b, the level of the lists' cells and of the walls
    unsigned long long* counters = nullptr;   // kAdvectionCounters, set to 0 before the step
    float4* replaced = nullptr;               // test-only (air_test_hooks.h): the replaced faces' centres and axes
    int replaced_capacity = 0;                //   the first replaced_capacity of them, in no particular order; 0: none kept
};

// (a) the segment from a to b (a particle's RK4 step) crosses a triangle of the list range [s0, s1) of the sheet at x^n
// (CrossTriangle on the float positions, in double). A triangle whose box (closed, in float) misses the segment's is not
// tested: a crossing point lies in both boxes
__device__ inline bool SegmentCrossesSheet(const AdvectionWalls& w, int s0, int s1, const Vec& a, const Vec& b) {
    const double3 P = make_double3(a[0], a[1], a[2]), Q = make_double3(b[0], b[1], b[2]);
    const float lo[3] = {fminf(a[0], b[0]), fminf(a[1], b[1]), fminf(a[2], b[2])};
    const float hi[3] = {fmaxf(a[0], b[0]), fmaxf(a[1], b[1]), fmaxf(a[2], b[2])};
    for (int s = s0; s < s1; ++s) {
        const int t = w.list_tris[s];
        const float3 tlo = w.tri_lo[t], thi = w.tri_hi[t];
        if (thi.x < lo[0] || tlo.x > hi[0] || thi.y < lo[1] || tlo.y > hi[1] || thi.z < lo[2] || tlo.z > hi[2]) continue;
        if (CrossTriangle(P, Q, LoadTriangle(w.sheet, t), t).hit) return true;
    }
    return false;
}

// The voxel walk (S2 section 4.7(b)): the first face between cells of `level` that the segment from a to b crosses and whose
// owner (the cell above the face along its axis) is a leaf cell of `level` of the grid of acc with that face's wall bit. True
// with the face's axis and its plane (the face's coordinate along the axis, m). The cells are floor(p / dx) (a point on a
// face lies in the cell above it; p / dx is exact, dx being a power of 2); the walk goes from a's cell to b's, one face at a
// time in the order the segment meets them (Amanatides-Woo in double, in cells; a tie between axes in the order x, y, z), and
// stops after 64 faces (a segment of a stage or of a step spans a few cells). A segment within one cell crosses no face
__device__ inline bool FirstWallCrossing(const HATileAccessor<Tile>& acc, int level, const Vec& a, const Vec& b, int& axis_out, double& plane_out) {
    const double dx = double(acc.voxelSize(level)), inv_dx = 1.0 / dx;   // powers of 2
    const double pa[3] = {double(a[0]) * inv_dx, double(a[1]) * inv_dx, double(a[2]) * inv_dx};   // in cells, exact
    const double pb[3] = {double(b[0]) * inv_dx, double(b[1]) * inv_dx, double(b[2]) * inv_dx};
    Coord c;
    int step[3], left[3];
    for (int k = 0; k < 3; ++k) {
        c[k] = int(floor(pa[k]));
        const int end = int(floor(pb[k]));
        step[k] = end > c[k] ? 1 : -1;
        left[k] = end > c[k] ? end - c[k] : c[k] - end;
    }
    if ((left[0] | left[1] | left[2]) == 0) return false;
    double t_next[3], t_delta[3];
    for (int k = 0; k < 3; ++k) {
        if (left[k] == 0) {
            t_next[k] = 2.0, t_delta[k] = 0.0;
            continue;
        }
        const double d = pb[k] - pa[k];   // not 0: the two ends lie in different cells along k
        const double face = double(step[k] > 0 ? c[k] + 1 : c[k]);   // the first face along k
        t_next[k] = (face - pa[k]) / d;
        t_delta[k] = 1.0 / fabs(d);
    }
    for (int n = 0; n < 64 && (left[0] | left[1] | left[2]); ++n) {
        int k = -1;
        for (int q = 0; q < 3; ++q)
            if (left[q] && (k < 0 || t_next[q] < t_next[k])) k = q;
        Coord owner = c;   // the cell above the face: the one entered going up, the one left going down
        if (step[k] > 0) owner[k] += 1;
        HATileInfo<Tile> info;
        Coord l;
        if (acc.findVoxel(level, owner, info, l) && (info.mType & LEAF) && isWallFace(info.tile().type(l), k)) {
            axis_out = k;
            plane_out = double(owner[k]) * dx;
            return true;
        }
        c[k] += step[k];
        --left[k];
        t_next[k] += t_delta[k];
    }
    return false;
}

// (b) the value of a band face whose back-march crossed a wall (S2 section 4.7(b)): u(x_f - h u(x_f)) on last
// (InterpolateFaceValue; u(x_f) at the face centre x_f, as SemiLagrangianBackwardPosition's first velocity), the back-traced
// point clamped to x_f's side of the first wall of last (its bits at `level`) that the segment from x_f crosses: projected
// onto that wall's plane, 1e-3 dx toward x_f (a point on the plane is above it, as the walk's cells). The clamped segment is
// walked again, at most three times; a segment that still crosses a wall ends at x_f
__device__ inline Vec SemiLagrangianAtWalls(const HATileAccessor<Tile>& last, int level, const Vec& x_f, T h, int u_channel, int node_u_channel) {
    const double dx = double(last.voxelSize(level));
    const Vec u = InterpolateFaceValue(last, x_f, u_channel, node_u_channel);
    Vec x = x_f - h * u;
    int axis;
    double plane;
    for (int n = 0; n < 3; ++n) {
        if (!FirstWallCrossing(last, level, x_f, x, axis, plane)) return InterpolateFaceValue(last, x, u_channel, node_u_channel);
        x[axis] = T(double(x_f[axis]) < plane ? plane - 1e-3 * dx : plane + 1e-3 * dx);
    }
    if (FirstWallCrossing(last, level, x_f, x, axis, plane)) x = x_f;
    return InterpolateFaceValue(last, x, u_channel, node_u_channel);
}
