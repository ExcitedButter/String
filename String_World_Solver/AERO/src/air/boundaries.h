// The box scene's boundaries (doc/aero-s2-spec.md section 4.5, P7, P8; doc/aero-s1-measurements.md section 3.5): the
// zero-gradient rule of the open sides' layers, the solids (a box, a cylinder or a sphere) whose faces carry a prescribed
// velocity, the dryer (a cylinder with an outlet and an intake) with its discrete areas, its mass balance and its dye
// source, and the solids' lock. A device header of air: Cirrus's FluidParams.h includes it for the solids' geometry
// (cellType, setBoundaryCondition, initialLevelTarget, isInParticleGenerationRegion), FluidEuler.h calls the open-side
// rule, the dryers' areas and the dye source, walls.cu the lock and air_solver.cu the mass balance; a test_air_* test does
// not include it (src/air/README.md, Tests).
//
// The open sides (P7). An open side's layer is one coarse_level cell thick, as a type (its cells are DIRICHLET, p = 0);
// its tiles may be refined. After the face clear and the boundary velocities (FluidEuler::applyVelocityBC), every
// DIRICHLET leaf cell C (level L) of an open side takes its lower faces from the region I inward of the layer: the walk
// goes from C's coarse_level cell inward along the side's normal, one coarse cell at a time, to the first coarse cell that
// is in no open side's layer (where two open sides meet, the walk turns along the next side's normal: at most three
// steps); I is the cell of level L in that coarse cell next to the layer, at C's other coordinates. C's lower face along
// each axis a gets I's lower face along a: a leaf of level L its own face; a coarser leaf its lower face (the parent's
// face); finer leaves the mean of the faces that tile I's, recursively. The exception is C's lower face along its side's
// normal when the cell below it is in no side's layer: that is the face between the layer and the interior, which the
// projection sets (at an edge, the face to another side's layer, open or neumann as the floor, takes the zero gradient). This is a zero gradient of every velocity component across the layer, TVORTEX's setSlipBoundary (upstream
// FluidParams.h:862-870, tile-local, deleted with TVORTEX) made general across tiles, levels and a refined layer. It
// writes DIRICHLET cells' faces only, which no INTERIOR cell's divergence sums, so b is unchanged; what it removes is the
// layer's zero velocity, which the next step's advection read (the S1 divergence, M1 section 3.5).
//
// The solids (P8). A cell whose centre (exact, in double) lies inside a solid is NEUMANN (cellType, after the sides'
// layers and the spheres). Every face with a solid's cell on one side gets the solid's velocity: the lower faces of a
// solid's cell, and the lower face of a cell whose lower neighbour is a solid's cell (FluidParams::setBoundaryCondition:
// the PROP pattern of upstream FluidParams.h:1144-1212). A rigid solid ("velocity") prescribes that vector's component on
// every one of its faces. A dryer prescribes, on a face between its cell and a cell outside it, by where that other cell's
// centre lies along the axis a (s = (x - c) . a, c the centre, L the length): s > L/2, the outlet disc, the component of
// U(t) a; s < -L/2, the intake disc, of U_in(t) a; else the mantle, 0. A face between two of its cells gets the component of
// U(t) a, the duct's flow, so that the velocity is continuous through the outlet for the interpolation and the back-march.
// U(t) = U min(1, t / ramp) (U from t = 0 when ramp is 0) and U_in(t) = U(t) A_out / A_in, with A_out and A_in the
// discs' discrete areas projected on the axis: A_out = sum A_f (n_f . a) over the outlet's faces next to an INTERIOR cell,
// A_in = -sum A_f (n_f . a) over the intake's (n_f the face's normal out of the dryer), summed in double from integer face
// counts and recomputed with the grid (UpdateDryerAreas, which applyVelocityBC calls before the boundary velocities), so
// that the net flux U A_out - U_in A_in is 0 by construction; the mass balance on the face velocities written is checked
// after every adaptation (SolidBalances, air_solver.cu). The containment and the classification are evaluated with
// exactly rounded double operations (no fma contraction), so every kernel and the host agree on every cell.
// The lock (S2 section 4.6). A tile is locked (FluidParams::boxLocksTile; walls.cu's MarkLockedTiles every refine and
// coarsen pass, FluidParams::initialLevelTarget at init) when its box meets a solid dilated by band_cells cells of
// fine_level, or a dryer's nozzle volume: the outlet disc extruded by 2 D (D = 2 radius) along the axis, which is also
// where the dryer seeds particles (FluidParams::isInParticleGenerationRegion; Task 11's "seed" key will choose it). The
// test is conservative for a cylinder: the box meets the cylinder's axis-aligned bounding box, its slab along the axis and
// the infinite cylinder of radius R + d widened by the box's half-diagonal.
// The dye source. Every step, after the advection (FluidEuler::AdvanceBegin, where upstream's applyDyeDensityBC ran), the
// INTERIOR cells in front of a dryer's outlet disc, those whose face with the dryer carries the outlet velocity, get dye 1.
#pragma once
#include "PoissonGrid.h"   // HADeviceGrid<Tile>, Tile, HATileAccessor, __hostdev__
#include <cmath>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <vector>

class FluidParams;   // src/cirrus/src/FluidParams.h, which includes this header

constexpr int kBoxMaxSolids = 8;   // the most solids of a box scene

enum BoxSolidShape : int { kSolidBox = 0, kSolidCylinder = 1, kSolidSphere = 2 };

// exactly rounded double operations: device intrinsics, which nvcc does not contract into an fma, so that a point is
// classified alike in every kernel and on the host
__host__ __device__ inline double SolidMul(double a, double b) {
#ifdef __CUDA_ARCH__
    return __dmul_rn(a, b);
#else
    return a * b;
#endif
}
__host__ __device__ inline double SolidAdd(double a, double b) {
#ifdef __CUDA_ARCH__
    return __dadd_rn(a, b);
#else
    return a + b;
#endif
}
__host__ __device__ inline double SolidSub(double a, double b) {
#ifdef __CUDA_ARCH__
    return __dsub_rn(a, b);
#else
    return a - b;
#endif
}
__host__ __device__ inline double SolidDot(const double a[3], const double b[3]) {
    return SolidAdd(SolidAdd(SolidMul(a[0], b[0]), SolidMul(a[1], b[1])), SolidMul(a[2], b[2]));
}

// the centre of the cell (level, g) of a grid whose level-0 cells are h0 wide: exact in double (h0 is a power of two)
__host__ __device__ inline void ExactCellCentre(double h0, int level, const nanovdb::Coord& g, double p[3]) {
    const double h = h0 / double(1 << level);
    for (int a = 0; a < 3; ++a) p[a] = (double(g[a]) + 0.5) * h;
}

// a cylinder (centre c, unit axis a, radius r, half-length hl) dilated by d meets the box [lo, hi]: conservative (true
// whenever it does): the cylinder's axis-aligned bounding box, its slab |s| <= hl + d and the infinite cylinder of radius
// r + d widened by the box's half-diagonal must all meet the box
__host__ __device__ inline bool CylinderMeetsBox(const double c[3], const double a[3], double r, double hl, double d, const double lo[3],
                                                 const double hi[3]) {
    for (int k = 0; k < 3; ++k) {
        const double e = hl * fabs(a[k]) + r * sqrt(fmax(0.0, 1.0 - a[k] * a[k])) + d;
        if (hi[k] < c[k] - e || lo[k] > c[k] + e) return false;
    }
    double smin = 1e300, smax = -1e300;
    for (int corner = 0; corner < 8; ++corner) {
        double q[3];
        for (int k = 0; k < 3; ++k) q[k] = ((corner >> k) & 1 ? hi[k] : lo[k]) - c[k];
        const double s = q[0] * a[0] + q[1] * a[1] + q[2] * a[2];
        smin = fmin(smin, s), smax = fmax(smax, s);
    }
    if (smax < -hl - d || smin > hl + d) return false;
    double m[3], half_diag2 = 0;
    for (int k = 0; k < 3; ++k) m[k] = 0.5 * (lo[k] + hi[k]) - c[k], half_diag2 += 0.25 * (hi[k] - lo[k]) * (hi[k] - lo[k]);
    const double s = m[0] * a[0] + m[1] * a[1] + m[2] * a[2];
    double r2 = 0;
    for (int k = 0; k < 3; ++k) r2 += (m[k] - s * a[k]) * (m[k] - s * a[k]);
    return sqrt(r2) <= r + d + sqrt(half_diag2);
}

// One solid of a box scene (S2 sections 4.5, 4.12): its shape and pose, and the velocity its faces carry. Plain data:
// FluidParams holds kBoxMaxSolids of them and goes to the kernels by value
struct BoxSolid {
    int shape = kSolidSphere;
    int dryer = 0;                     // 1: a cylinder with an outlet and an intake ("outlet", "intake": true)
    int dye = 0;                       // 1: a dryer that emits dye at its outlet
    double center[3] = {0, 0, 0};      // m
    double axis[3] = {1, 0, 0};        // a cylinder's unit axis, from its intake disc to its outlet disc
    double radius = 0;                 // a sphere's or a cylinder's (m)
    double half_length = 0;            // a cylinder's, half its length (m)
    double half_size[3] = {0, 0, 0};   // a box's half sizes (m); a box is axis-aligned
    double velocity[3] = {0, 0, 0};    // a rigid solid's velocity (m/s), the fluid velocity on its faces; 0 at rest
    double speed = 0;                  // a dryer's outlet speed U (m/s)
    double ramp = 0;                   // U(t) = U min(1, t / ramp); 0: U from t = 0
    // a dryer's discrete areas on the newest grid (UpdateDryerAreas) and U_in / U = area_out / area_in (0 while area_in is 0)
    double area_out = 0, area_in = 0, intake_ratio = 0;

    // the coordinate of p along a cylinder's axis, (p - c) . a
    __host__ __device__ double axial(const double p[3]) const {
        const double d[3] = {SolidSub(p[0], center[0]), SolidSub(p[1], center[1]), SolidSub(p[2], center[2])};
        return SolidDot(d, axis);
    }
    // p lies in the solid (its boundary included)
    __host__ __device__ bool contains(const double p[3]) const {
        const double d[3] = {SolidSub(p[0], center[0]), SolidSub(p[1], center[1]), SolidSub(p[2], center[2])};
        if (shape == kSolidSphere) return SolidDot(d, d) <= SolidMul(radius, radius);
        if (shape == kSolidBox) return fabs(d[0]) <= half_size[0] && fabs(d[1]) <= half_size[1] && fabs(d[2]) <= half_size[2];
        const double s = SolidDot(d, axis);
        if (fabs(s) > half_length) return false;
        const double r[3] = {SolidSub(d[0], SolidMul(s, axis[0])), SolidSub(d[1], SolidMul(s, axis[1])), SolidSub(d[2], SolidMul(s, axis[2]))};
        return SolidDot(r, r) <= SolidMul(radius, radius);
    }
    // the outlet speed at time t, U min(1, t / ramp)
    __host__ __device__ double speedAt(double t) const { return ramp > 0 && t < ramp ? speed * (t / ramp) : speed; }
    // the face velocity (its component along `axis_f`) on a face between a cell of this solid and the cell whose centre is
    // `other`; other_inside: that cell is the solid's too
    __host__ __device__ double faceVelocity(int axis_f, const double other[3], bool other_inside, double t) const {
        if (!dryer) return velocity[axis_f];
        const double u = speedAt(t);
        if (other_inside) return u * axis[axis_f];   // the duct
        const double s = axial(other);
        if (s > half_length) return u * axis[axis_f];                   // the outlet disc
        if (s < -half_length) return u * intake_ratio * axis[axis_f];   // the intake disc
        return 0;                                                       // the mantle
    }
    // the face between this solid's cell and the cell whose centre is `other` (outside it) belongs to the outlet disc
    __host__ __device__ bool outletFace(const double other[3]) const { return dryer && axial(other) > half_length; }
    // the solid dilated by d meets the box [lo, hi] (conservative for a cylinder: CylinderMeetsBox)
    __host__ __device__ bool meetsBox(const double lo[3], const double hi[3], double d) const {
        if (shape == kSolidCylinder) return CylinderMeetsBox(center, axis, radius, half_length, d, lo, hi);
        if (shape == kSolidBox) {
            for (int k = 0; k < 3; ++k)
                if (hi[k] < center[k] - half_size[k] - d || lo[k] > center[k] + half_size[k] + d) return false;
            return true;
        }
        double d2 = 0;   // the sphere: the squared distance from its centre to the box
        for (int k = 0; k < 3; ++k) {
            const double q = fmin(fmax(center[k], lo[k]), hi[k]) - center[k];
            d2 += q * q;
        }
        return d2 <= (radius + d) * (radius + d);
    }
    // a dryer's nozzle volume: the outlet disc extruded by 2 D along the axis, s in [L/2, L/2 + 4 radius] within the radius
    __host__ __device__ bool nozzleContains(const double p[3]) const {
        if (!dryer) return false;
        const double s = axial(p);
        if (s < half_length || s > half_length + 4 * radius) return false;
        const double d[3] = {SolidSub(p[0], center[0]), SolidSub(p[1], center[1]), SolidSub(p[2], center[2])};
        const double r[3] = {SolidSub(d[0], SolidMul(s, axis[0])), SolidSub(d[1], SolidMul(s, axis[1])), SolidSub(d[2], SolidMul(s, axis[2]))};
        return SolidDot(r, r) <= SolidMul(radius, radius);
    }
    __host__ __device__ bool nozzleMeetsBox(const double lo[3], const double hi[3]) const {
        if (!dryer) return false;
        const double c[3] = {center[0] + (half_length + 2 * radius) * axis[0], center[1] + (half_length + 2 * radius) * axis[1],
                             center[2] + (half_length + 2 * radius) * axis[2]};
        return CylinderMeetsBox(c, axis, radius, 2 * radius, 0.0, lo, hi);
    }
};

// The box scene's "solids" list (S2 section 4.12), at most `max` entries, into out; returns their number. Each entry:
// "shape" box, cylinder or sphere; "center" [x, y, z] (m); a sphere's "radius", a box's "size" [sx, sy, sz] (axis-aligned),
// a cylinder's "axis" (not zero; normalised), "radius" and "length" (each > 0); then at most one of "velocity" [u, v, w]
// (m/s, a rigid solid's face velocity; without it the solid is at rest) and, for a cylinder, the dryer's "outlet"
// {"speed": U, "ramp": seconds >= 0 (default 0)} with "intake": true (required with an outlet: the intake balances it) and
// "dye" (true or false, default true: the dye source at the outlet). Strict: an unknown or missing key, a value of the wrong
// type or out of range throws std::runtime_error naming the key ("box scene: solids[0].radius must be > 0, got -1")
int ParseBoxSolids(const nlohmann::json& list, BoxSolid* out, int max);

// The dryers' discrete areas on the grid (the class comment): per dryer of params, the integer counts of its outlet and
// intake faces next to INTERIOR cells (cellType at time, per level, axis and side; no float atomics), then area_out, area_in
// and intake_ratio in double on the host. FluidEuler::applyVelocityBC calls it before the boundary velocities. counts: the counts'
// device array, the caller's (FluidEuler::mDryerCounts), kept from call to call and grown only when too small (S7 A3, P1: no
// allocation in the step)
void UpdateDryerAreas(HADeviceGrid<Tile>& grid, FluidParams& params, double time, thrust::device_vector<int>& counts);

// The zero-gradient rule of the open sides (the class comment) on the grid's DIRICHLET leaf cells, after the face clear and
// the boundary velocities: FluidEuler::applyVelocityBC, box scenes with an open side
void ApplyOpenSides(HADeviceGrid<Tile>& grid, const FluidParams& params, int u_channel);

// The dryers' dye source (the class comment): dye_channel := 1 on the INTERIOR leaf cells in front of the outlet disc of
// every dryer with dye (FluidEuler::AdvanceBegin, between the external force and the boundary velocities)
void ApplyDryerDye(HADeviceGrid<Tile>& grid, const FluidParams& params, int dye_channel);

// The mass balance of each solid on the grid's face velocities (u_channel), after the boundary velocities: over the faces
// between the solid's cells and INTERIOR cells of the same level, the net flux out of the solid sum A_f u_f (n_f . e_axis)
// and sum A_f |u_f| in double (per tile in a fixed order, then over the tiles in their order on the host: no float
// atomics) and the number of faces. A solid's cell whose face neighbour is an INTERIOR cell of another level (the solid not
// at one level, which its lock prevents) throws std::logic_error naming the solid and the position
struct SolidBalance {
    double flux = 0;       // m^3/s, the net flux out of the solid
    double abs_flux = 0;   // m^3/s
    double scale = 0;      // the tolerance's scale: U A_out for a dryer, abs_flux for a rigid solid (m^3/s)
    int faces = 0;
};
// air::AirSolver's record of the checks: the last balances, and the checks made (one at its construction, one per begin_step); the
// balance's device arrays (S7 A3, P1), kept from check to check and grown only when too small
struct SolidState {
    std::vector<SolidBalance> last;
    int checks = 0;
    thrust::device_vector<double> partial;   // per tile and solid, the flux and |flux| sums
    thrust::device_vector<int> faces;        // per solid
    thrust::device_vector<unsigned int> unresolved;
};
// state: its device arrays serve the call (the balances go to the caller, which keeps them in state.last)
std::vector<SolidBalance> SolidBalances(HADeviceGrid<Tile>& grid, const FluidParams& params, int u_channel, SolidState& state);
// |flux| <= 1e-6 x scale for every solid, else std::runtime_error naming the step, the time, the solid and the numbers
// (S2 section 4.5: checked at init and after every adaptation)
void CheckSolidBalances(const std::vector<SolidBalance>& balances, int step, double time);
