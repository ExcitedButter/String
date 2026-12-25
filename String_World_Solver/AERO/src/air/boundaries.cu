// boundaries.h: the open-side rule, the solids' parse, the dryers' discrete areas and dye source, the solids' mass balance.
// Determinism: no float atomics (integer face counts; the balance's sums per tile in a fixed order by a block reduction,
// then over the tiles in their order on the host).
#include "boundaries.h"
#include "FluidParams.h"
#include "air_step_record.h"   // air::SyncKernels (S7 A2)
#include "air_scratch.cuh"     // air::Zeroed: the kept arrays' noted growth (S7 P1)
#include <climits>
#include <cub/block/block_reduce.cuh>
#include <fmt/format.h>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <thrust/device_vector.h>
#include <thrust/host_vector.h>

namespace {

// S7 A2: a launch check (the next kernels follow on the same stream); CS_SYNC_KERNELS=1 synchronises too (the contact solver's rule).
// The boundary conditions' kernels' own launch check, CheckLaunch, was this without the synchronisation: one check since the review's M-2
void CheckCuda(const char* what) {
    cudaError_t err = cudaGetLastError();
    if (err == cudaSuccess && air::SyncKernels()) err = cudaDeviceSynchronize();
    if (err != cudaSuccess) throw std::runtime_error(std::string("air boundaries: ") + what + ": " + cudaGetErrorString(err));
}

template <class T>
T* Ptr(thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }

// S7 A3, P1: a kept array's first n entries with every byte set on the air's stream, its growth noted (air_scratch.cuh since Task 7)
using air::Zeroed;

// ------------------------------------------------------------------------------------------------- the strict parse

[[noreturn]] void Fail(const std::string& what) { throw std::runtime_error(what); }

void CheckKeys(const nlohmann::json& obj, const std::string& where, std::initializer_list<const char*> allowed) {
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        bool ok = false;
        for (const char* a : allowed) ok = ok || it.key() == a;
        if (!ok) Fail("box scene: " + where + ": unknown key " + it.key());
    }
}

const nlohmann::json& Required(const nlohmann::json& obj, const std::string& where, const char* key) {
    if (!obj.contains(key)) Fail("box scene: " + where + ": missing key " + key);
    return obj.at(key);
}

double Number(const nlohmann::json& v, const std::string& name) {
    if (!v.is_number()) Fail("box scene: " + name + " must be a number, got " + v.dump());
    const double x = v.get<double>();
    if (!std::isfinite(x)) Fail("box scene: " + name + " must be finite, got " + v.dump());
    return x;
}

double Positive(const nlohmann::json& v, const std::string& name) {
    const double x = Number(v, name);
    if (!(x > 0)) Fail("box scene: " + name + " must be > 0, got " + v.dump());
    return x;
}

void Vector3(const nlohmann::json& v, const std::string& name, double* out) {
    if (!v.is_array() || v.size() != 3) Fail("box scene: " + name + " must be a list of 3 numbers, got " + v.dump());
    for (int k = 0; k < 3; ++k) out[k] = Number(v.at(k), name + "[" + std::to_string(k) + "]");
}

bool Boolean(const nlohmann::json& v, const std::string& name) {
    if (!v.is_boolean()) Fail("box scene: " + name + " must be true or false, got " + v.dump());
    return v.get<bool>();
}

BoxSolid ParseSolid(const nlohmann::json& e, const std::string& where) {
    if (!e.is_object()) Fail("box scene: " + where + " must be an object, got " + e.dump());
    const nlohmann::json& shape = Required(e, where, "shape");
    if (!shape.is_string()) Fail("box scene: " + where + ".shape must be box, cylinder or sphere, got " + shape.dump());
    const std::string s = shape.get<std::string>();
    BoxSolid solid;
    if (s == "sphere") {
        CheckKeys(e, where, {"shape", "center", "radius", "velocity"});
        solid.shape = kSolidSphere;
        solid.radius = Positive(Required(e, where, "radius"), where + ".radius");
    } else if (s == "box") {
        CheckKeys(e, where, {"shape", "center", "size", "velocity"});
        solid.shape = kSolidBox;
        Vector3(Required(e, where, "size"), where + ".size", solid.half_size);
        for (int k = 0; k < 3; ++k) {
            if (!(solid.half_size[k] > 0)) Fail("box scene: " + where + ".size must be 3 numbers > 0, got " + e.at("size").dump());
            solid.half_size[k] *= 0.5;
        }
    } else if (s == "cylinder") {
        CheckKeys(e, where, {"shape", "center", "axis", "radius", "length", "velocity", "outlet", "intake", "dye"});
        solid.shape = kSolidCylinder;
        Vector3(Required(e, where, "axis"), where + ".axis", solid.axis);
        const double n = std::sqrt(solid.axis[0] * solid.axis[0] + solid.axis[1] * solid.axis[1] + solid.axis[2] * solid.axis[2]);
        if (!(n > 0)) Fail("box scene: " + where + ".axis must not be zero");
        for (int k = 0; k < 3; ++k) solid.axis[k] /= n;
        solid.radius = Positive(Required(e, where, "radius"), where + ".radius");
        solid.half_length = 0.5 * Positive(Required(e, where, "length"), where + ".length");
    } else {
        Fail("box scene: " + where + ".shape must be box, cylinder or sphere, got " + shape.dump());
    }
    Vector3(Required(e, where, "center"), where + ".center", solid.center);
    if (e.contains("velocity")) Vector3(e.at("velocity"), where + ".velocity", solid.velocity);
    if (e.contains("outlet")) {   // the dryer (a cylinder: the other shapes' keys refuse it above)
        if (e.contains("velocity")) Fail("box scene: " + where + ": velocity and outlet exclude each other (a dryer's faces are its outlet's, intake's and mantle's)");
        const nlohmann::json& o = e.at("outlet");
        const std::string ow = where + ".outlet";
        if (!o.is_object()) Fail("box scene: " + ow + " must be an object {\"speed\": U, \"ramp\": seconds}, got " + o.dump());
        CheckKeys(o, ow, {"speed", "ramp"});
        solid.dryer = 1;
        solid.speed = Number(Required(o, ow, "speed"), ow + ".speed");
        if (o.contains("ramp")) {
            solid.ramp = Number(o.at("ramp"), ow + ".ramp");
            if (solid.ramp < 0) Fail("box scene: " + ow + ".ramp must be >= 0, got " + o.at("ramp").dump());
        }
        if (!e.contains("intake")) Fail("box scene: " + where + ": missing key intake (a dryer's intake balances its outlet: \"intake\": true)");
        if (!Boolean(e.at("intake"), where + ".intake")) Fail("box scene: " + where + ".intake must be true (the intake balances the outlet)");
        solid.dye = e.contains("dye") ? (Boolean(e.at("dye"), where + ".dye") ? 1 : 0) : 1;
    } else {
        for (const char* key : {"intake", "dye"})
            if (e.contains(key)) Fail("box scene: " + where + "." + key + " belongs to a dryer, which needs outlet");
    }
    return solid;
}

// ------------------------------------------------------------------------------------------------- the dryers' areas

// counts[((((k * 2 + kind) * 3 + axis) * 2 + side) * n_levels + level] for kind 0 the outlet, 1 the intake; side 0 the
// dryer's cell's - face along axis, 1 its + face
__device__ __forceinline__ int CountIndex(int k, int kind, int axis, int side, int level, int n_levels) {
    return ((((k * 2 + kind) * 3 + axis) * 2 + side) * n_levels) + level;
}

// a block per tile of dAllTiles: per leaf cell of a dryer (NEUMANN by its centre, not a side's layer), its faces next to
// an INTERIOR cell of its level (the type the step gives that cell, cellType) on the outlet or the intake disc
__global__ void DryerFacesKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* tiles, const FluidParams params, float time, int n_levels, int* counts) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        const Coord l = acc.localOffsetToCoord(c);
        double p[3];
        ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l), p);
        const int k = params.boxSolidAt(p);
        if (k < 0 || !params.mBoxSolids[k].dryer) continue;
        int ba, bo;
        if (params.cellType(time, acc, info, l, ba, bo) != NEUMANN || ba >= 0) continue;   // a side's layer cell: the side's type
        const BoxSolid& s = params.mBoxSolids[k];
        const double h = double(acc.mH0) / double(1 << info.mLevel);
        for (int a = 0; a < 3; ++a)
            for (int side = 0; side < 2; ++side) {
                Coord nl = l;
                nl[a] += side ? 1 : -1;
                if (params.cellType(time, acc, info, nl, ba, bo) != INTERIOR) continue;
                double q[3] = {p[0], p[1], p[2]};
                q[a] += side ? h : -h;
                const double sq = s.axial(q);
                const int kind = sq > s.half_length ? 0 : (sq < -s.half_length ? 1 : -1);
                if (kind >= 0) atomicAdd(&counts[CountIndex(k, kind, a, side, info.mLevel, n_levels)], 1);
            }
    }
}

// ------------------------------------------------------------------------------------------------- the open sides

struct OpenSides {
    uint8_t type[6];   // x-, x+, y-, y+, z-, z+: DIRICHLET for an open side
    int coarse_level;
};

__device__ __forceinline__ bool OpenCoarseCell(const HATileAccessor<Tile>& acc, const OpenSides& sides, int coarse, const Coord& G, int& axis, int& off) {
    return FluidParams::queryBoundaryDirection1(acc, coarse, G, axis, off) && sides.type[2 * axis + (off > 0 ? 1 : 0)] == DIRICHLET;
}

// the lower face along axis a (channel u_channel + a) of the region of the cell (level, g): a leaf cell there gives its own
// face; a region that a coarser leaf covers gives that leaf's lower face (the parent's face); a refined region the mean of
// its four children's on its lower side (the faces that tile it), recursively. Area-weighted, in double, in a fixed order
__device__ float RegionLowerFace(const HATileAccessor<Tile>& acc, int level, const Coord& g, int a, int u_channel) {
    struct Item {
        int level;
        Coord g;
        double w;
    };
    constexpr int kStack = 64;   // a depth of d levels holds at most 1 + 3 d items
    Item stack[kStack];
    int top = 0;
    stack[top++] = Item{level, g, 1.0};
    double sum = 0;
    const int b = a == 0 ? 1 : 0, c = a == 2 ? 1 : 2;
    while (top > 0) {
        const Item it = stack[--top];
        HATileInfo<Tile> info;
        Coord l;
        acc.findVoxel(it.level, it.g, info, l);
        if (!info.empty() && (info.mType & LEAF)) {
            sum += it.w * double(info.tile()(u_channel + a, l));
            continue;
        }
        if (!info.empty() && (info.mType & NONLEAF) && it.level + 1 < acc.mNumLayers && top + 4 <= kStack) {
            for (int ob = 1; ob >= 0; --ob)   // pushed in reverse, popped in ascending order
                for (int oc = 1; oc >= 0; --oc) {
                    Coord o(0, 0, 0);
                    o[b] = ob, o[c] = oc;
                    stack[top++] = Item{it.level + 1, HATileAccessor<Tile>::childCoord(it.g, o), 0.25 * it.w};
                }
            continue;
        }
        int lv = it.level;   // a ghost cell or no tile: the coarser leaf that covers the region
        Coord gc = it.g;
        while (lv > 0) {
            gc = HATileAccessor<Tile>::parentCoord(gc);
            acc.findVoxel(--lv, gc, info, l);
            if (!info.empty() && (info.mType & LEAF)) {
                sum += it.w * double(info.tile()(u_channel + a, l));
                break;
            }
        }
    }
    return float(sum);
}

}  // namespace

// ------------------------------------------------------------------------------------------------------ host side

int ParseBoxSolids(const nlohmann::json& list, BoxSolid* out, int max) {
    if (!list.is_array()) Fail("box scene: solids must be a list, got " + list.dump());
    if (int(list.size()) > max) Fail(fmt::format("box scene: solids: at most {} solids, got {}", max, list.size()));
    for (size_t k = 0; k < list.size(); ++k) out[k] = ParseSolid(list.at(k), "solids[" + std::to_string(k) + "]");
    return int(list.size());
}

void UpdateDryerAreas(HADeviceGrid<Tile>& grid, FluidParams& params, double time, thrust::device_vector<int>& counts) {
    const int n = params.mBoxNumSolids, n_levels = int(grid.mNumLayers), n_all = int(grid.dAllTiles.size());
    if (n == 0 || n_all == 0) return;
    // S7 A3, P1: the caller's counts (was a device_vector per call), the first m zeroed on the air's stream
    const size_t m = size_t(n) * 2 * 3 * 2 * n_levels;
    int* d_counts = Zeroed(counts, m, 0, "the dryers' counts");
    DryerFacesKernel<<<n_all, 128>>>(grid.deviceAccessor(), thrust::raw_pointer_cast(grid.dAllTiles.data()), params, float(time), n_levels, d_counts);
    CheckCuda("the dryers' faces");
    const thrust::host_vector<int> h(counts.begin(), counts.begin() + m);
    for (int k = 0; k < n; ++k) {
        BoxSolid& s = params.mBoxSolids[k];
        if (!s.dryer) continue;
        double area[2] = {0, 0};   // sum A_f (n_f . a): the outlet's, the intake's
        for (int kind = 0; kind < 2; ++kind)
            for (int a = 0; a < 3; ++a)
                for (int side = 0; side < 2; ++side)
                    for (int level = 0; level < n_levels; ++level) {
                        const double dx = double(grid.mH0) / double(1 << level);
                        const int m = h[((((k * 2 + kind) * 3 + a) * 2 + side) * n_levels) + level];
                        area[kind] += double(m) * dx * dx * (side ? s.axis[a] : -s.axis[a]);
                    }
        s.area_out = area[0];
        s.area_in = -area[1];
        s.intake_ratio = s.area_in > 0 ? s.area_out / s.area_in : 0.0;
    }
}

void ApplyOpenSides(HADeviceGrid<Tile>& grid, const FluidParams& params, int u_channel) {
    OpenSides sides;
    for (int s = 0; s < 6; ++s) sides.type[s] = params.mBoxBoundaryType[s];
    sides.coarse_level = params.mCoarseLevel;
    grid.launchVoxelFuncOnAllTiles(
        [=] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l) {
            Tile& tile = info.tile();
            if (!(tile.type(l) & DIRICHLET)) return;
            const int coarse = min(sides.coarse_level, info.mLevel), k = info.mLevel - coarse;
            int axis, off;
            if (!FluidParams::queryEffectiveBoundaryDirection1(acc, coarse, info, l, axis, off)) return;
            if (sides.type[2 * axis + (off > 0 ? 1 : 0)] != DIRICHLET) return;
            const Coord g = acc.localToGlobalCoord(info, l);
            const Coord G(g[0] >> k, g[1] >> k, g[2] >> k);
            // the walk: inward one coarse cell at a time, along the normal of the side whose layer holds the current one, to the
            // first coarse cell in no open side's layer; gi follows at this cell's level, in the row next to the layer
            Coord Gw = G, gi = g;
            int ax = axis, of = off;
            bool found = false;
            for (int step = 0; step < 3 && !found; ++step) {
                Gw[ax] -= of;
                gi[ax] = of < 0 ? (Gw[ax] << k) : (((Gw[ax] + 1) << k) - 1);
                int ax2, of2;
                if (OpenCoarseCell(acc, sides, coarse, Gw, ax2, of2)) ax = ax2, of = of2;
                else found = true;
            }
            if (!found) return;   // a domain too thin for the layers (never in a scene of whole metres)
            // the face between the layer and the interior: this cell's lower face along its side's normal on a + side, when the
            // cell is in its coarse cell's lowest row and the coarse cell below is in no side's layer (the projection sets that
            // face). Below it in another side's layer (an edge: open, or neumann as the floor) the face takes the zero gradient
            bool skip_normal = false;
            if (off > 0 && (g[axis] & ((1 << k) - 1)) == 0) {
                Coord Gb = G;
                Gb[axis] -= 1;
                int axb, ofb;
                skip_normal = !FluidParams::queryBoundaryDirection1(acc, coarse, Gb, axb, ofb);
            }
            for (int a = 0; a < 3; ++a) {
                if (a == axis && skip_normal) continue;
                tile(u_channel + a, l) = RegionLowerFace(acc, info.mLevel, gi, a, u_channel);
            }
        },
        LEAF);
    CheckCuda("the open sides' layers");
}

void ApplyDryerDye(HADeviceGrid<Tile>& grid, const FluidParams& params, int dye_channel) {
    const FluidParams P = params;
    grid.launchVoxelFuncOnAllTiles(
        [=] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l) {
            Tile& tile = info.tile();
            if (!(tile.type(l) & INTERIOR)) return;
            double p[3], q[3];
            ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l), p);
            const double h = double(acc.mH0) / double(1 << info.mLevel);
            for (int a = 0; a < 3; ++a)
                for (int side = 0; side < 2; ++side) {
                    for (int i = 0; i < 3; ++i) q[i] = p[i];
                    q[a] += side ? h : -h;
                    const int k = P.boxSolidAt(q);
                    if (k < 0 || !(P.mBoxSolids[k].dryer && P.mBoxSolids[k].dye) || !P.mBoxSolids[k].outletFace(p)) continue;
                    Coord nl = l;
                    nl[a] += side ? 1 : -1;
                    int ba, bo;
                    if (FluidParams::queryEffectiveBoundaryDirection1(acc, P.mCoarseLevel, info, nl, ba, bo)) continue;   // a side's layer cell
                    tile(dye_channel, l) = 1.f;
                    return;
                }
        },
        LEAF);
    CheckCuda("the dryers' dye");
}

namespace {

// a block of 128 threads per tile of dAllTiles: per solid, the net flux out of it and the sum of |flux| through the faces
// between its leaf cells and INTERIOR leaf cells of the same level (each thread its four cells in order, then a block
// reduction: a fixed order); faces[k] counts them; unresolved gets the smallest tile index with a solid's face next to an
// INTERIOR cell of another level
__global__ void SolidFluxKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* tiles, const FluidParams params, int u_channel, double* partial,
                                int* faces, unsigned int* unresolved) {
    const int n = params.mBoxNumSolids;
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    double flux[kBoxMaxSolids], abs_flux[kBoxMaxSolids];
    for (int k = 0; k < kBoxMaxSolids; ++k) flux[k] = 0, abs_flux[k] = 0;
    if (info.mType & LEAF) {
        const Tile& tile = info.tile();
        const double h = double(acc.mH0) / double(1 << info.mLevel), area = h * h;
        for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
            const Coord l = acc.localOffsetToCoord(c);
            if (!(tile.mCellType[c] & NEUMANN)) continue;
            const Coord g = acc.localToGlobalCoord(info, l);
            double p[3];
            ExactCellCentre(acc.mH0, info.mLevel, g, p);
            const int k = params.boxSolidAt(p);
            if (k < 0) continue;
            int ba, bo;
            if (FluidParams::queryEffectiveBoundaryDirection1(acc, params.mCoarseLevel, info, l, ba, bo)) continue;   // a side's layer cell
            for (int a = 0; a < 3; ++a)
                for (int side = 0; side < 2; ++side) {
                    Coord ng = g;
                    ng[a] += side ? 1 : -1;
                    HATileInfo<Tile> ninfo;
                    Coord nl;
                    acc.findVoxel(info.mLevel, ng, ninfo, nl);
                    if (ninfo.empty()) continue;   // the domain's edge
                    if (ninfo.mType & LEAF) {
                        const Tile& nt = ninfo.tile();
                        if (!(nt.mCellType[acc.localCoordToOffset(nl)] & INTERIOR)) continue;
                        // the face's velocity: the solid cell's lower face, or the neighbour's lower face on the + side
                        const double u = side ? double(nt.mData[u_channel + a][acc.localCoordToOffset(nl)]) : double(tile.mData[u_channel + a][c]);
                        const double f = (side ? area : -area) * u;   // out of the solid
                        flux[k] += f;
                        abs_flux[k] += fabs(f);
                        atomicAdd(&faces[k], 1);
                    } else {
                        Coord vl = l;   // a cell of another level across the face: an error when it is fluid
                        vl[a] += side ? 1 : -1;
                        if (params.cellType(0.f, acc, info, vl, ba, bo) == INTERIOR) atomicMin(unresolved, unsigned(blockIdx.x));
                    }
                }
        }
    }
    typedef cub::BlockReduce<double, 128> Reduce;
    __shared__ typename Reduce::TempStorage temp;
    for (int k = 0; k < n; ++k) {
        const double sum = Reduce(temp).Sum(flux[k]);
        __syncthreads();
        const double abs_sum = Reduce(temp).Sum(abs_flux[k]);
        __syncthreads();
        if (threadIdx.x == 0) partial[(size_t(blockIdx.x) * n + k) * 2] = sum, partial[(size_t(blockIdx.x) * n + k) * 2 + 1] = abs_sum;
    }
}

}  // namespace

std::vector<SolidBalance> SolidBalances(HADeviceGrid<Tile>& grid, const FluidParams& params, int u_channel, SolidState& state) {
    const int n = params.mBoxNumSolids, n_all = int(grid.dAllTiles.size());
    std::vector<SolidBalance> out(n);
    if (n == 0 || n_all == 0) return out;
    // S7 A3, P1: the state's arrays (were three device_vectors per call): partial and faces zeroed, unresolved UINT_MAX (every byte 0xFF)
    const size_t n_partial = size_t(n_all) * n * 2;
    double* partial = Zeroed(state.partial, n_partial, 0, "the solids' partial balances");
    int* faces = Zeroed(state.faces, size_t(n), 0, "the solids' face counts");
    unsigned int* unresolved = Zeroed(state.unresolved, 1, 0xFF, "the solids' unresolved word");
    SolidFluxKernel<<<n_all, 128>>>(grid.deviceAccessor(), thrust::raw_pointer_cast(grid.dAllTiles.data()), params, u_channel, partial, faces, unresolved);
    CheckCuda("the solids' mass balance");
    const unsigned int bad = state.unresolved[0];
    if (bad != UINT_MAX) {
        const HATileInfo<Tile>& info = grid.hAllTiles[bad];
        throw std::logic_error(fmt::format("air: a solid's cell in the leaf tile {} of level {} has a fluid neighbour of another level: the solid is not at "
                                           "one level (its lock)",
                                           info.mTileCoord, info.mLevel));
    }
    const thrust::host_vector<double> h(state.partial.begin(), state.partial.begin() + n_partial);
    const thrust::host_vector<int> hf(state.faces.begin(), state.faces.begin() + n);
    for (int k = 0; k < n; ++k) {
        for (int t = 0; t < n_all; ++t) out[k].flux += h[(size_t(t) * n + k) * 2], out[k].abs_flux += h[(size_t(t) * n + k) * 2 + 1];
        out[k].faces = hf[k];
        const BoxSolid& s = params.mBoxSolids[k];
        out[k].scale = s.dryer ? std::abs(s.speed) * s.area_out : out[k].abs_flux;
    }
    return out;
}

void CheckSolidBalances(const std::vector<SolidBalance>& balances, int step, double time) {
    for (size_t k = 0; k < balances.size(); ++k) {
        const SolidBalance& b = balances[k];
        if (!(std::abs(b.flux) <= 1e-6 * b.scale))
            throw std::runtime_error(fmt::format("air: step {} (t = {:.9g} s): solid {}: the mass balance fails: the net flux out of it through its {} faces "
                                                 "next to the fluid is {:.6e} m^3/s, more than 1e-6 x {:.6e} m^3/s (U A_out for a dryer, the sum of "
                                                 "|A_f u_f| for a rigid solid)",
                                                 step, time, k, b.faces, b.flux, b.scale));
    }
}
