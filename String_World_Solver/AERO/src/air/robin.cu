// robin.h: the datum write, the readouts, the recentring flags, the commit's pocket correction and level shift, the copy of
// x_c, the warm start and the flow-map gauge. The device kernels are per wall or per cell, without atomics on floats; every sum
// is the fixed-order one of components.h or a host loop in the walls' order. The kernels' checks (a wall without its bit, a lower
// cell that is not a leaf) write the step record's words (S7 A2, air_step_record.h), which the step's end reads and throws; no
// launch here is followed by a synchronisation (CheckCuda is a launch check).
#include "robin.h"
#include "robin_ldlt.h"   // SolveLDLT: the pockets' system, Eigen's LDLT in a host translation unit
#include "walls.h"        // SheetWalls
#include "air_scratch.cuh"   // the kept arrays' noted growth (S7 P1)
#include <algorithm>
#include <cmath>
#include <fmt/format.h>
#include <iterator>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thrust/copy.h>
#include <thrust/host_vector.h>

// FluidEuler.h's semi-Lagrangian back-trace (src/cirrus/src/FluidEuler.cu: the midpoint rule, pos - dt u(pos - dt u(pos) / 2), u by
// InterpolateFaceValue with the node velocities in node_u_channel), declared as FluidEuler.h declares it: this file does not include
// FluidEuler.h, and air is compiled with relocatable device code, so the call links to that definition
__device__ Vec SemiLagrangianBackwardPosition(const HATileAccessor<Tile>& acc, const Vec& pos, const T dt, const int u_channel, const int node_u_channel);

namespace {

void CheckCuda(const char* what) {   // S7 A2: a launch check; CS_SYNC_KERNELS=1 synchronises too (the contact solver's rule)
    cudaError_t err = cudaGetLastError();
    if (err == cudaSuccess && air::SyncKernels()) err = cudaDeviceSynchronize();
    if (err != cudaSuccess) throw std::runtime_error(std::string("air robin: ") + what + ": " + cudaGetErrorString(err));
}

// the step record's error word of kind `kind` (S7 A2), which the kernels' checks take instead of a synchronous read: the record is
// AirSolver's, set once (RobinState::record)
int* ErrorWord(RobinState& state, int kind, const char* what) {
    if (state.record == nullptr) throw std::logic_error(std::string("air robin: ") + what + ": the step record is not set (RobinState::record)");
    return &state.record->error[kind];
}

template <class T>
T* Ptr(thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }
template <class T>
const T* Ptr(const thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }

// S7 A3, P1: the uploads with half again the size as headroom, their growth noted (air_scratch.cuh since Task 7)
using air::AssignGrown;
using air::ResizeGrown;

int Blocks(int n, int threads = 256) { return (n + threads - 1) / threads; }

// per triangle: 1 when its three vertices are known (held or prescribed): its crossings are solid faces (S2 section 4.1)
__global__ void TriSolidKernel(const int3* tris, int n, const uint8_t* known, uint8_t* solid) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    const int3 tri = tris[t];
    solid[t] = (known[tri.x] && known[tri.y] && known[tri.z]) ? 1 : 0;
}

// a block per tile of the walls' level: on a leaf tile with a block, every face with a wall bit gets its slot's datum
__global__ void BuildDatumKernel(const HATileInfo<Tile>* tiles, const WallBlock* blocks, int u_channel) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    const int block = tile.mWallBlock;
    if (block < 0) return;
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        const uint8_t type = tile.mCellType[c];
        for (int a = 0; a < 3; ++a)
            if (isWallFace(type, a)) tile.mData[u_channel + a][c] = wallSlot(blocks, block, a, c).datum;
    }
}

// a thread per wall (tile, cell, axis): the slot's datum and gamma and the owner's face velocity; the smallest wall whose
// face has no bit or no block into *error
__global__ void WriteDatumKernel(const HATileInfo<Tile>* tiles, const int3* walls, int n, const float* value, const float* gamma, WallBlock* blocks,
                                 int u_channel, int* error) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const int3 f = walls[w];
    Tile& tile = tiles[f.x].tile();
    const int block = tile.mWallBlock;
    if (block < 0 || !isWallFace(tile.mCellType[f.y], f.z)) {
        atomicMin(error, w);
        return;
    }
    WallSlot& slot = blocks[block].slot[f.z * Tile::SIZE + f.y];
    slot.datum = value[w];
    slot.gamma = gamma[w];
    tile.mData[u_channel + f.z][f.y] = value[w];
}

// a thread per wall: channel at c- (x) and at c+ (y); c- in the same tile or, for a cell on the tile's lower side along the
// axis, in the neighbour leaf tile of the same level found through the hash (the smallest wall without one into *error)
__global__ void WallSidesKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* tiles, const int3* walls, int n, int level, int channel, float2* out,
                                int* error) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const int3 f = walls[w];
    const HATileInfo<Tile> info = tiles[f.x];
    const Tile& tile = info.tile();
    const Coord l = Tile::CoordAcc::localOffsetToCoord(f.y);
    const int stride[3] = {64, 8, 1};
    const float plus = tile.mData[channel][f.y];
    float minus = 0.f;
    if (l[f.z] > 0) {
        minus = tile.mData[channel][f.y - stride[f.z]];
    } else {
        Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
        g[f.z] -= 1;
        HATileInfo<Tile> ninfo;
        Coord nl;
        acc.findVoxel(level, g, ninfo, nl);
        if (ninfo.empty() || !(ninfo.mType & LEAF)) atomicMin(error, w);
        else minus = ninfo.tile().mData[channel][Tile::CoordAcc::localCoordToOffset(nl)];
    }
    out[w] = make_float2(minus, plus);
}

// channel at the leaf cell of grid acc that holds the cell g of level `level` (searched from that level down to 0); 0 for a
// cell that is not INTERIOR or that no leaf holds
__device__ float SampleLeaf(const HATileAccessor<Tile>& acc, int level, const Coord& g, int channel) {
    for (int k = level; k >= 0; --k) {
        const int shift = level - k;
        const Coord gk(g[0] >> shift, g[1] >> shift, g[2] >> shift);
        HATileInfo<Tile> info;
        Coord l;
        if (!acc.findVoxel(k, gk, info, l) || !(info.mType & LEAF)) continue;
        const Tile& tile = info.tile();
        const int c = int(Tile::CoordAcc::localCoordToOffset(l));
        return (tile.mCellType[c] & kCellTypeBits) == INTERIOR ? tile.mData[channel][c] : 0.f;
    }
    return 0.f;
}

// a thread per wall of the newest grid (its tiles at `level`): channel of last at the wall's c- (x) and c+ (y) cell centres
__global__ void WarmStartKernel(HATileAccessor<Tile> last, const HATileInfo<Tile>* tiles, const int3* walls, int n, int level, int channel, float2* out) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const int3 f = walls[w];
    const HATileInfo<Tile> info = tiles[f.x];
    const Coord plus = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, Tile::CoordAcc::localOffsetToCoord(f.y));
    Coord minus = plus;
    minus[f.z] -= 1;
    out[w] = make_float2(SampleLeaf(last, level, minus, channel), SampleLeaf(last, level, plus, channel));
}

// a thread per entry of cell_order: channel += shift of the cell's component (in double, rounded to float)
__global__ void ShiftKernel(const HATileInfo<Tile>* leaves, const int* cell_order, const int* cell_comp, const double* shift, int m, int channel) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= m) return;
    const double s = shift[cell_comp[i]];
    if (s == 0) return;
    const int cell = cell_order[i];
    float& x = leaves[cell >> 9].tile().mData[channel][cell & 511];
    x = float(double(x) + s);
}

// a block per tile: on a leaf tile, channel := 0 on every cell
__global__ void ZeroLeafChannelKernel(const HATileInfo<Tile>* tiles, int channel) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) tile.mData[channel][c] = 0.f;
}

// a thread per wall: of the walls along axis, the owner's (lower = 0) or the lower cell's (lower = 1) term added to channel. A pass
// writes a cell at most once (a cell owns one lower face per axis and has one upper face per axis); the lower cell lies in the
// owner's tile or, for an owner on its tile's lower side, in the neighbour leaf tile of the same level found through the hash (the
// smallest wall without one into *error)
__global__ void WallTermKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* tiles, const int3* walls, int n, int level, int axis, int lower,
                               const float2* values, int channel, int* error) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const int3 f = walls[w];
    if (f.z != axis) return;
    const HATileInfo<Tile> info = tiles[f.x];
    Tile& tile = info.tile();
    if (!lower) {
        tile.mData[channel][f.y] += values[w].y;
        return;
    }
    const Coord l = Tile::CoordAcc::localOffsetToCoord(f.y);
    const int stride[3] = {64, 8, 1};
    if (l[f.z] > 0) {
        tile.mData[channel][f.y - stride[f.z]] += values[w].x;
        return;
    }
    Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
    g[f.z] -= 1;
    HATileInfo<Tile> ninfo;
    Coord nl;
    acc.findVoxel(level, g, ninfo, nl);
    if (ninfo.empty() || !(ninfo.mType & LEAF)) atomicMin(error, w);
    else ninfo.tile().mData[channel][Tile::CoordAcc::localCoordToOffset(nl)] += values[w].x;
}

// a thread per entry of cell_order from `from` on: channel := 0
__global__ void ZeroCellsKernel(const HATileInfo<Tile>* leaves, const int* cell_order, int from, int m, int channel) {
    const int i = from + blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= m) return;
    const int cell = cell_order[i];
    leaves[cell >> 9].tile().mData[channel][cell & 511] = 0.f;
}

// The flow-map gauge (robin.h). The velocity component along axis a on the upper face of the leaf cell (info, l): the lower face of the
// next cell along a, a leaf of the same level (its own face), a coarser leaf (its lower face, which holds this one: the next cell lies
// on the coarse cell's lower side, the cell (info, l) being a leaf outside it) or, one level finer, the mean of the four lower faces
// that tile this one; 0 when no leaf holds the next cell
__device__ float UpperFace(const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const Coord& l, int a, int u_channel) {
    const int stride[3] = {64, 8, 1};
    const int c = int(Tile::CoordAcc::localCoordToOffset(l));
    if (l[a] + 1 < int(Tile::DIM)) return info.tile().mData[u_channel + a][c + stride[a]];
    Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
    g[a] += 1;
    const int level = info.mLevel;
    HATileInfo<Tile> n;
    Coord nl;
    for (int k = level; k >= 0; --k) {
        const int s = level - k;
        const Coord gk(g[0] >> s, g[1] >> s, g[2] >> s);
        if (acc.findVoxel(k, gk, n, nl) && (n.mType & LEAF)) return n.tile().mData[u_channel + a][Tile::CoordAcc::localCoordToOffset(nl)];
    }
    const int b = (a + 1) % 3, d = (a + 2) % 3;
    float sum = 0.f;
    int found = 0;
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j) {
            Coord gf(2 * g[0], 2 * g[1], 2 * g[2]);
            gf[b] += i;
            gf[d] += j;
            if (acc.findVoxel(level + 1, gf, n, nl) && (n.mType & LEAF)) sum += n.tile().mData[u_channel + a][Tile::CoordAcc::localCoordToOffset(nl)], ++found;
        }
    return found ? sum / float(found) : 0.f;
}

// k = |u|^2 / 2 at the centre of the leaf cell (info, l) from the face velocities in u_channel...+2: per axis the mean of its lower
// face (its own) and its upper face (UpperFace), squared, summed over the axes, halved; in double, rounded to float once
__device__ float CellKinetic(const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const Coord& l, int u_channel) {
    const int c = int(Tile::CoordAcc::localCoordToOffset(l));
    double k = 0;
    for (int a = 0; a < 3; ++a) {
        const double m = 0.5 * (double(info.tile().mData[u_channel + a][c]) + double(UpperFace(acc, info, l, a, u_channel)));
        k += m * m;
    }
    return float(0.5 * k);
}

// xc_channel of last at the cell of the leaf cell (info, l)'s level next to it along axis a on side s (+1 or -1), into value, and true
// when that cell is an INTERIOR leaf cell and the face between the two is not a wall of last (its owner's wall bit: the neighbour's
// for s = +1, the cell's own for s = -1); false otherwise
__device__ bool SameSideNeighbour(const HATileAccessor<Tile>& last, const HATileInfo<Tile>& info, const Coord& l, int a, int s, int xc_channel, float& value) {
    const int c = int(Tile::CoordAcc::localCoordToOffset(l));
    if (s < 0 && isWallFace(info.tile().mCellType[c], a)) return false;
    HATileInfo<Tile> n = info;
    Coord nl = l;
    nl[a] += s;
    if (nl[a] < 0 || nl[a] >= int(Tile::DIM)) {
        Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
        g[a] += s;
        if (!last.findVoxel(info.mLevel, g, n, nl) || !(n.mType & LEAF)) return false;
    }
    const int nc = int(Tile::CoordAcc::localCoordToOffset(nl));
    const uint8_t type = n.tile().mCellType[nc];
    if ((type & kCellTypeBits) != INTERIOR || (s > 0 && isWallFace(type, a))) return false;
    value = n.tile().mData[xc_channel][nc];
    return true;
}

// the previous commit's x (xc_channel of last) at psi, on psi's side of last's walls. In the band of last (a locked leaf tile of
// `level`, fine_level, where last's walls are), the value of the leaf cell that holds psi plus, per axis, psi's offset from its centre
// times the difference to the neighbour on the same side of the walls (S2 section 4.7(d)'s same-side rule): toward psi when that
// neighbour is an INTERIOR cell and no wall separates them (an interpolation), else the one on the other side (an extrapolation), else
// none. Elsewhere Cirrus's InterpolateCellValue (its node values average the cells around each node, both sides of a wall: on a wall's
// cells they would mix the two sides' x, whose jump is the cycle's gauge); 0 where no leaf of last holds psi
__device__ float SampleSameSide(const HATileAccessor<Tile>& last, int level, const Vec& psi, int xc_channel, int node_channel) {
    HATileInfo<Tile> info;
    Coord l;
    Vec frac;
    if (!last.findLeafVoxelAndFrac(psi, info, l, frac)) return Tile::BACKGROUND_VALUE;
    const Tile& tile = info.tile();
    const int c = int(Tile::CoordAcc::localCoordToOffset(l));
    if (int(info.mLevel) != level || !tile.mIsLockedRefine || (tile.mCellType[c] & kCellTypeBits) != INTERIOR)
        return tile.cellInterp(xc_channel, node_channel, l, frac);   // InterpolateCellValue's value at psi
    const double x0 = tile.mData[xc_channel][c];
    double x = x0;
    for (int a = 0; a < 3; ++a) {
        const double d = double(frac[a]) - 0.5;   // psi's offset from the cell's centre along a, in cells
        if (d == 0) continue;
        const int s = d > 0 ? 1 : -1;
        float v;
        if (SameSideNeighbour(last, info, l, a, s, xc_channel, v)) x += d * s * (double(v) - x0);
        else if (SameSideNeighbour(last, info, l, a, -s, xc_channel, v)) x -= d * s * (double(v) - x0);
    }
    return float(x);
}

// whether the face between the leaf cell (info, l) and the next cell along axis a on side s (+1 its upper face, -1 its lower face) is a wall
// of acc's grid: the owner's wall bit, the cell's own for s = -1, the next cell's (a leaf of the same level) for s = +1
__device__ bool WallOnSide(const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const Coord& l, int a, int s) {
    if (s < 0) return isWallFace(info.tile().mCellType[Tile::CoordAcc::localCoordToOffset(l)], a);
    HATileInfo<Tile> n = info;
    Coord nl = l;
    nl[a] += 1;
    if (nl[a] >= int(Tile::DIM)) {
        Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
        g[a] += 1;
        if (!acc.findVoxel(info.mLevel, g, n, nl) || !(n.mType & LEAF)) return false;
    }
    return isWallFace(n.tile().mCellType[Tile::CoordAcc::localCoordToOffset(nl)], a);
}

// The material trace's side (S2 section 4.3 v0.5, Task 17). A face index is the global coordinate along the face's axis, at fine_level,
// of the face's owner (the cell whose lower face it is), never negative; kNoWall and kNoPredecessor are not face indices
constexpr int kNoWall = -1;          // the face is not a wall of the newest grid
constexpr int kNoPredecessor = -2;   // a wall of the newest grid without a predecessor on last

// whether acc (the newest grid or last) has a leaf cell g of `level` whose lower face along axis a is a wall of acc; its block index
// (PoissonTile::mWallBlock, -1 for none) and its offset in the tile into block and offset
__device__ bool GridWall(const HATileAccessor<Tile>& acc, int level, const Coord& g, int a, int& block, int& offset) {
    HATileInfo<Tile> info;
    Coord l;
    if (!acc.findVoxel(level, g, info, l) || !(info.mType & LEAF)) return false;
    offset = int(Tile::CoordAcc::localCoordToOffset(l));
    block = info.tile().mWallBlock;
    return isWallFace(info.tile().mCellType[offset], a);
}

// the slot's material point at x^n, x_t(b) = sum_k b_k x[t_k] with the sheet's current positions (material.x), in double
__device__ void MaterialPoint(const MaterialWalls& material, const WallSlot& slot, double p[3]) {
    const int3 tri = material.tris[slot.triangle];
    const float3 A = material.x[tri.x], B = material.x[tri.y], C = material.x[tri.z];
    p[0] = double(slot.b[0]) * A.x + double(slot.b[1]) * B.x + double(slot.b[2]) * C.x;
    p[1] = double(slot.b[0]) * A.y + double(slot.b[1]) * B.y + double(slot.b[2]) * C.y;
    p[2] = double(slot.b[0]) * A.z + double(slot.b[1]) * B.z + double(slot.b[2]) * C.z;
}

// whether the slot holds a triangle of the sheet (a test's synthetic wall holds -1)
__device__ bool SheetSlot(const MaterialWalls& material, const WallSlot& slot) { return slot.triangle >= 0 && slot.triangle < material.n_triangles; }

// The PREDECESSOR of the newest grid's wall on the face F along axis a of the column through the cell g of `level` (g's coordinates across
// a), S2 section 4.3 v0.5 as built after Task 17's fix round 2: of last's walls on the faces F - 1, F and F + 1 of that column (the CFL
// keeps a sheet within half a cell per step), each one identified with its material point (its slot in last's side table,
// material.last_blocks: triangle t and barycentric b, at x^n with the sheet's current positions), the one whose material point lies
// within 0.5 dx + 1e-3 dx of the current wall's triangle plane, |n_c . (p - x_F)| with n_c the normal of the current wall's triangle at
// x^n and x_F its crossing point (the current wall's slot in the newest grid's side table, material.current_blocks): a material point of
// the same sheet lies on it (up to the sheet's curvature over the step's motion), whatever its motion along the sheet, another sheet's a
// layer's gap away (a layer thinner than half a cell, whose two sheets' crossings shared a face of last, gives both walls of its cells
// that face: PresentSides); the nearest when several do (ties: the lower face). A slot without a triangle of the sheet (a test's
// synthetic wall) is no candidate. Its face index; kNoPredecessor when none does, when the face F is not a wall of the newest grid, or
// when a side table or the current wall's slot is missing
__device__ int Predecessor(const HATileAccessor<Tile>& acc, const HATileAccessor<Tile>& last, const MaterialWalls& material, int level, Coord g, int a,
                           int F, double dx) {
    if (material.last_blocks == nullptr || material.current_blocks == nullptr) return kNoPredecessor;
    g[a] = F;
    int block = -1, offset = 0;
    if (!GridWall(acc, level, g, a, block, offset) || block < 0) return kNoPredecessor;
    const WallSlot& current = wallSlot(material.current_blocks, block, a, offset);
    if (!SheetSlot(material, current)) return kNoPredecessor;
    const float3 nf = material.normals[current.triangle];
    const double n[3] = {nf.x, nf.y, nf.z};
    double xF[3];
    MaterialPoint(material, current, xF);
    const double reach = 0.5 * dx + 1e-3 * dx;
    int best = kNoPredecessor;
    double best_distance = 0;
    for (int f = F - 1; f <= F + 1; ++f) {
        g[a] = f;
        if (!GridWall(last, level, g, a, block, offset) || block < 0) continue;
        const WallSlot& slot = wallSlot(material.last_blocks, block, a, offset);
        if (!SheetSlot(material, slot)) continue;
        double p[3];
        MaterialPoint(material, slot, p);
        const double distance = fabs(n[0] * (p[0] - xF[0]) + n[1] * (p[1] - xF[1]) + n[2] * (p[2] - xF[2]));
        if (distance <= reach && (best == kNoPredecessor || distance < best_distance)) best = f, best_distance = distance;
    }
    return best;
}

// a cell's walls on the newest grid and their predecessors, per axis a: lo[a] for the wall on the cell's lower face along a (the cell is
// its c+, the present side +1 above it), hi[a] for the wall on its upper face (its c-, the present side -1 below it); kNoWall when the
// face is not a wall of the newest grid, else the wall's predecessor (Predecessor) or kNoPredecessor. shared[a]: the face of last that is
// both walls' predecessor (the cell lies in a layer thinner than half a cell, whose two sheets' crossings shared that face), else kNoWall
struct TraceSides {
    int lo[3], hi[3], shared[3];
};

// the leaf cell (info, l)'s TraceSides: its faces' wall bits on the newest grid (acc) and each wall's predecessor on last; none for a cell
// that is not of `level` (fine_level, the walls' level). A cell whose two walls along a have one predecessor F' (Task 17's fix round 4:
// last cannot resolve the layer between them) has shared[a] = F', and its trace samples the mean of last's two one-sided values at F'
// (TracedX); both walls keep F'
__device__ TraceSides PresentSides(const HATileAccessor<Tile>& acc, const HATileAccessor<Tile>& last, const MaterialWalls& material,
                                   const HATileInfo<Tile>& info, const Coord& l, int level) {
    TraceSides s;
    const Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
    const double dx = double(last.voxelSize(level));
    for (int a = 0; a < 3; ++a) {
        s.lo[a] = s.hi[a] = s.shared[a] = kNoWall;
        if (int(info.mLevel) != level) continue;
        if (WallOnSide(acc, info, l, a, -1)) s.lo[a] = Predecessor(acc, last, material, level, g, a, g[a], dx);
        if (WallOnSide(acc, info, l, a, +1)) s.hi[a] = Predecessor(acc, last, material, level, g, a, g[a] + 1, dx);
        if (s.lo[a] >= 0 && s.lo[a] == s.hi[a]) s.shared[a] = s.lo[a];   // a layer thinner than half a cell
    }
    return s;
}

// psi onto the cell's present sides (sides, PresentSides of the cell on the newest grid; S2 section 4.3 v0.5). Per axis a and per wall of
// the cell along a (its lower face's, the present side +1 above it, then its upper face's, -1 below it): when the leaf of last that holds
// psi is a cell of `level` whose face toward the present side (its upper face for +1, its lower face for -1) is a wall W of last, psi
// moves across W's plane onto the present side, 1e-3 dx beyond it (the clamp of SemiLagrangianAtWalls, wall_cross.cuh), if W is the
// previous position of the cell's wall: W lies at the predecessor's face F', or psi's column has no wall of last at F' (the predecessor's
// sheet, as far as psi's column tells, a tilted sheet's wall lying a face off in the next column), or the cell's wall has no predecessor
// (the fallback: v0.4's clamp, whose guard is gone). Never, though, a W at the face of the predecessor of the cell's other wall along a
// (a cell with walls on both faces): that is the other sheet's previous position, also where psi's column has no wall of last at F' (psi
// carried past the edge of the shorter of two layers) and for the fallback. A W elsewhere while psi's column has a wall of last at F' is
// another sheet's previous position (a sheet that departed, the far side of a layer) and is crossed freely: psi stays. A cell with walls
// on both faces applies both, so psi ends between the two predecessors' faces (the previous layer). In the cell's own column this
// crosses the predecessor's wall only; with one layer per column (a single sheet) every W, as v0.4. A cell whose side flipped since last's
// walls (the sheet passed its centre between the two builds) so samples its present side's x, not the other side's, whose jump is the
// cycle's accumulated gauge. An axis whose two walls share their predecessor (TraceSides::shared) is left alone: TracedX places psi on
// both sides of that face
__device__ void ClampToPresentSide(const HATileAccessor<Tile>& last, int level, const TraceSides& sides, Vec& psi) {
    const double dx = double(last.voxelSize(level));
    for (int a = 0; a < 3; ++a)
        for (int s = +1; s >= -1; s -= 2) {
            const int predecessor = s > 0 ? sides.lo[a] : sides.hi[a];
            if (predecessor == kNoWall || sides.shared[a] >= 0) continue;
            HATileInfo<Tile> info;
            Coord l;
            Vec frac;
            if (!last.findLeafVoxelAndFrac(psi, info, l, frac) || int(info.mLevel) != level) continue;
            if (!WallOnSide(last, info, l, a, s)) continue;
            Coord g = Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, l);
            const int w = s > 0 ? g[a] + 1 : g[a];   // W's face index along a
            if (w != predecessor) {
                if (w == (s > 0 ? sides.hi[a] : sides.lo[a])) continue;   // the cell's other wall's predecessor: the other sheet's
                if (predecessor != kNoPredecessor) {
                    g[a] = predecessor;
                    int block = -1, offset = 0;
                    if (GridWall(last, level, g, a, block, offset)) continue;   // another sheet's: psi's column has a wall of last at F'
                }
            }
            const double plane = double(w) * dx;
            psi[a] = T(s < 0 ? plane - 1e-3 * dx : plane + 1e-3 * dx);
        }
}

// the previous commit's x (xc_channel of last) at the one-step back-traced position of pos, a cell centre of the newest grid on its present
// sides: psi = SemiLagrangianBackwardPosition(last, pos, h, u_channel, u_node_channel) with last's u^n, moved onto the present sides
// (ClampToPresentSide, with the cell's TraceSides), sampled by SampleSameSide. Along an axis a whose two walls share their predecessor
// F' (a layer thinner than half a cell, which last does not resolve; S2 section 4.3 v0.5, Task 17's fix round 4) the mean of last's two
// one-sided values at F': psi placed 1e-3 dx below and above F''s plane, each sample clamped along the other axes; with k such axes the
// mean of the 2^k combinations, summed in double
__device__ float TracedX(const HATileAccessor<Tile>& last, int level, const Vec& pos, const TraceSides& sides, T h, int u_channel, int u_node_channel,
                         int xc_channel, int node_channel) {
    const Vec psi = SemiLagrangianBackwardPosition(last, pos, h, u_channel, u_node_channel);
    int shared[3], k = 0;
    for (int a = 0; a < 3; ++a)
        if (sides.shared[a] >= 0) shared[k++] = a;
    if (k == 0) {
        Vec p = psi;
        ClampToPresentSide(last, level, sides, p);
        return SampleSameSide(last, level, p, xc_channel, node_channel);
    }
    const double dx = double(last.voxelSize(level));
    double sum = 0;
    for (int m = 0; m < (1 << k); ++m) {   // each combination of the shared faces' sides
        Vec p = psi;
        for (int b = 0; b < k; ++b) {
            const double plane = double(sides.shared[shared[b]]) * dx;
            p[shared[b]] = T((m >> b) & 1 ? plane + 1e-3 * dx : plane - 1e-3 * dx);
        }
        ClampToPresentSide(last, level, sides, p);
        sum += double(SampleSameSide(last, level, p, xc_channel, node_channel));
    }
    return float(sum / double(1 << k));
}

// a thread per wall of the newest grid (its tiles at `level`): (xp-, xp+, k-, k+) at the wall's lower cell c- and owner c+, xp traced on
// last when trace (else 0), each cell on its present sides of the newest grid's walls; a traced wall without a predecessor (its owner's
// lower face) adds 1 to *no_predecessor, and one whose owner's two walls along its axis share their predecessor (the pair's lower wall:
// once per such cell) 1 to *shared_face (integer atomics: the counts do not depend on the order); c- in the owner's tile or in the
// neighbour leaf tile of the same level (the smallest wall without one into *error)
__global__ void GaugeWallKernel(HATileAccessor<Tile> acc, HATileAccessor<Tile> last, bool trace, MaterialWalls material, const HATileInfo<Tile>* tiles,
                                const int3* walls, int n, int level, T h, int u_channel, int u_node_channel, int xc_channel, int node_channel, float4* out,
                                int* error, int* no_predecessor, int* shared_face) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const int3 f = walls[w];
    const HATileInfo<Tile> plus = tiles[f.x];
    const Coord lp = Tile::CoordAcc::localOffsetToCoord(f.y);
    HATileInfo<Tile> minus = plus;
    Coord lm = lp;
    if (lp[f.z] > 0) {
        lm[f.z] -= 1;
    } else {
        Coord g = Tile::CoordAcc::composeGlobalCoord(plus.mTileCoord, lp);
        g[f.z] -= 1;
        acc.findVoxel(level, g, minus, lm);
        if (minus.empty() || !(minus.mType & LEAF)) {
            atomicMin(error, w);
            return;
        }
    }
    float xm = 0.f, xq = 0.f;
    if (trace) {   // each cell on its present sides of the newest grid's walls (along f.z: c- the - side, c+ the + side)
        const TraceSides sm = PresentSides(acc, last, material, minus, lm, level), sp = PresentSides(acc, last, material, plus, lp, level);
        if (sp.lo[f.z] == kNoPredecessor) atomicAdd(no_predecessor, 1);
        if (sp.shared[f.z] >= 0) atomicAdd(shared_face, 1);
        xm = TracedX(last, level, acc.cellCenter(minus, lm), sm, h, u_channel, u_node_channel, xc_channel, node_channel);
        xq = TracedX(last, level, acc.cellCenter(plus, lp), sp, h, u_channel, u_node_channel, xc_channel, node_channel);
    }
    out[w] = make_float4(xm, xq, CellKinetic(acc, minus, lm, u_channel), CellKinetic(acc, plus, lp, u_channel));
}

// a block per tile: on a leaf tile, out_channel := x_channel - xp - h k on each INTERIOR cell (in double, rounded to float once), 0 on
// the others; xp traced on last when trace (else 0), each cell on its present sides of the newest grid's walls
__global__ void GaugeFieldKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* tiles, HATileAccessor<Tile> last, bool trace, MaterialWalls material,
                                 int level, double h, int x_channel, int u_channel, int u_node_channel, int xc_channel, int node_channel, int out_channel) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        float P = 0.f;
        if ((tile.mCellType[c] & kCellTypeBits) == INTERIOR) {
            const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
            double xp = 0;
            if (trace) {   // the cell on its present sides of the newest grid's walls, as GaugeWallKernel takes c- and c+
                const TraceSides sides = PresentSides(acc, last, material, info, l, level);
                xp = double(TracedX(last, level, acc.cellCenter(info, l), sides, T(h), u_channel, u_node_channel, xc_channel, node_channel));
            }
            P = float(double(tile.mData[x_channel][c]) - xp - h * double(CellKinetic(acc, info, l, u_channel)));
        }
        tile.mData[out_channel][c] = P;
    }
}

// a block per tile: on a leaf tile, channel to := channel from
__global__ void CopyChannelKernel(const HATileInfo<Tile>* tiles, int from, int to) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) tile.mData[to][c] = tile.mData[from][c];
}

// ------------------------------------------------------------------------------------------------ S7 A11, A13 (the plan's Task 10)
// The device path's kernels: each expression as the host loop of 83a5db6 writes it, operand for operand (air_solver.cu's robin_solve
// :481-484, :492-493, :512-522 at 83a5db6; WriteDatum's loop; ReadJ's loop; WarmStartJ's loop; the probe's loops, air_solver.cu
// :665-671, :684-691). nvcc contracts a product followed by an addition into an fma: where the host rounds a product before an
// addition, the kernels write __dmul_rn / __dadd_rn; the others have no product followed by an addition (the crosscheck proves the bits,
// kCheckRobinDevice)

// one thread: the record's last Robin solve's words reset at the solve's start (its nu word to kNoStepError)
__global__ void ResetSweepWordsKernel(air::StepRecord* rec) {
    rec->last_robin.solve = air::SolveSlot{};
    rec->last_robin.nu_bad_wall = air::kNoStepError;
    rec->last_robin.pad = 0;
    rec->last_robin.nu_bad[0] = rec->last_robin.nu_bad[1] = 0;
}

// the input check of air_solver.cu:481-484, deferred (A2): the first bad wall's id into the record
__global__ void RobinInputKernel(int n, const double* sigma, const double* beta, air::StepRecord* rec) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w < n && (!(beta[w] > 0) || !isfinite(sigma[w]))) atomicMin(&rec->error[air::kErrRobinInput], w);
}

// sigma_air = sigma~ - (J_prev,mat + K) / beta (air_solver.cu:493 at 83a5db6); the datum u_f = float(tau sigma_air) and gamma_f = float(rho
// A tau^2 sqrt(A) / beta) (WriteDatum's loop), in the host's operand order
__global__ void RobinDatumKernel(int n, const air::Wall* walls, const double* sigma, const double* beta, const double* J_prev, const double* K, double rho,
                                 double* sigma_air, float* u, float* gamma) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall& f = walls[w];
    const double sa = sigma[w] - (J_prev[w] + K[w]) / beta[w];
    sigma_air[w] = sa;
    u[w] = float(f.tau * sa);
    gamma[w] = float(rho * f.area * f.tau * f.tau * sqrt(f.area) / beta[w]);
}

// after the solve: J_x = rho tau A (x+ - x-) (ReadJ's loop), J = J_x - J_prev,mat - K, nu = sigma~ + J / beta and the check against
// sigma_air + J_x / beta (air_solver.cu:512-521 at 83a5db6), its first failing wall into the record (the solve's word, and the step's
// when defer_nu: the device call's failure is thrown at the step's end; the host call throws its own at once and leaves the step's word
// as it was, so that an earlier device call's deferred failure stays pending: S7 phase 1's final review, fix round B)
__global__ void RobinReadoutKernel(int n, const air::Wall* walls, const float2* sides, const double* sigma, const double* sigma_air, const double* beta,
                                   const double* J_prev, const double* K, double rho, double* J_x, double* J_out, double* nu_out, air::StepRecord* rec,
                                   bool defer_nu) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall& f = walls[w];
    const double jx = rho * f.tau * f.area * (double(sides[w].y) - double(sides[w].x));
    // S7 Task 11 (folded from Task 10's review, M-1): the product jx meets the subtractions in __dadd_rn, so that no compiler may fuse them
    // (the host's J = jx - J_prev - K, operand for operand; nvcc left them unfused by its own choice before)
    const double J = __dadd_rn(__dadd_rn(jx, -J_prev[w]), -K[w]);
    const double nu = sigma[w] + J / beta[w], nu_air = sigma_air[w] + jx / beta[w];
    const double scale = fabs(sigma[w]) + fabs(sigma_air[w]) + fabs(jx / beta[w]) + fabs(J / beta[w]);
    if (!(fabs(nu - nu_air) <= 1e-12 * scale)) {
        if (defer_nu) atomicMin(&rec->error[air::kErrNuCheck], w);
        atomicMin(&rec->last_robin.nu_bad_wall, w);
    }
    J_x[w] = jx;
    J_out[w] = J;
    nu_out[w] = nu;
}

// one thread: the failing walls' values for the two messages, recomputed with the same expressions: robin_bad = {beta, sigma~} of
// error[kErrRobinInput] when this solve's input is bad there (an earlier solve's wall keeps its values), nu_bad = {nu, nu_air} of
// error[kErrNuCheck] when it is this solve's first failing wall (defer_nu only: a host call leaves the step's values as they were, fix
// round B), and this solve's nu word's values into the sweep words
__global__ void RobinReportKernel(const air::Wall* walls, const float2* sides, const double* sigma, const double* sigma_air, const double* beta,
                                  const double* J_prev, const double* K, double rho, air::StepRecord* rec, bool defer_nu) {
    const int bi = rec->error[air::kErrRobinInput];
    if (bi != air::kNoStepError && (!(beta[bi] > 0) || !isfinite(sigma[bi]))) rec->robin_bad[0] = beta[bi], rec->robin_bad[1] = sigma[bi];
    const int w = rec->last_robin.nu_bad_wall;
    if (w != air::kNoStepError) {
        const air::Wall& f = walls[w];
        const double jx = rho * f.tau * f.area * (double(sides[w].y) - double(sides[w].x));
        const double J = __dadd_rn(__dadd_rn(jx, -J_prev[w]), -K[w]);   // S7 Task 11 (Task 10's review M-1): as RobinReadoutKernel's
        const double nu = sigma[w] + J / beta[w], nu_air = sigma_air[w] + jx / beta[w];
        rec->last_robin.nu_bad[0] = nu, rec->last_robin.nu_bad[1] = nu_air;
        if (defer_nu && rec->error[air::kErrNuCheck] == w) rec->nu_bad[0] = nu, rec->nu_bad[1] = nu_air;
    }
}

// the warm start's J0_f = rho tau A (P+ - P-) (WarmStartJ's loop), from WarmStartKernel's sides
__global__ void WarmStartJKernel(int n, const air::Wall* walls, const float2* sides, double rho, double* J0) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall& f = walls[w];
    J0[w] = rho * f.tau * f.area * (double(sides[w].y) - double(sides[w].x));
}

// the probe's right-hand side terms of direction d (air_solver.cu:665-671 at 83a5db6): nu^(d)_f = n_t's component d, as a double, and
// (A tau nu, -(A tau nu)) as floats, 0 on a side whose component is a pocket (the open components come first, below n_open)
__global__ void ProbeRhsKernel(int n, int d, const air::Wall* walls, const float3* normals, const int2* comp, int n_open, double* nu_out, float2* values) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall& f = walls[w];
    const float3 nt = normals[f.triangle];
    const double nu = d == 0 ? nt.x : (d == 1 ? nt.y : nt.z);
    nu_out[size_t(d) * n + w] = nu;
    const double flux = f.area * f.tau * nu;   // A_f tau_f nu_f, s = +1 for c-, -1 for c+
    const int2 c = comp[w];
    values[w] = make_float2(c.x < n_open ? float(flux) : 0.f, c.y < n_open ? float(-flux) : 0.f);
}

// (C^T q^(d))_f = rho tau A (x+ - x-) (ReadJ's loop), e = -nu^(d)_f (C^T q^(d))_f, term_f += e in the order of the directions (air_solver.cu
// :684-686 at 83a5db6), m_a,f = max(0, term_f) after the last (std::max(0.0, t): NaN and -0 give 0); the intrinsics keep nvcc from fusing
// -nu * CTq into the addition (the host rounds the product first)
__global__ void ProbeTermKernel(int n, int d, const air::Wall* walls, const float2* sides, double rho, const double* nu, double* ctq_out, double* e_out,
                                double* term, double* m_a) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall& f = walls[w];
    const double ctq = rho * f.tau * f.area * (double(sides[w].y) - double(sides[w].x));
    ctq_out[size_t(d) * n + w] = ctq;
    const double e = __dmul_rn(-nu[size_t(d) * n + w], ctq);
    e_out[size_t(d) * n + w] = e;
    const double t = __dadd_rn(d == 0 ? 0.0 : term[w], e);
    term[w] = t;
    if (d == 2) m_a[w] = (0.0 < t) ? t : 0.0;
}

// four threads, each one sum in the walls' order from 0.0 (the host's ProbeInfo sums, air_solver.cu:687 and :691 at 83a5db6): M[0], M[1],
// M[2] over e and the sum of m_a
__global__ void ProbeSumsKernel(int n, const double* e, const double* m_a, air::StepRecord* rec) {
    const int k = threadIdx.x;
    if (k >= 4) return;
    const double* v = k < 3 ? e + size_t(k) * n : m_a;
    double s = 0.0;
    for (int w = 0; w < n; ++w) s = __dadd_rn(s, v[w]);
    if (k < 3) rec->probe_M[k] = s;
    else rec->probe_m_a_sum = s;
}

// one thread: a synchronous solve's result into its slot (and its copy), from the host's values; S7 phase 2 Task 3: its tolerance into
// *tol_out (rel, or *rel_d: the value the loop downloaded) and the warm count
__global__ void HostSlotKernel(int iters, int converged, double residual, air::SolveSlot* slot, air::SolveSlot* copy, double rel, const double* rel_d,
                               double* tol_out, int warm, int* warm_count) {
    air::SolveSlot s;
    s.iters = iters, s.converged = converged, s.residual = residual;
    *slot = s;
    if (copy) *copy = s;
    if (tol_out) *tol_out = rel_d ? *rel_d : rel;
    if (warm_count && warm) *warm_count += 1;
}

// S7 phase 2 Task 3: one thread, the host commit's warm start counted
__global__ void CountWarmKernel(int* warm_count) { *warm_count += 1; }

// S7 phase 2 Task 3 (spec 7.3 (i), P-RB6): sweep 0's x0, a block per tile of grid (LEAF tiles only); last's LEAF tile at the same level and
// coordinates copied (times s), else each cell sampled at the leaf of last that holds it (SampleLeaf); s == 0 (or no last) writes zeros
__global__ void WarmSampleKernel(const HATileInfo<Tile>* tiles, HATileAccessor<Tile> last, bool has_last, double s, int xc_channel, int x_channel) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    const bool zero = !has_last || s == 0.0;
    HATileInfo<Tile> same;
    if (!zero) same = last.tileInfoCopy(info.mLevel, info.mTileCoord);
    const bool fast = !zero && !same.empty() && (same.mType & LEAF);
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        float v = 0.f;
        if (!zero && (tile.type(c) & INTERIOR)) {
            const float xc = fast ? same.tile().mData[xc_channel][c]
                                  : SampleLeaf(last, info.mLevel, Tile::CoordAcc::composeGlobalCoord(info.mTileCoord, Tile::CoordAcc::localOffsetToCoord(c)),
                                               xc_channel);
            v = float(double(xc) * s);
        }
        tile.mData[x_channel][c] = v;
    }
}

// S7 phase 2 Task 3: channel's values on the LEAF tiles to (to_buffer) or from buffer (tile t's at t * 512), the other tiles left alone
__global__ void LeafBufferKernel(const HATileInfo<Tile>* tiles, int channel, float* buffer, int to_buffer) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    float* b = buffer + size_t(blockIdx.x) * Tile::SIZE;
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        if (to_buffer) b[c] = tile.mData[channel][c];
        else tile.mData[channel][c] = b[c];
    }
}

// S7 phase 2 Task 3: the reference solve's nu, RobinReadoutKernel's expressions (J_x, J, nu) without its check
__global__ void ReferenceNuKernel(int n, const air::Wall* walls, const float2* sides, const double* sigma, const double* beta, const double* J_prev,
                                  const double* K, double rho, double* nu_out) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall& f = walls[w];
    const double jx = rho * f.tau * f.area * (double(sides[w].y) - double(sides[w].x));
    const double J = __dadd_rn(__dadd_rn(jx, -J_prev[w]), -K[w]);   // RobinReadoutKernel's (Task 10's review M-1)
    nu_out[w] = sigma[w] + J / beta[w];
}

// S7 phase 2 Task 3: one thread, a solve's iterations into *out (the CG graph's record's, or the loop's host value)
__global__ void IterationsKernel(const CgRecord* rec, int iters, int* out) { *out = rec ? rec->it : iters; }

// ------------------------------------------------------------------------------------- S7 phase 2 Task 10: the device commit's kernels
// commit(w_c, J_c)'s host statements (air_solver.cu's commit_body at 6ce7072: :1010-1011's input check, :1025's WriteDatum (robin.cu:727,
// the kCommit line), :1052-1059's readout loop, :1061's MomTan (robin.cu:762-776)), operand for operand

// the input check of commit_body's loop, deferred (A2): the first wall whose w_c is not finite into the record; the datum u_f = float(w_c,f)
// - float(correction_f) with the correction 0 of a step without a pocket (CorrectPockets: dc = c(c-) - c(c+) = 0 - 0), gamma_f = 0 (closed:
// the beta -> infinity limit)
__global__ void CommitDatumKernel(int n, const double* w_c, float* u, float* gamma, air::StepRecord* rec) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const double v = w_c[w];
    if (!isfinite(v)) atomicMin(&rec->error[air::kErrCommitInput], w);
    u[w] = float(v) - 0.f;   // robin.cu:727: float(values[w]) - float(correction[w]), the correction 0 without a pocket
    gamma[w] = 0.f;          // closed (the beta -> infinity limit)
}

// one thread: the w_c of error[kErrCommitInput]'s wall, for the message
__global__ void CommitBadKernel(const double* w_c, air::StepRecord* rec) {
    const int w = rec->error[air::kErrCommitInput];
    if (w != air::kNoStepError) rec->commit_bad = w_c[w];
}

// J_x = rho tau A (x+ - x-) (ReadJ's loop, robin.cu:757: products only), J_c = (J_x - J_prev,mat) - K (commit_body's :1056), the step's
// jump of P in x's units D = (x+ - x-) - gauge_jump (:1057), and MomTan's per-wall terms (robin.cu:772-773) for CommitSumsKernel's sums:
// mom[a n + w] = jump * (tau n_a - [a == axis]) with jump = rho A D, each product rounded once as the host's (the sum's addend, the host's
// `jump * (...)`); a wall whose triangle is not one of the sheet's n_tri into error[kErrCommitTriangle] (MomTan's throw, deferred; its
// terms 0: the step's end throws before any sum is read). The per-wall terms are computed here, in parallel, and not in the sums' loop:
// a single thread loading each wall's triangle and then its normal (a dependent load) took about 2 ms a step on E4's 3,400 walls
// (Task 10's first windows and its trace, the report's ruling)
__global__ void CommitReadoutKernel(int n, const air::Wall* walls, const float2* sides, const double* J_prev, const double* K,
                                    const double* gauge_jump, double rho, const float3* normals, int n_tri, double* J_x, double* J_c, double* jumps,
                                    double* mom, air::StepRecord* rec) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const air::Wall f = walls[w];
    const double d = double(sides[w].y) - double(sides[w].x);
    const double jx = rho * f.tau * f.area * d;                       // ReadJ's loop, robin.cu:757 (products only: nothing to contract)
    J_x[w] = jx;
    J_c[w] = __dadd_rn(__dadd_rn(jx, -J_prev[w]), -K[w]);             // air_solver.cu's commit_body: J_x - J_prev_mat - K
    const double D = __dadd_rn(d, -gauge_jump[w]);                    // (x+ - x-) - gauge_jump
    jumps[w] = D;
    if (f.triangle < 0 || f.triangle >= n_tri) {
        atomicMin(&rec->error[air::kErrCommitTriangle], w);
        mom[w] = mom[size_t(n) + w] = mom[2 * size_t(n) + w] = 0.0;
        return;
    }
    const float3 nt = normals[f.triangle];
    const double nv[3] = {double(nt.x), double(nt.y), double(nt.z)};   // MomTan's n[3] = {nt.x, nt.y, nt.z}
    const double jump = __dmul_rn(__dmul_rn(rho, f.area), D);          // robin.cu:772: rho * f.area * jumps[w]
    for (int a = 0; a < 3; ++a) {
        const double t = __dadd_rn(__dmul_rn(f.tau, nv[a]), -(a == f.axis ? 1.0 : 0.0));   // :773's factor
        mom[size_t(a) * n + w] = __dmul_rn(jump, t);                                         // the addend of m[a] += jump * (...)
    }
}

// four threads, each one sum in the walls' order from 0.0 over a contiguous array (P-RB15, ProbeSumsKernel's form): thread 0 J_norm =
// sum |J_c,f| (commit_body's J_norm += std::abs(J[w])), threads 1 to 3 MomTan's m[a] += (its per-wall term, CommitReadoutKernel's); thread
// 0 writes commit_on_device. Not one instruction stream in every thread: the pointer and fabs selects on k == 0 are predicated, the final
// store branches on k; the loads are independent of the sums, so the walls' order inside each sum is the only order that matters
__global__ void CommitSumsKernel(int n, const double* J_c, const double* mom, air::StepRecord* rec) {
    const int k = threadIdx.x;   // 0: J_norm; 1, 2, 3: mom's component k - 1
    if (k >= 4) return;
    const double* v = k == 0 ? J_c : mom + size_t(k - 1) * n;
    double s = 0.0;
    for (int w = 0; w < n; ++w) {
        const double x = v[w];
        s = __dadd_rn(s, k == 0 ? fabs(x) : x);                       // J_norm += std::abs(J[w]); m[a] += jump * (...)
    }
    if (k == 0) rec->commit_J_norm = s, rec->commit_on_device = 1;
    else rec->commit_mom[k - 1] = s;
}

// the device walls must be the list's
void CheckWalls(const RobinState& state, const std::vector<air::Wall>& walls, const char* what) {
    if (state.walls.size() != walls.size())
        throw std::logic_error(fmt::format("air robin: {}: {} walls on the device, {} in the list (UploadWalls after the build)", what, state.walls.size(),
                                           walls.size()));
}

std::string WallName(const std::vector<air::Wall>& walls, int w) {
    return fmt::format("wall {} (tile {}, cell {}, axis {})", w, walls[w].tile, walls[w].cell, walls[w].axis);
}

}  // namespace

void UploadWalls(RobinState& state, int wall_level, const std::vector<air::Wall>& walls, const SheetWalls* sheet) {
    state.wall_level = wall_level;
    thrust::host_vector<int3> faces(walls.size());
    for (size_t w = 0; w < walls.size(); ++w) faces[w] = make_int3(walls[w].tile, walls[w].cell, walls[w].axis);
    AssignGrown(state.walls, faces.begin(), faces.end(), "the Robin state's walls");   // S7 A3, P1: was state.walls = faces
    SizeDeviceArrays(state, int(walls.size()));   // S7 A11, A13 (Task 10): the device path's arrays, grown only
    state.tri_solid.clear();
    if (sheet && sheet->n_triangles > 0) {
        ResizeGrown(state.tri_solid, size_t(sheet->n_triangles), "the triangles' solid flags");   // S7 P1: noted
        TriSolidKernel<<<Blocks(sheet->n_triangles), 256>>>(Ptr(sheet->tris), sheet->n_triangles, Ptr(sheet->known), Ptr(state.tri_solid));
        CheckCuda("the triangles' solid flags");
    }
}

void WriteBuildDatum(HADeviceGrid<Tile>& grid, int wall_level, const WallBlock* blocks, int u_channel) {
    if (blocks == nullptr || wall_level < 0 || wall_level >= int(grid.mNumLayers) || grid.hNumTiles[wall_level] == 0) return;
    BuildDatumKernel<<<int(grid.hNumTiles[wall_level]), 128>>>(Ptr(grid.dTileArrays[wall_level]), blocks, u_channel);
    CheckCuda("the build's datum");
}

std::vector<float> WriteDatum(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, const std::vector<air::Wall>& walls, DatumMode mode,
                              const double* values, const double* beta, const double* correction, double rho, int u_channel) {
    CheckWalls(state, walls, "the datum write");
    const int n = int(walls.size());
    std::vector<float> u(n), gamma(n, 0.f);
    for (int w = 0; w < n; ++w) {
        const air::Wall& f = walls[w];
        if (mode == DatumMode::kRobin) {
            u[w] = float(f.tau * values[w]);
            // gamma = rho kappa delta / A with kappa = A^2 tau^2 / beta: rho A tau^2 delta / beta, delta = dx_b = sqrt(A)
            gamma[w] = float(rho * f.area * f.tau * f.tau * std::sqrt(f.area) / beta[w]);
        } else {   // both rounded to float first: a correction equal to w_c to float precision leaves exactly 0
            u[w] = float(values[w]) - (correction ? float(correction[w]) : 0.f);
        }
    }
    if (n == 0) return gamma;
    AssignGrown(state.values, u.begin(), u.end(), "the Robin state's datum values");   // S7 A3, P1: were state.values.assign and state.gammas.assign
    AssignGrown(state.gammas, gamma.begin(), gamma.end(), "the Robin state's gammas");
    // S7 A2: a wall without its bit or block goes into the record's word, read at the step's end (no synchronous read here)
    WriteDatumKernel<<<Blocks(n), 256>>>(Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, Ptr(state.values), Ptr(state.gammas), blocks,
                                         u_channel, ErrorWord(state, air::kErrDatumWall, "the datum write"));
    CheckCuda("the datum write");
    return gamma;
}

void ReadWallSides(HADeviceGrid<Tile>& grid, RobinState& state, int channel, std::vector<float2>& sides) {
    const int n = int(state.walls.size());
    sides.resize(n);
    if (n == 0) return;
    ResizeGrown(state.sides, size_t(n), "the walls' sides");   // S7 P1: noted
    WallSidesKernel<<<Blocks(n), 256>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, channel,
                                        Ptr(state.sides), ErrorWord(state, air::kErrSidesNotLeaf, "the walls' sides"));
    CheckCuda("the walls' sides");
    thrust::copy(state.sides.begin(), state.sides.end(), sides.begin());
}

std::vector<double> ReadJ(HADeviceGrid<Tile>& grid, RobinState& state, const std::vector<air::Wall>& walls, double rho, int channel,
                          std::vector<float2>* sides_out) {
    CheckWalls(state, walls, "J");
    std::vector<float2> sides;
    ReadWallSides(grid, state, channel, sides);
    std::vector<double> J(walls.size());
    for (size_t w = 0; w < walls.size(); ++w) J[w] = rho * walls[w].tau * walls[w].area * (double(sides[w].y) - double(sides[w].x));
    if (sides_out) *sides_out = sides;
    return J;
}

// S7 phase 2 Task 10: MomTan's loop as it was (its statements unchanged and in their order), its three sums returned; MomTan their norm
void MomTanSums(const SheetWalls& sheet, const std::vector<air::Wall>& walls, const std::vector<double>& jumps, double rho, double m[3]) {
    if (jumps.size() != walls.size()) throw std::logic_error("air robin: mom_tan: a jump per wall");
    m[0] = m[1] = m[2] = 0;
    if (walls.empty()) return;
    const thrust::host_vector<float3> normals = sheet.normals;
    for (size_t w = 0; w < walls.size(); ++w) {
        const air::Wall& f = walls[w];
        if (f.triangle < 0 || f.triangle >= int(normals.size())) throw std::logic_error("air robin: mom_tan: " + WallName(walls, int(w)) + " has no triangle of the sheet");
        const float3 nt = normals[f.triangle];
        const double n[3] = {nt.x, nt.y, nt.z};
        const double jump = rho * f.area * jumps[w];   // A_f (q(c-) - q(c+)) of the step's pressure impulse q
        for (int a = 0; a < 3; ++a) m[a] += jump * (f.tau * n[a] - (a == f.axis ? 1.0 : 0.0));
    }
}

double MomTan(const SheetWalls& sheet, const std::vector<air::Wall>& walls, const std::vector<double>& jumps, double rho) {
    double m[3];
    MomTanSums(sheet, walls, jumps, rho, m);
    if (walls.empty()) return 0;
    return std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
}

void WallOnlyRhs(HADeviceGrid<Tile>& grid, RobinState& state, const std::vector<float2>& values, int b_channel) {
    const int n = int(state.walls.size());
    if (int(values.size()) != n) throw std::logic_error("air robin: the probe's right-hand side: a pair of terms per wall");
    const int n_tiles = int(grid.dAllTiles.size());
    if (n_tiles > 0) ZeroLeafChannelKernel<<<n_tiles, 128>>>(Ptr(grid.dAllTiles), b_channel);
    CheckCuda("the probe's right-hand side: zero");
    if (n == 0) return;
    AssignGrown(state.probe_values, values.begin(), values.end(), "the probe's values");   // S7 A3, P1: was state.probe_values.assign(...)
    int* const error = ErrorWord(state, air::kErrProbeRhs, "the probe's right-hand side");
    for (int axis = 0; axis < 3; ++axis)
        for (int lower = 0; lower < 2; ++lower)
            WallTermKernel<<<Blocks(n), 256>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, axis,
                                               lower, Ptr(state.probe_values), b_channel, error);
    CheckCuda("the probe's right-hand side");
}

void ZeroComponentCells(HADeviceGrid<Tile>& grid, const ComponentIndex& index, int first, int channel, cudaStream_t stream) {
    if (&grid != index.grid) throw std::logic_error("air robin: the pockets' mask: the grid is not the one the components label");
    if (first < 0 || first > index.n) throw std::logic_error("air robin: the pockets' mask: no such component");
    const thrust::host_vector<int> offsets(index.seg_offsets.begin() + first, index.seg_offsets.begin() + first + 1);
    const int from = offsets[0], m = int(index.cell_order.size());
    if (from >= m) return;
    ZeroCellsKernel<<<Blocks(m - from), 256, 0, stream>>>(Ptr(index.leaf_tiles), Ptr(index.cell_order), from, m, channel);
    CheckCuda("the pockets' mask");
}

void EnsureNeighborTiles(HADeviceGrid<Tile>& grid) {
    if (grid.mNeighborGeneration != grid.mGeneration) {   // S7 A4: once per generation (the neighbour pointers depend on the topology
        CalculateNeighborTiles(grid);                      // alone, unchanged between syncs: HAGrid.h's mGeneration)
        grid.mNeighborGeneration = grid.mGeneration;
    }
}

SolveResult SolveWallsClosed(GMGSolver& solver, HADeviceGrid<Tile>& grid, double tol, int level_iters, int cycle, int coarsest_iters) {
    EnsureNeighborTiles(grid);
    // FluidEuler::projectSolve's solver (S7 A3: the caller's, FluidEuler::mSolver, was a GMGSolver(1., 1.) per solve) and settings
    solver.wall_blocks = nullptr;   // every wall-bit face closed
    solver.components = nullptr;    // no recentring
    solver.warm_start = false;      // S7 phase 2 Task 3: the probe stays cold (x := 0) ...
    solver.rel_device = nullptr;    // ... at its host tolerance
    solver.cycle = cycle;           // S7 phase 2 Task 4 (P-RB10): the air's multigrid settings (were 1, 10 and the V-cycle)
    const SolveResult result = solver.solve(grid, false, 1000, tol, level_iters, coarsest_iters, 1, false);
    CheckCuda("the probe's solve");
    return result;
}

std::vector<double> ReadQ(const ComponentTable& table, const std::vector<air::Wall>& walls, const double* w, const std::vector<double>& solid_flux) {
    const int n = int(table.comp.size());
    if (table.wall_components.size() != walls.size() || int(solid_flux.size()) != n)
        throw std::logic_error(fmt::format("air robin: Q: {} walls in the table for {} in the list, {} solid fluxes for {} components",
                                           table.wall_components.size(), walls.size(), solid_flux.size(), n));
    std::vector<double> Q(n, 0.0);
    for (size_t f = 0; f < walls.size(); ++f) {
        const int minus = table.wall_components[f].first, plus = table.wall_components[f].second;
        if (minus == plus) continue;   // s = 0: both sides in one component
        const double flux = walls[f].area * w[f];
        Q[minus] += flux;   // s = +1: f is the upper face of c-, an outflow of c-'s component for w > 0
        Q[plus] -= flux;    // s = -1: f is the lower face of c+
    }
    for (int k = 0; k < n; ++k) Q[k] += solid_flux[k];
    return Q;
}

std::vector<double> ComponentMeans(HADeviceGrid<Tile>& grid, int channel, const ComponentIndex& index) {
    std::vector<double> sums;
    ComponentChannelSums(grid, channel, index, &sums);
    const thrust::host_vector<int> offsets = index.seg_offsets;
    for (int k = 0; k < index.n; ++k) sums[k] /= double(offsets[k + 1] - offsets[k]);
    return sums;
}

void SetRecentreFlags(ComponentIndex& index, const ComponentTable& table, const std::vector<float>* gamma) {
    const int n = index.n;
    if (int(table.comp.size()) != n) throw std::logic_error("air robin: the recentring flags: the table is not the index's");
    // the groups: a union-find over the Robin walls (gamma > 0) between two components, a group's root its lowest component;
    // at the commit (no gamma) every component is a group of its own
    std::vector<int> parent(n);
    std::iota(parent.begin(), parent.end(), 0);
    auto find = [&](int k) {
        while (parent[k] != k) k = parent[k] = parent[parent[k]];
        return k;
    };
    if (gamma) {
        if (gamma->size() != table.wall_components.size()) throw std::logic_error("air robin: the recentring flags: a gamma per wall");
        for (size_t f = 0; f < gamma->size(); ++f) {
            const int minus = table.wall_components[f].first, plus = table.wall_components[f].second;
            if (minus == plus || !((*gamma)[f] > 0)) continue;
            const int a = find(minus), b = find(plus);
            if (a != b) parent[std::max(a, b)] = std::min(a, b);
        }
    }
    // a group with an open component is not recentred; a group without one is, as one unit
    std::vector<char> group_open(n, 0);
    for (int k = 0; k < n; ++k) group_open[find(k)] |= table.comp[k].open ? 1 : 0;
    std::vector<int> rep(n);
    std::vector<uint8_t> flags(n);
    for (int k = 0; k < n; ++k) rep[k] = find(k), flags[k] = group_open[rep[k]] ? 0 : 1;
    SetRecentreGroups(index, rep, flags);
}

PocketCorrection CorrectPockets(const ComponentTable& table, const std::vector<air::Wall>& walls, const std::vector<double>& Q,
                                const std::vector<double>& solid_abs_flux, double h, std::vector<double>& w) {
    const int n = int(table.comp.size());
    if (int(Q.size()) != n || int(solid_abs_flux.size()) != n || w.size() != walls.size() || table.wall_components.size() != walls.size())
        throw std::logic_error("air robin: the pocket correction: the sizes of Q, the solids' flux, w and the table do not match");
    PocketCorrection out;
    out.c.assign(n, 0.0);
    auto pocket = [&](int k) { return table.comp[k].open == 0; };

    // the groups of pockets that share walls (union-find; a group's root is its lowest pocket), and which touch an open one
    std::vector<int> parent(n);
    std::iota(parent.begin(), parent.end(), 0);
    auto find = [&](int k) {
        while (parent[k] != k) k = parent[k] = parent[parent[k]];
        return k;
    };
    std::vector<char> open_wall(n, 0);
    for (const std::tuple<int, int, double>& shared : table.shared_area) {
        const int p = std::get<0>(shared), q = std::get<1>(shared);
        if (pocket(p) && pocket(q)) {
            const int a = find(p), b = find(q);
            if (a != b) parent[std::max(a, b)] = std::min(a, b);
        } else if (pocket(p)) {
            open_wall[p] = 1;
        } else if (pocket(q)) {
            open_wall[q] = 1;
        }
    }
    std::vector<char> group_open(n, 0);
    std::vector<double> group_Q(n, 0.0), group_AW(n, 0.0), group_wmax(n, 0.0), group_solid(n, 0.0);
    for (int k = 0; k < n; ++k) {
        if (!pocket(k)) continue;
        const int r = find(k);
        group_open[r] |= open_wall[k];
        group_Q[r] += Q[k];
        group_AW[r] += table.comp[k].area_W;
        group_solid[r] += solid_abs_flux[k];
        const double leak = h * std::abs(Q[k]);   // the volume the correction removes, CM section 5.5
        out.leak_sum += leak;
        out.leak_max = std::max(out.leak_max, leak);
    }
    for (size_t f = 0; f < walls.size(); ++f)
        for (const int k : {table.wall_components[f].first, table.wall_components[f].second})
            if (pocket(k)) group_wmax[find(k)] = std::max(group_wmax[find(k)], std::abs(w[f]));

    // a sealed group's net flux must vanish; its root is grounded
    std::vector<int> unknown(n, -1);
    for (int k = 0; k < n; ++k) {
        if (!pocket(k)) continue;
        const int r = find(k);
        if (!group_open[r] && r == k) {
            ++out.n_sealed;
            // the walls' w are doubles; the solids' face velocities floats, whose balance a solid keeps to 1e-6 of its flux
            // (src/air/boundaries.h): a dryer inside a sealed group nets its outlet against its intake to float rounding
            if (!(std::abs(group_Q[r]) <= 1e-9 * group_AW[r] * group_wmax[r] + 1e-6 * group_solid[r])) {
                std::string members;
                for (int j = 0; j < n; ++j)
                    if (pocket(j) && find(j) == r) members += (members.empty() ? "" : ", ") + std::to_string(j);
                throw std::runtime_error(fmt::format("scene error: sealed group with net inflow: the pockets {} (no wall to an open component) take a net flux "
                                                     "of {:.6e} m^3/s through their walls and solid faces, more than 1e-9 x their wall area {:.6e} m^2 x "
                                                     "max |w| {:.6e} m/s + 1e-6 x the sum {:.6e} m^3/s of |A_f u_f| over their solid faces (a solid pumping "
                                                     "into a sealed region, CM section 5.5)",
                                                     members, group_Q[r], group_AW[r], group_wmax[r], group_solid[r]));
            }
            continue;
        }
        unknown[k] = out.n_unknowns++;
    }

    // G c = Q over the unknowns, in double
    const int m = out.n_unknowns;
    if (m > 0) {
        std::vector<double> G(size_t(m) * m, 0.0), q(m), c;
        for (int k = 0; k < n; ++k)
            if (unknown[k] >= 0) G[size_t(unknown[k]) * m + unknown[k]] = table.comp[k].area_W, q[unknown[k]] = Q[k];
        for (const std::tuple<int, int, double>& shared : table.shared_area) {
            const int a = unknown[std::get<0>(shared)], b = unknown[std::get<1>(shared)];
            if (a >= 0 && b >= 0) G[size_t(a) * m + b] -= std::get<2>(shared), G[size_t(b) * m + a] -= std::get<2>(shared);
        }
        if (!SolveLDLT(m, G, q, c))
            throw std::logic_error(fmt::format("air robin: the pocket correction: G c = Q over {} pockets has no solution", m));
        for (int k = 0; k < n; ++k)
            if (unknown[k] >= 0) out.c[k] = c[unknown[k]];
    }

    // w_f -= sum_P s_{P,f} c_P = c(c-) - c(c+)
    out.dc.assign(walls.size(), 0.0);
    for (size_t f = 0; f < walls.size(); ++f) {
        const int minus = table.wall_components[f].first, plus = table.wall_components[f].second;
        if (minus != plus) out.dc[f] = out.c[minus] - out.c[plus], w[f] -= out.dc[f];
    }
    return out;
}

void ShiftComponents(HADeviceGrid<Tile>& grid, const ComponentIndex& index, const std::vector<double>& shift, int channel, RobinState& state) {
    if (&grid != index.grid) throw std::logic_error("air robin: the level shift: the grid is not the one the components label");
    if (int(shift.size()) != index.n) throw std::logic_error("air robin: the level shift: a shift per component");
    const int m = int(index.cell_order.size());
    if (m == 0) return;
    AssignGrown(state.shift, shift.begin(), shift.end(), "the pockets' shifts");   // S7 A3, P1: was state.shift.assign(...)
    ShiftKernel<<<Blocks(m), 256>>>(Ptr(index.leaf_tiles), Ptr(index.cell_order), Ptr(index.cell_comp), Ptr(state.shift), m, channel);
    CheckCuda("the level shift");
}

void CopyLeafChannel(HADeviceGrid<Tile>& grid, int from, int to) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) return;
    CopyChannelKernel<<<n, 128>>>(Ptr(grid.dAllTiles), from, to);
    CheckCuda("the copy of a channel");
}

std::vector<double> WarmStartJ(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>& last, RobinState& state, const std::vector<air::Wall>& walls, double rho,
                               int channel) {
    CheckWalls(state, walls, "the warm start");
    const int n = int(walls.size());
    std::vector<double> J0(n, 0.0);
    if (n == 0) return J0;
    ResizeGrown(state.sides, size_t(n), "the walls' sides");   // S7 P1: noted
    WarmStartKernel<<<Blocks(n), 256>>>(last.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, channel,
                                        Ptr(state.sides));
    CheckCuda("the warm start");
    std::vector<float2> sides(n);
    thrust::copy(state.sides.begin(), state.sides.end(), sides.begin());
    for (int w = 0; w < n; ++w) J0[w] = rho * walls[w].tau * walls[w].area * (double(sides[w].y) - double(sides[w].x));
    return J0;
}

void GaugeTraceNodes(HADeviceGrid<Tile>& last, int xc_channel, int node_channel) {
    CalcLeafNodeValuesFromCellCenters(last, xc_channel, node_channel);
    CheckCuda("the gauge's node values on the previous grid");
}

void GaugeWallSides(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>* last, const MaterialWalls& material, RobinState& state, double h, int u_channel,
                    int last_u_node_channel, int xc_channel, int node_channel, std::vector<float4>& sides) {
    const int n = int(state.walls.size());
    sides.resize(n);
    state.trace_no_predecessor = state.trace_shared_face = 0;
    if (n == 0) return;
    ResizeGrown(state.gauge_sides, size_t(n), "the gauge's wall sides");   // S7 P1: noted
    state.count.assign(2, 0);
    // S7 A2: the error into the record's word; the two counts stay a D2H (the ledger's trace columns, until Task 16 packs them)
    GaugeWallKernel<<<Blocks(n, 128), 128>>>(grid.deviceAccessor(), last ? last->deviceAccessor() : grid.deviceAccessor(), last != nullptr, material,
                                             Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, T(h), u_channel,
                                             last_u_node_channel, xc_channel, node_channel, Ptr(state.gauge_sides),
                                             ErrorWord(state, air::kErrGaugeNotLeaf, "the walls' gauge"), Ptr(state.count), Ptr(state.count) + 1);
    CheckCuda("the walls' gauge");
    const thrust::host_vector<int> count = state.count;
    state.trace_no_predecessor = count[0];
    state.trace_shared_face = count[1];
    thrust::copy(state.gauge_sides.begin(), state.gauge_sides.end(), sides.begin());
}

void WriteGaugeField(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>* last, const MaterialWalls& material, int level, double h, int x_channel, int u_channel,
                     int last_u_node_channel, int xc_channel, int node_channel, int out_channel) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) return;
    GaugeFieldKernel<<<n, 128>>>(grid.deviceAccessor(), Ptr(grid.dAllTiles), last ? last->deviceAccessor() : grid.deviceAccessor(), last != nullptr, material,
                                 level, h, x_channel, u_channel, last_u_node_channel, xc_channel, node_channel, out_channel);
    CheckCuda("the commit's pressure impulse per cell");
}

// ------------------------------------------------------------------------------------------------ S7 A11, A13 (the plan's Task 10)

void SizeDeviceArrays(RobinState& state, int n) {
    const size_t m = size_t(n), m3 = 3 * size_t(n);
    for (thrust::device_vector<double>* v : {&state.J_prev_mat_d, &state.K_d, &state.sigma_in_d, &state.beta_in_d, &state.sigma_air_d, &state.J_x_d,
                                             &state.J_d, &state.nu_d, &state.J0_d, &state.m_a_d, &state.term_d})
        air::EnsureSize(*v, m, "the Robin state's device arrays (doubles per wall)");
    // S7 phase 2 Task 10: the device commit's arrays
    for (thrust::device_vector<double>* v : {&state.gauge_jump_d, &state.w_c_d, &state.commit_J_x_d, &state.J_c_d, &state.jumps_d})
        air::EnsureSize(*v, m, "the device commit's arrays (doubles per wall)");
    air::EnsureSize(state.commit_mom_d, m3, "the device commit's mom_tan terms (3 doubles per wall)");
    for (thrust::device_vector<double>* v : {&state.e_d, &state.probe_nu_d, &state.probe_ctq_d})
        air::EnsureSize(*v, m3, "the probe's device arrays (3 doubles per wall)");
    air::EnsureSize(state.u_d, m, "the Robin solve's datum (floats per wall)");
    air::EnsureSize(state.gamma_d, m, "the Robin solve's gammas (floats per wall)");
    air::EnsureSize(state.values_d, m, "the probe's right-hand side pairs (float2 per wall)");
    air::EnsureSize(state.sides_d, m, "the device path's wall sides (float2 per wall)");
}

void UploadGaugeTerms(RobinState& state) {
    const size_t n = state.J_prev_mat.size();
    if (state.K.size() != n) throw std::logic_error("air robin: the gauge terms' upload: J_prev_mat and K differ in size");
    if (state.gauge_jump.size() != n) throw std::logic_error("air robin: the gauge terms' upload: J_prev_mat and gauge_jump differ in size");   // phase 2 Task 10
    if (n == 0) return;
    SizeDeviceArrays(state, int(n));
    double* const stage = state.gauge_stage.as<double>(3 * n);   // not rewritten before the next step (whose syncs come first)
    std::copy(state.J_prev_mat.begin(), state.J_prev_mat.end(), stage);
    std::copy(state.K.begin(), state.K.end(), stage + n);
    std::copy(state.gauge_jump.begin(), state.gauge_jump.end(), stage + 2 * n);   // S7 phase 2 Task 10: the device commit's D
    if (cudaMemcpyAsync(Ptr(state.J_prev_mat_d), stage, n * sizeof(double), cudaMemcpyHostToDevice, cudaStreamPerThread) != cudaSuccess ||
        cudaMemcpyAsync(Ptr(state.K_d), stage + n, n * sizeof(double), cudaMemcpyHostToDevice, cudaStreamPerThread) != cudaSuccess ||
        cudaMemcpyAsync(Ptr(state.gauge_jump_d), stage + 2 * n, n * sizeof(double), cudaMemcpyHostToDevice, cudaStreamPerThread) != cudaSuccess)
        throw std::runtime_error("air robin: the gauge terms' upload (cudaMemcpyAsync)");
}

void RobinDatumAsync(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, const air::Wall* d_walls, int n, const double* d_sigma,
                     const double* d_beta, double rho, int u_channel) {
    if (state.record == nullptr) throw std::logic_error("air robin: the device datum: the step record is not set (RobinState::record)");
    if (int(state.walls.size()) != n) throw std::logic_error(fmt::format("air robin: the device datum: {} walls on the device, {} given", state.walls.size(), n));
    ResetSweepWordsKernel<<<1, 1>>>(state.record);
    CheckCuda("the Robin solve's words");
    if (n == 0) return;
    RobinInputKernel<<<Blocks(n), 256>>>(n, d_sigma, d_beta, state.record);
    RobinDatumKernel<<<Blocks(n), 256>>>(n, d_walls, d_sigma, d_beta, Ptr(state.J_prev_mat_d), Ptr(state.K_d), rho, Ptr(state.sigma_air_d),
                                         Ptr(state.u_d), Ptr(state.gamma_d));
    WriteDatumKernel<<<Blocks(n), 256>>>(Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, Ptr(state.u_d), Ptr(state.gamma_d), blocks,
                                         u_channel, ErrorWord(state, air::kErrDatumWall, "the datum write"));
    CheckCuda("the device datum write");
}

void RobinReadoutAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, const double* d_sigma, const double* d_beta,
                       double rho, int channel, bool defer_nu) {
    if (n == 0) return;
    WallSidesKernel<<<Blocks(n), 256>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, channel,
                                        Ptr(state.sides_d), ErrorWord(state, air::kErrSidesNotLeaf, "the walls' sides"));
    RobinReadoutKernel<<<Blocks(n), 256>>>(n, d_walls, Ptr(state.sides_d), d_sigma, Ptr(state.sigma_air_d), d_beta, Ptr(state.J_prev_mat_d), Ptr(state.K_d),
                                           rho, Ptr(state.J_x_d), Ptr(state.J_d), Ptr(state.nu_d), state.record, defer_nu);
    RobinReportKernel<<<1, 1>>>(d_walls, Ptr(state.sides_d), d_sigma, Ptr(state.sigma_air_d), d_beta, Ptr(state.J_prev_mat_d), Ptr(state.K_d), rho,
                                state.record, defer_nu);
    CheckCuda("the device readout");
}

void WriteSolveSlot(const CgRecord* rec, const SolveResult& host, double rel, air::SolveSlot* slot, air::SolveSlot* copy, cudaStream_t stream,
                    double* tol_out, const double* rel_d, int warm, int* warm_count) {
    if (rec) CgSlotKernel<<<1, 1, 0, stream>>>(rec, slot, copy, tol_out, warm, warm_count);
    else HostSlotKernel<<<1, 1, 0, stream>>>(host.iters, host.converged ? 1 : 0, host.residual, slot, copy, rel, rel_d, tol_out, warm, warm_count);
    CheckCuda("a solve's slot");
}

void CountWarmSolve(int* warm_count) {
    CountWarmKernel<<<1, 1>>>(warm_count);
    CheckCuda("the warm solves' count");
}

void WarmSampleStartAsync(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>* last, double s, int xc_channel, int x_channel) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) return;
    WarmSampleKernel<<<n, 128>>>(Ptr(grid.dAllTiles), last ? last->deviceAccessor() : grid.deviceAccessor(), last != nullptr, s, xc_channel, x_channel);
    CheckCuda("sweep 0's sampled start");
}

double WarmSampleScale(const RobinState& state, int flowmap_stride) {
    if (flowmap_stride == 1) return state.last_has_xc && state.last_commit_h > 0 ? state.step_h / state.last_commit_h : 0.0;
    return state.phase == 0 || !state.last_has_xc ? 0.0 : 1.0;
}

void SaveLeafX(HADeviceGrid<Tile>& grid, RobinState& state, int channel) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) return;
    air::EnsureSize(state.x_save_d, size_t(n) * Tile::SIZE, "the reference solve's copy of x (floats per leaf cell)");
    LeafBufferKernel<<<n, 128>>>(Ptr(grid.dAllTiles), channel, Ptr(state.x_save_d), 1);
    CheckCuda("the reference solve's save of x");
}

void RestoreLeafX(HADeviceGrid<Tile>& grid, RobinState& state, int channel) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) return;
    if (state.x_save_d.size() < size_t(n) * Tile::SIZE) throw std::logic_error("air robin: RestoreLeafX without its SaveLeafX on this grid");
    LeafBufferKernel<<<n, 128>>>(Ptr(grid.dAllTiles), channel, Ptr(state.x_save_d), 0);
    CheckCuda("the reference solve's restore of x");
}

void RobinReferenceDatumAsync(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, const air::Wall* d_walls, int n, const double* d_sigma,
                              const double* d_beta, double rho, int u_channel) {
    if (int(state.walls.size()) != n) throw std::logic_error(fmt::format("air robin: the reference datum: {} walls on the device, {} given", state.walls.size(), n));
    if (n == 0) return;
    air::EnsureSize(state.ref_error_d, 2, "the reference solve's error words");
    RobinDatumKernel<<<Blocks(n), 256>>>(n, d_walls, d_sigma, d_beta, Ptr(state.J_prev_mat_d), Ptr(state.K_d), rho, Ptr(state.sigma_air_d),
                                         Ptr(state.u_d), Ptr(state.gamma_d));
    WriteDatumKernel<<<Blocks(n), 256>>>(Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, Ptr(state.u_d), Ptr(state.gamma_d), blocks,
                                         u_channel, Ptr(state.ref_error_d));
    CheckCuda("the reference datum write");
}

void RobinReferenceNuAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, const double* d_sigma, const double* d_beta,
                           double rho, int channel, double* nu_out) {
    if (n == 0) return;
    air::EnsureSize(state.ref_error_d, 2, "the reference solve's error words");
    WallSidesKernel<<<Blocks(n), 256>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, channel,
                                        Ptr(state.sides_d), Ptr(state.ref_error_d) + 1);
    ReferenceNuKernel<<<Blocks(n), 256>>>(n, d_walls, Ptr(state.sides_d), d_sigma, d_beta, Ptr(state.J_prev_mat_d), Ptr(state.K_d), rho, nu_out);
    CheckCuda("the reference readout");
}

void WriteIterationsAsync(const CgRecord* rec, int iters, int* out) {
    IterationsKernel<<<1, 1>>>(rec, iters, out);
    CheckCuda("a solve's iterations");
}

void WarmStartJAsync(HADeviceGrid<Tile>& grid, HADeviceGrid<Tile>& last, RobinState& state, const air::Wall* d_walls, int n, double rho, int channel,
                     double* d_J0) {
    if (int(state.walls.size()) != n) throw std::logic_error(fmt::format("air robin: the device warm start: {} walls on the device, {} given", state.walls.size(), n));
    if (n == 0) return;
    WarmStartKernel<<<Blocks(n), 256>>>(last.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, channel,
                                        Ptr(state.sides_d));
    WarmStartJKernel<<<Blocks(n), 256>>>(n, d_walls, Ptr(state.sides_d), rho, d_J0);
    CheckCuda("the device warm start");
}

void ProbeRhsAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, int d, const float3* normals, const int2* d_wall_comp,
                   int n_open, int b_channel, cudaStream_t stream) {
    if (int(state.walls.size()) != n) throw std::logic_error(fmt::format("air robin: the device probe: {} walls on the device, {} given", state.walls.size(), n));
    const int n_tiles = int(grid.dAllTiles.size());
    if (n > 0) ProbeRhsKernel<<<Blocks(n), 256, 0, stream>>>(n, d, d_walls, normals, d_wall_comp, n_open, Ptr(state.probe_nu_d), Ptr(state.values_d));
    // WallOnlyRhs's kernels, from values_d (no host copy)
    if (n_tiles > 0) ZeroLeafChannelKernel<<<n_tiles, 128, 0, stream>>>(Ptr(grid.dAllTiles), b_channel);
    CheckCuda("the device probe's right-hand side: zero");
    if (n == 0) return;
    int* const error = ErrorWord(state, air::kErrProbeRhs, "the probe's right-hand side");
    for (int axis = 0; axis < 3; ++axis)
        for (int lower = 0; lower < 2; ++lower)
            WallTermKernel<<<Blocks(n), 256, 0, stream>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n,
                                                          state.wall_level, axis, lower, Ptr(state.values_d), b_channel, error);
    CheckCuda("the device probe's right-hand side");
}

void ProbeTermAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, int d, double rho, int channel, cudaStream_t stream) {
    if (n == 0) return;
    WallSidesKernel<<<Blocks(n), 256, 0, stream>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level,
                                                   channel, Ptr(state.sides_d), ErrorWord(state, air::kErrSidesNotLeaf, "the walls' sides"));
    ProbeTermKernel<<<Blocks(n), 256, 0, stream>>>(n, d, d_walls, Ptr(state.sides_d), rho, Ptr(state.probe_nu_d), Ptr(state.probe_ctq_d), Ptr(state.e_d),
                                                   Ptr(state.term_d), Ptr(state.m_a_d));
    CheckCuda("the device probe's readout");
}

void ProbeSumsAsync(RobinState& state, int n, cudaStream_t stream) {
    if (state.record == nullptr) throw std::logic_error("air robin: the probe's sums: the step record is not set (RobinState::record)");
    ProbeSumsKernel<<<1, 4, 0, stream>>>(n, Ptr(state.e_d), Ptr(state.m_a_d), state.record);
    CheckCuda("the probe's sums");
}

// ------------------------------------------------------------------------------------------------ S7 phase 2 Task 10: the device commit

void CommitDatumAsync(HADeviceGrid<Tile>& grid, RobinState& state, WallBlock* blocks, int n, const double* d_w_c, int u_channel) {
    if (state.record == nullptr) throw std::logic_error("air robin: the device commit's datum: the step record is not set (RobinState::record)");
    if (int(state.walls.size()) != n)
        throw std::logic_error(fmt::format("air robin: the device commit's datum: {} walls on the device, {} given", state.walls.size(), n));
    if (n == 0) return;
    if (cudaMemcpyAsync(Ptr(state.w_c_d), d_w_c, size_t(n) * sizeof(double), cudaMemcpyDeviceToDevice, cudaStreamPerThread) != cudaSuccess)
        throw std::runtime_error("air robin: the device commit's w_c (cudaMemcpyAsync)");
    CommitDatumKernel<<<Blocks(n), 256>>>(n, Ptr(state.w_c_d), Ptr(state.u_d), Ptr(state.gamma_d), state.record);
    CommitBadKernel<<<1, 1>>>(Ptr(state.w_c_d), state.record);
    WriteDatumKernel<<<Blocks(n), 256>>>(Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, Ptr(state.u_d), Ptr(state.gamma_d), blocks,
                                         u_channel, ErrorWord(state, air::kErrDatumWall, "the datum write"));
    CheckCuda("the device commit's datum");
}

void CommitReadoutAsync(HADeviceGrid<Tile>& grid, RobinState& state, const air::Wall* d_walls, int n, double rho, int channel, const float3* normals,
                        int n_tri) {
    if (state.record == nullptr) throw std::logic_error("air robin: the device commit's readout: the step record is not set (RobinState::record)");
    if (n == 0) return;
    WallSidesKernel<<<Blocks(n), 256>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[state.wall_level]), Ptr(state.walls), n, state.wall_level, channel,
                                        Ptr(state.sides_d), ErrorWord(state, air::kErrSidesNotLeaf, "the walls' sides"));
    CommitReadoutKernel<<<Blocks(n), 256>>>(n, d_walls, Ptr(state.sides_d), Ptr(state.J_prev_mat_d), Ptr(state.K_d), Ptr(state.gauge_jump_d), rho,
                                            normals, n_tri, Ptr(state.commit_J_x_d), Ptr(state.J_c_d), Ptr(state.jumps_d), Ptr(state.commit_mom_d),
                                            state.record);
    CheckCuda("the device commit's readout");
}

void CommitSumsAsync(RobinState& state, int n) {
    if (state.record == nullptr) throw std::logic_error("air robin: the device commit's sums: the step record is not set (RobinState::record)");
    // launched without walls too: its thread 0 writes commit_on_device (and the sums 0)
    CommitSumsKernel<<<1, 4>>>(n, n > 0 ? Ptr(state.J_c_d) : nullptr, n > 0 ? Ptr(state.commit_mom_d) : nullptr, state.record);
    CheckCuda("the device commit's sums");
}

bool SolveWallsClosedAsync(GMGSolver& solver, HADeviceGrid<Tile>& grid, SolveResult* result, double tol, int level_iters, int cycle,
                           int coarsest_iters, cudaStream_t stream) {
    const bool own_stream = stream != cudaStreamPerThread;   // S7 phase 2 Task 5b: the probe's own stream
    // the two refusals below: unreachable from probe_device (in place without the CG graph, tiles current before its fence); guards (5b's M2)
    if (!solver.graphAsync()) {   // the loop, or the CG graph's crosscheck (its comparison reads the host): SolveWallsClosed
        if (own_stream) throw std::logic_error("air robin: the probe's solve on its own stream needs the CG graph (the loop is the per-thread stream's)");
        *result = SolveWallsClosed(solver, grid, tol, level_iters, cycle, coarsest_iters);
        return false;
    }
    if (own_stream && grid.mNeighborGeneration != grid.mGeneration)   // computed on the per-thread stream before the caller's fence
        throw std::logic_error("air robin: the probe's solve on its own stream: the neighbour tiles are not current (EnsureNeighborTiles first)");
    EnsureNeighborTiles(grid);   // S7 A4: once per generation (SolveWallsClosed's)
    solver.wall_blocks = nullptr;   // every wall-bit face closed
    solver.components = nullptr;    // no recentring
    solver.warm_start = false;      // S7 phase 2 Task 3: the probe stays cold (x := 0) ...
    solver.rel_device = nullptr;    // ... at its host tolerance
    solver.cycle = cycle;           // S7 phase 2 Task 4 (P-RB10): the air's multigrid settings (were 1, 10 and the V-cycle)
    solver.solvePcgGraphAsync(grid, 1000, tol, level_iters, coarsest_iters, false, stream);   // SolveWallsClosed's settings, no readback
    CheckCuda("the probe's solve");
    return true;
}

// a solve's SolveInfo into its slot from the CG graph's record: CgResult (GMGSolver.cu) on the device; S7 phase 2 Task 3: the tolerance the
// start read (r.rel) and a warm start's stop before the first iteration (P-RB5), the tolerance into *tol_out, the warm count
__global__ void CgSlotKernel(const CgRecord* rec, air::SolveSlot* slot, air::SolveSlot* copy, double* tol_out, int warm, int* warm_count) {
    const CgRecord r = *rec;
    air::SolveSlot s;
    if (r.rhs2 == 0.0) {   // solvePcg's b = 0
        s.iters = 0, s.residual = 0.0, s.converged = 1;
    } else if ((r.it > 0 || r.warm) && r.rr_stop < r.thr) {   // its stop in the loop, or a warm start below the threshold (P-RB5)
        s.iters = r.it, s.residual = sqrt(r.rr_stop / r.rhs2), s.converged = 1;
    } else {   // after the last tail
        const double rel_res = sqrt(r.rr_final / r.rhs2);
        s.iters = r.it, s.residual = rel_res, s.converged = rel_res <= r.rel ? 1 : 0;
    }
    *slot = s;
    if (copy) *copy = s;
    if (tol_out) *tol_out = r.rel;
    if (warm_count && warm) *warm_count += 1;
}

std::vector<double> WallNormalSpeeds(const SheetWalls& sheet, const std::vector<air::Wall>& walls, const double* host_v) {
    std::vector<double> nv(walls.size(), 0.0);
    if (walls.empty()) return nv;
    const thrust::host_vector<float3> normals = sheet.normals;
    const thrust::host_vector<int3> tris = sheet.tris;
    for (size_t w = 0; w < walls.size(); ++w) {
        const int t = walls[w].triangle;
        if (t < 0 || t >= int(tris.size())) throw std::logic_error("air robin: N v: " + WallName(walls, int(w)) + " has no triangle of the sheet");
        const int id[3] = {tris[t].x, tris[t].y, tris[t].z};
        double v[3] = {0, 0, 0};   // the velocity at the crossing
        for (int k = 0; k < 3; ++k)
            for (int a = 0; a < 3; ++a) v[a] += walls[w].b[k] * host_v[3 * size_t(id[k]) + a];
        const float3 n = normals[t];
        nv[w] = double(n.x) * v[0] + double(n.y) * v[1] + double(n.z) * v[2];
    }
    return nv;
}
