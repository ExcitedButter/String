// components.h: the labelling, the table and the recentring per component.
// Determinism: no float atomics. The passes read the previous pass's keys and write a second array (the pass count is
// the same in every run); the only atomics are integer minima on the error slots and a plain store of 1 into the change
// flag. The compaction's sort is a stable radix sort; the table's sums run on the host in the walls' order; the means'
// sums and the solids' flux run in double in a fixed order, per chunk of cells and then per component
// (RecentrePerComponent, ComponentChannelSums, ComponentSolidFlux, components.h).
#include "components.h"
#include "air_arena.h"      // air::Arena: the thrust calls' temporaries (S7 A3, P1)
#include "air_scratch.cuh"   // ArenaPolicy, AssignGrown, ResizeGrown: the kept arrays' noted growth (S7 P1)
#include "wall_block.cuh"   // WallBlock: the solids' flux reads the slots of wall-bit faces
#include <algorithm>
#include <cub/cub.cuh>
#include <fmt/format.h>
#include <stdexcept>
#include <string>
#include <thrust/copy.h>
#include <thrust/count.h>
#include <thrust/execution_policy.h>
#include <thrust/functional.h>
#include <thrust/gather.h>
#include <thrust/host_vector.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/iterator/transform_iterator.h>
#include <thrust/scan.h>
#include <thrust/sequence.h>
#include <thrust/sort.h>

namespace {

// thrust::copy_if's stencil predicate on the component heads (CUDA 13's CCCL 3 dropped thrust::identity; the same test: nonzero)
struct NonZeroInt {
    __host__ __device__ bool operator()(int v) const { return v != 0; }
};

constexpr uint32_t kClosedBit = 0x80000000u;   // in a key: the cell has no open face to a DIRICHLET cell
// LabelComponents' checks of the grid, each the smallest leaf serial at which it failed (an integer atomicMin into the step
// record's consecutive words kErrLinkGhostParent and kErrLinkFineChild, S7 A2)
enum LinkError { kErrGhostParent = 0, kErrFineChild = 1, kNumLinkErrors = 2 };
static_assert(air::kErrLinkFineChild == air::kErrLinkGhostParent + 1, "the links' two words are consecutive in the step record");

void CheckCuda(const char* what) {   // S7 A2: a launch check; CS_SYNC_KERNELS=1 synchronises too (the contact solver's rule)
    cudaError_t err = cudaGetLastError();
    if (err == cudaSuccess && air::SyncKernels()) err = cudaDeviceSynchronize();
    if (err != cudaSuccess) throw std::runtime_error(std::string("air components: ") + what + ": " + cudaGetErrorString(err));
}

template <class T>
T* Ptr(thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }
template <class T>
const T* Ptr(const thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }

int Blocks(int n, int threads = 256) { return (n + threads - 1) / threads; }

// the thrust policy of the air's step and the kept arrays' growth with half again the size as headroom, noted (S7 A3, P1;
// air_scratch.cuh since Task 7)
using air::ArenaPolicy;
using air::AssignGrown;
using air::ResizeGrown;

// S7 A4 (P4): an array of the index that a captured recentring holds, resized to n (a growth noted); a new size moves the index's
// generation, so that a graph holding the old address or count is rebuilt
template <class T>
void SizeArray(thrust::device_vector<T>& v, size_t n, const ComponentIndex& index, const char* site) {
    if (v.size() == n) return;
    ResizeGrown(v, n, site);
    index.generation = NextGridGeneration();
}

// ------------------------------------------------------------------------------------------------------ the links

// the tile at (level, coord) in the grid's hash: its type, 0 when there is none, and its leaf serial, -1 unless a leaf
__device__ uint8_t LookupTile(const HATileAccessor<Tile>& acc, const int* level_base, const int* slot_leaf, int level, const Coord& coord, int& serial) {
    serial = -1;
    if (level < 0 || level >= acc.mNumLayers) return 0;
    const uint32_t slot = acc.tileIdx(level, coord);
    if (slot == 0xFFFFFFFFu) return 0;   // a full hash: never (the tile-hash load check)
    const HATileInfo<Tile>& info = acc.mLayerHashTablePtrs[level][slot];
    if (info.empty()) return 0;
    if (info.mType & LEAF) serial = slot_leaf[level_base[level] + int(slot)];
    return info.mType;
}

// per tile of dAllTiles: its leaf serial (-1 if not a leaf) at its hash slot
__global__ void SlotMapKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* all, int n_all, const int* all_to_leaf, const int* level_base,
                              int* slot_leaf) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_all) return;
    const HATileInfo<Tile> info = all[i];
    const uint32_t slot = acc.tileIdx(info.mLevel, info.mTileCoord);
    if (slot != 0xFFFFFFFFu) slot_leaf[level_base[info.mLevel] + int(slot)] = all_to_leaf[i];
}

// a thread per leaf tile and side: the side's TileLinks entry
__global__ void LinksKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* leaves, int n_leaf, const int* level_base, const int* slot_leaf,
                            TileLinks* links, int* errors) {
    const int tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= n_leaf * 6) return;
    const int s = tid / 6, d = tid % 6, a = d / 2, sgn = (d & 1) ? 1 : -1;
    const HATileInfo<Tile> info = leaves[s];
    TileLinks& link = links[s];
    for (int k = 0; k < 8; ++k) link.tile[d][k] = -1;
    link.kind[d] = kLinkNone;
    Coord nb = info.mTileCoord;
    nb[a] += sgn;
    int serial = -1;
    const uint8_t type = LookupTile(acc, level_base, slot_leaf, info.mLevel, nb, serial);
    if (type & LEAF) {
        link.kind[d] = kLinkSame;
        link.tile[d][0] = serial;
    } else if (type & GHOST) {   // the ghost cells stand for its parent's cells, leaf cells one level coarser
        const Coord parent(nb[0] >> 1, nb[1] >> 1, nb[2] >> 1);
        if (LookupTile(acc, level_base, slot_leaf, info.mLevel - 1, parent, serial) & LEAF) {
            link.kind[d] = kLinkCoarse;
            link.tile[d][0] = serial;
        } else atomicMin(&errors[kErrGhostParent], s);
    } else if (type & NONLEAF) {   // finer leaf cells: the neighbour's children
        link.kind[d] = kLinkFine;
        for (int ci = 0; ci < 8; ++ci) {
            const Coord child(2 * nb[0] + (ci & 1), 2 * nb[1] + ((ci >> 1) & 1), 2 * nb[2] + ((ci >> 2) & 1));
            LookupTile(acc, level_base, slot_leaf, info.mLevel + 1, child, serial);
            link.tile[d][ci] = serial;
            // the four children on this tile's side must be leaves (2:1 balance): the upper half along a for the - side
            if (((ci >> a) & 1) == (sgn < 0 ? 1 : 0) && serial < 0) atomicMin(&errors[kErrFineChild], s);
        }
    }
}

// ------------------------------------------------------------------------------------------------------ the faces

// f(serial, offset, type) for every neighbour of the cell (leaf serial s, offset c, local coordinate l, type tc) across
// an open face (components.h): the cells of its own tile when in_tile, and those across the tile's sides
template <class F>
__device__ void ForEachOpenNeighbour(const HATileInfo<Tile>* leaves, const TileLinks& link, int s, const HATileInfo<Tile>& info, int c, const Coord& l,
                                     uint8_t tc, bool in_tile, F f) {
    const Tile& tile = info.tile();
    const int stride[3] = {64, 8, 1};
    for (int a = 0; a < 3; ++a)
        for (int side = 0; side < 2; ++side) {
            const int sgn = side ? 1 : -1;
            if (side ? l[a] < 7 : l[a] > 0) {   // within the tile
                if (!in_tile) continue;
                const int nc = c + sgn * stride[a];
                const uint8_t tn = tile.mCellType[nc];
                const uint8_t owner = side ? tn : tc;   // the upper cell owns the face
                if (((tc | tn) & NEUMANN) || (owner & (0x10 << a))) continue;
                f(s, nc, tn);
                continue;
            }
            const int d = 2 * a + side;
            const int kind = link.kind[d];
            if (kind == kLinkSame) {
                const int n = link.tile[d][0];
                const int nc = c + (side ? -7 : 7) * stride[a];   // the neighbour tile's cell across the face
                const uint8_t tn = leaves[n].tile().mCellType[nc];
                const uint8_t owner = side ? tn : tc;
                if (((tc | tn) & NEUMANN) || (owner & (0x10 << a))) continue;
                f(n, nc, tn);
            } else if (kind == kLinkCoarse) {   // the coarse leaf cell that the ghost cell across the face stands for
                const int m = link.tile[d][0];
                int lc[3];
                for (int k = 0; k < 3; ++k) {
                    const int nb = info.mTileCoord[k] + (k == a ? sgn : 0);         // the ghost tile, this level
                    const int g = info.mTileCoord[k] * 8 + l[k] + (k == a ? sgn : 0);   // the ghost cell, this level
                    lc[k] = (g >> 1) - 8 * (nb >> 1);                                   // its parent, in the parent tile
                }
                const int nc = lc[0] * 64 + lc[1] * 8 + lc[2];
                const uint8_t tn = leaves[m].tile().mCellType[nc];
                if ((tc | tn) & NEUMANN) continue;   // a face between two levels is never a wall (S2 P2)
                f(m, nc, tn);
            } else if (kind == kLinkFine) {   // the four finer leaf cells across the face
                const int b = a == 0 ? 1 : 0;   // the first of the two other axes (k == b: ob, the third: oe)
                for (int ob = 0; ob < 2; ++ob)
                    for (int oe = 0; oe < 2; ++oe) {
                        int fl[3], ci = 0;
                        for (int k = 0; k < 3; ++k) {
                            const int nb = info.mTileCoord[k] + (k == a ? sgn : 0);             // the non-leaf tile, this level
                            const int g = info.mTileCoord[k] * 8 + l[k] + (k == a ? sgn : 0);   // the cell across the face, this level
                            const int o = k == a ? (sgn < 0 ? 1 : 0) : (k == b ? ob : oe);       // the child next to the face
                            const int fg = 2 * g + o;                                           // a fine cell
                            const int ct = fg >> 3;                                              // its tile
                            ci |= (ct - 2 * nb) << k;
                            fl[k] = fg - 8 * ct;
                        }
                        const int n = link.tile[d][ci];
                        if (n < 0) continue;   // never: LinksKernel checked the 2:1 balance
                        const int nc = fl[0] * 64 + fl[1] * 8 + fl[2];
                        const uint8_t tn = leaves[n].tile().mCellType[nc];
                        if ((tc | tn) & NEUMANN) continue;
                        f(n, nc, tn);
                    }
            }
        }
}

// ------------------------------------------------------------------------------------------------------ the keys

// a block per leaf tile: the initial keys, (closed << 31) | index for an INTERIOR cell, kNoComponent for any other
__global__ void __launch_bounds__(512) InitKeysKernel(const HATileInfo<Tile>* leaves, const TileLinks* links, uint32_t* keys) {
    const int s = blockIdx.x, c = threadIdx.x;
    const HATileInfo<Tile> info = leaves[s];
    const uint8_t tc = info.tile().mCellType[c];
    uint32_t key = kNoComponent;
    if (tc & INTERIOR) {
        bool open = false;
        ForEachOpenNeighbour(leaves, links[s], s, info, c, Tile::CoordAcc::localOffsetToCoord(c), tc, true,
                             [&](int, int, uint8_t tn) { open = open || (tn & DIRICHLET); });
        key = (open ? 0u : kClosedBit) | (uint32_t(s) * 512u + uint32_t(c));
    }
    keys[size_t(s) * 512 + c] = key;
}

// a block per leaf tile: one pass. Each INTERIOR cell takes the minimum of its key and its neighbours' in other tiles
// (from in, the previous pass's keys), then the tile iterates the minimum over its own open faces in shared memory until
// no key changes; the result goes to out, and true for a thread whose key changed. S7 A10: LabelPassKernel's body (the host-checked
// loop's kernel, *changed = 1 if a key of the tile changed) as a function of its own, so that the device loop's kernel
// (LabelPassParityKernel) runs the same statements
__device__ __forceinline__ bool LabelPass(const HATileInfo<Tile>* leaves, const TileLinks* links, const uint32_t* in, uint32_t* out) {
    __shared__ uint32_t key[2][512];
    __shared__ uint8_t type[512];
    const int s = blockIdx.x, c = threadIdx.x;
    const HATileInfo<Tile> info = leaves[s];
    const uint8_t tc = info.tile().mCellType[c];
    const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
    const uint32_t key_in = in[size_t(s) * 512 + c];
    uint32_t k = key_in;
    if (tc & INTERIOR)   // a non-INTERIOR neighbour's key is kNoComponent, which leaves the minimum as it is
        ForEachOpenNeighbour(leaves, links[s], s, info, c, l, tc, false, [&](int n, int nc, uint8_t) { k = min(k, in[size_t(n) * 512 + nc]); });
    key[0][c] = k;
    type[c] = tc;
    __syncthreads();
    const int stride[3] = {64, 8, 1};
    int cur = 0;
    while (true) {   // Jacobi sweeps in the tile until none changes a key
        uint32_t m = key[cur][c];
        if (tc & INTERIOR)
            for (int a = 0; a < 3; ++a) {
                if (l[a] > 0 && !(tc & (0x10 << a))) m = min(m, key[cur][c - stride[a]]);                  // the lower face, this cell's
                if (l[a] < 7 && !(type[c + stride[a]] & (0x10 << a))) m = min(m, key[cur][c + stride[a]]);   // the upper face, the neighbour's
            }
        key[cur ^ 1][c] = m;
        const bool moved = m != key[cur][c];
        cur ^= 1;
        if (!__syncthreads_or(moved)) break;
    }
    out[size_t(s) * 512 + c] = key[cur][c];
    return key[cur][c] != key_in;
}

// 83a5db6's pass: kept for the host-checked loop, the crosscheck of the device loop (kCheckLabelling, P-R11)
__global__ void __launch_bounds__(512) LabelPassKernel(const HATileInfo<Tile>* leaves, const TileLinks* links, const uint32_t* in, uint32_t* out,
                                                       int* changed) {
    if (LabelPass(leaves, links, in, out)) *changed = 1;
}

// S7 A10: the labelling's loop on the device. state: [0 a key changed in this pass, 1 the passes, 2 the parity, 3 the last pass changed
// a key]. One pass, LabelPassKernel's body with its buffers chosen on the device: in = parity ? b : a, out = the other, so that the
// double buffering needs no host swap; a pass that changed a key sets state[0]. S7 Task 10 (folded from Task 9's review, M-3): the
// fifth word, `done`, a guard for Task 4's block replay (never built: the WHILE node runs no pass after its stop), is gone
__global__ void __launch_bounds__(512) LabelPassParityKernel(const HATileInfo<Tile>* leaves, const TileLinks* links, uint32_t* a, uint32_t* b,
                                                             int* state) {
    const int parity = state[2];
    if (LabelPass(leaves, links, parity ? b : a, parity ? a : b)) state[0] = 1;
}

// after a pass: the count, the parity flipped, the loop's verdict on the WHILE node's condition (another pass when a key changed and
// fewer than cap passes ran: section 11.2 mode 2's cap)
__global__ void LabelStopKernel(int* state, int cap, cudaGraphConditionalHandle h) {
    const bool changed = state[0] != 0;
    state[1] += 1;
    state[2] ^= 1;
    state[3] = changed ? 1 : 0;
    state[0] = 0;
    const bool go = changed && state[1] < cap;
    cudaGraphSetConditional(h, go ? 1u : 0u);
}

// before the first pass: the state cleared, the condition set (the host loop's first pass always runs)
__global__ void LabelStartKernel(int* state, cudaGraphConditionalHandle h) {
    state[0] = 0;
    state[1] = 0;
    state[2] = 0;
    state[3] = 0;
    cudaGraphSetConditional(h, 1u);
}

// S7 Task 10 (folded from Task 9's review, M-5): after the host loop of 83a5db6 (the legacy profile's labelling, LabelComponents'
// use_graph false), its pass count and the cap's verdict into the loop state (LabellingPasses reads state[1]) and the step's record, as
// LabelResultKernel writes them; the keys are in index.label already (the host swap)
__global__ void LabelHostResultKernel(int* state, int passes, int last_changed, int cap, air::StepRecord* rec) {
    state[0] = 0;
    state[1] = passes;
    state[2] = 0;
    state[3] = last_changed;
    rec->labelling_passes = passes;
    if (last_changed && passes >= cap) rec->error[air::kErrLabellingCap] = passes;
}

// after the loop: the keys into a when the last pass wrote b (parity 1), so that `index.label` holds them as the host swap left them;
// the pass count and the cap's verdict into the step's record (spec A10: read with the step's readback; kErrLabellingCap holds the
// passes when the cap stopped a pass that still changed a key)
__global__ void LabelResultKernel(const int* state, uint32_t* a, const uint32_t* b, int n, int cap, air::StepRecord* rec) {
    if (blockIdx.x == 0 && threadIdx.x == 0) {
        rec->labelling_passes = state[1];
        if (state[3] && state[1] >= cap) rec->error[air::kErrLabellingCap] = state[1];
    }
    if (state[2] == 0) return;
    for (int i = blockIdx.x * blockDim.x + threadIdx.x; i < n; i += gridDim.x * blockDim.x) a[i] = b[i];
}

struct IsLabelled {
    __host__ __device__ bool operator()(uint32_t key) const { return key != kNoComponent; }
};

// heads[i] = 1 where sorted position i starts a component
__global__ void HeadsKernel(const uint32_t* sorted, int m, int* heads) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < m) heads[i] = (i == 0 || sorted[i] != sorted[i - 1]) ? 1 : 0;
}

// per component k: open from its key, and the default recentring flag (every pocket)
__global__ void ComponentFlagsKernel(const uint32_t* sorted, const int* seg_offsets, int n, uint8_t* open, uint8_t* recentre) {
    const int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k >= n) return;
    const bool is_open = !(sorted[seg_offsets[k]] & kClosedBit);
    open[k] = is_open ? 1 : 0;
    recentre[k] = is_open ? 0 : 1;
}

// per component k: its chunks of the sums, ceil(cells / kSumChunk), into counts[k] (counts[n] = 0, for the scan)
__global__ void ChunkCountsKernel(const int* seg_offsets, int n, int* counts) {
    const int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k < n) counts[k] = (seg_offsets[k + 1] - seg_offsets[k] + kSumChunk - 1) / kSumChunk;
    else if (k == n) counts[k] = 0;
}

// per component k: the first entries of its chunks in cell_order, kSumChunk apart from its first cell
__global__ void ChunkStartsKernel(const int* seg_offsets, const int* comp_chunk_offsets, int n, int* chunk_offsets) {
    const int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k >= n) return;
    for (int j = comp_chunk_offsets[k]; j < comp_chunk_offsets[k + 1]; ++j) chunk_offsets[j] = seg_offsets[k] + (j - comp_chunk_offsets[k]) * kSumChunk;
}

// comp holds the inclusive scan of the heads (components from 1): comp[i] becomes the component of sorted position i,
// from 0, and label[cell_order[i]] that component
__global__ void ScatterLabelsKernel(const int* cell_order, int* comp, int m, uint32_t* label) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= m) return;
    const int k = comp[i] - 1;
    comp[i] = k;
    label[cell_order[i]] = uint32_t(k);
}

// ------------------------------------------------------------------------------------------------------ the table

// per wall (x: tile at wall_level, y: cell, z: axis): the components of c- and c+, kNoComponent where the cell is not
// an INTERIOR leaf cell (or c- is not a leaf cell of the same level)
__global__ void WallSidesKernel(const int3* walls, int n_walls, int first_tile, int n_all, const int* all_to_leaf, const TileLinks* links,
                                const uint32_t* label, uint2* sides) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n_walls) return;
    const int3 wall = walls[w];
    uint2 out = make_uint2(kNoComponent, kNoComponent);
    const int all = first_tile + wall.x;
    const int s = (wall.x >= 0 && all < n_all) ? all_to_leaf[all] : -1;
    if (s >= 0 && wall.y >= 0 && wall.y < 512 && wall.z >= 0 && wall.z < 3) {
        const int stride[3] = {64, 8, 1};
        const Coord l = Tile::CoordAcc::localOffsetToCoord(wall.y);
        out.y = label[size_t(s) * 512 + wall.y];
        if (l[wall.z] > 0) out.x = label[size_t(s) * 512 + wall.y - stride[wall.z]];
        else if (links[s].kind[2 * wall.z] == kLinkSame) out.x = label[size_t(links[s].tile[2 * wall.z][0]) * 512 + wall.y + 7 * stride[wall.z]];
    }
    sides[w] = out;
}

// ------------------------------------------------------------------------------------------------------ the means

// the value of channel at a leaf cell (leaf serial x 512 + offset), in double: the sums' input, read through cell_order
struct CellValue {
    const HATileInfo<Tile>* leaves;
    int channel;
    __host__ __device__ double operator()(int cell) const { return double(leaves[cell >> 9].tile().mData[channel][cell & 511]); }
};

// index.sums := per component, the sum of the values (an iterator over the entries of cell_order), in a fixed order: a
// thread block per chunk of at most kSumChunk cells (cub::DeviceSegmentedReduce, no look-back between blocks), then per
// component over its chunks' sums
template <class Values>
void SumsInFixedOrder(Values values, const ComponentIndex& index) {
    const int n = index.n, n_chunks = index.n_chunks;
    SizeArray(index.chunk_sums, size_t(n_chunks), index, "the component sums' chunks");   // S7 A4 (P4): sized before a capture, so no-ops in it
    SizeArray(index.sums, size_t(n), index, "the component sums");
    size_t chunk_bytes = 0, comp_bytes = 0;
    cub::DeviceSegmentedReduce::Sum(nullptr, chunk_bytes, values, Ptr(index.chunk_sums), n_chunks, Ptr(index.chunk_offsets), Ptr(index.chunk_offsets) + 1);
    cub::DeviceSegmentedReduce::Sum(nullptr, comp_bytes, Ptr(index.chunk_sums), Ptr(index.sums), n, Ptr(index.comp_chunk_offsets),
                                    Ptr(index.comp_chunk_offsets) + 1);
    const size_t bytes = std::max(chunk_bytes, comp_bytes);
    if (index.reduce_temp.size() < bytes) SizeArray(index.reduce_temp, bytes, index, "the component sums' temporary storage");
    cub::DeviceSegmentedReduce::Sum(Ptr(index.reduce_temp), chunk_bytes, values, Ptr(index.chunk_sums), n_chunks, Ptr(index.chunk_offsets),
                                    Ptr(index.chunk_offsets) + 1);
    cub::DeviceSegmentedReduce::Sum(Ptr(index.reduce_temp), comp_bytes, Ptr(index.chunk_sums), Ptr(index.sums), n, Ptr(index.comp_chunk_offsets),
                                    Ptr(index.comp_chunk_offsets) + 1);
}

// index.sums to the host, after a check of the sums' launches
void CopySums(const ComponentIndex& index, std::vector<double>* sums) {
    if (!sums) return;
    CheckCuda("the sums per component");
    const thrust::host_vector<double> h = index.sums;
    sums->assign(h.begin(), h.end());
}

// ------------------------------------------------------------------------------------------------------ the solids' flux

// the outward flux (m^3/s, in double) of the INTERIOR leaf cell `cell` (leaf serial x 512 + offset) through its solid faces
// (ComponentSolidFlux, components.h): each face's area times the face velocity that VelocityVolumeDivergenceOnLeafs sums for
// it, negated on the cell's lower side. Across levels the face is the fine cell's: a fine cell's upper face takes the coarse
// cell's lower face (the ghost cell's velocity, propagated from its parent), a coarse cell's lower face toward finer cells
// its own lower face for each of the four (its ghost children's), its upper face the four fine cells' lower faces. A face
// at the domain's edge counts as solid, as the divergence counts it (its lower one with the cell's velocity, its upper one
// with 0). The products of a float velocity and a power-of-two area, and their sums, are exact in double, so the flux of
// a solid face between two cells of one component cancels exactly. With absolute, each face's |flux| instead (the scale of
// the commit's sealed-group check, src/air/robin.h)
struct SolidFlux {
    const HATileInfo<Tile>* leaves;
    const TileLinks* links;
    const WallBlock* blocks;
    const uint8_t* tri_solid;
    int u_channel;
    double h0;
    bool absolute = false;

    __host__ __device__ double term(double flux) const { return absolute ? fabs(flux) : flux; }

    // the wall-bit face of the owner (its tile, cell offset) along axis a is a solid face: its triangle's three vertices are
    // known, or it has no slot (a closed face to the face rule)
    __host__ __device__ bool solidWall(const Tile& owner, int a, int offset) const {
        const int block = owner.mWallBlock;
        if (blocks == nullptr || block < 0) return true;
        const int t = blocks[block].slot[a * 512 + offset].triangle;
        return t < 0 || tri_solid == nullptr || tri_solid[t] != 0;
    }

    __host__ __device__ double operator()(int cell) const {
        const int s = cell >> 9, c = cell & 511;
        const HATileInfo<Tile>& info = leaves[s];
        const Tile& tile = info.tile();
        const uint8_t tc = tile.mCellType[c];
        if (!(tc & INTERIOR)) return 0;
        const TileLinks& link = links[s];
        const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
        const double h = h0 / double(1 << info.mLevel), area = h * h;
        const int stride[3] = {64, 8, 1};
        double sum = 0;
        for (int a = 0; a < 3; ++a) {
            const double own = double(tile.mData[u_channel + a][c]);   // the cell's lower face
            for (int side = 0; side < 2; ++side) {
                const int sgn = side ? 1 : -1;
                const int d = 2 * a + side;
                const bool inside = side ? l[a] < 7 : l[a] > 0;
                if (inside || link.kind[d] == kLinkSame) {   // a cell of the same level; the upper of the two owns the face
                    const Tile& nt = inside ? tile : leaves[link.tile[d][0]].tile();
                    const int nc = c + sgn * (inside ? 1 : -7) * stride[a];
                    const uint8_t tn = nt.mCellType[nc];
                    const Tile& owner = side ? nt : tile;
                    const int oc = side ? nc : c;
                    const uint8_t to = side ? tn : tc;
                    const bool solid = ((tc | tn) & NEUMANN) || ((to & (0x10 << a)) && solidWall(owner, a, oc));
                    if (solid) sum += term(sgn * area * (side ? double(owner.mData[u_channel + a][oc]) : own));
                } else if (link.kind[d] == kLinkCoarse) {   // the coarse leaf cell the ghost cell across the face stands for
                    const Tile& ct = leaves[link.tile[d][0]].tile();
                    int lc[3];
                    for (int k = 0; k < 3; ++k) {
                        const int nb = info.mTileCoord[k] + (k == a ? sgn : 0);
                        const int g = info.mTileCoord[k] * 8 + l[k] + (k == a ? sgn : 0);
                        lc[k] = (g >> 1) - 8 * (nb >> 1);
                    }
                    const int cc = lc[0] * 64 + lc[1] * 8 + lc[2];
                    if ((tc | ct.mCellType[cc]) & NEUMANN) sum += term(sgn * area * (side ? double(ct.mData[u_channel + a][cc]) : own));
                } else if (link.kind[d] == kLinkFine) {   // the four finer leaf cells across the face, a quarter of it each
                    const int b = a == 0 ? 1 : 0;
                    for (int ob = 0; ob < 2; ++ob)
                        for (int oe = 0; oe < 2; ++oe) {
                            int fl[3], ci = 0;
                            for (int k = 0; k < 3; ++k) {
                                const int nb = info.mTileCoord[k] + (k == a ? sgn : 0);
                                const int g = info.mTileCoord[k] * 8 + l[k] + (k == a ? sgn : 0);
                                const int o = k == a ? (sgn < 0 ? 1 : 0) : (k == b ? ob : oe);
                                const int fg = 2 * g + o;
                                const int ct = fg >> 3;
                                ci |= (ct - 2 * nb) << k;
                                fl[k] = fg - 8 * ct;
                            }
                            const int n = link.tile[d][ci];
                            if (n < 0) continue;   // never: LinksKernel checked the 2:1 balance
                            const Tile& ft = leaves[n].tile();
                            const int fc = fl[0] * 64 + fl[1] * 8 + fl[2];
                            if ((tc | ft.mCellType[fc]) & NEUMANN) sum += term(sgn * (area / 4) * (side ? double(ft.mData[u_channel + a][fc]) : own));
                        }
                } else if (!side) {   // the domain's edge
                    sum += term(-area * own);
                }
            }
        }
        return sum;
    }
};

// a thread per group g: the mean over its cells, its members' sums and cell counts added in the members' order (a group of
// one component: the component's sum over its count, as before the groups). S7 Task 7b: launched over the n components' slots, the
// groups past n_groups empty (SetRecentreGroups pads the offsets) and left alone, so that the launch does not depend on the group count
__global__ void GroupMeansKernel(const double* sums, const int* seg_offsets, const int* members, const int* offsets, int n_slots, double* means) {
    const int g = blockIdx.x * blockDim.x + threadIdx.x;
    if (g >= n_slots || offsets[g] == offsets[g + 1]) return;
    double sum = 0, count = 0;
    for (int i = offsets[g]; i < offsets[g + 1]; ++i) {
        const int k = members[i];
        sum += sums[k];
        count += double(seg_offsets[k + 1] - seg_offsets[k]);
    }
    means[g] = sum / count;
}

__global__ void SubtractMeansKernel(const HATileInfo<Tile>* leaves, const int* cell_order, const int* cell_comp, const uint8_t* recentre,
                                    const int* group, const double* means, int m, int channel) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= m) return;
    const int cell = cell_order[i];
    const int k = cell_comp[i];
    if (!recentre[k]) return;
    leaves[cell >> 9].tile().mData[channel][cell & 511] -= means[group[k]];   // as ReCenterLeafVoxels: the float less a double, rounded to float
}

// S7 A10 (P4): the labelling graph's generation, a mix of its key (the key itself is compared exactly to decide a rebuild)
uint64_t LabelGraphGeneration(const ComponentIndex::LabelGraphKey& k) {
    uint64_t h = 0xCBF29CE484222325ull;
    auto mix = [&h](uint64_t v) { h = (h ^ v) * 0x100000001B3ull; };
    for (const void* p : {k.label, k.keys, k.leaves, k.links, k.state, k.record}) mix(uint64_t(uintptr_t(p)));
    mix(uint64_t(uint32_t(k.n_leaf)));
    mix(uint64_t(uint32_t(k.cap)));
    return h;
}

// S7 A10, kCheckLabelling (test-only, P-R11): 83a5db6's loop - a pass, its CheckCuda, the host's write and read of the change word -
// from the initial keys in index.label, on copies (check_a, check_b), stopped at cap passes as the device's loop is; check_a holds its
// keys after it. Returns its passes
int HostCheckedPasses(ComponentIndex& index, int n_leaf, int cap) {
    const size_t n = size_t(n_leaf) * 512;
    ResizeGrown(index.check_a, n, "the labelling crosscheck's keys");
    ResizeGrown(index.check_b, n, "the labelling crosscheck's keys");
    thrust::copy(ArenaPolicy(), index.label.begin(), index.label.begin() + n, index.check_a.begin());
    ResizeGrown(index.changed, 1, "the labelling's changed word");
    int passes = 0;
    while (true) {
        index.changed[0] = 0;
        LabelPassKernel<<<n_leaf, 512>>>(Ptr(index.leaf_tiles), Ptr(index.links), Ptr(index.check_a), Ptr(index.check_b), Ptr(index.changed));
        CheckCuda("a host-checked labelling pass");
        ++passes;
        index.check_a.swap(index.check_b);   // the pass's result is the next pass's input
        if (index.changed[0] == 0 || passes >= cap) break;
    }
    return passes;
}

// S7 A10, kCheckLabelling: the device loop's keys and pass count against the host-checked loop's (after a synchronisation), one
// comparison a labelling counted into the crosscheck; the first mismatch described
void CompareLabelling(ComponentIndex& index, int n_leaf, int host_passes) {
    air::Crosscheck& check = *index.crosscheck;
    const int passes = LabellingPasses(index);
    const size_t n = size_t(n_leaf) * 512;
    const thrust::host_vector<uint32_t> device_keys(index.label.begin(), index.label.begin() + n);
    const thrust::host_vector<uint32_t> host_keys(index.check_a.begin(), index.check_a.begin() + n);
    long long differ = 0, first = -1;
    for (size_t i = 0; i < n; ++i)
        if (device_keys[i] != host_keys[i]) {
            if (first < 0) first = (long long)i;
            ++differ;
        }
    ++check.checks;
    if (passes == host_passes && differ == 0) return;
    ++check.mismatches;
    if (check.first.empty())
        check.first = fmt::format("the labelling ({} leaf tiles): {} passes on the device, {} by the host-checked loop; {} keys differ{}", n_leaf, passes,
                                  host_passes, differ, first >= 0 ? fmt::format(", the first at leaf cell {}", first) : std::string());
}

}  // namespace

int LabellingPasses(const ComponentIndex& index) {
    if (index.loop_state.size() < 2) return 0;
    int passes = 0;
    if (cudaMemcpyAsync(&passes, Ptr(index.loop_state) + 1, sizeof(int), cudaMemcpyDeviceToHost, cudaStreamPerThread) != cudaSuccess ||
        cudaStreamSynchronize(cudaStreamPerThread) != cudaSuccess)
        throw std::runtime_error("air components: the labelling's pass count (its read)");
    return passes;
}

// ------------------------------------------------------------------------------------------------------ host side

void LabelComponents(HADeviceGrid<Tile>& grid, ComponentIndex& index, air::StepRecord* record) {
    if (record == nullptr) throw std::logic_error("air components: the labelling needs the step record (its error words)");
    index.grid = &grid;
    index.generation = NextGridGeneration();   // S7 A4 (P4): a labelling is a new index for a captured recentring
    index.any_flagged = index.force_any_flagged;   // S7 A5: no component (yet)
    index.n = 0;
    index.n_open = 0;
    index.n_chunks = 0;
    index.cell_comp.clear();
    index.chunk_offsets.assign(1, 0);
    index.comp_chunk_offsets.assign(1, 0);
    // the leaf tiles in the grid's order (level by level, as air::LeafCells), and every tile's leaf serial
    const int n_all = int(grid.hAllTiles.size());
    thrust::host_vector<HATileInfo<Tile>> leaves;
    thrust::host_vector<int> all_to_leaf(n_all, -1);
    for (int i = 0; i < n_all; ++i)
        if (grid.hAllTiles[i].mType & LEAF) {
            all_to_leaf[i] = int(leaves.size());
            leaves.push_back(grid.hAllTiles[i]);
        }
    index.level_first.assign(grid.mNumLayers + 1, 0);
    for (uint32_t level = 0; level < grid.mNumLayers; ++level) index.level_first[level + 1] = index.level_first[level] + int(grid.hNumTiles[level]);
    AssignGrown(index.leaf_tiles, leaves.begin(), leaves.end(), "the labelling's leaf tiles");   // S7 A3, P1: were index.leaf_tiles = leaves and index.all_to_leaf = all_to_leaf
    AssignGrown(index.all_to_leaf, all_to_leaf.begin(), all_to_leaf.end(), "the labelling's all-to-leaf map");
    const int n_leaf = int(leaves.size());
    if (int64_t(n_leaf) * 512 >= int64_t(kClosedBit))   // a key holds the cell's index in 31 bits
        throw std::runtime_error(fmt::format("air components: {} leaf tiles, more than the labels' {}", n_leaf, kClosedBit / 512 - 1));
    ResizeGrown(index.label, size_t(n_leaf) * 512, "the labelling's labels");   // S7 P1: the labelling's growths noted, with headroom
    ResizeGrown(index.keys, size_t(n_leaf) * 512, "the labelling's keys");
    ResizeGrown(index.links, size_t(n_leaf), "the labelling's links");
    ResizeGrown(index.loop_state, 4, "the labelling's loop state");   // S7 A10: before any capture (P4); Task 10 (Task 9's review M-3): 4 words
    index.cell_order.clear();
    index.seg_offsets.assign(1, 0);
    index.recentre.clear();
    index.group.clear();
    index.group_members.clear();
    index.group_offsets.assign(1, 0);
    index.n_groups = 0;
    index.open.clear();
    if (n_leaf == 0) {   // S7 A10: no pass (the record's count stays the reset's 0; LabellingPasses reads 0)
        index.graph_ran = false;
        if (cudaMemsetAsync(Ptr(index.loop_state), 0, 4 * sizeof(int), cudaStreamPerThread) != cudaSuccess)
            throw std::runtime_error("air components: the labelling's loop state (its memset)");
        return;
    }

    // the hash slots' leaf serials, then each leaf tile's links
    thrust::host_vector<int> level_base(grid.mNumLayers + 1, 0);
    for (uint32_t level = 0; level < grid.mNumLayers; ++level) level_base[level + 1] = level_base[level] + int(1u << grid.hLog2Hashes[level]);
    AssignGrown(index.level_base, level_base.begin(), level_base.end(), "the labelling's level bases");
    ResizeGrown(index.slot_leaf, size_t(level_base[grid.mNumLayers]), "the labelling's slot map");
    auto acc = grid.deviceAccessor();
    SlotMapKernel<<<Blocks(n_all), 256>>>(acc, Ptr(grid.dAllTiles), n_all, Ptr(index.all_to_leaf), Ptr(index.level_base), Ptr(index.slot_leaf));
    // S7 A2: the two link errors go into the record's consecutive words (read at the step's end, thrown with LinkErrorMessage)
    LinksKernel<<<Blocks(n_leaf * 6), 256>>>(acc, Ptr(index.leaf_tiles), n_leaf, Ptr(index.level_base), Ptr(index.slot_leaf), Ptr(index.links),
                                             &record->error[air::kErrLinkGhostParent]);
    CheckCuda("link the leaf tiles");

    // the initial keys, then passes until one changes nothing
    InitKeysKernel<<<n_leaf, 512>>>(Ptr(index.leaf_tiles), Ptr(index.links), Ptr(index.label));
    CheckCuda("the initial keys");
    // S7 A10 (the plan's Task 9): the passes as a conditional-while graph on the air's stream, no host round trip a pass (83a5db6: a
    // launch, a CheckCuda, a host write and a host read of the change word a pass); at most pass_cap passes. The result is in
    // index.label as the host swap left it (LabelResultKernel), the pass count and the cap's verdict in the step's record. The graph
    // is rebuilt (an update where allowed) whenever an array it reads or writes moved, the leaf tiles' count or the cap changed (P4);
    // the arrays were sized above, outside the capture, and nothing in it allocates
    if (index.pass_cap < 1) throw std::invalid_argument(fmt::format("air components: a labelling cap of {} passes (at least 1)", index.pass_cap));
    uint32_t* const a = Ptr(index.label);
    uint32_t* const b = Ptr(index.keys);
    const HATileInfo<Tile>* const leaf_tiles = Ptr(index.leaf_tiles);
    const TileLinks* const links = Ptr(index.links);
    int* const state = Ptr(index.loop_state);
    const int cap = index.pass_cap;
    if (index.use_graph) {
        // kCheckLabelling (test-only): 83a5db6's host-checked loop first, from the same initial keys, on copies
        const bool check = index.crosscheck != nullptr && (index.crosscheck->flags & air::kCheckLabelling) != 0;
        const int host_passes = check ? HostCheckedPasses(index, n_leaf, cap) : 0;
        const ComponentIndex::LabelGraphKey key{a, b, leaf_tiles, links, state, record, n_leaf, cap};
        const uint64_t gen = LabelGraphGeneration(key);
        if (!index.label_graph.built() || !(index.label_key == key)) {
            index.label_graph.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { LabelStartKernel<<<1, 1, 0, s>>>(state, h); },
                                    [&](cudaStream_t s, cudaGraphConditionalHandle h) {
                                        LabelPassParityKernel<<<n_leaf, 512, 0, s>>>(leaf_tiles, links, a, b, state);
                                        LabelStopKernel<<<1, 1, 0, s>>>(state, cap, h);
                                    },
                                    [&](cudaStream_t s, cudaGraphConditionalHandle) {
                                        LabelResultKernel<<<256, 256, 0, s>>>(state, a, b, n_leaf * 512, cap, record);
                                    },
                                    gen);
            index.label_key = key;
        }
        index.label_graph.launch(gen);
        index.graph_ran = true;
        CheckCuda("the labelling's passes");
        if (check) CompareLabelling(index, n_leaf, host_passes);
    } else {
        // S7 Task 10 (folded from Task 9's review, M-5): the legacy profile's labelling is 83a5db6's loop - a pass, its CheckCuda, the
        // host's write and read of the change word, the host swap - with Task 9's cap (at most pass_cap passes; the cap's verdict and the
        // count into the record as the graph's result kernel writes them), so that a legacy row is 83a5db6's paths (spec section 3.6)
        ResizeGrown(index.changed, 1, "the labelling's changed word");
        int passes = 0, last_changed = 0;
        while (true) {
            index.changed[0] = 0;
            LabelPassKernel<<<n_leaf, 512>>>(Ptr(index.leaf_tiles), Ptr(index.links), Ptr(index.label), Ptr(index.keys), Ptr(index.changed));
            CheckCuda("a labelling pass");
            ++passes;
            index.label.swap(index.keys);   // the pass's result is the next pass's input
            last_changed = index.changed[0] != 0 ? 1 : 0;
            if (!last_changed || passes >= cap) break;
        }
        LabelHostResultKernel<<<1, 1>>>(state, passes, last_changed, cap, record);
        index.graph_ran = false;
        CheckCuda("the labelling's result");
    }

    // compaction: the INTERIOR cells sorted by key (stable: ascending within a key), a component per distinct key
    const int n_cells = n_leaf * 512;
    ResizeGrown(index.cell_order, size_t(n_cells), "the labelling's cell order");
    // S7 A3: the compaction's thrust calls on the arena (their temporaries), each in its place and order
    const int m = int(thrust::copy_if(ArenaPolicy(), thrust::counting_iterator<int>(0), thrust::counting_iterator<int>(n_cells), index.label.begin(),
                                      index.cell_order.begin(), IsLabelled()) -
                      index.cell_order.begin());
    index.cell_order.resize(m);
    if (m == 0) return;
    thrust::device_vector<uint32_t>& sorted = index.keys;   // the passes are done with it; it holds n_cells >= m keys
    thrust::gather(ArenaPolicy(), index.cell_order.begin(), index.cell_order.end(), index.label.begin(), sorted.begin());
    thrust::stable_sort_by_key(ArenaPolicy(), sorted.begin(), sorted.begin() + m, index.cell_order.begin());
    ResizeGrown(index.cell_comp, size_t(m), "the labelling's cell components");
    HeadsKernel<<<Blocks(m), 256>>>(Ptr(sorted), m, Ptr(index.cell_comp));
    ResizeGrown(index.seg_offsets, size_t(m) + 1, "the labelling's segment offsets");
    const int n = int(thrust::copy_if(ArenaPolicy(), thrust::counting_iterator<int>(0), thrust::counting_iterator<int>(m), index.cell_comp.begin(),
                                      index.seg_offsets.begin(), NonZeroInt{}) -
                      index.seg_offsets.begin());
    index.seg_offsets.resize(n + 1);
    index.seg_offsets[n] = m;
    ResizeGrown(index.open, size_t(n), "the components' open flags");
    ResizeGrown(index.recentre, size_t(n), "the components' recentre flags");
    ComponentFlagsKernel<<<Blocks(n), 256>>>(Ptr(sorted), Ptr(index.seg_offsets), n, Ptr(index.open), Ptr(index.recentre));
    thrust::inclusive_scan(ArenaPolicy(), index.cell_comp.begin(), index.cell_comp.end(), index.cell_comp.begin());   // integers: exact
    ScatterLabelsKernel<<<Blocks(m), 256>>>(Ptr(index.cell_order), Ptr(index.cell_comp), m, Ptr(index.label));
    // the chunks of the recentring's sums: each component's cells cut into chunks of at most kSumChunk
    ResizeGrown(index.comp_chunk_offsets, size_t(n) + 1, "the components' chunk offsets");
    ChunkCountsKernel<<<Blocks(n + 1), 256>>>(Ptr(index.seg_offsets), n, Ptr(index.comp_chunk_offsets));
    thrust::exclusive_scan(ArenaPolicy(), index.comp_chunk_offsets.begin(), index.comp_chunk_offsets.end(), index.comp_chunk_offsets.begin());   // integers
    const int n_chunks = index.comp_chunk_offsets[n];
    ResizeGrown(index.chunk_offsets, size_t(n_chunks) + 1, "the sums' chunk offsets");
    ChunkStartsKernel<<<Blocks(n), 256>>>(Ptr(index.seg_offsets), Ptr(index.comp_chunk_offsets), n, Ptr(index.chunk_offsets));
    index.chunk_offsets[n_chunks] = m;
    CheckCuda("compact the labels");
    index.n = n;
    index.n_chunks = n_chunks;
    index.n_open = int(thrust::count(ArenaPolicy(), index.open.begin(), index.open.end(), uint8_t(1)));
    // every component a recentring group of its own
    ResizeGrown(index.group, size_t(n), "the components' groups");
    thrust::sequence(ArenaPolicy(), index.group.begin(), index.group.end());
    AssignGrown(index.group_members, index.group.begin(), index.group.end(), "the groups' members");   // S7 A3, P1: was index.group_members = index.group
    ResizeGrown(index.group_offsets, size_t(n) + 1, "the groups' offsets");
    thrust::sequence(ArenaPolicy(), index.group_offsets.begin(), index.group_offsets.end());
    index.n_groups = n;
    index.any_flagged = index.force_any_flagged || index.n_open < n;   // S7 A5: LabelComponents flags every pocket (ComponentFlagsKernel)
    ReserveRecentring(index);   // S7 A4 (P4): a recentring allocates nothing (it can be captured)
}

std::string LinkErrorMessage(const ComponentIndex& index, int link_error, int leaf_serial) {
    const char* const what = link_error == kErrGhostParent ? "a ghost neighbour whose parent is not a leaf"
                                                            : "a non-leaf neighbour whose children on its side are not all leaves (2:1 balance)";
    if (leaf_serial < 0 || leaf_serial >= int(index.leaf_tiles.size()))
        return fmt::format("air components: the leaf tile of serial {} (not among the {} labelled) has {}", leaf_serial, index.leaf_tiles.size(), what);
    const HATileInfo<Tile> info = index.leaf_tiles[leaf_serial];   // one element, downloaded
    return fmt::format("air components: the leaf tile {} of level {} has {}", info.mTileCoord, info.mLevel, what);
}

void BuildComponentTable(const ComponentIndex& index, const std::vector<air::Wall>& walls, int wall_level, ComponentTable& table) {
    const int n = index.n;
    table.comp.assign(n, air::Component());
    table.shared_area.clear();
    table.wall_components.assign(walls.size(), std::make_pair(-1, -1));
    if (n > 0) {
        const thrust::host_vector<int> offsets = index.seg_offsets;
        const thrust::host_vector<uint8_t> open = index.open;
        for (int k = 0; k < n; ++k) {
            table.comp[k].cells = offsets[k + 1] - offsets[k];
            table.comp[k].open = open[k];
        }
    }
    if (walls.empty()) return;
    if (wall_level < 0 || wall_level + 1 >= int(index.level_first.size()))
        throw std::logic_error(fmt::format("air components: the walls' level {} is not a level of the labelled grid", wall_level));

    // each wall's two components, on the device
    thrust::host_vector<int3> wall_cells(walls.size());
    for (size_t w = 0; w < walls.size(); ++w) wall_cells[w] = make_int3(walls[w].tile, walls[w].cell, walls[w].axis);
    // S7 A3, P1: the index's kept arrays (were two device_vectors per call)
    AssignGrown(index.table_walls, wall_cells.begin(), wall_cells.end(), "the component table's walls");
    const int n_walls = int(walls.size()), n_all = int(index.all_to_leaf.size());
    if (index.table_sides.size() < size_t(n_walls)) ResizeGrown(index.table_sides, size_t(n_walls), "the component table's wall sides");
    WallSidesKernel<<<Blocks(n_walls), 256>>>(Ptr(index.table_walls), n_walls, index.level_first[wall_level], n_all, Ptr(index.all_to_leaf), Ptr(index.links),
                                              Ptr(index.label), Ptr(index.table_sides));
    CheckCuda("the walls' components");
    const thrust::host_vector<uint2> sides(index.table_sides.begin(), index.table_sides.begin() + n_walls);

    // A_W (walls with one side in the component), area_internal (both sides) and the shared areas, in the walls' order
    std::vector<std::tuple<int, int, int>> pairs;   // (P, P', wall), P < P'
    for (int w = 0; w < n_walls; ++w) {
        const uint2 side = sides[w];
        if (side.x == kNoComponent || side.y == kNoComponent || side.x >= uint32_t(n) || side.y >= uint32_t(n))
            throw std::logic_error(fmt::format("air components: wall {} (tile {}, cell {}, axis {}) is not between two INTERIOR leaf cells of level {}", w,
                                               walls[w].tile, walls[w].cell, walls[w].axis, wall_level));
        const int minus = int(side.x), plus = int(side.y);
        table.wall_components[w] = std::make_pair(minus, plus);
        if (minus != plus) {   // s = +1 for one component and -1 for the other: the G diagonal of both, their shared area
            table.comp[minus].area_W += walls[w].area;
            table.comp[plus].area_W += walls[w].area;
            pairs.emplace_back(std::min(minus, plus), std::max(minus, plus), w);
        } else {   // s = 0: both sides in the component
            table.comp[minus].area_internal += walls[w].area;
        }
    }
    std::stable_sort(pairs.begin(), pairs.end(), [](const std::tuple<int, int, int>& p, const std::tuple<int, int, int>& q) {
        return std::get<0>(p) != std::get<0>(q) ? std::get<0>(p) < std::get<0>(q) : std::get<1>(p) < std::get<1>(q);
    });
    for (const std::tuple<int, int, int>& pair : pairs) {
        const int p = std::get<0>(pair), q = std::get<1>(pair), w = std::get<2>(pair);
        if (table.shared_area.empty() || std::get<0>(table.shared_area.back()) != p || std::get<1>(table.shared_area.back()) != q)
            table.shared_area.emplace_back(p, q, 0.0);
        std::get<2>(table.shared_area.back()) += walls[w].area;
    }
}

void ComponentChannelSums(HADeviceGrid<Tile>& grid, int channel, const ComponentIndex& index, std::vector<double>* sums) {
    if (&grid != index.grid) throw std::logic_error("ComponentChannelSums: the grid is not the one the components label");
    SizeArray(index.sums, size_t(index.n), index, "the component sums");
    if (index.n > 0) SumsInFixedOrder(thrust::make_transform_iterator(Ptr(index.cell_order), CellValue{Ptr(index.leaf_tiles), channel}), index);
    CopySums(index, sums);
}

void SetRecentreGroups(ComponentIndex& index, const std::vector<int>& rep, const std::vector<uint8_t>& recentre) {
    const int n = index.n;
    if (int(rep.size()) != n || int(recentre.size()) != n)
        throw std::logic_error(fmt::format("SetRecentreGroups: {} groups and {} flags for {} components", rep.size(), recentre.size(), n));
    std::vector<int> group(n), offsets(1, 0);
    for (int k = 0; k < n; ++k) {   // the groups in the order of their lowest components
        const int r = rep[k];
        if (r < 0 || r > k || rep[r] != r) throw std::logic_error(fmt::format("SetRecentreGroups: component {}: representative {}", k, r));
        if (r == k) {
            group[k] = int(offsets.size()) - 1;
            offsets.push_back(0);
        } else {
            group[k] = group[r];
            if (recentre[k] != recentre[r])
                throw std::logic_error(fmt::format("SetRecentreGroups: components {} and {} of one group with different recentre flags", r, k));
        }
    }
    const int n_groups = int(offsets.size()) - 1;
    for (int k = 0; k < n; ++k) ++offsets[group[k] + 1];
    for (int g = 0; g < n_groups; ++g) offsets[g + 1] += offsets[g];
    std::vector<int> members(n), cursor(offsets.begin(), offsets.end() - 1);
    for (int k = 0; k < n; ++k) members[cursor[group[k]]++] = k;   // ascending within a group
    // S7 Task 7b (Task 7's review M-5): n + 1 offsets whatever the group count, the groups past n_groups empty, so that a captured
    // recentring (GroupMeansKernel over the n slots) holds no group count: the Robin solves' groups and the commit's (a group per
    // pocket) share one capture instead of a rebuild at each switch
    offsets.resize(size_t(n) + 1, offsets.back());
    // S7 A4 (P4): a captured recentring holds these arrays' addresses (their sizes are n and n + 1); a move or a new size is a new generation
    const void* const before[4] = {Ptr(index.group), Ptr(index.group_members), Ptr(index.group_offsets), Ptr(index.recentre)};
    const size_t sizes[4] = {index.group.size(), index.group_members.size(), index.group_offsets.size(), index.recentre.size()};
    AssignGrown(index.group, group.begin(), group.end(), "the components' groups");
    AssignGrown(index.group_members, members.begin(), members.end(), "the groups' members");
    AssignGrown(index.group_offsets, offsets.begin(), offsets.end(), "the groups' offsets");
    AssignGrown(index.recentre, recentre.begin(), recentre.end(), "the components' recentre flags");
    const void* const after[4] = {Ptr(index.group), Ptr(index.group_members), Ptr(index.group_offsets), Ptr(index.recentre)};
    const size_t sizes_after[4] = {index.group.size(), index.group_members.size(), index.group_offsets.size(), index.recentre.size()};
    for (int a = 0; a < 4; ++a)
        if (before[a] != after[a] || sizes[a] != sizes_after[a]) index.generation = NextGridGeneration();
    index.n_groups = n_groups;   // S7 Task 7b: no longer in a capture (was a new generation when it changed)
    // S7 A5: whether the solves recentre at all (an unflagged component's subtraction returns: the same r without the launch)
    index.any_flagged = index.force_any_flagged || std::any_of(recentre.begin(), recentre.end(), [](uint8_t f) { return f != 0; });
}

void ComponentSolidFlux(const ComponentIndex& index, int u_channel, const WallBlock* blocks, const uint8_t* tri_solid, std::vector<double>& flux,
                        std::vector<double>* abs_flux) {
    for (const bool absolute : {false, true}) {
        if (absolute && !abs_flux) break;
        SizeArray(index.sums, size_t(index.n), index, "the component sums");
        if (index.n > 0) {
            const SolidFlux cell_flux{Ptr(index.leaf_tiles), Ptr(index.links), blocks, tri_solid, u_channel, double(index.grid->mH0), absolute};
            SumsInFixedOrder(thrust::make_transform_iterator(Ptr(index.cell_order), cell_flux), index);
        }
        CopySums(index, absolute ? abs_flux : &flux);
    }
}

void RecentrePerComponent(HADeviceGrid<Tile>& grid, int channel, const ComponentIndex& index) {
    if (&grid != index.grid) throw std::logic_error("RecentrePerComponent: the grid is not the one the components label");
    const int n = index.n, m = int(index.cell_order.size());
    if (n == 0) return;
    // the sums in a fixed order: a thread block per chunk, then per component over its chunks, then per group over its members
    ComponentChannelSums(grid, channel, index, nullptr);
    // S7 A4: a no-op after ReserveRecentring. S7 Task 7b: the n slots of the groups (the first n_groups used), not n_groups
    SizeArray(index.group_means, size_t(n), index, "the groups' means");
    GroupMeansKernel<<<Blocks(n), 256>>>(Ptr(index.sums), Ptr(index.seg_offsets), Ptr(index.group_members), Ptr(index.group_offsets), n,
                                         Ptr(index.group_means));
    SubtractMeansKernel<<<Blocks(m), 256>>>(Ptr(index.leaf_tiles), Ptr(index.cell_order), Ptr(index.cell_comp), Ptr(index.recentre),
                                            Ptr(index.group), Ptr(index.group_means), m, channel);
    const cudaError_t err = cudaGetLastError();   // no synchronisation: the solve's next kernels follow on the same stream
    if (err != cudaSuccess) throw std::runtime_error(std::string("air components: the recentring: ") + cudaGetErrorString(err));
}

void ReserveRecentring(const ComponentIndex& index) {
    SizeArray(index.sums, size_t(index.n), index, "the component sums");
    SizeArray(index.chunk_sums, size_t(index.n_chunks), index, "the component sums' chunks");
    SizeArray(index.group_means, size_t(index.n), index, "the groups' means");   // S7 Task 7b: the n slots (was n_groups)
    if (index.n == 0) return;
    // RecentrePerComponent's two size queries (ComponentChannelSums' iterator: the channel is a value, not a type)
    const auto values = thrust::make_transform_iterator(Ptr(index.cell_order), CellValue{Ptr(index.leaf_tiles), 0});
    size_t chunk_bytes = 0, comp_bytes = 0;
    cub::DeviceSegmentedReduce::Sum(nullptr, chunk_bytes, values, Ptr(index.chunk_sums), index.n_chunks, Ptr(index.chunk_offsets),
                                    Ptr(index.chunk_offsets) + 1);
    cub::DeviceSegmentedReduce::Sum(nullptr, comp_bytes, Ptr(index.chunk_sums), Ptr(index.sums), index.n, Ptr(index.comp_chunk_offsets),
                                    Ptr(index.comp_chunk_offsets) + 1);
    const size_t bytes = std::max(chunk_bytes, comp_bytes);
    if (index.reduce_temp.size() < bytes) SizeArray(index.reduce_temp, bytes, index, "the component sums' temporary storage");
}
