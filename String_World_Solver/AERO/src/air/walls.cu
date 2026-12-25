// walls.h: the per-tile triangle lists, the band's lock, the wall build and its checks, the tile-hash load check, and the advection's
// view of the sheet (S2 section 4.7; the predicate and the advection's tests are src/air/wall_cross.cuh's).
// Determinism: no float atomics (the build's only atomics are integer minima: the per-face key and the first error of
// each kind); the lists are sorted; the wall list is written in canonical order by a block scan.
// S7 A2: CheckCuda is a launch check; the build's three reports read its error words from the downloads it makes anyway, staged
// through pinned buffers (one cudaMemcpyAsync per array, one stream synchronisation per report).
#include "walls.h"
#include "air_arena.h"         // air::Arena: the thrust calls' and the locked count's temporaries (S7 A3, P1)
#include "air_scratch.cuh"     // the kept arrays' noted growth and ArenaPolicy (S7 P1; one definition since Task 7)
#include "air_step_record.h"   // air::SyncKernels
#include <algorithm>
#include <climits>
#include <cmath>
#include <initializer_list>
#include <cub/cub.cuh>
#include <fmt/format.h>
#include <stdexcept>
#include <string>
#include <thrust/copy.h>
#include <thrust/device_vector.h>
#include <thrust/execution_policy.h>
#include <thrust/extrema.h>
#include <thrust/fill.h>
#include <thrust/functional.h>
#include <thrust/host_vector.h>
#include <thrust/iterator/constant_iterator.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/reduce.h>
#include <thrust/scan.h>
#include <thrust/sort.h>
#include <thrust/transform_reduce.h>
#include <unordered_map>

namespace {

constexpr unsigned long long kNoCrossing = ~0ull;
constexpr unsigned int kNoError = 0xFFFFFFFFu;
// the build's checks; each records the smallest id at which it failed (an integer atomicMin, so the report is the same in
// every run): a face id b * 1536 + axis * 512 + cell for the first two and the last, a tile's index in dAllTiles for the band
enum BuildError { kErrOpen = 0, kErrLevel = 1, kErrBand = 2, kErrSlot = 3, kNumErrors = 4 };
constexpr int kFaces = 3 * 512;

void CheckCuda(const char* what) {   // S7 A2: a launch check; CS_SYNC_KERNELS=1 synchronises too (the contact solver's rule)
    cudaError_t err = cudaGetLastError();
    if (err == cudaSuccess && air::SyncKernels()) err = cudaDeviceSynchronize();
    if (err != cudaSuccess) throw std::runtime_error(std::string("air walls: ") + what + ": " + cudaGetErrorString(err));
}

// one of the build's staged downloads: dst (pinned) := src (device), bytes
struct StagedCopy {
    void* dst;
    const void* src;
    size_t bytes;
};

// the downloads of one report (S7 A2): one cudaMemcpyAsync each into the pinned staging, then one synchronisation of the air's
// stream, after which the staged values (and every launch before them) are complete
void Download(std::initializer_list<StagedCopy> copies) {
    for (const StagedCopy& c : copies) {
        if (c.bytes == 0) continue;
        const cudaError_t err = cudaMemcpyAsync(c.dst, c.src, c.bytes, cudaMemcpyDeviceToHost, cudaStreamPerThread);
        if (err != cudaSuccess) throw std::runtime_error(std::string("air walls: the staged download: ") + cudaGetErrorString(err));
    }
    const cudaError_t err = cudaStreamSynchronize(cudaStreamPerThread);
    if (err != cudaSuccess) throw std::runtime_error(std::string("air walls: the staged download: ") + cudaGetErrorString(err));
}

template <class T>
T* Ptr(thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }
template <class T>
const T* Ptr(const thrust::device_vector<T>& v) { return thrust::raw_pointer_cast(v.data()); }

// S7 A3, P1: the kept arrays' growth (AtLeast, noted: air_scratch.cuh since Task 7) and the thrust policy of the air's step (ArenaPolicy)
using air::ArenaPolicy;
using air::AtLeast;
using air::GrowthWatch;
using air::ResizeGrown;

// ------------------------------------------------------------------------------------------------- the predicate

// the predicate (CrossTriangle) and the triangle loader are src/air/wall_cross.cuh's, shared with the advection's particle
// test (S2 section 4.7(a)); the build's view of the sheet as they read it
__device__ __forceinline__ SheetTriangles Triangles(const WallBuildInput& in) {
    SheetTriangles s;
    s.tris = in.d_tris, s.edge_rank = in.d_edge_rank, s.x = in.d_x;
    return s;
}

// the segment of the lower face along axis a of the cell g (global cell of fine_level): from the lower neighbour's
// centre P to the cell's centre Q (exact: dx is a power of 2)
__device__ __forceinline__ void FaceSegment(const int g[3], int a, double dx, double3& P, double3& Q) {
    Q = make_double3((g[0] + 0.5) * dx, (g[1] + 0.5) * dx, (g[2] + 0.5) * dx);
    P = Q;
    if (a == 0) P.x -= dx;
    else if (a == 1) P.y -= dx;
    else P.z -= dx;
}

__device__ __forceinline__ unsigned int FaceId(int b, int a, int c) { return unsigned(b) * kFaces + unsigned(a) * 512u + unsigned(c); }

// the cell of the - neighbour tile (along a) next to the tile's layer l[a] = 0: its index among the 64 of that layer
__device__ __forceinline__ int HaloIndex(const Coord& l, int a) {
    const int o1 = a == 0 ? 1 : 0, o2 = a == 2 ? 1 : 2;
    return l[o1] * 8 + l[o2];
}

// ------------------------------------------------------------------------------------------------------ the lists

// the triangle's box in cells of fine_level, dilated by dil cells: [lo, hi] per axis
__device__ __forceinline__ void CellBox(const WallBuildInput& in, int t, double dx, int dil, long long lo[3], long long hi[3]) {
    const int3 v = in.d_tris[t];
    const float3 A = in.d_x[v.x], B = in.d_x[v.y], C = in.d_x[v.z];
    const double mn[3] = {fmin(fmin(double(A.x), double(B.x)), double(C.x)), fmin(fmin(double(A.y), double(B.y)), double(C.y)),
                          fmin(fmin(double(A.z), double(B.z)), double(C.z))};
    const double mx[3] = {fmax(fmax(double(A.x), double(B.x)), double(C.x)), fmax(fmax(double(A.y), double(B.y)), double(C.y)),
                          fmax(fmax(double(A.z), double(B.z)), double(C.z))};
    for (int a = 0; a < 3; ++a) {
        lo[a] = (long long)floor(mn[a] / dx) - dil;
        hi[a] = (long long)floor(mx[a] / dx) + dil;
    }
}

// the tile range at level of triangle t's dilated box, clipped to the domain (n0 level-0 tiles per axis); false if empty
__device__ __forceinline__ bool TileRange(const WallBuildInput& in, int t, int level, int fine_level, double dx, int dil, int3 n0, long long tlo[3],
                                          long long thi[3]) {
    long long lo[3], hi[3];
    CellBox(in, t, dx, dil, lo, hi);
    const int shift = 3 + fine_level - level;   // cells of fine_level per tile of level: 8 * 2^(fine_level - level)
    const long long n[3] = {(long long)n0.x << level, (long long)n0.y << level, (long long)n0.z << level};
    for (int a = 0; a < 3; ++a) {
        tlo[a] = lo[a] >> shift;   // arithmetic shift: floor division
        thi[a] = hi[a] >> shift;
        if (tlo[a] < 0) tlo[a] = 0;
        if (thi[a] > n[a] - 1) thi[a] = n[a] - 1;
        if (tlo[a] > thi[a]) return false;
    }
    return true;
}

__global__ void CountTriangleTilesKernel(const WallBuildInput in, int n_levels, double dx, int dil, int3 n0, int* counts) {
    const int tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= in.n_tri * n_levels) return;
    const int t = tid / n_levels, level = tid % n_levels;
    long long lo[3], hi[3];
    counts[tid] = TileRange(in, t, level, n_levels - 1, dx, dil, n0, lo, hi) ? int((hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) * (hi[2] - lo[2] + 1)) : 0;
}

__global__ void FillTriangleTilesKernel(const WallBuildInput in, int n_levels, double dx, int dil, int3 n0, const int* starts,
                                        unsigned long long* keys, int* tris) {
    const int tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= in.n_tri * n_levels) return;
    const int t = tid / n_levels, level = tid % n_levels;
    long long lo[3], hi[3];
    if (!TileRange(in, t, level, n_levels - 1, dx, dil, n0, lo, hi)) return;
    int s = starts[tid];
    for (long long i = lo[0]; i <= hi[0]; ++i)
        for (long long j = lo[1]; j <= hi[1]; ++j)
            for (long long k = lo[2]; k <= hi[2]; ++k) {
                keys[s] = TileListKey(level, int(i), int(j), int(k));
                tris[s++] = t;
            }
}

__device__ __forceinline__ unsigned long long TileKey(const HATileInfo<Tile>& info) {
    return TileListKey(info.mLevel, info.mTileCoord[0], info.mTileCoord[1], info.mTileCoord[2]);
}

// a leaf tile is locked when its key is in the lists (the sheet's band) or its box meets a solid dilated by `dilation` m or a
// dryer's nozzle volume (FluidParams::boxLocksTile, src/air/boundaries.h); it is a band tile (mIsBand, the seed region "band",
// S2 section 4.12) when its key is in the lists
__global__ void MarkLockedKernel(HATileInfo<Tile>* tiles, int n, const unsigned long long* keys, int n_keys, const FluidParams params, double h0,
                                 double dilation) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const HATileInfo<Tile> info = tiles[i];
    if (!(info.mType & LEAF)) return;
    bool locked = n_keys > 0 && FindKey(keys, n_keys, TileKey(info)) >= 0;
    info.tile().mIsBand = locked;
    if (!locked && params.mBoxNumSolids > 0) {
        const double size = 8.0 * h0 / double(1 << info.mLevel);
        double lo[3], hi[3];
        for (int a = 0; a < 3; ++a) lo[a] = double(info.mTileCoord[a]) * size, hi[a] = lo[a] + size;
        locked = params.boxLocksTile(lo, hi, dilation);
    }
    info.tile().mIsLockedRefine = locked;
}

// ------------------------------------------------------------------------------------------------------ the build

// per tile of dAllTiles: a leaf tile of fine_level with a list is a band tile (band_key[its index at fine_level] = its key
// index, -1 for every other tile of fine_level); a leaf tile with a list at another level fails the band check
__global__ void BandTilesKernel(const HATileInfo<Tile>* all, int n_all, int fine_level, int first_fine, const unsigned long long* keys, int n_keys,
                                int* band_key, unsigned int* errors) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_all) return;
    const HATileInfo<Tile> info = all[i];
    const int q = (info.mType & LEAF) ? FindKey(keys, n_keys, TileKey(info)) : -1;
    if (info.mLevel == fine_level) band_key[i - first_fine] = q;
    else if (q >= 0) atomicMin(&errors[kErrBand], unsigned(i));
}

// one block of 512 threads per band tile b, a thread per cell: the candidate faces, their checks and the nearest
// crossing of each face (best_out, b * 1536 + axis * 512 + cell, kNoCrossing for none); the tile's walls and solid faces
__global__ void __launch_bounds__(512) WallCrossingsKernel(HATileAccessor<Tile> acc, const HATileInfo<Tile>* fine_tiles, const int* band_tiles,
                                                           const int* band_keys, const int* list_offsets, const int* list_tris, const WallBuildInput in,
                                                           const FluidParams params, float time, double dx, int fine_level,
                                                           unsigned long long* best_out, int* n_walls, int* n_solids, unsigned int* errors) {
    __shared__ unsigned long long best[kFaces];
    __shared__ uint8_t ctype[512];
    __shared__ uint8_t htype[3][64];   // the - neighbour tiles' cells next to the tile, per axis (HaloIndex)
    __shared__ int nbr_leaf[3];        // the - neighbour tile along each axis is a leaf of fine_level
    const int b = blockIdx.x, c = threadIdx.x;
    const HATileInfo<Tile> info = fine_tiles[band_tiles[b]];
    const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
    for (int s = c; s < kFaces; s += blockDim.x) best[s] = kNoCrossing;
    int boundary_axis, boundary_off;
    // the cell types the step's assignment will give these cells (FluidEuler's NFM pass; the bytes hold another step's)
    ctype[c] = params.cellType(time, acc, info, l, boundary_axis, boundary_off);
    if (c < 3) {
        Coord nc = info.mTileCoord;
        nc[c] -= 1;
        nbr_leaf[c] = nc[c] >= 0 && acc.tileInfoCopy(fine_level, nc).isLeaf();
    }
    __syncthreads();
    if (c < 192) {
        const int a = c / 64, r = c % 64;
        if (nbr_leaf[a]) {
            Coord nc = info.mTileCoord;
            nc[a] -= 1;
            const HATileInfo<Tile> ninfo = acc.tileInfoCopy(fine_level, nc);
            Coord nl;
            nl[a] = 7;
            nl[a == 0 ? 1 : 0] = r / 8;
            nl[a == 2 ? 1 : 2] = r % 8;
            htype[a][r] = params.cellType(time, acc, ninfo, nl, boundary_axis, boundary_off);
        }
    }
    __syncthreads();

    const int g[3] = {info.mTileCoord[0] * 8 + l[0], info.mTileCoord[1] * 8 + l[1], info.mTileCoord[2] * 8 + l[2]};
    const int stride[3] = {64, 8, 1};
    const int q = band_keys[b];
    for (int s = list_offsets[q]; s < list_offsets[q + 1]; ++s) {
        const int t = list_tris[s];
        long long lo[3], hi[3];
        CellBox(in, t, dx, 1, lo, hi);   // the candidates: cells of the box dilated by one cell
        if (g[0] < lo[0] || g[0] > hi[0] || g[1] < lo[1] || g[1] > hi[1] || g[2] < lo[2] || g[2] > hi[2]) continue;
        const TriangleData tri = LoadTriangle(Triangles(in), t);
        for (int a = 0; a < 3; ++a) {
            if (g[a] == 0) continue;   // the domain's lower side: the cell has no lower neighbour
            uint8_t tn;
            if (l[a] > 0) tn = ctype[c - stride[a]];
            else if (!nbr_leaf[a]) {   // the lower neighbour is not a cell of fine_level
                atomicMin(&errors[kErrLevel], FaceId(b, a, c));
                continue;
            } else tn = htype[a][HaloIndex(l, a)];
            const uint8_t tc = ctype[c];
            if ((tc | tn) & DIRICHLET) {   // an open side's layer
                atomicMin(&errors[kErrOpen], FaceId(b, a, c));
                continue;
            }
            if ((tc | tn) & NEUMANN) continue;   // the floor or a solid closes the face already: not a wall
            double3 P, Q;
            FaceSegment(g, a, dx, P, Q);
            const Crossing x = CrossTriangle(P, Q, tri, t);
            if (!x.hit) continue;
            const float dist = float(fabs(x.t - 0.5) * dx);   // from the face centre, >= 0: its bits order as the float
            atomicMin(&best[a * 512 + c], (unsigned long long)__float_as_uint(dist) << 32 | unsigned(t));
        }
    }
    __syncthreads();

    int walls = 0, solids = 0;
    for (int a = 0; a < 3; ++a) {
        const unsigned long long key = best[a * 512 + c];
        best_out[size_t(b) * kFaces + a * 512 + c] = key;
        if (key == kNoCrossing) continue;
        const int3 v = in.d_tris[int(key & 0xFFFFFFFFu)];
        if (in.d_known[v.x] && in.d_known[v.y] && in.d_known[v.z]) ++solids;
        else ++walls;
    }
    typedef cub::BlockReduce<int, 512> Reduce;
    __shared__ typename Reduce::TempStorage reduce;
    const int tile_walls = Reduce(reduce).Sum(walls);
    __syncthreads();
    const int tile_solids = Reduce(reduce).Sum(solids);
    if (c == 0) n_walls[b] = tile_walls, n_solids[b] = tile_solids;
}

// a wall of the host list, as the device writes it: WallRecord (walls.h, S7 A3: the build's kept array holds them)

// one block of 512 threads per band tile b with a block (block_of[b] >= 0): the winners' slots, the bits, the tile's
// mWallBlock, and its walls at wall_offset[b] in (cell offset, axis) order
__global__ void __launch_bounds__(512) WallSlotsKernel(const HATileInfo<Tile>* fine_tiles, const int* band_tiles, const unsigned long long* best_in,
                                                       const int* block_of, const int* wall_offset, const WallBuildInput in, double dx, WallBlock* blocks,
                                                       int capacity, WallRecord* walls, unsigned int* errors) {
    const int b = blockIdx.x, c = threadIdx.x;
    const int block = block_of[b];
    if (block < 0) return;   // the whole thread block: no wall, no solid face
    if (block >= capacity) {   // never: the host reserved the blocks; never write past the array
        if (c == 0) atomicMin(&errors[kErrSlot], FaceId(b, 0, 0));
        return;
    }
    const int tile_index = band_tiles[b];
    const HATileInfo<Tile> info = fine_tiles[tile_index];
    Tile& tile = info.tile();
    const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
    const int g[3] = {info.mTileCoord[0] * 8 + l[0], info.mTileCoord[1] * 8 + l[1], info.mTileCoord[2] * 8 + l[2]};
    uint8_t bits = 0;
    WallRecord rec[3];
    int n = 0;
    for (int a = 0; a < 3; ++a) {
        const unsigned long long key = best_in[size_t(b) * kFaces + a * 512 + c];
        if (key == kNoCrossing) continue;
        const int t = int(key & 0xFFFFFFFFu);
        const TriangleData tri = LoadTriangle(Triangles(in), t);
        double3 P, Q;
        FaceSegment(g, a, dx, P, Q);
        const Crossing x = CrossTriangle(P, Q, tri, t);   // the same predicate on the same operands as the first pass
        if (!x.hit) {
            atomicMin(&errors[kErrSlot], FaceId(b, a, c));
            continue;
        }
        const float3 nt = in.d_normals[t];
        const float tau = a == 0 ? nt.x : (a == 1 ? nt.y : nt.z);
        const bool solid = in.d_known[tri.id[0]] && in.d_known[tri.id[1]] && in.d_known[tri.id[2]];
        double v[3] = {0, 0, 0};   // the velocity at the crossing, interpolated by its barycentric weights
        for (int k = 0; k < 3; ++k) {
            const float3 vk = in.d_v[tri.id[k]];
            v[0] += x.b[k] * vk.x, v[1] += x.b[k] * vk.y, v[2] += x.b[k] * vk.z;
        }
        const double nv = double(nt.x) * v[0] + double(nt.y) * v[1] + double(nt.z) * v[2];
        const float sigma = in.d_sigma_s_tri[t];
        const float gamma = (solid || !(sigma > 0)) ? 0.f : float(double(in.rho) * dx * fabs(double(tau)) / double(sigma));
        blocks[block].slot[a * 512 + c] = WallSlot{t, {float(x.b[0]), float(x.b[1]), float(x.b[2])}, tau, gamma, float(double(tau) * nv)};
        bits |= uint8_t(0x10 << a);
        if (!solid) {
            WallRecord& r = rec[n++];
            r.tile = tile_index, r.cell = c, r.axis = a, r.triangle = t;
            for (int k = 0; k < 3; ++k) r.b[k] = x.b[k];
            r.tau = double(tau), r.area = dx * dx;
        }
    }
    tile.mCellType[c] = uint8_t(tile.mCellType[c] | bits);
    if (c == 0) tile.mWallBlock = block;
    typedef cub::BlockScan<int, 512> Scan;
    __shared__ typename Scan::TempStorage scan;
    int pos = 0;
    Scan(scan).ExclusiveSum(n, pos);
    for (int k = 0; k < n; ++k) walls[wall_offset[b] + pos + k] = rec[k];
}

// the conversion and the normals of UploadSheetState
__global__ void SheetToFloatKernel(int n, const double* x, const double* v, float3* xf, float3* vf, double* speed) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    xf[i] = make_float3(float(x[3 * i]), float(x[3 * i + 1]), float(x[3 * i + 2]));
    vf[i] = make_float3(float(v[3 * i]), float(v[3 * i + 1]), float(v[3 * i + 2]));
    speed[i] = sqrt(v[3 * i] * v[3 * i] + v[3 * i + 1] * v[3 * i + 1] + v[3 * i + 2] * v[3 * i + 2]);
}

// (B - A) x (C - A) normalised, from the float positions (the ones the build tests), in double. A triangle whose
// |(B - A) x (C - A)| is not above 1e-12 L^2 (L its longest edge; 0 when its corners coincide) has no normal: its index
// goes to *degenerate (the smallest such index, an integer atomicMin) and its normal is 0. Also the triangle's box, the
// minimum and the maximum of its float corners (the advection's particle test, S2 section 4.7(a))
__global__ void TriangleNormalsKernel(int n, const int3* tris, const float3* x, float3* normals, float3* lo, float3* hi, int* degenerate) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n) return;
    const int3 v = tris[t];
    {
        const float3 a = x[v.x], b = x[v.y], c = x[v.z];
        lo[t] = make_float3(fminf(fminf(a.x, b.x), c.x), fminf(fminf(a.y, b.y), c.y), fminf(fminf(a.z, b.z), c.z));
        hi[t] = make_float3(fmaxf(fmaxf(a.x, b.x), c.x), fmaxf(fmaxf(a.y, b.y), c.y), fmaxf(fmaxf(a.z, b.z), c.z));
    }
    const double3 A = ToDouble(x[v.x]), B = ToDouble(x[v.y]), C = ToDouble(x[v.z]);
    const double u[3] = {B.x - A.x, B.y - A.y, B.z - A.z}, w[3] = {C.x - A.x, C.y - A.y, C.z - A.z};
    // each product rounded on its own (no fma): the triangle with its corners in the other order gets exactly -m
    const double m[3] = {__dsub_rn(__dmul_rn(u[1], w[2]), __dmul_rn(u[2], w[1])), __dsub_rn(__dmul_rn(u[2], w[0]), __dmul_rn(u[0], w[2])),
                         __dsub_rn(__dmul_rn(u[0], w[1]), __dmul_rn(u[1], w[0]))};
    const double len = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    const double d[3] = {w[0] - u[0], w[1] - u[1], w[2] - u[2]};
    const double L2 = fmax(fmax(u[0] * u[0] + u[1] * u[1] + u[2] * u[2], w[0] * w[0] + w[1] * w[1] + w[2] * w[2]), d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (!(len > 1e-12 * L2)) {
        atomicMin(degenerate, t);
        normals[t] = make_float3(0.f, 0.f, 0.f);
        return;
    }
    normals[t] = make_float3(float(m[0] / len), float(m[1] / len), float(m[2] / len));
}

struct IsNonNegative {
    __host__ __device__ bool operator()(int v) const { return v >= 0; }
};

// the centre of the lower face along axis a of the cell at offset c of the tile at coord, level fine_level (m)
std::string FacePosition(const Coord& coord, int a, int c, double dx) {
    const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
    double p[3];
    for (int k = 0; k < 3; ++k) p[k] = (coord[k] * 8 + l[k] + (k == a ? 0.0 : 0.5)) * dx;
    return fmt::format("({:.6g}, {:.6g}, {:.6g}) m", p[0], p[1], p[2]);
}

}  // namespace

// ------------------------------------------------------------------------------------------------------ host side

void BuildTriangleTileLists(const HADeviceGrid<Tile>& grid, const WallBuildInput& in, int fine_level, int dilation_cells, TriangleTileLists& lists) {
    if (fine_level < 0 || fine_level >= int(grid.mNumLayers)) throw std::invalid_argument("BuildTriangleTileLists: fine_level " + std::to_string(fine_level));
    if (dilation_cells < 2) throw std::invalid_argument("BuildTriangleTileLists: a dilation of " + std::to_string(dilation_cells) + " cells, below 2");
    lists.fine_level = fine_level;
    lists.dilation_cells = dilation_cells;
    // the domain: its level-0 tiles
    int n0[3] = {0, 0, 0};
    for (uint32_t j = 0; j < grid.hNumTiles[0]; ++j)
        for (int a = 0; a < 3; ++a) n0[a] = std::max(n0[a], grid.hTileArrays[0][j].mTileCoord[a] + 1);
    for (int a = 0; a < 3; ++a)   // the keys hold 20 bits per tile coordinate
        if ((long long)n0[a] << fine_level >= (1LL << 20))
            throw std::invalid_argument("BuildTriangleTileLists: the domain has 2^20 or more tiles of level " + std::to_string(fine_level) + " along an axis");
    const int n_levels = fine_level + 1;
    const double dx = double(grid.mH0) / double(1 << fine_level);
    const int n_pairs = in.n_tri * n_levels;
    lists.keys.clear();
    lists.tris.clear();
    lists.offsets.assign(1, 0);
    if (in.n_tri == 0) return;
    ResizeGrown(lists.pair_counts, size_t(n_pairs), "the triangle lists' pair_counts");   // S7 P1: a noted high-water growth
    ResizeGrown(lists.pair_starts, size_t(n_pairs), "the triangle lists' pair_starts");   // S7 P1: a noted high-water growth
    const int threads = 256, grid_n = (n_pairs + threads - 1) / threads;
    CountTriangleTilesKernel<<<grid_n, threads>>>(in, n_levels, dx, dilation_cells, make_int3(n0[0], n0[1], n0[2]), Ptr(lists.pair_counts));
    CheckCuda("count the triangles' tiles");
    thrust::exclusive_scan(ArenaPolicy(), lists.pair_counts.begin(), lists.pair_counts.end(), lists.pair_starts.begin());   // S7 A3: on the arena
    const int total = int(lists.pair_starts.back()) + int(lists.pair_counts.back());
    ResizeGrown(lists.pair_keys, size_t(total), "the triangle lists' pair_keys");
    ResizeGrown(lists.tris, size_t(total), "the triangle lists' tris");
    if (total == 0) return;
    FillTriangleTilesKernel<<<grid_n, threads>>>(in, n_levels, dx, dilation_cells, make_int3(n0[0], n0[1], n0[2]), Ptr(lists.pair_starts),
                                                 Ptr(lists.pair_keys), Ptr(lists.tris));
    CheckCuda("fill the triangles' tiles");
    // filled triangle by triangle, so a stable sort by key leaves each tile's triangles ascending
    thrust::stable_sort_by_key(ArenaPolicy(), lists.pair_keys.begin(), lists.pair_keys.end(), lists.tris.begin());   // S7 A3: on the arena
    ResizeGrown(lists.keys, size_t(total), "the triangle lists' keys");
    ResizeGrown(lists.key_counts, size_t(total), "the triangle lists' key_counts");
    const auto ends = thrust::reduce_by_key(ArenaPolicy(), lists.pair_keys.begin(), lists.pair_keys.end(), thrust::constant_iterator<int>(1),
                                            lists.keys.begin(), lists.key_counts.begin());
    const int n_keys = int(ends.first - lists.keys.begin());
    lists.keys.resize(n_keys);
    ResizeGrown(lists.offsets, size_t(n_keys) + 1, "the triangle lists' offsets");
    thrust::exclusive_scan(ArenaPolicy(), lists.key_counts.begin(), lists.key_counts.begin() + n_keys, lists.offsets.begin());
    lists.offsets[n_keys] = total;
    CheckCuda("sort the lists");
}

void MarkLockedTiles(HADeviceGrid<Tile>& grid, const TriangleTileLists* lists, const FluidParams& params) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) return;
    const double h0 = double(grid.mH0), dilation = double(params.mBandCells) * h0 / double(1 << params.mFineLevel);
    const unsigned long long* keys = lists ? Ptr(lists->keys) : nullptr;
    const int n_keys = lists ? int(lists->keys.size()) : 0;
    MarkLockedKernel<<<(n + 255) / 256, 256>>>(Ptr(grid.dAllTiles), n, keys, n_keys, params, h0, dilation);
    CheckCuda("mark the locked tiles");
}

// per tile of dAllTiles: 1 for a leaf tile whose lock is set
struct LockedLeafTile {
    const HATileInfo<Tile>* tiles;
    __host__ __device__ int operator()(int i) const {
        const HATileInfo<Tile>& info = tiles[i];
        return (info.mType & LEAF) && info.tile().mIsLockedRefine ? 1 : 0;
    }
};

void CountLockedLeafTilesAsync(HADeviceGrid<Tile>& grid, int* d_count) {
    const int n = int(grid.dAllTiles.size());
    if (n == 0) {   // the record's word := 0, on the stream
        if (cudaMemsetAsync(d_count, 0, sizeof(int), cudaStreamPerThread) != cudaSuccess) throw std::runtime_error("air walls: count the locked tiles: memset");
        return;
    }
    const auto values = thrust::make_transform_iterator(thrust::counting_iterator<int>(0), LockedLeafTile{Ptr(grid.dAllTiles)});
    size_t bytes = 0;
    cub::DeviceReduce::Sum(nullptr, bytes, values, d_count, n, cudaStreamPerThread);
    cub::DeviceReduce::Sum(air::Arena().raw(bytes, 2), bytes, values, d_count, n, cudaStreamPerThread);   // S7 A3: the arena's slot 2
    CheckCuda("count the locked tiles");
}

PinnedBuffer::~PinnedBuffer() {
    if (data) cudaFreeHost(data);
}

void* PinnedBuffer::reserve(size_t n) {
    if (n > bytes) {   // every copy into the old buffer was synchronised before the next build asks for more
        const bool freed = data != nullptr;
        if (data) cudaFreeHost(data);
        data = nullptr;
        bytes = 0;
        const size_t grown = n + n / 2;   // headroom: a band that grows a little does not reallocate every step
        if (cudaMallocHost(&data, grown) != cudaSuccess) throw std::runtime_error("air walls: the pinned staging of " + std::to_string(grown) + " bytes");
        air::NoteGrowth("the wall build's pinned staging", grown, freed ? 2 : 1);   // S7 P1: a noted high-water growth
        bytes = grown;
    }
    return data;
}

void ClearStepWalls(HADeviceGrid<Tile>& grid) {
    grid.launchVoxelFuncOnAllTiles(
        [] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) {
            Tile& tile = info.tile();
            if (info.mType & LEAF) tile.type(l_ijk) &= uint8_t(~kWallBits);
            if (l_ijk[0] == 0 && l_ijk[1] == 0 && l_ijk[2] == 0) tile.mWallBlock = -1;
        },
        LEAF | NONLEAF | GHOST);
    CheckCuda("clear the step's walls");
}

WallBuildResult BuildWalls(HADeviceGrid<Tile>& grid, const WallBuildInput& in, const TriangleTileLists& lists, const FluidParams& params, double time,
                           int step, WallBuildStaging& staging, WallBuildScratch& scratch, WallBlockArray& blocks, std::vector<air::Wall>& host_walls) {
    WallBuildResult result;
    host_walls.clear();
    const int lb = lists.fine_level;
    if (lb < 0 || lb >= int(grid.mNumLayers) || lists.keys.empty() || grid.hNumTiles[lb] == 0) return result;
    const int n_fine = int(grid.hNumTiles[lb]), n_all = int(grid.dAllTiles.size()), n_keys = int(lists.keys.size());
    int first_fine = 0;
    for (int level = 0; level < lb; ++level) first_fine += int(grid.hNumTiles[level]);
    const double dx = double(grid.mH0) / double(1 << lb);
    const std::string at = fmt::format("air: the wall build at step {} (t = {:.9g} s)", step, time);

    // the checks' words on the device, staged to the host with each report's download (S7 A2); band_tiles_h the staged band tiles
    // S7 A3, P1: the build's device arrays are scratch's (SheetWalls::scratch), kept from build to build; were device_vectors per build
    thrust::device_vector<unsigned int>& errors = scratch.errors;
    errors.assign(kNumErrors, kNoError);
    unsigned int* const e = staging.errors.as<unsigned int>(kNumErrors);
    const StagedCopy errors_copy{e, Ptr(errors), size_t(kNumErrors) * sizeof(unsigned int)};
    const int* band_tiles_h = nullptr;
    auto report = [&]() {
        auto face = [&](unsigned int id, int& a) {
            const int b = int(id / kFaces), c = int(id % 512);
            a = int((id % kFaces) / 512);
            return FacePosition(grid.hTileArrays[lb][band_tiles_h[b]].mTileCoord, a, c, dx);
        };
        static const char* axes = "xyz";
        int a = 0;
        if (e[kErrOpen] != kNoError) {
            const std::string where = face(e[kErrOpen], a);
            throw std::runtime_error(fmt::format("{}: the sheet reaches an open side's layer: the candidate face at {} (axis {}, level {}) has a DIRICHLET "
                                                 "(open) cell; keep the sheet band_cells cells inside the open layers",
                                                 at, where, axes[a], lb));
        }
        if (e[kErrLevel] != kNoError) {
            const std::string where = face(e[kErrLevel], a);
            throw std::runtime_error(fmt::format("{}: the band's dilation failed: the candidate face at {} (axis {}) lies between cells of different "
                                                 "levels, its lower cell not a leaf of level {}",
                                                 at, where, axes[a], lb));
        }
        if (e[kErrBand] != kNoError) {
            const HATileInfo<Tile>& info = grid.hAllTiles[e[kErrBand]];
            throw std::runtime_error(fmt::format("{}: the band was not refined: the leaf tile {} of level {} meets the sheet's band, below fine_level {}", at,
                                                 info.mTileCoord, info.mLevel, lb));
        }
        if (e[kErrSlot] != kNoError) {
            const std::string where = face(e[kErrSlot], a);
            throw std::logic_error(fmt::format("{}: the face at {} (axis {}): its winning crossing was not found again, or its block lies beyond the array",
                                               at, where, axes[a]));
        }
    };

    // the band tiles, in the order of grid.dTileArrays[lb] (the tile serial index)
    AtLeast(scratch.band_key, size_t(n_fine), "the wall build's band_key");
    const auto band_key = scratch.band_key.begin();
    thrust::fill_n(ArenaPolicy(), band_key, n_fine, -1);
    BandTilesKernel<<<(n_all + 255) / 256, 256>>>(Ptr(grid.dAllTiles), n_all, lb, first_fine, Ptr(lists.keys), n_keys, Ptr(scratch.band_key), Ptr(errors));
    CheckCuda("find the band tiles");
    int* const band_tiles = AtLeast(scratch.band_tiles, size_t(n_fine), "the wall build's band_tiles");
    int* const band_keys = AtLeast(scratch.band_keys, size_t(n_fine), "the wall build's band_keys");
    // S7 A3: the two copy_ifs on the arena (their temporaries), each reading its count back as before
    const int n_band = int(thrust::copy_if(ArenaPolicy(), thrust::counting_iterator<int>(0), thrust::counting_iterator<int>(n_fine), band_key,
                                           scratch.band_tiles.begin(), IsNonNegative()) -
                           scratch.band_tiles.begin());
    thrust::copy_if(ArenaPolicy(), band_key, band_key + n_fine, scratch.band_keys.begin(), IsNonNegative());
    // the first report's download: the band tiles and the errors (one synchronisation)
    int* const band_tiles_staged = staging.band_tiles.as<int>(size_t(std::max(n_band, 1)));
    Download({StagedCopy{band_tiles_staged, band_tiles, size_t(n_band) * sizeof(int)}, errors_copy});
    band_tiles_h = band_tiles_staged;
    result.n_band_tiles = n_band;
    // the first report runs here for n_band > 0 too (before S7 it ran only for n_band == 0, else after the crossings): a band error
    // (a leaf tile with a list below fine_level) ends the build before the crossing kernel runs on the unrefined band, and a build
    // with both a band error and a crossing error reports the band error, where the old order reported the open or level error
    report();
    if (n_band == 0) return result;

    // the crossings
    unsigned long long* const best = AtLeast(scratch.best, size_t(n_band) * kFaces, "the wall build's best");
    int* const tile_walls = AtLeast(scratch.tile_walls, size_t(n_band), "the wall build's tile_walls");
    int* const tile_solids = AtLeast(scratch.tile_solids, size_t(n_band), "the wall build's tile_solids");
    const WallBuildInput input = in;
    WallCrossingsKernel<<<n_band, 512>>>(grid.deviceAccessor(), Ptr(grid.dTileArrays[lb]), band_tiles, band_keys, Ptr(lists.offsets),
                                         Ptr(lists.tris), input, params, float(time), dx, lb, best, tile_walls, tile_solids,
                                         Ptr(errors));
    CheckCuda("find the crossings");
    // the second report's download: the per-tile counts and the errors (one synchronisation)
    int* const walls_h = staging.counts.as<int>(2 * size_t(n_band));
    int* const solids_h = walls_h + n_band;
    Download({StagedCopy{walls_h, tile_walls, size_t(n_band) * sizeof(int)}, StagedCopy{solids_h, tile_solids, size_t(n_band) * sizeof(int)},
              errors_copy});
    report();

    // the blocks, in band order: a tile with a wall or a solid face gets the next one; its walls start at wall_offset
    thrust::host_vector<int> block_of(n_band, -1), wall_offset(n_band, 0);
    int n_blocks = 0;
    for (int b = 0; b < n_band; ++b) {
        wall_offset[b] = result.n_walls;
        result.n_walls += walls_h[b];
        result.n_solid_faces += solids_h[b];
        if (walls_h[b] + solids_h[b] > 0) block_of[b] = n_blocks++;
    }
    if (n_blocks == 0) return result;
    blocks.reserve(size_t(n_blocks));   // invalidates the array's data(): fetched below
    if (blocks.capacity() < size_t(n_blocks)) throw std::logic_error(at + ": the wall block array did not grow to the blocks needed");
    // the host's numbering to the device (the same copies as the device_vectors' construction), the walls' array grown when too small
    int* const block_of_d = AtLeast(scratch.block_of, size_t(n_band), "the wall build's block_of");
    int* const wall_offset_d = AtLeast(scratch.wall_offset, size_t(n_band), "the wall build's wall_offset");
    thrust::copy(block_of.begin(), block_of.end(), scratch.block_of.begin());
    thrust::copy(wall_offset.begin(), wall_offset.end(), scratch.wall_offset.begin());
    WallRecord* const walls_d = AtLeast(scratch.walls, size_t(std::max(result.n_walls, 1)), "the wall build's walls");
    WallSlotsKernel<<<n_band, 512>>>(Ptr(grid.dTileArrays[lb]), band_tiles, best, block_of_d, wall_offset_d, input, dx, blocks.data(),
                                     int(std::min<size_t>(blocks.capacity(), size_t(INT_MAX))), walls_d, Ptr(errors));
    CheckCuda("write the wall slots");
    // the third report's download: the walls and the errors (one synchronisation)
    WallRecord* const walls = staging.walls.as<WallRecord>(size_t(std::max(result.n_walls, 1)));
    Download({StagedCopy{walls, walls_d, size_t(result.n_walls) * sizeof(WallRecord)}, errors_copy});
    report();

    host_walls.resize(result.n_walls);
    for (int w = 0; w < result.n_walls; ++w) {
        const WallRecord& r = walls[w];
        air::Wall& out = host_walls[w];
        out.tile = r.tile, out.cell = r.cell, out.axis = r.axis, out.triangle = r.triangle;
        for (int k = 0; k < 3; ++k) out.b[k] = r.b[k];
        out.tau = r.tau, out.area = r.area;
    }
    return result;
}

void TileLoadCheck::check(const HADeviceGrid<Tile>& grid, int step, const char* when) {
    if (step != warned_step) warned.assign(grid.mNumLayers, 0), warned_step = step;
    for (int level = 0; level < int(grid.mNumLayers); ++level) {
        const long long count = grid.hNumTiles[level];
        const long long cap = level < int(capacity.size()) && capacity[level] > 0 ? capacity[level] : (1LL << grid.hLog2Hashes[level]);
        if (4 * count > 3 * cap)
            throw std::runtime_error(fmt::format("air: step {}, {}: level {} holds {} tiles, more than 3/4 of the {} entries of its tile hash", step, when,
                                                 level, count, cap));
        if (2 * count > cap && !warned[level]) {
            Warn("air: step {}, {}: level {} holds {} tiles, more than half of the {} entries of its tile hash", step, when, level, count, cap);
            warned[level] = 1;
        }
    }
}

AdvectionWalls SheetWalls::advection() {
    AdvectionWalls w;
    w.keys = Ptr(lists.keys);
    w.n_keys = int(lists.keys.size());
    w.offsets = Ptr(lists.offsets);
    w.list_tris = Ptr(lists.tris);
    w.sheet.tris = Ptr(tris), w.sheet.edge_rank = Ptr(edge_rank), w.sheet.x = Ptr(x);
    w.tri_lo = Ptr(tri_lo), w.tri_hi = Ptr(tri_hi);
    w.fine_level = lists.fine_level;
    advect_counters.assign(kAdvectionCounters, 0ull);
    w.counters = Ptr(advect_counters);
    if (record_capacity > 0) {
        ResizeGrown(replaced, size_t(record_capacity), "the advection's replaced faces (test-only)");
        w.replaced = Ptr(replaced);
        w.replaced_capacity = record_capacity;
    }
    return w;
}

WallBuildInput SheetWalls::input(float rho) const {
    WallBuildInput in;
    in.n_tri = n_triangles;
    in.d_tris = Ptr(tris);
    in.n_vertices = n_vertices;
    in.d_x = Ptr(x);
    in.d_v = Ptr(v);
    in.d_known = Ptr(known);
    in.d_normals = Ptr(normals);
    in.rho = rho;
    in.d_sigma_s_tri = Ptr(sigma_s);
    in.d_edge_rank = Ptr(edge_rank);
    return in;
}

void SetSheetTopology(SheetWalls& sheet, int n_vertices, int n_triangles, const int* host_triangles, const double* host_sigma_s) {
    if (n_vertices < 3 || n_triangles < 1 || host_triangles == nullptr)
        throw std::invalid_argument(fmt::format("set_sheet: {} vertices and {} triangles (at least 3 and 1, with the triangles' vertex ids)", n_vertices, n_triangles));
    std::vector<int3> tris(n_triangles);
    std::unordered_map<unsigned long long, std::vector<int>> edges;   // (lower id << 32 | higher id) -> its triangles
    for (int t = 0; t < n_triangles; ++t) {
        const int* v = host_triangles + 3 * t;
        for (int k = 0; k < 3; ++k)
            if (v[k] < 0 || v[k] >= n_vertices) throw std::invalid_argument(fmt::format("set_sheet: triangle {} has vertex id {}, outside [0, {})", t, v[k], n_vertices));
        if (v[0] == v[1] || v[1] == v[2] || v[2] == v[0]) throw std::invalid_argument(fmt::format("set_sheet: triangle {} repeats a vertex", t));
        tris[t] = make_int3(v[0], v[1], v[2]);
        for (int k = 0; k < 3; ++k) {
            const unsigned a = unsigned(v[k]), b = unsigned(v[(k + 1) % 3]);
            edges[(unsigned long long)std::min(a, b) << 32 | std::max(a, b)].push_back(t);
        }
    }
    std::vector<int3> rank(n_triangles);
    for (int t = 0; t < n_triangles; ++t) {
        const int* v = host_triangles + 3 * t;
        int r[3];
        for (int k = 0; k < 3; ++k) {
            const unsigned a = unsigned(v[k]), b = unsigned(v[(k + 1) % 3]);
            r[k] = INT_MAX;
            for (int o : edges[(unsigned long long)std::min(a, b) << 32 | std::max(a, b)])
                if (o != t) r[k] = std::min(r[k], o);
        }
        rank[t] = make_int3(r[0], r[1], r[2]);
    }
    std::vector<float> sigma(n_triangles, 0.f);
    if (host_sigma_s)
        for (int t = 0; t < n_triangles; ++t) sigma[t] = float(host_sigma_s[t]);
    sheet.n_vertices = n_vertices;
    sheet.n_triangles = n_triangles;
    sheet.tris.assign(tris.begin(), tris.end());
    sheet.edge_rank.assign(rank.begin(), rank.end());
    sheet.sigma_s.assign(sigma.begin(), sigma.end());
    sheet.x.resize(n_vertices);
    sheet.v.resize(n_vertices);
    sheet.known.resize(n_vertices);
    sheet.speed.resize(n_vertices);
    sheet.normals.resize(n_triangles);
    sheet.tri_lo.resize(n_triangles);
    sheet.tri_hi.resize(n_triangles);
}

double UploadSheetState(SheetWalls& sheet, const double* d_x, const double* d_v, const uint8_t* d_known) {
    if (!d_x || !d_v || !d_known) throw std::invalid_argument("begin_step: the sheet's positions, velocities and known flags must all be given");
    const int nv = sheet.n_vertices, nt = sheet.n_triangles;
    SheetToFloatKernel<<<(nv + 255) / 256, 256>>>(nv, d_x, d_v, Ptr(sheet.x), Ptr(sheet.v), Ptr(sheet.speed));
    if (cudaMemcpy(Ptr(sheet.known), d_known, size_t(nv), cudaMemcpyDeviceToDevice) != cudaSuccess) throw std::runtime_error("begin_step: copying the known flags");
    thrust::device_vector<int>& degenerate = sheet.degenerate;   // S7 A3, P1: the sheet's, kept (was a device_vector per upload)
    degenerate.assign(1, INT_MAX);
    TriangleNormalsKernel<<<(nt + 255) / 256, 256>>>(nt, Ptr(sheet.tris), Ptr(sheet.x), Ptr(sheet.normals), Ptr(sheet.tri_lo), Ptr(sheet.tri_hi),
                                                     Ptr(degenerate));
    CheckCuda("upload the sheet");
    const int bad = degenerate[0];
    if (bad != INT_MAX) {   // no normal, so no tau, gamma or reliable weights for its crossings
        const int3 v = sheet.tris[bad];
        throw std::invalid_argument(fmt::format("begin_step: triangle {} (vertices {}, {}, {}) has no area at x^n: |(B - A) x (C - A)| is not above "
                                                "1e-12 L^2, L its longest edge",
                                                bad, v.x, v.y, v.z));
    }
    sheet.v_max = thrust::reduce(ArenaPolicy(), sheet.speed.begin(), sheet.speed.end(), 0.0, thrust::maximum<double>());   // S7 A3: on the arena
    return sheet.v_max;
}
