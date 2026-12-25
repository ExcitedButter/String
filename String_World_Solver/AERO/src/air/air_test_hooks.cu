// air_test_hooks.h: the test hooks, inside air (they include FluidEuler.h and the device headers of the walls).
#include "air_test_hooks.h"
#include "FluidEuler.h"
#include "air_arena.h"   // S7 P1, P4 (Task 7): the arena's slots and epoch, the growth tally
#include "air_graph.h"
#include "air_solver.h"
#include "air_step_record.h"
#include "boundaries.h"
#include "components.h"
#include "robin.h"
#include "wall_block.cuh"
#include "walls.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <thrust/device_vector.h>
#include <thrust/host_vector.h>
#include <tuple>

namespace air {
namespace {

HADeviceGrid<Tile>& NewestGrid(AirSolver& solver) { return *solver.euler().grid_ptrs.back(); }

// the tiles of the grid whose type is in types, in the grid's order (level by level), as LeafCells lists the leaf ones
std::vector<HATileInfo<Tile>> TilesOfType(HADeviceGrid<Tile>& grid, uint8_t types) {
    std::vector<HATileInfo<Tile>> tiles;
    for (const auto& info : grid.hAllTiles)
        if (info.mType & types) tiles.push_back(info);
    return tiles;
}

thrust::device_vector<Tile*> TilePointers(const std::vector<HATileInfo<Tile>>& tiles) {
    thrust::host_vector<Tile*> pointers(tiles.size());
    for (size_t t = 0; t < tiles.size(); ++t) pointers[t] = tiles[t].mTilePtr;
    return pointers;
}

void CheckCuda(const char* what) {
    cudaError_t err = cudaGetLastError();
    if (err == cudaSuccess) err = cudaDeviceSynchronize();
    if (err != cudaSuccess) throw std::runtime_error(std::string("air test hooks: ") + what + ": " + cudaGetErrorString(err));
}

// one block per tile: the 512 cell values of channel from values (tile t's at t * 512), or 0 without values
__global__ void WriteChannelKernel(Tile* const* tiles, int channel, const float* values) {
    Tile* tile = tiles[blockIdx.x];
    for (int i = threadIdx.x; i < int(Tile::SIZE); i += blockDim.x)
        tile->mData[channel][i] = values ? values[size_t(blockIdx.x) * Tile::SIZE + i] : 0.f;
}

__global__ void ReadChannelKernel(Tile* const* tiles, int channel, float* values) {
    const Tile* tile = tiles[blockIdx.x];
    for (int i = threadIdx.x; i < int(Tile::SIZE); i += blockDim.x) values[size_t(blockIdx.x) * Tile::SIZE + i] = tile->mData[channel][i];
}

// a thread per wall: its slot in its tile's block of blocks (tiles[w] its owner's tile; faces[w] its cell and axis), triangle kNoSlot
// without a block or a wall bit
__global__ void ReadSlotsKernel(Tile* const* tiles, const int2* faces, int n, const WallBlock* blocks, int* triangle, float* b) {
    const int w = blockIdx.x * blockDim.x + threadIdx.x;
    if (w >= n) return;
    const Tile* tile = tiles[w];
    const int cell = faces[w].x, axis = faces[w].y;
    triangle[w] = kNoSlot;
    b[3 * w] = b[3 * w + 1] = b[3 * w + 2] = 0.f;
    if (blocks == nullptr || tile->mWallBlock < 0 || !isWallFace(tile->mCellType[cell], axis)) return;
    const WallSlot& slot = wallSlot(blocks, tile->mWallBlock, axis, cell);
    triangle[w] = slot.triangle;
    for (int k = 0; k < 3; ++k) b[3 * w + k] = slot.b[k];
}

__global__ void ReadTypesKernel(Tile* const* tiles, uint8_t* types) {
    const Tile* tile = tiles[blockIdx.x];
    for (int i = threadIdx.x; i < int(Tile::SIZE); i += blockDim.x) types[size_t(blockIdx.x) * Tile::SIZE + i] = tile->mCellType[i];
}

// tile t gets block t, and bit 4 + axis on the cells that marks flags (512 per tile)
__global__ void MarkWallsKernel(Tile* const* tiles, const uint8_t* marks, int axis) {
    Tile* tile = tiles[blockIdx.x];
    if (threadIdx.x == 0) tile->mWallBlock = int(blockIdx.x);
    for (int i = threadIdx.x; i < int(Tile::SIZE); i += blockDim.x)
        if (marks[size_t(blockIdx.x) * Tile::SIZE + i]) tile->mCellType[i] |= uint8_t(0x10 << axis);
}

// block t: every slot {triangle -1, b 0, tau 1, gamma, datum 0}; tile t gets block t
__global__ void FillBlocksKernel(Tile* const* tiles, WallBlock* blocks, float gamma) {
    WallBlock& block = blocks[blockIdx.x];
    for (int s = threadIdx.x; s < 3 * int(Tile::SIZE); s += blockDim.x) block.slot[s] = WallSlot{-1, {0.f, 0.f, 0.f}, 1.f, gamma, 0.f};
    if (threadIdx.x == 0) tiles[blockIdx.x]->mWallBlock = int(blockIdx.x);
}

void WriteChannel(const thrust::device_vector<Tile*>& tiles, int channel, const std::vector<float>* values) {
    if (tiles.empty()) return;
    thrust::device_vector<float> d_values;
    if (values) d_values.assign(values->begin(), values->end());
    WriteChannelKernel<<<int(tiles.size()), 128>>>(thrust::raw_pointer_cast(tiles.data()), channel,
                                                   values ? thrust::raw_pointer_cast(d_values.data()) : nullptr);
    CheckCuda("write a channel");
}

std::vector<float> ReadChannel(const thrust::device_vector<Tile*>& tiles, int channel) {
    std::vector<float> values(tiles.size() * Tile::SIZE);
    if (tiles.empty()) return values;
    thrust::device_vector<float> d_values(values.size());
    ReadChannelKernel<<<int(tiles.size()), 128>>>(thrust::raw_pointer_cast(tiles.data()), channel, thrust::raw_pointer_cast(d_values.data()));
    CheckCuda("read a channel");
    thrust::copy(d_values.begin(), d_values.end(), values.begin());
    return values;
}

// the leaf tiles' pointers, after checking that a vector indexed like LeafCells fits them
thrust::device_vector<Tile*> LeafPointers(HADeviceGrid<Tile>& grid, size_t vector_size, const char* what) {
    auto tiles = TilePointers(TilesOfType(grid, LEAF));
    if (vector_size != tiles.size() * Tile::SIZE)
        throw std::invalid_argument(std::string(what) + ": the vector has " + std::to_string(vector_size) + " values, the leaf cells are " +
                                    std::to_string(tiles.size() * Tile::SIZE));
    return tiles;
}

// a fixed pseudo-random field: tile t's cell i gets a value in [-1, 1) from an integer hash of t * 512 + i where the cell is
// INTERIOR, 0 elsewhere (CaptureCgIterationMatches' residual)
__global__ void PseudoRandomInteriorKernel(Tile* const* tiles, int channel) {
    Tile* tile = tiles[blockIdx.x];
    for (int i = threadIdx.x; i < int(Tile::SIZE); i += blockDim.x) {
        uint32_t h = uint32_t(blockIdx.x) * uint32_t(Tile::SIZE) + uint32_t(i);
        h ^= h >> 16;
        h *= 0x7feb352du;
        h ^= h >> 15;
        h *= 0x846ca68bu;
        h ^= h >> 16;
        const float v = float(h >> 8) * (2.f / 16777216.f) - 1.f;
        tile->mData[channel][i] = (tile->mCellType[i] & INTERIOR) ? v : 0.f;
    }
}

}  // namespace

std::vector<LeafCell> LeafCells(AirSolver& solver) {
    auto& grid = NewestGrid(solver);
    const auto leaves = TilesOfType(grid, LEAF);
    const auto tiles = TilePointers(leaves);
    std::vector<LeafCell> cells(leaves.size() * Tile::SIZE);
    if (leaves.empty()) return cells;
    thrust::device_vector<uint8_t> d_types(cells.size());
    ReadTypesKernel<<<int(tiles.size()), 128>>>(thrust::raw_pointer_cast(tiles.data()), thrust::raw_pointer_cast(d_types.data()));
    CheckCuda("read the cell types");
    const thrust::host_vector<uint8_t> types = d_types;
    for (size_t t = 0; t < leaves.size(); ++t)
        for (int c = 0; c < int(Tile::SIZE); ++c) {
            LeafCell& cell = cells[t * Tile::SIZE + c];
            const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
            cell.level = leaves[t].mLevel;
            for (int a = 0; a < 3; ++a) cell.ijk[a] = leaves[t].mTileCoord[a] * int(Tile::DIM) + l[a];
            cell.type = types[t * Tile::SIZE + c];
        }
    return cells;
}

void ClearWalls(AirSolver& solver) {
    auto& grid = NewestGrid(solver);
    grid.launchVoxelFuncOnAllTiles(
        [=] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) { info.tile().type(l_ijk) &= uint8_t(~kWallBits); },
        LEAF);
    ResetWallBlocks(grid);
    CheckCuda("clear the walls");
}

int SetWallPlane(AirSolver& solver, int level, int axis, int index, const double lo[3], const double hi[3], float tau, float gamma,
                 float datum) {
    if (axis < 0 || axis > 2) throw std::invalid_argument("SetWallPlane: axis " + std::to_string(axis));
    ClearWalls(solver);
    auto& grid = NewestGrid(solver);
    const double h = double(grid.mH0) / double(1 << level);
    std::vector<Tile*> tiles;      // the tiles with a wall face, tile t getting block t
    std::vector<uint8_t> marks;    // 512 per such tile: 1 on a cell whose lower face along axis is a wall
    for (const auto& info : TilesOfType(grid, LEAF)) {
        if (info.mLevel != level) continue;
        std::vector<uint8_t> mark(Tile::SIZE, 0);
        bool any = false;
        for (int c = 0; c < int(Tile::SIZE); ++c) {
            const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
            bool wall = info.mTileCoord[axis] * int(Tile::DIM) + l[axis] == index;
            for (int a = 0; a < 3 && wall; ++a) {
                const double centre = (info.mTileCoord[a] * int(Tile::DIM) + l[a] + 0.5) * h;
                wall = centre >= lo[a] && centre <= hi[a];
            }
            mark[c] = wall;
            any = any || wall;
        }
        if (!any) continue;
        tiles.push_back(info.mTilePtr);
        marks.insert(marks.end(), mark.begin(), mark.end());
    }
    if (tiles.empty()) return 0;

    WallBlockArray& array = solver.wall_blocks();
    array.reserve(tiles.size());
    std::vector<WallBlock> blocks(tiles.size());   // zero slots
    int faces = 0;
    for (size_t t = 0; t < tiles.size(); ++t)
        for (int c = 0; c < int(Tile::SIZE); ++c)
            if (marks[t * Tile::SIZE + c]) {
                blocks[t].slot[axis * Tile::SIZE + c] = WallSlot{-1, {0.f, 0.f, 0.f}, tau, gamma, datum};
                ++faces;
            }
    if (cudaMemcpy(array.data(), blocks.data(), blocks.size() * sizeof(WallBlock), cudaMemcpyHostToDevice) != cudaSuccess)
        throw std::runtime_error("SetWallPlane: copying the blocks");
    const thrust::device_vector<Tile*> d_tiles(tiles.begin(), tiles.end());
    const thrust::device_vector<uint8_t> d_marks(marks.begin(), marks.end());
    MarkWallsKernel<<<int(tiles.size()), 128>>>(thrust::raw_pointer_cast(d_tiles.data()), thrust::raw_pointer_cast(d_marks.data()), axis);
    CheckCuda("mark the walls");
    return faces;
}

int SetBlocksWithoutBits(AirSolver& solver, int level, float gamma) {
    auto& grid = NewestGrid(solver);
    std::vector<HATileInfo<Tile>> tiles;
    for (const auto& info : TilesOfType(grid, LEAF))
        if (info.mLevel == level) tiles.push_back(info);
    if (tiles.empty()) return 0;
    WallBlockArray& array = solver.wall_blocks();
    array.reserve(tiles.size());
    const auto d_tiles = TilePointers(tiles);
    FillBlocksKernel<<<int(tiles.size()), 128>>>(thrust::raw_pointer_cast(d_tiles.data()), array.data(), gamma);
    CheckCuda("fill the blocks");
    return int(tiles.size());
}

std::vector<float> ApplyNegativeLaplacian(AirSolver& solver, const std::vector<float>& x, bool diagonal) {
    auto& grid = NewestGrid(solver);
    const auto tiles = LeafPointers(grid, x.size(), "ApplyNegativeLaplacian");
    WriteChannel(tiles, Tile::p_channel, &x);
    // the non-leaf tiles' values enter the halos with a zero coefficient only; 0 there keeps them finite (the ghost
    // tiles' values are propagated from their parents by FullNegativeLaplacian)
    WriteChannel(TilePointers(TilesOfType(grid, NONLEAF)), Tile::p_channel, nullptr);
    CalculateNeighborTiles(grid);   // the halo loads read PoissonTile::mNeighbors, which only the projection sets
    FullNegativeLaplacian(grid, Tile::p_channel, Tile::Ap_channel, diagonal, solver.wall_blocks().data());
    CheckCuda("apply the operator");
    return ReadChannel(tiles, Tile::Ap_channel);
}

std::vector<float> ApplyGradient(AirSolver& solver, const std::vector<float>& x) {
    auto& grid = NewestGrid(solver);
    const auto tiles = LeafPointers(grid, x.size(), "ApplyGradient");
    WriteChannel(tiles, Tile::x_channel, &x);
    for (int axis = 0; axis < 3; ++axis) WriteChannel(tiles, 1 + axis, nullptr);   // u := 0 in channels 1, 2, 3
    AddGradientToFaceCenters(grid, Tile::x_channel, 1, solver.wall_blocks().data());
    CheckCuda("apply the gradient");
    std::vector<float> u(x.size() * 3);
    for (int axis = 0; axis < 3; ++axis) {
        const std::vector<float> ua = ReadChannel(tiles, 1 + axis);
        for (size_t c = 0; c < ua.size(); ++c) u[3 * c + axis] = ua[c];
    }
    return u;
}

std::vector<float> SolvePoisson(AirSolver& solver, const std::vector<float>& b, int& iters, bool& converged, bool upstream) {
    auto& grid = NewestGrid(solver);
    const auto tiles = LeafPointers(grid, b.size(), "SolvePoisson");
    WriteChannel(tiles, Tile::b_channel, &b);
    CalculateNeighborTiles(grid);
    GMGSolver gmg(1., 1.);   // as FluidEuler::project
    gmg.wall_blocks = solver.wall_blocks().data();
    gmg.components = solver.component_index();
    const bool pure_neumann = solver.euler().mParams.mIsPureNeumann;
    const SolveResult result = upstream ? gmg.solvePcg(grid, false, 1000, 1e-6, 1, 10, 1, pure_neumann)
                                        : gmg.solve(grid, false, 1000, 1e-6, 1, 10, 1, pure_neumann);
    CheckCuda("solve");
    iters = result.iters;
    converged = result.converged;
    return ReadChannel(tiles, Tile::x_channel);
}

namespace {

// The S7 capture checks (CaptureCgIterationMatches, CaptureCgIterationsInWhileMatches). The channels the iteration reads or writes,
// put back between the direct run and the replay; the projection's V-cycle parameters (FluidEuler::project, SolvePoisson)
constexpr int kCgChannels[] = {Tile::x_channel, Tile::r_channel, Tile::p_channel, Tile::Ap_channel, Tile::z_channel};
constexpr int kCgLevelIters = 1, kCgCoarsestIters = 10;

// what the iterations write: x, r and z on every tile, fp and alpha
struct CgIterationOut {
    std::vector<float> x, r, z;
    double fp = 0, alpha = 0;
};

CgIterationOut ReadCgIteration(const thrust::device_vector<Tile*>& tiles, const GMGSolver& gmg) {
    CgIterationOut out;
    out.x = ReadChannel(tiles, Tile::x_channel);
    out.r = ReadChannel(tiles, Tile::r_channel);
    out.z = ReadChannel(tiles, Tile::z_channel);
    if (cudaMemcpy(&out.fp, gmg.fp_d, sizeof(double), cudaMemcpyDeviceToHost) != cudaSuccess ||
        cudaMemcpy(&out.alpha, gmg.alpha_d, sizeof(double), cudaMemcpyDeviceToHost) != cudaSuccess)
        throw std::runtime_error("air test hooks: the CG check: reading fp and alpha");
    return out;
}

// the values of a and b that differ bit for bit
size_t BitsDiffer(const std::vector<float>& a, const std::vector<float>& b) {
    size_t n = 0;
    for (size_t i = 0; i < a.size(); ++i) n += std::memcmp(&a[i], &b[i], sizeof(float)) != 0;
    return n;
}

// direct and replay equal byte for byte; what differs on stderr, under the check's name
bool CgIterationsEqual(const CgIterationOut& direct, const CgIterationOut& replay, const char* check) {
    const size_t dx = BitsDiffer(direct.x, replay.x), dr = BitsDiffer(direct.r, replay.r), dz = BitsDiffer(direct.z, replay.z);
    const bool fp_same = std::memcmp(&direct.fp, &replay.fp, sizeof(double)) == 0;
    const bool alpha_same = std::memcmp(&direct.alpha, &replay.alpha, sizeof(double)) == 0;
    if (dx || dr || dz || !fp_same || !alpha_same)
        std::fprintf(stderr, "%s: the replay differs: x %zu, r %zu, z %zu of %zu values; fp %.17g against %.17g, alpha %.17g against %.17g\n",
                     check, dx, dr, dz, direct.x.size(), replay.fp, direct.fp, replay.alpha, direct.alpha);
    return dx == 0 && dr == 0 && dz == 0 && fp_same && alpha_same;
}

double MsSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// x, r, p, Ap, z := 0 on every tile; r := the fixed field on the INTERIOR leaf cells; the solve's prologue once (GMGSolver.cu:548-557):
// z := V(r), p := z, gamma := (z, r). Returns the channels of kCgChannels as they then are, to be put back by CgCheckRestore
std::vector<std::vector<float>> CgCheckSetup(AirSolver& solver, HADeviceGrid<Tile>& grid, const thrust::device_vector<Tile*>& all,
                                             const thrust::device_vector<Tile*>& leaves, GMGSolver& gmg) {
    if (leaves.empty()) throw std::logic_error("air test hooks: the CG check: the newest grid has no leaf tile");
    for (int c : kCgChannels) WriteChannel(all, c, nullptr);
    PseudoRandomInteriorKernel<<<int(leaves.size()), 128>>>(thrust::raw_pointer_cast(leaves.data()), Tile::r_channel);
    CheckCuda("the residual's field");
    CalculateNeighborTiles(grid);   // the halo loads read PoissonTile::mNeighbors, which only the projection sets
    gmg.wall_blocks = solver.wall_blocks().data();
    gmg.VCycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, kCgLevelIters, kCgCoarsestIters);
    Copy(grid, Tile::z_channel, Tile::p_channel, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | DIRICHLET | NEUMANN);
    DotAsync(gmg.gamma_d, grid, Tile::z_channel, Tile::r_channel, LEAF);
    CheckCuda("the prologue");
    std::vector<std::vector<float>> saved;
    for (int c : kCgChannels) saved.push_back(ReadChannel(all, c));
    return saved;
}

// the channels put back, fp and alpha zeroed (a replay that writes nothing cannot pass)
void CgCheckRestore(const thrust::device_vector<Tile*>& all, const GMGSolver& gmg, const std::vector<std::vector<float>>& saved) {
    for (size_t k = 0; k < saved.size(); ++k) WriteChannel(all, kCgChannels[k], &saved[k]);
    if (cudaMemset(gmg.fp_d, 0, sizeof(double)) != cudaSuccess || cudaMemset(gmg.alpha_d, 0, sizeof(double)) != cudaSuccess)
        throw std::runtime_error("air test hooks: the CG check: zeroing fp and alpha");
    CheckCuda("the restore");
}

void CheckDirectAlpha(const CgIterationOut& direct, const char* check) {
    if (!(std::isfinite(direct.alpha) && direct.alpha != 0))
        throw std::logic_error(std::string(check) + ": the direct iterations' alpha is " + std::to_string(direct.alpha) +
                               ": the comparison would prove nothing");
}

// the WHILE node's counter (CaptureCgIterationsInWhileMatches): 0 and the condition set by the prologue, one more per pass and the
// condition kept while it is below passes
__global__ void WhilePassesStart(int* count, cudaGraphConditionalHandle h) {
    *count = 0;
    cudaGraphSetConditional(h, 1u);
}

__global__ void WhilePassesStep(int* count, int passes, cudaGraphConditionalHandle h) {
    *count += 1;
    cudaGraphSetConditional(h, *count < passes ? 1u : 0u);
}

// GMGSolver::solvePcg's iteration up to its V-cycle (GMGSolver.cu:565-598, :614), its calls as there (the S7 capture checks)
void TestHookCgIteration(HADeviceGrid<Tile>& grid, GMGSolver& gmg) {
    FullNegativeLaplacian(grid, Tile::p_channel, Tile::Ap_channel, false, gmg.wall_blocks);
    DotAsync(gmg.fp_d, grid, Tile::p_channel, Tile::Ap_channel, LEAF);
    TernaryOnArray(gmg.alpha_d, gmg.gamma_d, gmg.fp_d, [] __device__(double& alpha, double gamma, double fp) { alpha = gamma / fp; });
    auto alpha_ptr = gmg.alpha_d;
    grid.launchVoxelFuncOnAllTiles(
        [alpha_ptr] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) {
            auto& tile = info.tile();
            int vi = acc.localCoordToOffset(l_ijk);
            if (tile.type(vi) & INTERIOR) {
                auto alpha = float(*alpha_ptr);
                tile(Tile::x_channel, vi) += alpha * tile(Tile::p_channel, vi);
            }
        },
        LEAF, 4);
    grid.launchVoxelFuncOnAllTiles(
        [alpha_ptr] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) {
            auto& tile = info.tile();
            int vi = acc.localCoordToOffset(l_ijk);
            if (tile.type(vi) & INTERIOR) {
                auto alpha = float(*alpha_ptr);
                tile(Tile::r_channel, vi) -= alpha * tile(Tile::Ap_channel, vi);
            }
        },
        LEAF, 4);
    gmg.VCycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, kCgLevelIters, kCgCoarsestIters);
}

}  // namespace

bool CaptureCgIterationMatches(AirSolver& solver) {
    const char* const check = "CaptureCgIterationMatches";
    auto& grid = NewestGrid(solver);
    const auto all = TilePointers(TilesOfType(grid, LEAF | NONLEAF | GHOST));
    const auto leaves = TilePointers(TilesOfType(grid, LEAF));
    GMGSolver gmg(1., 1.);   // as FluidEuler::project
    const auto saved = CgCheckSetup(solver, grid, all, leaves, gmg);

    // directly
    TestHookCgIteration(grid, gmg);
    CheckCuda("the direct iteration");
    const CgIterationOut direct = ReadCgIteration(all, gmg);
    CheckDirectAlpha(direct, check);

    // put back, then captured on CaptureStream() and replayed
    CgCheckRestore(all, gmg, saved);
    const cudaStream_t s = CaptureStream();
    cudaGraph_t graph = nullptr;
    cudaGraphExec_t exec = nullptr;
    size_t nodes = 0, kernel_nodes = 0;
    double capture_ms = 0, instantiate_ms = 0;
    const char* stage = "cudaStreamBeginCapture";
    auto t0 = std::chrono::steady_clock::now();
    cudaError_t err = cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal);
    if (err == cudaSuccess) {
        try {
            TestHookCgIteration(grid, gmg);
        } catch (...) {   // end the capture before the exception leaves
            (void)cudaStreamEndCapture(s, &graph);
            if (graph) (void)cudaGraphDestroy(graph);
            (void)cudaGetLastError();
            throw;
        }
        stage = "cudaStreamEndCapture";
        err = cudaStreamEndCapture(s, &graph);
        capture_ms = MsSince(t0);
    }
    if (err == cudaSuccess) {
        stage = "cudaGraphGetNodes";
        err = cudaGraphGetNodes(graph, nullptr, &nodes);
        std::vector<cudaGraphNode_t> list(nodes);
        if (err == cudaSuccess && nodes > 0) err = cudaGraphGetNodes(graph, list.data(), &nodes);
        for (size_t k = 0; k < nodes && err == cudaSuccess; ++k) {
            cudaGraphNodeType type{};
            err = cudaGraphNodeGetType(list[k], &type);
            kernel_nodes += type == cudaGraphNodeTypeKernel;
        }
    }
    if (err == cudaSuccess) {
        stage = "cudaGraphInstantiate";
        t0 = std::chrono::steady_clock::now();
        err = cudaGraphInstantiate(&exec, graph, 0);
        instantiate_ms = MsSince(t0);
    }
    if (err == cudaSuccess) {
        stage = "cudaGraphLaunch";
        err = cudaGraphLaunch(exec, s);
    }
    if (err == cudaSuccess) {
        stage = "cudaStreamSynchronize";
        err = cudaStreamSynchronize(s);
    }
    if (exec) (void)cudaGraphExecDestroy(exec);
    if (graph) (void)cudaGraphDestroy(graph);
    if (err != cudaSuccess) {
        (void)cudaGetLastError();
        std::fprintf(stderr, "%s: %s: %s (%s)\n", check, stage, cudaGetErrorName(err), cudaGetErrorString(err));
        return false;
    }
    std::printf("%s: %zu leaf tiles of %zu; the captured iteration: %zu nodes (%zu kernel nodes), captured in %.3f ms, instantiated in "
                "%.3f ms\n",
                check, leaves.size(), all.size(), nodes, kernel_nodes, capture_ms, instantiate_ms);
    return CgIterationsEqual(direct, ReadCgIteration(all, gmg), check);
}

bool CaptureCgIterationsInWhileMatches(AirSolver& solver, int passes) {
    const char* const check = "CaptureCgIterationsInWhileMatches";
    if (passes < 1) throw std::invalid_argument(std::string(check) + ": passes " + std::to_string(passes));
    auto& grid = NewestGrid(solver);
    const auto all = TilePointers(TilesOfType(grid, LEAF | NONLEAF | GHOST));
    const auto leaves = TilePointers(TilesOfType(grid, LEAF));
    GMGSolver gmg(1., 1.);   // as FluidEuler::project
    const auto saved = CgCheckSetup(solver, grid, all, leaves, gmg);

    // directly, passes times
    for (int k = 0; k < passes; ++k) TestHookCgIteration(grid, gmg);
    CheckCuda("the direct iterations");
    const CgIterationOut direct = ReadCgIteration(all, gmg);
    CheckDirectAlpha(direct, check);

    // put back, then the iteration as the body of a WHILE node (air::WhileGraph) whose counter stops it after passes passes
    CgCheckRestore(all, gmg, saved);
    thrust::device_vector<int> count(1, -1);
    int* count_ptr = thrust::raw_pointer_cast(count.data());
    WhileGraph g;
    try {
        g.build([&](cudaStream_t s, cudaGraphConditionalHandle h) { WhilePassesStart<<<1, 1, 0, s>>>(count_ptr, h); },
                [&](cudaStream_t s, cudaGraphConditionalHandle h) {
                    TestHookCgIteration(grid, gmg);   // Cirrus's launches: the per-thread default stream, CaptureStream()
                    WhilePassesStep<<<1, 1, 0, s>>>(count_ptr, passes, h);
                },
                [](cudaStream_t, cudaGraphConditionalHandle) {}, 1);
        g.launch(1);
        const cudaError_t err = cudaStreamSynchronize(CaptureStream());
        if (err != cudaSuccess) throw std::runtime_error(std::string("cudaStreamSynchronize: ") + cudaGetErrorName(err));
    } catch (const std::runtime_error& e) {
        (void)cudaGetLastError();
        std::fprintf(stderr, "%s: %s\n", check, e.what());
        return false;
    }
    const int ran = count[0];
    std::printf("%s: %d passes of the iteration in a WHILE node (built in %.3f ms)\n", check, ran, g.last_build_ms());
    return ran == passes && CgIterationsEqual(direct, ReadCgIteration(all, gmg), check);
}

std::vector<float> ApplyVelocityBC(AirSolver& solver, const std::vector<float>& u, double t) {
    auto& grid = NewestGrid(solver);
    if (u.size() % 3 != 0) throw std::invalid_argument("ApplyVelocityBC: 3 values per cell");
    const auto tiles = LeafPointers(grid, u.size() / 3, "ApplyVelocityBC");
    for (int axis = 0; axis < 3; ++axis) {
        std::vector<float> ua(u.size() / 3);
        for (size_t c = 0; c < ua.size(); ++c) ua[c] = u[3 * c + axis];
        WriteChannel(tiles, Tile::u_channel + axis, &ua);
    }
    solver.euler().applyVelocityBC(grid, t);
    CheckCuda("apply the boundary conditions");
    std::vector<float> out(u.size());
    for (int axis = 0; axis < 3; ++axis) {
        const std::vector<float> ua = ReadChannel(tiles, Tile::u_channel + axis);
        for (size_t c = 0; c < ua.size(); ++c) out[3 * c + axis] = ua[c];
    }
    return out;
}

std::vector<float> ParticlePositions(AirSolver& solver) {
    const thrust::host_vector<Particle> particles = solver.euler().particles;
    std::vector<float> positions(particles.size() * 3);
    for (size_t i = 0; i < particles.size(); ++i)
        for (int a = 0; a < 3; ++a) positions[3 * i + a] = particles[i].pos[a];
    return positions;
}

std::vector<double> ParticleStartTimes(AirSolver& solver) {
    const thrust::host_vector<Particle> particles = solver.euler().particles;
    std::vector<double> times(particles.size());
    for (size_t i = 0; i < particles.size(); ++i) times[i] = particles[i].start_time;
    return times;
}

void SetParticles(AirSolver& solver, const std::vector<float>& positions, double start_time) {
    if (positions.size() % 3 != 0) throw std::invalid_argument("SetParticles: 3 coordinates per particle");
    thrust::host_vector<Particle> particles(positions.size() / 3);
    for (size_t i = 0; i < particles.size(); ++i) {
        Particle& p = particles[i];
        p.tile_idx = p.local_offset = p.idx_in_voxel = 0;
        p.global_idx = i;
        p.start_time = start_time;
        p.impulse = Vec(0, 0, 0);
        p.pos = Vec(positions[3 * i], positions[3 * i + 1], positions[3 * i + 2]);
        p.gradm = Eigen::Matrix3<T>::Zero();
        p.matT = Eigen::Matrix3<T>::Identity();
    }
    solver.euler().particles = particles;
}

void ParticleState(AirSolver& solver, std::vector<float>& fields, std::vector<double>& start_times) {
    const thrust::host_vector<Particle> particles = solver.euler().particles;
    fields.resize(particles.size() * 15);
    start_times.resize(particles.size());
    for (size_t i = 0; i < particles.size(); ++i) {
        const Particle& p = particles[i];
        float* f = &fields[15 * i];
        for (int a = 0; a < 3; ++a) f[a] = p.pos[a], f[3 + a] = p.impulse[a];
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) f[6 + 3 * c + r] = p.matT(r, c);
        start_times[i] = p.start_time;
    }
}

ParticleStorage ParticleStorageOf(AirSolver& solver) {
    const thrust::device_vector<Particle>& particles = solver.euler().particles;
    ParticleStorage s;
    s.size = (long long)particles.size();
    s.capacity = (long long)particles.capacity();
    s.data = thrust::raw_pointer_cast(particles.data());
    return s;
}

std::vector<const void*> RingGrids(AirSolver& solver, int* nfm_query_index) {
    const FluidEuler& fluid = solver.euler();
    std::vector<const void*> grids;
    for (const auto& g : fluid.grid_ptrs) grids.push_back(g.get());
    if (nfm_query_index) *nfm_query_index = fluid.nfmQueryGridIndex();
    return grids;
}

void SetAdvectionAtWalls(AirSolver& solver, bool on) {
    SheetWalls* sheet = solver.sheet_walls();
    if (!sheet) throw std::logic_error("SetAdvectionAtWalls: the solver has no sheet");
    sheet->advect_at_walls = on;
}

void RecordReplacedFaces(AirSolver& solver, int capacity) {
    SheetWalls* sheet = solver.sheet_walls();
    if (!sheet) throw std::logic_error("RecordReplacedFaces: the solver has no sheet");
    if (capacity < 0) throw std::invalid_argument("RecordReplacedFaces: a capacity below 0");
    sheet->record_capacity = capacity;
}

std::vector<ReplacedFace> ReplacedFaces(AirSolver& solver) {
    SheetWalls* sheet = solver.sheet_walls();
    if (!sheet) throw std::logic_error("ReplacedFaces: the solver has no sheet");
    std::vector<ReplacedFace> faces;
    if (sheet->record_capacity == 0 || sheet->advect_counters.size() != size_t(kAdvectionCounters)) return faces;
    const unsigned long long n = sheet->advect_counters[kFacesReplacedSL];
    const size_t kept = size_t(std::min<unsigned long long>(n, (unsigned long long)sheet->replaced.size()));
    const thrust::host_vector<float4> records(sheet->replaced.begin(), sheet->replaced.begin() + kept);
    faces.resize(kept);
    for (size_t i = 0; i < kept; ++i) {
        faces[i].x[0] = records[i].x, faces[i].x[1] = records[i].y, faces[i].x[2] = records[i].z;
        faces[i].axis = int(records[i].w);
    }
    return faces;
}

WallBuildCounts LastWallBuild(AirSolver& solver) {
    WallBuildCounts counts;
    if (const SheetWalls* sheet = solver.sheet_walls()) {
        counts.n_walls = sheet->result.n_walls;
        counts.n_solid_faces = sheet->result.n_solid_faces;
        counts.n_band_tiles = sheet->result.n_band_tiles;
        counts.dilation_cells = sheet->lists.dilation_cells;
    }
    return counts;
}

std::vector<int> LockedLeafTiles(AirSolver& solver) {
    auto& grid = NewestGrid(solver);
    const auto leaves = TilesOfType(grid, LEAF);
    std::vector<int> locked(grid.mNumLayers, 0);
    for (const auto& info : leaves)
        if (info.getTile(DEVICE).mIsLockedRefine) ++locked[info.mLevel];
    return locked;
}

std::vector<int> TileCountsPerLevel(AirSolver& solver) {
    auto& grid = NewestGrid(solver);
    std::vector<int> counts(grid.mNumLayers);
    for (int level = 0; level < int(grid.mNumLayers); ++level) counts[level] = int(grid.hNumTiles[level]);
    return counts;
}

void SetTileHashCapacity(AirSolver& solver, int level, long long entries) {
    if (level < 0) throw std::invalid_argument("SetTileHashCapacity: level " + std::to_string(level));
    TileLoadCheck& check = solver.tile_load_check();
    if (int(check.capacity.size()) <= level) check.capacity.resize(level + 1, 0);
    check.capacity[level] = entries;
}

namespace {

ComponentIndex& Components(AirSolver& solver, const char* what) {
    ComponentIndex* index = solver.component_index();
    if (!index) throw std::logic_error(std::string(what) + ": the newest grid has no components (AirSolver::label_components)");
    return *index;
}

}  // namespace

std::vector<uint32_t> ComponentLabels(AirSolver& solver) {
    const ComponentIndex& index = Components(solver, "ComponentLabels");
    const thrust::host_vector<uint32_t> label = index.label;
    return std::vector<uint32_t>(label.begin(), label.end());
}

std::vector<std::tuple<int, int, double>> ComponentSharedAreas(AirSolver& solver) {
    Components(solver, "ComponentSharedAreas");
    return solver.component_table()->shared_area;
}

std::vector<std::pair<int, int>> WallComponents(AirSolver& solver) {
    Components(solver, "WallComponents");
    return solver.component_table()->wall_components;
}

int ComponentPasses(AirSolver& solver) { return LabellingPasses(Components(solver, "ComponentPasses")); }   // S7 A10: the device's count

void SetLabellingCap(AirSolver& solver, int passes) { solver.set_labelling_cap(passes); }

std::vector<float> RecentreComponents(AirSolver& solver, int channel, const std::vector<float>& values, const std::vector<uint8_t>& recentre,
                                      std::vector<double>* sums, const std::vector<int>* rep) {
    ComponentIndex& index = Components(solver, "RecentreComponents");
    if (int(recentre.size()) != index.n)
        throw std::invalid_argument("RecentreComponents: " + std::to_string(recentre.size()) + " flags for " + std::to_string(index.n) + " components");
    if (rep && int(rep->size()) != index.n)
        throw std::invalid_argument("RecentreComponents: " + std::to_string(rep->size()) + " groups for " + std::to_string(index.n) + " components");
    if (channel < 0 || channel >= Tile::num_channels) throw std::invalid_argument("RecentreComponents: channel " + std::to_string(channel));
    auto& grid = NewestGrid(solver);
    const auto tiles = LeafPointers(grid, values.size(), "RecentreComponents");
    WriteChannel(tiles, channel, &values);
    const thrust::host_vector<uint8_t> step_flags = index.recentre;
    const thrust::host_vector<int> step_group = index.group, step_members = index.group_members, step_offsets = index.group_offsets;
    const int step_groups = index.n_groups;
    const bool step_any_flagged = index.any_flagged;   // S7 A5
    std::vector<int> own(index.n);
    for (int k = 0; k < index.n; ++k) own[k] = k;
    SetRecentreGroups(index, rep ? *rep : own, recentre);
    RecentrePerComponent(grid, channel, index);
    CheckCuda("recentre per component");
    index.recentre = step_flags;
    index.group = step_group, index.group_members = step_members, index.group_offsets = step_offsets, index.n_groups = step_groups;
    index.any_flagged = step_any_flagged;
    index.generation = NextGridGeneration();   // S7 A4 (P4): the groups' arrays were rewritten
    if (sums) {
        const thrust::host_vector<double> h = index.sums;
        sums->assign(h.begin(), h.end());
    }
    return ReadChannel(tiles, channel);
}

namespace {

// a block per tile: the three face-velocity channels of every cell set to 0
__global__ void ZeroVelocityKernel(const HATileInfo<Tile>* tiles) {
    Tile& tile = tiles[blockIdx.x].tile();
    for (int i = threadIdx.x; i < int(Tile::SIZE); i += blockDim.x)
        for (int a = 0; a < 3; ++a) tile.mData[Tile::u_channel + a][i] = 0.f;
}

const std::vector<Wall>& StepWalls(AirSolver& solver, const char* what) {
    const SheetWalls* sheet = solver.sheet_walls();
    if (!sheet) throw std::logic_error(std::string(what) + ": the solver has no sheet");
    return sheet->host_walls;
}

// one thread: the wall bit of axis `axis` cleared on cell `cell` of the tile (ClearWallBit)
__global__ void ClearWallBitKernel(Tile* tile, int cell, int axis) { tile->mCellType[cell] = uint8_t(tile->mCellType[cell] & ~uint8_t(0x10 << axis)); }

// one thread: id into the record's error word `kind` (InjectStepError)
__global__ void InjectStepErrorKernel(StepRecord* record, int kind, int id) { record->error[kind] = id; }

}  // namespace

void ClearWallBit(AirSolver& solver, int wall) {
    const std::vector<Wall>& walls = StepWalls(solver, "ClearWallBit");
    if (wall < 0 || wall >= int(walls.size()))
        throw std::invalid_argument("ClearWallBit: wall " + std::to_string(wall) + " of " + std::to_string(walls.size()));
    auto& grid = NewestGrid(solver);
    const int level = solver.robin_state()->wall_level;
    const Wall& f = walls[size_t(wall)];
    if (level < 0 || level >= int(grid.mNumLayers) || f.tile < 0 || f.tile >= int(grid.hTileArrays[level].size()))
        throw std::logic_error("ClearWallBit: the wall's tile is not on the grid");
    ClearWallBitKernel<<<1, 1>>>(grid.hTileArrays[level][f.tile].mTilePtr, f.cell, f.axis);
    CheckCuda("clear a wall bit");
}

void InjectStepError(AirSolver& solver, int kind, int id) {
    if (kind < 0 || kind >= kNumStepErrors) throw std::invalid_argument("InjectStepError: kind " + std::to_string(kind));
    StepRecord* record = static_cast<StepRecord*>(const_cast<void*>(solver.step_record_device()));
    InjectStepErrorKernel<<<1, 1>>>(record, kind, id);
    CheckCuda("inject a step error");
}

double VelocityLinfNow(AirSolver& solver) { return VelocityLinfSync(NewestGrid(solver), Tile::u_channel, LEAF); }

std::vector<float> ReadLeafChannel(AirSolver& solver, int channel) {
    if (channel < 0 || channel >= Tile::num_channels) throw std::invalid_argument("ReadLeafChannel: channel " + std::to_string(channel));
    return ReadChannel(TilePointers(TilesOfType(NewestGrid(solver), LEAF)), channel);
}

std::vector<std::pair<int, int>> WallCellIndices(AirSolver& solver) {
    const std::vector<Wall>& walls = StepWalls(solver, "WallCellIndices");
    auto& grid = NewestGrid(solver);
    const int level = solver.robin_state()->wall_level;
    std::map<std::tuple<int, int, int, int>, int> serial;   // (level, tile coordinate) -> leaf serial, in the order of LeafCells
    const auto leaves = TilesOfType(grid, LEAF);
    for (size_t s = 0; s < leaves.size(); ++s)
        serial[std::make_tuple(leaves[s].mLevel, leaves[s].mTileCoord[0], leaves[s].mTileCoord[1], leaves[s].mTileCoord[2])] = int(s);
    const int stride[3] = {64, 8, 1};
    std::vector<std::pair<int, int>> cells(walls.size());
    for (size_t w = 0; w < walls.size(); ++w) {
        const Wall& f = walls[w];
        if (level < 0 || f.tile < 0 || f.tile >= int(grid.hTileArrays[level].size()))
            throw std::logic_error("WallCellIndices: a wall's tile is not on the grid");
        Coord coord = grid.hTileArrays[level][f.tile].mTileCoord;
        const auto plus = serial.find(std::make_tuple(level, coord[0], coord[1], coord[2]));
        if (plus == serial.end()) throw std::logic_error("WallCellIndices: a wall's tile is not a leaf");
        const Coord l = Tile::CoordAcc::localOffsetToCoord(f.cell);
        int minus_serial = plus->second, minus_cell = f.cell - stride[f.axis];
        if (l[f.axis] == 0) {
            coord[f.axis] -= 1;
            const auto minus = serial.find(std::make_tuple(level, coord[0], coord[1], coord[2]));
            if (minus == serial.end()) throw std::logic_error("WallCellIndices: a wall's lower cell is not a leaf cell of its level");
            minus_serial = minus->second, minus_cell = f.cell + 7 * stride[f.axis];
        }
        cells[w] = std::make_pair(minus_serial * int(Tile::SIZE) + minus_cell, plus->second * int(Tile::SIZE) + f.cell);
    }
    return cells;
}

std::vector<WallSlotRead> NewestWallSlots(AirSolver& solver, const std::vector<Wall>& walls) {
    auto& grid = NewestGrid(solver);
    const int level = solver.euler().mParams.mFineLevel, n = int(walls.size());
    std::vector<WallSlotRead> out(walls.size());
    if (n == 0) return out;
    thrust::host_vector<Tile*> tiles(n);
    thrust::host_vector<int2> faces(n);
    for (int w = 0; w < n; ++w) {
        if (level < 0 || level >= int(grid.mNumLayers) || walls[w].tile < 0 || walls[w].tile >= int(grid.hTileArrays[level].size()))
            throw std::logic_error("NewestWallSlots: a wall's tile is not on the grid");
        tiles[w] = grid.hTileArrays[level][walls[w].tile].mTilePtr;
        faces[w] = make_int2(walls[w].cell, walls[w].axis);
    }
    const thrust::device_vector<Tile*> d_tiles = tiles;
    const thrust::device_vector<int2> d_faces = faces;
    thrust::device_vector<int> triangle(n);
    thrust::device_vector<float> b(3 * size_t(n));
    ReadSlotsKernel<<<(n + 255) / 256, 256>>>(thrust::raw_pointer_cast(d_tiles.data()), thrust::raw_pointer_cast(d_faces.data()), n,
                                              solver.wall_blocks().data(), thrust::raw_pointer_cast(triangle.data()), thrust::raw_pointer_cast(b.data()));
    CheckCuda("the walls' slots");
    const thrust::host_vector<int> h_triangle = triangle;
    const thrust::host_vector<float> h_b = b;
    for (int w = 0; w < n; ++w) {
        out[w].triangle = h_triangle[w];
        for (int k = 0; k < 3; ++k) out[w].b[k] = h_b[3 * size_t(w) + k];
    }
    return out;
}

const void* SideTableIdentity(AirSolver& solver) { return &solver.wall_blocks(); }

std::vector<float> DatumDivergence(AirSolver& solver, const std::vector<double>& nu) {
    const std::vector<Wall>& walls = StepWalls(solver, "DatumDivergence");
    if (nu.size() != walls.size()) throw std::invalid_argument("DatumDivergence: one nu per wall");
    auto& grid = NewestGrid(solver);
    if (!grid.dAllTiles.empty()) ZeroVelocityKernel<<<int(grid.dAllTiles.size()), 128>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()));
    CheckCuda("zero the face velocities");
    const std::vector<double> beta(walls.size(), std::numeric_limits<double>::infinity());   // gamma 0, which b does not read
    WriteDatum(grid, *solver.robin_state(), solver.wall_blocks().data(), walls, DatumMode::kRobin, nu.data(), beta.data(), nullptr,
               solver.euler().mParams.mRho, Tile::u_channel);
    solver.euler().projectDivergence(grid, Tile::u_channel);
    CheckCuda("the divergence");
    return ReadChannel(TilePointers(TilesOfType(grid, LEAF)), Tile::b_channel);
}

std::vector<double> WallJ(AirSolver& solver, const std::vector<float>& x) {
    const std::vector<Wall>& walls = StepWalls(solver, "WallJ");
    auto& grid = NewestGrid(solver);
    WriteChannel(LeafPointers(grid, x.size(), "WallJ"), Tile::x_channel, &x);
    return ReadJ(grid, *solver.robin_state(), walls, solver.euler().mParams.mRho, Tile::x_channel);
}

std::vector<double> PrescribedNormalSpeeds(AirSolver& solver) { return solver.robin_state()->prescribed_nv; }

std::vector<double> LastCommitJ(AirSolver& solver) { return solver.last_commit_J(); }

GaugeReadouts LastGauge(AirSolver& solver) {
    (void)solver.last_commit_J();   // S7 phase 2 Task 10: a device commit's J_x downloaded into the host vector first
    const RobinState& robin = *solver.robin_state();
    GaugeReadouts out;
    out.J_prev_mat = robin.J_prev_mat;
    out.K = robin.K;
    out.J_x = robin.last_J_x;
    out.wall_ms = robin.gauge_wall_ms;
    out.cell_ms = robin.gauge_cell_ms;
    return out;
}

void ForceHostCommit(AirSolver& solver, bool on) { solver.set_force_host_commit(on); }   // S7 phase 2 Task 10

// S7 phase 2 Task 3 (test_air_robin_warm)
void SetSolveStart(AirSolver& solver, const std::vector<float>& x0) {
    auto& grid = NewestGrid(solver);
    WriteChannel(LeafPointers(grid, x0.size(), "SetSolveStart"), Tile::x_channel, &x0);
    solver.robin_state()->x_is_robin = true;
}

namespace {
std::vector<uint8_t> ReadTypes(const thrust::device_vector<Tile*>& tiles) {
    std::vector<uint8_t> types(tiles.size() * Tile::SIZE);
    if (tiles.empty()) return types;
    thrust::device_vector<uint8_t> d_types(types.size());
    ReadTypesKernel<<<int(tiles.size()), 128>>>(thrust::raw_pointer_cast(tiles.data()), thrust::raw_pointer_cast(d_types.data()));
    CheckCuda("read the cell types");
    thrust::copy(d_types.begin(), d_types.end(), types.begin());
    return types;
}

bool SameFloatBits(float a, float b) { return std::memcmp(&a, &b, sizeof a) == 0; }
}  // namespace

SampledStart SampledStartCheck(AirSolver& solver) {
    (void)StepWalls(solver, "SampledStartCheck");   // a solver with a sheet
    FluidEuler& fluid = solver.euler();
    RobinState& robin = *solver.robin_state();
    HADeviceGrid<Tile>& grid = *fluid.grid_ptrs.back();
    HADeviceGrid<Tile>* const last = fluid.grid_ptrs.size() >= 2 ? fluid.grid_ptrs[fluid.grid_ptrs.size() - 2].get() : nullptr;
    const double s = WarmSampleScale(robin, fluid.mParams.mFlowMapStride);
    WarmSampleStartAsync(grid, last, s, Tile::z_channel, Tile::x_channel);   // AirSolver::sample_warm_start's statement
    CheckCuda("SampledStartCheck: the sampling");
    const auto leaves = TilesOfType(grid, LEAF);
    const auto ptrs = TilePointers(leaves);
    const std::vector<float> x = ReadChannel(ptrs, Tile::x_channel);
    const std::vector<uint8_t> types = ReadTypes(ptrs);
    std::map<std::tuple<int, int, int, int>, size_t> last_leaf;   // (level, tile coordinate) -> the leaf tile's serial among last's
    std::vector<float> last_x;
    std::vector<uint8_t> last_types;
    if (last) {
        const auto last_leaves = TilesOfType(*last, LEAF);
        const auto last_ptrs = TilePointers(last_leaves);
        for (size_t t = 0; t < last_leaves.size(); ++t)
            last_leaf[std::make_tuple(int(last_leaves[t].mLevel), last_leaves[t].mTileCoord[0], last_leaves[t].mTileCoord[1], last_leaves[t].mTileCoord[2])] = t;
        last_x = ReadChannel(last_ptrs, Tile::z_channel);
        last_types = ReadTypes(last_ptrs);
    }
    SampledStart out;
    for (size_t t = 0; t < leaves.size(); ++t) {
        const int L = int(leaves[t].mLevel);
        for (int c = 0; c < int(Tile::SIZE); ++c) {
            if (!(types[t * Tile::SIZE + c] & INTERIOR)) continue;
            ++out.cells;
            const float v = x[t * Tile::SIZE + c];
            float expect = 0.f;
            bool finer = false;
            if (last && s != 0.0) {
                const Coord l = Tile::CoordAcc::localOffsetToCoord(c);
                int g[3];
                for (int a = 0; a < 3; ++a) g[a] = leaves[t].mTileCoord[a] * int(Tile::DIM) + l[a];
                finer = true;
                for (int k = L; k >= 0 && finer; --k) {   // SampleLeaf's search: the leaf of last that holds the cell, from its level down
                    int gk[3];
                    for (int a = 0; a < 3; ++a) gk[a] = g[a] >> (L - k);
                    const auto it = last_leaf.find(std::make_tuple(k, gk[0] >> 3, gk[1] >> 3, gk[2] >> 3));
                    if (it == last_leaf.end()) continue;
                    finer = false;
                    const int cell = (gk[0] & 7) * 64 + (gk[1] & 7) * 8 + (gk[2] & 7);
                    const size_t i = it->second * Tile::SIZE + size_t(cell);
                    if (k == L) {   // the same tile: its value, whatever its type (the fast path)
                        ++out.same_tile;
                        expect = float(double(last_x[i]) * s);
                    } else {        // a coarser leaf: SampleLeaf's value, 0 off its INTERIOR cells
                        expect = (last_types[i] & kCellTypeBits) == INTERIOR ? float(double(last_x[i]) * s) : 0.f;
                    }
                }
            }
            if (SameFloatBits(v, expect)) ++out.equal;
            if (v == 0.f) {
                if (finer) ++out.zero_finer;
                else ++out.zero_other;
            }
        }
    }
    return out;
}
void SetCommitTriangleCount(AirSolver& solver, int n_tri) { solver.set_test_commit_triangles(n_tri); }   // S7 phase 2 Task 5 (Task 10 review M2)

ProbeReadouts LastProbe(AirSolver& solver) {
    // S7 A13 (the plan's Task 10): the probe's readouts stay on the device (RobinState::probe_nu_d, probe_ctq_d, m_a_d), downloaded here
    const RobinState& robin = *solver.robin_state();
    ProbeReadouts out;
    const size_t n = size_t(robin.probe_walls);
    if (n == 0) return out;
    const thrust::host_vector<double> nu(robin.probe_nu_d.begin(), robin.probe_nu_d.begin() + 3 * n);
    const thrust::host_vector<double> ctq(robin.probe_ctq_d.begin(), robin.probe_ctq_d.begin() + 3 * n);
    const thrust::host_vector<double> m_a(robin.m_a_d.begin(), robin.m_a_d.begin() + n);
    for (int d = 0; d < 3; ++d) {
        out.nu[d].assign(nu.begin() + d * n, nu.begin() + (d + 1) * n);
        out.CTq[d].assign(ctq.begin() + d * n, ctq.begin() + (d + 1) * n);
    }
    out.m_a.assign(m_a.begin(), m_a.end());
    return out;
}

std::vector<SolidReport> LastSolidBalances(AirSolver& solver, int* checks) {
    const SolidState& state = *solver.solid_state();
    const FluidParams& params = solver.euler().mParams;
    std::vector<SolidReport> out(state.last.size());
    for (size_t k = 0; k < out.size(); ++k) {
        const SolidBalance& b = state.last[k];
        out[k].flux = b.flux, out[k].abs_flux = b.abs_flux, out[k].scale = b.scale, out[k].faces = b.faces;
        if (int(k) < params.mBoxNumSolids) {
            const BoxSolid& s = params.mBoxSolids[k];
            out[k].area_out = s.area_out, out[k].area_in = s.area_in, out[k].intake_ratio = s.intake_ratio;
        }
    }
    if (checks) *checks = state.checks;
    return out;
}

std::vector<std::pair<int, int>> RecentreGroups(AirSolver& solver) {
    const ComponentIndex& index = Components(solver, "RecentreGroups");
    const thrust::host_vector<uint8_t> flags = index.recentre;
    const thrust::host_vector<int> group = index.group;
    std::vector<std::pair<int, int>> out(index.n);
    for (int k = 0; k < index.n; ++k) out[k] = std::make_pair(int(flags[k]), group[k]);
    return out;
}

// ------------------------------------------------------------------------------------------------- S7 A4, A5, P4 (the plan's Task 7)

CgOutcome SolveCg(AirSolver& solver, const std::vector<float>& b, bool graph, double rel_tol, int max_iters, bool walls, bool components) {
    auto& grid = NewestGrid(solver);
    const auto tiles = LeafPointers(grid, b.size(), "SolveCg");
    if (components && solver.component_index() == nullptr) throw std::logic_error("SolveCg: the newest grid has no components");
    WriteChannel(tiles, Tile::b_channel, &b);
    GMGSolver& gmg = solver.euler().mSolver;
    const bool use_graph = gmg.use_graph;
    const Crosscheck* const crosscheck = gmg.crosscheck;
    Crosscheck* const crosscheck_out = gmg.crosscheck_out;
    const WallBlock* const wall_blocks = gmg.wall_blocks;
    const ComponentIndex* const index = gmg.components;
    auto put_back = [&] {
        gmg.use_graph = use_graph, gmg.crosscheck = crosscheck, gmg.crosscheck_out = crosscheck_out;
        gmg.wall_blocks = wall_blocks, gmg.components = index;
    };
    gmg.use_graph = graph, gmg.crosscheck = nullptr, gmg.crosscheck_out = nullptr;
    gmg.wall_blocks = walls ? solver.wall_blocks().data() : nullptr;
    gmg.components = components ? solver.component_index() : nullptr;
    if (grid.mNeighborGeneration != grid.mGeneration) {   // as the projection does (once per generation)
        CalculateNeighborTiles(grid);
        grid.mNeighborGeneration = grid.mGeneration;
    }
    SolveResult r;
    const FluidEuler& fluid = solver.euler();
    const int cycle = gmg.cycle;
    gmg.cycle = fluid.mMgCycle;   // S7 phase 2 Task 4: the solver's multigrid settings (set_multigrid), as the projection's solves
    try {
        r = gmg.solve(grid, false, max_iters, rel_tol, fluid.mMgLevelIters, fluid.mMgCoarsestIters, 1, fluid.mParams.mIsPureNeumann);
    } catch (...) {
        put_back();
        gmg.cycle = cycle;
        throw;
    }
    put_back();
    gmg.cycle = cycle;
    CheckCuda("SolveCg");
    CgOutcome out;
    out.x = ReadChannel(tiles, Tile::x_channel);
    out.iters = r.iters, out.residual = r.residual, out.converged = r.converged;
    return out;
}

void RefineRegion(AirSolver& solver, int level, const double lo[3], const double hi[3]) {
    auto& grid = NewestGrid(solver);
    if (level < 1 || level >= int(grid.mNumLayers)) throw std::invalid_argument("RefineRegion: level " + std::to_string(level));
    const auto leaves_before = TilesOfType(grid, LEAF).size();
    const void* const all_before = thrust::raw_pointer_cast(grid.dAllTiles.data());
    const double lx = lo[0], ly = lo[1], lz = lo[2], hx = hi[0], hy = hi[1], hz = hi[2];
    const int target = level;
    // a leaf tile coarser than level is refined toward it when a tile of level inside it has its centre in the box: the centres of those
    // tiles span [min + d / 2, max - d / 2] along each axis, d the tile size at level
    auto level_target = [=] __device__(const HATileAccessor<Tile>& acc, HATileInfo<Tile>& info) -> int {
        if (info.mLevel >= target) return info.mLevel;
        const auto box = acc.tileBBox(info);
        const double d = double(acc.voxelSize(uint32_t(target))) * 8;
        const double l[3] = {lx, ly, lz}, h[3] = {hx, hy, hz};
        for (int a = 0; a < 3; ++a)
            if (double(box.max()[a]) - d / 2 < l[a] || double(box.min()[a]) + d / 2 > h[a]) return info.mLevel;
        return target;
    };
    IterativeRefine(grid, level_target, false);
    CalcCellTypesFromLeafs(grid);
    CheckCuda("refine the region");
    std::printf("RefineRegion: %zu leaf tiles -> %zu (%zu tiles in all), the all-tiles list %s\n", leaves_before, TilesOfType(grid, LEAF).size(),
                grid.hAllTiles.size(), thrust::raw_pointer_cast(grid.dAllTiles.data()) == all_before ? "in place (reserved at the hash capacity)" : "moved");
}

bool ReplayStaleCgGraph(AirSolver& solver) { return solver.euler().mSolver.replay_stale_for_test(NewestGrid(solver)); }

void ReleaseArenaSlot(int slot) { Arena().release(slot); }

bool GrowArenaInsideCapture() {
    const cudaStream_t s = CaptureStream();
    if (cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal) != cudaSuccess) {
        (void)cudaGetLastError();
        throw std::runtime_error("GrowArenaInsideCapture: cudaStreamBeginCapture");
    }
    bool threw = false;
    try {
        (void)Arena().raw(size_t(1) << 30, 7);
    } catch (const std::logic_error&) {
        threw = true;
    } catch (...) {
        cudaGraph_t g = nullptr;
        (void)cudaStreamEndCapture(s, &g);
        if (g) (void)cudaGraphDestroy(g);
        (void)cudaGetLastError();
        throw;
    }
    cudaGraph_t g = nullptr;
    (void)cudaStreamEndCapture(s, &g);
    if (g) (void)cudaGraphDestroy(g);
    (void)cudaGetLastError();
    return threw;
}

void ForceRecentring(AirSolver& solver, bool on) {
    ComponentIndex* index = solver.component_index();
    if (index == nullptr) throw std::logic_error("ForceRecentring: the newest grid has no components");
    index->force_any_flagged = on;
    // the flags themselves unchanged. Off, the next SetRecentreGroups decides again: S7 Task 11 (Task 10's review M-2) clears the Robin
    // state's identity_flags, which since Task 10 skips SetRecentreFlags without gammas while the labelling's groups stand, so that the
    // next Robin solve or commit runs it and any_flagged is the flags' again (without this it stayed true until a solve with gammas)
    if (on) index->any_flagged = true;
    else solver.robin_state()->identity_flags = false;
}

long long SolveRecentrings(AirSolver& solver) { return solver.euler().mSolver.mRecentrings; }

bool RecentreFlagsMatchSkipped(AirSolver& solver, bool* identity) {
    ComponentIndex& index = Components(solver, "RecentreFlagsMatchSkipped");
    const ComponentTable* table = solver.component_table();
    if (table == nullptr) throw std::logic_error("RecentreFlagsMatchSkipped: the newest grid has no component table");
    if (identity) *identity = solver.robin_state()->identity_flags;
    struct State {
        thrust::host_vector<int> group, members, offsets;
        thrust::host_vector<uint8_t> recentre;
        int n_groups = 0;
        bool any_flagged = false;
        uint64_t generation = 0;
    };
    auto read = [&index]() {
        CheckCuda("RecentreFlagsMatchSkipped");
        State s;
        s.group = index.group, s.members = index.group_members, s.offsets = index.group_offsets, s.recentre = index.recentre;
        s.n_groups = index.n_groups, s.any_flagged = index.any_flagged, s.generation = index.generation;
        return s;
    };
    const State before = read();
    SetRecentreFlags(index, *table, nullptr);
    const State after = read();
    return before.group == after.group && before.members == after.members && before.offsets == after.offsets && before.recentre == after.recentre &&
           before.n_groups == after.n_groups && before.any_flagged == after.any_flagged && before.generation == after.generation;
}

CgGraphCounts CgGraphStats(AirSolver& solver) {
    const GMGSolver& gmg = solver.euler().mSolver;
    CgGraphCounts c;
    c.builds = gmg.graph_builds(), c.instantiations = gmg.graph_instantiations(), c.updates = gmg.graph_updates(), c.launches = gmg.graph_launches();
    return c;
}

// ---- S7 A15 (the plan's Task 11): the step limit's trace and the tallied marches ----
namespace {

constexpr int kStepLimitTraceCapacity = 1 << 22;   // slots per kind

template <class F>
__device__ bool SameBits(F a, F b) {   // the same bits (Cirrus's T and Vec are float; a double build compares 64 bits)
    static_assert(sizeof(F) == 4 || sizeof(F) == 8, "SameBits: a float or a double");
    if constexpr (sizeof(F) == 4) return __float_as_uint(float(a)) == __float_as_uint(float(b));
    else return __double_as_longlong(double(a)) == __double_as_longlong(double(b));
}

// a thread per point: the face centre of point q (leaf tile q * n_leaf / n_points, cell (97 q) mod 512, axis q mod 3) marched along the chain
// without and with a tally; the words of psi and matT that differ added to mismatches
__global__ void CompareTalliedMarchesKernel(const HATileAccessor<Tile>* accs, int fine_level, int coarse_level, const double* steps, int start, int end,
                                            HATileAccessor<Tile> newest, const HATileInfo<Tile>* leaf_tiles, int n_leaf, int n_points, int* mismatches) {
    const int q = blockIdx.x * blockDim.x + threadIdx.x;
    if (q >= n_points) return;
    const HATileInfo<Tile>& info = leaf_tiles[int((long long)q * n_leaf / n_points)];
    const Coord l_ijk = newest.localOffsetToCoord(int((97u * unsigned(q)) % unsigned(Tile::SIZE)));
    const int axis = q % 3;
    const Vec x = newest.faceCenter(axis, info, l_ijk);
    Vec psi_a = x, psi_b = x;
    Eigen::Matrix3<T> T_a, T_b;
    NFMBackMarchPsiAndT(accs, fine_level, coarse_level, steps, Tile::u_channel, 0, start, end, psi_a, T_a);
    NfmTally tally;
    tally.face_level = info.mLevel;
    NFMBackMarchPsiAndT(accs, fine_level, coarse_level, steps, Tile::u_channel, 0, start, end, psi_b, T_b, &tally);
    int bad = 0;
    for (int a = 0; a < 3; ++a) bad += SameBits(psi_a[a], psi_b[a]) ? 0 : 1;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) bad += SameBits(T_a(r, c), T_b(r, c)) ? 0 : 1;
    if (bad) atomicAdd(mismatches, bad);
}

// a thread per point: the point marched along the chain with a tally of face level face_level, the tallies summed
__global__ void MarchTallyKernel(const HATileAccessor<Tile>* accs, int fine_level, int coarse_level, const double* steps, int start, int end,
                                 const double* points, int n, int face_level, unsigned long long* sums) {
    const int q = blockIdx.x * blockDim.x + threadIdx.x;
    if (q >= n) return;
    Vec psi = Vec(T(points[3 * q]), T(points[3 * q + 1]), T(points[3 * q + 2]));
    Eigen::Matrix3<T> matT;
    NfmTally tally;
    tally.face_level = face_level;
    NFMBackMarchPsiAndT(accs, fine_level, coarse_level, steps, Tile::u_channel, 0, start, end, psi, matT, &tally);
    atomicAdd(&sums[0], (unsigned long long)tally.samples);
    atomicAdd(&sums[1], (unsigned long long)tally.unresolved);
    atomicAdd(&sums[2], (unsigned long long)tally.coarser);
}

// the last NFM pass's chain (FluidEuler::mNfmChain over mAccsD and mTimeStepsD), checked
void NfmChain(FluidEuler& fluid, const char* what, int& start, int& end) {
    start = fluid.mNfmChain[0], end = fluid.mNfmChain[1];
    if (start < 0 || end <= start || size_t(end) > fluid.mAccsD.size() || size_t(end) > fluid.mTimeStepsD.size())
        throw std::logic_error(std::string(what) + ": no NFM pass has run (or its chain is not on the device)");
}

}  // namespace

void TraceStepLimit(AirSolver& solver, bool on) {
    StepLimitCounters& c = solver.euler().mStepLimit;
    if (on && c.trace == nullptr) {
        const size_t words = size_t(kStepLimitTraceHeader) + size_t(kNumStepLimitTraceKinds) * size_t(kStepLimitTraceCapacity);
        uint32_t* d = nullptr;
        if (cudaMalloc(&d, words * sizeof(uint32_t)) != cudaSuccess) throw std::runtime_error("TraceStepLimit: the trace (cudaMalloc)");
        if (cudaMemset(d, 0, sizeof(uint32_t) * kStepLimitTraceHeader) != cudaSuccess) throw std::runtime_error("TraceStepLimit: the trace's reset");
        c.trace = d;
        c.trace_capacity = kStepLimitTraceCapacity;
    } else if (!on && c.trace != nullptr) {
        CheckCuda("TraceStepLimit");
        cudaFree(c.trace);
        c.trace = nullptr;
        c.trace_capacity = 0;
    }
}

StepLimitTrace LastStepLimitTrace(AirSolver& solver) {
    const StepLimitCounters& c = solver.euler().mStepLimit;
    if (c.trace == nullptr) throw std::logic_error("LastStepLimitTrace: the trace is off (TraceStepLimit)");
    CheckCuda("LastStepLimitTrace");
    uint32_t counts[kStepLimitTraceHeader];
    if (cudaMemcpy(counts, c.trace, sizeof counts, cudaMemcpyDeviceToHost) != cudaSuccess) throw std::runtime_error("LastStepLimitTrace: the counts' copy");
    long long sums[kNumStepLimitTraceKinds] = {};
    for (int k = 0; k < kNumStepLimitTraceKinds; ++k) {
        if (counts[k] > uint32_t(c.trace_capacity))
            throw std::logic_error("LastStepLimitTrace: kind " + std::to_string(k) + " counted " + std::to_string(counts[k]) +
                                   " items, more than the trace's " + std::to_string(c.trace_capacity) + " slots");
        std::vector<uint32_t> items(counts[k]);
        if (!items.empty() && cudaMemcpy(items.data(), c.trace + kStepLimitTraceHeader + size_t(k) * size_t(c.trace_capacity), items.size() * sizeof(uint32_t),
                                         cudaMemcpyDeviceToHost) != cudaSuccess)
            throw std::runtime_error("LastStepLimitTrace: the items' copy");
        for (uint32_t v : items) sums[k] += (long long)v;
    }
    StepLimitTrace t;
    t.erased_level = sums[kTraceErasedLevel], t.erased_outside = sums[kTraceErasedOutside], t.nfm_samples = sums[kTraceNfmSamples];
    t.nfm_unresolved = sums[kTraceNfmUnresolved], t.nfm_coarser = sums[kTraceNfmCoarser];
    return t;
}

int CompareTalliedMarches(AirSolver& solver, int n_points) {
    if (n_points <= 0) throw std::invalid_argument("CompareTalliedMarches: n_points must be > 0");
    FluidEuler& fluid = solver.euler();
    int start = 0, end = 0;
    NfmChain(fluid, "CompareTalliedMarches", start, end);
    HADeviceGrid<Tile>& grid = NewestGrid(solver);
    const std::vector<HATileInfo<Tile>> leaves = TilesOfType(grid, LEAF);
    if (leaves.empty()) throw std::logic_error("CompareTalliedMarches: the newest grid has no leaf tile");
    const thrust::host_vector<HATileInfo<Tile>> leaves_h(leaves.begin(), leaves.end());
    const thrust::device_vector<HATileInfo<Tile>> leaves_d = leaves_h;
    thrust::device_vector<int> mismatches(1, 0);
    CompareTalliedMarchesKernel<<<(n_points + 127) / 128, 128>>>(thrust::raw_pointer_cast(fluid.mAccsD.data()), fluid.mParams.mFineLevel,
                                                                 fluid.mParams.mCoarseLevel, thrust::raw_pointer_cast(fluid.mTimeStepsD.data()), start, end,
                                                                 grid.deviceAccessor(), thrust::raw_pointer_cast(leaves_d.data()), int(leaves.size()),
                                                                 n_points, thrust::raw_pointer_cast(mismatches.data()));
    CheckCuda("CompareTalliedMarches");
    return mismatches[0];
}

NfmTallySums MarchTally(AirSolver& solver, const std::vector<double>& points, int face_level) {
    if (points.empty() || points.size() % 3 != 0) throw std::invalid_argument("MarchTally: 3 coordinates per point, at least one point");
    FluidEuler& fluid = solver.euler();
    int start = 0, end = 0;
    NfmChain(fluid, "MarchTally", start, end);
    const thrust::device_vector<double> points_d(points.begin(), points.end());
    thrust::device_vector<unsigned long long> sums(3, 0ull);
    const int n = int(points.size() / 3);
    MarchTallyKernel<<<(n + 127) / 128, 128>>>(thrust::raw_pointer_cast(fluid.mAccsD.data()), fluid.mParams.mFineLevel, fluid.mParams.mCoarseLevel,
                                               thrust::raw_pointer_cast(fluid.mTimeStepsD.data()), start, end, thrust::raw_pointer_cast(points_d.data()), n,
                                               face_level, thrust::raw_pointer_cast(sums.data()));
    CheckCuda("MarchTally");
    const thrust::host_vector<unsigned long long> s = sums;
    NfmTallySums out;
    out.samples = (long long)s[0], out.unresolved = (long long)s[1], out.coarser = (long long)s[2];
    return out;
}

long long HighWaterGrowths() { return Growths().growths; }
long long HighWaterGrowthCalls() { return Growths().calls; }

void SetNextTilePoolCapacity(long long tiles) { NextTilePoolCapacity() = tiles; }

int TilePoolGrowths(AirSolver& solver) {
    const auto& pool = solver.euler().mTilePool;
    if (!pool) throw std::logic_error("TilePoolGrowths: the solver's FluidEuler has no tile pool");
    return pool->growths();
}

TilePoolCounts TilePoolAccount(AirSolver& solver) {
    const FluidEuler& fluid = solver.euler();
    if (!fluid.mTilePool) throw std::logic_error("TilePoolAccount: the solver's FluidEuler has no tile pool");
    TilePoolCounts c;
    c.capacity = (long long)fluid.mTilePool->capacity();
    c.in_use = (long long)fluid.mTilePool->in_use();
    for (const auto& g : fluid.grid_ptrs) c.ring_tiles += g->numTotalTiles();
    return c;
}

int ReleaseLabellingAndWallBuildScratch(AirSolver& solver) {
    ComponentIndex* index = solver.component_index();
    SheetWalls* sheet = solver.sheet_walls();
    if (!index || !sheet) throw std::logic_error("ReleaseLabellingAndWallBuildScratch: the solver has no sheet or no components");
    auto release = [](auto& v) {
        v.clear();
        v.shrink_to_fit();
    };
    release(index->keys);
    release(index->slot_leaf);
    release(sheet->scratch.band_key);
    return 3;
}

// ------------------------------------------------------------------------------- S7 Task 9, folded from Task 8's review (M-1, M-2)

UploadCounts RingUploadCounts(AirSolver& solver) {
    UploadCounts u;
    for (const auto& g : solver.euler().grid_ptrs) u.full += g->mFullUploads, u.dirty += g->mDirtyUploads, u.all_tiles_growths += g->mAllTilesGrowths;
    return u;
}

namespace {

// the grid's device tables, downloaded in one byte string: per level its hash table and tile array [0, hNumTiles), the level counts,
// the all-tiles list
std::vector<char> DeviceTableBytes(HADeviceGrid<Tile>& grid) {
    using Info = HATileInfo<Tile>;
    std::vector<char> out;
    auto append = [&](const void* device, size_t bytes) {
        const size_t at = out.size();
        out.resize(at + bytes);
        if (bytes > 0 && cudaMemcpy(out.data() + at, device, bytes, cudaMemcpyDeviceToHost) != cudaSuccess)
            throw std::runtime_error("DirtyUploadEqualsFull: a download of the device tables");
    };
    for (uint32_t l = 0; l < grid.mNumLayers; l++) {
        append(thrust::raw_pointer_cast(grid.dHashTables[l].data()), grid.dHashTables[l].size() * sizeof(Info));
        append(thrust::raw_pointer_cast(grid.dTileArrays[l].data()), std::min<size_t>(grid.dTileArrays[l].size(), grid.hNumTiles[l]) * sizeof(Info));
    }
    append(thrust::raw_pointer_cast(grid.dNumTiles.data()), grid.dNumTiles.size() * sizeof(uint32_t));
    append(thrust::raw_pointer_cast(grid.dAllTiles.data()), grid.dAllTiles.size() * sizeof(Info));
    return out;
}

}  // namespace

int DirtyUploadEqualsFull(AirSolver& solver) {
    auto& grid = NewestGrid(solver);
    if (!grid.mLastUploadDirty) return -1;
    const std::vector<char> dirty = DeviceTableBytes(grid);
    grid.syncHostAndDeviceFull();
    grid.mGeneration = NextGridGeneration();   // P4: a graph captured on the grid is rebuilt, never replayed across the upload
    CheckCuda("DirtyUploadEqualsFull: the full upload");
    return DeviceTableBytes(grid) == dirty ? 1 : 0;
}

// ------------------------------------------------------------------------------------------------- S7 Task 7b (test_air_cg_gap)

namespace {

__global__ void GapStartKernel(int* counter, cudaGraphConditionalHandle h) {
    *counter = 0;
    cudaGraphSetConditional(h, 1u);
}

// the bench's stop: the counter + 1, go := counter < *limit, and go set on h when set_cond (the WHILE's)
__global__ void GapStopKernel(int* counter, const int* limit, int* go, cudaGraphConditionalHandle h, int set_cond) {
    const int c = ++*counter;
    const int g = c < *limit ? 1 : 0;
    *go = g;
    if (set_cond) cudaGraphSetConditional(h, unsigned(g));
}

__global__ void GapLatchKernel(const int* go, cudaGraphConditionalHandle h) { cudaGraphSetConditional(h, unsigned(*go)); }

__global__ void GapSpinKernel(long long cycles) {
    const long long t0 = clock64();
    while (clock64() - t0 < cycles) {
    }
}

// a kernel that does nothing, without a stack frame (the pre body's first node)
__global__ void GapEmptyKernel() {}

// a kernel with a stack frame (a call that is not inlined, holding an array indexed at run time): the stkspin body's first node, as the
// real body's first kernel has one (PropagateValuesToGhostTiles' findVoxel; the trace's local memory total 104 MiB, not 100)
__device__ __noinline__ float GapFrame(int i, float x) {
    float a[32];
    for (int k = 0; k < 32; ++k) a[k] = x + float(k);
    return a[i & 31];
}
__global__ void GapStackKernel(float* sink) {
    const float v = GapFrame(int(threadIdx.x) * 7 + int(blockIdx.x), float(threadIdx.x));
    if (v == -1.0f) *sink = v;
}

enum class GapBody { kFull, kNoVcycle, kNoDot, kOperator, kVcycle, kSpin, kPre, kStackSpin };

struct GapState {
    HADeviceGrid<Tile>* grid = nullptr;
    GMGSolver* gmg = nullptr;
    double* rr = nullptr;   // the body's (r, r)
    int* counter = nullptr;
    int* limit = nullptr;
    int* go = nullptr;
    float* sink = nullptr;
    long long spin_cycles = 0;
};

// iterationUpdate's statements without its dot product (fp kept from before)
void GapUpdateNoDot(HADeviceGrid<Tile>& grid, GMGSolver& gmg) {
    FullNegativeLaplacian(grid, Tile::p_channel, Tile::Ap_channel, false, gmg.wall_blocks);
    TernaryOnArray(gmg.alpha_d, gmg.gamma_d, gmg.fp_d, [] __device__(double& alpha, double gamma, double fp) { alpha = gamma / fp; });
    auto alpha_ptr = gmg.alpha_d;
    grid.launchVoxelFuncOnAllTiles(
        [alpha_ptr] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) {
            auto& tile = info.tile();
            int vi = acc.localCoordToOffset(l_ijk);
            if (tile.type(vi) & INTERIOR) tile(Tile::x_channel, vi) += float(*alpha_ptr) * tile(Tile::p_channel, vi);
        },
        LEAF, 4);
    grid.launchVoxelFuncOnAllTiles(
        [alpha_ptr] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) {
            auto& tile = info.tile();
            int vi = acc.localCoordToOffset(l_ijk);
            if (tile.type(vi) & INTERIOR) tile(Tile::r_channel, vi) -= float(*alpha_ptr) * tile(Tile::Ap_channel, vi);
        },
        LEAF, 4);
}

// iterationTail's statements, with or without its V-cycle and its dot product
void GapTail(HADeviceGrid<Tile>& grid, GMGSolver& gmg, bool vcycle, bool dot) {
    if (vcycle) gmg.VCycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, kCgLevelIters, kCgCoarsestIters);
    TernaryOnArray(gmg.gamma_d, gmg.gamma_d, gmg.gamma_old_d, [] __device__(double& gamma, double& _, double& gamma_old) { gamma_old = gamma; });
    if (dot) DotAsync(gmg.gamma_d, grid, Tile::r_channel, Tile::z_channel, LEAF);
    TernaryOnArray(gmg.beta_d, gmg.gamma_d, gmg.gamma_old_d, [] __device__(double& beta, double gamma, double gamma_old) { beta = gamma / gamma_old; });
    auto beta_ptr = gmg.beta_d;
    grid.launchVoxelFuncOnAllTiles(
        [beta_ptr] __device__(HATileAccessor<Tile> & acc, HATileInfo<Tile> & info, const Coord& l_ijk) {
            auto& tile = info.tile();
            int vi = acc.localCoordToOffset(l_ijk);
            if (tile.type(vi) & INTERIOR) tile(Tile::p_channel, vi) = tile(Tile::z_channel, vi) + float(*beta_ptr) * tile(Tile::p_channel, vi);
        },
        LEAF, 1);
}

// one iteration of the body b on the capture stream s, its stop setting h when set_cond
void RecordGapBody(GapBody b, const GapState& st, cudaStream_t s, cudaGraphConditionalHandle h, int set_cond) {
    HADeviceGrid<Tile>& grid = *st.grid;
    GMGSolver& gmg = *st.gmg;
    const auto stop = [&] { GapStopKernel<<<1, 1, 0, s>>>(st.counter, st.limit, st.go, h, set_cond); };
    switch (b) {
        case GapBody::kPre:
            GapEmptyKernel<<<1, 1, 0, s>>>();
            [[fallthrough]];
        case GapBody::kFull:
            gmg.iterationUpdate(grid);
            DotAsync(st.rr, grid, Tile::r_channel, Tile::r_channel, LEAF);
            stop();
            gmg.iterationTail(grid, kCgLevelIters, kCgCoarsestIters);
            break;
        case GapBody::kNoVcycle:
            gmg.iterationUpdate(grid);
            DotAsync(st.rr, grid, Tile::r_channel, Tile::r_channel, LEAF);
            stop();
            GapTail(grid, gmg, false, true);
            break;
        case GapBody::kNoDot:
            GapUpdateNoDot(grid, gmg);
            stop();
            GapTail(grid, gmg, true, false);
            break;
        case GapBody::kOperator:
            FullNegativeLaplacian(grid, Tile::p_channel, Tile::Ap_channel, false, gmg.wall_blocks);
            stop();
            break;
        case GapBody::kVcycle:
            gmg.VCycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, kCgLevelIters, kCgCoarsestIters);
            stop();
            break;
        case GapBody::kSpin:   // the stop at the real stop's place, the 15th node of 73
            for (int k = 0; k < 14; ++k) GapSpinKernel<<<256, 128, 0, s>>>(st.spin_cycles);
            stop();
            for (int k = 0; k < 58; ++k) GapSpinKernel<<<256, 128, 0, s>>>(st.spin_cycles);
            break;
        case GapBody::kStackSpin:   // the spin body with a first kernel that has a stack frame
            GapStackKernel<<<256, 128, 0, s>>>(st.sink);
            for (int k = 0; k < 13; ++k) GapSpinKernel<<<256, 128, 0, s>>>(st.spin_cycles);
            stop();
            for (int k = 0; k < 58; ++k) GapSpinKernel<<<256, 128, 0, s>>>(st.spin_cycles);
            break;
    }
}

GapBody GapBodyNamed(const std::string& name) {
    if (name == "full") return GapBody::kFull;
    if (name == "novc") return GapBody::kNoVcycle;
    if (name == "nodot") return GapBody::kNoDot;
    if (name == "op") return GapBody::kOperator;
    if (name == "vc") return GapBody::kVcycle;
    if (name == "spin") return GapBody::kSpin;
    if (name == "pre") return GapBody::kPre;
    if (name == "stkspin") return GapBody::kStackSpin;
    throw std::invalid_argument("CgGapBench: no body \"" + name + "\"");
}

void GapCheck(cudaError_t e, const char* what) {
    if (e == cudaSuccess) return;
    (void)cudaGetLastError();
    throw std::runtime_error(std::string("CgGapBench: ") + what + ": " + cudaGetErrorName(e));
}

double Median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

// the variant's period: built once, launched to run n1 then n2 iterations (a warm launch, then reps timed ones each)
CgPeriod RunGapVariant(const std::string& name, const GapState& st, int n1, int n2, int reps) {
    const size_t slash = name.find('/');
    if (slash == std::string::npos) throw std::invalid_argument("CgGapBench: \"" + name + "\" is not <body>/<container>");
    const GapBody body = GapBodyNamed(name.substr(0, slash));
    const std::string container = name.substr(slash + 1);
    const cudaStream_t s = CaptureStream();
    WhileGraph w;
    SequenceGraph q;
    int per_launch = 0;   // the iterations one host launch runs (0: the WHILE node runs them all)
    const auto prologue = [&](cudaStream_t ps, cudaGraphConditionalHandle h) { GapStartKernel<<<1, 1, 0, ps>>>(st.counter, h); };
    const auto none = [](cudaStream_t, cudaGraphConditionalHandle) {};
    if (container == "while") {
        w.build(prologue, [&](cudaStream_t bs, cudaGraphConditionalHandle h) { RecordGapBody(body, st, bs, h, 1); }, none, 1);
    } else if (container == "late") {
        w.build(prologue,
                [&](cudaStream_t bs, cudaGraphConditionalHandle h) {
                    RecordGapBody(body, st, bs, h, 0);
                    GapLatchKernel<<<1, 1, 0, bs>>>(st.go, h);
                },
                none, 1);
    } else if (container == "seq" || container == "flat") {
        per_launch = container == "seq" ? 1 : 10;
        if (n1 % per_launch != 0 || n2 % per_launch != 0) throw std::invalid_argument("CgGapBench: n1, n2 not multiples of " + std::to_string(per_launch));
        q.build(
            [&](cudaStream_t bs) {
                for (int k = 0; k < per_launch; ++k) RecordGapBody(body, st, bs, cudaGraphConditionalHandle{}, 0);
            },
            1);
    } else {
        throw std::invalid_argument("CgGapBench: no container \"" + container + "\"");
    }
    cudaEvent_t e0 = nullptr, e1 = nullptr;
    GapCheck(cudaEventCreate(&e0), "cudaEventCreate");
    GapCheck(cudaEventCreate(&e1), "cudaEventCreate");
    int iters = 0;
    const auto time_at = [&](int n) {
        std::vector<double> us;
        for (int r = 0; r <= reps; ++r) {   // r = 0 warm
            GapCheck(cudaMemcpy(st.limit, &n, sizeof(int), cudaMemcpyHostToDevice), "the limit");
            GapCheck(cudaMemset(st.counter, 0, sizeof(int)), "the counter");
            GapCheck(cudaEventRecord(e0, s), "cudaEventRecord");
            if (per_launch == 0) w.launch(1);
            else
                for (int k = 0; k < n / per_launch; ++k) q.launch(1);
            GapCheck(cudaEventRecord(e1, s), "cudaEventRecord");
            GapCheck(cudaEventSynchronize(e1), "the launch");
            float ms = 0;
            GapCheck(cudaEventElapsedTime(&ms, e0, e1), "cudaEventElapsedTime");
            if (r > 0) us.push_back(double(ms) * 1000.0);
        }
        GapCheck(cudaMemcpy(&iters, st.counter, sizeof(int), cudaMemcpyDeviceToHost), "the counter's readback");
        return Median(us);
    };
    const double t1 = time_at(n1);
    const double t2 = time_at(n2);
    (void)cudaEventDestroy(e0);
    (void)cudaEventDestroy(e1);
    CgPeriod p;
    p.name = name;
    p.period_us = (t2 - t1) / double(n2 - n1);
    p.iters = iters;
    return p;
}

}  // namespace

std::vector<CgPeriod> CgGapBench(AirSolver& solver, const std::vector<std::string>& variants, int n1, int n2, int reps) {
    if (n1 < 1 || n2 <= n1 || reps < 1) throw std::invalid_argument("CgGapBench: n1 < n2, both positive, reps > 0");
    auto& grid = NewestGrid(solver);
    const auto all = TilePointers(TilesOfType(grid, LEAF | NONLEAF | GHOST));
    const auto leaves = TilePointers(TilesOfType(grid, LEAF));
    GMGSolver gmg(1., 1.);   // as FluidEuler::project
    const auto saved = CgCheckSetup(solver, grid, all, leaves, gmg);
    thrust::device_vector<double> rr(1, 0.0);
    thrust::device_vector<int> ints(3, 0);
    thrust::device_vector<float> sink(1, 0.f);
    int khz = 0;
    GapCheck(cudaDeviceGetAttribute(&khz, cudaDevAttrClockRate, 0), "the clock rate");
    GapState st;
    st.grid = &grid, st.gmg = &gmg, st.rr = thrust::raw_pointer_cast(rr.data());
    st.counter = thrust::raw_pointer_cast(ints.data()), st.limit = st.counter + 1, st.go = st.counter + 2;
    st.sink = thrust::raw_pointer_cast(sink.data());
    st.spin_cycles = (long long)(5.5e-6 * double(khz) * 1e3);
    std::vector<CgPeriod> out;
    for (const std::string& name : variants) {
        CgCheckRestore(all, gmg, saved);
        out.push_back(RunGapVariant(name, st, n1, n2, reps));
    }
    CheckCuda("CgGapBench");
    return out;
}

CgPeriod CgSolvePeriod(AirSolver& solver, bool graph, int n1, int n2, int reps) {
    if (n1 < 1 || n2 <= n1 || reps < 1) throw std::invalid_argument("CgSolvePeriod: n1 < n2, both positive, reps > 0");
    auto& grid = NewestGrid(solver);
    const auto leaves = TilePointers(TilesOfType(grid, LEAF));
    GMGSolver& gmg = solver.euler().mSolver;
    const bool use_graph = gmg.use_graph;
    const Crosscheck* const crosscheck = gmg.crosscheck;
    Crosscheck* const crosscheck_out = gmg.crosscheck_out;
    const WallBlock* const wall_blocks = gmg.wall_blocks;
    const ComponentIndex* const index = gmg.components;
    // S7 phase 2 Task 4: the solver's multigrid settings (set_multigrid; 1, V, 10 by default: kCgLevelIters, kCgCoarsestIters and the V-cycle)
    const int level_iters = solver.euler().mMgLevelIters, coarsest_iters = solver.euler().mMgCoarsestIters, cycle = gmg.cycle;
    auto put_back = [&] {
        gmg.use_graph = use_graph, gmg.crosscheck = crosscheck, gmg.crosscheck_out = crosscheck_out;
        gmg.wall_blocks = wall_blocks, gmg.components = index, gmg.cycle = cycle;
    };
    gmg.use_graph = graph, gmg.crosscheck = nullptr, gmg.crosscheck_out = nullptr;
    gmg.wall_blocks = solver.wall_blocks().data(), gmg.components = nullptr, gmg.cycle = solver.euler().mMgCycle;
    if (grid.mNeighborGeneration != grid.mGeneration) {
        CalculateNeighborTiles(grid);
        grid.mNeighborGeneration = grid.mGeneration;
    }
    const auto solve_at = [&](int n, int& iters) {
        std::vector<double> us;
        for (int r = 0; r <= reps; ++r) {   // r = 0 warm (and the graph's build at this max_iters)
            PseudoRandomInteriorKernel<<<int(leaves.size()), 128>>>(thrust::raw_pointer_cast(leaves.data()), Tile::b_channel);
            CheckCuda("CgSolvePeriod: b");
            const auto t0 = std::chrono::steady_clock::now();
            const SolveResult res = gmg.solve(grid, false, n, 0.0, level_iters, coarsest_iters, 1, false);
            const double ms = MsSince(t0);
            iters = res.iters;
            if (r > 0) us.push_back(ms * 1000.0);
        }
        return Median(us);
    };
    CgPeriod p;
    try {
        int it1 = 0, it2 = 0;
        const double t1 = solve_at(n1, it1);
        const double t2 = solve_at(n2, it2);
        if (it2 <= it1) throw std::logic_error("CgSolvePeriod: " + std::to_string(it1) + " then " + std::to_string(it2) + " iterations");
        p.period_us = (t2 - t1) / double(it2 - it1);
        p.iters = it2;
    } catch (...) {
        put_back();
        throw;
    }
    put_back();
    CheckCuda("CgSolvePeriod");
    p.name = graph ? "solve/graph" : "solve/loop";
    return p;
}

// ------------------------------------------------------------------------- S7 phase 2 Task 4 (spec 7.3 (iii), P-RB11; test_air_multigrid)

namespace {

void CheckCycle(int cycle, const char* what) {
    if (cycle != 0 && cycle != 1) throw std::invalid_argument(std::string(what) + ": cycle " + std::to_string(cycle) + " (0 V or 1 W)");
}

void EnsureNeighbours(HADeviceGrid<Tile>& grid) {   // the halo loads read PoissonTile::mNeighbors: as the projection, once per generation
    if (grid.mNeighborGeneration != grid.mGeneration) {
        CalculateNeighborTiles(grid);
        grid.mNeighborGeneration = grid.mGeneration;
    }
}

}  // namespace

std::vector<float> ApplyPreconditioner(AirSolver& solver, const std::vector<float>& r, int level_iters, int cycle, int coarsest_iters) {
    CheckCycle(cycle, "ApplyPreconditioner");
    auto& grid = NewestGrid(solver);
    const auto tiles = LeafPointers(grid, r.size(), "ApplyPreconditioner");
    WriteChannel(tiles, Tile::r_channel, &r);
    EnsureNeighbours(grid);
    GMGSolver gmg(1., 1.);   // as FluidEuler's mSolver
    gmg.wall_blocks = solver.wall_blocks().data();
    gmg.cycle = cycle;
    gmg.Cycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, level_iters, coarsest_iters);
    CheckCuda("ApplyPreconditioner");
    return ReadChannel(tiles, Tile::z_channel);
}

int CgBodyNodeCount(AirSolver& solver, int level_iters, int cycle, int coarsest_iters) {
    CheckCycle(cycle, "CgBodyNodeCount");
    auto& grid = NewestGrid(solver);
    const auto leaves = TilePointers(TilesOfType(grid, LEAF));
    if (leaves.empty()) throw std::logic_error("CgBodyNodeCount: the newest grid has no leaf tile");
    EnsureNeighbours(grid);
    GMGSolver gmg(1., 1.);
    gmg.use_graph = true;
    gmg.wall_blocks = solver.wall_blocks().data();
    gmg.cycle = cycle;
    PseudoRandomInteriorKernel<<<int(leaves.size()), 128>>>(thrust::raw_pointer_cast(leaves.data()), Tile::b_channel);
    CheckCuda("CgBodyNodeCount: b");
    (void)gmg.solve(grid, false, 2, 0.0, level_iters, coarsest_iters, 1, false);   // the graph path: built once, 2 iterations
    CheckCuda("CgBodyNodeCount");
    if (gmg.graph_builds() != 1) throw std::logic_error("CgBodyNodeCount: the solve did not build one CG graph");
    return gmg.graph_body_nodes();
}

bool SolveWithOtherGridsComponentsThrows(AirSolver& solver, bool graph) {
    auto& ring = solver.euler().grid_ptrs;
    if (ring.size() < 2) throw std::logic_error("SolveWithOtherGridsComponentsThrows: the flow map's ring holds one grid");
    ComponentIndex* const components = solver.component_index();
    if (components == nullptr) throw std::logic_error("SolveWithOtherGridsComponentsThrows: the newest grid has no components");
    auto& other = *ring.front();
    GMGSolver& gmg = solver.euler().mSolver;
    const bool use_graph = gmg.use_graph;
    const Crosscheck* const crosscheck = gmg.crosscheck;
    Crosscheck* const crosscheck_out = gmg.crosscheck_out;
    const WallBlock* const wall_blocks = gmg.wall_blocks;
    const ComponentIndex* const index = gmg.components;
    // the solver's members put back on every exit (Task 7b's review, Minor 4: any other exception from the solve too)
    auto put_back = [&] {
        gmg.use_graph = use_graph, gmg.crosscheck = crosscheck, gmg.crosscheck_out = crosscheck_out, gmg.wall_blocks = wall_blocks, gmg.components = index;
    };
    gmg.use_graph = graph, gmg.crosscheck = nullptr, gmg.crosscheck_out = nullptr, gmg.wall_blocks = nullptr, gmg.components = components;
    bool threw = false;
    try {
        (void)gmg.solve(other, false, 10, 1e-6, kCgLevelIters, kCgCoarsestIters, 1, false);
    } catch (const std::logic_error& e) {
        threw = std::string(e.what()).find("the grid is not the one the components label") != std::string::npos;
    } catch (...) {
        put_back();
        throw;
    }
    put_back();
    CheckCuda("SolveWithOtherGridsComponentsThrows");
    return threw;
}

}  // namespace air
