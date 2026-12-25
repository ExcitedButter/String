// The walls of a sheet (doc/aero-s2-spec.md sections 4.1, 4.6, P2; CM section 3): the per-tile triangle lists, the band's
// lock inside the adaptation loops, the wall build with its side table and checks, and the tile-hash load check; and the
// sheet's state, from which SheetWalls::advection gives the step its advection at walls (section 4.7, src/air/wall_cross.cuh).
// A device header of air, for air's .cu files (air_solver.cu, air_test_hooks.cu); a test_air_* test does not include it
// (src/air/README.md, Tests).
//
// The lists. Every triangle's axis-aligned box at x^n, in cells of fine_level (L_b), dilated by dilation_cells cells
// (k_b + ceil(h |v|_max / dx_b), S2 section 4.6), meets a set of tiles at every level 0 ... L_b; the lists hold, for every
// tile coordinate (level, i, j, k) that some dilated box meets, the triangles whose box meets it, in ascending order. They
// are geometric: keyed by the tile's coordinate, not by a tile of a grid, so the same lists serve every grid and every
// pass of the adaptation, which creates and deletes tiles.
// The lock. MarkLockedTiles sets mIsLockedRefine = (the tile's list is not empty, or the tile meets a solid dilated by
// band_cells cells or a dryer's nozzle volume, src/air/boundaries.h) and mIsBand = (the tile's list is not empty: the seed
// region "band" of the box scene, S2 section 4.12) on every leaf tile of a grid, at every level; the
// adaptation's level target is fine_level for a locked tile (FMParticles.cu), so a locked coarse tile refines one level per
// pass and only its children that meet a dilated box are locked at the next pass.
// The build. On the adapted grid, for every band tile (a leaf tile of L_b with a list) and every triangle of its list,
// the tile's cells within the triangle's box dilated by one cell are the candidates; each candidate's lower face along
// each axis, the segment from the lower neighbour's centre P to the cell's centre Q, is tested against the triangle (the
// predicate below); the crossing nearest the face centre wins (a 64-bit atomicMin per face on (the distance's float bits
// << 32 | triangle), in shared memory). The winners' slots are written to the side table (wall_block.cuh), their bits to
// the owners' type bytes, and the walls (crossings of a triangle with an interface vertex) to the host list.
//
// The predicate (CrossTriangle, src/air/wall_cross.cuh, which the advection's particle test shares, S2 section 4.7): the
// segment crosses the triangle's plane when the orientations of P and Q against (A, B, C), in double,
// are strictly of opposite signs, or Q's is exactly 0 and P's is not (a sheet through a cell centre walls the face below
// that centre only, whichever way the triangle is oriented: CM section 3.1's orientation invariance); the
// line PQ passes through the triangle when the orientations of (P, Q) against its three edges agree in sign, each edge's
// computed with its two vertices in ascending global id (both triangles that share an edge evaluate the same expression
// on the same operands, so exactly one sees the line on its inner side); an edge whose orientation is exactly 0 counts
// for the triangle only when its index is lower than every other triangle's on that edge. The barycentric weights of the
// crossing are the three edge orientations over their sum.
#pragma once
#include "FluidParams.h"     // FluidParams (cellType); HADeviceGrid<Tile>, Tile through PoissonGrid.h
#include "air_types.h"       // air::Wall
#include "wall_block.cuh"    // the wall bits, WallSlot, WallBlock, WallBlockArray
#include "wall_cross.cuh"    // the predicate, TileListKey, FindKey, AdvectionWalls (S2 section 4.7)
#include <cstdint>
#include <thrust/device_vector.h>
#include <vector>

// the sheet at x^n, as the build reads it (device pointers); indices are 0-based global vertex ids
struct WallBuildInput {
    int n_tri = 0;
    const int3* d_tris = nullptr;          // 3 vertex ids per triangle
    int n_vertices = 0;
    const float3* d_x = nullptr;           // positions at x^n (m), float copies of the caller's doubles
    const float3* d_v = nullptr;           // velocities (m/s)
    const uint8_t* d_known = nullptr;      // 1 = held or prescribed (S2 section 4.1)
    const float3* d_normals = nullptr;     // unit normal per triangle at x^n, (B - A) x (C - A) normalised
    float rho = 1.2f;                      // air density (kg/m^3)
    const float* d_sigma_s_tri = nullptr;  // sigma_s per triangle (kg/m^2); 0: no default beta, gamma 0
    const int3* d_edge_rank = nullptr;     // per triangle and edge (AB, BC, CA): the lowest index of the other triangles
                                           // on that edge, INT_MAX on a boundary edge (the exact-zero rule)
};

// what a build made: the walls (crossings of a triangle with an interface vertex), the solid faces (crossings of a
// triangle whose three vertices are known: bit set, gamma 0, not in the wall list) and the band tiles (leaf tiles of
// fine_level with a non-empty list)
struct WallBuildResult {
    int n_walls = 0;
    int n_solid_faces = 0;
    int n_band_tiles = 0;
};

// the per-tile triangle lists (geometric, see above): for key index q, the triangles tris[offsets[q] .. offsets[q + 1])
struct TriangleTileLists {
    int fine_level = -1;                              // L_b, the level of the cells the boxes are measured in
    int dilation_cells = 0;                           // the dilation, in cells of L_b
    thrust::device_vector<unsigned long long> keys;   // sorted, unique
    thrust::device_vector<int> offsets;               // keys.size() + 1
    thrust::device_vector<int> tris;                  // ascending within a key
    // scratch, kept to reuse its memory
    thrust::device_vector<int> pair_counts, pair_starts;
    thrust::device_vector<unsigned long long> pair_keys;
    thrust::device_vector<int> key_counts;
};

// the lists of every triangle at x^n at levels 0 ... fine_level of the grid's domain (its level-0 tiles): count per
// (triangle, level), scan, fill, then a stable sort by tile key (canonical: triangles ascending within a tile). The
// grid gives h0 and the domain only; dilation_cells >= 2
void BuildTriangleTileLists(const HADeviceGrid<Tile>& grid, const WallBuildInput& in, int fine_level, int dilation_cells, TriangleTileLists& lists);

// mIsLockedRefine on every leaf tile of the grid, at every level (S2 P2, section 4.6), and mIsBand = the tile's list is not empty
// (the seed region "band", S2 section 4.12): the lock is set when the tile's list is not empty (lists,
// nullptr without a sheet), or its box meets a solid of params dilated by band_cells cells of fine_level or a dryer's nozzle
// volume (FluidParams::boxLocksTile, src/air/boundaries.h). The adaptation calls it before every refine and every coarsen
// pass (FluidEuler's AdaptHooks)
void MarkLockedTiles(HADeviceGrid<Tile>& grid, const TriangleTileLists* lists, const FluidParams& params);
// the leaf tiles of the grid whose lock (mIsLockedRefine) is set, at every level: the band's and the solids' (S2 section 4.10's
// ledger column n_locked_tiles), summed on the device into *d_count (the step record's word, S7 A2: no synchronisation; a
// cub::DeviceReduce::Sum whose temporary storage is the air's arena's slot 2, S7 A3: was RobinState::locked_temp)
void CountLockedLeafTilesAsync(HADeviceGrid<Tile>& grid, int* d_count);

// a pinned host buffer (cudaMallocHost), grown once to the largest size asked: the wall build's staged downloads (S7 A2)
struct PinnedBuffer {
    PinnedBuffer() = default;
    ~PinnedBuffer();
    PinnedBuffer(const PinnedBuffer&) = delete;
    PinnedBuffer& operator=(const PinnedBuffer&) = delete;
    void* reserve(size_t n);   // at least n bytes (std::runtime_error when the allocation fails)
    template <class T>
    T* as(size_t n) { return static_cast<T*>(reserve(n * sizeof(T))); }

private:
    void* data = nullptr;
    size_t bytes = 0;
};

// the wall build's staging (S7 A2): its device arrays come to the host by one cudaMemcpyAsync each into these pinned buffers and
// one synchronisation of the air's stream per report (three where there were six device synchronisations)
struct WallBuildStaging {
    PinnedBuffer band_tiles, counts, walls, errors;
};

// a wall of the host list, as the device writes it (the build's third download)
struct WallRecord {
    int tile, cell, axis, triangle;
    double b[3];
    double tau, area;
};

// the wall build's device arrays (S7 A3, P1): kept from build to build, each grown (by thrust's doubling) only when a build needs more
// than it holds, where the build made a device_vector of each per call; the build's thrust calls take their temporaries from the
// air's arena (air_arena.h). Their contents between builds mean nothing: a build writes what it reads
struct WallBuildScratch {
    thrust::device_vector<unsigned int> errors;                        // the checks' words (kNumErrors)
    thrust::device_vector<int> band_key, band_tiles, band_keys;        // per tile of fine_level; the band tiles and their keys
    thrust::device_vector<unsigned long long> best;                    // per band tile and face, the winning crossing
    thrust::device_vector<int> tile_walls, tile_solids;                // per band tile
    thrust::device_vector<int> block_of, wall_offset;                  // per band tile (the host's numbering, uploaded)
    thrust::device_vector<WallRecord> walls;                           // the walls, in canonical order
};

// the per-step reset of a new grid before its walls are built (S2 section 4.1): bits 4-6 cleared on every LEAF cell,
// mWallBlock = -1 on every tile (leaf, non-leaf, ghost); one kernel pass. The new grid is a recycled or copied one, whose
// bits and block indices are another step's
void ClearStepWalls(HADeviceGrid<Tile>& grid);

// The walls of the sheet at x^n on the adapted grid (S2 section 4.1; the class comment above): every band tile's
// candidate faces, the crossing nearest each face centre, the slots {triangle, b, tau = e_axis . n_t, gamma, datum} with
// gamma = rho dx_b |tau| / sigma_s (the default beta; 0 for a solid face or sigma_s 0) and datum = tau (n_t . v) of the
// crossing's interpolated velocity, the wall bits, the tiles' mWallBlock (blocks 0 ... of the array, which grows as
// needed) and the host list of walls in canonical order (tile serial index = the index in grid.dTileArrays[fine_level],
// cell offset, axis), area dx_b^2. A face with a NEUMANN side is not a wall (skipped). Checks, each a
// std::runtime_error naming the step, the position and the kind: a candidate face with a DIRICHLET side ("the sheet
// reaches an open side's layer"); a candidate face whose lower cell is not a leaf of fine_level ("cells of different
// levels", the band's dilation failed); a leaf tile with a list at a level below fine_level (the band was not refined).
// The grid's bits and block indices must have been cleared (ClearStepWalls). params: the scene's cellType, evaluated at
// time (the type the step's assignment gives the cells later); step names the step in the messages; staging the pinned buffers of
// the build's downloads (SheetWalls::staging); scratch its device arrays (SheetWalls::scratch, S7 A3)
WallBuildResult BuildWalls(HADeviceGrid<Tile>& grid, const WallBuildInput& in, const TriangleTileLists& lists, const FluidParams& params, double time,
                           int step, WallBuildStaging& staging, WallBuildScratch& scratch, WallBlockArray& blocks, std::vector<air::Wall>& host_walls);

// The tile-hash load (S2 section 4.6): a level whose tiles (leaf, non-leaf and ghost) fill more than half of its hash
// gets one Warn per step, more than 3/4 a std::runtime_error naming the level (a full linear-probing hash returns -1 on a
// lookup of a missing tile, which its callers use as an index, HAAccessor.h). capacity: per level, entries to check
// against instead of the hash's (a test-only override, air_test_hooks.h); empty or 0 for the hash's own size
struct TileLoadCheck {
    std::vector<long long> capacity;
    int warned_step = -1;
    std::vector<char> warned;
    void check(const HADeviceGrid<Tile>& grid, int step, const char* when);
};

// the sheet of an air::AirSolver: its topology (set_sheet), its state at x^n (begin_step), the lists and the last build
struct SheetWalls {
    int n_vertices = 0, n_triangles = 0;
    thrust::device_vector<int3> tris, edge_rank;
    thrust::device_vector<float> sigma_s;
    thrust::device_vector<float3> x, v, normals;
    thrust::device_vector<float3> tri_lo, tri_hi;   // per triangle its box at x^n (the advection's particle test, wall_cross.cuh)
    thrust::device_vector<uint8_t> known;
    thrust::device_vector<double> speed;   // |v_i|, scratch of the |v|_max reduction
    thrust::device_vector<int> degenerate; // the upload's degenerate-triangle word (S7 A3: kept, was a device_vector per upload)
    double v_max = 0;                      // |v|_max of the last upload (m/s)
    TriangleTileLists lists;
    WallBuildResult result;                // the last build's
    std::vector<air::Wall> host_walls;     // the last build's walls
    WallBuildStaging staging;              // the build's pinned staging (S7 A2)
    WallBuildScratch scratch;              // the build's device arrays (S7 A3)
    // S7 A11, A13, section 9.2 (the plan's Task 10): the step's walls on the device, host_walls' bytes once their pocket_side is set
    // (AirSolver::label_components), and each wall's two components (c-, c+; ComponentTable::wall_components), uploaded from their
    // pinned staging by cudaMemcpyAsync on the air's stream without a synchronisation (the staging is rewritten at the next step's
    // labelling, after that step's wall build has synchronised the stream); never shrunk (air::EnsureSize)
    thrust::device_vector<air::Wall> d_walls;
    thrust::device_vector<int2> d_wall_comp;
    PinnedBuffer walls_stage, comp_stage;
    // step_prescribed's device copies of the scene's sheets (doubles, as a caller of begin_step passes them)
    thrust::device_vector<double> prescribed_x, prescribed_v;
    thrust::device_vector<uint8_t> prescribed_known;
    // the advection at walls (S2 section 4.7): on unless a test turns it off (air_test_hooks.h, SetAdvectionAtWalls); the
    // step's counters (kAdvectionCounters); test-only, the replaced faces kept (record_capacity of them, 0: none)
    bool advect_at_walls = true;
    thrust::device_vector<unsigned long long> advect_counters;
    int record_capacity = 0;
    thrust::device_vector<float4> replaced;
    // the build's view of the above, with the scene's rho
    WallBuildInput input(float rho) const;
    // the advection's view of the sheet at x^n, its lists and the step's counters (zeroed here), for FluidEuler's step
    AdvectionWalls advection();
};

// the topology: n_triangles triangles of 3 vertex ids in [0, n_vertices) each (host), sigma_s per triangle (host, kg/m^2;
// nullptr: 0, no default beta); the edge ranks of the exact-zero rule. Throws std::invalid_argument on a bad topology
void SetSheetTopology(SheetWalls& sheet, int n_vertices, int n_triangles, const int* host_triangles, const double* host_sigma_s);
// the sheet at x^n from the caller's device doubles (3 per vertex) and known flags (1 per vertex): float copies,
// triangle normals and boxes, |v|_max (a deterministic device reduction, in double), which it returns. A triangle of no area at
// x^n (|(B - A) x (C - A)| not above 1e-12 L^2, L its longest edge) throws std::invalid_argument naming the triangle (the
// smallest such index) and its vertices
double UploadSheetState(SheetWalls& sheet, const double* d_x, const double* d_v, const uint8_t* d_known);
