// S7 A7 (P-R13): the tiles of a solver's flow-map ring in slabs of device memory, a host free list, growth by half the capacity (a new
// slab: no tile moves, so no tile pointer of any grid's tables changes). Replaces a cudaMalloc and a cudaFree per created and deleted
// tile (HAGrid.h setTileHost, removeTileHost). C++17, the CUDA runtime only: no Cirrus header and no contact_solver header (section
// 9.1); templated on the tile, so that Cirrus's HAGrid.h holds a TilePool<Tile>* without this header knowing the tile.
//
// One host thread runs the air, and every user of a tile enqueues on the air's stream (the per-thread default stream, P-R7): a tile
// released while a kernel that reads it is still queued is written again only by work queued after that kernel (MakeTiles,
// PoissonGrid.cu, or a synchronous copy), so a slot is reused without a synchronisation, as a cudaFree and a cudaMalloc did with one.
//
// Every slab is noted as a high-water growth (air::NoteGrowth, air_arena.h: the controller's ruling of 2026-10-22 on the allocation
// gate), the first one too ("the tile pool's first slab"), and a growth is logged on stderr. S7 Task 10 (folded from Task 9's review,
// M-6): the growths while FluidEuler::init builds the first grid (a first grid larger than the first slab) are logged as one line at
// the end of the first grid (hold_log / release_log), not one a growth.
//
// S7 phase 1's final review (fix round B): FluidEuler::init's reservation is bounded by the free device memory (reserve_within_free,
// kReserveFreeFraction), so that a scene with a large first grid keeps the ring's own first grids and grows past them at its high water.
#pragma once
#include "air_arena.h"   // air::NoteGrowth, air::CudaBadAlloc
#include <cuda_runtime.h>
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace air {

// S7 phase 1's final review (fix round B): the share of the free device memory that FluidEuler::init's reservation may take. Its 4 x the
// ring's first grid (FluidEuler.h, S7 Task 9) is about 0.4 MB a first-grid tile with no ceiling: 0.5 GB on E4, but 21.5 GiB on the
// open-sides heavy scene (test_air_open_sides with AERO_RUN_HEAVY=1), the whole card before the particles were allocated, which then
// paged at 68 s an iteration where 83a5db6, growing its tiles on demand, ran. Half the free memory leaves the other half to what init
// allocates after the reservation (the particles, the reseeding's and the solve's arrays) and to the desktop; the ring's later grids
// beyond it come from acquire's slabs (each a noted growth and a full upload of the grid that grew it)
constexpr double kReserveFreeFraction = 0.5;

template <class TileT>
class TilePool {
public:
    explicit TilePool(size_t initial_tiles) { grow(std::max<size_t>(initial_tiles, 64), "the tile pool's first slab"); }
    ~TilePool() {
        for (auto& s : slabs_) {
            const cudaError_t err = cudaFree(s.first);   // a destructor: logged, not thrown (air_arena.cu's rule)
            if (err != cudaSuccess) std::fprintf(stderr, "[air] the tile pool: cudaFree of a slab: %s\n", cudaGetErrorString(err));
        }
    }
    TilePool(const TilePool&) = delete;
    TilePool& operator=(const TilePool&) = delete;
    // a free slot; a growth (a slab of half the capacity, at least 64 tiles, logged) when none is left
    TileT* acquire() {
        if (free_.empty()) {
            grow(std::max<size_t>(capacity_ / 2, 64), "the tile pool");
            if (held_) ++held_growths_;   // S7 Task 10 (Task 9's review M-6): logged once by release_log
            else
                std::fprintf(stderr, "[air] the tile pool grew to %zu tiles (%.1f MB; growth %d)\n", capacity_,
                             double(capacity_) * double(sizeof(TileT)) / 1048576.0, growths());
        }
        TileT* t = free_.back();
        free_.pop_back();
        return t;
    }
    // back to the free list (the tile's bytes untouched)
    void release(TileT* t) { free_.push_back(t); }
    // the capacity at least `tiles`: one slab of the difference (noted, not a growth: nothing ran out; no tile moves, so a grid's dirty
    // upload still serves it); FluidEuler::init's reservation once its first grid is built. S7 Task 9 (folded from Task 8's review, M-6):
    // its line is the growth note's, at the debug level (AIR_DEBUG_LOG=1, air::NoteGrowth); it printed on stderr at every init, in a
    // --quiet run's log too
    void reserve(size_t tiles, const char* site = "the tile pool (reserved)") {
        if (tiles <= capacity_) return;
        grow(tiles - capacity_, site);
        --slabs_count_;   // a reserve is not a growth (growths() counts the slabs that acquire() had to add)
    }
    // S7 phase 1's final review (fix round B): FluidEuler::init's reservation, min(wanted, max(floor_tiles, kReserveFreeFraction x the
    // free device memory in tiles)), the free memory read here (cudaMemGetInfo, after the first grid). wanted is 4 x the ring's first
    // grid, floor_tiles the ring's first grids: a scene whose wanted reservation exceeds the share keeps the floor at least and grows at
    // its high water past what it reserved. The growth note's site names the bound that chose (AIR_DEBUG_LOG=1); release_log names the
    // reservation and its bound on stderr when the bound is not `wanted` (E4, v6b, the glide and the demos reserve `wanted`: no line)
    void reserve_within_free(size_t wanted, size_t floor_tiles) {
        size_t free_bytes = 0, total_bytes = 0;
        const cudaError_t err = cudaMemGetInfo(&free_bytes, &total_bytes);
        if (err != cudaSuccess) {
            (void)cudaGetLastError();
            throw std::runtime_error(std::string("air: the tile pool's reservation: cudaMemGetInfo: ") + cudaGetErrorString(err));
        }
        const size_t share = size_t(kReserveFreeFraction * double(free_bytes)) / sizeof(TileT);
        const size_t tiles = std::min(wanted, std::max(floor_tiles, share));
        const char* bound = tiles == wanted ? "4 x the ring's first grid" : tiles == share ? "half the free device memory" : "the ring's first grids";
        reserve(tiles, (std::string("the tile pool (reserved: ") + bound + ")").c_str());
        reserved_ = tiles, reserve_wanted_ = wanted, reserve_free_ = free_bytes, reserve_bound_ = bound;
    }
    // S7 Task 10 (folded from Task 9's review, M-6): FluidEuler::init's first grid. hold_log: the growths that follow are counted, not
    // logged; release_log: one line for them (none when there were none), then every growth logged again as before; and (fix round B)
    // one line for a reservation below the wanted one, naming the bound that chose it
    void hold_log() { held_ = true, held_growths_ = 0; }
    void release_log() {
        if (held_ && held_growths_ > 0)
            std::fprintf(stderr, "[air] the tile pool grew %d times while the first grid was built, to %zu tiles (%.1f MB)\n", held_growths_,
                         capacity_, double(capacity_) * double(sizeof(TileT)) / 1048576.0);
        if (reserve_bound_ != nullptr && reserved_ < reserve_wanted_)
            std::fprintf(stderr,
                         "[air] the tile pool reserved %zu tiles (%.1f MB), bounded by %s (%.1f MB free at the reservation; 4 x the ring's "
                         "first grid would be %zu tiles, %.1f MB); the pool holds %zu tiles and grows at its high water past them\n",
                         reserved_, double(reserved_) * double(sizeof(TileT)) / 1048576.0, reserve_bound_, double(reserve_free_) / 1048576.0,
                         reserve_wanted_, double(reserve_wanted_) * double(sizeof(TileT)) / 1048576.0, capacity_);
        held_ = false, held_growths_ = 0, reserve_bound_ = nullptr;
    }
    size_t capacity() const { return capacity_; }
    size_t in_use() const { return capacity_ - free_.size(); }
    int growths() const { return slabs_count_ - 1; }   // the first slab is not a growth, nor a reserve's

private:
    void grow(size_t n, const char* site) {
        TileT* p = nullptr;
        const cudaError_t err = cudaMalloc(reinterpret_cast<void**>(&p), n * sizeof(TileT));
        if (err != cudaSuccess) {
            (void)cudaGetLastError();   // a failed cudaMalloc's error is not sticky: cleared, carried in the exception
            throw CudaBadAlloc(std::string("air: ") + site + ": cudaMalloc of " + std::to_string(n) + " tiles (" +
                               std::to_string(n * sizeof(TileT)) + " bytes): " + cudaGetErrorString(err));
        }
        slabs_.emplace_back(p, n);
        free_.reserve(free_.size() + n);
        for (size_t i = n; i-- > 0;) free_.push_back(p + i);   // acquire() hands out p, p + 1, ... first
        capacity_ += n;
        ++slabs_count_;
        NoteGrowth(site, n * sizeof(TileT), 1);   // one cudaMalloc; nothing freed (no tile moves)
    }
    std::vector<std::pair<TileT*, size_t>> slabs_;
    std::vector<TileT*> free_;
    size_t capacity_ = 0;
    int slabs_count_ = 0;
    bool held_ = false;      // S7 Task 10: inside hold_log / release_log
    int held_growths_ = 0;
    // fix round B: the last reserve_within_free's tiles, wanted tiles, free bytes and bound (a literal), for release_log's line
    size_t reserved_ = 0, reserve_wanted_ = 0, reserve_free_ = 0;
    const char* reserve_bound_ = nullptr;
};

// test-only (air_test_hooks.h, SetNextTilePoolCapacity): the capacity in tiles of the next pool FluidEuler::init makes, which takes it
// and sets it back to 0 (0: init's own estimate)
inline long long& NextTilePoolCapacity() {
    static long long tiles = 0;
    return tiles;
}

}  // namespace air
