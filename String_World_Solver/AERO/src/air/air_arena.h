// The air's pre-allocated device memory (S7 phase 1, spec section 6.0 P1 and 6.1 A3; the plan's Task 6): air::DeviceArena, the
// cached temporary storage of thrust and cub in the air's step, and air::SolverScratch, the solves' persistent scalars. C++17, the
// CUDA runtime only: no Cirrus header and no contact_solver header (section 9.1), so that Cirrus's sources (PoissonGrid.cu,
// GMGSolver.cu, FMParticles.cu) and the air's (walls.cu, components.cu, snapshot.cu) include it alike.
//
// One host thread runs the air (the process's air::AirSolver or the Driver), and every user of the arena enqueues on the air's
// stream (the per-thread default stream, P-R7): a block given back while a kernel that uses it is still queued is handed out only
// to work queued after that kernel on the same stream, so the reuse needs no synchronisation (thrust::cuda::par_nosync).
//
// S7 P4 (the plan's Task 7): no allocation inside a captured region. A raw slot that a captured graph uses is grown before the capture
// (reserve); a growth moves the slot and bumps epoch(), which is part of every captured graph's generation, so that a graph holding
// the old address is rebuilt, never replayed; a growth asked while the air's capture stream is capturing throws.
//
// S7 P1, the controller's ruling of 2026-10-22 on the allocation gate (spec section 4.6, "allocations a step 0 after step 10" read with
// P1's "at a high-water growth (logged; the only allocation)"): every high-water growth of an air array - the arena's (its cache and
// its raw slots), the kept device arrays that air_scratch.cuh's helpers grow, the labelling's arrays, the wall blocks' side tables,
// the particles' and the reseeding's arrays - is noted by NoteGrowth: its site and bytes logged at the debug level (AIR_DEBUG_LOG=1)
// and counted by one process-wide tally (Growths()), so that a gate can hold the allocation calls after step 10 against the tally's.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <new>
#include <string>
#include <utility>
#include <vector>

namespace air {

// the arena's out-of-memory: a std::bad_alloc (thrust's allocator contract) whose what() carries the CUDA error's text
class CudaBadAlloc : public std::bad_alloc {
public:
    explicit CudaBadAlloc(std::string what) : what_(std::move(what)) {}
    const char* what() const noexcept override { return what_.c_str(); }

private:
    std::string what_;
};

// thrust's and cub's temporary storage, cached: a block given back by one call serves the next call of its size or less (a block at
// most twice the size asked plus 1 MB, so that a small request does not hold a large block); cudaMalloc only for a size not served
// (the high-water growth: counted, and logged under AIR_DEBUG_LOG=1). thrust::cuda::par_nosync(air::Arena()) is the policy of every
// thrust call in the air's step. A growth allocates a quarter more than asked, and first releases the cached free blocks of the
// size class it outgrew ([n/2, n)), so that a size that creeps up from step to step (the particles' count) neither allocates at every
// step nor piles up blocks. The cache lives to the process's end (the driver ends the CUDA context last). An out-of-memory throws
// CudaBadAlloc
class DeviceArena {
public:
    using value_type = char;
    char* allocate(std::ptrdiff_t bytes);
    void deallocate(char* p, size_t bytes);
    // cub's temporary storage: a block kept per slot, grown (a quarter more than asked) when too small: reserve(bytes, slot), then the
    // slot's address. The slots: 0 LeafAbsMaxAsync (GMGSolver.cu), 1 RunExclusiveScan (FMParticles.cu), 2 CountLockedLeafTilesAsync
    // (walls.cu), 3 the labelling's sort, 4 the reseeding's selection (Task 9); 7 test_air_cg_graph's growth inside a capture
    void* raw(size_t bytes, int slot);
    // S7 P4 (Task 7): the slot grown to at least bytes (a quarter more), outside any capture: a growth frees the slot's block and allocates
    // another (it moves the slot) and bumps epoch(). Throws std::logic_error "air arena: a growth inside a captured region (slot N)"
    // when the slot must grow while CaptureStream() (air_graph.h) is capturing; nothing when it is large enough
    void reserve(size_t bytes, int slot);
    // the raw slots' growths and releases so far: part of every captured graph's generation (a graph holds a slot's address)
    uint64_t epoch() const;
    // test-only (test_air_cg_graph (f)): the slot's block freed and its size 0, so that its next user grows it; bumps epoch()
    void release(int slot);
    // the cudaMalloc calls made so far (the high-water growths of the cache and of the slots)
    long long growths() const;
    // the bytes the cache holds, its free and its handed-out blocks (the raw slots not counted): test_air_arena's bound
    size_t cached_bytes() const;
    ~DeviceArena();
};
DeviceArena& Arena();   // the process's (one host thread)

// the process's tally of the air's high-water growths (the ruling above): the growths noted, their cudaMalloc and cudaFree calls (a
// growth from nothing frees nothing; the arena's cache growth frees the blocks it outgrew) and the bytes they allocated
struct GrowthTally {
    long long growths = 0, calls = 0, bytes = 0;
};
// a growth of the array at site (a short name, "the labelling's keys") to bytes, made by calls cudaMalloc and cudaFree calls: counted,
// and logged on stderr under AIR_DEBUG_LOG=1 ("[air growth] site: N bytes (growth G)")
void NoteGrowth(const char* site, size_t bytes, int calls);
GrowthTally Growths();
// S7 Task 8 (the review of Task 7, M-2: test_air_growth_tally): the notes themselves, each the line NoteGrowth logs (its site, bytes and
// calls), the last 4,096 of the process kept, in order; GrowthNotesDropped() the earlier ones no longer kept
struct GrowthNote {
    std::string site;
    size_t bytes = 0;
    int calls = 0;
};
std::vector<GrowthNote> GrowthNotes();
long long GrowthNotesDropped();

// the solves' persistent scalars (P1): device words written by the reductions and the solves, pinned host mirrors for the reads that
// remain; allocated once, at the first use, and never moved (a captured graph holds their addresses: Task 7)
class SolverScratch {
public:
    static constexpr int kDoubles = 16, kInts = 8;
    double* scalar(int i);        // device; 0 Dot, 1 InteriorCount, 2 VelocityLinf, 3 and 4 the CG graph's rhs2 and rr (Task 7)
    double* host_scalar(int i);   // pinned host mirror of scalar(i)
    int* int_scalar(int i);       // device ints (the scaling's exponent k is GMGSolver's own)
    ~SolverScratch();
};
SolverScratch& Scratch();   // the process's

}  // namespace air
