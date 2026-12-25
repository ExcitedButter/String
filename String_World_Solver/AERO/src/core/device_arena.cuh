// device_arena.cuh - cs::DeviceArena: a per-solver bump allocator for thrust's and cub's temporary storage (S7 section 6.0,
// P1; the plan's P-R20).
//
// It is the active-set union's DevicePool (src/contact/active_set.cuh at 83a5db6), moved here and renamed, unchanged but for
// a counter of its cudaMalloc calls (mallocs(), what section 4.5 counts). One device block is handed out bump-style; a
// request that does not fit is served by a one-off block that reset() frees; reset() then grows the block to the cycle's
// total demand (plus a quarter), so that the next cycle of the same requests allocates nothing. The owner resets it once per
// cycle (the stepper once per step, the active-set union once per union).
//
// It is a thrust allocator (value_type char): thrust::cuda::par(arena) allocates its temporaries from it, and
// thrust::cuda::par_nosync(arena) does the same without the synchronisation at the algorithm's end. A temporary stays valid
// until the next reset(); the consumers of what an algorithm wrote are kernels on the stream the algorithm ran on, and that
// stream orders them before the next cycle's work, so a reset never races a kernel that still reads a block. (An overflow
// block or the old pool is freed by cudaFree, which synchronises.)
#pragma once
#ifndef CS_DEVICE_ARENA_CUH
#define CS_DEVICE_ARENA_CUH

#include "core/device_buffer.cuh"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace cs {

class DeviceArena {
public:
    using value_type = char;
    DeviceArena() = default;
    DeviceArena(const DeviceArena&) = delete;
    DeviceArena& operator=(const DeviceArena&) = delete;
    ~DeviceArena();
    char* allocate(std::ptrdiff_t n);
    void deallocate(char* p, std::size_t n);
    void reset();   // frees any overflow blocks, grows the pool to the last cycle's total demand
    std::size_t capacity() const { return pool_.capacity(); }
    // cudaMalloc calls so far: each overflow block and each growth of the pool in reset() (section 4.5's allocation counter)
    std::uint64_t mallocs() const { return mallocs_; }

private:
    void free_overflow() noexcept;
    DeviceArray<char> pool_;
    std::size_t offset_ = 0;       // total demand so far in this cycle (bump pointer while it fits)
    std::size_t high_water_ = 0;   // largest cycle demand seen
    std::vector<char*> overflow_;  // one-off blocks handed out once the pool was exhausted
    std::uint64_t mallocs_ = 0;
};

// S7 P1 (the plan's Task 16, the allocation gate): a caching allocator for the temporaries of thrust calls that run many times a step
// with sizes a bump arena would pile up (the CCD's trees: their reductions and sorts, src/libculbvh). A block given back serves the next
// request of its size or less (a block at most twice the size asked plus 1 MB), as air::DeviceArena's cache does; cudaMalloc only for a
// size not served, a high-water growth noted in the process's tally (note_growth: a quarter more than asked, after freeing the cached
// free blocks of the size class it outgrew, [n/2, n)). Every user enqueues on the legacy default stream (the shell's), so a block given
// back while a kernel that uses it is still queued is handed out only to work queued after that kernel: no synchronisation. One host
// thread; the process's cache (temp_cache()) lives to the process's end
class DeviceCache {
public:
    using value_type = char;
    char* allocate(std::ptrdiff_t n);
    void deallocate(char* p, std::size_t n);
    DeviceCache() = default;
    DeviceCache(const DeviceCache&) = delete;
    DeviceCache& operator=(const DeviceCache&) = delete;

private:
    std::vector<std::pair<std::size_t, char*>> free_;   // (bytes, block), unordered
    std::vector<std::pair<char*, std::size_t>> used_;
};
DeviceCache& temp_cache();

// The exclusive scan of the ints [first, last) into out, on the default stream (S7 S8, S9: the incidence builds' and set_walls'
// scans). With an arena: its temporaries, and nothing synchronises at the scan's end (thrust::cuda::par_nosync; the consumers
// are kernels on the same stream). With a null one (a ContactSystem or a WallTerm used without a stepper): thrust's synchronous
// scan on temporaries of its own, as at 83a5db6.
void exclusive_scan_ints(DeviceArena* arena, const int* first, const int* last, int* out);

}  // namespace cs

#endif  // CS_DEVICE_ARENA_CUH
