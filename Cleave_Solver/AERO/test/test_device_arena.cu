// S7 S9, P1 (the plan's Task 12): cs::DeviceArena in src/core: (a) a thrust::exclusive_scan through thrust::cuda::par_nosync(pool) of 10^6
// random ints equals the scan through thrust::device, element for element; (b) three cycles of the same requests (reset() between): the
// first may cudaMalloc, the second's scan none (mallocs() unchanged; its reset grew the pool), the third none at all, its reset
// included (the steady state, Task 12's review M-4), and the pool's capacity covers the cycle's demand; (c) a request beyond
// the capacity in a cycle is served (an overflow block) and the next reset grows the pool to the cycle's total.
#undef NDEBUG
#include <core/device_arena.cuh>
#include <core/cuda_check.h>
#ifdef CCCL_VERSION_GREATER_EQUAL_13_0
#include <cccl/thrust/device_vector.h>
#include <cccl/thrust/equal.h>
#include <cccl/thrust/execution_policy.h>
#include <cccl/thrust/scan.h>
#include <cccl/thrust/system/cuda/execution_policy.h>
#else
#include <thrust/device_vector.h>
#include <thrust/equal.h>
#include <thrust/execution_policy.h>
#include <thrust/scan.h>
#include <thrust/system/cuda/execution_policy.h>
#endif
#include <cassert>
#include <cstdio>
#include <random>
#include <vector>

int main() {
    std::mt19937 rng(7);
    std::vector<int> h(1000000);
    for (int& v : h) v = int(rng() % 100);
    thrust::device_vector<int> in(h.begin(), h.end()), a(h.size()), b(h.size());
    cs::DeviceArena pool;
    thrust::exclusive_scan(thrust::device, in.begin(), in.end(), a.begin());
    for (int cycle = 0; cycle < 3; ++cycle) {
        const auto before_reset = pool.mallocs();
        pool.reset();
        const auto before = pool.mallocs();
        thrust::exclusive_scan(thrust::cuda::par_nosync(pool), in.begin(), in.end(), b.begin());
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        assert(thrust::equal(a.begin(), a.end(), b.begin()));
        std::printf("(a, b) cycle %d: %llu cudaMalloc(s) in the scan, %llu in the reset before it, capacity %zu bytes\n", cycle,
                    (unsigned long long)(pool.mallocs() - before), (unsigned long long)(before - before_reset), pool.capacity());
        if (cycle == 0) assert(pool.mallocs() > before);   // cycle 0 allocated through the pool (overflow blocks: the growth comes at the next reset): the steady state below is not vacuous
        if (cycle == 1) assert(pool.capacity() > 0);   // and the reset after it grew the pool
        if (cycle >= 1) assert(pool.mallocs() == before);          // the second cycle's scan fits the grown pool
        if (cycle == 2) assert(pool.mallocs() == before_reset);    // the steady state: neither the reset nor the scan allocates
    }
    pool.reset();
    char* big = pool.allocate(std::ptrdiff_t(pool.capacity() + 4096));   // (c) beyond the capacity: an overflow block
    assert(big != nullptr);
    const std::size_t demand = pool.capacity() + 4096;
    pool.reset();
    assert(pool.capacity() >= demand);
    std::printf("test_device_arena: OK\n");
    return 0;
}
