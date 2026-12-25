// S7 P1, P4: air::DeviceArena on its own (the plan's Task 6 built it; Task 6's review asked for its unit test, folded into Task 7):
// (a) a request that creeps from 100 MB to 202 MB in 4 KB steps beside a steady 46 MB one: a few growths, each noted in the process's
//     tally, and the cache bounded (a growth releases the cached blocks of the size class it outgrew);
// (b) 20,000 random allocations and releases of blocks from 16 B to 16 MB, up to 40 live: no live block handed out twice (no two live
//     ranges overlap) and none written by another's use (each block's tag bytes intact when it is given back);
// (c) exclusive_scan, stable_sort_by_key and remove_if on thrust::cuda::par_nosync(air::Arena()) on the air's stream, back to back with no
//     synchronisation between them (each reusing the blocks the one before gave back), equal to the CPU's, 100 rounds of 1e3 to 2e6;
// (d) the raw slots: reserve grows a slot outside a capture and moves the epoch, raw within the size keeps the address, release frees it
//     and moves the epoch, and a growth asked inside a capture on the air's capture stream throws std::logic_error.
#undef NDEBUG
#include "air_arena.h"
#include "air_graph.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <thrust/device_vector.h>
#include <thrust/execution_policy.h>
#include <thrust/host_vector.h>
#include <thrust/remove.h>
#include <thrust/scan.h>
#include <thrust/sequence.h>
#include <thrust/sort.h>
#include <vector>

namespace {

void Check(cudaError_t e, const char* what) {
    if (e != cudaSuccess) {
        std::fprintf(stderr, "test_air_arena: %s: %s\n", what, cudaGetErrorString(e));
        assert(false);
    }
}

auto Policy() { return thrust::cuda::par_nosync(air::Arena()).on(cudaStreamPerThread); }   // the air's step's policy, on its stream

unsigned char ReadByte(const char* p) {
    unsigned char b = 0;
    Check(cudaMemcpyAsync(&b, p, 1, cudaMemcpyDeviceToHost, cudaStreamPerThread), "read a tag");
    Check(cudaStreamSynchronize(cudaStreamPerThread), "read a tag");
    return b;
}

struct IsMultipleOf3 {
    __host__ __device__ bool operator()(int v) const { return v % 3 == 0; }
};

}  // namespace

int main() {
    air::DeviceArena& arena = air::Arena();
    const size_t MB = size_t(1) << 20;
    // (a) the creeping request
    {
        const long long growths0 = arena.growths(), tally0 = air::Growths().growths;
        size_t largest = 0;
        for (size_t n = 100 * MB; n <= 202 * MB; n += 4096) {
            char* steady = arena.allocate(std::ptrdiff_t(46 * MB));
            char* creep = arena.allocate(std::ptrdiff_t(n));
            assert(steady != creep);
            arena.deallocate(creep, n);
            arena.deallocate(steady, 46 * MB);
            largest = n;
        }
        const long long growths = arena.growths() - growths0, noted = air::Growths().growths - tally0;
        const double held = double(arena.cached_bytes()) / double(MB);
        std::printf("(a) a request creeping 100 -> %.0f MB beside a steady 46 MB: %lld growths (%lld noted), the cache holds %.1f MB\n",
                    double(largest) / double(MB), growths, noted, held);
        assert(growths >= 2 && growths <= 8 && noted == growths);
        assert(held <= 1.3 * (202.0 + 46.0));   // the largest block of each size with a quarter of headroom, nothing outgrown kept
    }
    // (b) random blocks
    {
        std::mt19937_64 rng(20261022);
        struct Live {
            char* p;
            size_t n;
            unsigned char tag;
        };
        std::vector<Live> live;
        std::map<uintptr_t, uintptr_t> ranges;   // start -> end of every live block's asked range
        long long handed = 0, checked = 0;
        for (int op = 0; op < 20000; ++op) {
            const bool give = live.size() >= 40 || (!live.empty() && rng() % 2 == 0);
            if (!give) {
                const double lg = 4.0 + double(rng() % 10000) / 10000.0 * 20.0;   // 16 B .. 16 MB, log-uniform
                const size_t n = size_t(std::pow(2.0, lg));
                char* p = arena.allocate(std::ptrdiff_t(n));
                const uintptr_t a = uintptr_t(p), b = a + n;
                auto next = ranges.lower_bound(a);
                assert(next == ranges.end() || next->first >= b);                                  // no live block after it overlaps
                assert(next == ranges.begin() || std::prev(next)->second <= a);                     // nor one before it
                ranges[a] = b;
                const unsigned char tag = static_cast<unsigned char>(1 + rng() % 255);
                Check(cudaMemsetAsync(p, tag, 1, cudaStreamPerThread), "tag");
                Check(cudaMemsetAsync(p + n - 1, tag, 1, cudaStreamPerThread), "tag");
                live.push_back({p, n, tag});
                ++handed;
            } else {
                const size_t k = size_t(rng() % live.size());
                const Live l = live[k];
                assert(ReadByte(l.p) == l.tag && ReadByte(l.p + l.n - 1) == l.tag);   // nobody else wrote into it
                ++checked;
                ranges.erase(uintptr_t(l.p));
                arena.deallocate(l.p, l.n);
                live[k] = live.back();
                live.pop_back();
            }
        }
        for (const Live& l : live) arena.deallocate(l.p, l.n);
        std::printf("(b) 20000 random operations: %lld blocks handed out, %lld checked when given back, no live block twice\n", handed, checked);
    }
    // (c) thrust on the arena, unsynchronised reuse
    {
        std::mt19937 rng(7);
        for (int round = 0; round < 100; ++round) {
            const int n = 1000 + int(rng() % 1999000);
            std::vector<int> h(n), keys(n);
            for (int i = 0; i < n; ++i) h[i] = int(rng() % 1000), keys[i] = int(rng() % 97);
            thrust::device_vector<int> d(h.begin(), h.end()), dk(keys.begin(), keys.end()), dv(n), scan(n);
            thrust::sequence(Policy(), dv.begin(), dv.end());
            thrust::exclusive_scan(Policy(), d.begin(), d.end(), scan.begin());
            thrust::stable_sort_by_key(Policy(), dk.begin(), dk.end(), dv.begin());
            const int kept = int(thrust::remove_if(Policy(), d.begin(), d.end(), IsMultipleOf3()) - d.begin());
            // the CPU's
            std::vector<int> scan_h(n), order(n), kept_h(h);
            std::exclusive_scan(h.begin(), h.end(), scan_h.begin(), 0);
            std::iota(order.begin(), order.end(), 0);
            std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return keys[a] < keys[b]; });
            kept_h.erase(std::remove_if(kept_h.begin(), kept_h.end(), [](int v) { return v % 3 == 0; }), kept_h.end());
            const thrust::host_vector<int> s(scan), v(dv), r(d.begin(), d.begin() + kept);
            assert(std::equal(scan_h.begin(), scan_h.end(), s.begin()));
            assert(std::equal(order.begin(), order.end(), v.begin()));
            assert(kept == int(kept_h.size()) && std::equal(kept_h.begin(), kept_h.end(), r.begin()));
        }
        std::printf("(c) 100 rounds of exclusive_scan, stable_sort_by_key and remove_if on the arena: equal to the CPU's\n");
    }
    // (d) the raw slots and the capture guard
    {
        const uint64_t e0 = arena.epoch();
        arena.reserve(1000, 5);
        void* p = arena.raw(500, 5);
        assert(arena.epoch() == e0 + 1 && arena.raw(1000, 5) == p && arena.epoch() == e0 + 1);   // within the size: in place
        arena.reserve(1 << 20, 5);
        assert(arena.epoch() == e0 + 2);
        arena.release(5);
        assert(arena.epoch() == e0 + 3);
        (void)arena.raw(16, 5);
        assert(arena.epoch() == e0 + 4);
        const cudaStream_t s = air::CaptureStream();
        Check(cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal), "begin a capture");
        bool threw = false;
        try {
            arena.reserve(size_t(1) << 22, 6);
        } catch (const std::logic_error&) {
            threw = true;
        }
        (void)arena.raw(16, 5);   // within its size: no growth, nothing thrown inside the capture
        cudaGraph_t g = nullptr;
        Check(cudaStreamEndCapture(s, &g), "end the capture");
        if (g) cudaGraphDestroy(g);
        std::printf("(d) the raw slots: the epoch %llu -> %llu; a growth inside a capture %s\n", (unsigned long long)e0,
                    (unsigned long long)arena.epoch(), threw ? "refused" : "NOT refused");
        assert(threw && arena.epoch() == e0 + 4);
    }
    std::printf("test_air_arena: OK\n");
    return 0;
}
