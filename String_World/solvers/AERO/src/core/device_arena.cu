// device_arena.cu - cs::DeviceArena (S7 section 6.0, P1); see device_arena.cuh. The member functions are active_set.cu's
// DevicePool's of 83a5db6, unchanged but for the counter of cudaMalloc calls.
#include "core/device_arena.cuh"
#include "core/cuda_check.h"
#ifdef CCCL_VERSION_GREATER_EQUAL_13_0
#include <cccl/thrust/device_ptr.h>
#include <cccl/thrust/execution_policy.h>
#include <cccl/thrust/scan.h>
#include <cccl/thrust/system/cuda/execution_policy.h>
#else
#include <thrust/device_ptr.h>
#include <thrust/execution_policy.h>
#include <thrust/scan.h>
#include <thrust/system/cuda/execution_policy.h>
#endif

#include <algorithm>

namespace cs {

void exclusive_scan_ints(DeviceArena* arena, const int* first, const int* last, int* out) {
    const thrust::device_ptr<const int> b(first), e(last);
    const thrust::device_ptr<int> o(out);
    if (arena) thrust::exclusive_scan(thrust::cuda::par_nosync(*arena), b, e, o);
    else thrust::exclusive_scan(thrust::device, b, e, o);
}

char* DeviceArena::allocate(std::ptrdiff_t n) {
    const std::size_t want = (std::size_t(n) + 255) & ~std::size_t(255);
    const std::size_t start = offset_;
    // offset_ counts the cycle's whole demand whether or not a request fits, so that the
    // next reset() sizes the pool to the sum of the requests, not to the largest one.
    offset_ += want;
    high_water_ = std::max(high_water_, offset_);
    if (offset_ <= pool_.capacity()) return pool_.data() + start;
    // Pool exhausted: a one-off block, freed at the next reset (by then the pool has grown).
    char* p = nullptr;
    CS_CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&p), std::max<std::size_t>(want, 1)));
    ++mallocs_;
    note_growth("cs::DeviceArena's overflow block", want, 1);   // S7 P1 (Task 16): the high water, noted (its cudaFree at reset)
    overflow_.push_back(p);
    return p;
}

void DeviceArena::deallocate(char*, std::size_t) {}

void DeviceArena::free_overflow() noexcept {
    for (char* p : overflow_) (void)cudaFree(p);
    if (!overflow_.empty()) note_growth("cs::DeviceArena's overflow blocks freed", 0, int(overflow_.size()));
    overflow_.clear();
}

// ---- S7 P1 (the plan's Task 16): the temporaries' cache ----
namespace {
constexpr std::size_t kCacheSlack = std::size_t(1) << 20;   // a cached block serves a request of at least half its size less 1 MB
}

char* DeviceCache::allocate(std::ptrdiff_t bytes) {
    const std::size_t n = bytes > 0 ? std::size_t(bytes) : std::size_t(1);
    std::size_t best = free_.size();
    for (std::size_t i = 0; i < free_.size(); ++i)   // the smallest cached block of at least n, at most 2 n + 1 MB
        if (free_[i].first >= n && free_[i].first <= 2 * n + kCacheSlack && (best == free_.size() || free_[i].first < free_[best].first))
            best = i;
    if (best < free_.size()) {
        const std::pair<std::size_t, char*> b = free_[best];
        free_.erase(free_.begin() + std::ptrdiff_t(best));
        used_.emplace_back(b.second, b.first);
        return b.second;
    }
    // a high-water growth: the cached free blocks of the size class it outgrew ([n/2, n)) released first, a quarter more allocated
    int calls = 1;
    for (std::size_t i = 0; i < free_.size();) {
        if (free_[i].first >= n / 2 && free_[i].first < n) {
            (void)cudaFree(free_[i].second);
            ++calls;
            free_.erase(free_.begin() + std::ptrdiff_t(i));
        } else {
            ++i;
        }
    }
    const std::size_t grown = n + n / 4;
    char* p = nullptr;
    CS_CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&p), grown));
    note_growth("cs::DeviceCache (the CCD trees' thrust temporaries)", grown, calls);
    used_.emplace_back(p, grown);
    return p;
}

void DeviceCache::deallocate(char* p, std::size_t) {
    for (std::size_t i = 0; i < used_.size(); ++i)
        if (used_[i].first == p) {
            free_.emplace_back(used_[i].second, p);
            used_.erase(used_.begin() + std::ptrdiff_t(i));
            return;
        }
}

DeviceCache& temp_cache() {
    static DeviceCache* c = new DeviceCache;   // never destroyed: the process ends the CUDA context last (air::Arena()'s rule)
    return *c;
}

DeviceArena::~DeviceArena() { free_overflow(); }

void DeviceArena::reset() {
    free_overflow();
    if (high_water_ > pool_.capacity()) {
        pool_.reserve(high_water_ + high_water_ / 4);   // one cudaMalloc (and the old block's cudaFree)
        ++mallocs_;
    }
    offset_ = 0;
}

}  // namespace cs
