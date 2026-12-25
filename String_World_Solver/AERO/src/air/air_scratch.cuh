// The air's kept device arrays and its thrust policy (S7 phase 1, spec section 6.0 P1): the helpers that Task 6 wrote in four files
// (walls.cu's AtLeast, boundaries.cu's Zeroed, robin.cu's and components.cu's AssignGrown, walls.cu's and components.cu's ArenaPolicy),
// one definition since Task 7 (the review of Task 6, M-4), and the growth notes of the controller's ruling on the allocation gate
// (2026-10-22): every high-water growth of a kept array is noted (air::NoteGrowth, air_arena.h: its site and bytes logged under
// AIR_DEBUG_LOG=1, counted by the process's tally). A growth of a thrust::device_vector is one cudaMalloc, and one cudaFree when the
// vector held storage before. A device header of air (thrust): Cirrus's .cu files of the air's step include it too (FMParticles.cu,
// FluidEuler.cu); air_arena.h itself stays thrust-free.
#pragma once
#include "air_arena.h"
#include <cstddef>
#include <cuda_runtime.h>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thrust/device_vector.h>
#include <thrust/execution_policy.h>

namespace air {

// the thrust policy of the air's step (S7 A3, P1): the air's stream, the temporaries from the arena, no synchronisation of its own (a
// call that returns a count or a value to the host still reads it back)
inline auto ArenaPolicy() { return thrust::cuda::par_nosync(Arena()); }

// notes a growth of v's storage made inside its scope (any thrust call: resize, assign, insert, reserve), when it ends: the site, the
// new capacity's bytes, and the calls (a cudaMalloc, and a cudaFree when v held storage before)
template <class V>
class GrowthWatch {
public:
    GrowthWatch(const V& v, const char* site) : v_(v), site_(site), capacity_(v.capacity()) {}
    ~GrowthWatch() {
        if (v_.capacity() > capacity_) NoteGrowth(site_, v_.capacity() * sizeof(typename V::value_type), capacity_ > 0 ? 2 : 1);
    }
    GrowthWatch(const GrowthWatch&) = delete;
    GrowthWatch& operator=(const GrowthWatch&) = delete;

private:
    const V& v_;
    const char* site_;
    size_t capacity_;
};

// v's capacity at least n: when it must grow, `reserve` entries (at least n), noted
template <class T>
void Grow(thrust::device_vector<T>& v, size_t n, size_t reserve, const char* site) {
    if (v.capacity() >= n) return;
    GrowthWatch<thrust::device_vector<T>> watch(v, site);
    v.reserve(reserve > n ? reserve : n);
}

// S7 A3, P1: v holds at least n entries (the entries kept or value-initialized: a caller writes what it reads), as a device pointer; a
// growth reserves twice the entries needed, so that an array that grows from step to step reallocates rarely (a high-water growth)
template <class T>
T* AtLeast(thrust::device_vector<T>& v, size_t n, const char* site) {
    Grow(v, n, 2 * n, site);
    if (v.size() < n) v.resize(n);
    return thrust::raw_pointer_cast(v.data());
}

// S7 A3, P1: AtLeast, then every byte of the first n entries set to `byte` on the air's stream (0: zeros; 0xFF: all ones)
template <class T>
T* Zeroed(thrust::device_vector<T>& v, size_t n, int byte, const char* site) {
    T* p = AtLeast(v, n, site);
    if (n > 0 && cudaMemsetAsync(p, byte, n * sizeof(T), cudaStreamPerThread) != cudaSuccess)
        throw std::runtime_error(std::string("air: ") + site + ": the memset of a scratch array");
    return p;
}

// S7 A3, P1: v := [first, last) (a host or device range, the same copy as v.assign or v = ...); a capacity that must grow grows to half
// again the size needed, so that a count creeping up from step to step reallocates now and then, not at each new high water
template <class T, class It>
void AssignGrown(thrust::device_vector<T>& v, It first, It last, const char* site) {
    const size_t n = size_t(std::distance(first, last));
    Grow(v, n, n + n / 2, site);
    v.assign(first, last);
}

// v.resize(n), the same entries; a capacity that must grow grows to half again the size needed (the labelling's arrays, which follow
// the leaf tiles' count)
template <class T>
void ResizeGrown(thrust::device_vector<T>& v, size_t n, const char* site) {
    Grow(v, n, n + n / 2, site);
    v.resize(n);
}

// S7 P1 (the plan's Task 10): v holds at least n entries and is never shrunk, as a device pointer: a growth reserves half again the
// entries needed (noted) and sizes v to its whole capacity, so that the steps that follow resize nothing (a resize that adds entries
// value-initializes them: a fill kernel and a synchronisation, thrust's). The entries mean nothing until a kernel or a copy writes them
template <class T>
T* EnsureSize(thrust::device_vector<T>& v, size_t n, const char* site) {
    if (v.size() < n) {
        Grow(v, n, n + n / 2, site);
        v.resize(v.capacity());
    }
    return thrust::raw_pointer_cast(v.data());
}

}  // namespace air
