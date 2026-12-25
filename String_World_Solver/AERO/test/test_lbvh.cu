// M0 test: LBVHStacklessLite (vendored culbvh) after the implementation-spec 3.2 fixes.
//   (i)   50k random boxes: compute() + self-query vs the built-in ground truth and an explicit
//         CPU brute-force count of unique overlapping pairs (single emission, x < y);
//   (ii)  cross query of 20k boxes against the tree + ground truth;
//   (iii) boxes perturbed in place in the same device buffer, refit(), self/cross query +
//         ground truth, three times;
//   (iv)  timings of compute / refit_structure / refit / self-query / cross-query at 200k and
//         1M boxes (print only, spec 12.3 item 0).
#include <libculbvh/stacklessbvh_lite.cuh>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <random>
#include <vector>

using culbvh::LBVHStacklessLite;
using aabb = LBVHStacklessLite::aabb;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++g_failures;
}

// Boxes with centres uniform in the unit cube and half-sizes in [0.5, 1.5] * radius. With
// radius = 0.5 * N^(-1/3) every box overlaps ~8 others on average.
std::vector<aabb> random_boxes(size_t n, float radius, uint32_t seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> u(0.f, 1.f);
    std::vector<aabb> out(n);
    for (size_t i = 0; i < n; ++i) {
        const float cx = u(rng), cy = u(rng), cz = u(rng);
        const float hx = radius * (0.5f + u(rng)), hy = radius * (0.5f + u(rng)), hz = radius * (0.5f + u(rng));
        out[i].min = make_float3(cx - hx, cy - hy, cz - hz);
        out[i].max = make_float3(cx + hx, cy + hy, cz + hz);
    }
    return out;
}

float box_radius(size_t n) { return 0.5f * std::cbrt(1.f / float(n)); }

unsigned worker_count() {
    return std::max(1u, std::min(std::thread::hardware_concurrency(), 32u));
}

// Explicit O(N^2) count of unique overlapping pairs (i < j), rows interleaved over threads.
size_t brute_force_self_count(const std::vector<aabb>& b) {
    const size_t n = b.size();
    const unsigned nt = worker_count();
    std::vector<size_t> partial(nt, 0);
    std::vector<std::thread> threads;
    for (unsigned t = 0; t < nt; ++t) {
        threads.emplace_back([&, t] {
            size_t c = 0;
            for (size_t i = t; i < n; i += nt)
                for (size_t j = i + 1; j < n; ++j)
                    if (b[i].intersects(b[j])) ++c;
            partial[t] = c;
        });
    }
    for (auto& th : threads) th.join();
    size_t s = 0;
    for (size_t c : partial) s += c;
    return s;
}

size_t brute_force_cross_count(const std::vector<aabb>& a, const std::vector<aabb>& b) {
    const unsigned nt = worker_count();
    std::vector<size_t> partial(nt, 0);
    std::vector<std::thread> threads;
    for (unsigned t = 0; t < nt; ++t) {
        threads.emplace_back([&, t] {
            size_t c = 0;
            for (size_t i = t; i < a.size(); i += nt)
                for (size_t j = 0; j < b.size(); ++j)
                    if (a[i].intersects(b[j])) ++c;
            partial[t] = c;
        });
    }
    for (auto& th : threads) th.join();
    size_t s = 0;
    for (size_t c : partial) s += c;
    return s;
}

__device__ __forceinline__ uint32_t hash_u32(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}
__device__ __forceinline__ float unit_float(uint32_t h) { return float(h & 0xffffffu) * (1.f / 16777216.f); }

// Translate every box by a random offset in [-amp, amp]^3 and rescale it by +-25%, in place.
__global__ void k_perturb(aabb* boxes, int n, float amp, uint32_t seed) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const uint32_t h0 = hash_u32(uint32_t(i) * 2654435761u ^ seed);
    const float dx = (unit_float(hash_u32(h0 + 1)) - 0.5f) * 2.f * amp;
    const float dy = (unit_float(hash_u32(h0 + 2)) - 0.5f) * 2.f * amp;
    const float dz = (unit_float(hash_u32(h0 + 3)) - 0.5f) * 2.f * amp;
    const float grow = 1.f + (unit_float(hash_u32(h0 + 4)) - 0.5f) * 0.5f;
    aabb b = boxes[i];
    const float cx = 0.5f * (b.min.x + b.max.x) + dx, cy = 0.5f * (b.min.y + b.max.y) + dy, cz = 0.5f * (b.min.z + b.max.z) + dz;
    const float hx = 0.5f * (b.max.x - b.min.x) * grow, hy = 0.5f * (b.max.y - b.min.y) * grow, hz = 0.5f * (b.max.z - b.min.z) * grow;
    b.min = make_float3(cx - hx, cy - hy, cz - hz);
    b.max = make_float3(cx + hx, cy + hy, cz + hz);
    boxes[i] = b;
}

struct GpuTimer {
    cudaEvent_t a, b;
    GpuTimer() { cudaEventCreate(&a); cudaEventCreate(&b); }
    ~GpuTimer() { cudaEventDestroy(a); cudaEventDestroy(b); }
    void start() { cudaDeviceSynchronize(); cudaEventRecord(a); }
    float stop_ms() {
        cudaEventRecord(b);
        cudaEventSynchronize(b);
        float ms = 0.f;
        cudaEventElapsedTime(&ms, a, b);
        return ms;
    }
};

bool all_ordered(const int2* d_res, size_t cnt) {
    std::vector<int2> h(cnt);
    if (cnt) cudaMemcpy(h.data(), d_res, cnt * sizeof(int2), cudaMemcpyDeviceToHost);
    for (const int2& p : h)
        if (!(p.x < p.y)) return false;
    return true;
}

void benchmark(size_t n) {
    const float r = box_radius(n);
    auto boxes = random_boxes(n, r, 11u);
    auto other = random_boxes(n, r, 12u);
    thrust::device_vector<aabb> d_boxes(boxes.begin(), boxes.end());
    thrust::device_vector<aabb> d_other(other.begin(), other.end());
    const size_t cap = 32 * n;
    thrust::device_vector<int2> d_res(cap);
    aabb* pb = thrust::raw_pointer_cast(d_boxes.data());
    aabb* po = thrust::raw_pointer_cast(d_other.data());
    int2* pr = thrust::raw_pointer_cast(d_res.data());

    LBVHStacklessLite bvh;
    GpuTimer t;
    t.start();
    bvh.compute(pb, n);
    const float ms_compute_first = t.stop_ms();
    t.start();
    bvh.compute(pb, n);
    const float ms_compute = t.stop_ms();
    t.start();
    bvh.refit_structure();
    const float ms_refit_structure = t.stop_ms();
    k_perturb<<<int((n + 255) / 256), 256>>>(pb, int(n), 0.5f * r, 77u);
    t.start();
    bvh.refit();
    const float ms_refit = t.stop_ms();
    t.start();
    const size_t n_self = bvh.query(pr, cap);
    const float ms_self = t.stop_ms();
    t.start();
    const size_t n_cross = bvh.query(pr, cap, po, n);
    const float ms_cross = t.stop_ms();
    // second query pass, warm
    t.start();
    bvh.query(pr, cap);
    const float ms_self2 = t.stop_ms();
    t.start();
    bvh.query(pr, cap, po, n);
    const float ms_cross2 = t.stop_ms();

    std::printf("  [bench] N = %zu boxes (radius %.4f): self pairs %zu, cross pairs %zu\n", n, r, n_self, n_cross);
    std::printf("  [bench]   compute()         : %8.3f ms (first call incl. allocation %.3f ms)\n", ms_compute, ms_compute_first);
    std::printf("  [bench]   refit_structure() : %8.3f ms\n", ms_refit_structure);
    std::printf("  [bench]   refit()           : %8.3f ms\n", ms_refit);
    std::printf("  [bench]   self-query        : %8.3f ms (second pass %.3f ms)\n", ms_self, ms_self2);
    std::printf("  [bench]   cross-query       : %8.3f ms (second pass %.3f ms, %zu vs %zu)\n", ms_cross, ms_cross2, n, n);
}

} // namespace

int main() {
    // ---------------------------------------------------------------- (i) build + self-query
    const size_t N = 50000;
    const float R = box_radius(N);
    auto boxes = random_boxes(N, R, 1u);
    thrust::device_vector<aabb> d_boxes(boxes.begin(), boxes.end());
    const size_t cap = 64 * N;
    thrust::device_vector<int2> d_res(cap);
    aabb* d_boxes_ptr = thrust::raw_pointer_cast(d_boxes.data());
    int2* d_res_ptr = thrust::raw_pointer_cast(d_res.data());

    LBVHStacklessLite bvh;
    bvh.compute(d_boxes_ptr, N);
    check(cudaDeviceSynchronize() == cudaSuccess, "compute() over 50k boxes");
    check(bvh.num_objects() == N && bvh.size() == N, "num_objects() reports the box count");
    check(bvh.leaf_aabbs() == d_boxes_ptr, "leaf_aabbs() is the caller's box pointer captured at compute()");

    size_t cnt = bvh.query(d_res_ptr, cap);
    check(cnt > 0 && cnt < cap, "self-query produced pairs and fits the result buffer");
    check(bvh.query_compare_ground_truth(d_res_ptr, cnt), "self-query vs built-in ground truth (50k)");
    const size_t cpu_self = brute_force_self_count(boxes);
    std::printf("  self-query pairs: gpu %zu, cpu unique %zu\n", cnt, cpu_self);
    check(cnt == cpu_self, "self-query count == CPU brute-force unique pair count (single emission)");
    check(all_ordered(d_res_ptr, cnt), "every emitted self pair satisfies x < y");

    // ---------------------------------------------------------------- (ii) cross query
    const size_t M = 20000;
    auto other = random_boxes(M, R, 2u);
    thrust::device_vector<aabb> d_other(other.begin(), other.end());
    aabb* d_other_ptr = thrust::raw_pointer_cast(d_other.data());
    size_t cnt2 = bvh.query(d_res_ptr, cap, d_other_ptr, M);
    check(cnt2 > 0 && cnt2 < cap, "cross-query produced pairs and fits the result buffer");
    check(bvh.query_compare_ground_truth(d_res_ptr, cnt2, d_other_ptr, M), "cross-query vs built-in ground truth (20k vs 50k)");
    const size_t cpu_cross = brute_force_cross_count(boxes, other);
    std::printf("  cross-query pairs: gpu %zu, cpu %zu\n", cnt2, cpu_cross);
    check(cnt2 == cpu_cross, "cross-query count == CPU brute-force count");

    // ---------------------------------------------------------------- (iii) in-place perturbation + refit
    for (int round = 0; round < 3; ++round) {
        k_perturb<<<int((N + 255) / 256), 256>>>(d_boxes_ptr, int(N), 2.f * R, 100u + uint32_t(round));
        bvh.refit();
        check(cudaDeviceSynchronize() == cudaSuccess, "refit() after in-place perturbation");
        check(bvh.leaf_aabbs() == d_boxes_ptr, "refit() keeps the caller's box pointer");
        cnt = bvh.query(d_res_ptr, cap);
        check(cnt < cap, "self-query after refit fits the result buffer");
        check(bvh.query_compare_ground_truth(d_res_ptr, cnt), "self-query after refit vs built-in ground truth");
        std::vector<aabb> moved(N);
        cudaMemcpy(moved.data(), d_boxes_ptr, N * sizeof(aabb), cudaMemcpyDeviceToHost);
        const size_t cpu_moved = brute_force_self_count(moved);
        std::printf("  refit round %d: gpu %zu pairs, cpu %zu pairs\n", round, cnt, cpu_moved);
        check(cnt == cpu_moved, "self-query count after refit == CPU brute-force count");
        check(all_ordered(d_res_ptr, cnt), "self pairs after refit satisfy x < y");
        cnt2 = bvh.query(d_res_ptr, cap, d_other_ptr, M);
        check(bvh.query_compare_ground_truth(d_res_ptr, cnt2, d_other_ptr, M), "cross-query after refit vs built-in ground truth");
    }
    // A structural rebuild on the moved boxes must give the same pair set.
    bvh.refit_structure();
    const size_t cnt_rebuilt = bvh.query(d_res_ptr, cap);
    check(cnt_rebuilt == cnt, "refit_structure() after the moves reproduces the refit() pair count");
    check(bvh.query_compare_ground_truth(d_res_ptr, cnt_rebuilt), "self-query after refit_structure() vs built-in ground truth");

    // ---------------------------------------------------------------- (iv) benchmark (print only)
    std::printf("benchmark (RTX class GPU, ms, cudaEvent timing incl. the host readback of the pair count):\n");
    benchmark(200000);
    benchmark(1000000);
    check(cudaDeviceSynchronize() == cudaSuccess, "benchmark ran without CUDA errors");

    std::printf("test_lbvh: %s (%d failures)\n", g_failures ? "FAILED" : "OK", g_failures);
    return g_failures ? 1 : 0;
}
