// S7 phase 2 Task 11: the scene box on the device. (a) 100,000 random boxes (fixed seed; a tenth with coordinates exactly +0.0 or -0.0):
// the device box (sceneBoxKernel) equals thrust::reduce's absorb fold component by component (==: the fold's min and max are exact, only a
// zero's sign may follow the order) - the box's own check, which a one-ulp error fails (the 1024 cells of a code would hide it); the Morton
// codes of mortonKernelDeviceBox (the box read from device memory) equal mortonKernel's from the host box bit for bit, and both equal a
// host computation of mortonOf's statements from the host box (the review of Task 11, Minor 2: the two device launches read the same
// fresh box, so they pin the kernels' arithmetic and the device read, not a stale box); (b) a tree computed, its boxes moved,
// refit_structure(): bounds() equals the host fold of the moved boxes (==) - the case that discriminates refit_structure's device box
// (without root_box_on_device bounds() would return compute()'s unmoved box and the 0.25 shift fails the ==); (c) prepare_other and
// query_other_range_async of 2,000 query boxes against 2,000 tree boxes: the pair set equals a brute-force overlap test's - the pair set
// does not depend on the Morton order, so (c) pins the sort's id pairing and the query path, not the scene box.
#undef NDEBUG
#include "libculbvh/stacklessbvh_lite.cuh"
#include "core/cuda_check.h"
#include <thrust/device_vector.h>
#include <thrust/execution_policy.h>
#include <thrust/reduce.h>
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <set>
#include <utility>
#include <vector>

namespace {
using aabb = culbvh::LBVHStacklessLite::aabb;
struct Absorb {   // the library's fold (stacklessbvh_lite.cu's reduce lambdas)
    __host__ __device__ aabb operator()(const aabb& a, const aabb& b) const { aabb r = a; r.absorb(b); return r; }
};
std::vector<aabb> boxes(std::mt19937& rng, int n, bool zeros) {
    std::uniform_real_distribution<float> c(-1.f, 1.f), w(1e-3f, 5e-2f);
    std::vector<aabb> v(static_cast<size_t>(n));   // (the plan's v(size_t(n)) declares a function: the most vexing parse)
    for (int i = 0; i < n; ++i) {
        const float x = c(rng), y = c(rng), z = c(rng), h = w(rng);
        v[size_t(i)] = aabb(make_float3(x - h, y - h, z - h), make_float3(x + h, y + h, z + h));
        if (zeros && i % 10 == 0) v[size_t(i)].min.x = (i % 20 == 0) ? 0.0f : -0.0f, v[size_t(i)].max.x = h;   // exact zeros of both signs
    }
    return v;
}
bool same(const aabb& a, const aabb& b) {   // == per component (-0 == +0)
    return a.min.x == b.min.x && a.min.y == b.min.y && a.min.z == b.min.z && a.max.x == b.max.x && a.max.y == b.max.y && a.max.z == b.max.z;
}
// mortonOf's statements (stacklessbvh_lite.cu) on the host: the normalised centre times 1024, truncated, clamped to [0, 1023], the code
uint32_t host_morton(const aabb& whole, const aabb& box) {
    const float3 coord = whole.normCoord(box.center()) * 1024.f;
    int3 p = make_int3(int(coord.x), int(coord.y), int(coord.z));
    p.x = std::max(0, std::min(p.x, 1023));
    p.y = std::max(0, std::min(p.y, 1023));
    p.z = std::max(0, std::min(p.z, 1023));
    return culbvh::getMorton(p);
}
}  // namespace

int main() {
    std::mt19937 rng(11);
    {   // (a) the device box and the Morton codes
        const std::vector<aabb> h = boxes(rng, 100000, true);
        thrust::device_vector<aabb> d(h.begin(), h.end()), out(1);
        const aabb ref = thrust::reduce(thrust::device, d.begin(), d.end(), aabb(), Absorb());
        culbvh::LBVHStacklessLite::debug_scene_box(thrust::raw_pointer_cast(d.data()), h.size(), thrust::raw_pointer_cast(out.data()));
        const aabb got = out[0];
        assert(same(got, ref));
        thrust::device_vector<uint32_t> ca(h.size()), cb(h.size());
        culbvh::LBVHStacklessLite::debug_morton_codes(thrust::raw_pointer_cast(d.data()), h.size(), &ref, nullptr, thrust::raw_pointer_cast(ca.data()));
        culbvh::LBVHStacklessLite::debug_morton_codes(thrust::raw_pointer_cast(d.data()), h.size(), nullptr, thrust::raw_pointer_cast(out.data()),
                                                     thrust::raw_pointer_cast(cb.data()));
        const std::vector<uint32_t> a(ca.begin(), ca.end()), b(cb.begin(), cb.end());
        assert(std::memcmp(a.data(), b.data(), a.size() * sizeof(uint32_t)) == 0);
        size_t host_equal = 0;   // the review's Minor 2: the codes against a host computation from the host box
        for (size_t i = 0; i < h.size(); ++i) host_equal += host_morton(ref, h[i]) == b[i] ? 1 : 0;
        assert(host_equal == h.size());
        std::printf("(a) %zu boxes: the box equal, the Morton codes bit for bit (both device forms and the host's computation from the "
                    "host box)\n", h.size());
    }
    {   // (b) refit_structure's root box on the device (discriminates root_box_on_device: the moved boxes' fold, not compute()'s)
        std::vector<aabb> h = boxes(rng, 5000, false);
        thrust::device_vector<aabb> d(h.begin(), h.end());
        culbvh::LBVHStacklessLite tree;
        tree.compute(thrust::raw_pointer_cast(d.data()), h.size());
        for (aabb& b : h) b.min.z += 0.25f, b.max.z += 0.25f;   // moved
        thrust::copy(h.begin(), h.end(), d.begin());
        tree.refit_structure();
        aabb ref;
        for (const aabb& b : h) ref.absorb(b);
        assert(same(tree.bounds(), ref));
        std::printf("(b) refit_structure: the root box the host fold's\n");
    }
    {   // (c) the cross query against a brute force (the sort's id pairing and the query path; the pair set is the box's whatever the order)
        const std::vector<aabb> ht = boxes(rng, 2000, false), hq = boxes(rng, 2000, false);
        thrust::device_vector<aabb> dt(ht.begin(), ht.end()), dq(hq.begin(), hq.end());
        culbvh::LBVHStacklessLite tree;
        tree.compute(thrust::raw_pointer_cast(dt.data()), ht.size());
        tree.prepare_other(thrust::raw_pointer_cast(dq.data()), hq.size());
        const size_t cap = size_t(1) << 22;
        thrust::device_vector<int2> res(cap);
        thrust::device_vector<int> count(1, 0);
        tree.query_other_range_async(thrust::raw_pointer_cast(res.data()), cap, thrust::raw_pointer_cast(dq.data()), 0, hq.size(),
                                     thrust::raw_pointer_cast(count.data()));
        const int n = count[0];
        assert(n >= 0 && size_t(n) < cap);
        std::vector<int2> hr(static_cast<size_t>(n));
        thrust::copy(res.begin(), res.begin() + n, hr.begin());
        std::set<std::pair<int, int>> got, want;
        for (const int2& p : hr) got.insert({p.x, p.y});   // (tree leaf, query object): the query kernel's order (make_int2(node.data, objIdx))
        for (int i = 0; i < int(ht.size()); ++i)
            for (int j = 0; j < int(hq.size()); ++j)
                if (ht[size_t(i)].intersects(hq[size_t(j)])) want.insert({i, j});
        assert(got == want);
        std::printf("(c) %zu pairs, the brute force's\n", want.size());
    }
    std::printf("test_lbvh_device_box: OK\n");
    return 0;
}
