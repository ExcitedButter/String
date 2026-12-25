// M0 test: vendored ACCD (after the implementation-spec 3.2 fixes) vs a brute-force sampled
// oracle. Random PT and EE cases with linear motion in six categories: generic, head-on,
// large mean displacement (where the old l_p bug of vertex_triangle_ccd shows), glancing,
// near-parallel, and starts already inside the minimum separation.
//
// Oracle: theta in [0,1] sampled at 4000 steps with the exact GTE distance; theta* is the first
// sample where d(theta) - xi <= s (d(0) - xi). For a pair that starts separated ACCD must
//   (a) report a hit iff theta* exists (cases whose minimum gap ratio lies within +-5% of s are
//       skipped: the decision is a tie there),
//   (b) return toi <= theta* (conservative),
//   (c) return toi >= theta* - 0.25.
// For a start inside the separation (contract in accd.cuh) the gap is the smallest
// vertex-vertex distance VV: the routine must take the first step (1-s)(VV0-xi)/l_p (> 0), and
// VV(theta) - xi >= s^2 (VV0 - xi) must hold on [0, toi]; VV0 <= xi gives a hit at toi = 0.
// The shared-memory variants must agree with the register variants bitwise.
#include <ccd/accd.cuh>
#include <ccd/distance.cuh>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <thread>
#include <vector>

using cs::real;
using cs::real3;

namespace {

constexpr int kSteps = 4000;
constexpr real kS = static_cast<real>(0.1);
constexpr unsigned kMaxIter = 100;
constexpr int kCasesPerKind = 3000;

enum Kind { PT = 0, EE = 1 };
enum Category { GENERIC = 0, HEAD_ON, LARGE_MEAN, GLANCING, NEAR_PARALLEL, WITHIN_XI, NUM_CATEGORIES };
const char* kCategoryName[NUM_CATEGORIES] = {"generic", "head-on", "large-mean", "glancing", "near-parallel", "within-xi"};

struct Case {
    real3 x0[4];
    real3 x1[4];
    real xi;
    int kind;
    int category;
};

struct Result {
    real toi;
    int hit;
};

__global__ void k_accd(const Case* cases, Result* out_reg, Result* out_smem, int n, real s, unsigned max_iter) {
    extern __shared__ real3 smem[];
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const Case c = cases[i];
    real3* my = smem + threadIdx.x * cs::ACCD::accd_smem_points_per_query;
    real toi_r = 0, toi_s = 0;
    bool hr, hs;
    if (c.kind == PT) {
        hr = cs::ACCD::vertex_triangle_ccd(c.x0[0], c.x0[1], c.x0[2], c.x0[3],
                                           c.x1[0], c.x1[1], c.x1[2], c.x1[3],
                                           toi_r, max_iter, c.xi, s, static_cast<real>(1));
        hs = cs::ACCD::vertex_triangle_ccd_on_smem(c.x0[0], c.x0[1], c.x0[2], c.x0[3],
                                                   c.x1[0], c.x1[1], c.x1[2], c.x1[3],
                                                   toi_s, my, max_iter, c.xi, s, static_cast<real>(1));
    } else {
        hr = cs::ACCD::edge_edge_ccd(c.x0[0], c.x0[1], c.x0[2], c.x0[3],
                                     c.x1[0], c.x1[1], c.x1[2], c.x1[3],
                                     toi_r, max_iter, c.xi, s, static_cast<real>(1));
        hs = cs::ACCD::edge_edge_ccd_on_smem(c.x0[0], c.x0[1], c.x0[2], c.x0[3],
                                             c.x1[0], c.x1[1], c.x1[2], c.x1[3],
                                             toi_s, my, max_iter, c.xi, s, static_cast<real>(1));
    }
    out_reg[i] = Result{toi_r, hr ? 1 : 0};
    out_smem[i] = Result{toi_s, hs ? 1 : 0};
}

// ------------------------------------------------------------------ host helpers
struct Rng {
    std::mt19937_64 g;
    std::uniform_real_distribution<double> u{0.0, 1.0};
    std::normal_distribution<double> nrm{0.0, 1.0};
    explicit Rng(uint64_t seed) : g(seed) {}
    real uni(real a, real b) { return a + (b - a) * static_cast<real>(u(g)); }
    real sign() { return u(g) < 0.5 ? static_cast<real>(-1) : static_cast<real>(1); }
    real3 dir() {
        real3 v;
        do { v = cs::make_real3(static_cast<real>(nrm(g)), static_cast<real>(nrm(g)), static_cast<real>(nrm(g))); } while (length(v) < static_cast<real>(1e-3));
        return v / length(v);
    }
    real3 box(real h) { return cs::make_real3(uni(-h, h), uni(-h, h), uni(-h, h)); }
};

real dist_of(const Case& c, const real3* x) {
    return std::sqrt(c.kind == PT ? cs::vertex_triangle_distance_square(x[0], x[1], x[2], x[3])
                                  : cs::edge_edge_distance_square(x[0], x[1], x[2], x[3]));
}

real min_vv_of(const Case& c, const real3* x) {
    real m = std::numeric_limits<real>::max();
    if (c.kind == PT) {
        for (int j = 1; j < 4; ++j) m = std::min(m, length(x[0] - x[j]));
    } else {
        for (int i = 0; i < 2; ++i)
            for (int j = 2; j < 4; ++j) m = std::min(m, length(x[i] - x[j]));
    }
    return m;
}

// the relative-motion bound exactly as ACCD forms it (mean removed)
real lp_of(const Case& c) {
    real3 d[4];
    real3 mean = cs::make_real3(0, 0, 0);
    for (int v = 0; v < 4; ++v) { d[v] = c.x1[v] - c.x0[v]; mean += d[v]; }
    mean = mean / static_cast<real>(4);
    real l[4];
    for (int v = 0; v < 4; ++v) l[v] = length(d[v] - mean);
    if (c.kind == PT) return l[0] + std::max(std::max(l[1], l[2]), l[3]);
    return std::max(l[0], l[1]) + std::max(l[2], l[3]);
}

void positions_at(const Case& c, real theta, real3* x) {
    for (int v = 0; v < 4; ++v) x[v] = c.x0[v] + theta * (c.x1[v] - c.x0[v]);
}

struct Oracle {
    real g0 = 0;            // true initial gap d(0) - xi
    bool within_xi = false; // g0 <= 0: the fallback regime
    bool hit = false;       // exists theta on the grid with d(theta) - xi <= s g0
    real theta_star = 1;
    real min_ratio = 1e30;  // min over the grid of (d - xi)/g0
    real vv0 = 0;           // smallest vertex-vertex distance at theta = 0
};

Oracle run_oracle(const Case& c, real s) {
    Oracle o;
    o.g0 = dist_of(c, c.x0) - c.xi;
    o.vv0 = min_vv_of(c, c.x0);
    o.within_xi = o.g0 <= static_cast<real>(0);
    if (o.within_xi) return o;
    real3 x[4];
    for (int k = 0; k <= kSteps; ++k) {
        const real theta = static_cast<real>(k) / static_cast<real>(kSteps);
        positions_at(c, theta, x);
        const real gk = dist_of(c, x) - c.xi;
        o.min_ratio = std::min(o.min_ratio, gk / o.g0);
        if (!o.hit && gk <= s * o.g0) {
            o.hit = true;
            o.theta_star = theta;
        }
    }
    return o;
}

// smallest (VV(theta) - xi) / (VV0 - xi) over the grid points with theta <= toi
real min_vv_ratio_upto(const Case& c, real toi, real vv0) {
    real3 x[4];
    real m = std::numeric_limits<real>::max();
    for (int k = 0; k <= kSteps; ++k) {
        const real theta = static_cast<real>(k) / static_cast<real>(kSteps);
        if (theta > toi) break;
        positions_at(c, theta, x);
        m = std::min(m, (min_vv_of(c, x) - c.xi) / (vv0 - c.xi));
    }
    return m;
}

// ------------------------------------------------------------------ case generation
void random_triangle(Rng& r, real3* t) {
    do {
        t[0] = r.box(static_cast<real>(0.5));
        t[1] = t[0] + r.dir() * r.uni(static_cast<real>(0.3), static_cast<real>(1.5));
        t[2] = t[0] + r.dir() * r.uni(static_cast<real>(0.3), static_cast<real>(1.5));
    } while (length(cross(t[1] - t[0], t[2] - t[0])) < static_cast<real>(0.05));
}

real3 tri_interior_point(Rng& r, const real3* t) {
    const real a = r.uni(static_cast<real>(0.1), static_cast<real>(0.8));
    const real b = r.uni(static_cast<real>(0.1), static_cast<real>(0.9) - a);
    return t[0] + a * (t[1] - t[0]) + b * (t[2] - t[0]);
}

real3 tri_normal(const real3* t) { return normalize(cross(t[1] - t[0], t[2] - t[0])); }

// xi strictly below the initial distance (except in the within-xi category)
real pick_xi(Rng& r, real d0) {
    return std::min(r.uni(static_cast<real>(0), static_cast<real>(0.05)), static_cast<real>(0.5) * d0);
}

Case make_pt_case(Rng& r, int category) {
    Case c{};
    c.kind = PT;
    c.category = category;
    real3 t[3];
    random_triangle(r, t);
    const real3 N = tri_normal(t);
    real3 disp[4];
    real3 p;
    const real3 cpt = tri_interior_point(r, t);
    const real sg = r.sign();
    switch (category) {
    case GENERIC:
    case LARGE_MEAN:
    default: {
        p = r.box(static_cast<real>(1.5));
        for (int v = 0; v < 4; ++v) disp[v] = r.dir() * r.uni(0, static_cast<real>(1.5));
        break;
    }
    case HEAD_ON: {
        const real d0 = r.uni(static_cast<real>(0.02), static_cast<real>(0.8));
        p = cpt + sg * d0 * N;
        disp[0] = -sg * N * d0 * r.uni(static_cast<real>(0.3), static_cast<real>(3)) + r.dir() * r.uni(0, static_cast<real>(0.2) * d0);
        for (int v = 1; v < 4; ++v) disp[v] = r.dir() * r.uni(0, static_cast<real>(0.2));
        break;
    }
    case GLANCING: {
        const real d0 = r.uni(static_cast<real>(0.02), static_cast<real>(0.5));
        p = cpt + sg * d0 * N;
        const real3 tdir = normalize(cross(N, r.dir()));
        disp[0] = tdir * r.uni(static_cast<real>(0.5), static_cast<real>(3)) - sg * N * d0 * r.uni(static_cast<real>(-0.5), static_cast<real>(1.2));
        for (int v = 1; v < 4; ++v) disp[v] = r.dir() * r.uni(0, static_cast<real>(0.1));
        break;
    }
    case NEAR_PARALLEL: {   // sliding parallel to the plane at a small height, tiny drift
        const real d0 = r.uni(static_cast<real>(0.02), static_cast<real>(0.3));
        p = cpt + sg * d0 * N;
        const real3 tdir = normalize(cross(N, r.dir()));
        disp[0] = tdir * r.uni(static_cast<real>(0.5), static_cast<real>(3)) - sg * N * d0 * r.uni(static_cast<real>(-0.05), static_cast<real>(0.05));
        for (int v = 1; v < 4; ++v) disp[v] = tdir * r.uni(static_cast<real>(-0.5), static_cast<real>(0.5));
        break;
    }
    case WITHIN_XI: {
        c.xi = r.uni(static_cast<real>(0.02), static_cast<real>(0.1));
        const real d0 = c.xi * r.uni(static_cast<real>(0.1), static_cast<real>(0.9));
        p = cpt + sg * d0 * N;
        disp[0] = r.dir() * r.uni(0, static_cast<real>(1));
        for (int v = 1; v < 4; ++v) disp[v] = r.dir() * r.uni(0, static_cast<real>(0.2));
        break;
    }
    }
    if (category == LARGE_MEAN) {
        // large common translation: mean-removed displacements are unchanged, raw ones are huge
        const real3 T = r.dir() * r.uni(static_cast<real>(50), static_cast<real>(200));
        for (int v = 0; v < 4; ++v) disp[v] += T;
    }
    c.x0[0] = p;
    for (int m = 0; m < 3; ++m) c.x0[1 + m] = t[m];
    for (int v = 0; v < 4; ++v) c.x1[v] = c.x0[v] + disp[v];
    if (category != WITHIN_XI) c.xi = pick_xi(r, dist_of(c, c.x0));
    return c;
}

Case make_ee_case(Rng& r, int category) {
    Case c{};
    c.kind = EE;
    c.category = category;
    real3 a0 = r.box(static_cast<real>(0.5));
    const real La = r.uni(static_cast<real>(0.3), static_cast<real>(1.5));
    const real3 ea = r.dir();
    real3 a1 = a0 + La * ea;
    real3 b0, b1;
    real3 disp[4];
    // a point on a, a perpendicular direction, a distance
    const real u = r.uni(static_cast<real>(0.15), static_cast<real>(0.85));
    const real3 qa = a0 + u * (a1 - a0);
    const real3 n = normalize(cross(ea, r.dir()));
    const real Lb = r.uni(static_cast<real>(0.3), static_cast<real>(1.5));
    real d0 = r.uni(static_cast<real>(0.02), static_cast<real>(0.8));
    real3 eb = r.dir();
    switch (category) {
    case GENERIC:
    case LARGE_MEAN:
    default: {
        b0 = r.box(static_cast<real>(0.7));
        b1 = b0 + Lb * eb;
        for (int v = 0; v < 4; ++v) disp[v] = r.dir() * r.uni(0, static_cast<real>(1.5));
        break;
    }
    case HEAD_ON: {
        while (std::fabs(dot(eb, ea)) > static_cast<real>(0.9)) eb = r.dir();
        const real3 qb = qa + d0 * n;
        b0 = qb - static_cast<real>(0.5) * Lb * eb;
        b1 = qb + static_cast<real>(0.5) * Lb * eb;
        const real3 approach = -n * d0 * r.uni(static_cast<real>(0.3), static_cast<real>(3));
        disp[0] = r.dir() * r.uni(0, static_cast<real>(0.2));
        disp[1] = r.dir() * r.uni(0, static_cast<real>(0.2));
        disp[2] = approach + r.dir() * r.uni(0, static_cast<real>(0.2) * d0);
        disp[3] = approach + r.dir() * r.uni(0, static_cast<real>(0.2) * d0);
        break;
    }
    case GLANCING: {
        while (std::fabs(dot(eb, ea)) > static_cast<real>(0.9)) eb = r.dir();
        const real3 qb = qa + d0 * n;
        b0 = qb - static_cast<real>(0.5) * Lb * eb;
        b1 = qb + static_cast<real>(0.5) * Lb * eb;
        const real3 tdir = (r.u(r.g) < 0.5) ? ea : normalize(cross(n, ea));
        const real3 slide = tdir * r.uni(static_cast<real>(0.5), static_cast<real>(3)) - n * d0 * r.uni(static_cast<real>(-0.5), static_cast<real>(1.2));
        disp[0] = r.dir() * r.uni(0, static_cast<real>(0.1));
        disp[1] = r.dir() * r.uni(0, static_cast<real>(0.1));
        disp[2] = slide + r.dir() * r.uni(0, static_cast<real>(0.1));
        disp[3] = slide + r.dir() * r.uni(0, static_cast<real>(0.1));
        break;
    }
    case NEAR_PARALLEL: {
        const real eps = std::pow(static_cast<real>(10), r.uni(static_cast<real>(-7), static_cast<real>(-2)));
        eb = normalize(ea + eps * r.dir());
        const real3 qb = qa + d0 * n + ea * r.uni(static_cast<real>(-0.5), static_cast<real>(0.5)) * La;
        b0 = qb - static_cast<real>(0.5) * Lb * eb;
        b1 = qb + static_cast<real>(0.5) * Lb * eb;
        const real3 approach = -n * d0 * r.uni(static_cast<real>(0.3), static_cast<real>(3));
        disp[0] = r.dir() * r.uni(0, static_cast<real>(0.1));
        disp[1] = r.dir() * r.uni(0, static_cast<real>(0.1));
        disp[2] = approach + r.dir() * r.uni(0, static_cast<real>(0.1) * d0);
        disp[3] = approach + r.dir() * r.uni(0, static_cast<real>(0.1) * d0);
        break;
    }
    case WITHIN_XI: {
        c.xi = r.uni(static_cast<real>(0.02), static_cast<real>(0.1));
        d0 = c.xi * r.uni(static_cast<real>(0.1), static_cast<real>(0.9));
        while (std::fabs(dot(eb, ea)) > static_cast<real>(0.9)) eb = r.dir();
        const real3 qb = qa + d0 * n;
        b0 = qb - static_cast<real>(0.5) * Lb * eb;
        b1 = qb + static_cast<real>(0.5) * Lb * eb;
        const real3 motion = r.dir() * r.uni(0, static_cast<real>(1));
        disp[0] = r.dir() * r.uni(0, static_cast<real>(0.2));
        disp[1] = r.dir() * r.uni(0, static_cast<real>(0.2));
        disp[2] = motion + r.dir() * r.uni(0, static_cast<real>(0.1));
        disp[3] = motion + r.dir() * r.uni(0, static_cast<real>(0.1));
        break;
    }
    }
    if (category == LARGE_MEAN) {
        const real3 T = r.dir() * r.uni(static_cast<real>(50), static_cast<real>(200));
        for (int v = 0; v < 4; ++v) disp[v] += T;
    }
    c.x0[0] = a0; c.x0[1] = a1; c.x0[2] = b0; c.x0[3] = b1;
    for (int v = 0; v < 4; ++v) c.x1[v] = c.x0[v] + disp[v];
    if (category != WITHIN_XI) c.xi = pick_xi(r, dist_of(c, c.x0));
    return c;
}

template<typename F>
void parallel_for(int n, F&& body) {
    const unsigned nt = std::max(1u, std::min(std::thread::hardware_concurrency(), 32u));
    std::vector<std::thread> th;
    for (unsigned t = 0; t < nt; ++t)
        th.emplace_back([&, t] { for (int i = int(t); i < n; i += int(nt)) body(i); });
    for (auto& x : th) x.join();
}

void print_distribution(std::vector<real> v, const char* label) {
    if (v.empty()) { std::printf("  %s: no samples\n", label); return; }
    std::sort(v.begin(), v.end());
    const auto q = [&](double f) { return v[std::min(v.size() - 1, size_t(f * double(v.size())))]; };
    double mean = 0;
    for (real x : v) mean += double(x);
    mean /= double(v.size());
    std::printf("  %s: n=%zu min=%.5f mean=%.5f p50=%.5f p90=%.5f p99=%.5f max=%.5f\n",
                label, v.size(), double(v.front()), mean, double(q(0.5)), double(q(0.9)), double(q(0.99)), double(v.back()));
    const int bins = 10;
    const double w = 0.25 / bins;
    std::vector<size_t> h(bins + 1, 0);
    for (real x : v) h[std::max(0, std::min(bins, int(double(x) / w)))]++;   // negatives (a (b) violation) land in bin 0
    std::printf("  %s histogram (bin width %.3f): ", label, w);
    for (int b = 0; b <= bins; ++b) std::printf("%zu ", h[b]);
    std::printf("(last bin = >= 0.25)\n");
}

} // namespace

int main() {
    Rng rng(20250901ull);
    std::vector<Case> cases;
    cases.reserve(2 * kCasesPerKind);
    for (int i = 0; i < kCasesPerKind; ++i) cases.push_back(make_pt_case(rng, i % NUM_CATEGORIES));
    for (int i = 0; i < kCasesPerKind; ++i) cases.push_back(make_ee_case(rng, i % NUM_CATEGORIES));
    const int n = int(cases.size());

    // ---------------------------------------------------------------- device ACCD, both variants
    // Two runs: an effectively uncapped one (the semantics of the advancement itself, checked
    // against the oracle) and the production cap of kMaxIter = 100, which may only make the
    // result more conservative (exhaustion returns the accumulated time as a hit).
    Case* d_cases = nullptr;
    Result *d_reg = nullptr, *d_smem = nullptr;
    cudaMalloc(&d_cases, n * sizeof(Case));
    cudaMalloc(&d_reg, n * sizeof(Result));
    cudaMalloc(&d_smem, n * sizeof(Result));
    cudaMemcpy(d_cases, cases.data(), n * sizeof(Case), cudaMemcpyHostToDevice);
    const int block = 64;
    const size_t smem_bytes = block * cs::ACCD::accd_smem_size_per_query;
    std::vector<Result> reg(n), smem(n), reg_capped(n), smem_capped(n);
    for (int run = 0; run < 2; ++run) {
        const unsigned cap = run == 0 ? 100000u : kMaxIter;
        k_accd<<<(n + block - 1) / block, block, smem_bytes>>>(d_cases, d_reg, d_smem, n, kS, cap);
        const cudaError_t err = cudaDeviceSynchronize();
        if (err != cudaSuccess) {
            std::printf("[FAIL] ACCD kernel: %s\n", cudaGetErrorString(err));
            return 1;
        }
        cudaMemcpy((run == 0 ? reg : reg_capped).data(), d_reg, n * sizeof(Result), cudaMemcpyDeviceToHost);
        cudaMemcpy((run == 0 ? smem : smem_capped).data(), d_smem, n * sizeof(Result), cudaMemcpyDeviceToHost);
    }
    cudaFree(d_cases); cudaFree(d_reg); cudaFree(d_smem);

    // ---------------------------------------------------------------- oracle (CPU, exact GTE distances)
    std::vector<Oracle> oracle(n);
    parallel_for(n, [&](int i) { oracle[i] = run_oracle(cases[i], kS); });

    // ---------------------------------------------------------------- checks
    int failures = 0;
    int bitwise_mismatch = 0;
    int bad_range = 0;
    int cap_limited = 0, cap_violations = 0;
    struct Tally { int total = 0, skipped = 0, hits = 0, misses = 0, within = 0, fail_a = 0, fail_b = 0, fail_c = 0, fail_w = 0; };
    Tally tally[2][NUM_CATEGORIES];
    std::vector<real> gap_pt, gap_ee;   // theta* - toi for agreed hits
    std::vector<real> within_ratio;     // min VV gap ratio on [0, toi] for within-xi starts (>= s^2 expected)

    for (int i = 0; i < n; ++i) {
        const Case& c = cases[i];
        const Result& r = reg[i];
        const Oracle& o = oracle[i];
        Tally& t = tally[c.kind][c.category];
        ++t.total;

        if (std::memcmp(&r.toi, &smem[i].toi, sizeof(real)) != 0 || r.hit != smem[i].hit) ++bitwise_mismatch;
        if (std::memcmp(&reg_capped[i].toi, &smem_capped[i].toi, sizeof(real)) != 0 || reg_capped[i].hit != smem_capped[i].hit) ++bitwise_mismatch;
        if (!(r.toi >= 0 && r.toi <= 1) || (r.hit && !(r.toi < 1)) || (!r.hit && r.toi != 1)) ++bad_range;
        // the production cap may only shorten toi / turn a miss into a hit, never the reverse
        {
            const Result& rc = reg_capped[i];
            if (rc.hit != r.hit || rc.toi != r.toi) {
                ++cap_limited;
                if ((r.hit && !rc.hit) || rc.toi > r.toi) ++cap_violations;
            }
        }

        if (o.within_xi) {
            ++t.within;
            bool ok = true;
            if (o.vv0 <= c.xi) {
                ok = r.hit && r.toi == 0;
            } else {
                const real lp = lp_of(c);
                const real first_step = std::min(static_cast<real>(1), (1 - kS) * (o.vv0 - c.xi) / lp);
                if (r.toi < first_step * (1 - static_cast<real>(1e-9))) ok = false;
                const real ratio = min_vv_ratio_upto(c, r.toi, o.vv0);
                within_ratio.push_back(ratio);
                if (ratio < kS * kS * (1 - static_cast<real>(1e-6))) ok = false;
            }
            if (!ok) {
                ++t.fail_w;
                const real lp = lp_of(c);
                std::printf("  within-xi failure: case %d (%s, %s) xi=%.4f d0=%.4f vv0=%.4f lp=%.4f first_step=%.6f ratio=%.4f hit=%d toi=%.6f\n",
                            i, c.kind == PT ? "PT" : "EE", kCategoryName[c.category], double(c.xi), double(o.g0 + c.xi), double(o.vv0), double(lp),
                            double(std::min(static_cast<real>(1), (1 - kS) * (o.vv0 - c.xi) / lp)),
                            double(o.vv0 > c.xi ? min_vv_ratio_upto(c, r.toi, o.vv0) : -1), r.hit, double(r.toi));
            }
            continue;
        }

        if (std::fabs(o.min_ratio - kS) <= static_cast<real>(0.05) * kS) { ++t.skipped; continue; }
        if (o.hit) ++t.hits; else ++t.misses;

        // (a) hit agreement
        if ((r.hit != 0) != o.hit) {
            ++t.fail_a;
            std::printf("  (a) failure: case %d (%s, %s) oracle hit=%d theta*=%.5f min_ratio=%.4f; accd hit=%d toi=%.5f\n",
                        i, c.kind == PT ? "PT" : "EE", kCategoryName[c.category], o.hit, double(o.theta_star), double(o.min_ratio), r.hit, double(r.toi));
            {   // diagnostics: the same routine on the host, and the host gap around the device toi
                real toi_h = 0;
                bool hit_h = c.kind == PT
                    ? cs::ACCD::vertex_triangle_ccd(c.x0[0], c.x0[1], c.x0[2], c.x0[3], c.x1[0], c.x1[1], c.x1[2], c.x1[3], toi_h, 100000u, c.xi, kS, static_cast<real>(1))
                    : cs::ACCD::edge_edge_ccd(c.x0[0], c.x0[1], c.x0[2], c.x0[3], c.x1[0], c.x1[1], c.x1[2], c.x1[3], toi_h, 100000u, c.xi, kS, static_cast<real>(1));
                real3 x[4];
                std::printf("      host accd hit=%d toi=%.6f lp=%.4f g0=%.5f xi=%.5f; host gap ratio at theta = toi + k*0.01:", hit_h, double(toi_h), double(lp_of(c)), double(o.g0), double(c.xi));
                for (int k = 0; k <= 6; ++k) {
                    const real th = std::min(static_cast<real>(1), r.toi + static_cast<real>(0.01) * k);
                    positions_at(c, th, x);
                    std::printf(" %.4f", double((dist_of(c, x) - c.xi) / o.g0));
                }
                std::printf("\n");
            }
            continue;
        }
        if (!o.hit) continue;
        // (b) conservative
        if (r.toi > o.theta_star + static_cast<real>(1e-9)) {
            ++t.fail_b;
            std::printf("  (b) failure: case %d (%s, %s) toi=%.6f > theta*=%.6f\n",
                        i, c.kind == PT ? "PT" : "EE", kCategoryName[c.category], double(r.toi), double(o.theta_star));
        }
        // (c) not grossly over-conservative
        if (r.toi < o.theta_star - static_cast<real>(0.25)) {
            ++t.fail_c;
            std::printf("  (c) failure: case %d (%s, %s) toi=%.6f < theta*=%.6f - 0.25\n",
                        i, c.kind == PT ? "PT" : "EE", kCategoryName[c.category], double(r.toi), double(o.theta_star));
        }
        (c.kind == PT ? gap_pt : gap_ee).push_back(o.theta_star - r.toi);
    }

    // ---------------------------------------------------------------- report
    for (int k = 0; k < 2; ++k) {
        for (int cat = 0; cat < NUM_CATEGORIES; ++cat) {
            const Tally& t = tally[k][cat];
            std::printf("  %s %-13s total %4d  hits %4d  misses %4d  skipped %3d  within-xi %3d  fail a/b/c/w %d/%d/%d/%d\n",
                        k == PT ? "PT" : "EE", kCategoryName[cat], t.total, t.hits, t.misses, t.skipped, t.within,
                        t.fail_a, t.fail_b, t.fail_c, t.fail_w);
            failures += t.fail_a + t.fail_b + t.fail_c + t.fail_w;
        }
    }
    print_distribution(gap_pt, "PT theta* - toi");
    print_distribution(gap_ee, "EE theta* - toi");
    print_distribution(within_ratio, "within-xi min VV gap ratio on [0,toi]");

    const auto check = [&](bool ok, const char* what) {
        std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", what);
        if (!ok) ++failures;
    };
    int tested = 0, agreed = 0;
    for (int k = 0; k < 2; ++k) for (int cat = 0; cat < NUM_CATEGORIES; ++cat) { tested += tally[k][cat].hits + tally[k][cat].misses; agreed += tally[k][cat].hits + tally[k][cat].misses - tally[k][cat].fail_a; }
    int tested_pt = 0, tested_ee = 0;
    for (int cat = 0; cat < NUM_CATEGORIES; ++cat) { tested_pt += tally[PT][cat].hits + tally[PT][cat].misses; tested_ee += tally[EE][cat].hits + tally[EE][cat].misses; }
    std::printf("  oracle-compared separated cases: PT %d, EE %d (of %d generated per kind)\n", tested_pt, tested_ee, kCasesPerKind);
    check(tested_pt >= 2000 && tested_ee >= 2000, "at least 2000 separated cases per kind (PT and EE) reached the oracle comparison");
    check(bitwise_mismatch == 0, "smem variants bitwise identical to register variants (toi and hit, both caps)");
    std::printf("  max_iter = %u limited %d of %d cases (uncapped run needed more iterations)\n", kMaxIter, cap_limited, n);
    check(cap_violations == 0, "max_iter cap only makes the result more conservative (hit kept, toi not larger)");
    check(bad_range == 0, "toi in [0,1], hit => toi < 1, miss => toi == 1");
    int fa = 0, fb = 0, fc = 0, fw = 0;
    for (int k = 0; k < 2; ++k) for (int cat = 0; cat < NUM_CATEGORIES; ++cat) { fa += tally[k][cat].fail_a; fb += tally[k][cat].fail_b; fc += tally[k][cat].fail_c; fw += tally[k][cat].fail_w; }
    check(fa == 0, "(a) hit iff the sampled oracle finds theta* (outside the +-5% tie band)");
    check(fb == 0, "(b) toi <= theta* (conservative)");
    check(fc == 0, "(c) toi >= theta* - 0.25");
    check(fw == 0, "within-xi starts: first step (1-s)(VV0-xi)/l_p taken and VV gap >= s^2 (VV0-xi) on [0,toi]");
    check(!gap_pt.empty() && !gap_ee.empty(), "hit cases present for both PT and EE");

    std::printf("test_accd: %s (%d failures, %d/%d oracle agreements)\n", failures ? "FAILED" : "OK", failures, agreed, tested);
    return failures ? 1 : 0;
}
