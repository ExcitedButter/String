// test_reduce: deterministic device reductions (src/linsys/reduce.cu, spec §11.1).
//
// Every reduction is compared against a host reference accumulated in long double over the
// SAME `real` values the device sees, on cancellation-heavy data (magnitudes spread over
// 10^-6 .. 10^6 with random signs, so the exact sum is many orders below the sum of the
// magnitudes). Sizes cover one element, a partial warp, one grid-sized chunk and a size that
// is neither a multiple of the block nor of the chunk. Determinism is checked bitwise.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/typedef.cuh>
#include <linsys/reduce.cuh>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#define CHECK(cond)                                                                            \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            return false;                                                                      \
        }                                                                                      \
    } while (0)

namespace {

using cs::real;
using cs::real3;

const int kSizes[] = {1, 7, 1000, (1 << 20) + 13};

// Cancellation-heavy scalar: sign * mantissa * 10^e, e in [-6, 6].
real gen_scalar(std::mt19937_64& rng)
{
    std::uniform_real_distribution<double> m(-1.0, 1.0);
    std::uniform_int_distribution<int> e(-6, 6);
    return static_cast<real>(m(rng) * std::pow(10.0, e(rng)));
}

std::vector<real> gen_scalars(int n, std::uint64_t seed)
{
    std::mt19937_64 rng(seed);
    std::vector<real> v(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) v[i] = gen_scalar(rng);
    return v;
}

std::vector<real3> gen_vectors(int n, std::uint64_t seed)
{
    std::mt19937_64 rng(seed);
    std::vector<real3> v(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) v[i] = cs::make_real3(gen_scalar(rng), gen_scalar(rng), gen_scalar(rng));
    return v;
}

// |device - reference| against the conditioning of the sum: the device folds at most
// (chunk/256 + 8 + 4 + 8) ~ 50 doubles into any partial, so 1e-12 * sum|term| is a very safe
// bound that still catches an actual ordering or indexing bug.
bool sum_close(double got, long double ref, long double abs_sum, const char* what)
{
    const long double tol = 1e-12L * abs_sum + 1e-300L;
    const long double err = std::fabs(static_cast<long double>(got) - ref);
    if (err > tol) {
        std::fprintf(stderr, "%s: got %.17g, reference %.17Lg, err %.3Lg > tol %.3Lg\n", what, got, ref, err, tol);
        return false;
    }
    return true;
}

bool test_sums()
{
    cs::DeviceArray<double> scratch;
    for (int n : kSizes) {
        const std::vector<real> a = gen_scalars(n, 0x51ED5EEDu + static_cast<unsigned>(n));
        const std::vector<real3> u = gen_vectors(n, 0xA5A5A5A5u + static_cast<unsigned>(n));
        const std::vector<real3> w = gen_vectors(n, 0x5A5A5A5Au + static_cast<unsigned>(n));
        cs::DeviceArray<real> d_a(a);
        cs::DeviceArray<real3> d_u(u), d_w(w);

        long double s = 0.0L, s_abs = 0.0L;
        for (int i = 0; i < n; ++i) {
            s += static_cast<long double>(a[i]);
            s_abs += std::fabs(static_cast<long double>(a[i]));
        }
        CHECK(sum_close(cs::reduce_sum(d_a.data(), n, scratch), s, s_abs, "reduce_sum"));

        long double dot = 0.0L, dot_abs = 0.0L, sq = 0.0L;
        for (int i = 0; i < n; ++i) {
            const long double t = static_cast<long double>(u[i].x) * static_cast<long double>(w[i].x) +
                                  static_cast<long double>(u[i].y) * static_cast<long double>(w[i].y) +
                                  static_cast<long double>(u[i].z) * static_cast<long double>(w[i].z);
            dot += t;
            dot_abs += std::fabs(static_cast<long double>(u[i].x) * static_cast<long double>(w[i].x)) +
                       std::fabs(static_cast<long double>(u[i].y) * static_cast<long double>(w[i].y)) +
                       std::fabs(static_cast<long double>(u[i].z) * static_cast<long double>(w[i].z));
            sq += static_cast<long double>(u[i].x) * static_cast<long double>(u[i].x) +
                  static_cast<long double>(u[i].y) * static_cast<long double>(u[i].y) +
                  static_cast<long double>(u[i].z) * static_cast<long double>(u[i].z);
        }
        CHECK(sum_close(cs::reduce_dot(d_u.data(), d_w.data(), n, scratch), dot, dot_abs, "reduce_dot"));
        CHECK(sum_close(cs::reduce_sum_sq(d_u.data(), n, scratch), sq, sq, "reduce_sum_sq"));

        // A dot product of a vector with itself must equal the sum of squares bitwise: the two
        // loaders produce the same per-element double and the fold order is the same.
        CHECK(cs::reduce_dot(d_u.data(), d_u.data(), n, scratch) == cs::reduce_sum_sq(d_u.data(), n, scratch));
    }
    return true;
}

// max / min / max_abs / max_abs_diff are exact: compare with the host bit for bit.
bool test_extrema()
{
    cs::DeviceArray<double> scratch;
    for (int n : kSizes) {
        const std::vector<real> a = gen_scalars(n, 0xBEEF0001u + static_cast<unsigned>(n));
        std::vector<real> neg(a.size());  // all strictly negative: max must be the least negative
        for (std::size_t i = 0; i < a.size(); ++i) neg[i] = -std::fabs(a[i]) - real(1e-9);
        const std::vector<real3> u = gen_vectors(n, 0xBEEF0002u + static_cast<unsigned>(n));
        const std::vector<real3> w = gen_vectors(n, 0xBEEF0003u + static_cast<unsigned>(n));

        cs::DeviceArray<real> d_a(a), d_neg(neg);
        cs::DeviceArray<real3> d_u(u), d_w(w);

        double hmax = -std::numeric_limits<double>::infinity();
        double hmin = std::numeric_limits<double>::infinity();
        double hnmax = -std::numeric_limits<double>::infinity();
        double hnmin = std::numeric_limits<double>::infinity();
        double habs = 0.0, hdiff = 0.0;
        for (int i = 0; i < n; ++i) {
            hmax = std::fmax(hmax, static_cast<double>(a[i]));
            hmin = std::fmin(hmin, static_cast<double>(a[i]));
            hnmax = std::fmax(hnmax, static_cast<double>(neg[i]));
            hnmin = std::fmin(hnmin, static_cast<double>(neg[i]));
            habs = std::fmax(habs, std::fmax(std::fmax(std::fabs(static_cast<double>(u[i].x)),
                                                       std::fabs(static_cast<double>(u[i].y))),
                                             std::fabs(static_cast<double>(u[i].z))));
            const double dx = static_cast<double>(u[i].x) - static_cast<double>(w[i].x);
            const double dy = static_cast<double>(u[i].y) - static_cast<double>(w[i].y);
            const double dz = static_cast<double>(u[i].z) - static_cast<double>(w[i].z);
            hdiff = std::fmax(hdiff, std::fmax(std::fmax(std::fabs(dx), std::fabs(dy)), std::fabs(dz)));
        }
        CHECK(cs::reduce_max(d_a.data(), n, scratch) == hmax);
        CHECK(cs::reduce_min(d_a.data(), n, scratch) == hmin);
        CHECK(cs::reduce_max(d_neg.data(), n, scratch) == hnmax);
        CHECK(cs::reduce_min(d_neg.data(), n, scratch) == hnmin);
        CHECK(hnmax < 0.0 && hnmin <= hnmax);
        CHECK(cs::reduce_max_abs(d_u.data(), n, scratch) == habs);
        CHECK(cs::reduce_max_abs_diff(d_u.data(), d_w.data(), n, scratch) == hdiff);
        // max_abs_diff(x, x) = 0 and max_abs of a difference is symmetric.
        CHECK(cs::reduce_max_abs_diff(d_u.data(), d_u.data(), n, scratch) == 0.0);
        CHECK(cs::reduce_max_abs_diff(d_w.data(), d_u.data(), n, scratch) == hdiff);
    }
    return true;
}

// Same input, two runs (and two different scratch buffers): bitwise identical results.
bool test_determinism()
{
    for (int n : kSizes) {
        const std::vector<real> a = gen_scalars(n, 0xD37E4u + static_cast<unsigned>(n));
        const std::vector<real3> u = gen_vectors(n, 0xD37E5u + static_cast<unsigned>(n));
        const std::vector<real3> w = gen_vectors(n, 0xD37E6u + static_cast<unsigned>(n));
        cs::DeviceArray<real> d_a(a);
        cs::DeviceArray<real3> d_u(u), d_w(w);

        cs::DeviceArray<double> s1, s2;
        s2.resize(4096);  // a differently sized (and differently placed) scratch
        double first[7], second[7];
        for (int pass = 0; pass < 2; ++pass) {
            double* out = pass == 0 ? first : second;
            cs::DeviceArray<double>& sc = pass == 0 ? s1 : s2;
            out[0] = cs::reduce_sum(d_a.data(), n, sc);
            out[1] = cs::reduce_dot(d_u.data(), d_w.data(), n, sc);
            out[2] = cs::reduce_sum_sq(d_u.data(), n, sc);
            out[3] = cs::reduce_max(d_a.data(), n, sc);
            out[4] = cs::reduce_min(d_a.data(), n, sc);
            out[5] = cs::reduce_max_abs(d_u.data(), n, sc);
            out[6] = cs::reduce_max_abs_diff(d_u.data(), d_w.data(), n, sc);
        }
        CHECK(std::memcmp(first, second, sizeof(first)) == 0);
    }
    return true;
}

bool test_edge_cases()
{
    cs::DeviceArray<double> scratch;
    // Empty input: the identity of the operation.
    CHECK(cs::reduce_sum(nullptr, 0, scratch) == 0.0);
    CHECK(cs::reduce_dot(nullptr, nullptr, 0, scratch) == 0.0);
    CHECK(cs::reduce_sum_sq(nullptr, 0, scratch) == 0.0);
    CHECK(cs::reduce_max(nullptr, 0, scratch) == -std::numeric_limits<double>::infinity());
    CHECK(cs::reduce_min(nullptr, 0, scratch) == std::numeric_limits<double>::infinity());

    // Exact cancellation: +v and -v interleaved sums to exactly zero in any fixed order.
    const int n = 4096;
    std::vector<real> a(n);
    std::mt19937_64 rng(12345);
    for (int i = 0; i < n; i += 2) {
        const real v = gen_scalar(rng);
        a[i] = v;
        a[i + 1] = -v;
    }
    cs::DeviceArray<real> d_a(a);
    CHECK(cs::reduce_sum(d_a.data(), n, scratch) == 0.0);

    // One huge value among tiny ones: the huge one must survive the fold.
    std::vector<real> b(1000, real(1e-30));
    b[777] = real(1e30);
    cs::DeviceArray<real> d_b(b);
    CHECK(cs::reduce_max(d_b.data(), 1000, scratch) == 1e30);
    CHECK(cs::reduce_min(d_b.data(), 1000, scratch) == static_cast<double>(static_cast<real>(1e-30)));
    CHECK(cs::reduce_sum(d_b.data(), 1000, scratch) == 1e30);

    // A scratch that already holds data is reused, not appended to.
    scratch.resize(8);
    scratch.zero();
    CHECK(cs::reduce_sum(d_b.data(), 1000, scratch) == 1e30);
    return true;
}

}  // namespace

int main()
{
    try {
        struct {
            const char* name;
            bool (*fn)();
        } tests[] = {
            {"sums (sum, dot, sum_sq)", test_sums},
            {"extrema (max, min, max_abs, max_abs_diff)", test_extrema},
            {"determinism (bitwise, two runs)", test_determinism},
            {"edge cases", test_edge_cases},
        };
        int failed = 0;
        for (const auto& t : tests) {
            const bool ok = t.fn();
            std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name);
            if (!ok) ++failed;
        }
        if (failed) {
            std::printf("test_reduce: %d test(s) FAILED\n", failed);
            return 1;
        }
        std::printf("test_reduce: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_reduce: exception: %s\n", e.what());
        return 2;
    }
}
