// S7 7.4 (phase 2 Task 2): Anderson acceleration's device parts (src/couple/anderson_device.cuh).
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a) aa_solve_small on the host: a random SPD 3 x 3 Gram (B^T B + 0.1 I of a 3 x 3 random B) and right side: theta equals Eigen's
//     LDLT solution to 1e-12 relative, 3 columns used; the oldest column a multiple of the newest (rank 2): 2 used, theta the newest
//     two's 2 x 2 solution, the oldest's 0; a zero Gram: 0 used, theta 0; a NaN entry: 0 used.
// (b) the device step on a synthetic linear sweep map T(z) = D z + c (n = 3,500 walls, D diagonal in [0.3, 0.9], beta in [0.5, 2] x
//     1e-3), m = 3, eight sweeps from z = 0: each sweep's Gram and dG^T g (AndersonState::gram, the device's sums) against a host sum
//     in long double over the history's columns (the host's replay of the stage, which equals the device's history bit for bit) to
//     1e-12 relative; theta and the mixed (nu, J) against the host's same formulas (aa_solve_small on the host's Gram) to 1e-10; |g|
//     after eight mixed sweeps below the plain iteration's; the whole sequence twice, every z bit for bit. S7 phase 2 Task 11 (Task 2's
//     review M1): every kept sweep's nine sums also bit for bit a host replay of k_aa_solve's fixed order with single roundings
//     (host_gram: the per-thread stride, then the tree), a history of three among them - a change of the summation order fails here.
// (c) the drop rule: a sequence whose |g|_inf grows at the fourth sweep (T switched to D = 1.5 I there): that sweep mixes nothing
//     (d_state()'s mixed 0, count 0) and the fifth sweep's history has one column.
// (d) the first sweep after reset() mixes nothing (have_prev 0 before, count 0 after); *accepted counts the mixed sweeps exactly;
//     init refuses m outside 1-3.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <couple/anderson_device.cuh>
#include <Eigen/Dense>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using couple::AndersonDevice;
using couple::AndersonState;
using couple::kAndersonMaxM;

double rel(double x, double ref, double scale) { return std::fabs(x - ref) / std::max(scale, 1e-300); }

// a compensated (Neumaier) sum of products: the host's reference sums (MSVC's long double is a double, so the plan's "long double"
// sum is this one: its error is about one rounding of the result, far below the device's tree's)
struct Sum {
    double s = 0.0, c = 0.0;
    void add(double x) {
        const double t = s + x;
        c += std::fabs(s) >= std::fabs(x) ? (s - t) + x : (x - t) + s;
        s = t;
    }
    double value() const { return s + c; }
};

// (a)
void test_small_solve() {
    std::mt19937_64 rng(5);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    for (int trial = 0; trial < 20; ++trial) {
        Eigen::Matrix3d B;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) B(r, c) = u(rng);
        const Eigen::Matrix3d G = B.transpose() * B + 0.1 * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d rhs(u(rng), u(rng), u(rng));
        double H[9], b[3], theta[3];
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) H[3 * r + c] = G(r, c);
            b[r] = rhs(r);
        }
        const int used = couple::aa_solve_small(H, b, 3, theta);
        const Eigen::Vector3d ref = G.ldlt().solve(rhs);
        assert(used == 3);
        for (int j = 0; j < 3; ++j) assert(rel(theta[j], ref(j), ref.cwiseAbs().maxCoeff()) <= 1e-12);
    }
    {   // rank 2: the oldest column twice the newest (exact in double): the oldest dropped, the newest two solved
        Eigen::Matrix<double, 50, 3> C;
        for (int i = 0; i < 50; ++i) C(i, 1) = u(rng), C(i, 2) = u(rng);
        C.col(0) = 2.0 * C.col(2);
        Eigen::Matrix<double, 50, 1> g;
        for (int i = 0; i < 50; ++i) g(i) = u(rng);
        double H[9], b[3], theta[3];
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) H[3 * r + c] = C.col(r).dot(C.col(c));
            b[r] = C.col(r).dot(g);
        }
        const int used = couple::aa_solve_small(H, b, 3, theta);
        Eigen::Matrix2d H2;
        H2 << H[4], H[5], H[7], H[8];
        const Eigen::Vector2d ref = H2.ldlt().solve(Eigen::Vector2d(b[1], b[2]));
        std::printf("(a) rank 2: %d columns used, theta %.6g %.6g (the newest two's 2 x 2: %.6g %.6g), theta[2] %g\n", used, theta[0],
                    theta[1], ref(0), ref(1), theta[2]);
        assert(used == 2 && theta[2] == 0.0);
        for (int j = 0; j < 2; ++j) assert(rel(theta[j], ref(j), ref.cwiseAbs().maxCoeff()) <= 1e-12);
    }
    {   // a zero Gram; a NaN on the newest column's diagonal (in every sub-system)
        double H[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0}, b[3] = {1, 2, 3}, theta[3] = {7, 7, 7};
        assert(couple::aa_solve_small(H, b, 3, theta) == 0 && theta[0] == 0 && theta[1] == 0 && theta[2] == 0);
        double Hn[9] = {2, 0.1, 0.2, 0.1, 3, 0.3, 0.2, 0.3, std::numeric_limits<double>::quiet_NaN()};
        assert(couple::aa_solve_small(Hn, b, 3, theta) == 0 && theta[0] == 0 && theta[1] == 0 && theta[2] == 0);
        double bn[3] = {1, 2, std::numeric_limits<double>::quiet_NaN()};   // a NaN right side: no theta is finite
        double Hs[9] = {2, 0.1, 0.2, 0.1, 3, 0.3, 0.2, 0.3, 4};
        assert(couple::aa_solve_small(Hs, bn, 3, theta) == 0);
    }
    std::printf("(a) aa_solve_small: 20 random SPD systems within 1e-12 of Eigen's LDLT; rank 2 drops the oldest column; a zero Gram and "
                "a NaN give 0 columns\n");
}

// Task 2's review M1 (folded into S7 phase 2 Task 11): k_aa_solve's nine sums replayed on the host in its documented fixed order with
// single roundings (__dmul_rn / __dadd_rn: each product and each sum rounded once - the volatile stores keep the host compiler from
// contracting them), for the device's AndersonState::gram to equal bit for bit: thread t of the one block of 256 folds i = t, t + 256,
// ... < 2n into its nine accumulators (acc[pos[a][b]] += dG_a[i] dG_b[i] for a <= b, acc[6 + a] += dG_a[i] g[i], the columns oldest
// first), then the tree s = 128, 64, ..., 1 (sh[t] += sh[t + s] for t < s); the entries of columns beyond c stay 0 as on the device
void host_gram(const std::vector<const std::vector<double>*>& cols, const std::vector<double>& g, int c, double out[9]) {
    constexpr int kB = 256;
    const size_t n2 = g.size();
    const int pos[3][3] = {{0, 1, 2}, {1, 3, 4}, {2, 4, 5}};
    std::vector<double> sh(size_t(9) * kB, 0.0);   // sh[e * kB + t]
    for (int t = 0; t < kB; ++t) {
        double acc[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
        for (size_t i = size_t(t); i < n2; i += kB) {
            double col[3] = {0, 0, 0};
            for (int j = 0; j < c; ++j) col[j] = (*cols[size_t(j)])[i];
            for (int a = 0; a < c; ++a) {
                for (int b = a; b < c; ++b) {
                    volatile double p = col[a] * col[b];
                    volatile double s = acc[pos[a][b]] + p;
                    acc[pos[a][b]] = s;
                }
                volatile double p = col[a] * g[i];
                volatile double s = acc[6 + a] + p;
                acc[6 + a] = s;
            }
        }
        for (int e = 0; e < 9; ++e) sh[size_t(e) * kB + size_t(t)] = acc[e];
    }
    for (int s = kB / 2; s > 0; s >>= 1)
        for (int t = 0; t < s; ++t)
            for (int e = 0; e < 9; ++e) {
                volatile double v = sh[size_t(e) * kB + size_t(t)] + sh[size_t(e) * kB + size_t(t + s)];
                sh[size_t(e) * kB + size_t(t)] = v;
            }
    for (int e = 0; e < 9; ++e) out[e] = sh[size_t(e) * kB];
}

// the host's replay of the history (k_aa_stage's statements in double: the same IEEE operations, so the same bits as the device)
struct HostHistory {
    int m = 3, count = 0, head = 0, have_prev = 0;
    double g_prev_norm = 0.0;
    std::vector<double> f_prev, g_prev;
    std::vector<std::vector<double>> dF, dG;   // m slots
};

// a synthetic sweep map on z = (nu, J / beta): T(z) = D z + c, per entry
struct Map {
    std::vector<double> D, c;
    std::vector<double> apply(const std::vector<double>& z) const {
        std::vector<double> f(z.size());
        for (size_t i = 0; i < z.size(); ++i) f[i] = D[i] * z[i] + c[i];
        return f;
    }
};

double inf_norm(const std::vector<double>& x) {
    double r = 0.0;
    for (double v : x) r = std::max(r, std::fabs(v));
    return r;
}

struct Device {
    int n;
    cs::DeviceArray<double> nu_in, J_in, nu, J, beta;
    cs::DeviceVar<int> accepted;
    explicit Device(int n_) : n(n_) {
        for (cs::DeviceArray<double>* a : {&nu_in, &J_in, &nu, &J, &beta}) a->resize(size_t(n));
        accepted.zero();
    }
};

AndersonState state_of(const AndersonDevice& aa) {
    AndersonState s;
    CS_CUDA_CHECK(cudaMemcpy(&s, aa.d_state(), sizeof(AndersonState), cudaMemcpyDeviceToHost));
    return s;
}

// one sweep through the device: z (the iterate given) -> f = T(z) -> aa.step -> the next iterate (mixed or f), on the host
std::vector<double> device_sweep(AndersonDevice& aa, Device& d, const std::vector<double>& beta, const std::vector<double>& z,
                                 const Map& T) {
    const int n = d.n;
    const std::vector<double> f = T.apply(z);
    std::vector<double> nu_in(static_cast<size_t>(n)), J_in(static_cast<size_t>(n)), nu(static_cast<size_t>(n)), J(static_cast<size_t>(n));
    for (int w = 0; w < n; ++w) {
        nu_in[size_t(w)] = z[size_t(w)], J_in[size_t(w)] = beta[size_t(w)] * z[size_t(n + w)];
        nu[size_t(w)] = f[size_t(w)], J[size_t(w)] = beta[size_t(w)] * f[size_t(n + w)];
    }
    d.nu_in.upload(nu_in), d.J_in.upload(J_in), d.nu.upload(nu), d.J.upload(J);
    aa.step(n, d.nu_in.data(), d.J_in.data(), d.nu.data(), d.J.data(), d.beta.data(), d.accepted.data());
    d.nu.download(nu), d.J.download(J);
    std::vector<double> next(2 * static_cast<size_t>(n));
    for (int w = 0; w < n; ++w) next[size_t(w)] = nu[size_t(w)], next[size_t(n + w)] = J[size_t(w)] / beta[size_t(w)];
    return next;
}

// (b)
void test_device_step() {
    const int n = 3500, n2 = 2 * n, m = 3;
    std::mt19937_64 rng(17);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::vector<double> beta(static_cast<size_t>(n));
    Map T;
    T.D.resize(size_t(n2)), T.c.resize(size_t(n2));
    for (int w = 0; w < n; ++w) beta[size_t(w)] = (0.5 + 1.5 * u01(rng)) * 1e-3;
    for (int i = 0; i < n2; ++i) T.D[size_t(i)] = 0.3 + 0.6 * u01(rng), T.c[size_t(i)] = u01(rng) - 0.5;

    auto run = [&](bool check, std::vector<std::vector<double>>& zs, double& g_last) {
        AndersonDevice aa;
        aa.init(m);
        aa.ensure(size_t(n));
        Device d(n);
        d.beta.upload(beta);
        aa.reset();
        HostHistory hh;
        hh.f_prev.assign(size_t(n2), 0.0), hh.g_prev.assign(size_t(n2), 0.0);
        hh.dF.assign(size_t(m), std::vector<double>(size_t(n2), 0.0)), hh.dG = hh.dF;
        std::vector<double> z(size_t(n2), 0.0);
        double gram_worst = 0.0, theta_worst = 0.0, z_worst = 0.0;
        int mixed = 0, gram_bits = 0, gram_bits3 = 0;   // gram_bits: sweeps whose sums matched the fixed order bit for bit (3: c = 3)
        for (int k = 1; k <= 8; ++k) {
            const std::vector<double> next = device_sweep(aa, d, beta, z, T);
            // the host's replay: the stage (the device's statements: f = (nu, J / beta) of the uploaded output, g = f - z as the
            // device forms it from (nu_in, J_in / beta))
            const std::vector<double> fz = T.apply(z);
            std::vector<double> f(static_cast<size_t>(n2)), g(static_cast<size_t>(n2));
            for (int w = 0; w < n; ++w) {
                const double bw = beta[size_t(w)];
                f[size_t(w)] = fz[size_t(w)];
                f[size_t(n + w)] = (bw * fz[size_t(n + w)]) / bw;
                g[size_t(w)] = f[size_t(w)] - z[size_t(w)];
                g[size_t(n + w)] = f[size_t(n + w)] - (bw * z[size_t(n + w)]) / bw;
            }
            const double gn = inf_norm(g);
            const int slot = hh.count == 0 ? 0 : (hh.head + 1) % m;
            if (hh.have_prev)
                for (int i = 0; i < n2; ++i)
                    hh.dF[size_t(slot)][size_t(i)] = f[size_t(i)] - hh.f_prev[size_t(i)], hh.dG[size_t(slot)][size_t(i)] = g[size_t(i)] - hh.g_prev[size_t(i)];
            hh.f_prev = f, hh.g_prev = g;
            bool keep = false;
            if (!hh.have_prev || gn > hh.g_prev_norm) hh.count = 0, hh.head = 0;
            else hh.head = slot, hh.count = std::min(hh.count + 1, m), keep = true;
            hh.have_prev = 1, hh.g_prev_norm = gn;
            const AndersonState st = state_of(aa);
            assert(st.count == hh.count && st.head == hh.head && st.have_prev == 1);
            {   // the device's history is the host's replay bit for bit: T(z^k), g^k and the staged columns
                std::vector<double> fd(static_cast<size_t>(n2)), gd(static_cast<size_t>(n2)), dFd(static_cast<size_t>(m) * static_cast<size_t>(n2)), dGd(static_cast<size_t>(m) * static_cast<size_t>(n2));
                CS_CUDA_CHECK(cudaMemcpy(fd.data(), aa.d_f_prev(), sizeof(double) * fd.size(), cudaMemcpyDeviceToHost));
                CS_CUDA_CHECK(cudaMemcpy(gd.data(), aa.d_g_prev(), sizeof(double) * gd.size(), cudaMemcpyDeviceToHost));
                CS_CUDA_CHECK(cudaMemcpy(dFd.data(), aa.d_dF(), sizeof(double) * dFd.size(), cudaMemcpyDeviceToHost));
                CS_CUDA_CHECK(cudaMemcpy(dGd.data(), aa.d_dG(), sizeof(double) * dGd.size(), cudaMemcpyDeviceToHost));
                assert(std::memcmp(fd.data(), f.data(), sizeof(double) * f.size()) == 0);
                assert(std::memcmp(gd.data(), g.data(), sizeof(double) * g.size()) == 0);
                for (int j = 0; j < hh.count; ++j) {
                    const int s = (hh.head - hh.count + 1 + j + m) % m;
                    assert(std::memcmp(dFd.data() + size_t(s) * size_t(n2), hh.dF[size_t(s)].data(), sizeof(double) * size_t(n2)) == 0);
                    assert(std::memcmp(dGd.data() + size_t(s) * size_t(n2), hh.dG[size_t(s)].data(), sizeof(double) * size_t(n2)) == 0);
                }
            }
            std::vector<double> want = f;
            if (keep) {
                const int c = hh.count;
                double Hl[3][3] = {}, bl[3] = {};
                std::vector<const std::vector<double>*> cols;
                for (int j = 0; j < c; ++j) cols.push_back(&hh.dG[size_t((hh.head - c + 1 + j + m) % m)]);
                for (int a = 0; a < c; ++a) {
                    for (int b = 0; b < c; ++b) {
                        Sum s;
                        for (int i = 0; i < n2; ++i) s.add((*cols[size_t(a)])[size_t(i)] * (*cols[size_t(b)])[size_t(i)]);
                        Hl[a][b] = s.value();
                    }
                    Sum s;
                    for (int i = 0; i < n2; ++i) s.add((*cols[size_t(a)])[size_t(i)] * g[size_t(i)]);
                    bl[a] = s.value();
                }
                // the device's sums against the host's compensated sums, each relative to its Cauchy-Schwarz scale
                const int pos[3][3] = {{0, 1, 2}, {1, 3, 4}, {2, 4, 5}};
                Sum gs;
                for (double x : g) gs.add(x * x);
                const double gg = gs.value();
                double H[9] = {}, b[3] = {}, theta[3];
                for (int a = 0; a < c; ++a) {
                    for (int bb = 0; bb < c; ++bb) {
                        H[3 * a + bb] = Hl[a][bb];
                        gram_worst = std::max(gram_worst, rel(st.gram[pos[a][bb]], Hl[a][bb], std::sqrt(Hl[a][a] * Hl[bb][bb])));
                    }
                    b[a] = bl[a];
                    gram_worst = std::max(gram_worst, rel(st.gram[6 + a], bl[a], std::sqrt(Hl[a][a] * gg)));
                }
                {   // Task 2's review M1 (S7 phase 2 Task 11): the device's nine sums bit for bit k_aa_solve's fixed order (host_gram)
                    double hg[9];
                    host_gram(cols, g, c, hg);
                    const bool bits = std::memcmp(hg, st.gram, sizeof hg) == 0;
                    if (!bits)
                        std::printf("(b) sweep %d, %d columns: the device's sums DIFFER from the fixed order's (H00 %.17g against %.17g, "
                                    "b0 %.17g against %.17g)\n", k, c, st.gram[0], hg[0], st.gram[6], hg[6]);
                    assert(bits);
                    ++gram_bits;
                    if (c == 3) ++gram_bits3;
                }
                const int used = couple::aa_solve_small(H, b, c, theta);
                assert(used == st.used);
                for (int j = 0; j < used; ++j) theta_worst = std::max(theta_worst, rel(st.theta[j], theta[j], std::max(1.0, std::fabs(theta[j]))));
                for (int j = 0; j < used; ++j) {
                    const std::vector<double>& F = hh.dF[size_t((hh.head - used + 1 + j + m) % m)];
                    for (int i = 0; i < n2; ++i) want[size_t(i)] -= theta[j] * F[size_t(i)];
                }
                mixed += used > 0 ? 1 : 0;
                assert(st.mixed == (used > 0 ? 1 : 0));
            } else {
                assert(st.mixed == 0);
            }
            const double scale = std::max(inf_norm(f), 1e-300);
            for (int i = 0; i < n2; ++i) z_worst = std::max(z_worst, std::fabs(next[size_t(i)] - want[size_t(i)]) / scale);
            z = next;
            zs.push_back(z);
        }
        std::vector<double> g8 = T.apply(z);
        for (int i = 0; i < n2; ++i) g8[size_t(i)] -= z[size_t(i)];
        g_last = inf_norm(g8);
        if (check) {
            std::printf("(b) n = %d walls, m = %d, 8 sweeps of T(z) = D z + c: %d mixed; the device's Gram and dG^T g within %.3e of the "
                        "host's long double sums (tolerance 1e-12); theta within %.3e, the mixed z within %.3e of the host's (tolerance "
                        "1e-10)\n", n, m, mixed, gram_worst, theta_worst, z_worst);
            assert(gram_worst <= 1e-12 && theta_worst <= 1e-10 && z_worst <= 1e-10 && mixed >= 5);
            assert(d.accepted.get() == mixed);
            std::printf("(b) Task 2's review M1: the device's Gram and dG^T g bit for bit k_aa_solve's fixed order (single roundings) on %d "
                        "sweeps, %d of them with a history of three\n", gram_bits, gram_bits3);
            assert(gram_bits3 >= 1);
        }
    };
    std::vector<std::vector<double>> z1, z2;
    double g_aa = 0.0, g_aa2 = 0.0;
    run(true, z1, g_aa);
    run(false, z2, g_aa2);
    assert(z1.size() == z2.size());
    for (size_t k = 0; k < z1.size(); ++k) assert(std::memcmp(z1[k].data(), z2[k].data(), sizeof(double) * z1[k].size()) == 0);
    // the plain iteration's |g| after eight sweeps from z = 0
    std::vector<double> z(size_t(n2), 0.0);
    for (int k = 0; k < 8; ++k) z = T.apply(z);
    std::vector<double> g = T.apply(z);
    for (int i = 0; i < n2; ++i) g[size_t(i)] -= z[size_t(i)];
    const double g_plain = inf_norm(g);
    std::printf("(b) |g|_inf after 8 sweeps: %.3e mixed against %.3e plain; the sequence twice: every z bit for bit\n", g_aa, g_plain);
    assert(g_aa < g_plain);
}

// (c) the drop rule (P2-RC2): T switched to D = 1.5 I at the fourth sweep
void test_drop_rule() {
    const int n = 1000, n2 = 2 * n, m = 3;
    std::mt19937_64 rng(23);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::vector<double> beta(static_cast<size_t>(n));
    for (int w = 0; w < n; ++w) beta[size_t(w)] = (0.5 + 1.5 * u01(rng)) * 1e-3;
    Map T, T15;
    T.D.resize(size_t(n2)), T.c.resize(size_t(n2));
    for (int i = 0; i < n2; ++i) T.D[size_t(i)] = 0.3 + 0.6 * u01(rng), T.c[size_t(i)] = 0.5 + 0.5 * u01(rng);
    T15.D.assign(size_t(n2), 1.5), T15.c = T.c;
    AndersonDevice aa;
    aa.init(m);
    aa.ensure(size_t(n));
    Device d(n);
    d.beta.upload(beta);
    aa.reset();
    std::vector<double> z(size_t(n2), 0.0);
    double g_prev = 0.0;
    for (int k = 1; k <= 5; ++k) {
        const Map& Tk = k == 4 ? T15 : T;
        std::vector<double> g = Tk.apply(z);
        for (int i = 0; i < n2; ++i) g[size_t(i)] -= z[size_t(i)];
        z = device_sweep(aa, d, beta, z, Tk);
        const AndersonState st = state_of(aa);
        std::printf("(c) sweep %d%s: |g|_inf %.4e (the previous sweep's %.4e): count %d, mixed %d, used %d\n", k,
                    k == 4 ? " (D = 1.5 I)" : "", inf_norm(g), g_prev, st.count, st.mixed, st.used);
        if (k == 4) assert(inf_norm(g) > g_prev && st.mixed == 0 && st.count == 0);
        if (k == 5) assert(inf_norm(g) <= g_prev && st.count == 1);
        g_prev = inf_norm(g);
    }
}

// (d)
void test_reset_and_count() {
    bool threw = false;
    try {
        AndersonDevice bad;
        bad.init(4);
    } catch (const std::invalid_argument& e) {
        threw = std::string(e.what()) == "AndersonDevice: m must be 1, 2 or 3";
    }
    assert(threw);
    const int n = 300, n2 = 2 * n, m = 2;
    std::mt19937_64 rng(29);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::vector<double> beta(static_cast<size_t>(n));
    for (int w = 0; w < n; ++w) beta[size_t(w)] = (0.5 + 1.5 * u01(rng)) * 1e-3;
    Map T;
    T.D.resize(size_t(n2)), T.c.resize(size_t(n2));
    for (int i = 0; i < n2; ++i) T.D[size_t(i)] = 0.3 + 0.6 * u01(rng), T.c[size_t(i)] = u01(rng) - 0.5;
    AndersonDevice aa;
    aa.init(m);
    aa.ensure(size_t(n));
    Device d(n);
    d.beta.upload(beta);
    int mixed = 0;
    for (int attempt = 0; attempt < 3; ++attempt) {   // three attempts of five sweeps, the history restarted at each
        aa.reset();
        std::vector<double> z(size_t(n2), 0.0);
        for (int k = 1; k <= 5; ++k) {
            const AndersonState before = state_of(aa);
            if (k == 1) assert(before.have_prev == 0 && before.count == 0 && before.m == m);
            z = device_sweep(aa, d, beta, z, T);
            const AndersonState st = state_of(aa);
            if (k == 1) assert(st.count == 0 && st.mixed == 0 && st.have_prev == 1);
            mixed += st.mixed;
        }
    }
    std::printf("(d) after reset() the first sweep mixes nothing; *accepted %d = the mixed sweeps counted %d\n", d.accepted.get(), mixed);
    assert(mixed > 0 && d.accepted.get() == mixed);
}

}  // namespace

int main() {
    try {
        test_small_solve();
        test_device_step();
        test_drop_rule();
        test_reset_and_count();
        std::printf("test_couple_anderson: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_couple_anderson: exception: %s\n", e.what());
        return 1;
    }
}
