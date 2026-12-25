// test_svd3: signed 3x3 SVD (core/svd3.cuh) in double and float, on the host and in a kernel.
//
// Categories: random [-1,1] entries scaled by 10^k (k = -6..6), inverted (det < 0), rank-1,
// rank-2, near-identity, pure rotations, signed permutations (exact and perturbed).
// Checks per matrix: reconstruction, orthogonality, det U = det V = +1, ordering
// S0 >= S1 >= |S2|, sign(S2) = sign(det A), singular values vs Eigen::JacobiSVD, host vs device
// agreement. Ends with a timing line for 1M device SVDs per precision.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/svd3.cuh>
#include <core/typedef.cuh>

#include <Eigen/Dense>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace {

// ------------------------------------------------------------------------------------------
// Tolerances
// ------------------------------------------------------------------------------------------
struct Tol {
    double rec;        // ||A - U S V^T|| / ||A||, floor of the tolerance; the check uses
                       // max(rec, rec_cond * sigma1/sigma2), the error model of svd3.cuh
    double rec_cond;   // 4 x unit roundoff
    double rec_cap;    // cap of the conditioning term (exact rank-1 input stays at ~u)
    double orth;       // ||U^T U - I||, ||V^T V - I||
    double det;        // |det U - 1|, |det V - 1|
    double sv;         // | |S_i| - sigma_i(Eigen) | / sigma_0
    double sign_gate;  // sign(S2) checked only when |S2| > gate * S0
    double hd_S;       // host vs device singular values, relative to S0
    double hd_UV;      // host vs device U, V entries (well-separated spectra only)
    double gap;        // relative spectral gap required for the U/V comparison
};

template <typename T> Tol tolerances();
template <> Tol tolerances<double>()
{
    return {1e-13, 4 * 1.1e-16, 1e-10, 1e-12, 1e-10, 1e-10, 1e-8, 1e-14, 1e-14, 0.1};
}
template <> Tol tolerances<float>() { return {1e-5, 4 * 6.0e-8, 1e-4, 1e-5, 1e-4, 1e-4, 1e-3, 1e-5, 1e-4, 0.1}; }

template <typename T> const char* type_name();
template <> const char* type_name<double>() { return "double"; }
template <> const char* type_name<float>() { return "float"; }

// ------------------------------------------------------------------------------------------
// Input categories (column-major, 9 doubles per matrix)
// ------------------------------------------------------------------------------------------
struct Category {
    std::string name;
    std::vector<double> A;
    std::size_t n() const { return A.size() / 9; }
};

using Rng = std::mt19937_64;

double uniform(Rng& rng, double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); }
double pow10(int k) { return std::pow(10.0, k); }

std::array<double, 9> random_entries(Rng& rng, double scale)
{
    std::array<double, 9> m;
    for (double& x : m) x = uniform(rng, -1.0, 1.0) * scale;
    return m;
}

long double det_ld(const double* m)
{
    const long double m00 = m[0], m10 = m[1], m20 = m[2];
    const long double m01 = m[3], m11 = m[4], m21 = m[5];
    const long double m02 = m[6], m12 = m[7], m22 = m[8];
    return m00 * (m11 * m22 - m12 * m21) - m01 * (m10 * m22 - m12 * m20) + m02 * (m10 * m21 - m11 * m20);
}

void push(Category& c, const std::array<double, 9>& m) { c.A.insert(c.A.end(), m.begin(), m.end()); }

std::array<double, 9> outer(const double a[3], const double b[3])
{
    std::array<double, 9> m;
    for (int col = 0; col < 3; ++col)
        for (int row = 0; row < 3; ++row) m[3 * col + row] = a[row] * b[col];
    return m;
}

std::array<double, 9> rotation(Rng& rng)
{
    std::normal_distribution<double> gauss(0.0, 1.0);
    double ax[3] = {gauss(rng), gauss(rng), gauss(rng)};
    const double len = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
    for (double& v : ax) v /= len;
    const double th = uniform(rng, 0.0, 2.0 * 3.14159265358979323846);
    const double c = std::cos(th), s = std::sin(th), t = 1.0 - c;
    std::array<double, 9> m;
    // column-major Rodrigues
    m[0] = t * ax[0] * ax[0] + c;
    m[1] = t * ax[0] * ax[1] + s * ax[2];
    m[2] = t * ax[0] * ax[2] - s * ax[1];
    m[3] = t * ax[0] * ax[1] - s * ax[2];
    m[4] = t * ax[1] * ax[1] + c;
    m[5] = t * ax[1] * ax[2] + s * ax[0];
    m[6] = t * ax[0] * ax[2] + s * ax[1];
    m[7] = t * ax[1] * ax[2] - s * ax[0];
    m[8] = t * ax[2] * ax[2] + c;
    return m;
}

std::vector<Category> make_categories(Rng& rng, std::size_t n_random, std::size_t n_other)
{
    std::vector<Category> cats;

    {
        Category c{"random x10^k", {}};
        for (std::size_t i = 0; i < n_random; ++i) push(c, random_entries(rng, pow10(int(i % 13) - 6)));
        cats.push_back(std::move(c));
    }
    {
        Category c{"inverted (det<0)", {}};
        while (c.n() < n_other) {
            std::array<double, 9> m = random_entries(rng, pow10(int(c.n() % 13) - 6));
            const long double d = det_ld(m.data());
            if (d == 0) continue;
            if (d > 0)
                for (int r = 0; r < 3; ++r) m[r] = -m[r];
            push(c, m);
        }
        cats.push_back(std::move(c));
    }
    {
        Category c{"rank-1", {}};
        for (std::size_t i = 0; i < n_other; ++i) {
            const double s = pow10(int(i % 13) - 6);
            const double a[3] = {uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1)};
            const double b[3] = {uniform(rng, -1, 1) * s, uniform(rng, -1, 1) * s, uniform(rng, -1, 1) * s};
            push(c, outer(a, b));
        }
        cats.push_back(std::move(c));
    }
    {
        Category c{"rank-2", {}};
        for (std::size_t i = 0; i < n_other; ++i) {
            const double s = pow10(int(i % 13) - 6);
            const double a[3] = {uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1)};
            const double b[3] = {uniform(rng, -1, 1) * s, uniform(rng, -1, 1) * s, uniform(rng, -1, 1) * s};
            const double p[3] = {uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1)};
            const double q[3] = {uniform(rng, -1, 1) * s, uniform(rng, -1, 1) * s, uniform(rng, -1, 1) * s};
            std::array<double, 9> m = outer(a, b);
            const std::array<double, 9> m2 = outer(p, q);
            for (int k = 0; k < 9; ++k) m[k] += m2[k];
            push(c, m);
        }
        cats.push_back(std::move(c));
    }
    {
        Category c{"near-identity", {}};
        for (std::size_t i = 0; i < n_other; ++i) {
            const double eps = pow10(-2 - int(i % 14));  // 1e-2 .. 1e-15
            std::array<double, 9> m = random_entries(rng, eps);
            m[0] += 1.0;
            m[4] += 1.0;
            m[8] += 1.0;
            push(c, m);
        }
        cats.push_back(std::move(c));
    }
    {
        Category c{"pure rotation", {}};
        for (std::size_t i = 0; i < n_other; ++i) {
            std::array<double, 9> m = rotation(rng);
            if (i % 2 == 1) {
                const double s = pow10(int(i % 13) - 6);
                for (double& v : m) v *= s;
            }
            push(c, m);
        }
        cats.push_back(std::move(c));
    }
    {
        Category c{"signed permutation", {}};
        const int perms[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
        for (std::size_t i = 0; i < n_other; ++i) {
            const int* p = perms[i % 6];
            const int signs = int((i / 6) % 8);
            std::array<double, 9> m{};
            for (int col = 0; col < 3; ++col) m[3 * col + p[col]] = ((signs >> col) & 1) ? -1.0 : 1.0;
            const int kind = int((i / 48) % 3);
            if (kind > 0) {
                const std::array<double, 9> e = random_entries(rng, kind == 1 ? 1e-3 : 1e-9);
                for (int k = 0; k < 9; ++k) m[k] += e[k];
            }
            push(c, m);
        }
        cats.push_back(std::move(c));
    }
    return cats;
}

// ------------------------------------------------------------------------------------------
// Checks
// ------------------------------------------------------------------------------------------
struct Stats {
    double max_rec = 0, max_rec_ratio = 0, max_orth = 0, max_det = 0, max_sv = 0, max_hd_S = 0, max_hd_UV = 0;
    std::size_t n_uv_compared = 0;
    std::size_t fails = 0;
};

int g_printed = 0;
void fail(Stats& st, const char* what, const char* cat, const char* where, std::size_t idx, double value)
{
    ++st.fails;
    if (g_printed < 40) {
        std::printf("  FAIL %-9s %-20s #%zu: %s = %.6e\n", where, cat, idx, what, value);
        ++g_printed;
    }
}

double frob(const double* m, int n)
{
    double s = 0;
    for (int i = 0; i < n; ++i) s += m[i] * m[i];
    return std::sqrt(s);
}

// column-major products in double
void mat_mul(const double* a, const double* b, double* m)
{
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r)
            m[3 * c + r] = a[r] * b[3 * c] + a[3 + r] * b[3 * c + 1] + a[6 + r] * b[3 * c + 2];
}
void mat_transpose(const double* a, double* t)
{
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) t[3 * c + r] = a[3 * r + c];
}
double det3(const double* m) { return static_cast<double>(det_ld(m)); }

template <typename T>
void check_one(const double* A, const T* U, const T* S, const T* V, const double* sv_ref, const Tol& tol,
               const char* cat, const char* where, std::size_t idx, Stats& st)
{
    double u[9], v[9], s[3];
    for (int i = 0; i < 9; ++i) {
        u[i] = static_cast<double>(U[i]);
        v[i] = static_cast<double>(V[i]);
    }
    for (int i = 0; i < 3; ++i) s[i] = static_cast<double>(S[i]);

    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(u[i]) || !std::isfinite(v[i]) || (i < 3 && !std::isfinite(s[i]))) {
            fail(st, "non-finite output", cat, where, idx, 0.0);
            return;
        }
    }

    // reconstruction
    double us[9], vt[9], rec[9];
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) us[3 * c + r] = u[3 * c + r] * s[c];
    mat_transpose(v, vt);
    mat_mul(us, vt, rec);
    for (int i = 0; i < 9; ++i) rec[i] -= A[i];
    const double normA = frob(A, 9);
    const double e_rec = normA > 0 ? frob(rec, 9) / normA : frob(rec, 9);
    st.max_rec = std::max(st.max_rec, e_rec);
    // conditioning-aware bound (svd3.cuh error model): u * sigma1/sigma2 for nearly rank-1 input
    const double cond12 = sv_ref[1] > 0 ? sv_ref[0] / sv_ref[1] : 1.0;
    const double rec_tol = std::max(tol.rec, std::min(tol.rec_cond * cond12, tol.rec_cap));
    st.max_rec_ratio = std::max(st.max_rec_ratio, e_rec / rec_tol);
    if (e_rec > rec_tol) fail(st, "reconstruction", cat, where, idx, e_rec);

    // orthogonality
    double ut[9], utu[9], vtv[9];
    mat_transpose(u, ut);
    mat_mul(ut, u, utu);
    mat_mul(vt, v, vtv);
    utu[0] -= 1; utu[4] -= 1; utu[8] -= 1;
    vtv[0] -= 1; vtv[4] -= 1; vtv[8] -= 1;
    const double e_orth = std::max(frob(utu, 9), frob(vtv, 9));
    st.max_orth = std::max(st.max_orth, e_orth);
    if (e_orth > tol.orth) fail(st, "orthogonality", cat, where, idx, e_orth);

    // proper rotations
    const double e_det = std::max(std::fabs(det3(u) - 1.0), std::fabs(det3(v) - 1.0));
    st.max_det = std::max(st.max_det, e_det);
    if (e_det > tol.det) fail(st, "det U/V - 1", cat, where, idx, e_det);

    // ordering
    if (!(S[0] >= S[1]) || !(S[1] >= T(0)) || !(S[1] >= (S[2] < T(0) ? -S[2] : S[2])))
        fail(st, "ordering S0 >= S1 >= |S2|", cat, where, idx, s[2]);

    // sign of S2 = sign of det A (only when S2 is resolvable)
    const long double dA = det_ld(A);
    if (std::fabs(s[2]) > tol.sign_gate * s[0]) {
        if ((s[2] < 0) != (dA < 0)) fail(st, "sign(S2) != sign(det A)", cat, where, idx, s[2]);
    }

    // singular values vs Eigen
    const double scale = sv_ref[0] > 0 ? sv_ref[0] : 1.0;
    double e_sv = 0;
    for (int i = 0; i < 3; ++i) e_sv = std::max(e_sv, std::fabs(std::fabs(s[i]) - sv_ref[i]) / scale);
    st.max_sv = std::max(st.max_sv, e_sv);
    if (e_sv > tol.sv) fail(st, "singular values vs Eigen", cat, where, idx, e_sv);
}

template <typename T>
void compare_host_device(const T* Uh, const T* Sh, const T* Vh, const T* Ud, const T* Sd, const T* Vd,
                         const Tol& tol, const char* cat, std::size_t idx, Stats& st)
{
    const double s0 = static_cast<double>(Sh[0]) > 0 ? static_cast<double>(Sh[0]) : 1.0;
    double e_s = 0;
    for (int i = 0; i < 3; ++i) e_s = std::max(e_s, std::fabs(double(Sh[i]) - double(Sd[i])) / s0);
    st.max_hd_S = std::max(st.max_hd_S, e_s);
    if (e_s > tol.hd_S) fail(st, "host vs device S", cat, "host/dev", idx, e_s);

    const double s1 = Sh[1], s2 = std::fabs(double(Sh[2]));
    const bool separated = (double(Sh[0]) - s1) / s0 >= tol.gap && (s1 - s2) / s0 >= tol.gap;
    if (!separated) return;
    ++st.n_uv_compared;
    double e_uv = 0;
    for (int c = 0; c < 3; ++c) {
        double d = 0;
        for (int r = 0; r < 3; ++r) d += double(Vh[3 * c + r]) * double(Vd[3 * c + r]);
        const double sign = d < 0 ? -1.0 : 1.0;
        for (int r = 0; r < 3; ++r) {
            e_uv = std::max(e_uv, std::fabs(double(Vh[3 * c + r]) - sign * double(Vd[3 * c + r])));
            e_uv = std::max(e_uv, std::fabs(double(Uh[3 * c + r]) - sign * double(Ud[3 * c + r])));
        }
    }
    st.max_hd_UV = std::max(st.max_hd_UV, e_uv);
    if (e_uv > tol.hd_UV) fail(st, "host vs device U/V", cat, "host/dev", idx, e_uv);
}

// ------------------------------------------------------------------------------------------
// Device side
// ------------------------------------------------------------------------------------------
template <typename T>
__global__ void k_svd3(const T* __restrict__ A, T* __restrict__ U, T* __restrict__ S, T* __restrict__ V, int n)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    T a[9], u[9], s[3], v[9];
    for (int k = 0; k < 9; ++k) a[k] = A[9 * i + k];
    cs::svd3(a, u, s, v);
    for (int k = 0; k < 9; ++k) {
        U[9 * i + k] = u[k];
        V[9 * i + k] = v[k];
    }
    for (int k = 0; k < 3; ++k) S[3 * i + k] = s[k];
}

// The struct overloads, exercised on the device through the real3x3 alias.
__global__ void k_svd3_real3x3(const cs::real3x3* __restrict__ A, cs::real3x3* __restrict__ U,
                               cs::real3* __restrict__ S, cs::real3x3* __restrict__ V, int n)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    cs::svd3(A[i], U[i], S[i], V[i]);
}

__global__ void k_polar3_real3x3(const cs::real3x3* __restrict__ A, cs::real3x3* __restrict__ R,
                                 cs::real3x3* __restrict__ S, int n)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    cs::polar3(A[i], R[i], S[i]);
}

template <typename T>
void run_device(const std::vector<T>& A, std::vector<T>& U, std::vector<T>& S, std::vector<T>& V)
{
    const int n = static_cast<int>(A.size() / 9);
    cs::DeviceArray<T> dA(A), dU(A.size()), dS(std::size_t(n) * 3), dV(A.size());
    k_svd3<T><<<(n + 255) / 256, 256>>>(dA.data(), dU.data(), dS.data(), dV.data(), n);
    CS_CUDA_KERNEL_CHECK();
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    dU.download(U);
    dS.download(S);
    dV.download(V);
}

template <typename T>
double time_device(std::size_t n, Rng& rng)
{
    std::vector<T> A(n * 9);
    for (T& x : A) x = static_cast<T>(uniform(rng, -1.0, 1.0));
    cs::DeviceArray<T> dA(A), dU(A.size()), dS(n * 3), dV(A.size());
    const int ni = static_cast<int>(n);
    const unsigned grid = static_cast<unsigned>((n + 255) / 256);
    k_svd3<T><<<grid, 256>>>(dA.data(), dU.data(), dS.data(), dV.data(), ni);  // warm-up
    CS_CUDA_KERNEL_CHECK();
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    cudaEvent_t e0, e1;
    CS_CUDA_CHECK(cudaEventCreate(&e0));
    CS_CUDA_CHECK(cudaEventCreate(&e1));
    const int reps = 5;
    CS_CUDA_CHECK(cudaEventRecord(e0));
    for (int r = 0; r < reps; ++r) k_svd3<T><<<grid, 256>>>(dA.data(), dU.data(), dS.data(), dV.data(), ni);
    CS_CUDA_CHECK(cudaEventRecord(e1));
    CS_CUDA_KERNEL_CHECK();
    CS_CUDA_CHECK(cudaEventSynchronize(e1));
    float ms = 0;
    CS_CUDA_CHECK(cudaEventElapsedTime(&ms, e0, e1));
    CS_CUDA_CHECK(cudaEventDestroy(e0));
    CS_CUDA_CHECK(cudaEventDestroy(e1));
    // sanity: outputs finite
    std::vector<T> S;
    dS.download(S);
    for (T s : S)
        if (!std::isfinite(static_cast<double>(s))) throw std::runtime_error("timing run produced non-finite S");
    return ms / reps;
}

// ------------------------------------------------------------------------------------------
// One precision
// ------------------------------------------------------------------------------------------
template <typename T>
bool run_precision(const std::vector<Category>& cats)
{
    const Tol tol = tolerances<T>();
    std::printf("== svd3<%s> ==\n", type_name<T>());
    std::printf("  %-20s %8s %10s %8s %10s %10s %10s %10s %10s %8s %6s\n", "category", "n", "rec", "rec/tol",
                "orth", "det-1", "sv", "hd_S", "hd_UV", "n_UV", "fails");
    bool ok = true;
    for (const Category& cat : cats) {
        const std::size_t n = cat.n();
        // inputs in T, and the exact double value of those T inputs for the oracle
        std::vector<T> A(n * 9);
        std::vector<double> Ad(n * 9);
        for (std::size_t i = 0; i < n * 9; ++i) {
            A[i] = static_cast<T>(cat.A[i]);
            Ad[i] = static_cast<double>(A[i]);
        }
        // Eigen reference singular values
        std::vector<double> sv_ref(n * 3);
        for (std::size_t i = 0; i < n; ++i) {
            Eigen::Matrix3d M;
            for (int c = 0; c < 3; ++c)
                for (int r = 0; r < 3; ++r) M(r, c) = Ad[9 * i + 3 * c + r];
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(M);
            const Eigen::Vector3d sv = svd.singularValues();
            for (int k = 0; k < 3; ++k) sv_ref[3 * i + k] = sv[k];
        }
        // host
        std::vector<T> Uh(n * 9), Sh(n * 3), Vh(n * 9);
        for (std::size_t i = 0; i < n; ++i) cs::svd3(&A[9 * i], &Uh[9 * i], &Sh[3 * i], &Vh[9 * i]);
        // device
        std::vector<T> Ud, Sd, Vd;
        run_device<T>(A, Ud, Sd, Vd);

        Stats st;
        for (std::size_t i = 0; i < n; ++i) {
            check_one<T>(&Ad[9 * i], &Uh[9 * i], &Sh[3 * i], &Vh[9 * i], &sv_ref[3 * i], tol, cat.name.c_str(), "host", i,
                         st);
            check_one<T>(&Ad[9 * i], &Ud[9 * i], &Sd[3 * i], &Vd[9 * i], &sv_ref[3 * i], tol, cat.name.c_str(), "device",
                         i, st);
            compare_host_device<T>(&Uh[9 * i], &Sh[3 * i], &Vh[9 * i], &Ud[9 * i], &Sd[3 * i], &Vd[9 * i], tol,
                                   cat.name.c_str(), i, st);
        }
        std::printf("  %-20s %8zu %10.2e %8.3f %10.2e %10.2e %10.2e %10.2e %10.2e %8zu %6zu\n", cat.name.c_str(), n,
                    st.max_rec, st.max_rec_ratio, st.max_orth, st.max_det, st.max_sv, st.max_hd_S, st.max_hd_UV,
                    st.n_uv_compared, st.fails);
        if (st.fails) ok = false;
    }
    return ok;
}

double frob9(const cs::real3x3& m)
{
    const cs::real* p = &m.m00;
    double s = 0;
    for (int j = 0; j < 9; ++j) s += double(p[j]) * double(p[j]);
    return std::sqrt(s);
}

// The double3x3/float3x3 (real3x3) overloads and polar3, host and device, on a few matrices.
bool run_struct_overloads(const std::vector<Category>& cats)
{
    using cs::real;
    using cs::real3;
    using cs::real3x3;
    const int n = 512;
    std::vector<real3x3> A(n);
    std::vector<real> Aflat(std::size_t(n) * 9);
    {
        std::size_t k = 0;
        for (const Category& cat : cats)
            for (std::size_t i = 0; i < cat.n() && k < std::size_t(n); i += 97, ++k) {
                real m[9];
                for (int j = 0; j < 9; ++j) {
                    m[j] = static_cast<real>(cat.A[9 * i + j]);
                    Aflat[9 * k + j] = m[j];
                }
                A[k] = real3x3(m);
            }
        if (k < std::size_t(n)) {
            std::printf("  struct overloads: not enough samples (%zu)\n", k);
            return false;
        }
    }
    cs::DeviceArray<real3x3> dA(A), dU(n), dV(n), dR(n), dSs(n);
    cs::DeviceArray<real3> dS(n);
    k_svd3_real3x3<<<(n + 127) / 128, 128>>>(dA.data(), dU.data(), dS.data(), dV.data(), n);
    CS_CUDA_KERNEL_CHECK();
    k_polar3_real3x3<<<(n + 127) / 128, 128>>>(dA.data(), dR.data(), dSs.data(), n);
    CS_CUDA_KERNEL_CHECK();
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    std::vector<real3x3> Ud = dU.download(), Vd = dV.download(), Rd = dR.download(), Ssd = dSs.download();
    std::vector<real3> Sd = dS.download();

    const double tol = sizeof(real) == 8 ? 1e-12 : 1e-4;
    const char* names[] = {"device rec", "device S vs host", "device det U", "device det V", "polar R S = A",
                           "polar R^T R = I", "polar det R", "polar S symmetric", "polar R host vs dev",
                           "polar S host vs dev"};
    double worst[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    bool ok = true;
    for (int i = 0; i < n; ++i) {
        // host struct overload against the host array overload: same code path, same bits
        real3x3 U, V;
        real3 S;
        cs::svd3(A[i], U, S, V);
        real u[9], s[3], v[9];
        cs::svd3(&Aflat[9 * i], u, s, v);
        const real3x3 Ua(u), Va(v);
        const real* pu = &U.m00;
        const real* pv = &V.m00;
        const real* pua = &Ua.m00;
        const real* pva = &Va.m00;
        for (int j = 0; j < 9; ++j)
            if (pu[j] != pua[j] || pv[j] != pva[j]) {
                std::printf("  struct overload #%d: host struct/array results differ bitwise\n", i);
                ok = false;
            }
        if (S.x != s[0] || S.y != s[1] || S.z != s[2]) {
            std::printf("  struct overload #%d: host struct/array singular values differ bitwise\n", i);
            ok = false;
        }

        // device struct overload: a valid signed SVD of A (compared through the reconstruction
        // and the singular values; U/V themselves may differ by rounding paths)
        const double normA = frob9(A[i]);
        const double denom = normA > 0 ? normA : 1.0;
        const real3x3 rec = Ud[i] * scale3x3(Sd[i]) * transpose(Vd[i]);
        double e[10];
        e[0] = frob9(rec - A[i]) / denom;
        e[1] = std::max({std::fabs(double(Sd[i].x) - double(s[0])), std::fabs(double(Sd[i].y) - double(s[1])),
                         std::fabs(double(Sd[i].z) - double(s[2]))}) /
               (s[0] > 0 ? double(s[0]) : 1.0);
        e[2] = std::fabs(double(det(Ud[i])) - 1.0);
        e[3] = std::fabs(double(det(Vd[i])) - 1.0);

        // polar3: R in SO(3), S_sym symmetric, R * S_sym = A, host == device
        real3x3 R, Ss;
        cs::polar3(A[i], R, Ss);
        e[4] = frob9(R * Ss - A[i]) / denom;
        e[5] = frob9(transpose(R) * R - real3x3::identity3x3());
        e[6] = std::fabs(double(det(R)) - 1.0);
        e[7] = frob9(Ss - transpose(Ss)) / denom;
        e[8] = frob9(R - Rd[i]);  // R is a rotation: absolute
        e[9] = frob9(Ss - Ssd[i]) / denom;
        for (int w = 0; w < 10; ++w) {
            worst[w] = std::max(worst[w], e[w]);
            if (e[w] > tol) {
                if (g_printed < 60) {
                    std::printf("  FAIL struct overload #%d: %s = %.3e (S = %.3e %.3e %.3e)\n", i, names[w], e[w],
                                double(s[0]), double(s[1]), double(s[2]));
                    ++g_printed;
                }
                ok = false;
            }
        }
    }
    double worst_all = 0;
    for (int w = 0; w < 10; ++w) {
        std::printf("  %-22s %.2e\n", names[w], worst[w]);
        worst_all = std::max(worst_all, worst[w]);
    }
    std::printf("== struct overloads (real3x3 = %s) on %d matrices: worst error %.2e, %s ==\n",
                sizeof(real) == 8 ? "double3x3" : "float3x3", n, worst_all, ok ? "OK" : "FAIL");
    return ok;
}

}  // namespace

int main()
{
    static_assert(std::is_same<cs::real3x3, double3x3>::value || std::is_same<cs::real3x3, float3x3>::value,
                  "real3x3 must be one of the svd3 overload types");
    try {
        Rng rng(20250902ULL);
        const std::size_t n_random = 100000, n_other = 10000;
        const std::vector<Category> cats = make_categories(rng, n_random, n_other);
        std::size_t total = 0;
        for (const Category& c : cats) total += c.n();
        std::printf("test_svd3: %zu matrices in %zu categories\n", total, cats.size());

        bool ok = true;
        ok &= run_precision<double>(cats);
        ok &= run_precision<float>(cats);
        ok &= run_struct_overloads(cats);

        const std::size_t n_time = 1000000;
        const double ms_d = time_device<double>(n_time, rng);
        const double ms_f = time_device<float>(n_time, rng);
        std::printf("timing: %zu device SVDs  double %.3f ms (%.1f ns/SVD)  float %.3f ms (%.1f ns/SVD)\n", n_time, ms_d,
                    ms_d * 1e6 / double(n_time), ms_f, ms_f * 1e6 / double(n_time));

        if (!ok) {
            std::printf("test_svd3: FAILED\n");
            return 1;
        }
        std::printf("test_svd3: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_svd3: exception: %s\n", e.what());
        return 2;
    }
}
