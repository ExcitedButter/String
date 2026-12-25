// S7 phase 2 Task 6, Step 1 (spec 7.2: "SpSV's capture once its buffer exists is verified by the plan's first factor task"): cuSPARSE's
// generic SpSV on an Eigen Cholesky factor, CSR, double, CUSPARSE_SPSV_ALG_DEFAULT, on a blocking stream. The system: a 60 x 50 grid of
// vertices with the 9-point stencil's pairs, 3 unknowns each (9,000 rows), A = I3 (x) (4 I + graph Laplacian) + a symmetric perturbation
// of 1e-3 (fixed seed); L by SimplicialLLT<Upper, NaturalOrdering> after a permutation (AMD, then the test's own nested dissection).
// (a) y = U^-1 L^-1 b (L in CSR, U = L^T in CSR from Eigen's arrays) against Eigen's host solve: max |dy| / max |y| <= 1e-12.
// (b) the two solves captured into a graph (cudaStreamBeginCapture on the stream; instantiate; three launches): y bit for bit (a).
// (c) the two solves inside a conditional WHILE node's body (the body: both solves in place on y, then a counter kernel setting the
//     condition, 5 passes; the node built as newton_device.cu:249-286 builds its own): y bit for bit 5 direct applications; a refusal at
//     capture or instantiation recorded ("while_body": false), not thrown.
// (d) cusparseSpSV_updateMatrix with A's values doubled (L scaled by sqrt 2) on both descriptors, then (b)'s graph replayed without a
//     re-capture: "update_without_recapture" true when y equals the direct solve with the new values bit for bit, false otherwise; then
//     re-captured: equal (required).
// (e) the bits run to run: 100 direct solves of the same b equal bit for bit; a second, independent analysis (new descriptors and
//     buffers) gives the same bits: "deterministic".
// (f) the times (events, the median of 200): each solve, L and U, for both orderings; the transposed SpSV on U (op TRANSPOSE) in place
//     of the explicit L; the analysis' and the buffer's sizes. Everything into output/test/s7_spsv_capture.json.
// The test fails only on (a), (b) and (d)'s re-capture; it records (c), (d)'s first answer, (e) and (f). The new values of (d) live in
// a second pair of value buffers (the device factor's double buffering, P2-RA10), so that the replay can only see them through the
// descriptors' update; the direct solve after the update is checked against the old y / 2 (to 1e-12) to show it used them.
#undef NDEBUG
#include <core/cuda_check.h>
#include <cuda_runtime.h>
#include <cusparse.h>
#include <Eigen/OrderingMethods>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <random>
#include <string>
#include <vector>

namespace {

using SpMat = Eigen::SparseMatrix<double, Eigen::ColMajor, int>;

// Eigen's L as it lies (column-major, each column's diagonal first, its rows ascending), through a derived class
template <class Ordering>
struct LltOf : Eigen::SimplicialLLT<SpMat, Eigen::Upper, Ordering> {
    const SpMat& factor() const { return this->m_matrix; }
    long long nnz_L() const { return this->m_matrix.outerIndexPtr()[this->m_matrix.cols()]; }
};

#define SP_CHECK(expr)                                                                                                      \
    do {                                                                                                                    \
        const cusparseStatus_t sp_st_ = (expr);                                                                             \
        if (sp_st_ != CUSPARSE_STATUS_SUCCESS) {                                                                            \
            std::fprintf(stderr, "cuSPARSE error %s in '%s' at %s:%d\n", cusparseGetErrorName(sp_st_), #expr, __FILE__,      \
                         __LINE__);                                                                                         \
            std::exit(1);                                                                                                   \
        }                                                                                                                   \
    } while (0)

constexpr int kNx = 60, kNy = 50, kNv = kNx * kNy, kN = 3 * kNv;

// A in the original numbering, both triangles: I3 (x) (4 I + L_graph) over the 9-point stencil, plus a symmetric perturbation of
// 1e-3 on every scalar entry of the blocks (fixed seed; the upper triangle drawn in a fixed order and mirrored)
SpMat make_system() {
    std::vector<Eigen::Triplet<double>> t;
    std::mt19937_64 rng(0x5D5Cu);
    std::uniform_real_distribution<double> u(-1e-3, 1e-3);
    for (int v = 0; v < kNv; ++v) {
        const int iv = v % kNx, jv = v / kNx;
        std::vector<int> nb;
        for (int dj = -1; dj <= 1; ++dj)
            for (int di = -1; di <= 1; ++di) {
                const int i = iv + di, j = jv + dj;
                if ((di || dj) && i >= 0 && i < kNx && j >= 0 && j < kNy) nb.push_back(i + kNx * j);
            }
        std::vector<int> cols = nb;
        cols.push_back(v);
        std::sort(cols.begin(), cols.end());
        for (int w : cols) {
            if (w < v) continue;   // the upper vertex pairs; mirrored below
            const double base = w == v ? 4.0 + double(nb.size()) : -1.0;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) {
                    const int r = 3 * v + a, c = 3 * w + b;
                    if (r > c) continue;   // the diagonal block's lower half: its mirror
                    const double val = (a == b ? base : 0.0) + u(rng);
                    t.emplace_back(r, c, val);
                    if (r != c) t.emplace_back(c, r, val);
                }
        }
    }
    SpMat A(kN, kN);
    A.setFromTriplets(t.begin(), t.end());
    A.makeCompressed();
    return A;
}

// The test's own nested dissection of the grid (geometric): split the longer side at its middle line (one line separates under the
// 9-point stencil), the two halves first, the line last; a part of <= 16 vertices ordered by id. Expanded to the scalars.
void nd_grid(int i0, int i1, int j0, int j1, std::vector<int>& order) {
    const int w = i1 - i0, h = j1 - j0;
    if (w <= 0 || h <= 0) return;
    if (w * h <= 16) {
        for (int j = j0; j < j1; ++j)
            for (int i = i0; i < i1; ++i) order.push_back(i + kNx * j);
        return;
    }
    if (w >= h) {
        const int m = (i0 + i1) / 2;
        nd_grid(i0, m, j0, j1, order);
        nd_grid(m + 1, i1, j0, j1, order);
        for (int j = j0; j < j1; ++j) order.push_back(m + kNx * j);
    } else {
        const int m = (j0 + j1) / 2;
        nd_grid(i0, i1, j0, m, order);
        nd_grid(i0, i1, m + 1, j1, order);
        for (int i = i0; i < i1; ++i) order.push_back(i + kNx * m);
    }
}

std::vector<int> scalar_perm_from_vertices(const std::vector<int>& vorder) {
    std::vector<int> perm;
    perm.reserve(3 * vorder.size());
    for (int v : vorder)
        for (int a = 0; a < 3; ++a) perm.push_back(3 * v + a);
    return perm;
}

// P A P^T's upper triangle: entry (i, j) of A at (min(p_i, p_j), max(p_i, p_j)), p the inverse of perm (perm[k]: the original index
// at position k)
SpMat permuted_upper(const SpMat& A, const std::vector<int>& perm) {
    std::vector<int> p(perm.size());
    for (size_t k = 0; k < perm.size(); ++k) p[size_t(perm[k])] = int(k);
    std::vector<Eigen::Triplet<double>> t;
    for (int c = 0; c < A.outerSize(); ++c)
        for (SpMat::InnerIterator it(A, c); it; ++it)
            if (p[size_t(it.row())] <= p[size_t(c)]) t.emplace_back(p[size_t(it.row())], p[size_t(c)], it.value());
    SpMat B(A.rows(), A.cols());
    B.setFromTriplets(t.begin(), t.end());
    B.makeCompressed();
    return B;
}

__global__ void k_copy(int n, const double* __restrict__ src, double* __restrict__ dst) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) dst[i] = src[i];
}
__global__ void k_while_start(int* counter, cudaGraphConditionalHandle h) {
    *counter = 0;
    cudaGraphSetConditional(h, 1u);
}
__global__ void k_while_count(int* counter, int passes, cudaGraphConditionalHandle h) {
    const int c = ++*counter;
    cudaGraphSetConditional(h, c < passes ? 1u : 0u);
}

template <class T>
T* dalloc(size_t n) {
    T* p = nullptr;
    CS_CUDA_CHECK(cudaMalloc(&p, sizeof(T) * (n ? n : 1)));
    return p;
}
template <class T>
void up(T* d, const std::vector<T>& h) {
    CS_CUDA_CHECK(cudaMemcpy(d, h.data(), sizeof(T) * h.size(), cudaMemcpyHostToDevice));
}
template <class T>
std::vector<T> down(const T* d, size_t n) {
    std::vector<T> h(n);
    CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(T) * n, cudaMemcpyDeviceToHost));
    return h;
}
bool same_bits(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), sizeof(double) * a.size()) == 0;
}
double rel_inf(const std::vector<double>& a, const std::vector<double>& ref) {
    double d = 0, m = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        d = std::max(d, std::abs(a[i] - ref[i]));
        m = std::max(m, std::abs(ref[i]));
    }
    return m > 0 ? d / m : d;
}

// The device factor of one ordering: U = L^T in CSR (Eigen's column-major L as it lies) and L in CSR through the transpose map
// (L's CSR entry j = U's entry tmap[j]); two value buffers each; the SpSV descriptors and their analysis buffers.
struct DeviceFactor {
    int n = 0;
    long long nnz = 0;
    std::vector<int> u_ptr, u_col, l_ptr, l_col, tmap;
    std::vector<double> u_host;   // U's values (Eigen's Lx)
    int *d_u_ptr = nullptr, *d_u_col = nullptr, *d_l_ptr = nullptr, *d_l_col = nullptr;
    double *d_u_val[2] = {nullptr, nullptr}, *d_l_val[2] = {nullptr, nullptr};
    double *d_b = nullptr, *d_w = nullptr, *d_y = nullptr;
    int* d_counter = nullptr;
    cusparseHandle_t h = nullptr;
    cusparseSpMatDescr_t L = nullptr, U = nullptr;
    cusparseDnVecDescr_t vy = nullptr, vw = nullptr;
    cusparseSpSVDescr_t sL = nullptr, sU = nullptr, sUt = nullptr;
    void *bufL = nullptr, *bufU = nullptr, *bufUt = nullptr;
    size_t szL = 0, szU = 0, szUt = 0;
    double analysis_ms_L = 0, analysis_ms_U = 0, analysis_ms_Ut = 0;

    void build_host(const SpMat& Lf) {
        n = int(Lf.cols());
        nnz = Lf.outerIndexPtr()[n];
        u_ptr.assign(Lf.outerIndexPtr(), Lf.outerIndexPtr() + n + 1);
        u_col.assign(Lf.innerIndexPtr(), Lf.innerIndexPtr() + nnz);
        u_host.assign(Lf.valuePtr(), Lf.valuePtr() + nnz);
        // L in CSR: the counting sort of U's entries by column (U's rows ascending give each L row's columns ascending)
        l_ptr.assign(size_t(n) + 1, 0);
        for (long long k = 0; k < nnz; ++k) ++l_ptr[size_t(u_col[size_t(k)]) + 1];
        for (int i = 0; i < n; ++i) l_ptr[size_t(i) + 1] += l_ptr[size_t(i)];
        std::vector<int> fill(l_ptr.begin(), l_ptr.end() - 1);
        l_col.assign(size_t(nnz), 0);
        tmap.assign(size_t(nnz), 0);
        for (int r = 0; r < n; ++r)
            for (int k = u_ptr[size_t(r)]; k < u_ptr[size_t(r) + 1]; ++k) {
                const int c = u_col[size_t(k)];
                const int pos = fill[size_t(c)]++;
                l_col[size_t(pos)] = r;
                tmap[size_t(pos)] = k;
            }
    }
    std::vector<double> l_values(const std::vector<double>& u) const {
        std::vector<double> l(static_cast<size_t>(nnz));   // not size_t(nnz): the most vexing parse
        for (long long j = 0; j < nnz; ++j) l[size_t(j)] = u[size_t(tmap[size_t(j)])];
        return l;
    }
    void upload(int b, const std::vector<double>& u) {
        up(d_u_val[b], u);
        up(d_l_val[b], l_values(u));
    }
    void create(cudaStream_t s) {
        d_u_ptr = dalloc<int>(u_ptr.size());
        d_u_col = dalloc<int>(u_col.size());
        d_l_ptr = dalloc<int>(l_ptr.size());
        d_l_col = dalloc<int>(l_col.size());
        up(d_u_ptr, u_ptr);
        up(d_u_col, u_col);
        up(d_l_ptr, l_ptr);
        up(d_l_col, l_col);
        for (int b = 0; b < 2; ++b) {
            d_u_val[b] = dalloc<double>(size_t(nnz));
            d_l_val[b] = dalloc<double>(size_t(nnz));
        }
        upload(0, u_host);
        d_b = dalloc<double>(size_t(n));
        d_w = dalloc<double>(size_t(n));
        d_y = dalloc<double>(size_t(n));
        d_counter = dalloc<int>(1);
        SP_CHECK(cusparseCreate(&h));
        SP_CHECK(cusparseSetStream(h, s));
        SP_CHECK(cusparseCreateDnVec(&vy, n, d_y, CUDA_R_64F));
        SP_CHECK(cusparseCreateDnVec(&vw, n, d_w, CUDA_R_64F));
        make_descriptors(s);
    }
    // the matrices' descriptors (values in buffer 0), the SpSV descriptors, their buffers and analyses (timed by events)
    void make_descriptors(cudaStream_t s) {
        SP_CHECK(cusparseCreateCsr(&L, n, n, nnz, d_l_ptr, d_l_col, d_l_val[0], CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                                   CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F));
        SP_CHECK(cusparseCreateCsr(&U, n, n, nnz, d_u_ptr, d_u_col, d_u_val[0], CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                                   CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F));
        cusparseFillMode_t lower = CUSPARSE_FILL_MODE_LOWER, upper = CUSPARSE_FILL_MODE_UPPER;
        cusparseDiagType_t nonunit = CUSPARSE_DIAG_TYPE_NON_UNIT;
        SP_CHECK(cusparseSpMatSetAttribute(L, CUSPARSE_SPMAT_FILL_MODE, &lower, sizeof(lower)));
        SP_CHECK(cusparseSpMatSetAttribute(L, CUSPARSE_SPMAT_DIAG_TYPE, &nonunit, sizeof(nonunit)));
        SP_CHECK(cusparseSpMatSetAttribute(U, CUSPARSE_SPMAT_FILL_MODE, &upper, sizeof(upper)));
        SP_CHECK(cusparseSpMatSetAttribute(U, CUSPARSE_SPMAT_DIAG_TYPE, &nonunit, sizeof(nonunit)));
        SP_CHECK(cusparseSpSV_createDescr(&sL));
        SP_CHECK(cusparseSpSV_createDescr(&sU));
        SP_CHECK(cusparseSpSV_createDescr(&sUt));
        const double one = 1.0;
        SP_CHECK(cusparseSpSV_bufferSize(h, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, L, vy, vw, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT,
                                         sL, &szL));
        SP_CHECK(cusparseSpSV_bufferSize(h, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, U, vw, vy, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT,
                                         sU, &szU));
        SP_CHECK(cusparseSpSV_bufferSize(h, CUSPARSE_OPERATION_TRANSPOSE, &one, U, vy, vw, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT, sUt,
                                         &szUt));
        bufL = dalloc<char>(szL);
        bufU = dalloc<char>(szU);
        bufUt = dalloc<char>(szUt);
        analysis_ms_L = timed_once(s, [&] {
            SP_CHECK(cusparseSpSV_analysis(h, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, L, vy, vw, CUDA_R_64F,
                                           CUSPARSE_SPSV_ALG_DEFAULT, sL, bufL));
        });
        analysis_ms_U = timed_once(s, [&] {
            SP_CHECK(cusparseSpSV_analysis(h, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, U, vw, vy, CUDA_R_64F,
                                           CUSPARSE_SPSV_ALG_DEFAULT, sU, bufU));
        });
        analysis_ms_Ut = timed_once(s, [&] {
            SP_CHECK(cusparseSpSV_analysis(h, CUSPARSE_OPERATION_TRANSPOSE, &one, U, vy, vw, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT,
                                           sUt, bufUt));
        });
    }
    void destroy_descriptors() {
        SP_CHECK(cusparseSpSV_destroyDescr(sL));
        SP_CHECK(cusparseSpSV_destroyDescr(sU));
        SP_CHECK(cusparseSpSV_destroyDescr(sUt));
        SP_CHECK(cusparseDestroySpMat(L));
        SP_CHECK(cusparseDestroySpMat(U));
        CS_CUDA_CHECK(cudaFree(bufL));
        CS_CUDA_CHECK(cudaFree(bufU));
        CS_CUDA_CHECK(cudaFree(bufUt));
    }
    static double timed_once(cudaStream_t s, const std::function<void()>& f) {
        cudaEvent_t e0, e1;
        CS_CUDA_CHECK(cudaEventCreate(&e0));
        CS_CUDA_CHECK(cudaEventCreate(&e1));
        CS_CUDA_CHECK(cudaEventRecord(e0, s));
        f();
        CS_CUDA_CHECK(cudaEventRecord(e1, s));
        CS_CUDA_CHECK(cudaEventSynchronize(e1));
        float ms = 0;
        CS_CUDA_CHECK(cudaEventElapsedTime(&ms, e0, e1));
        CS_CUDA_CHECK(cudaEventDestroy(e0));
        CS_CUDA_CHECK(cudaEventDestroy(e1));
        return double(ms);
    }
    // the solves as statuses (the WHILE probe records a refusal instead of exiting)
    cusparseStatus_t solve_L() const {   // w = L^-1 y
        const double one = 1.0;
        return cusparseSpSV_solve(h, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, L, vy, vw, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT, sL);
    }
    cusparseStatus_t solve_U() const {   // y = U^-1 w
        const double one = 1.0;
        return cusparseSpSV_solve(h, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, U, vw, vy, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT, sU);
    }
    cusparseStatus_t solve_Ut() const {   // w = U^-T y (= L^-1 y)
        const double one = 1.0;
        return cusparseSpSV_solve(h, CUSPARSE_OPERATION_TRANSPOSE, &one, U, vy, vw, CUDA_R_64F, CUSPARSE_SPSV_ALG_DEFAULT, sUt);
    }
    void copy_b(cudaStream_t s) const {
        k_copy<<<(n + 255) / 256, 256, 0, s>>>(n, d_b, d_y);
        CS_CUDA_CHECK(cudaGetLastError());
    }
    std::vector<double> direct(cudaStream_t s) const {   // y = U^-1 L^-1 b, direct
        copy_b(s);
        SP_CHECK(solve_L());
        SP_CHECK(solve_U());
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        return down(d_y, size_t(n));
    }
    void free_all() {
        destroy_descriptors();
        SP_CHECK(cusparseDestroyDnVec(vy));
        SP_CHECK(cusparseDestroyDnVec(vw));
        SP_CHECK(cusparseDestroy(h));
        for (void* p : {(void*)d_u_ptr, (void*)d_u_col, (void*)d_l_ptr, (void*)d_l_col, (void*)d_u_val[0], (void*)d_u_val[1],
                        (void*)d_l_val[0], (void*)d_l_val[1], (void*)d_b, (void*)d_w, (void*)d_y, (void*)d_counter})
            CS_CUDA_CHECK(cudaFree(p));
    }
};

// (b): copy, the two solves, captured; null and the error on a refusal
cudaGraphExec_t capture_pair(const DeviceFactor& F, cudaStream_t s, std::string& error) {
    cudaGraph_t g = nullptr;
    cudaGraphExec_t e = nullptr;
    CS_CUDA_CHECK(cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal));
    F.copy_b(s);
    const cusparseStatus_t a = F.solve_L();
    const cusparseStatus_t b = F.solve_U();
    const cudaError_t ended = cudaStreamEndCapture(s, &g);
    cudaError_t inst = cudaErrorUnknown;
    if (a == CUSPARSE_STATUS_SUCCESS && b == CUSPARSE_STATUS_SUCCESS && ended == cudaSuccess) inst = cudaGraphInstantiate(&e, g, 0);
    if (g) (void)cudaGraphDestroy(g);
    if (inst != cudaSuccess) {
        error = a != CUSPARSE_STATUS_SUCCESS   ? std::string("L solve: ") + cusparseGetErrorName(a)
                : b != CUSPARSE_STATUS_SUCCESS ? std::string("U solve: ") + cusparseGetErrorName(b)
                : ended != cudaSuccess         ? std::string("end capture: ") + cudaGetErrorName(ended)
                                               : std::string("instantiate: ") + cudaGetErrorName(inst);
        (void)cudaGetLastError();
        return nullptr;
    }
    return e;
}

// (c): the WHILE node as NewtonSequence::capture_while builds it (newton_device.cu:249-286): the handle created in the capturing graph
// with default 0 (assigned at every launch), a start kernel setting it, the conditional node added with the capture's dependencies, and
// the body captured into the node's graph after the main capture (cudaStreamBeginCaptureToGraph). Null and the error on a refusal.
cudaGraphExec_t capture_while(const DeviceFactor& F, cudaStream_t s, int passes, std::string& error) {
    cudaGraph_t g = nullptr;
    cudaGraphExec_t e = nullptr;
    const auto fail = [&](const std::string& what) {
        cudaStreamCaptureStatus st = cudaStreamCaptureStatusNone;
        if (cudaStreamIsCapturing(s, &st) == cudaSuccess && st != cudaStreamCaptureStatusNone) {
            cudaGraph_t partial = nullptr;
            (void)cudaStreamEndCapture(s, &partial);
        }
        if (g) (void)cudaGraphDestroy(g);
        (void)cudaGetLastError();
        error = what;
        return (cudaGraphExec_t) nullptr;
    };
    cudaError_t r = cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal);
    if (r != cudaSuccess) return fail(std::string("begin capture: ") + cudaGetErrorName(r));
    F.copy_b(s);
    cudaStreamCaptureStatus status = cudaStreamCaptureStatusNone;
    cudaGraph_t capturing = nullptr;
    const cudaGraphNode_t* deps = nullptr;
    size_t n_deps = 0;
#if CUDART_VERSION >= 13000
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps);
#else
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps);
#endif
    if (r != cudaSuccess) return fail(std::string("capture info: ") + cudaGetErrorName(r));
    cudaGraphConditionalHandle handle{};
    r = cudaGraphConditionalHandleCreate(&handle, capturing, 0, cudaGraphCondAssignDefault);
    if (r != cudaSuccess) return fail(std::string("handle: ") + cudaGetErrorName(r));
    k_while_start<<<1, 1, 0, s>>>(F.d_counter, handle);
#if CUDART_VERSION >= 13000
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps);
#else
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps);
#endif
    if (r != cudaSuccess || status != cudaStreamCaptureStatusActive) return fail("capture info after the start kernel");
    cudaGraphNodeParams p = {};
    p.type = cudaGraphNodeTypeConditional;
    p.conditional.handle = handle;
    p.conditional.type = cudaGraphCondTypeWhile;
    p.conditional.size = 1;
    cudaGraphNode_t node = nullptr;
#if CUDART_VERSION >= 13000
    r = cudaGraphAddNode(&node, capturing, deps, nullptr, n_deps, &p);
    if (r == cudaSuccess) r = cudaStreamUpdateCaptureDependencies(s, &node, nullptr, 1, cudaStreamSetCaptureDependencies);
#else
    r = cudaGraphAddNode(&node, capturing, deps, n_deps, &p);
    if (r == cudaSuccess) r = cudaStreamUpdateCaptureDependencies(s, &node, 1, cudaStreamSetCaptureDependencies);
#endif
    if (r != cudaSuccess) return fail(std::string("the conditional node: ") + cudaGetErrorName(r));
    cudaGraph_t body = p.conditional.phGraph_out[0];
    r = cudaStreamEndCapture(s, &g);
    if (r != cudaSuccess) return fail(std::string("end capture: ") + cudaGetErrorName(r));
    r = cudaStreamBeginCaptureToGraph(s, body, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal);
    if (r != cudaSuccess) return fail(std::string("begin the body's capture: ") + cudaGetErrorName(r));
    const cusparseStatus_t a = F.solve_L();
    const cusparseStatus_t b = F.solve_U();
    k_while_count<<<1, 1, 0, s>>>(F.d_counter, passes, handle);
    cudaGraph_t same = nullptr;
    const cudaError_t ended = cudaStreamEndCapture(s, &same);
    if (a != CUSPARSE_STATUS_SUCCESS) return fail(std::string("the body's L solve: ") + cusparseGetErrorName(a));
    if (b != CUSPARSE_STATUS_SUCCESS) return fail(std::string("the body's U solve: ") + cusparseGetErrorName(b));
    if (ended != cudaSuccess) return fail(std::string("end the body's capture: ") + cudaGetErrorName(ended));
    r = cudaGraphInstantiate(&e, g, 0);
    if (r != cudaSuccess) return fail(std::string("instantiate: ") + cudaGetErrorName(r));
    (void)cudaGraphDestroy(g);
    return e;
}

double median_ms(cudaStream_t s, int reps, const std::function<void()>& f) {
    cudaEvent_t e0, e1;
    CS_CUDA_CHECK(cudaEventCreate(&e0));
    CS_CUDA_CHECK(cudaEventCreate(&e1));
    std::vector<float> t;
    for (int r = 0; r < reps; ++r) {
        CS_CUDA_CHECK(cudaEventRecord(e0, s));
        f();
        CS_CUDA_CHECK(cudaEventRecord(e1, s));
        CS_CUDA_CHECK(cudaEventSynchronize(e1));
        float ms = 0;
        CS_CUDA_CHECK(cudaEventElapsedTime(&ms, e0, e1));
        t.push_back(ms);
    }
    CS_CUDA_CHECK(cudaEventDestroy(e0));
    CS_CUDA_CHECK(cudaEventDestroy(e1));
    std::sort(t.begin(), t.end());
    return double(t[t.size() / 2]);
}

}  // namespace

int main() {
    nlohmann::json out;
    int driver = 0, runtime = 0, sp_version = 0;
    CS_CUDA_CHECK(cudaDriverGetVersion(&driver));
    CS_CUDA_CHECK(cudaRuntimeGetVersion(&runtime));
    out["cuda_driver_api"] = driver;
    out["cuda_runtime"] = runtime;
    cudaStream_t s = nullptr;
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&s, cudaStreamDefault));   // a blocking stream (as Pcg::stream())
    {
        cusparseHandle_t h0 = nullptr;
        SP_CHECK(cusparseCreate(&h0));
        SP_CHECK(cusparseGetVersion(h0, &sp_version));
        SP_CHECK(cusparseDestroy(h0));
    }
    out["cusparse_version"] = sp_version;
    const SpMat A = make_system();
    std::printf("the system: %d x %d grid, %d rows, nnz(A) %lld (both triangles)\n", kNx, kNy, kN, (long long)A.nonZeros());

    // the orderings: Eigen's AMD on A's pattern (perm[k] = AMDOrdering's indices()[k], the original index at position k: Eigen's
    // orderings return the inverse permutation, SimplicialCholesky.h ordering()), then the grid's own nested dissection
    std::vector<int> amd_perm;
    {
        Eigen::AMDOrdering<int> amd;
        Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> P;
        amd(A, P);
        amd_perm.assign(P.indices().data(), P.indices().data() + P.indices().size());
    }
    std::vector<int> nd_vorder;
    nd_grid(0, kNx, 0, kNy, nd_vorder);
    assert(int(nd_vorder.size()) == kNv);
    const std::vector<int> nd_perm = scalar_perm_from_vertices(nd_vorder);
    // the AMD direction checked: Eigen's own SimplicialLLT<AMDOrdering> has the same fill
    long long eigen_amd_nnz = 0;
    {
        LltOf<Eigen::AMDOrdering<int>> ref;
        ref.analyzePattern(A);
        eigen_amd_nnz = ref.nnz_L();
    }

    bool while_body = true, update_keeps_graph = true, deterministic = true;
    std::string while_error, update_note;
    std::string line_a, line_b, line_c, line_d, line_e, line_f;
    std::mt19937_64 rng(0xB0B0u);
    std::uniform_real_distribution<double> ub(-1.0, 1.0);
    std::vector<double> b_orig(kN);
    for (double& v : b_orig) v = ub(rng);

    const char* names[2] = {"amd", "nd"};
    const std::vector<int>* perms[2] = {&amd_perm, &nd_perm};
    for (int o = 0; o < 2; ++o) {
        const std::vector<int>& perm = *perms[o];
        nlohmann::json& J = out["orderings"][names[o]];
        const SpMat Ap = permuted_upper(A, perm);
        LltOf<Eigen::NaturalOrdering<int>> llt;
        const auto t0 = std::chrono::steady_clock::now();
        llt.analyzePattern(Ap);
        const auto t1 = std::chrono::steady_clock::now();
        llt.factorize(Ap);
        const auto t2 = std::chrono::steady_clock::now();
        assert(llt.info() == Eigen::Success);
        const long long nnz = llt.nnz_L();
        J["nnz_L"] = nnz;
        J["host_analyze_ms"] = std::chrono::duration<double, std::milli>(t1 - t0).count();
        J["host_factorize_ms"] = std::chrono::duration<double, std::milli>(t2 - t1).count();
        if (o == 0) {
            std::printf("AMD: nnz(L) %lld, Eigen's own SimplicialLLT<AMDOrdering> %lld\n", nnz, eigen_amd_nnz);
            assert(nnz == eigen_amd_nnz);
            J["eigen_amd_nnz_L"] = eigen_amd_nnz;
        }
        // b in the permuted numbering
        std::vector<double> bp(kN);
        for (int k = 0; k < kN; ++k) bp[size_t(k)] = b_orig[size_t(perm[size_t(k)])];
        const Eigen::Map<const Eigen::VectorXd> bv(bp.data(), kN);
        const Eigen::VectorXd yh = llt.solve(bv);
        const std::vector<double> y_host(yh.data(), yh.data() + kN);

        DeviceFactor F;
        F.build_host(llt.factor());
        F.create(s);
        up(F.d_b, bp);
        J["analysis_ms"] = {{"L", F.analysis_ms_L}, {"U", F.analysis_ms_U}, {"Ut", F.analysis_ms_Ut}};
        J["buffer_bytes"] = {{"L", F.szL}, {"U", F.szU}, {"Ut", F.szUt}};

        // (a)
        const std::vector<double> y_a = F.direct(s);
        const double err_a = rel_inf(y_a, y_host);
        J["a_rel_err"] = err_a;
        {
            char buf[128];
            std::snprintf(buf, sizeof buf, "%s nnz(L) %lld, max|dy|/max|y| %.3e (bound 1e-12)", names[o], nnz, err_a);
            line_a += std::string(o ? "; " : "") + buf;
        }
        assert(err_a <= 1e-12);

        // (b)
        std::string err_b;
        cudaGraphExec_t gb = capture_pair(F, s, err_b);
        if (!gb) std::printf("(b) %s: the capture REFUSED: %s\n", names[o], err_b.c_str());
        assert(gb);
        bool b_same = true;
        for (int k = 0; k < 3; ++k) {
            CS_CUDA_CHECK(cudaMemset(F.d_y, 0, sizeof(double) * kN));
            CS_CUDA_CHECK(cudaGraphLaunch(gb, s));
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            b_same = b_same && same_bits(down(F.d_y, kN), y_a);
        }
        J["b_graph_bitwise"] = b_same;
        line_b += std::string(o ? "; " : "") + names[o] + (b_same ? " 3 launches bit for bit" : " DIFFERS");
        assert(b_same);

        // (c)
        constexpr int kPasses = 5;
        std::vector<double> y_c_ref;
        {
            F.copy_b(s);
            for (int k = 0; k < kPasses; ++k) {
                SP_CHECK(F.solve_L());
                SP_CHECK(F.solve_U());
            }
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            y_c_ref = down(F.d_y, kN);
        }
        std::string err_c;
        cudaGraphExec_t gc = capture_while(F, s, kPasses, err_c);
        bool c_ok = false;
        int c_passes = -1;
        if (gc) {
            CS_CUDA_CHECK(cudaMemset(F.d_y, 0, sizeof(double) * kN));
            const cudaError_t lr = cudaGraphLaunch(gc, s);
            const cudaError_t sr = cudaStreamSynchronize(s);
            if (lr == cudaSuccess && sr == cudaSuccess) {
                c_passes = down(F.d_counter, 1)[0];
                c_ok = same_bits(down(F.d_y, kN), y_c_ref) && c_passes == kPasses;
                if (!c_ok) err_c = "ran, " + std::to_string(c_passes) + " passes, y " + (same_bits(down(F.d_y, kN), y_c_ref) ? "equal" : "DIFFERS");
            } else {
                err_c = std::string("launch: ") + cudaGetErrorName(lr != cudaSuccess ? lr : sr);
                (void)cudaGetLastError();
            }
            (void)cudaGraphExecDestroy(gc);
        }
        J["c_while_body"] = c_ok;
        if (!c_ok) {
            J["c_while_body_error"] = err_c;
            while_error += std::string(names[o]) + ": " + err_c + "; ";
        }
        while_body = while_body && c_ok;
        line_c += std::string(o ? "; " : "") + names[o] +
                  (c_ok ? std::string(" supported, ") + std::to_string(kPasses) + " passes bit for bit" : " refused (" + err_c + ")");

        // (e) the bits run to run, and an independent analysis
        bool e_same = true;
        for (int k = 0; k < 100; ++k) e_same = e_same && same_bits(F.direct(s), y_a);
        bool e_indep = false;
        {
            DeviceFactor G = F;   // the same device arrays, new descriptors, buffers and analyses
            G.make_descriptors(s);
            G.copy_b(s);
            SP_CHECK(G.solve_L());
            SP_CHECK(G.solve_U());
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            e_indep = same_bits(down(G.d_y, kN), y_a);
            G.destroy_descriptors();
        }
        J["e_run_to_run"] = e_same;
        J["e_independent_analysis"] = e_indep;
        deterministic = deterministic && e_same && e_indep;
        line_e += std::string(o ? "; " : "") + names[o] + (e_same ? " 100 solves bit for bit" : " 100 solves DIFFER") +
                  (e_indep ? ", an independent analysis bit for bit" : ", an independent analysis DIFFERS");

        // (f) the times, the median of 200
        const double ms_L = median_ms(s, 200, [&] { SP_CHECK(F.solve_L()); });
        const double ms_U = median_ms(s, 200, [&] { SP_CHECK(F.solve_U()); });
        const double ms_Ut = median_ms(s, 200, [&] { SP_CHECK(F.solve_Ut()); });
        const double ms_graph = median_ms(s, 200, [&] { CS_CUDA_CHECK(cudaGraphLaunch(gb, s)); });
        {   // the transposed solve's result against the explicit L's (a check, not a criterion)
            F.copy_b(s);
            SP_CHECK(F.solve_L());
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            const std::vector<double> wL = down(F.d_w, kN);
            F.copy_b(s);
            SP_CHECK(F.solve_Ut());
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            J["f_transposed_rel_diff"] = rel_inf(down(F.d_w, kN), wL);
        }
        out["ms_solve"][names[o]] = {{"L", ms_L}, {"U", ms_U}, {"Ut", ms_Ut}, {"pair", ms_L + ms_U}, {"pair_transposed", ms_Ut + ms_U},
                                     {"graph_pair_with_copy", ms_graph}};
        char buf[256];
        std::snprintf(buf, sizeof buf, "%s L %.4f, U %.4f, U^T %.4f ms (the graph %.4f ms); analysis %.2f / %.2f ms, buffers %zu / %zu B",
                      names[o], ms_L, ms_U, ms_Ut, ms_graph, F.analysis_ms_L, F.analysis_ms_U, F.szL, F.szU);
        line_f += std::string(o ? "; " : "") + buf;

        // (d) the values doubled (L scaled by sqrt 2) into the second buffers, cusparseSpSV_updateMatrix on both descriptors
        std::vector<double> u2 = F.u_host;
        for (double& v : u2) v *= std::sqrt(2.0);
        F.upload(1, u2);
        SP_CHECK(cusparseSpSV_updateMatrix(F.h, F.sL, F.d_l_val[1], CUSPARSE_SPSV_UPDATE_GENERAL));
        SP_CHECK(cusparseSpSV_updateMatrix(F.h, F.sU, F.d_u_val[1], CUSPARSE_SPSV_UPDATE_GENERAL));
        const std::vector<double> y_new = F.direct(s);
        std::vector<double> y_half(y_a);
        for (double& v : y_half) v *= 0.5;
        const double new_err = rel_inf(y_new, y_half);
        J["d_direct_new_vs_half"] = new_err;
        assert(new_err <= 1e-12);   // the direct solve used the new values
        CS_CUDA_CHECK(cudaMemset(F.d_y, 0, sizeof(double) * kN));
        CS_CUDA_CHECK(cudaGraphLaunch(gb, s));
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        const std::vector<double> y_replay = down(F.d_y, kN);
        const bool keeps = same_bits(y_replay, y_new);
        const bool old = same_bits(y_replay, y_a);
        std::string err_d;
        cudaGraphExec_t gd = capture_pair(F, s, err_d);
        assert(gd);
        CS_CUDA_CHECK(cudaMemset(F.d_y, 0, sizeof(double) * kN));
        CS_CUDA_CHECK(cudaGraphLaunch(gd, s));
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        const bool recaptured = same_bits(down(F.d_y, kN), y_new);
        J["d_update_without_recapture"] = keeps;
        J["d_replay_gave_old_values"] = old;
        J["d_recaptured_equal"] = recaptured;
        update_keeps_graph = update_keeps_graph && keeps;
        line_d += std::string(o ? "; " : "") + names[o] +
                  (keeps ? " the replay without a re-capture: the new values bit for bit"
                         : old ? " the replay without a re-capture: the OLD values" : " the replay without a re-capture: neither") +
                  (recaptured ? ", re-captured: equal" : ", re-captured: DIFFERS");
        assert(recaptured);
        (void)cudaGraphExecDestroy(gd);
        (void)cudaGraphExecDestroy(gb);
        F.free_all();
    }

    out["while_body"] = while_body;
    if (!while_body) out["while_body_error"] = while_error;
    out["update_without_recapture"] = update_keeps_graph;
    out["deterministic"] = deterministic;
    std::printf("(a) y = U^-1 L^-1 b against Eigen's host solve: %s\n", line_a.c_str());
    std::printf("(b) the two solves in a graph: %s\n", line_b.c_str());
    std::printf("(c) the WHILE body: %s\n", line_c.c_str());
    std::printf("(d) cusparseSpSV_updateMatrix: %s\n", line_d.c_str());
    std::printf("(e) the bits: %s\n", line_e.c_str());
    std::printf("(f) the times (median of 200): %s\n", line_f.c_str());
    std::printf("answers: while_body %s, update_without_recapture %s, deterministic %s\n", while_body ? "true" : "false",
                update_keeps_graph ? "true" : "false", deterministic ? "true" : "false");
    // S7 phase 2 Task 7 (folds-t7.md M10; the ledger's rule of 2026-10-27): $CS_TEST_OUTPUT_DIR, when set, instead of the shared
    // output/test/ (a task's or a reviewer's own runs leave the recorded JSON alone)
    const char* od = std::getenv("CS_TEST_OUTPUT_DIR");
    const std::string dir = (od != nullptr && *od != '\0') ? std::string(od) + "/" : std::string(CS_TEST_OUTPUT_DIR);
    std::ofstream(dir + "s7_spsv_capture.json") << out.dump(1) << "\n";
    CS_CUDA_CHECK(cudaStreamDestroy(s));
    std::printf("test_spsv_capture: OK\n");
    return 0;
}
