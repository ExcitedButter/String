// src/linsys/factor_device.cu - S7 phase 2 Tasks 6-7 (spec 7.2; P2-RA10): the device factor's storage, its upload (Task 6), and the
// two triangular solves by cuSPARSE's generic SpSV on L and U in CSR (Task 7; the probe's answers in doc/aero-s7-measurements.md
// section 3.1.4: SpSV in a captured graph and a WHILE body, cusparseSpSV_updateMatrix taking effect in an instantiated graph, the bits
// reproducible run to run). Task 9 (spec 7.2's (b2)): the supernodal solve as the second kind, chosen at construction.
#include "linsys/factor_device.h"

#include "core/cuda_check.h"
#include "core/device_buffer.cuh"
#include "linsys/supernodal_solve.cuh"

#include <cusparse.h>

#include <algorithm>
#include <stdexcept>
#include <string>

namespace cs {

namespace {

void sp_check(cusparseStatus_t st, const char* expr, int line) {
    if (st == CUSPARSE_STATUS_SUCCESS) return;
    throw std::runtime_error(std::string("cuSPARSE error ") + cusparseGetErrorName(st) + " in '" + expr + "' at factor_device.cu:" +
                             std::to_string(line));
}
#define FD_SP_CHECK(expr) sp_check((expr), #expr, __LINE__)

// L's CSR values from U's: L's CSR entry j is U's entry tmap[j] (L(i, c) = U(c, i))
__global__ void k_gather_l(long long nnz, const double* __restrict__ u, const int* __restrict__ tmap, double* __restrict__ l) {
    const long long j = blockIdx.x * (long long)blockDim.x + threadIdx.x;
    if (j < nnz) l[j] = u[tmap[j]];
}

// test-only (debug_spin): spins until `ns` nanoseconds of %globaltimer have passed (the bounded form of test_shell_factor (d)'s spin)
__global__ void k_spin_ns(unsigned long long ns) {
    unsigned long long t0 = 0, t = 0;
    asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t0));
    do {
        asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t));
    } while (t - t0 < ns);
}

}  // namespace

struct FactorDevice::Impl {
    int n = 0;
    long long nnz = 0;
    DeviceArray<int> perm, iperm;     // perm[k]: the original scalar index at position k; iperm its inverse
    DeviceArray<int> u_ptr, u_col;    // U = L^T in CSR (Eigen's outer and inner arrays)
    DeviceArray<int> l_ptr, l_col;    // L in CSR (the transpose)
    DeviceArray<int> tmap;            // L's CSR entry j = U's entry tmap[j]
    DeviceArray<double> u_val[2], l_val[2];
    // Task 7: the solves
    DeviceArray<double> y_in, y_mid, y_out;   // the permuted vectors (n each)
    DeviceArray<char> buf_l, buf_u;           // the SpSV analyses' buffers
    cusparseHandle_t handle = nullptr;
    cusparseSpMatDescr_t L = nullptr, U = nullptr;
    cusparseDnVecDescr_t v_in = nullptr, v_mid = nullptr, v_out = nullptr;
    cusparseSpSVDescr_t s_l = nullptr, s_u = nullptr;
    int in_use = 0;
    // test-only (debug_solve_times): the transposed SpSV on U in L's place, made at its first call
    cusparseSpSVDescr_t s_ut = nullptr;
    DeviceArray<char> buf_ut;
    // Task 9, (b2): the supernodal solve (its two value buffers are the panels; u_val, l_val, the CSR arrays and the handle unused)
    std::unique_ptr<SupernodalDevice> sn;

    ~Impl() {   // never throws: the statuses ignored
        if (s_ut) (void)cusparseSpSV_destroyDescr(s_ut);
        if (s_l) (void)cusparseSpSV_destroyDescr(s_l);
        if (s_u) (void)cusparseSpSV_destroyDescr(s_u);
        if (L) (void)cusparseDestroySpMat(L);
        if (U) (void)cusparseDestroySpMat(U);
        if (v_in) (void)cusparseDestroyDnVec(v_in);
        if (v_mid) (void)cusparseDestroyDnVec(v_mid);
        if (v_out) (void)cusparseDestroyDnVec(v_out);
        if (handle) (void)cusparseDestroy(handle);
    }
};

FactorDevice::FactorDevice(int n, const std::vector<int>& perm, const std::vector<int>& u_row_ptr, const std::vector<int>& u_col_idx,
                           const std::vector<int>& tmap, const std::vector<double>& placeholder_u)
    : impl_(std::make_unique<Impl>()) {
    Impl& I = *impl_;
    const auto bad = [](const std::string& what) { throw std::invalid_argument("FactorDevice: " + what); };
    if (n < 0 || int(perm.size()) != n || int(u_row_ptr.size()) != n + 1) bad("n, perm and u_row_ptr disagree");
    const long long nnz = n ? u_row_ptr[size_t(n)] : 0;
    if (u_row_ptr.front() != 0 || (long long)u_col_idx.size() != nnz || (long long)tmap.size() != nnz) bad("nnz disagrees");
    if ((long long)placeholder_u.size() != nnz) bad("the placeholder factor's values need nnz entries");
    std::vector<int> iperm(size_t(n), -1);
    for (int k = 0; k < n; ++k) {
        const int i = perm[size_t(k)];
        if (i < 0 || i >= n || iperm[size_t(i)] >= 0) bad("perm is not a permutation");
        iperm[size_t(i)] = k;
    }
    // L in CSR: its row pointer from U's column counts; its column of entry j is the U row that holds entry tmap[j]; the map checked
    std::vector<int> urow(static_cast<size_t>(nnz));
    for (int r = 0; r < n; ++r) {
        if (u_row_ptr[size_t(r) + 1] < u_row_ptr[size_t(r)]) bad("u_row_ptr decreases");
        for (int k = u_row_ptr[size_t(r)]; k < u_row_ptr[size_t(r) + 1]; ++k) urow[size_t(k)] = r;
    }
    std::vector<int> l_ptr(size_t(n) + 1, 0), l_col(static_cast<size_t>(nnz));
    for (long long k = 0; k < nnz; ++k) {
        const int c = u_col_idx[size_t(k)];
        if (c < 0 || c >= n) bad("a column index out of range");
        ++l_ptr[size_t(c) + 1];
    }
    for (int i = 0; i < n; ++i) l_ptr[size_t(i) + 1] += l_ptr[size_t(i)];
    std::vector<char> used(size_t(nnz), 0);
    for (int i = 0; i < n; ++i)
        for (int j = l_ptr[size_t(i)]; j < l_ptr[size_t(i) + 1]; ++j) {
            const int k = tmap[size_t(j)];
            if (k < 0 || k >= nnz || used[size_t(k)] || u_col_idx[size_t(k)] != i) bad("tmap is not U's transpose map");
            used[size_t(k)] = 1;
            l_col[size_t(j)] = urow[size_t(k)];
            if (j > l_ptr[size_t(i)] && l_col[size_t(j)] <= l_col[size_t(j) - 1]) bad("L's rows are not sorted by column");
        }
    I.n = n;
    I.nnz = nnz;
    I.perm.upload(perm);
    I.iperm.upload(iperm);
    I.u_ptr.upload(u_row_ptr);
    I.u_col.upload(u_col_idx);
    I.l_ptr.upload(l_ptr);
    I.l_col.upload(l_col);
    I.tmap.upload(tmap);
    for (int b = 0; b < 2; ++b) {
        I.u_val[b].resize(size_t(nnz));
        I.l_val[b].resize(size_t(nnz));
    }
    // CUDA's lazy module loading (the default since CUDA 12.2) loads a kernel at its first launch, which can wait for the kernels
    // running (test_shell_factor (d) measured it on this machine): the gather is loaded here, so that the worker's first upload
    // does not wait for the step's kernels
    cudaFuncAttributes attr{};
    CS_CUDA_CHECK(cudaFuncGetAttributes(&attr, k_gather_l));
    CS_CUDA_CHECK(cudaFuncGetAttributes(&attr, k_spin_ns));   // test-only (debug_spin), loaded alike

    // ---- Task 7: buffer 0 holds the placeholder factor; the handle, the descriptors, the analyses (spec 7.2's (b1)) ----
    if (nnz > 0) {
        I.u_val[0].upload(placeholder_u);
        k_gather_l<<<unsigned((nnz + 255) / 256), 256>>>(nnz, I.u_val[0].data(), I.tmap.data(), I.l_val[0].data());
        CS_CUDA_CHECK(cudaGetLastError());
    }
    const size_t nn = size_t(std::max(n, 1));
    I.y_in.resize(nn);
    I.y_mid.resize(nn);
    I.y_out.resize(nn);
    I.y_in.zero();
    I.y_mid.zero();
    I.y_out.zero();
    CS_CUDA_CHECK(cudaDeviceSynchronize());   // the placeholder's values and the zeros in place before the analyses
    if (n == 0) return;   // nothing to solve: no handle (solve_permuted does nothing)
    FD_SP_CHECK(cusparseCreate(&I.handle));
    FD_SP_CHECK(cusparseSetStream(I.handle, 0));
    FD_SP_CHECK(cusparseCreateDnVec(&I.v_in, n, I.y_in.data(), CUDA_R_64F));
    FD_SP_CHECK(cusparseCreateDnVec(&I.v_mid, n, I.y_mid.data(), CUDA_R_64F));
    FD_SP_CHECK(cusparseCreateDnVec(&I.v_out, n, I.y_out.data(), CUDA_R_64F));
    FD_SP_CHECK(cusparseCreateCsr(&I.L, n, n, nnz, I.l_ptr.data(), I.l_col.data(), I.l_val[0].data(), CUSPARSE_INDEX_32I,
                                  CUSPARSE_INDEX_32I, CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F));
    FD_SP_CHECK(cusparseCreateCsr(&I.U, n, n, nnz, I.u_ptr.data(), I.u_col.data(), I.u_val[0].data(), CUSPARSE_INDEX_32I,
                                  CUSPARSE_INDEX_32I, CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F));
    cusparseFillMode_t lower = CUSPARSE_FILL_MODE_LOWER, upper = CUSPARSE_FILL_MODE_UPPER;
    cusparseDiagType_t nonunit = CUSPARSE_DIAG_TYPE_NON_UNIT;
    FD_SP_CHECK(cusparseSpMatSetAttribute(I.L, CUSPARSE_SPMAT_FILL_MODE, &lower, sizeof(lower)));
    FD_SP_CHECK(cusparseSpMatSetAttribute(I.L, CUSPARSE_SPMAT_DIAG_TYPE, &nonunit, sizeof(nonunit)));
    FD_SP_CHECK(cusparseSpMatSetAttribute(I.U, CUSPARSE_SPMAT_FILL_MODE, &upper, sizeof(upper)));
    FD_SP_CHECK(cusparseSpMatSetAttribute(I.U, CUSPARSE_SPMAT_DIAG_TYPE, &nonunit, sizeof(nonunit)));
    FD_SP_CHECK(cusparseSpSV_createDescr(&I.s_l));
    FD_SP_CHECK(cusparseSpSV_createDescr(&I.s_u));
    const double one = 1.0;
    size_t sz_l = 0, sz_u = 0;
    FD_SP_CHECK(cusparseSpSV_bufferSize(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.L, I.v_in, I.v_mid, CUDA_R_64F,
                                        CUSPARSE_SPSV_ALG_DEFAULT, I.s_l, &sz_l));
    FD_SP_CHECK(cusparseSpSV_bufferSize(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.U, I.v_mid, I.v_out, CUDA_R_64F,
                                        CUSPARSE_SPSV_ALG_DEFAULT, I.s_u, &sz_u));
    I.buf_l.resize(std::max<size_t>(sz_l, 1));
    I.buf_u.resize(std::max<size_t>(sz_u, 1));
    FD_SP_CHECK(cusparseSpSV_analysis(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.L, I.v_in, I.v_mid, CUDA_R_64F,
                                      CUSPARSE_SPSV_ALG_DEFAULT, I.s_l, I.buf_l.data()));
    FD_SP_CHECK(cusparseSpSV_analysis(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.U, I.v_mid, I.v_out, CUDA_R_64F,
                                      CUSPARSE_SPSV_ALG_DEFAULT, I.s_u, I.buf_u.data()));
    // F1 (Task 6's lazy-loading finding): one solve pair on zeros, so that cuSPARSE's solve kernels are loaded here, before any capture
    // and before the first Newton step (y_in is 0: y_mid and y_out stay 0)
    solve_permuted(0);
    CS_CUDA_CHECK(cudaDeviceSynchronize());
}

// ---- Task 9: (b2) ------------------------------------------------------------------------------------------------------------------
FactorDevice::FactorDevice(int n, const std::vector<int>& perm, const SupernodalLayout& layout, const std::vector<double>& placeholder_l)
    : impl_(std::make_unique<Impl>()) {
    Impl& I = *impl_;
    const auto bad = [](const std::string& what) { throw std::invalid_argument("FactorDevice (b2): " + what); };
    if (n < 0 || int(perm.size()) != n) bad("n and perm disagree");
    const long long nnz = (long long)layout.scatter.size();
    if ((long long)placeholder_l.size() != nnz) bad("the placeholder factor's values need nnz entries");
    const int lay_n = layout.n_nodes ? layout.col0.back() + layout.ncols.back() : 0;
    if (lay_n != n) bad("the layout covers " + std::to_string(lay_n) + " rows, the factor " + std::to_string(n));
    std::vector<int> iperm(size_t(n), -1);
    for (int k = 0; k < n; ++k) {
        const int i = perm[size_t(k)];
        if (i < 0 || i >= n || iperm[size_t(i)] >= 0) bad("perm is not a permutation");
        iperm[size_t(i)] = k;
    }
    I.n = n;
    I.nnz = nnz;
    I.perm.upload(perm);
    I.iperm.upload(iperm);
    I.sn = std::make_unique<SupernodalDevice>(layout, kSupernodalCoopInWhileBody ? SupernodalDevice::Form::Cooperative
                                                                                : SupernodalDevice::Form::PerLevel);
    if (layout.panel_values > 0) {   // the placeholder's panels into buffer 0 (zero off the pattern)
        std::vector<double> panels(static_cast<size_t>(layout.panel_values), 0.0);
        scatter_panels(layout, placeholder_l.data(), panels.data());
        CS_CUDA_CHECK(cudaMemcpy(I.sn->values(0), panels.data(), sizeof(double) * panels.size(), cudaMemcpyHostToDevice));
    }
    I.sn->use_values(0, 0);   // buffer 0 in use, its diagonal tiles inverted
    const size_t nn = size_t(std::max(n, 1));
    I.y_in.resize(nn);
    I.y_mid.resize(nn);
    I.y_out.resize(nn);
    I.y_in.zero();
    I.y_mid.zero();
    I.y_out.zero();
    cudaFuncAttributes attr{};
    CS_CUDA_CHECK(cudaFuncGetAttributes(&attr, k_spin_ns));   // test-only (debug_spin), loaded as (b1) loads it
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    if (n == 0) return;
    solve_permuted(0);   // F1: one solve pair on zeros (y_in is 0: y_mid and y_out stay 0)
    CS_CUDA_CHECK(cudaDeviceSynchronize());
}

bool FactorDevice::supernodal() const { return impl_->sn != nullptr; }
long long FactorDevice::upload_count() const { return impl_->sn ? impl_->sn->panel_values() : impl_->nnz; }
const SupernodalDevice* FactorDevice::supernodal_device() const { return impl_->sn.get(); }

FactorDevice::~FactorDevice() = default;

void FactorDevice::upload(int b, const double* pinned_u_values, cudaStream_t upload, cudaEvent_t retired, cudaEvent_t ready) {
    Impl& I = *impl_;
    if (b < 0 || b > 1) throw std::invalid_argument("FactorDevice::upload: buffer " + std::to_string(b) + " (0 or 1)");
    CS_CUDA_CHECK(cudaStreamWaitEvent(upload, retired, 0));   // the swap that left buffer b recorded it behind its last reader
    if (I.sn) {   // (b2): the panels, no gather
        const long long count = I.sn->panel_values();
        if (count > 0)
            CS_CUDA_CHECK(cudaMemcpyAsync(I.sn->values(b), pinned_u_values, sizeof(double) * size_t(count), cudaMemcpyHostToDevice, upload));
    } else if (I.nnz > 0) {
        CS_CUDA_CHECK(cudaMemcpyAsync(I.u_val[b].data(), pinned_u_values, sizeof(double) * size_t(I.nnz), cudaMemcpyHostToDevice, upload));
        const unsigned blocks = unsigned((I.nnz + 255) / 256);
        k_gather_l<<<blocks, 256, 0, upload>>>(I.nnz, I.u_val[b].data(), I.tmap.data(), I.l_val[b].data());
        CS_CUDA_CHECK(cudaGetLastError());   // no device synchronisation from the worker thread (not CS_CUDA_KERNEL_CHECK)
    }
    CS_CUDA_CHECK(cudaEventRecord(ready, upload));
}

void FactorDevice::debug_download(int b, std::vector<double>& u, std::vector<double>& l) const {
    if (b < 0 || b > 1) throw std::invalid_argument("FactorDevice::debug_download: buffer " + std::to_string(b) + " (0 or 1)");
    CS_CUDA_CHECK(cudaDeviceSynchronize());   // the upload stream is non-blocking: the legacy stream's copy would not wait for it
    if (impl_->sn) {   // (b2): the panels
        u.resize(static_cast<size_t>(impl_->sn->panel_values()));
        if (!u.empty()) CS_CUDA_CHECK(cudaMemcpy(u.data(), impl_->sn->values(b), sizeof(double) * u.size(), cudaMemcpyDeviceToHost));
        l.clear();
        return;
    }
    impl_->u_val[b].download(u);
    impl_->l_val[b].download(l);
}

long long FactorDevice::nnz() const { return impl_->nnz; }
int FactorDevice::rows() const { return impl_->n; }
const double* FactorDevice::debug_u_values(int b) const { return impl_->sn ? impl_->sn->values(b & 1) : impl_->u_val[b & 1].data(); }
const double* FactorDevice::debug_l_values(int b) const { return impl_->sn ? nullptr : impl_->l_val[b & 1].data(); }

// ---- Task 7 --------------------------------------------------------------------------------------------------------------------
void FactorDevice::swap_in(int b, cudaStream_t s) {
    Impl& I = *impl_;
    if (b < 0 || b > 1) throw std::invalid_argument("FactorDevice::swap_in: buffer " + std::to_string(b) + " (0 or 1)");
    if (I.sn) {   // (b2): the solves on s read buffer b's panels from here on
        I.sn->use_values(b, s);
    } else if (I.handle) {
        FD_SP_CHECK(cusparseSetStream(I.handle, s));
        FD_SP_CHECK(cusparseSpSV_updateMatrix(I.handle, I.s_l, I.l_val[b].data(), CUSPARSE_SPSV_UPDATE_GENERAL));
        FD_SP_CHECK(cusparseSpSV_updateMatrix(I.handle, I.s_u, I.u_val[b].data(), CUSPARSE_SPSV_UPDATE_GENERAL));
        if (I.s_ut) FD_SP_CHECK(cusparseSpSV_updateMatrix(I.handle, I.s_ut, I.u_val[b].data(), CUSPARSE_SPSV_UPDATE_GENERAL));
    }
    I.in_use = b;
}

int FactorDevice::buffer() const { return impl_->in_use; }

void FactorDevice::solve_permuted(cudaStream_t s) const {
    const Impl& I = *impl_;
    if (I.sn) {   // (b2): y_mid = L^-1 y_in, y_out = L^-T y_mid by the supernodal kernels
        supernodal_forward(*I.sn, I.y_in.data(), const_cast<double*>(I.y_mid.data()), s);
        supernodal_backward(*I.sn, I.y_mid.data(), const_cast<double*>(I.y_out.data()), s);
        return;
    }
    if (!I.handle) return;
    const double one = 1.0;
    FD_SP_CHECK(cusparseSetStream(I.handle, s));
    FD_SP_CHECK(cusparseSpSV_solve(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.L, I.v_in, I.v_mid, CUDA_R_64F,
                                   CUSPARSE_SPSV_ALG_DEFAULT, I.s_l));
    FD_SP_CHECK(cusparseSpSV_solve(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.U, I.v_mid, I.v_out, CUDA_R_64F,
                                   CUSPARSE_SPSV_ALG_DEFAULT, I.s_u));
}

double* FactorDevice::y_in() const { return impl_->y_in.data(); }
const double* FactorDevice::y_out() const { return impl_->y_out.data(); }
const int* FactorDevice::d_iperm() const { return impl_->iperm.data(); }

FactorDevice::SolveTimes FactorDevice::debug_solve_times(cudaStream_t s, int reps) const {
    Impl& I = *impl_;
    SolveTimes t;
    if (I.sn && reps >= 1 && I.n > 0) {   // (b2), Task 9: the forward, the backward and the pair, interleaved round by round
        cudaEvent_t e0 = nullptr, e1 = nullptr;
        CS_CUDA_CHECK(cudaEventCreate(&e0));
        CS_CUDA_CHECK(cudaEventCreate(&e1));
        const auto time_once = [&](int form) {
            CS_CUDA_CHECK(cudaEventRecord(e0, s));
            if (form == 0) supernodal_forward(*I.sn, I.y_in.data(), I.y_mid.data(), s);
            else if (form == 1) supernodal_backward(*I.sn, I.y_mid.data(), I.y_out.data(), s);
            else solve_permuted(s);
            CS_CUDA_CHECK(cudaEventRecord(e1, s));
            CS_CUDA_CHECK(cudaEventSynchronize(e1));
            float ms = 0.f;
            CS_CUDA_CHECK(cudaEventElapsedTime(&ms, e0, e1));
            return ms;
        };
        for (int r = 0; r < 20; ++r) (void)time_once(0), (void)time_once(1), (void)time_once(2);
        std::vector<float> v[3];
        for (int r = 0; r < reps; ++r)
            for (int k = 0; k < 3; ++k) v[k].push_back(time_once(k));
        double med[3];
        for (int k = 0; k < 3; ++k) {
            std::sort(v[k].begin(), v[k].end());
            med[k] = double(v[k][v[k].size() / 2]);
        }
        t.l = med[0], t.u = med[1], t.pair = med[2];
        CS_CUDA_CHECK(cudaEventDestroy(e0));
        CS_CUDA_CHECK(cudaEventDestroy(e1));
        return t;
    }
    if (!I.handle || reps < 1) return t;
    const double one = 1.0;
    FD_SP_CHECK(cusparseSetStream(I.handle, s));
    if (!I.s_ut) {   // the transposed solve on U (U^T = L): its descriptor, buffer and analysis, then U's values in use
        FD_SP_CHECK(cusparseSpSV_createDescr(&I.s_ut));
        size_t sz = 0;
        FD_SP_CHECK(cusparseSpSV_bufferSize(I.handle, CUSPARSE_OPERATION_TRANSPOSE, &one, I.U, I.v_in, I.v_mid, CUDA_R_64F,
                                            CUSPARSE_SPSV_ALG_DEFAULT, I.s_ut, &sz));
        I.buf_ut.resize(std::max<size_t>(sz, 1));
        FD_SP_CHECK(cusparseSpSV_analysis(I.handle, CUSPARSE_OPERATION_TRANSPOSE, &one, I.U, I.v_in, I.v_mid, CUDA_R_64F,
                                          CUSPARSE_SPSV_ALG_DEFAULT, I.s_ut, I.buf_ut.data()));
        FD_SP_CHECK(cusparseSpSV_updateMatrix(I.handle, I.s_ut, I.u_val[I.in_use].data(), CUSPARSE_SPSV_UPDATE_GENERAL));
    }
    cudaEvent_t e0 = nullptr, e1 = nullptr;
    CS_CUDA_CHECK(cudaEventCreate(&e0));
    CS_CUDA_CHECK(cudaEventCreate(&e1));
    const auto time_once = [&](auto&& f) {
        CS_CUDA_CHECK(cudaEventRecord(e0, s));
        f();
        CS_CUDA_CHECK(cudaEventRecord(e1, s));
        CS_CUDA_CHECK(cudaEventSynchronize(e1));
        float ms = 0.f;
        CS_CUDA_CHECK(cudaEventElapsedTime(&ms, e0, e1));
        return ms;
    };
    const auto solve_l = [&] {
        FD_SP_CHECK(cusparseSpSV_solve(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.L, I.v_in, I.v_mid, CUDA_R_64F,
                                       CUSPARSE_SPSV_ALG_DEFAULT, I.s_l));
    };
    const auto solve_u = [&] {
        FD_SP_CHECK(cusparseSpSV_solve(I.handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, I.U, I.v_mid, I.v_out, CUDA_R_64F,
                                       CUSPARSE_SPSV_ALG_DEFAULT, I.s_u));
    };
    const auto solve_ut = [&] {
        FD_SP_CHECK(cusparseSpSV_solve(I.handle, CUSPARSE_OPERATION_TRANSPOSE, &one, I.U, I.v_in, I.v_mid, CUDA_R_64F,
                                       CUSPARSE_SPSV_ALG_DEFAULT, I.s_ut));
    };
    const auto pair = [&] { solve_permuted(s); };
    const auto pair_ut = [&] {
        solve_ut();
        solve_u();
    };
    // a warm-up of 20 rounds, then `reps` rounds, each timing the five forms in turn (interleaved: a drift of the clocks over the
    // measurement falls on all five alike); each form's median
    for (int r = 0; r < 20; ++r) {
        (void)time_once(solve_l), (void)time_once(solve_u), (void)time_once(solve_ut), (void)time_once(pair), (void)time_once(pair_ut);
    }
    std::vector<float> v[5];
    for (int r = 0; r < reps; ++r) {
        v[0].push_back(time_once(solve_l));
        v[1].push_back(time_once(solve_u));
        v[2].push_back(time_once(solve_ut));
        v[3].push_back(time_once(pair));
        v[4].push_back(time_once(pair_ut));
    }
    double med[5];
    for (int k = 0; k < 5; ++k) {
        std::sort(v[k].begin(), v[k].end());
        med[k] = double(v[k][v[k].size() / 2]);
    }
    t.l = med[0], t.u = med[1], t.ut = med[2], t.pair = med[3], t.pair_ut = med[4];
    CS_CUDA_CHECK(cudaEventDestroy(e0));
    CS_CUDA_CHECK(cudaEventDestroy(e1));
    return t;
}

void FactorDevice::debug_spin(cudaStream_t s, double ms) {
    if (!(ms > 0.0)) return;
    const double capped = std::min(ms, 500.0);   // well under Windows' 2 s TDR
    k_spin_ns<<<1, 1, 0, s>>>((unsigned long long)(capped * 1e6));
    CS_CUDA_CHECK(cudaGetLastError());
}

void FactorDevice::debug_u_pattern(std::vector<int>& ptr, std::vector<int>& col) const {
    if (impl_->sn) {   // (b2): no CSR arrays
        ptr.clear();
        col.clear();
        return;
    }
    impl_->u_ptr.download(ptr);
    impl_->u_col.download(col);
}

}  // namespace cs
