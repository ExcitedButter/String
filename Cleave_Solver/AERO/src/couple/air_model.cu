// air_model.cu - AirModel's default device calls (S7 section 9.2, the plan's Task 10); see air_model.h. Download, call the host
// version, upload, each synchronously: a model without device state of its own (MockAir) serves the driver's device calls this way.
// C++20 and CUDA like the rest of aero_couple; it includes air_model.h and the contact solver's cuda_check.h, nothing of src/air.
#include "couple/air_model.h"
#include "core/cuda_check.h"
#include <cuda_runtime.h>
#include <algorithm>
#include <stdexcept>
#include <vector>

namespace couple {

AirModel::~AirModel() {
    if (d_walls_) cudaFree(d_walls_);   // a destructor: an error is left for the next check
}

DeviceWallList AirModel::walls_device() const {
    const WallList list = walls();
    DeviceWallList out;
    out.n = list.n;
    if (list.n <= 0) return out;
    const size_t n = size_t(list.n);
    if (n > d_walls_capacity_) {   // grown to half again the walls needed, kept until the model's destruction
        if (d_walls_) CS_CUDA_CHECK(cudaFree(d_walls_));
        d_walls_ = nullptr;
        d_walls_capacity_ = 0;
        const size_t capacity = n + n / 2;
        CS_CUDA_CHECK(cudaMalloc(&d_walls_, capacity * sizeof(Wall)));
        d_walls_capacity_ = capacity;
    }
    CS_CUDA_CHECK(cudaMemcpy(d_walls_, list.host_walls, n * sizeof(Wall), cudaMemcpyHostToDevice));
    out.d_walls = d_walls_;
    return out;
}

void AirModel::robin_solve_device(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, double tol, int warm) {
    // S7 phase 2 Task 3: a host model has no warm start: the call solves cold (warm 0 or 1)
    if (warm != 0 && warm != 1) throw std::invalid_argument("AirModel::robin_solve_device: warm must be 0 or 1");
    if (!(tol > 0)) throw std::invalid_argument("AirModel::robin_solve_device: tol must be > 0");
    const int n = walls().n;   // the model's own tolerance governs its host call
    std::vector<double> s(size_t(std::max(n, 0))), b(size_t(std::max(n, 0))), J(size_t(std::max(n, 0))), nu(size_t(std::max(n, 0)));
    if (n > 0) {
        CS_CUDA_CHECK(cudaMemcpy(s.data(), d_sigma, sizeof(double) * size_t(n), cudaMemcpyDeviceToHost));
        CS_CUDA_CHECK(cudaMemcpy(b.data(), d_beta, sizeof(double) * size_t(n), cudaMemcpyDeviceToHost));
    }
    SolveInfo info;
    robin_solve(s.data(), b.data(), J.data(), nu.data(), &info);
    host_solves_.push_back(info);   // record_solves' source for a model without a device record
    if (n > 0) {
        if (d_J) CS_CUDA_CHECK(cudaMemcpy(d_J, J.data(), sizeof(double) * size_t(n), cudaMemcpyHostToDevice));
        if (d_nu) CS_CUDA_CHECK(cudaMemcpy(d_nu, nu.data(), sizeof(double) * size_t(n), cudaMemcpyHostToDevice));
    }
}

// S7 phase 2 Task 3: the device tolerance downloaded (one synchronisation, as every default device call of a host model)
void AirModel::robin_solve_device_at(const double* d_sigma, const double* d_beta, double* d_J, double* d_nu, const double* d_tol, int warm) {
    if (!d_tol) throw std::invalid_argument("AirModel::robin_solve_device_at: d_tol is required (the tolerance as a device double)");
    double tol;
    CS_CUDA_CHECK(cudaMemcpy(&tol, d_tol, sizeof tol, cudaMemcpyDeviceToHost));
    robin_solve_device(d_sigma, d_beta, d_J, d_nu, tol, warm);
}

void AirModel::robin_reference_device(const double*, const double*, double*, int*) {
    throw std::logic_error("AirModel: the Robin calibration's reference solve needs the air's device path");
}

void AirModel::warm_start_J_device(double* d_J0) const {
    const int n = walls().n;
    std::vector<double> J0(size_t(std::max(n, 0)));
    warm_start_J(J0.data());
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(d_J0, J0.data(), sizeof(double) * size_t(n), cudaMemcpyHostToDevice));
}

void AirModel::probe_device(double* d_m_a) {
    const int n = walls().n;
    std::vector<double> m_a(size_t(std::max(n, 0)));
    probe(m_a.data());
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(d_m_a, m_a.data(), sizeof(double) * size_t(n), cudaMemcpyHostToDevice));
}

int AirModel::record_solves(const void*, SolveInfo* out, int cap) const {
    if (out == nullptr && cap > 0) throw std::invalid_argument("AirModel::record_solves: out is null and cap > 0");
    const int count = int(host_solves_.size());
    for (int k = 0; k < count && k < cap; ++k) out[k] = host_solves_[size_t(k)];
    return count;
}

void AirModel::commit_device(const double* d_w_c, double* d_J_c) {
    commit_pending_ = false;
    const int n = walls().n;
    std::vector<double> w(size_t(std::max(n, 0))), J(size_t(std::max(n, 0)));
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(w.data(), d_w_c, sizeof(double) * size_t(n), cudaMemcpyDeviceToHost));
    pending_commit_ = commit(w.data(), J.data());   // throws as commit does (the mock's injected failure among them)
    commit_pending_ = true;
    if (n > 0 && d_J_c) CS_CUDA_CHECK(cudaMemcpy(d_J_c, J.data(), sizeof(double) * size_t(n), cudaMemcpyHostToDevice));
}

CommitInfo AirModel::finish_step(const void*) {
    if (!commit_pending_) throw std::logic_error("AirModel::finish_step: no commit_device before it");
    commit_pending_ = false;
    return pending_commit_;
}

}  // namespace couple
