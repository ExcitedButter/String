// sheet_record_device.cu - S7 D6 (the plan's Task 17): the sheet record on the device; see sheet_record_device.cuh.
#include "couple/sheet_record_device.cuh"
#include "core/cuda_check.h"

namespace couple {

namespace {

constexpr int kRecordBlock = 256;

// coupled_run.cu's sheet_record on one block: per thread the vertices i = t, t + 256, ... in order (m, m x, m v summed with __dadd_rn /
// __dmul_rn: no contraction), then a fixed tree; the speed |v_i| the host's vi[0]*vi[0] + vi[1]*vi[1] + vi[2]*vi[2] in its order, its
// largest finite value kept as std::max keeps it (a maximum is order-free: speed_max is the host's exactly); finite the AND of isfinite
// over the six components
__global__ void k_sheet_record(const cs::real3* __restrict__ x, const cs::real3* __restrict__ v, const cs::real* __restrict__ mass,
                               int n_free, SheetRecordDevice* __restrict__ out) {
    __shared__ double sh[8][kRecordBlock];   // m, m x (3), m v (3), the largest finite speed
    __shared__ int sf[kRecordBlock];
    double acc[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    int finite = 1;
    for (int i = threadIdx.x; i < n_free; i += blockDim.x) {
        const double m = static_cast<double>(mass[i]);
        const double xi[3] = {static_cast<double>(x[i].x), static_cast<double>(x[i].y), static_cast<double>(x[i].z)};
        const double vi[3] = {static_cast<double>(v[i].x), static_cast<double>(v[i].y), static_cast<double>(v[i].z)};
        acc[0] = __dadd_rn(acc[0], m);
        for (int c = 0; c < 3; ++c) {
            finite = finite && isfinite(xi[c]) && isfinite(vi[c]);
            acc[1 + c] = __dadd_rn(acc[1 + c], __dmul_rn(m, xi[c]));
            acc[4 + c] = __dadd_rn(acc[4 + c], __dmul_rn(m, vi[c]));
        }
        const double speed = sqrt(__dadd_rn(__dadd_rn(__dmul_rn(vi[0], vi[0]), __dmul_rn(vi[1], vi[1])), __dmul_rn(vi[2], vi[2])));
        if (isfinite(speed)) acc[7] = (acc[7] < speed) ? speed : acc[7];   // std::max(speed_max, speed), coupled_run.cu's sheet_record
    }
    for (int k = 0; k < 8; ++k) sh[k][threadIdx.x] = acc[k];
    sf[threadIdx.x] = finite;
    __syncthreads();
    for (int w = blockDim.x / 2; w > 0; w >>= 1) {
        if (threadIdx.x < w) {
            for (int k = 0; k < 7; ++k) sh[k][threadIdx.x] = __dadd_rn(sh[k][threadIdx.x], sh[k][threadIdx.x + w]);
            sh[7][threadIdx.x] = (sh[7][threadIdx.x] < sh[7][threadIdx.x + w]) ? sh[7][threadIdx.x + w] : sh[7][threadIdx.x];
            sf[threadIdx.x] = sf[threadIdx.x] && sf[threadIdx.x + w];
        }
        __syncthreads();
    }
    if (threadIdx.x == 0) {
        for (int c = 0; c < 3; ++c) out->x[c] = sh[1 + c][0], out->v[c] = sh[4 + c][0];
        out->m_sum = sh[0][0], out->speed_max = sh[7][0], out->finite = sf[0], out->pad = 0;
    }
}

}  // namespace

void sheet_record_device(const cs::real3* x, const cs::real3* v, const cs::real* mass, int n_free, SheetRecordDevice* d_out,
                         cudaStream_t s) {
    k_sheet_record<<<1, kRecordBlock, 0, s>>>(x, v, mass, n_free, d_out);
    CS_CUDA_KERNEL_CHECK();
}

SheetRecord to_sheet_record(const SheetRecordDevice& d) {   // coupled_run.cu's sheet_record, its division by m_sum
    SheetRecord s;
    for (int c = 0; c < 3; ++c) {
        s.x[c] = d.m_sum > 0.0 ? d.x[c] / d.m_sum : 0.0;
        s.v[c] = d.m_sum > 0.0 ? d.v[c] / d.m_sum : 0.0;
    }
    s.speed_max = d.speed_max;
    s.finite = d.finite != 0;
    return s;
}

}  // namespace couple
