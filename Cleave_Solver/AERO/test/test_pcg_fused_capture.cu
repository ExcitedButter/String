// S7 section 4.6.1 item 4 and S2 (the plan's Task 4): a cooperative kernel inside a stream capture. (a) a cooperative kernel with
// grid.sync() at the fused PCG's size (186 blocks of 256) captured with cudaLaunchCooperativeKernel and replayed: its result equals the
// direct launch's; (b) the captured graph rebuilt with another grid size (as the Newton graph is when the pair counts change, S2):
// cudaGraphExecUpdate's verdict, and either way (updated or re-instantiated) the replay equals a direct launch at that size; a refused
// capture: the error is recorded and the stream still runs the direct launch to the same result. In (b) the block partials are set to a
// byte pattern before the replay: the replay at the new size writes the first blocks / 2 of them and leaves the next one as it was
// (186 and 93 blocks give the same sum bit for bit here, so the sum alone cannot tell the sizes apart). (c) the fused PCG itself inside
// a Newton-step-like capture: the iterate bit for bit (the plan's Task 14). The findings go to output/test/s7_pcg_capture.json.
#undef NDEBUG
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <linsys/bsr.cuh>
#include <linsys/pcg.cuh>
#include <scene/scene.h>
#include <nlohmann/json.hpp>
#include <cooperative_groups.h>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace cg = cooperative_groups;

namespace {

using cs::real;
using cs::real3;

// copied verbatim from test/test_bsr_pcg.cu:52-76 (P-R11: a test helper copied from an existing test)
cs::Scene make_random_scene(int n_vertices, int n_free, int n_tets, std::uint64_t seed)
{
    cs::Scene s;
    s.n_vertices = n_vertices;
    s.n_free = n_free;
    s.n_body_vertices = n_vertices;
    s.n_tets = n_tets;
    s.tets.resize(static_cast<std::size_t>(n_tets));
    std::mt19937_64 rng(seed);
    std::uniform_int_distribution<int> pick(0, n_vertices - 1);
    for (int t = 0; t < n_tets; ++t) {
        std::array<int, 4> v{};
        for (int a = 0; a < 4; ++a) {
            bool dup = true;
            while (dup) {
                v[a] = pick(rng);
                dup = false;
                for (int k = 0; k < a; ++k) dup = dup || (v[k] == v[a]);
            }
        }
        s.tets[static_cast<std::size_t>(t)] = v;
    }
    return s;
}

// copied verbatim from test/test_bsr_pcg.cu:222-260 (P-R11)
std::vector<real> make_spd_blocks(const cs::BsrPattern& P, std::uint64_t seed, double margin = 0.10)
{
    const int n = P.n_rows;
    const std::vector<int> mirror = P.slot_mirror.download();
    const std::vector<int> diag = P.diag_slot.download();
    std::vector<real> blk(9 * static_cast<std::size_t>(P.n_blocks), real(0));
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);

    for (int r = 0; r < n; ++r)
        for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s) {
            const int c = P.h_col_idx[s];
            if (c < r) continue;  // written through its mirror
            if (c == r) {         // symmetric, diagonal entries filled in below
                const double x01 = u(rng), x02 = u(rng), x12 = u(rng);
                blk[9 * s + 1] = blk[9 * s + 3] = static_cast<real>(x01);
                blk[9 * s + 2] = blk[9 * s + 6] = static_cast<real>(x02);
                blk[9 * s + 5] = blk[9 * s + 7] = static_cast<real>(x12);
            } else {
                const int m = mirror[s];
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j) {
                        const real v = static_cast<real>(u(rng));
                        blk[9 * s + 3 * i + j] = v;
                        blk[9 * m + 3 * j + i] = v;  // transpose into the mirror
                    }
            }
        }

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    for (int r = 0; r < n; ++r)
        for (int i = 0; i < 3; ++i) {
            double abs_sum = 0.0;
            for (int s = P.h_row_ptr[r]; s < P.h_row_ptr[r + 1]; ++s)
                for (int j = 0; j < 3; ++j) abs_sum += std::fabs(static_cast<double>(blk[9 * s + 3 * i + j]));
            blk[9 * diag[r] + 3 * i + i] = static_cast<real>(abs_sum * (1.0 + margin * (0.5 + u01(rng))) + 1e-3);
        }
    return blk;
}

}  // namespace

__global__ void k_scale3(int n, double s, cs::real3* x) {   // x *= s: by 1.0, the identity, so that the capture has a launch on each side
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) x[i] = cs::make_real3(x[i].x * s, x[i].y * s, x[i].z * s);
}

__global__ void k_coop_sum(const double* in, double* part, double* out, int n) {
    cg::grid_group grid = cg::this_grid();
    double acc = 0.0;
    for (int i = blockIdx.x * blockDim.x + threadIdx.x; i < n; i += gridDim.x * blockDim.x) acc += in[i];
    __shared__ double sh[256];
    sh[threadIdx.x] = acc;
    __syncthreads();
    for (int w = 128; w > 0; w >>= 1) {
        if (threadIdx.x < w) sh[threadIdx.x] += sh[threadIdx.x + w];
        __syncthreads();
    }
    if (threadIdx.x == 0) part[blockIdx.x] = sh[0];
    grid.sync();
    if (blockIdx.x == 0 && threadIdx.x == 0) {
        double s = 0.0;
        for (int b = 0; b < int(gridDim.x); ++b) s += part[b];
        *out = s;
    }
}

int main() {
    nlohmann::json out;
    int driver = 0, runtime = 0;
    CS_CUDA_CHECK(cudaDriverGetVersion(&driver));
    CS_CUDA_CHECK(cudaRuntimeGetVersion(&runtime));
    out["cuda_driver_api"] = driver;
    out["cuda_runtime"] = runtime;
    const int n = 8889, blocks = 186;
    double *in = nullptr, *part = nullptr, *res = nullptr;
    CS_CUDA_CHECK(cudaMalloc(&in, sizeof(double) * n));
    CS_CUDA_CHECK(cudaMalloc(&part, sizeof(double) * 512));
    CS_CUDA_CHECK(cudaMalloc(&res, sizeof(double)));
    std::vector<double> h(n);
    for (int i = 0; i < n; ++i) h[size_t(i)] = 1.0 / (1.0 + i);
    CS_CUDA_CHECK(cudaMemcpy(in, h.data(), sizeof(double) * n, cudaMemcpyHostToDevice));
    cudaStream_t s = nullptr;
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&s, cudaStreamDefault));
    int nn = n;
    void* args[] = {&in, &part, &res, &nn};
    CS_CUDA_CHECK(cudaLaunchCooperativeKernel((const void*)k_coop_sum, dim3(blocks), dim3(256), args, 0, s));
    double direct = 0.0;
    CS_CUDA_CHECK(cudaMemcpyAsync(&direct, res, sizeof(double), cudaMemcpyDeviceToHost, s));
    CS_CUDA_CHECK(cudaStreamSynchronize(s));
    // (a) captured
    cudaGraph_t g = nullptr;
    cudaGraphExec_t e = nullptr;
    CS_CUDA_CHECK(cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal));
    const cudaError_t launched = cudaLaunchCooperativeKernel((const void*)k_coop_sum, dim3(blocks), dim3(256), args, 0, s);
    const cudaError_t ended = cudaStreamEndCapture(s, &g);
    const cudaError_t inst = (launched == cudaSuccess && ended == cudaSuccess) ? cudaGraphInstantiate(&e, g, 0) : cudaErrorUnknown;
    const bool captured = inst == cudaSuccess;
    const cudaError_t why = launched != cudaSuccess ? launched : ended != cudaSuccess ? ended : inst;
    (void)cudaGetLastError();
    out["cooperative_capture"] = captured;
    std::printf("(a) a cooperative launch inside a capture: %s\n", captured ? "captured" : cudaGetErrorString(why));
    if (captured) {
        CS_CUDA_CHECK(cudaMemset(res, 0, sizeof(double)));
        CS_CUDA_CHECK(cudaGraphLaunch(e, s));
        double replay = 0.0;
        CS_CUDA_CHECK(cudaMemcpyAsync(&replay, res, sizeof(double), cudaMemcpyDeviceToHost, s));
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        std::printf("(a) the replay: %.17g, the direct launch: %.17g\n", replay, direct);
        assert(replay == direct);
        // (b) another grid size through an update
        cudaGraph_t g2 = nullptr;
        CS_CUDA_CHECK(cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal));
        CS_CUDA_CHECK(cudaLaunchCooperativeKernel((const void*)k_coop_sum, dim3(blocks / 2), dim3(256), args, 0, s));
        CS_CUDA_CHECK(cudaStreamEndCapture(s, &g2));
        cudaGraphExecUpdateResultInfo info{};
        const cudaError_t update = cudaGraphExecUpdate(e, g2, &info);
        const bool updated = update == cudaSuccess;
        (void)cudaGetLastError();
        if (!updated) {   // the fallback Task 14 takes: re-instantiate at the new grid
            CS_CUDA_CHECK(cudaGraphExecDestroy(e));
            CS_CUDA_CHECK(cudaGraphInstantiate(&e, g2, 0));
            out["cooperative_update_error"] = cudaGetErrorName(update);
            out["cooperative_update_result"] = int(info.result);
        }
        out["cooperative_update_grid"] = updated;
        std::printf("(b) the cooperative node's grid changed by cudaGraphExecUpdate: %s\n", updated ? "updated" : "refused (re-instantiated)");
        double half_direct = 0.0, half_replay = 0.0;
        CS_CUDA_CHECK(cudaLaunchCooperativeKernel((const void*)k_coop_sum, dim3(blocks / 2), dim3(256), args, 0, s));
        CS_CUDA_CHECK(cudaMemcpyAsync(&half_direct, res, sizeof(double), cudaMemcpyDeviceToHost, s));
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        CS_CUDA_CHECK(cudaMemset(res, 0, sizeof(double)));
        CS_CUDA_CHECK(cudaMemset(part, 0xff, sizeof(double) * 512));
        CS_CUDA_CHECK(cudaGraphLaunch(e, s));
        CS_CUDA_CHECK(cudaMemcpyAsync(&half_replay, res, sizeof(double), cudaMemcpyDeviceToHost, s));
        double edge[2] = {0.0, 0.0};   // the partials of blocks blocks / 2 - 1 and blocks / 2
        CS_CUDA_CHECK(cudaMemcpyAsync(edge, part + blocks / 2 - 1, sizeof(edge), cudaMemcpyDeviceToHost, s));
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        unsigned long long pattern = 0, last = 0, next = 0;
        std::memset(&pattern, 0xff, sizeof(pattern));
        std::memcpy(&last, &edge[0], sizeof(last));
        std::memcpy(&next, &edge[1], sizeof(next));
        const bool ran_half = last != pattern && next == pattern;
        out["cooperative_update_grid_applied"] = ran_half;
        std::printf("(b) the replay at %d blocks: %.17g, the direct launch: %.17g; block %d's partial %s, block %d's %s\n", blocks / 2,
                    half_replay, half_direct, blocks / 2 - 1, last != pattern ? "written" : "NOT written", blocks / 2,
                    next == pattern ? "untouched" : "WRITTEN");
        assert(half_replay == half_direct && ran_half);
        CS_CUDA_CHECK(cudaGraphDestroy(g2));
        CS_CUDA_CHECK(cudaGraphExecDestroy(e));
    } else {   // refused: recorded, and the stream still runs the direct launch to the same result
        assert(why != cudaSuccess);
        double again = 0.0;
        CS_CUDA_CHECK(cudaLaunchCooperativeKernel((const void*)k_coop_sum, dim3(blocks), dim3(256), args, 0, s));
        CS_CUDA_CHECK(cudaMemcpyAsync(&again, res, sizeof(double), cudaMemcpyDeviceToHost, s));
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        assert(again == direct);
        out["cooperative_capture_error"] = cudaGetErrorName(why);
    }
    // (c) the fused PCG inside a Newton-step-like capture on its own stream (a launch, solve_async, a launch), against a direct solve
    // of the same system: the iterate bit for bit (S2: the Newton graph holds this launch when (a) captured)
    if (captured) {
        const cs::Scene scene = make_random_scene(560, 500, 1500, 0xBEEFu);
        const cs::BsrPattern P = cs::BsrPattern::build(scene);
        cs::BsrMatrix A;
        A.init(P);
        A.blocks.upload(make_spd_blocks(P, 0x777u));
        cs::bsr_build_block_jacobi(A, nullptr);
        const int rows = P.n_rows;
        const std::vector<real3> b(size_t(rows), real3{1, 0.5, 0.25});
        cs::DeviceArray<real3> d_b(b), d_x1(static_cast<size_t>(rows)), d_x2(static_cast<size_t>(rows));   // not size_t(rows): the most vexing parse
        cs::BsrOperator op(A);
        cs::Pcg pcg;
        cs::PcgOptions opt;
        opt.rel_tol = real(1e-8);
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), d_b.data(), d_x1.data(), opt);
        assert(st.fused && pcg.prepare_async(op, opt));
        cudaGraph_t gn = nullptr;
        cudaGraphExec_t en = nullptr;
        CS_CUDA_CHECK(cudaStreamBeginCapture(pcg.stream(), cudaStreamCaptureModeThreadLocal));
        k_scale3<<<(rows + 255) / 256, 256, 0, pcg.stream()>>>(rows, 1.0, d_b.data());
        pcg.solve_async(A.diag_inv.data(), d_b.data(), d_x2.data(), opt);
        k_scale3<<<(rows + 255) / 256, 256, 0, pcg.stream()>>>(rows, 1.0, d_x2.data());
        CS_CUDA_CHECK(cudaStreamEndCapture(pcg.stream(), &gn));
        CS_CUDA_CHECK(cudaGraphInstantiate(&en, gn, 0));
        CS_CUDA_CHECK(cudaGraphLaunch(en, pcg.stream()));
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg.stream()));
        const std::vector<real3> x1 = d_x1.download(), x2 = d_x2.download();
        const bool same = std::memcmp(x1.data(), x2.data(), sizeof(real3) * x1.size()) == 0;
        std::printf("(c) the fused PCG inside a capture: %s (%d rows, %d iterations, %d blocks)\n",
                    same ? "the iterate bit for bit" : "DIFFERS", rows, st.iterations, pcg.async_blocks());
        assert(same);
        out["fused_pcg_in_capture"] = true;
        (void)cudaGraphExecDestroy(en);
        (void)cudaGraphDestroy(gn);
    }
    if (g) CS_CUDA_CHECK(cudaGraphDestroy(g));
    std::ofstream(std::string(CS_TEST_OUTPUT_DIR) + "s7_pcg_capture.json") << out.dump(1) << "\n";
    std::printf("test_pcg_fused_capture: OK\n");
    return 0;
}
