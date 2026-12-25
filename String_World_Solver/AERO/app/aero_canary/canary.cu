// canary.cu - see canary.h.
#include "canary.h"
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <couple/air_model.h>
#include <couple/facade_air.h>
#include <linsys/bsr.cuh>
#include <linsys/pcg.cuh>
#include <scene/scene.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace canary {
namespace {

__global__ void k_empty() {}

double median(std::vector<double> v) {
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

double launch_us() {
    cudaStream_t s = nullptr;
    CS_CUDA_CHECK(cudaStreamCreate(&s));
    for (int i = 0; i < 200; ++i) {   // untimed: the host thread and the GPU out of their idle states
        k_empty<<<1, 1, 0, s>>>();
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
    }
    std::vector<double> us;
    us.reserve(2000);
    for (int i = 0; i < 2000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        k_empty<<<1, 1, 0, s>>>();
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    CS_CUDA_CHECK(cudaStreamDestroy(s));
    return median(us);
}

// 2,963 rows on 3 x 2,963 random tets (seed 7): test_bsr_pcg's make_random_scene and make_spd_blocks, margin 1e-3 (ill-conditioned,
// so that 200 iterations do not reach round-off), rel_tol 0: the solve runs its 200 iterations
double pcg_us_per_iter() {
    const int n = 2963;
    cs::Scene s;
    s.n_vertices = s.n_free = s.n_body_vertices = n;
    s.n_tets = 3 * n;
    s.tets.resize(size_t(s.n_tets));
    std::mt19937_64 rng(7);
    std::uniform_int_distribution<int> pick(0, n - 1);
    for (auto& t : s.tets)
        for (int a = 0; a < 4; ++a) {
            bool dup = true;
            while (dup) {
                t[size_t(a)] = pick(rng);
                dup = false;
                for (int k = 0; k < a; ++k) dup = dup || t[size_t(k)] == t[size_t(a)];
            }
        }
    const cs::BsrPattern P = cs::BsrPattern::build(s);
    const std::vector<int> mirror = P.slot_mirror.download(), diag = P.diag_slot.download();
    std::vector<cs::real> blk(9 * size_t(P.n_blocks), cs::real(0));
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    for (int r = 0; r < n; ++r)
        for (int k = P.h_row_ptr[size_t(r)]; k < P.h_row_ptr[size_t(r) + 1]; ++k) {
            const int c = P.h_col_idx[size_t(k)];
            if (c < r) continue;
            if (c == r) {
                const double x01 = u(rng), x02 = u(rng), x12 = u(rng);
                blk[9 * size_t(k) + 1] = blk[9 * size_t(k) + 3] = cs::real(x01);
                blk[9 * size_t(k) + 2] = blk[9 * size_t(k) + 6] = cs::real(x02);
                blk[9 * size_t(k) + 5] = blk[9 * size_t(k) + 7] = cs::real(x12);
            } else {
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j) {
                        const cs::real v = cs::real(u(rng));
                        blk[9 * size_t(k) + 3 * size_t(i) + size_t(j)] = v;
                        blk[9 * size_t(mirror[size_t(k)]) + 3 * size_t(j) + size_t(i)] = v;
                    }
            }
        }
    for (int r = 0; r < n; ++r)
        for (int i = 0; i < 3; ++i) {
            double sum = 0.0;
            for (int k = P.h_row_ptr[size_t(r)]; k < P.h_row_ptr[size_t(r) + 1]; ++k)
                for (int j = 0; j < 3; ++j) sum += std::fabs(double(blk[9 * size_t(k) + 3 * size_t(i) + size_t(j)]));
            blk[9 * size_t(diag[size_t(r)]) + 4 * size_t(i)] = cs::real(sum * 1.001 + 1e-3);
        }
    cs::BsrMatrix A;
    A.init(P);
    A.blocks.upload(blk);
    cs::bsr_build_block_jacobi(A, nullptr);
    std::vector<cs::real3> b(static_cast<size_t>(n));   // not b(size_t(n)): that declares a function
    for (auto& v : b) v = cs::make_real3(cs::real(u(rng)), cs::real(u(rng)), cs::real(u(rng)));
    cs::DeviceArray<cs::real3> db(b), dx(static_cast<size_t>(n));
    cs::Pcg pcg;
    pcg.resize(n);
    cs::PcgOptions opt;
    opt.rel_tol = cs::real(0);
    opt.max_iters = 200;
    const cs::BsrOperator op(A);
    (void)pcg.solve(op, A.diag_inv.data(), db.data(), dx.data(), opt);   // warm-up (module load, occupancy query)
    std::vector<double> per_iter;
    for (int r = 0; r < 7; ++r) {
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        const auto t0 = std::chrono::steady_clock::now();
        const cs::PcgStats st = pcg.solve(op, A.diag_inv.data(), db.data(), dx.data(), opt);
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        if (!st.fused) throw std::runtime_error("canary: the fused PCG did not run (its grid was not co-resident)");
        if (st.iterations < 1) throw std::runtime_error("canary: the PCG ran no iteration");
        per_iter.push_back(us / double(st.iterations));
    }
    return median(per_iter);
}

// the plate's vertices and faces: "v x y z" and "f a b c" lines (1-based), the OBJ the box scene's sheet names
void read_obj(const std::string& path, std::vector<double>& V, std::vector<int>& F) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("canary: cannot open " + path);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string tag;
        ls >> tag;
        if (tag == "v") {
            double x, y, z;
            ls >> x >> y >> z;
            V.insert(V.end(), {x, y, z});
        } else if (tag == "f") {
            for (int k = 0; k < 3; ++k) {
                std::string w;
                ls >> w;
                F.push_back(std::stoi(w.substr(0, w.find('/'))) - 1);
            }
        }
    }
}

double air_ms_per_step(const std::string& root) {
    std::ifstream in(root + "/app/config/air/v2_plate_impulsive_l5.json");
    if (!in) throw std::runtime_error("canary: cannot open app/config/air/v2_plate_impulsive_l5.json");
    nlohmann::json j = nlohmann::json::parse(in, nullptr, true, true);
    const std::string mesh = j["scene"]["box"]["sheets"][0]["mesh"].get<std::string>();
    j["scene"]["box"].erase("sheets");   // the facade's sheet comes through set_sheet
    j["scene"]["box"]["ledger"] = false;
    j["scene"]["dump_stride"] = 0;
    std::vector<double> V;
    std::vector<int> F;
    read_obj(root + "/" + mesh, V, F);
    couple::FacadeAir air(j.dump());
    couple::SheetMesh m;
    m.n_vertices = int(V.size() / 3);
    m.n_triangles = int(F.size() / 3);
    m.triangles = F.data();
    air.set_sheet(m);
    const int nv = m.n_vertices;
    std::vector<double> v(3 * size_t(nv), 0.0);
    for (int i = 0; i < nv; ++i) v[3 * size_t(i) + 2] = 0.2;
    const std::vector<uint8_t> known(size_t(nv), 1);   // prescribed: the plate's crossings are solid faces, the commit one solve
    cs::DeviceArray<double> dx(V.size()), dv(v);
    cs::DeviceArray<uint8_t> dk(known);
    const double h = 1e-3;
    std::vector<double> ms;
    const int untimed = 6, timed = 7;   // the first 6 steps fill the flow-map ring (flowmap_stride 5): their work grows step by step
    for (int k = 0; k < untimed + timed; ++k) {
        std::vector<double> x(V);
        for (int i = 0; i < nv; ++i) x[3 * size_t(i) + 2] += 0.2 * h * k;
        dx.upload(x);
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        const auto t0 = std::chrono::steady_clock::now();
        couple::SheetState st;
        st.d_x = dx.data();
        st.d_v = dv.data();
        st.d_known = dk.data();
        air.begin_step(h * k, h, st);
        (void)air.commit(nullptr, nullptr);   // no Robin wall (all vertices known)
        CS_CUDA_CHECK(cudaDeviceSynchronize());
        if (k >= untimed) ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    return median(ms);
}

}  // namespace

Result run(const std::string& root) {
    Result r;
    r.air_ms_per_step = air_ms_per_step(root);   // the longest first: the GPU leaves its idle clocks before the short measures
    r.pcg_us_per_iter = pcg_us_per_iter();
    r.launch_us = launch_us();
    return r;
}

std::string to_json(const Result& r) {
    char buf[160];
    std::snprintf(buf, sizeof buf, "{\"launch_us\": %.6g, \"pcg_us_per_iter\": %.6g, \"air_ms_per_step\": %.6g}", r.launch_us,
                  r.pcg_us_per_iter, r.air_ms_per_step);
    return buf;
}

}  // namespace canary
