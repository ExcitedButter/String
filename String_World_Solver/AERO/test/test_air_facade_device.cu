// S7 section 9.2 (the plan's Task 10): the facade's device calls on test_air_facade's scene (a 1 m open box, a 0.2 m/s stream along z,
// the 10 x 10 cm plate held at the centre, L_b 5), at step 2 (so that the warm start has a previous commit):
// (i) walls_device() downloaded equals walls() byte for byte; (ii) robin_solve (host arrays) and then robin_solve_device on the same
// sigma~ and beta give J and nu bit for bit (a repeated solve in one step is repeatable, test_air_facade (b)), and the record's second
// slot - the device call's, read through record_solves - holds the same SolveInfo as the host call's, as does the sweep words' copy
// (robin_sweep_words_device); (iii) warm_start_J_device equals warm_start_J; (iv) probe_device:
// m_a finite and >= 0 with a positive sum, a second probe refused as probe's is; (v) robin_solve_device(..., 1e-6, 2) and
// (..., 0.0, 0), and robin_solve_device_at without d_tol, refused with std::invalid_argument naming "warm", "tol" and "d_tol" (S7 phase 2
// Task 3: warm 1 is a warm start now); (vi) S7 phase 2 Task 10: step 2 commits through
// commit_device (a step without a pocket: the device path) and finish_step on the record's download: the record's commit slot (its
// StepRecord::commit, from step_record_device()) equals finish_step's CommitInfo.solve, the leak 0, commit_on_device 1.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// This file includes air_facade.h, the standard library and the CUDA runtime, and links the target air_facade only
// (test/CMakeLists.txt), as test_air_facade does. Its constants, scene text, OBJ reader, device helpers and throw checks are
// test_air_facade.cu's (copied verbatim with that file's includes, its lines 48-179 at 0f65a1e; P-R11), less the three this test does
// not use (kRingSteps, AllFinite, MaxAbs: S7 Task 11, folded from Task 10's review M-8). S7 phase 2 Task 10: air_step_record.h too (the
// record's layout, the standard library only, in air_facade's include directory) for (vi).
#include "air_facade.h"
#include "air_step_record.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_facade";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
constexpr double kStep = 1.0 / 200;
constexpr double kSigma = 0.08;   // sigma_s, kg/m^2
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

static bool Contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

static void CheckCuda(cudaError_t e, const char* what) {
    if (e != cudaSuccess) std::fprintf(stderr, "%s: %s\n", what, cudaGetErrorString(e));
    assert(e == cudaSuccess);
}

// ------------------------------------------------------------------------------------------------------------ the scene and the sheet

// the scene as JSON text; out is written into the driver's output_base_dir (forward slashes, no character to escape), and
// extra_box (members followed by a comma) goes first into scene.box
static std::string SceneJson(const fs::path& out, const std::string& extra_box = "") {
    const std::string dir = out.generic_string();
    assert(dir.find_first_of("\"\\") == std::string::npos);
    return R"({
  "simulator": "euler",
  "driver": {"cfl": 0.5, "fps": 200, "first_frame": 0, "last_frame": 1, "min_step_frame_fraction": 0.0,
             "output_base_dir": ")" + dir + R"(", "queue_size": 10, "snapshot_stride": 0},
  "scene": {"test": "box", "coarse_level": 1, "fine_level": 5, "flowmap_stride": 5, "refine_threshold": 0.1, "gravity": 0.0,
            "particle_life": 0.5, "sdf_isovalue": 0.025, "reserve_particles_m": 1, "dump_stride": 0,
            "box": {)" + extra_box + R"("domain_tiles": [1, 1, 1], "inflow_velocity": [0.0, 0.0, 0.2], "rho": 1.2, "band_cells": 2, "dump_format": 2,
                    "boundary": {"x-": "open", "x+": "open", "y-": "open", "y+": "open", "z-": "open", "z+": "open"},
                    "refine": {"boxes": [{"min": [0.44, 0.44, 0.47], "max": [0.56, 0.56, 0.53]}], "initial": true}}}
})";
}

// an OBJ's "v x y z" and "f a b c" lines (1-based vertex ids; a "/..." suffix ignored), every other line skipped
struct Obj {
    std::vector<double> x;   // 3 per vertex
    std::vector<int> tris;   // 3 per triangle, 0-based
};
static Obj ReadObj(const fs::path& path) {
    std::ifstream in(path);
    assert(in.good());
    Obj obj;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream s(line);
        std::string tag;
        s >> tag;
        if (tag == "v") {
            double p[3];
            s >> p[0] >> p[1] >> p[2];
            assert(!s.fail());
            obj.x.insert(obj.x.end(), p, p + 3);
        } else if (tag == "f") {
            std::string id[3];
            s >> id[0] >> id[1] >> id[2];
            assert(!s.fail());
            for (const std::string& v : id) obj.tris.push_back(std::stoi(v) - 1);
        }
    }
    return obj;
}

// a device copy of n values
template <class T> static T* ToDevice(const std::vector<T>& host) {
    T* d = nullptr;
    CheckCuda(cudaMalloc(&d, host.size() * sizeof(T)), "cudaMalloc");
    CheckCuda(cudaMemcpy(d, host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice), "cudaMemcpy");
    return d;
}

// ------------------------------------------------------------------------------------------------------------ misuse

static int g_misuse = 0;   // the misuses checked

// f must throw E (std::logic_error or std::invalid_argument) whose message holds every part
template <class E, class F> static void ExpectThrow(const char* what, std::initializer_list<const char*> parts, F&& f) {
    ++g_misuse;
    try {
        f();
    } catch (const E& e) {
        bool ok = true;
        for (const char* p : parts) ok = ok && Contains(e.what(), p);
        if (!ok) std::fflush(stdout), std::fprintf(stderr, "%s: the message: %s\n", what, e.what());
        assert(ok);
        return;
    } catch (const std::exception& e) {
        std::fflush(stdout), std::fprintf(stderr, "%s: another exception: %s\n", what, e.what());
        assert(false);
    }
    std::fflush(stdout), std::fprintf(stderr, "%s: no exception\n", what);
    assert(false);
}
template <class F> static void ExpectLogic(const char* what, std::initializer_list<const char*> parts, F&& f) {
    ExpectThrow<std::logic_error>(what, parts, f);
}

// ------------------------------------------------------------------------------------------------------------ a step

struct Totals {
    int steps = 0, walls = 0, components = 0;
    double max_J = 0, max_J0 = 0, sum_m_a = 0, h_min = std::numeric_limits<double>::infinity(), h_max = 0;
    double warm_vs_J_c = 0;   // steps 2 to 6: max |J0 - the previous J_c| / max |the previous J_c|
};


// ------------------------------------------------------------------------------------------------------------ main

int main() {
    // test_air_facade.cu's set-up: the plate at rest, its sheet state, the scene and the facade
    fs::create_directories(kOut);
    const Obj plate = ReadObj(kPlate10);
    const int nv = int(plate.x.size() / 3), nt = int(plate.tris.size() / 3);
    double* d_x = ToDevice(plate.x);
    double* d_v = ToDevice(std::vector<double>(plate.x.size(), 0.0));
    uint8_t* d_known = ToDevice(std::vector<uint8_t>(nv, 0));
    air::SheetMesh mesh;
    mesh.n_vertices = nv, mesh.n_triangles = nt, mesh.triangles = plate.tris.data();
    air::SheetState state;
    state.d_x = d_x, state.d_v = d_v, state.d_known = d_known;
    const std::string json = SceneJson(kOut / "device");
    air::SceneDesc desc;
    desc.json_text = json.c_str();
    air::Air facade(desc);
    facade.set_sheet(mesh);
    double t = 0, h = std::min(kStep, facade.initial_dt_cfl());
    for (int n = 1; n <= 2; ++n) {
        (void)facade.begin_step(t, h, state);
        const air::WallList walls = facade.walls();
        const int nw = walls.n;
        assert(nw > 0);
        std::vector<double> sigma(nw), beta(nw), J(nw), nu(nw);
        for (int w = 0; w < nw; ++w)
            sigma[w] = -0.02 * walls.host_walls[w].tau, beta[w] = kSigma * walls.host_walls[w].area * std::fabs(walls.host_walls[w].tau);
        air::SolveInfo host_info;
        facade.robin_solve(sigma.data(), beta.data(), J.data(), nu.data(), &host_info);
        if (n == 2) {
            const air::DeviceWallList dw = facade.walls_device();                                                                 // (i)
            assert(dw.n == nw);
            std::vector<air::Wall> down(nw);
            CheckCuda(cudaMemcpy(down.data(), dw.d_walls, sizeof(air::Wall) * nw, cudaMemcpyDeviceToHost), "walls_device");
            assert(std::memcmp(down.data(), walls.host_walls, sizeof(air::Wall) * nw) == 0);
            double* d_sigma = ToDevice(sigma);                                                                                    // (ii)
            double* d_beta = ToDevice(beta);
            double* d_J = ToDevice(std::vector<double>(nw, kNaN));
            double* d_nu = ToDevice(std::vector<double>(nw, kNaN));
            facade.robin_solve_device(d_sigma, d_beta, d_J, d_nu, 1e-6, 0);
            std::vector<double> Jd(nw), nud(nw);
            CheckCuda(cudaMemcpy(Jd.data(), d_J, sizeof(double) * nw, cudaMemcpyDeviceToHost), "J");
            CheckCuda(cudaMemcpy(nud.data(), d_nu, sizeof(double) * nw, cudaMemcpyDeviceToHost), "nu");
            assert(std::memcmp(Jd.data(), J.data(), sizeof(double) * nw) == 0 && std::memcmp(nud.data(), nu.data(), sizeof(double) * nw) == 0);
            std::vector<unsigned char> rec(facade.step_record_bytes());
            assert(!rec.empty());
            CheckCuda(cudaMemcpy(rec.data(), facade.step_record_device(), rec.size(), cudaMemcpyDeviceToHost), "the record");
            air::SolveInfo slots[4];
            assert(facade.record_solves(rec.data(), slots, 4) == 2);
            assert(slots[1].iters == host_info.iters && slots[1].converged == host_info.converged && slots[1].residual == host_info.residual);
            air::RobinSweepWords words;
            CheckCuda(cudaMemcpy(&words, facade.robin_sweep_words_device(), sizeof(words), cudaMemcpyDeviceToHost), "the sweep words");
            assert(words.solve.iters == host_info.iters && words.solve.residual == host_info.residual && words.nu_bad_wall == 0x7FFFFFFF);
            std::vector<double> J0(nw), J0d(nw);                                                                                  // (iii)
            facade.warm_start_J(J0.data());
            double* d_J0 = ToDevice(std::vector<double>(nw, kNaN));
            facade.warm_start_J_device(d_J0);
            CheckCuda(cudaMemcpy(J0d.data(), d_J0, sizeof(double) * nw, cudaMemcpyDeviceToHost), "J0");
            assert(std::memcmp(J0.data(), J0d.data(), sizeof(double) * nw) == 0);
            double* d_m_a = ToDevice(std::vector<double>(nw, kNaN));                                                              // (iv)
            facade.probe_device(d_m_a);
            std::vector<double> m_a(nw);
            CheckCuda(cudaMemcpy(m_a.data(), d_m_a, sizeof(double) * nw, cudaMemcpyDeviceToHost), "m_a");
            double sum = 0;
            for (double v : m_a) {
                assert(std::isfinite(v) && v >= 0);
                sum += v;
            }
            assert(sum > 0);
            ExpectLogic("a second probe", {"AirSolver::probe", "probed already"}, [&] { facade.probe_device(d_m_a); });
            // (v) S7 phase 2 Task 3: warm 0 or 1 (warm starts are this task's), a host tolerance > 0, a device tolerance given
            ExpectThrow<std::invalid_argument>("warm 2", {"warm"}, [&] { facade.robin_solve_device(d_sigma, d_beta, d_J, d_nu, 1e-6, 2); });
            ExpectThrow<std::invalid_argument>("tol 0", {"tol"}, [&] { facade.robin_solve_device(d_sigma, d_beta, d_J, d_nu, 0.0, 0); });
            ExpectThrow<std::invalid_argument>("no d_tol", {"d_tol"}, [&] { facade.robin_solve_device_at(d_sigma, d_beta, d_J, d_nu, nullptr, 0); });
            std::printf("test_air_facade_device: step 2, %d walls: walls_device, J and nu, the record's 2 slots, the sweep words, J0 bit for bit; "
                        "sum m_a %.6e kg; %d misuses refused\n",
                        nw, sum, g_misuse);
            for (double* p : {d_sigma, d_beta, d_J, d_nu, d_J0, d_m_a}) CheckCuda(cudaFree(p), "cudaFree");
        }
        std::vector<double> w_c(nw, 0.0);
        air::CommitInfo ci;
        if (n == 2) {   // (vi) the device commit: its CommitInfo's solve from the record, the leak 0
            double* d_w_c = ToDevice(w_c);
            facade.commit_device(d_w_c, nullptr);
            assert(facade.step_record_bytes() == sizeof(air::StepRecord));
            air::StepRecord rec;
            CheckCuda(cudaMemcpy(&rec, facade.step_record_device(), sizeof(rec), cudaMemcpyDeviceToHost), "the record");
            ci = facade.finish_step(&rec);
            assert(rec.commit_on_device == 1);
            assert(rec.commit.iters == ci.solve.iters && rec.commit.converged == ci.solve.converged && rec.commit.residual == ci.solve.residual);
            assert(ci.solve.converged == 1 && ci.solve.iters > 0 && ci.leak_sum_m3 == 0 && ci.leak_max_m3 == 0 && ci.dt_cfl > 0);
            std::printf("test_air_facade_device: (vi) step 2's commit_device: the record's commit slot %d iterations, residual %.6e, the CommitInfo's; "
                        "the leak 0\n",
                        rec.commit.iters, rec.commit.residual);
            CheckCuda(cudaFree(d_w_c), "cudaFree");
        } else {
            ci = facade.commit(w_c.data(), nullptr);
        }
        t += h, h = std::min(kStep, ci.dt_cfl);
    }
    for (void* p : {static_cast<void*>(d_x), static_cast<void*>(d_v), static_cast<void*>(d_known)}) CheckCuda(cudaFree(p), "cudaFree");
    std::printf("test_air_facade_device: OK\n");
    return 0;
}
