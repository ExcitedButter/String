// S7 phase 2 Task 3 (spec 7.3 (i), (ii); the plan's P-RB2, P-RB5, P-RB6, P-RB7): the Robin solve warm-started and at a tolerance read
// from device memory, on the air's own scenes (air_test_scenes.h: PocketScene, PlateScene, V6bAirMoving; and test_air_probe's particle-free
// plate). The CG graph (the s7 profile's path) unless said; (a) runs the loop CG (the legacy profile's) as well.
// (a) warm from zero is the cold solve, bit for bit: on PocketScene (two pockets, the recentred group), PlateScene and V6bAirMoving, one
//     step after begin_prescribed, sigma~ = N v and the default beta (sigma_s A |tau|, a wall of tau 0 closed): robin_solve_device(..., 1e-6,
//     0) and, after SetSolveStart(zeros), robin_solve_device(..., 1e-6, 1): J, nu and the record's slot bit for bit; on the particle-free
//     plate with flowmap_stride 1 (the ring full after 2 steps, a snapshot before step 3), step 3 committed by commit_device cold
//     (set_robin_warm(false)) and, after restore(), warm from x0 = 0 (set_robin_warm(true), SetSolveStart(zeros)): channels 4, 6, 7, 8 and
//     J_c bit for bit;
// (b) a warm solve never loosens (P-RB5's criterion is the loop's own, rel^2 |b|^2): on PocketScene, V6bAirMoving and (Task 4, folds-t4.md M3)
//     OpenPocketBox, (e)'s open box (PocketScene's box with z+ open: a pocket, a recentred group, and the open component), nu* at 1e-9 cold; at
//     T in {1e-4, 1e-5, 1e-6} a cold solve and a warm one after a first solve on sigma~ (1 + 0.01 xi) (xi uniform in [-1, 1], seed 7): both
//     converged with residual <= T, e_warm <= 3 e_cold + 1e-9 max |nu*| (e = max_f |nu - nu*|), fewer iterations warm; a warm repeat of the
//     same problem at 1e-4 takes 0 iterations with nu within 1e-12 max |nu| of the previous (bit for bit on V6bAirMoving, no group
//     recentred); the repeats at 1e-5 and 1e-6 are printed. The e_warm bound is asserted on a cell where the cold solve resolves nu* to a
//     digit, e_cold <= 0.1 max |nu*| (the controller's ruling on Task 3's hand-back, fix round); a cell with e_cold > 0.1 max |nu*| compares
//     float noise with float noise (PocketScene: max |nu*| some 6e-8, the sealed pockets' near-zero wall speed, below every cell's e_cold)
//     and is printed "nu* unresolved: reported" with its values, not asserted; each cell's line names the rule that applied;
// (c) sweep 0's start (P-RB6): the plate at flowmap_stride 1, after two committed steps, SampledStartCheck: every INTERIOR leaf cell holds
//     the sampling's value bit for bit (its tile on last: last's channel 4 times s; a coarser leaf of last: its value times s; none or a
//     finer one: 0), s = 1 at the fixed h; after a discard and begin_prescribed(t, h / 2), s = 0.5 (float(double(x) * 0.5): exact, the
//     restored committed_h); a probe between two warm Robin solves clears x_is_robin: the second samples again (its iterations, J and nu
//     those of the first), while a third without a probe before it is a warm repeat (0 iterations); at flowmap_stride 2 (the ring full
//     after 3 steps) phase 1 equal at h and at h / 2 alike (no rescale) and phase 0 all zeros;
// (d) sweeps: on V6bAirMoving, after a priming solve, 4 warm device solves with sigma~ perturbed by 1 % between calls against 4 cold ones on
//     the same inputs: every slot converged at 1e-6, sum warm iterations <= 0.7 sum cold (both printed), max_f |nu_warm - nu_cold| <= 1e-4
//     max_f |nu_cold| (a sanity bound; (b) is the accuracy criterion);
// (e) the pocket level (spec 7.3's risk) through the warm path: PocketScene (closed: the sealed group of two pockets) and the same box with
//     z+ open (a pocket and the open component), 3 steps of 3 warm device Robin solves (sigma~ = N v, the default beta) and a warm
//     commit_device + finish_step: test_air_robin (e)'s criteria - the closed group's mean of x over both components 0 after each Robin solve
//     to 1e-6 max |x|, each pocket's mean of the committed x (channel 4) at the saved level to 1e-5 of it, the open case's pocket level
//     sigma_s v / rho a step to 1e-3 (x the flow map's gauge, CM 7.7: at the phase p, (p + 1) sigma_s v / rho; test_air_robin (e) reads step
//     0's), the leak h A v per pocket;
// (f) graph against loop (kCheckCgGraph) with warm solves: the pocket scene's warm Robin solves and warm commits, the plate's warm Robin
//     solve and warm commit: x, the iterations and the residual bit for bit (the crosscheck saves x0 beside b);
// (g) the device tolerance (P-RB2): on V6bAirMoving, robin_solve_device_at with *d_tol = 1e-4 against robin_solve_device(..., 1e-4, 0): J,
//     nu, the slot bit for bit, the record's robin_tol[k] == 1e-4 for both; five calls at 1e-4, 3e-5, 1e-5, 1e-3, 1e-6: CgGraphStats' builds
//     unchanged after the first, each slot converged against its own tolerance and robin_tol[k] that tolerance;
// (h) the reference solve (the calibration's, AERO_ROBIN_CALIBRATE): on V6bAirMoving, warm solve 1, robin_reference_device, warm solve 2:
//     the record byte for byte and channel 0 bit for bit across the reference; solve 2's J, nu and slot bit for bit those of the same
//     start (SetSolveStart(solve 1's x)) without the reference; record_solves 2 after solve 2; nu_ref equals a cold robin_solve_device(...,
//     1e-6, 0)'s nu bit for bit, the iterations word that solve's iterations.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// test_air_facade_device.cu's CheckCuda and ToDevice (its lines 46-49 and 99-105 at 7a2343a) and test_air_probe.cu's WritePlate, Scene,
// Oscillate and CommitDatum (its lines 82-131 at 7a2343a; the plan's 72-119 at ba5c044) copied verbatim (P-R11), with those files' includes.
#include "Common.h"   // json
#include "air_solver.h"
#include "air_step_record.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"
#include "sheets.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_robin_warm";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
constexpr double kStep = 1.0 / 200;
constexpr double kRho = 1.2, kSigma = 0.08;

// ------------------------------------------------------------------------------------------------ copied (P-R11)

static void CheckCuda(cudaError_t e, const char* what) {
    if (e != cudaSuccess) std::fprintf(stderr, "%s: %s\n", what, cudaGetErrorString(e));
    assert(e == cudaSuccess);
}

// a device copy of n values
template <class T> static T* ToDevice(const std::vector<T>& host) {
    T* d = nullptr;
    CheckCuda(cudaMalloc(&d, host.size() * sizeof(T)), "cudaMalloc");
    CheckCuda(cudaMemcpy(d, host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice), "cudaMemcpy");
    return d;
}

// the plate `asset` (centred at (0.5, 0.5, 0.5), normal +z) rotated about its centre so that its normal is n (unit), then moved
// to the centre c, written as kOut / name; returns its path
static fs::path WritePlate(const fs::path& asset, const double n[3], const double c[3], const std::string& name) {
    const air::ObjMesh mesh = air::ReadObj(asset.string());
    const double s = std::sqrt(n[0] * n[0] + n[1] * n[1]);   // sin of the angle between e_z and n
    const double k[3] = {s > 0 ? -n[1] / s : 1.0, s > 0 ? n[0] / s : 0.0, 0.0};   // the rotation's axis, e_z x n normalised
    const fs::path path = kOut / name;
    std::FILE* f = std::fopen(path.string().c_str(), "w");
    assert(f);
    for (int v = 0; v < mesh.n_vertices(); ++v) {
        const double p[3] = {mesh.x[3 * v] - 0.5, mesh.x[3 * v + 1] - 0.5, mesh.x[3 * v + 2] - 0.5};
        const double kxp[3] = {k[1] * p[2] - k[2] * p[1], k[2] * p[0] - k[0] * p[2], k[0] * p[1] - k[1] * p[0]};
        const double kp = k[0] * p[0] + k[1] * p[1] + k[2] * p[2];
        double q[3];
        for (int a = 0; a < 3; ++a) q[a] = p[a] * n[2] + kxp[a] * s + k[a] * kp * (1 - n[2]);   // Rodrigues
        std::fprintf(f, "v %.17g %.17g %.17g\n", c[0] + q[0], c[1] + q[1], c[2] + q[2]);
    }
    for (int t = 0; t < mesh.n_triangles(); ++t) std::fprintf(f, "f %d %d %d\n", mesh.tris[3 * t] + 1, mesh.tris[3 * t + 1] + 1, mesh.tris[3 * t + 2] + 1);
    assert(std::fclose(f) == 0);
    return path;
}

// a 1 m box scene at fine_level: one plate sheet (mesh at path, the motion), the sides open or (with only_top_open) all neumann but z+
static json Scene(const fs::path& mesh, const json& motion, int fine_level, bool only_top_open, const std::string& tag) {
    const char* other = only_top_open ? "neumann" : "open";
    const json sides = {{"x-", other}, {"x+", other}, {"y-", other}, {"y+", other}, {"z-", other}, {"z+", "open"}};
    const json sheet = {{"mesh", mesh.string()}, {"sigma_s", kSigma}, {"motion", motion}};
    const json box = {{"domain_tiles", {1, 1, 1}}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"boundary", sides}, {"rho", kRho}, {"band_cells", 2},
                      {"sheets", json::array({sheet})}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

static json Oscillate(const double n[3]) {
    return {{"type", "oscillate"}, {"axis", {n[0], n[1], n[2]}}, {"amplitude", 0.002}, {"frequency", 2.0}};
}

// w_c = tau N v of the last begin_prescribed (step_prescribed's commit datum)
static std::vector<double> CommitDatum(air::AirSolver& solver) {
    const air::WallList walls = solver.walls();
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    assert(int(nv.size()) == walls.n);
    std::vector<double> w(walls.n);
    for (int f = 0; f < walls.n; ++f) w[f] = walls.host_walls[f].tau * nv[f];
    return w;
}

// ------------------------------------------------------------------------------------------------ this test's helpers

static bool SameBits(const void* a, const void* b, size_t bytes) { return bytes == 0 || std::memcmp(a, b, bytes) == 0; }
template <class T> static bool SameBits(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() && SameBits(a.data(), b.data(), a.size() * sizeof(T));
}

static double MaxAbs(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m = std::max(m, std::abs(x));
    return m;
}

static double MaxAbsDiff(const std::vector<double>& a, const std::vector<double>& b) {
    assert(a.size() == b.size());
    double m = 0;
    for (size_t i = 0; i < a.size(); ++i) m = std::max(m, std::abs(a[i] - b[i]));
    return m;
}

template <class T> static std::vector<T> Download(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n > 0) CheckCuda(cudaMemcpy(h.data(), d, n * sizeof(T), cudaMemcpyDeviceToHost), "cudaMemcpy (download)");
    return h;
}

static air::StepRecord Record(air::AirSolver& solver) {
    air::StepRecord r;
    assert(solver.step_record_bytes() == sizeof(air::StepRecord));
    CheckCuda(cudaMemcpy(&r, solver.step_record_device(), sizeof r, cudaMemcpyDeviceToHost), "the step record");
    return r;
}

// the scene's sheet's sigma_s (a box scene's first sheet)
static double SheetSigma(const json& scene) { return scene["scene"]["box"]["sheets"][0]["sigma_s"].get<double>(); }

// the walls' default beta sigma_s A |tau| (a wall of tau 0 carries no flux: closed, beta infinite), step_prescribed's
static std::vector<double> DefaultBeta(air::AirSolver& solver, double sigma_s) {
    const air::WallList walls = solver.walls();
    std::vector<double> beta(walls.n);
    for (int w = 0; w < walls.n; ++w)
        beta[w] = walls.host_walls[w].tau == 0 ? std::numeric_limits<double>::infinity()
                                               : sigma_s * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
    return beta;
}

// the step's sigma~ = N v per wall, and a perturbed copy sigma~ (1 + 0.01 xi), xi uniform in [-1, 1) from an LCG of the seed
static std::vector<double> Perturbed(const std::vector<double>& s, uint64_t& state, double amount = 0.01) {
    std::vector<double> out(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        state = state * 6364136223846793005ull + 1442695040888963407ull;
        const double xi = double(state >> 11) / double(1ull << 53) * 2.0 - 1.0;
        out[i] = s[i] * (1.0 + amount * xi);
    }
    return out;
}

// one device Robin solve's outcome: J, nu, its slot (the record's newest), its tolerance as the record holds it (robin_tol[k])
struct Solve {
    std::vector<double> J, nu;
    air::SolveSlot slot;
    double tol = 0;
    int k = -1;
};

// the device arrays of one solve's inputs and outputs (n walls), freed by the destructor
struct DeviceIo {
    int n = 0;
    double *sigma = nullptr, *beta = nullptr, *J = nullptr, *nu = nullptr, *tol = nullptr;
    explicit DeviceIo(int walls) : n(walls) {
        const std::vector<double> zero(size_t(std::max(n, 1)), 0.0);
        sigma = ToDevice(zero), beta = ToDevice(zero), J = ToDevice(zero), nu = ToDevice(zero);
        tol = ToDevice(std::vector<double>{1e-6});
    }
    ~DeviceIo() {
        for (double* p : {sigma, beta, J, nu, tol}) CheckCuda(cudaFree(p), "cudaFree");
    }
    void set(const std::vector<double>& s, const std::vector<double>& b) {
        assert(int(s.size()) == n && int(b.size()) == n);
        CheckCuda(cudaMemcpy(sigma, s.data(), sizeof(double) * n, cudaMemcpyHostToDevice), "sigma");
        CheckCuda(cudaMemcpy(beta, b.data(), sizeof(double) * n, cudaMemcpyHostToDevice), "beta");
    }
    void set_tol(double t) { CheckCuda(cudaMemcpy(tol, &t, sizeof t, cudaMemcpyHostToDevice), "d_tol"); }
};

static Solve Collect(air::AirSolver& solver, const DeviceIo& io) {
    Solve s;
    s.J = Download(io.J, size_t(io.n));
    s.nu = Download(io.nu, size_t(io.n));
    const air::StepRecord r = Record(solver);
    const int count = solver.record_solves(&r, nullptr, 0);
    assert(count >= 1);
    s.k = count - 1;
    s.slot = r.robin[s.k];
    s.tol = r.robin_tol[s.k];
    return s;
}

// robin_solve_device on the inputs in io at the host tolerance tol, warm 0 or 1
static Solve RobinHost(air::AirSolver& solver, DeviceIo& io, double tol, int warm) {
    solver.robin_solve_device(io.sigma, io.beta, io.J, io.nu, tol, warm);
    return Collect(solver, io);
}

// robin_solve_device_at with *d_tol = tol
static Solve RobinAt(air::AirSolver& solver, DeviceIo& io, double tol, int warm) {
    io.set_tol(tol);
    solver.robin_solve_device_at(io.sigma, io.beta, io.J, io.nu, io.tol, warm);
    return Collect(solver, io);
}

static bool SameSolve(const Solve& a, const Solve& b) {
    return SameBits(a.J, b.J) && SameBits(a.nu, b.nu) && a.slot.iters == b.slot.iters && a.slot.converged == b.slot.converged &&
           SameBits(&a.slot.residual, &b.slot.residual, sizeof(double));
}

// the device commit of the step with w_c = tau N v and its end on a downloaded record; J_c (downloaded) into *J_c when given
static air::CommitInfo CommitDevice(air::AirSolver& solver, std::vector<double>* J_c = nullptr) {
    const std::vector<double> w = CommitDatum(solver);
    const int n = int(w.size());
    double* d_w = ToDevice(n > 0 ? w : std::vector<double>{0.0});
    double* d_J = ToDevice(std::vector<double>(size_t(std::max(n, 1)), 0.0));
    solver.commit_device(d_w, d_J);
    const air::StepRecord r = Record(solver);
    const air::CommitInfo ci = solver.finish_step(&r);
    if (J_c) *J_c = Download(d_J, size_t(n));
    CheckCuda(cudaFree(d_w), "cudaFree"), CheckCuda(cudaFree(d_J), "cudaFree");
    return ci;
}

static std::vector<air::Component> Components(air::AirSolver& solver) {
    std::vector<air::Component> comp(16);
    const int n = solver.components(comp.data(), int(comp.size()));
    assert(n <= int(comp.size()));
    comp.resize(n);
    return comp;
}

// per component, the mean of values over its INTERIOR leaf cells (in double, on the host) and the largest |value|
static std::vector<double> HostMeans(air::AirSolver& solver, const std::vector<float>& values, int n, std::vector<double>* max_abs = nullptr) {
    const std::vector<uint32_t> labels = air::ComponentLabels(solver);
    assert(labels.size() == values.size());
    std::vector<double> sum(n, 0.0), count(n, 0.0), largest(n, 0.0);
    for (size_t i = 0; i < labels.size(); ++i) {
        if (labels[i] == air::kNoComponentLabel) continue;
        assert(int(labels[i]) < n);
        sum[labels[i]] += values[i], count[labels[i]] += 1, largest[labels[i]] = std::max(largest[labels[i]], double(std::abs(values[i])));
    }
    for (int k = 0; k < n; ++k) sum[k] /= count[k];
    if (max_abs) *max_abs = largest;
    return sum;
}

static const double kFlat[3] = {0.0, 0.0, 1.0}, kCentre[3] = {0.5, 0.5, 0.5};

// the particle-free plate of test_air_probe at fine_level 5 with the flow-map stride given
static json PlateAtStride(int stride, const std::string& tag) {
    fs::create_directories(kOut);
    json sc = Scene(WritePlate(kPlate10, kFlat, kCentre, tag + ".obj"), Oscillate(kFlat), 5, false, tag);
    sc["scene"]["flowmap_stride"] = stride;
    sc["scene"]["dump_stride"] = 0;
    return sc;
}

// ------------------------------------------------------------------------------------------------ (a)

static void CaseA() {
    struct Named {
        const char* name;
        json scene;
        double h;
    };
    const Named scenes[] = {{"PocketScene", air_test::PocketScene(), 1e-3}, {"PlateScene", air_test::PlateScene(), 1e-3},
                            {"V6bAirMoving", air_test::V6bAirMoving(), 2.5e-4}};
    for (const bool graph : {false, true}) {
        for (const Named& s : scenes) {
            air::AirSolver solver(s.scene);
            solver.set_cg_graph(graph);
            (void)solver.begin_prescribed(0.0, s.h);
            const int n = solver.walls().n;
            assert(n > 0);
            DeviceIo io(n);
            io.set(air::PrescribedNormalSpeeds(solver), DefaultBeta(solver, SheetSigma(s.scene)));
            const Solve cold = RobinHost(solver, io, 1e-6, 0);
            air::SetSolveStart(solver, std::vector<float>(air::LeafCells(solver).size(), 0.f));
            const Solve warm = RobinHost(solver, io, 1e-6, 1);
            std::printf("(a) %s, %s: %d walls; cold %d iterations, residual %.3e; warm from x0 = 0 %d iterations; J, nu and the slot %s\n", s.name,
                        graph ? "CG graph" : "loop CG", n, cold.slot.iters, cold.slot.residual, warm.slot.iters,
                        SameSolve(cold, warm) ? "bit for bit" : "DIFFER");
            assert(cold.slot.converged == 1 && cold.slot.iters > 0 && SameSolve(cold, warm));
        }
        // the plate's commit: cold, and after restore() warm from x0 = 0
        air::AirSolver solver(PlateAtStride(1, graph ? "warm_a_graph" : "warm_a_loop"));
        solver.set_cg_graph(graph);
        for (int k = 0; k < 2; ++k) (void)solver.step_prescribed(k * kStep, kStep);
        solver.snapshot();
        struct Committed {
            std::vector<float> ch[4];
            std::vector<double> J_c;
            air::CommitInfo ci;
        };
        Committed out[2];
        for (int pass = 0; pass < 2; ++pass) {
            if (pass == 1) solver.restore();
            (void)solver.begin_prescribed(2 * kStep, kStep);
            solver.set_robin_warm(pass == 1);
            if (pass == 1) air::SetSolveStart(solver, std::vector<float>(air::LeafCells(solver).size(), 0.f));
            out[pass].ci = CommitDevice(solver, &out[pass].J_c);
            const int channels[4] = {4, 6, 7, 8};
            for (int c = 0; c < 4; ++c) out[pass].ch[c] = air::ReadLeafChannel(solver, channels[c]);
        }
        solver.set_robin_warm(false);
        bool same = SameBits(out[0].J_c, out[1].J_c) && out[0].ci.solve.iters == out[1].ci.solve.iters;
        for (int c = 0; c < 4; ++c) same = same && SameBits(out[0].ch[c], out[1].ch[c]);
        std::printf("(a) the plate's step 3, %s: commit_device cold %d iterations; warm from x0 = 0 %d; channels 4, 6, 7, 8 and J_c (%zu walls) %s\n",
                    graph ? "CG graph" : "loop CG", out[0].ci.solve.iters, out[1].ci.solve.iters, out[0].J_c.size(), same ? "bit for bit" : "DIFFER");
        assert(out[0].ci.solve.converged == 1 && out[0].ci.solve.iters > 0 && !out[0].J_c.empty() && same);
    }
}

// ------------------------------------------------------------------------------------------------ (b)

static void CaseB() {
    struct Named {
        const char* name;
        json scene;
        double h;
        bool recentred;
    };
    // S7 phase 2 Task 4 (folds-t4.md M3, Task 3's review Minor 3): the third scene, (e)'s open box - PocketScene's box with z+ open: a pocket
    // (a recentred group) and the open component
    json open_box = air_test::PocketScene();
    open_box["scene"]["box"]["boundary"]["z+"] = "open";
    open_box["driver"]["output_base_dir"] = (kOut / "b_open").string();
    const Named scenes[] = {{"PocketScene", air_test::PocketScene(), 1e-3, true}, {"V6bAirMoving", air_test::V6bAirMoving(), 2.5e-4, false},
                            {"OpenPocketBox", open_box, 1e-3, true}};
    bool ok = true;
    bool bound_ok = true;            // the e_warm bound on the cells where the cold solve resolves nu* (e_cold <= 0.1 max |nu*|)
    int asserted = 0, unresolved = 0;
    for (const Named& s : scenes) {
        air::AirSolver solver(s.scene);
        solver.set_cg_graph(true);
        (void)solver.begin_prescribed(0.0, s.h);
        const int n = solver.walls().n;
        DeviceIo io(n);
        const std::vector<double> sigma = air::PrescribedNormalSpeeds(solver), beta = DefaultBeta(solver, SheetSigma(s.scene));
        uint64_t seed = 7;
        const std::vector<double> sigma_p = Perturbed(sigma, seed);
        io.set(sigma, beta);
        const Solve star = RobinHost(solver, io, 1e-9, 0);
        const double scale = MaxAbs(star.nu);
        std::printf("(b) %s: nu* at 1e-9: %d iterations, residual %.3e (converged %d), max |nu*| %.6e\n", s.name, star.slot.iters, star.slot.residual,
                    star.slot.converged, scale);
        for (const double T : {1e-4, 1e-5, 1e-6}) {
            io.set(sigma, beta);
            const Solve cold = RobinHost(solver, io, T, 0);
            io.set(sigma_p, beta);
            (void)RobinHost(solver, io, T, 0);   // the first solve, on the perturbed sigma~: channel 0 its x
            io.set(sigma, beta);
            const Solve warm = RobinHost(solver, io, T, 1);
            const double e_cold = MaxAbsDiff(cold.nu, star.nu), e_warm = MaxAbsDiff(warm.nu, star.nu);
            const Solve again = RobinHost(solver, io, T, 1);   // a warm repeat of the same problem
            const double d_again = MaxAbsDiff(again.nu, warm.nu);
            const double bound = 3 * e_cold + 1e-9 * scale;
            const bool resolved = e_cold <= 0.1 * scale;   // the cold solve resolves nu* to a digit: the bound is asserted
            const bool within = e_warm <= bound;
            std::printf("(b) %s, T %.0e: cold %d iterations (residual %.3e, e_cold %.3e), warm %d (residual %.3e, e_warm %.3e); the warm repeat %d "
                        "iterations, residual %.3e, max |dnu| %.3e (%s)\n",
                        s.name, T, cold.slot.iters, cold.slot.residual, e_cold, warm.slot.iters, warm.slot.residual, e_warm, again.slot.iters,
                        again.slot.residual, d_again, SameBits(again.nu, warm.nu) ? "bit for bit" : "not bit for bit");
            if (resolved) {
                std::printf("(b) %s, T %.0e: asserted (e_cold %.4e <= 0.1 max|nu*| = %.4e): e_warm %.4e %s 3 e_cold + 1e-9 max|nu*| = %.4e (%s)\n",
                            s.name, T, e_cold, 0.1 * scale, e_warm, within ? "<=" : ">", bound, within ? "within" : "MISSED");
                ++asserted;
                bound_ok = bound_ok && within;
            } else {
                std::printf("(b) %s, T %.0e: nu* unresolved: reported (e_cold %.4e > 0.1 max|nu*| = %.4e): e_warm %.4e, 3 e_cold + 1e-9 max|nu*| "
                            "= %.4e, not asserted\n", s.name, T, e_cold, 0.1 * scale, e_warm, bound);
                ++unresolved;
            }
            // every case's lines printed first, the assertions after the loops (a failing case does not hide the others' values)
            ok = ok && cold.slot.converged == 1 && cold.slot.residual <= T && warm.slot.converged == 1 && warm.slot.residual <= T;
            ok = ok && cold.tol == T && warm.tol == T;
            ok = ok && warm.slot.iters < cold.slot.iters;
            if (T == 1e-4) {   // P-RB5: the warm start meets the threshold before the first iteration
                ok = ok && again.slot.iters == 0 && again.slot.converged == 1;
                ok = ok && d_again <= 1e-12 * MaxAbs(warm.nu);
                if (!s.recentred) ok = ok && SameBits(again.nu, warm.nu) && SameBits(again.J, warm.J);
            }
        }
    }
    std::printf("(b) the bound e_warm <= 3 e_cold + 1e-9 max |nu*|: %d cells asserted (%s), %d with nu* unresolved reported\n", asserted,
                bound_ok ? "all within" : "a miss: the values above", unresolved);
    assert(ok);
    assert(asserted > 0);   // the bound is asserted somewhere (V6bAirMoving's cells resolve nu*)
    assert(bound_ok);
}

// ------------------------------------------------------------------------------------------------ (c)

static void PrintSampled(const char* what, const air::SampledStart& s) {
    std::printf("(c) %s: %lld INTERIOR leaf cells, %lld on a tile of last at the same level, %lld equal to the sampling bit for bit, %lld zero "
                "where last's leaf is finer or absent, %lld zero otherwise\n",
                what, s.cells, s.same_tile, s.equal, s.zero_finer, s.zero_other);
}

static void CaseC() {
    // flowmap_stride 1: every step is phase 0 of its cycle and its committed x one step's impulse (s = h / h_last)
    {
        const json sc = PlateAtStride(1, "warm_c1");
        air::AirSolver solver(sc);
        solver.set_cg_graph(true);
        solver.set_robin_warm(true);
        for (int k = 0; k < 2; ++k) (void)solver.step_prescribed(k * kStep, kStep);
        solver.snapshot();
        (void)solver.begin_prescribed(2 * kStep, kStep);
        const air::SampledStart at_h = air::SampledStartCheck(solver);
        PrintSampled("stride 1, s = 1", at_h);
        assert(at_h.cells > 0 && at_h.same_tile > 0 && at_h.equal == at_h.cells);
        assert(at_h.zero_finer + at_h.zero_other < at_h.cells);   // the committed x is not 0 everywhere
        const std::vector<float> x_h = air::ReadLeafChannel(solver, 0);
        solver.discard();
        (void)solver.begin_prescribed(2 * kStep, kStep / 2);
        const air::SampledStart at_half = air::SampledStartCheck(solver);
        PrintSampled("stride 1 after a discard at h / 2, s = 0.5", at_half);
        assert(at_half.cells == at_h.cells && at_half.equal == at_half.cells);
        const std::vector<float> x_half = air::ReadLeafChannel(solver, 0);
        assert(x_half.size() == x_h.size());
        bool halved = true;   // the same grid: every cell's value is half the value at h, exactly
        for (size_t i = 0; i < x_h.size(); ++i) halved = halved && x_half[i] == float(double(x_h[i]) * 0.5);
        assert(halved);
        // a probe between two warm Robin solves clears x_is_robin: the second samples again
        const int n = solver.walls().n;
        DeviceIo io(n);
        io.set(air::PrescribedNormalSpeeds(solver), DefaultBeta(solver, kSigma));
        const Solve first = RobinHost(solver, io, 1e-4, 1);
        std::vector<double> m_a(n);
        (void)solver.probe(m_a.data());
        const Solve second = RobinHost(solver, io, 1e-4, 1);
        const Solve third = RobinHost(solver, io, 1e-4, 1);   // no probe before it: a warm repeat
        std::printf("(c) a probe between two warm solves: the first %d iterations, the second %d (J, nu %s), the third without a probe before it "
                    "%d\n",
                    first.slot.iters, second.slot.iters, SameSolve(first, second) ? "bit for bit the first's" : "DIFFER", third.slot.iters);
        assert(first.slot.iters > 0 && SameSolve(first, second) && third.slot.iters == 0);
        solver.discard();
    }
    // flowmap_stride 2: phase 1 takes the committed x as it is (s = 1, also at h / 2), phase 0 starts from 0
    {
        const json sc = PlateAtStride(2, "warm_c2");
        air::AirSolver solver(sc);
        solver.set_cg_graph(true);
        for (int k = 0; k < 3; ++k) (void)solver.step_prescribed(k * kStep, kStep);
        solver.snapshot();
        assert(solver.flowmap_phase() == 1);
        (void)solver.begin_prescribed(3 * kStep, kStep);
        const air::SampledStart p1 = air::SampledStartCheck(solver);
        PrintSampled("stride 2, phase 1 at h", p1);
        assert(p1.cells > 0 && p1.same_tile > 0 && p1.equal == p1.cells && p1.zero_finer + p1.zero_other < p1.cells);
        const std::vector<float> x_h = air::ReadLeafChannel(solver, 0);
        solver.discard();
        (void)solver.begin_prescribed(3 * kStep, kStep / 2);
        const air::SampledStart p1h = air::SampledStartCheck(solver);
        PrintSampled("stride 2, phase 1 at h / 2", p1h);
        assert(p1h.equal == p1h.cells && SameBits(air::ReadLeafChannel(solver, 0), x_h));   // no rescale
        const std::vector<double> w = CommitDatum(solver);
        (void)solver.commit(w.data(), nullptr);
        assert(solver.flowmap_phase() == 0);
        (void)solver.begin_prescribed(3 * kStep + kStep / 2, kStep);
        const air::SampledStart p0 = air::SampledStartCheck(solver);
        PrintSampled("stride 2, phase 0", p0);
        assert(p0.cells > 0 && p0.equal == p0.cells && p0.zero_finer + p0.zero_other == p0.cells);
    }
}

// ------------------------------------------------------------------------------------------------ (d)

static void CaseD() {
    const json sc = air_test::V6bAirMoving();
    air::AirSolver solver(sc);
    solver.set_cg_graph(true);
    (void)solver.begin_prescribed(0.0, 2.5e-4);
    const int n = solver.walls().n;
    DeviceIo io(n);
    const std::vector<double> beta = DefaultBeta(solver, SheetSigma(sc));
    std::vector<std::vector<double>> sig(5);
    sig[0] = air::PrescribedNormalSpeeds(solver);
    uint64_t seed = 11;
    for (int i = 1; i < 5; ++i) sig[i] = Perturbed(sig[i - 1], seed);
    io.set(sig[0], beta);
    (void)RobinHost(solver, io, 1e-6, 0);   // the priming solve: channel 0 its x
    Solve warm[4], cold[4];
    for (int i = 0; i < 4; ++i) io.set(sig[i + 1], beta), warm[i] = RobinHost(solver, io, 1e-6, 1);
    for (int i = 0; i < 4; ++i) io.set(sig[i + 1], beta), cold[i] = RobinHost(solver, io, 1e-6, 0);
    int sw = 0, sc_ = 0;
    double worst = 0;
    for (int i = 0; i < 4; ++i) {
        assert(warm[i].slot.converged == 1 && cold[i].slot.converged == 1);
        sw += warm[i].slot.iters, sc_ += cold[i].slot.iters;
        worst = std::max(worst, MaxAbsDiff(warm[i].nu, cold[i].nu) / MaxAbs(cold[i].nu));
    }
    std::printf("(d) V6bAirMoving, 4 solves at 1e-6 with sigma~ perturbed by 1 %% between calls: warm %d, %d, %d, %d = %d iterations, cold %d, %d, %d, "
                "%d = %d (ratio %.3f, at most 0.7); max |nu_warm - nu_cold| / max |nu_cold| %.3e (at most 1e-4)\n",
                warm[0].slot.iters, warm[1].slot.iters, warm[2].slot.iters, warm[3].slot.iters, sw, cold[0].slot.iters, cold[1].slot.iters,
                cold[2].slot.iters, cold[3].slot.iters, sc_, double(sw) / double(sc_), worst);
    assert(sw <= 0.7 * sc_ && worst <= 1e-4);
}

// ------------------------------------------------------------------------------------------------ (e)

static void CaseE() {
    for (const bool closed : {true, false}) {
        json sc = air_test::PocketScene();
        if (!closed) sc["scene"]["box"]["boundary"]["z+"] = "open";
        sc["driver"]["output_base_dir"] = (kOut / (closed ? "e_closed" : "e_open")).string();
        air::AirSolver solver(sc);
        solver.set_cg_graph(true);
        solver.set_robin_warm(true);
        const double h = 1e-3;
        int robin_iters[3] = {0, 0, 0}, commit_iters = 0;
        double worst_union = 0, worst_level = 0, worst_open = 0;
        for (int step = 0; step < 3; ++step) {
            const air::StepInfo info = solver.begin_prescribed(step * h, h);
            assert(info.n_components == 2 && info.n_pockets == (closed ? 2 : 1));
            const int n = solver.walls().n;
            DeviceIo io(n);
            io.set(air::PrescribedNormalSpeeds(solver), DefaultBeta(solver, kSigma));
            std::vector<air::Component> robin;
            for (int i = 0; i < 3; ++i) {
                const Solve s = RobinHost(solver, io, 1e-6, 1);
                assert(s.slot.converged == 1);
                if (step == 2) robin_iters[i] = s.slot.iters;
                robin = Components(solver);
                assert(robin.size() == 2);
                std::vector<double> max_x;
                const std::vector<double> means = HostMeans(solver, air::ReadLeafChannel(solver, 0), 2, &max_x);
                const double largest = std::max(max_x[0], max_x[1]);
                if (closed) {   // the sealed group recentred as one unit: its mean of x over both components 0
                    const double cells = double(robin[0].cells) + double(robin[1].cells);
                    const double union_mean = (robin[0].cells * means[0] + robin[1].cells * means[1]) / cells;
                    worst_union = std::max(worst_union, std::abs(union_mean) / largest);
                    assert(std::abs(union_mean) <= 1e-6 * largest);
                } else {        // the pocket's level of the sheet's inertia, sigma_s v / rho a step: x is the flow map's gauge (CM 7.7), the
                                // impulses since the cycle's start, so at phase p it holds p + 1 steps' (test_air_robin (e) reads step 0's)
                    const double level = (solver.flowmap_phase() + 1) * kSigma * 0.1 / kRho;
                    for (int k = 0; k < 2; ++k)
                        if (!robin[k].open) worst_open = std::max(worst_open, std::abs(robin[k].mean_x - level) / level);
                    assert(worst_open <= 1e-3);
                }
            }
            double flux = 0;   // the walls' flux out of the air below the plate, A v
            {
                const air::WallList walls = solver.walls();
                const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
                for (int w = 0; w < walls.n; ++w) flux += walls.host_walls[w].area * walls.host_walls[w].tau * nv[w];
            }
            const air::CommitInfo ci = CommitDevice(solver);
            assert(ci.solve.converged == 1);
            if (step == 2) commit_iters = ci.solve.iters;
            const double leak = h * flux;
            assert(std::abs(ci.leak_max_m3 - leak) <= 1e-9 * leak && std::abs(ci.leak_sum_m3 - (closed ? 2 : 1) * leak) <= 1e-9 * leak);
            const std::vector<double> xc = HostMeans(solver, air::ReadLeafChannel(solver, 4), 2);
            for (int k = 0; k < 2; ++k) {
                if (robin[k].open) continue;
                const double rel = std::abs(xc[k] - robin[k].mean_x) / std::abs(robin[k].mean_x);
                worst_level = std::max(worst_level, rel);
                assert(robin[k].mean_x != 0 && rel <= 1e-5);
            }
        }
        std::printf("(e) %s, 3 steps through the warm path: the last step's Robin solves %d, %d, %d iterations, its commit %d; %s %.3e; the "
                    "pockets' committed level within %.3e of the saved one (at most 1e-5); the leak h A v per pocket\n",
                    closed ? "closed (a sealed group of two pockets)" : "z+ open (a pocket)", robin_iters[0], robin_iters[1], robin_iters[2], commit_iters,
                    closed ? "the group's mean of x over max |x| after every Robin solve at most (1e-6)"
                           : "the pocket's level against (phase + 1) sigma_s v / rho at most (1e-3)",
                    closed ? worst_union : worst_open, worst_level);
    }
}

// ------------------------------------------------------------------------------------------------ (f)

static void CaseF() {
    long long checks = 0;
    {
        air::AirSolver solver(air_test::PocketScene());
        solver.set_cg_graph(true);
        solver.set_robin_warm(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        for (int step = 0; step < 2; ++step) {
            (void)solver.begin_prescribed(step * 1e-3, 1e-3);
            DeviceIo io(solver.walls().n);
            io.set(air::PrescribedNormalSpeeds(solver), DefaultBeta(solver, kSigma));
            for (int i = 0; i < 2; ++i) (void)RobinHost(solver, io, 1e-6, 1);
            (void)CommitDevice(solver);
        }
        const air::Crosscheck& c = solver.crosscheck();
        std::printf("(f) the pocket scene's warm Robin solves and warm commits: %lld solves compared, %lld mismatches%s%s\n", c.checks, c.mismatches,
                    c.first.empty() ? "" : ": ", c.first.c_str());
        assert(c.checks >= 6 && c.mismatches == 0);
        checks += c.checks;
    }
    {
        air::AirSolver solver(PlateAtStride(1, "warm_f"));
        solver.set_cg_graph(true);
        solver.set_robin_warm(true);
        solver.crosscheck().flags |= air::kCheckCgGraph;
        for (int step = 0; step < 3; ++step) {
            (void)solver.begin_prescribed(step * kStep, kStep);
            DeviceIo io(solver.walls().n);
            io.set(air::PrescribedNormalSpeeds(solver), DefaultBeta(solver, kSigma));
            (void)RobinHost(solver, io, 1e-6, 1);   // sweep 0's sampled start (none at the first step)
            (void)RobinHost(solver, io, 1e-5, 1);   // warm from the first
            (void)CommitDevice(solver);             // warm from the Robin solve's x
        }
        const air::Crosscheck& c = solver.crosscheck();
        std::printf("(f) the plate's warm Robin solves and warm commits: %lld solves compared, %lld mismatches%s%s\n", c.checks, c.mismatches,
                    c.first.empty() ? "" : ": ", c.first.c_str());
        assert(c.checks >= 9 && c.mismatches == 0);
        checks += c.checks;
    }
    std::printf("(f) graph against loop with warm solves: %lld solves, x, the iterations and the residual bit for bit\n", checks);
}

// ------------------------------------------------------------------------------------------------ (g)

static void CaseG() {
    const json sc = air_test::V6bAirMoving();
    air::AirSolver solver(sc);
    solver.set_cg_graph(true);
    (void)solver.begin_prescribed(0.0, 2.5e-4);
    DeviceIo io(solver.walls().n);
    io.set(air::PrescribedNormalSpeeds(solver), DefaultBeta(solver, SheetSigma(sc)));
    const Solve at = RobinAt(solver, io, 1e-4, 0);
    const Solve host = RobinHost(solver, io, 1e-4, 0);
    std::printf("(g) robin_solve_device_at (*d_tol 1e-4) against robin_solve_device(..., 1e-4, 0): %d and %d iterations; J, nu, the slot %s; the "
                "record's robin_tol %.17g and %.17g\n",
                at.slot.iters, host.slot.iters, SameSolve(at, host) ? "bit for bit" : "DIFFER", at.tol, host.tol);
    assert(SameSolve(at, host) && at.tol == 1e-4 && host.tol == 1e-4);
    const double tols[5] = {1e-4, 3e-5, 1e-5, 1e-3, 1e-6};
    int builds_after_first = -1;
    for (int i = 0; i < 5; ++i) {
        const Solve s = RobinAt(solver, io, tols[i], 0);
        if (i == 0) builds_after_first = air::CgGraphStats(solver).builds;
        std::printf("(g) *d_tol %.0e: %d iterations, residual %.3e, converged %d, the record's robin_tol %.0e\n", tols[i], s.slot.iters, s.slot.residual,
                    s.slot.converged, s.tol);
        assert(s.slot.converged == 1 && s.slot.residual <= tols[i] && s.tol == tols[i]);
    }
    const int builds = air::CgGraphStats(solver).builds;
    std::printf("(g) the CG graph's builds after the first of the five calls %d, after the fifth %d\n", builds_after_first, builds);
    assert(builds == builds_after_first);
}

// ------------------------------------------------------------------------------------------------ (h)

static void CaseH() {
    const json sc = air_test::V6bAirMoving();
    air::AirSolver solver(sc);
    solver.set_cg_graph(true);
    (void)solver.begin_prescribed(0.0, 2.5e-4);
    const int n = solver.walls().n;
    DeviceIo io(n);
    const std::vector<double> beta = DefaultBeta(solver, SheetSigma(sc));
    uint64_t seed = 5;
    const std::vector<double> s1 = air::PrescribedNormalSpeeds(solver), s2 = Perturbed(s1, seed);
    io.set(s1, beta);
    (void)RobinHost(solver, io, 1e-5, 1);   // warm solve 1 (the step's first: from the sampled start, zeros at the first step)
    const std::vector<float> x1 = air::ReadLeafChannel(solver, 0);
    io.set(s2, beta);
    double* d_nu_ref = ToDevice(std::vector<double>(size_t(n), 0.0));
    int* d_iters = ToDevice(std::vector<int>{-1});
    const air::StepRecord before = Record(solver);
    solver.robin_reference_device(io.sigma, io.beta, d_nu_ref, d_iters);
    const air::StepRecord after = Record(solver);
    const bool record_kept = SameBits(&before, &after, sizeof before);
    const bool x_kept = SameBits(air::ReadLeafChannel(solver, 0), x1);
    const std::vector<double> nu_ref = Download(d_nu_ref, size_t(n));
    const int ref_iters = Download(d_iters, 1)[0];
    const Solve with = RobinHost(solver, io, 1e-5, 1);   // warm solve 2, after the reference
    const int count = with.k + 1;
    air::SetSolveStart(solver, x1);
    const Solve without = RobinHost(solver, io, 1e-5, 1);   // warm solve 2 from the same start, no reference before it
    const Solve cold = RobinHost(solver, io, 1e-6, 0);
    std::printf("(h) the reference solve: the record %s, channel 0 %s; warm solve 2 %d iterations, %s the same start's without the reference; "
                "record_solves %d; nu_ref %s the cold solve's at 1e-6, its iterations %d (the cold solve's %d)\n",
                record_kept ? "byte for byte" : "CHANGED", x_kept ? "bit for bit" : "CHANGED", with.slot.iters,
                SameSolve(with, without) ? "bit for bit" : "DIFFERS from", count, SameBits(nu_ref, cold.nu) ? "bit for bit" : "DIFFERS from", ref_iters,
                cold.slot.iters);
    assert(record_kept && x_kept && SameSolve(with, without) && count == 2);
    assert(SameBits(nu_ref, cold.nu) && ref_iters == cold.slot.iters && ref_iters > 0);
    CheckCuda(cudaFree(d_nu_ref), "cudaFree"), CheckCuda(cudaFree(d_iters), "cudaFree");
}

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before an assert's abort
    fs::create_directories(kOut);
    const std::string cases = argc > 1 ? argv[1] : "abcdefgh";   // a subset to run one case alone (ctest runs all)
    const auto run = [&cases](char c) { return cases.find(c) != std::string::npos; };
    if (run('a')) CaseA();
    if (run('b')) CaseB();
    if (run('c')) CaseC();
    if (run('d')) CaseD();
    if (run('e')) CaseE();
    if (run('f')) CaseF();
    if (run('g')) CaseG();
    if (run('h')) CaseH();
    std::printf("test_air_robin_warm: OK\n");
    return 0;
}
