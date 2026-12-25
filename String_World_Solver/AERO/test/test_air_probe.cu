// The added-mass probe (S2 section 4.8, P11; CM section 7.6) and the per-step ledger (S2 section 4.10, P14; src/air/air_ledger.h).
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The scene: V2's set-up (S2 section 7 test 11) at fine_level 5 (dx = 1/256 m): a 1 m box with all six sides open (a box scene is
// whole metres), the 10 x 10 cm plate (asset/air/plate_10x10.obj) at its centre as an interface sheet (sigma_s 0.08 kg/m^2, rho
// 1.2 kg/m^3) oscillating along its normal (2 mm at 2 Hz, V2's oscillation), no particles (no seed region: the steps have no P2G
// atomics, so two runs of one step agree bit for bit), steps of 5 ms by begin_prescribed, probe and commit(w_c = tau N v).
// (a) the plate normal to z, its first step: every wall's pocket_side 0 (no pocket); probe gives m_a >= 0 and finite on every
//     wall; sum_f m_a,f equals tr M_a recomputed on the host from the three solves' readouts (LastProbe: -sum_f sum_d nu^(d)_f
//     (C^T q^(d))_f, nu^(d)_f = n_f . e_d) to 1e-6,
//     and so does the returned trace; tr M_a lies within a factor 3 of 0.455 rho c^3 (c = 10 cm: the square plate's heave added
//     mass C_A rho (pi/4) c^3, C_A = 0.579; the exact comparison is V2's, Task 13); the x and y probes have a zero right-hand side
//     (n = e_z: their solves take no iteration, M_xx = M_yy = 0), the z probe's solve converges; the face velocities (channels 6
//     to 8), the dye and the type bytes are bit for bit those before the probe;
// (b) the commit after the probe equals, bit for bit, the commit of a second solver that ran the same step without it (u^{n+1}
//     in channels 6 to 8, x_c in channel 4, J_c): the probe leaves the step as it found it;
// (c) the plate tilted to the normal (1, 2, 3)/sqrt(14), oscillating along it: all three probes have walls to push, m_a >= 0,
//     sum_f m_a,f = tr M_a (host) to 1e-6, tr M_a within a factor 3 of 0.455 rho c^3 and within 25 % of (a)'s (a flat plate's
//     tr M_a is its normal added mass whatever its orientation, M = m_n n n^T; the staircase differs); the ratios M_dd / tr M_a
//     against n_d^2 = 1/14, 4/14, 9/14 are reported;
// (d) a pocket: the 90 cm plate (asset/air/plate_90x90.obj, which reaches into the closed sides' NEUMANN layers) at z = 0.3 m in
//     the box with only z+ open, fine_level 4: the air below it is a pocket, the probe's x is exactly 0 on every pocket cell (the
//     mask of CM 7.6: the probe solves on the open components), m_a is finite and >= 0, the solves converge, the face velocities
//     are unchanged; every wall's pocket_side is 1 (its lower side in the pocket, as WallComponents says);
// (e) the call order (S2 section 8): probe before the first begin_step, a second probe in one step, a probe after the commit, a
//     probe on a solver without a sheet and a probe after a failed begin_step (the tile-hash load check at a test-only capacity)
//     each throw std::logic_error naming the call; after the failed begin_step dump and ledger_row throw too (S2 section 8: every
//     call but discard and restore);
// (f) the ledger: ledger_row before any commit and during a step throws std::logic_error; after a step with a probe the row holds
//     the step's StepInfo and CommitInfo values, poisson_iters = the commit's iterations (the step has no Robin solve: no pocket),
//     poisson_residual <= 1e-6, the probe's own columns (probe 1, probe_iters = its three solves', m_a_trace = sum_f m_a,f,
//     m_a_heave = M_zz, probe_ms > 0, robin_ms 0), J_norm = sum_f |J_c,f| (LastCommitJ, CM section 10) to 1e-12, mom_tan exactly
//     0 for the plate normal to z (every wall a z face with tau n = e_z) and > 0 for the tilted one, max_speed > 0, the lock and
//     the hash load filled in, the timers > 0; the twin's step of (b), without a probe, has probe 0 and the probe's columns 0; two
//     rows written to a CSV read back with the header lines (floor_z nan: no floor; fine_level 5; particles_per_cell 8) and the
//     column names of air::LedgerColumns(), 51 values per row (S7: the 43 of S2, Task 2's six, Task 8's adapt_passes and Task 9's growth_calls); python tool/air_ledger.py prints
//     its summary (a child process). S7 A14: the rows are buffered (LedgerWriter) and flushed before the file is read.
// (g) S7 phase 2 Task 5: the probe at 1e-4 against 1e-6 (spec 7.5, P-RB12)
// (h) S7 phase 2 Task 5b (spec 7.5's measured option; section 3.4: "the second-stream probe's m_a bitwise equal to the single-stream
//     probe's"): twin particle-free solvers with the CG graph on, A probing in place and B on its own non-blocking stream
//     (set_probe_stream(true)), the flat plate and the tilted one, three steps each: per step A's probe_device, B's probe_device, a
//     kernel spinning about 5 ms on the legacy stream on a word of its own, then B's join_probe_device; B's m_a (downloaded), its
//     three solve slots and sums (the record's probe, probe_M, probe_m_a_sum) bit for bit A's, and the commits after them (channels
//     4, 6 to 8, J_c) bit for bit;
// (i) the same twins, three steps more: B's robin_solve_device right after its probe_device without join_probe_device (the solver's
//     own join before every call): J and nu bit for bit A's (its probe in place, then the same Robin solve), m_a too, and the
//     commits bit for bit. A's calls of a step all come before B's (the two solvers share the process's scratch, air::Scratch and
//     air::Arena: a second solver's work between B's probe and B's join would race with it; the coupled driver has one solver)
#include "Common.h"   // json
#include "air_ledger.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "sheets.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_probe";
static const fs::path kRoot = fs::path(CS_TEST_ASSET_DIR).parent_path().parent_path();   // the repository (CS_TEST_ASSET_DIR ends in asset/)
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
static const fs::path kPlate90 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_90x90.obj";
constexpr double kStep = 1.0 / 200;
constexpr double kRho = 1.2, kSigma = 0.08, kC = 0.1;
constexpr double kHeave = 0.579 * 3.14159265358979323846 / 4 * kRho * kC * kC * kC;   // 0.455 rho c^3 = 5.46e-4 kg

static bool Contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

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

// the leaf cells' face velocities (channels 6 to 8), dye (10) and type bytes
struct FaceState {
    std::vector<float> u[3], dye;
    std::vector<uint8_t> type;
};
static FaceState ReadFaces(air::AirSolver& solver) {
    FaceState s;
    for (int a = 0; a < 3; ++a) s.u[a] = air::ReadLeafChannel(solver, 6 + a);
    s.dye = air::ReadLeafChannel(solver, 10);
    for (const air::LeafCell& c : air::LeafCells(solver)) s.type.push_back(c.type);
    return s;
}
static bool SameBits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
}
static bool SameFaces(const FaceState& a, const FaceState& b) {
    return SameBits(a.u[0], b.u[0]) && SameBits(a.u[1], b.u[1]) && SameBits(a.u[2], b.u[2]) && SameBits(a.dye, b.dye) && a.type == b.type;
}

// the probe's checks shared by (a) and (c): m_a >= 0 and finite per wall, sum m_a = tr M_a recomputed on the host to 1e-6, the
// returned trace and diagonal against the host's, the factor 3; returns the host's tr M_a
static double CheckProbe(air::AirSolver& solver, const air::ProbeInfo& p, const std::vector<double>& m_a, const char* what) {
    const air::WallList walls = solver.walls();
    const air::ProbeReadouts r = air::LastProbe(solver);
    assert(walls.n > 0 && int(m_a.size()) == walls.n && int(r.m_a.size()) == walls.n && p.probed == 1);
    double trace = 0, sum_m_a = 0, diag[3] = {0, 0, 0};
    for (int f = 0; f < walls.n; ++f) {
        double term = 0;
        for (int d = 0; d < 3; ++d) {
            const double e = -r.nu[d][f] * r.CTq[d][f];
            term += e, diag[d] += e;
        }
        trace += term;
        assert(std::isfinite(m_a[f]) && m_a[f] >= 0 && m_a[f] == r.m_a[f] && m_a[f] == std::max(0.0, term));
        sum_m_a += m_a[f];
    }
    if (!(std::abs(sum_m_a - trace) <= 1e-6 * std::abs(trace) && std::abs(p.trace - trace) <= 1e-6 * std::abs(trace) &&
          std::abs(p.m_a_sum - sum_m_a) <= 1e-12 * sum_m_a)) {
        std::fprintf(stderr, "(%s) sum m_a %.9e, the host's tr M_a %.9e, the probe's %.9e (sum m_a %.9e)\n", what, sum_m_a, trace, p.trace, p.m_a_sum);
        assert(false);
    }
    for (int d = 0; d < 3; ++d) assert(std::abs(p.M[d] - diag[d]) <= 1e-9 * std::abs(trace));
    if (!(trace >= kHeave / 3 && trace <= 3 * kHeave)) {
        std::fprintf(stderr, "(%s) tr M_a %.6e kg outside a factor 3 of 0.455 rho c^3 = %.6e kg\n", what, trace, kHeave);
        assert(false);
    }
    for (int d = 0; d < 3; ++d) assert(p.solve[d].converged == 1 && p.solve[d].residual <= 1e-6);
    return trace;
}

static bool ThrowsLogic(const std::function<void()>& f, const char* part) {
    try {
        f();
    } catch (const std::logic_error& e) {
        if (Contains(e.what(), part)) return true;
        std::fprintf(stderr, "expected '%s' in: %s\n", part, e.what());
        return false;
    }
    return false;
}

static void CheckCuda(cudaError_t e, const char* what) {
    if (e != cudaSuccess) std::fprintf(stderr, "%s: %s\n", what, cudaGetErrorString(e));
    assert(e == cudaSuccess);
}

// a device copy of host (cudaMalloc, cudaMemcpy: this test's default stream is the legacy one)
template <class T> static T* ToDevice(const std::vector<T>& host) {
    T* d = nullptr;
    CheckCuda(cudaMalloc(&d, host.size() * sizeof(T)), "cudaMalloc");
    CheckCuda(cudaMemcpy(d, host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice), "cudaMemcpy");
    return d;
}
template <class T> static std::vector<T> FromDevice(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n > 0) CheckCuda(cudaMemcpy(h.data(), d, n * sizeof(T), cudaMemcpyDeviceToHost), "cudaMemcpy");
    return h;
}
template <class T> static bool SameBytes(const T& a, const T& b) { return std::memcmp(&a, &b, sizeof(T)) == 0; }
static bool SameDoubles(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0);
}

// test_air_robin (e)'s default beta: sigma_s A |tau|, closed (infinite) for a wall of tau 0
static std::vector<double> DefaultBeta(const air::WallList& walls) {
    std::vector<double> beta(walls.n);
    for (int w = 0; w < walls.n; ++w)
        beta[w] = walls.host_walls[w].tau == 0 ? std::numeric_limits<double>::infinity() : kSigma * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
    return beta;
}

// (h): about ns nanoseconds of the device's global timer on one thread, then the time spun into *out (a word of its own)
__global__ void SpinKernel(unsigned long long ns, unsigned long long* out) {
    unsigned long long t0 = 0, t = 0;
    asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t0));
    do {
        asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t));
    } while (t - t0 < ns);
    *out = t - t0;
}

// (h): the probe's part of a solver's step record (its three slots and sums), copied after the join
struct ProbeWords {
    air::SolveSlot slot[3];
    double M[3], m_a_sum;
};
static ProbeWords ProbeWordsOf(const air::AirSolver& s) {
    air::StepRecord rec;
    assert(s.step_record_bytes() == sizeof(air::StepRecord));
    CheckCuda(cudaMemcpy(&rec, s.step_record_device(), sizeof(rec), cudaMemcpyDeviceToHost), "the step record");
    ProbeWords w;
    for (int d = 0; d < 3; ++d) w.slot[d] = rec.probe[d], w.M[d] = rec.probe_M[d];
    w.m_a_sum = rec.probe_m_a_sum;
    return w;
}
static bool SameProbeWords(const ProbeWords& a, const ProbeWords& b) {
    bool same = SameBytes(a.M, b.M) && SameBytes(a.m_a_sum, b.m_a_sum);
    for (int d = 0; d < 3; ++d)
        same = same && a.slot[d].iters == b.slot[d].iters && a.slot[d].converged == b.slot[d].converged && SameBytes(a.slot[d].residual, b.slot[d].residual);
    return same;
}

// runs a command with its stdout and stderr into log (cmd.exe on Windows); its exit code
static int Run(const std::string& cmd, const fs::path& log) {
    std::string c = cmd + " >\"" + log.string() + "\" 2>&1";
#ifdef _WIN32
    c = "\"" + c + "\"";   // cmd.exe /c removes the outer pair of quotes
#endif
    return std::system(c.c_str());
}

int main() {
    fs::remove_all(kOut);
    fs::create_directories(kOut);
    const double centre[3] = {0.5, 0.5, 0.5}, ez[3] = {0, 0, 1};
    const double r14 = std::sqrt(14.0), tilt[3] = {1 / r14, 2 / r14, 3 / r14};
    const fs::path flat = WritePlate(kPlate10, ez, centre, "plate_flat.obj"), tilted = WritePlate(kPlate10, tilt, centre, "plate_tilted.obj");

    // (a), (b), (e), (f): the plate normal to z
    air::AirSolver solver(Scene(flat, Oscillate(ez), 5, false, "flat"));
    std::vector<double> m_a;
    assert(ThrowsLogic([&] { solver.probe(nullptr); }, "AirSolver::probe: no step in progress"));
    assert(ThrowsLogic([&] { solver.ledger_row((kOut / "early.csv").string()); }, "ledger_row: no committed step"));
    const air::StepInfo s1 = solver.begin_prescribed(0, kStep);
    assert(s1.n_walls > 0 && s1.n_pockets == 0);
    for (int w = 0; w < s1.n_walls; ++w) assert(solver.walls().host_walls[w].pocket_side == 0);   // the open box has no pocket
    assert(ThrowsLogic([&] { solver.ledger_row((kOut / "early.csv").string()); }, "in progress"));
    m_a.assign(s1.n_walls, -1.0);
    const FaceState before = ReadFaces(solver);
    const air::ProbeInfo pa = solver.probe(m_a.data());
    assert(SameFaces(before, ReadFaces(solver)));   // the probe touches no face velocity, dye or type byte
    const double trace_a = CheckProbe(solver, pa, m_a, "a");
    assert(pa.solve[0].iters == 0 && pa.solve[1].iters == 0 && pa.M[0] == 0 && pa.M[1] == 0 && pa.solve[2].iters > 0);
    assert(ThrowsLogic([&] { solver.probe(m_a.data()); }, "probed already"));
    const std::vector<double> w_c = CommitDatum(solver);
    const air::CommitInfo c1 = solver.commit(w_c.data(), nullptr);
    assert(c1.solve.converged == 1);
    assert(ThrowsLogic([&] { solver.probe(m_a.data()); }, "committed already"));

    // (b) a second solver: the same step without the probe
    {
        air::AirSolver twin(Scene(flat, Oscillate(ez), 5, false, "flat_twin"));
        twin.begin_prescribed(0, kStep);
        const std::vector<double> w = CommitDatum(twin);
        assert(w == w_c);
        twin.commit(w.data(), nullptr);
        assert(air::LastCommitJ(twin) == air::LastCommitJ(solver));
        for (int c : {4, 6, 7, 8}) assert(SameBits(air::ReadLeafChannel(twin, c), air::ReadLeafChannel(solver, c)));
        const air::LedgerRow& r = twin.ledger_values();   // (f) a step without a probe
        assert(r.probe == 0 && r.probe_iters == 0 && r.m_a_trace == 0 && r.m_a_heave == 0 && r.probe_ms == 0 && r.commit_iters > 0);
        assert(r.J_norm == solver.ledger_values().J_norm);
    }

    // (f) the ledger of step 1 (probe, commit) and step 2 (step_prescribed with a probe)
    const fs::path csv = kOut / "ledger.csv";
    {
        const air::LedgerRow& r = solver.ledger_values();
        assert(r.step == 1 && r.t == 0 && r.h == kStep && r.n_walls == s1.n_walls && r.n_leaf_cells == s1.n_leaf_cells && r.n_particles == 0);
        assert(r.poisson_iters == c1.solve.iters && r.commit_iters == c1.solve.iters);   // no Robin solve: the step has no pocket
        assert(r.poisson_residual > 0 && r.poisson_residual <= 1e-6);
        assert(r.probe == 1 && r.probe_iters == pa.solve[0].iters + pa.solve[1].iters + pa.solve[2].iters && r.probe_iters > 0);
        assert(r.m_a_trace == pa.m_a_sum && r.m_a_heave == pa.M[2] && r.m_a_heave > 0);
        double j1 = 0;
        for (const double j : air::LastCommitJ(solver)) j1 += std::abs(j);
        assert(r.J_norm > 0 && std::abs(r.J_norm - j1) <= 1e-12 * r.J_norm);   // CM section 10: sum_f |J_c,f|
        assert(r.mom_tan == 0);   // every wall a z face with tau n = e_z
        assert(r.max_speed > 0 && r.hash_load_max > 0 && r.hash_load_max < 0.5);
        assert(r.n_band_tiles == s1.n_band_tiles && r.n_locked_tiles >= r.n_band_tiles && r.n_band_tiles > 0 && r.labelling_passes > 0);
        assert(r.probe_ms > 0 && r.robin_ms == 0 && r.commit_ms > 0 && r.walls_ms > 0 && r.components_ms > 0 && r.n_components == s1.n_components);
        solver.ledger_row(csv.string());
    }
    air::ProbeInfo p2;
    const std::pair<air::StepInfo, air::CommitInfo> step2 = solver.step_prescribed(kStep, kStep, &p2);
    assert(p2.probed == 1 && std::abs(p2.trace - trace_a) <= 0.05 * trace_a);   // the plate moved by a fraction of a cell
    {
        const air::LedgerRow& r = solver.ledger_values();
        assert(r.step == 2 && r.t == kStep && r.n_walls == step2.first.n_walls && r.commit_iters == step2.second.solve.iters);
        assert(r.poisson_iters == step2.second.solve.iters && r.probe == 1 && r.probe_iters == p2.solve[0].iters + p2.solve[1].iters + p2.solve[2].iters);
        assert(r.m_a_trace == p2.m_a_sum && r.m_a_heave == p2.M[2] && r.probe_ms > 0);
        solver.ledger_row(csv.string());
    }
    solver.flush_ledger();   // S7 A14: the rows are buffered until a flush
    {
        std::ifstream in(csv);
        std::vector<std::string> lines;
        for (std::string line; std::getline(in, line);) lines.push_back(line);
        const std::vector<std::string> names = air::LedgerColumns();
        std::string column_line;
        for (size_t c = 0; c < names.size(); ++c) column_line += (c ? "," : "") + names[c];
        assert(names.size() == 51 && lines.size() == 1 + 7 + 1 + 2);   // S7 Task 2's six columns after the 43 (cg_graph, A15's five), Task 8's adapt_passes, Task 9's growth_calls (Task 8's review M-4)
        assert(lines[1] == "# floor_z nan" && lines[2] == "# fine_level 5" && lines[4] == "# particles_per_cell 8" && lines[8] == column_line);
        for (int row = 0; row < 2; ++row) {
            std::stringstream ss(lines[9 + row]);
            int values = 0;
            for (std::string v; std::getline(ss, v, ',');) ++values;
            assert(values == 51 && lines[9 + row].rfind(std::to_string(row + 1) + ",", 0) == 0);
        }
        const fs::path log = kOut / "air_ledger.txt";
        assert(Run("python \"" + (kRoot / "tool" / "air_ledger.py").string() + "\" \"" + csv.string() + "\"", log) == 0);
        std::ifstream lin(log);
        const std::string summary((std::istreambuf_iterator<char>(lin)), std::istreambuf_iterator<char>());
        assert(Contains(summary, "2 steps") && Contains(summary, "poisson_iters") && Contains(summary, "m_a_heave") && Contains(summary, "# fine_level 5"));
    }

    // (e) a failed begin_step (the tile-hash load check at a test-only capacity of one tile at fine_level), then a probe
    air::SetTileHashCapacity(solver, 5, 1);
    bool failed = false;
    try {
        solver.begin_prescribed(2 * kStep, kStep);
    } catch (const std::runtime_error&) {
        failed = true;
    }
    assert(failed);
    assert(ThrowsLogic([&] { solver.probe(m_a.data()); }, "failed in begin_step"));
    assert(ThrowsLogic([&] { solver.dump((kOut / "failed.airdump").string()); }, "AirSolver::dump: step 3 failed in begin_step"));
    assert(ThrowsLogic([&] { solver.ledger_row(csv.string()); }, "failed"));
    assert(!fs::exists(kOut / "failed.airdump"));

    // (c) the tilted plate
    double trace_c = 0, ratio[3] = {0, 0, 0}, mom_tan_c = 0;
    {
        air::AirSolver tilted_solver(Scene(tilted, Oscillate(tilt), 5, false, "tilted"));
        const air::StepInfo s = tilted_solver.begin_prescribed(0, kStep);
        std::vector<double> m(s.n_walls, -1.0);
        const FaceState b = ReadFaces(tilted_solver);
        const air::ProbeInfo p = tilted_solver.probe(m.data());
        assert(SameFaces(b, ReadFaces(tilted_solver)));
        trace_c = CheckProbe(tilted_solver, p, m, "c");
        for (int d = 0; d < 3; ++d) assert(p.solve[d].iters > 0 && p.M[d] > 0), ratio[d] = p.M[d] / trace_c;
        assert(std::abs(trace_c - trace_a) <= 0.25 * trace_a);
        const std::vector<double> w = CommitDatum(tilted_solver);
        tilted_solver.commit(w.data(), nullptr);
        mom_tan_c = tilted_solver.ledger_values().mom_tan;
        assert(mom_tan_c > 0 && tilted_solver.ledger_values().J_norm > 0);
    }

    // (d) the pocket below the 90 cm plate
    int pocket_cells = 0;
    {
        const double low[3] = {0.5, 0.5, 0.3};
        const fs::path plate90 = WritePlate(kPlate90, ez, low, "plate90.obj");
        air::AirSolver pocket_solver(Scene(plate90, json{{"type", "static"}}, 4, true, "pocket"));
        const air::StepInfo s = pocket_solver.begin_prescribed(0, kStep);
        assert(s.n_pockets >= 1 && s.n_components >= 2);
        std::vector<air::Component> comps(s.n_components);
        assert(pocket_solver.components(comps.data(), s.n_components) == s.n_components);
        int n_open = 0;
        for (const air::Component& c : comps) n_open += c.open;
        assert(n_open >= 1);
        std::vector<double> m(s.n_walls, -1.0);
        const FaceState b = ReadFaces(pocket_solver);
        const air::ProbeInfo p = pocket_solver.probe(m.data());
        assert(SameFaces(b, ReadFaces(pocket_solver)));
        for (const double v : m) assert(std::isfinite(v) && v >= 0);
        for (int d = 0; d < 3; ++d) assert(p.solve[d].converged == 1);
        assert(p.M[2] > 0);
        // every wall has the pocket below the plate on one side: pocket_side 1, as its two components say (S2 section 8)
        const air::WallList pw = pocket_solver.walls();
        const std::vector<std::pair<int, int>> wc = air::WallComponents(pocket_solver);
        assert(pw.n == s.n_walls && int(wc.size()) == pw.n);
        for (int w = 0; w < pw.n; ++w)
            assert(pw.host_walls[w].pocket_side == 1 && (wc[w].first >= n_open || wc[w].second >= n_open));
        const std::vector<uint32_t> labels = air::ComponentLabels(pocket_solver);
        const std::vector<float> x = air::ReadLeafChannel(pocket_solver, 0);   // the z probe's x, masked
        assert(labels.size() == x.size());
        for (size_t i = 0; i < labels.size(); ++i)
            if (labels[i] != air::kNoComponentLabel && int(labels[i]) >= n_open) assert(x[i] == 0.f), ++pocket_cells;
        assert(pocket_cells > 0);
    }

    // (e) a solver without a sheet
    {
        json j = Scene(flat, Oscillate(ez), 3, true, "no_sheet");
        j["scene"]["box"].erase("sheets");
        air::AirSolver plain(j);
        plain.begin_step(0, kStep);
        assert(ThrowsLogic([&] { plain.probe(nullptr); }, "AirSolver::probe: the solver has no sheet"));
    }

    // (g) S7 phase 2 Task 5 (spec 7.5): the probe at 1e-4 against 1e-6 on twin particle-free solvers, three steps each, flat and tilted
    for (const bool graph : {false, true}) for (const bool tilted_plate : {false, true}) {   // the loop CG and the CG graph (the s7 path)
        const fs::path& mesh = tilted_plate ? tilted : flat;
        const double* n = tilted_plate ? tilt : ez;
        air::AirSolver a(Scene(mesh, Oscillate(n), 5, false, std::string(tilted_plate ? "g_tilt_6" : "g_flat_6") + (graph ? "g" : "l")));
        air::AirSolver b(Scene(mesh, Oscillate(n), 5, false, std::string(tilted_plate ? "g_tilt_4" : "g_flat_4") + (graph ? "g" : "l")));
        a.set_cg_graph(graph), b.set_cg_graph(graph);
        b.set_probe_tol(1e-4);
        double worst_sum = 0, worst_M = 0, worst_wall = 0;
        int iters_a = 0, iters_b = 0;
        for (int step = 0; step < 3; ++step) {
            const air::StepInfo sa = a.begin_prescribed(step * kStep, kStep), sb = b.begin_prescribed(step * kStep, kStep);
            assert(sa.n_walls == sb.n_walls && sa.n_walls > 0);
            std::vector<double> ma(sa.n_walls), mb(sb.n_walls);
            const air::ProbeInfo pa_ = a.probe(ma.data()), pb_ = b.probe(mb.data());
            double max_ma = 0, max_diff = 0;
            for (int f = 0; f < sa.n_walls; ++f) max_ma = std::max(max_ma, ma[f]), max_diff = std::max(max_diff, std::fabs(mb[f] - ma[f]));
            const double rel_sum = std::fabs(pb_.m_a_sum - pa_.m_a_sum) / pa_.m_a_sum;
            assert(pa_.m_a_sum > 0 && rel_sum <= 1e-4);                                   // P-RB12: the sum within 1e-4 relative
            for (int d = 0; d < 3; ++d) {
                const double rel_M = std::fabs(pb_.M[d] - pa_.M[d]) / pa_.trace;
                assert(rel_M <= 1e-4);                                                    // each M_dd within 1e-4 of tr M_a
                worst_M = std::max(worst_M, rel_M);
                assert(pb_.solve[d].converged == 1 && pb_.solve[d].residual <= 1e-4);
                iters_a += pa_.solve[d].iters, iters_b += pb_.solve[d].iters;
            }
            assert(max_ma > 0 && max_diff / max_ma <= 1e-4);                              // spec 3.4: m_a within 1e-4, per wall
            worst_sum = std::max(worst_sum, rel_sum), worst_wall = std::max(worst_wall, max_diff / max_ma);
            const std::vector<double> wa = CommitDatum(a), wb = CommitDatum(b);
            assert(wa == wb);
            a.commit(wa.data(), nullptr), b.commit(wb.data(), nullptr);
            assert(air::LastCommitJ(a) == air::LastCommitJ(b));                           // the probe leaves the step as it found it
            for (int c : {4, 6, 7, 8}) assert(SameBits(air::ReadLeafChannel(a, c), air::ReadLeafChannel(b, c)));
        }
        assert(iters_b < iters_a);
        std::printf("(g) %s, %s CG: the probe at 1e-4 against 1e-6, 3 steps: sum m_a within %.2e, M_dd within %.2e of tr M_a, the per-wall largest "
                    "|dm_a| / max m_a %.2e (<= 1e-4); %d against %d iterations; the commits bit for bit\n",
                    tilted_plate ? "tilted" : "flat", graph ? "graph" : "loop", worst_sum, worst_M, worst_wall, iters_b, iters_a);
    }
    {
        air::AirSolver c(Scene(flat, Oscillate(ez), 5, false, "g_refused"));
        for (const double bad : {0.0, -1e-4, 0.1, std::nan("")}) {
            bool threw = false;
            try {
                c.set_probe_tol(bad);
            } catch (const std::invalid_argument& e) {
                threw = Contains(e.what(), "probe_tol");
            }
            assert(threw);
        }
        std::printf("(g) set_probe_tol refuses 0, -1e-4, 0.1 and NaN naming probe_tol\n");
    }

    // (h), (i) S7 phase 2 Task 5b (spec 7.5's measured option): A's probe in place, B's on its own stream, the CG graph on both
    unsigned long long* d_spin = nullptr;
    CheckCuda(cudaMalloc(&d_spin, sizeof(unsigned long long)), "the spin's word");
    for (const bool tilted_plate : {false, true}) {
        const fs::path& mesh = tilted_plate ? tilted : flat;
        const double* n = tilted_plate ? tilt : ez;
        const std::string name = tilted_plate ? "tilted" : "flat";
        air::AirSolver a(Scene(mesh, Oscillate(n), 5, false, "h_a_" + name));
        air::AirSolver b(Scene(mesh, Oscillate(n), 5, false, "h_b_" + name));
        a.set_cg_graph(true), b.set_cg_graph(true);
        b.set_probe_stream(true);
        double spun_ms = 1e30, probe_ms_a = 0, probe_ms_b = 0;
        int iters = 0;
        for (int step = 0; step < 6; ++step) {
            const bool robin_case = step >= 3;   // (h) the steps 0 to 2, (i) the steps 3 to 5
            const air::StepInfo sa = a.begin_prescribed(step * kStep, kStep), sb = b.begin_prescribed(step * kStep, kStep);
            assert(sa.n_walls == sb.n_walls && sa.n_walls > 0);
            const size_t nw = size_t(sa.n_walls);
            double* dm_a = ToDevice(std::vector<double>(nw, -1.0));
            double* dm_b = ToDevice(std::vector<double>(nw, -2.0));
            std::vector<double> J_a, J_b, nu_a, nu_b;
            if (!robin_case) {
                a.probe_device(dm_a);
                b.probe_device(dm_b);
                SpinKernel<<<1, 1, 0, cudaStreamLegacy>>>(5000000ull, d_spin);   // about 5 ms on the legacy stream while B's probe runs
                CheckCuda(cudaGetLastError(), "the spin");
                b.join_probe_device();
                spun_ms = std::min(spun_ms, double(FromDevice(d_spin, 1)[0]) * 1e-6);
            } else {
                const std::vector<double> sigma_a = air::PrescribedNormalSpeeds(a), beta_a = DefaultBeta(a.walls());
                const std::vector<double> sigma_b = air::PrescribedNormalSpeeds(b), beta_b = DefaultBeta(b.walls());
                assert(SameDoubles(sigma_a, sigma_b) && SameDoubles(beta_a, beta_b));
                double *ds_a = ToDevice(sigma_a), *db_a = ToDevice(beta_a), *dJ_a = ToDevice(std::vector<double>(nw, -1.0)),
                       *dnu_a = ToDevice(std::vector<double>(nw, -1.0));
                double *ds_b = ToDevice(sigma_b), *db_b = ToDevice(beta_b), *dJ_b = ToDevice(std::vector<double>(nw, -2.0)),
                       *dnu_b = ToDevice(std::vector<double>(nw, -2.0));
                a.probe_device(dm_a);
                a.robin_solve_device(ds_a, db_a, dJ_a, dnu_a, 1e-6, 0);
                b.probe_device(dm_b);
                b.robin_solve_device(ds_b, db_b, dJ_b, dnu_b, 1e-6, 0);   // no join_probe_device: the solver's own join
                J_a = FromDevice(dJ_a, nw), nu_a = FromDevice(dnu_a, nw), J_b = FromDevice(dJ_b, nw), nu_b = FromDevice(dnu_b, nw);
                for (double* p : {ds_a, db_a, dJ_a, dnu_a, ds_b, db_b, dJ_b, dnu_b}) CheckCuda(cudaFree(p), "cudaFree");
                if (!(SameDoubles(J_a, J_b) && SameDoubles(nu_a, nu_b))) {
                    std::fprintf(stderr, "(i) %s step %d: B's Robin solve after its probe differs from A's (J %d, nu %d)\n", name.c_str(), step,
                                 int(SameDoubles(J_a, J_b)), int(SameDoubles(nu_a, nu_b)));
                    assert(false);
                }
            }
            const std::vector<double> ma = FromDevice(dm_a, nw), mb = FromDevice(dm_b, nw);
            const ProbeWords wa = ProbeWordsOf(a), wb = ProbeWordsOf(b);
            if (!(SameDoubles(ma, mb) && SameProbeWords(wa, wb))) {
                std::fprintf(stderr, "(%s) %s step %d: B's probe on its stream differs from A's in place (m_a %d, the slots and sums %d)\n",
                             robin_case ? "i" : "h", name.c_str(), step, int(SameDoubles(ma, mb)), int(SameProbeWords(wa, wb)));
                assert(false);
            }
            assert(wa.m_a_sum > 0 && wa.slot[2].converged == 1);
            for (int d = 0; d < 3; ++d) iters += wa.slot[d].iters;
            CheckCuda(cudaFree(dm_a), "cudaFree"), CheckCuda(cudaFree(dm_b), "cudaFree");
            const std::vector<double> w_a = CommitDatum(a), w_b = CommitDatum(b);
            assert(w_a == w_b);
            a.commit(w_a.data(), nullptr), b.commit(w_b.data(), nullptr);
            assert(air::LastCommitJ(a) == air::LastCommitJ(b));
            for (int c : {4, 6, 7, 8}) assert(SameBits(air::ReadLeafChannel(a, c), air::ReadLeafChannel(b, c)));
            assert(a.ledger_values().probe == 1 && b.ledger_values().probe == 1 && a.ledger_values().m_a_trace == b.ledger_values().m_a_trace);
            probe_ms_a += a.ledger_values().probe_ms, probe_ms_b += b.ledger_values().probe_ms;
        }
        std::printf("(h), (i) %s: B's probe on its stream (beside a %.2f ms legacy-stream spin, then after it B's Robin solve without the "
                    "caller's join) bit for bit A's in place over 6 steps (%d iterations): m_a, the slots and sums, J and nu, the commits; "
                    "probe_ms %.2f in place, %.2f on the stream\n",
                    name.c_str(), spun_ms, iters, probe_ms_a, probe_ms_b);
    }
    CheckCuda(cudaFree(d_spin), "cudaFree");

    std::printf("test_air_probe: OK (tr M_a %.4e kg normal to z, %.4e tilted, 0.455 rho c^3 = %.4e; tilted M_dd / tr %.3f %.3f %.3f vs n_d^2 %.3f "
                "%.3f %.3f; mom_tan %.3e tilted; %d pocket cells masked)\n",
                trace_a, trace_c, kHeave, ratio[0], ratio[1], ratio[2], 1 / 14.0, 4 / 14.0, 9 / 14.0, mom_tan_c, pocket_cells);
    return 0;
}
