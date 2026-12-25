// The facade air::Air (S2 section 8, P15; src/air/air_facade.h), driven through its header alone.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// This file includes air_facade.h, the standard library and the CUDA runtime, and links the target air_facade only
// (test/CMakeLists.txt): nothing of Cirrus, of nlohmann json or of air's other headers is on its include path. C++17.
// The scene, as JSON text (SceneDesc): the plan's 0.5 m box is a 1 m box (a box scene's domain is whole metres) with all six sides
// open, fine_level 5 (dx = 1/256 m), rho 1.2, a uniform stream of 0.2 m/s along z (inflow_velocity: the initial velocity
// everywhere), so that the walls carry a jump of x and J is not 0, particles seeded around the centre (scene.box.refine, initial),
// dump_format 2; the sheet is the 10 x 10 cm plate (asset/air/plate_10x10.obj, normal +z, at the centre), read here by a minimal
// OBJ parser into a SheetMesh (host triangles) and held at rest: x the OBJ's positions, v = 0 and known = 0 (an interface sheet),
// three device arrays allocated here with cudaMalloc. Each step's h is min(5 ms, the CFL step size: the last commit's
// CommitInfo::dt_cfl, or initial_dt_cfl() before the first), as S3's driver takes it (S3 section 4.2): 5 ms at the first step
// (the stream's CFL step size is 9.8 ms), then about 2.5 to 3 ms (the flow around the plate's edges reaches about 0.8 m/s).
// (a0) a scene error: the same scene text with an unknown key in scene.box, which Cirrus's parser refuses by throwing a
//     std::string (Error()); the facade's constructor throws std::runtime_error with that message instead, so that a C++20 caller
//     catches it as a std::exception; and the same with a brace in a string value (the side z+ "{open}"), whose message carries the
//     value as it is (Error() prints its message as fmt's argument; as fmt's format string the brace threw fmt::format_error
//     instead of the message);
// (a) misuse on the fresh solver, each a std::logic_error naming the call: restore() without a snapshot, snapshot() before the
//     flow-map ring is full (1 of its 7 grids), begin_step before set_sheet, set_sheet twice, discard(), commit, robin_solve and
//     probe without begin_step, ledger_row before a commit; begin_step with a null device pointer (each of the three) throws
//     std::invalid_argument before the step begins, and the solver goes on as if the call had not been made (walls() and
//     components() do not throw: no failed step; the next calls are those of a fresh run);
// (b) flowmap_stride + 1 = 6 steps, the ring's filling (a snapshot before step 6 throws: 6 of its 7 grids), each: begin_step;
//     walls() non-empty, as many as StepInfo::n_walls, with area > 0, |tau| <= 1 and pocket_side 0 (an open box has no pocket);
//     components() >= 1, the first open (the open components come first); warm_start_J written and finite (0 at step 1, which
//     has no previous commit, and not all 0 from step 2 on: the previous commit's pressure impulse P); two robin_solve with sigma_tilde = 0 and
//     beta = sigma_s A |tau| (sigma_s 0.08 kg/m^2): converged, J finite and not all 0 (the stream's jump of x across the
//     plate), nu = sigma_tilde + J / beta to 1e-12, the second call's J and nu bit for bit the first's (repeatable); one probe:
//     m_a finite and >= 0, its sum > 0; commit(w_c = 0) (the plate held): converged, J_c finite, dt_cfl finite and > 0. Every
//     output array is filled with NaN before its call, so that "finite" says the facade wrote it. At step 1 also: a second
//     probe, begin_step and snapshot() during the step, and after the commit a second commit, robin_solve, probe and warm_start_J
//     (which outside a step would read the P of the commit before last) throw std::logic_error. The flow-map gauge (S2 P16, CM
//     section 7.7): flowmap_phase() is (n - 1) mod 5 between step n's begin_step and its commit and n mod 5 after it (the step
//     being built); and J_c is the step's pressure impulse, which the next step's
//     warm start reads back from the per-cell P: from step 2 on, warm_start_J equals the previous step's J_c on the same walls (the
//     held plate's, matched by triangle, axis and barycentric weights) to 1e-5 of max |J_c| (P is a float channel; 3e-7 to 4.3e-7
//     measured; rho tau A [x_c], the cycle's gauge, would differ from the step's J_c by J_prev,mat + K);
// (c) a snapshot before step 7, begin_step, discard(): walls() and components() are empty and commit throws; step 7 again, whole,
//     with a warm start (the discard kept the previous commit's P);
// (d) a failed begin_step: a snapshot before step 8, begin_step with every vertex at one point (every triangle without area:
//     the upload refuses it with std::invalid_argument after the step began); then walls(), components(), initial_dt_cfl(),
//     begin_step, commit, robin_solve, probe, warm_start_J, flowmap_phase(), snapshot(), dump and ledger_row throw std::logic_error
//     "step 8 failed in begin_step" (the solver's checks, which the facade passes on), until restore() goes back to the
//     snapshot; step 8 then runs;
// (e) the ledger and the dump through the facade: ledger_row appends the last commit's row to a CSV (its header lines first),
//     dump writes the grid as AIRDUMP2 (the scene's dump_format).
// The summary line gives the steps, the walls, the components, max |J|, max |J0|, the sum of m_a, the step sizes and the misuses.
#include "air_facade.h"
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
constexpr int kRingSteps = 6;     // flowmap_stride + 1: the steps that fill the ring of flowmap_stride + 2 grids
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

static bool AllFinite(const std::vector<double>& v) {
    return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
}
static double MaxAbs(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m = std::max(m, std::abs(x));
    return m;
}

// begin_step, then (b)'s checks and calls; with misuse, the misuse of a step in progress; the step is left in progress. J0_out (may be
// nullptr) gets the warm start
static air::WallList Begin(air::Air& facade, double t, double h, const air::SheetState& state, bool warm, Totals& totals, bool misuse,
                           std::vector<double>* J0_out = nullptr) {
    const air::StepInfo info = facade.begin_step(t, h, state);
    const air::WallList walls = facade.walls();
    const int n = walls.n;
    assert(n > 0 && walls.host_walls != nullptr && n == info.n_walls && info.n_pockets == 0 && info.dx_band == 1.0 / 256);
    for (int w = 0; w < n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        assert(f.area > 0 && std::abs(f.tau) <= 1 && f.pocket_side == 0 && f.axis >= 0 && f.axis < 3);
    }
    // the components: the open box is one, open
    const int n_comp = facade.components(nullptr, 0);
    assert(n_comp >= 1 && n_comp == info.n_components);
    std::vector<air::Component> comps(n_comp);
    assert(facade.components(comps.data(), n_comp) == n_comp && comps[0].open == 1 && comps[0].cells > 0);
    // the warm start: the previous commit's pressure impulse P on these walls, 0 without one
    std::vector<double> J0(n, kNaN);
    facade.warm_start_J(J0.data());
    assert(AllFinite(J0) && (warm ? MaxAbs(J0) > 0 : MaxAbs(J0) == 0));
    if (J0_out) *J0_out = J0;
    // two Robin solves with sigma_tilde = 0 and beta = sigma_s A |tau| (a wall of tau 0 closed: beta infinite)
    const std::vector<double> sigma(n, 0.0);
    std::vector<double> beta(n);
    for (int w = 0; w < n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        beta[w] = f.tau == 0 ? std::numeric_limits<double>::infinity() : kSigma * f.area * std::abs(f.tau);
    }
    std::vector<double> J[2], nu[2];
    for (int k = 0; k < 2; ++k) {
        J[k].assign(n, kNaN), nu[k].assign(n, kNaN);
        air::SolveInfo s;
        s.converged = -1;
        facade.robin_solve(sigma.data(), beta.data(), J[k].data(), nu[k].data(), &s);
        assert(s.converged == 1 && s.iters > 0 && s.residual <= 1e-6);
        assert(AllFinite(J[k]));
        for (int w = 0; w < n; ++w) {
            const double expected = sigma[w] + J[k][w] / beta[w];
            assert(std::abs(nu[k][w] - expected) <= 1e-12 * std::max(1.0, std::abs(expected)));
        }
    }
    assert(std::memcmp(J[0].data(), J[1].data(), n * sizeof(double)) == 0 && std::memcmp(nu[0].data(), nu[1].data(), n * sizeof(double)) == 0);
    assert(MaxAbs(J[0]) > 0);   // the stream's jump of x across the plate: with J all 0 the check of nu above would hold vacuously
    // the probe
    std::vector<double> m_a(n, kNaN);
    facade.probe(m_a.data());
    double sum_m_a = 0;
    for (const double m : m_a) assert(std::isfinite(m) && m >= 0), sum_m_a += m;
    assert(sum_m_a > 0);
    if (misuse) {
        ExpectLogic("a second probe", {"AirSolver::probe", "probed already"}, [&] { facade.probe(m_a.data()); });
        ExpectLogic("begin_step during a step", {"AirSolver::begin_step", "is in progress"}, [&] { facade.begin_step(t, h, state); });
        ExpectLogic("snapshot() during a step", {"AirSolver::snapshot", "is in progress"}, [&] { facade.snapshot(); });
    }
    ++totals.steps;
    totals.walls = n, totals.components = n_comp;
    totals.max_J = std::max(totals.max_J, MaxAbs(J[0])), totals.max_J0 = std::max(totals.max_J0, MaxAbs(J0));
    totals.sum_m_a = sum_m_a;
    return walls;
}

// commit(w_c = 0), the plate held at rest, of the step of size h; returns the next step's h, min(kStep, dt_cfl). J_c_out (may be
// nullptr) gets J_c
static double Commit(air::Air& facade, int n, double h, Totals& totals, std::vector<double>* J_c_out = nullptr) {
    const std::vector<double> w_c(n, 0.0);
    std::vector<double> J_c(n, kNaN);
    const air::CommitInfo c = facade.commit(w_c.data(), J_c.data());
    assert(c.solve.converged == 1 && AllFinite(J_c) && std::isfinite(c.dt_cfl) && c.dt_cfl > 0);
    if (J_c_out) *J_c_out = J_c;
    totals.h_min = std::min(totals.h_min, h), totals.h_max = std::max(totals.h_max, h);
    return std::min(kStep, c.dt_cfl);
}

// a wall's key across steps: its triangle, axis and barycentric weights (the held plate crosses the same faces at every step)
using WallKey = std::tuple<int, int, double, double, double>;
static std::vector<WallKey> Keys(const air::WallList& walls) {
    std::vector<WallKey> keys;
    for (int w = 0; w < walls.n; ++w) {
        const air::Wall& f = walls.host_walls[w];
        keys.emplace_back(f.triangle, f.axis, f.b[0], f.b[1], f.b[2]);
    }
    return keys;
}

// a whole step from t of size h; returns the next step's h
static double Step(air::Air& facade, double t, double h, const air::SheetState& state, bool warm, Totals& totals) {
    const air::WallList walls = Begin(facade, t, h, state, warm, totals, false);
    return Commit(facade, walls.n, h, totals);
}

// ------------------------------------------------------------------------------------------------------------ main

int main() {
    fs::remove_all(kOut);
    fs::create_directories(kOut);

    // the plate, at rest: positions, zero velocities, known 0 (an interface sheet); and the plate flattened to one point
    const Obj plate = ReadObj(kPlate10);
    const int nv = int(plate.x.size() / 3), nt = int(plate.tris.size() / 3);
    assert(nv == 441 && nt == 800);
    double* d_x = ToDevice(plate.x);
    double* d_v = ToDevice(std::vector<double>(plate.x.size(), 0.0));
    uint8_t* d_known = ToDevice(std::vector<uint8_t>(nv, 0));
    double* d_flat = ToDevice(std::vector<double>(plate.x.size(), 0.5));
    air::SheetMesh mesh;
    mesh.n_vertices = nv, mesh.n_triangles = nt, mesh.triangles = plate.tris.data();
    air::SheetState state;
    state.d_x = d_x, state.d_v = d_v, state.d_known = d_known;
    air::SheetState flat = state;
    flat.d_x = d_flat;
    {   // (a0) a scene error, Cirrus's std::string, as std::runtime_error
        const std::string bad = SceneJson(kOut / "bad", R"("bogus_key": 1, )");
        air::SceneDesc bad_desc;
        bad_desc.json_text = bad.c_str();
        ExpectThrow<std::runtime_error>("a scene with an unknown key", {"box scene: unknown key bogus_key"},
                                        [&] { air::Air bad_air(bad_desc); });
    }
    {   // (a0) a brace in a scene value, which Cirrus's message carries as it is
        std::string bad = SceneJson(kOut / "brace");
        const std::string side = R"("z+": "open")";
        const size_t at = bad.find(side);
        assert(at != std::string::npos);
        bad.replace(at, side.size(), R"("z+": "{open}")");
        air::SceneDesc bad_desc;
        bad_desc.json_text = bad.c_str();
        ExpectThrow<std::runtime_error>("a scene value with a brace", {"box scene: boundary z+ must be neumann or open, got {open}"},
                                        [&] { air::Air bad_air(bad_desc); });
    }
    const std::string json = SceneJson(kOut / "run");
    air::SceneDesc desc;
    desc.json_text = json.c_str();
    air::Air facade(desc);
    Totals totals;

    // (a) misuse on the fresh solver
    ExpectLogic("restore() without a snapshot", {"AirSolver::restore", "restore without snapshot"}, [&] { facade.restore(); });
    ExpectLogic("snapshot() before the ring is full", {"AirSolver::snapshot", "before step 1", "1 of its 7 grids"}, [&] { facade.snapshot(); });
    ExpectLogic("begin_step before set_sheet", {"AirSolver::begin_step", "no sheet"}, [&] { facade.begin_step(0, kStep, state); });
    facade.set_sheet(mesh);
    ExpectLogic("set_sheet twice", {"AirSolver::set_sheet", "a sheet already"}, [&] { facade.set_sheet(mesh); });
    ExpectLogic("discard() without begin_step", {"AirSolver::discard", "discard without begin_step"}, [&] { facade.discard(); });
    ExpectLogic("commit without begin_step", {"AirSolver::commit", "commit without begin_step"}, [&] { facade.commit(nullptr, nullptr); });
    ExpectLogic("robin_solve without begin_step", {"AirSolver::robin_solve", "robin_solve without begin_step"},
                [&] { facade.robin_solve(nullptr, nullptr, nullptr, nullptr, nullptr); });
    ExpectLogic("probe without begin_step", {"AirSolver::probe", "probe without begin_step"}, [&] { facade.probe(nullptr); });
    ExpectLogic("ledger_row before a commit", {"AirSolver::ledger_row", "no committed step"},
                [&] { facade.ledger_row((kOut / "early.csv").string().c_str()); });
    for (int k = 0; k < 3; ++k) {   // a null device pointer: refused before the step begins
        air::SheetState bad = state;
        if (k == 0) bad.d_x = nullptr;
        if (k == 1) bad.d_v = nullptr;
        if (k == 2) bad.d_known = nullptr;
        ExpectThrow<std::invalid_argument>("begin_step with a null device pointer", {"air::Air::begin_step", "no step began"},
                                           [&] { facade.begin_step(0, kStep, bad); });
    }
    assert(facade.walls().n == 0 && facade.components(nullptr, 0) == 0);   // not a failed step: these do not throw
    const double dt0 = facade.initial_dt_cfl();
    assert(std::isfinite(dt0) && dt0 > kStep);

    // (b) steps 1 to 6, which fill the ring
    double t = 0, h = std::min(kStep, dt0);
    std::vector<double> J_prev;        // the previous step's J_c
    std::vector<WallKey> keys_prev;    // and its walls
    for (int n = 1; n <= kRingSteps; ++n) {
        if (n == kRingSteps)
            ExpectLogic("snapshot() before step 6", {"AirSolver::snapshot", "before step 6", "6 of its 7 grids"}, [&] { facade.snapshot(); });
        const bool misuse = n == 1;
        assert(facade.flowmap_phase() == (n - 1) % 5);   // before begin_step: the step to be built
        std::vector<double> J0, J_c;
        const air::WallList walls = Begin(facade, t, h, state, n > 1, totals, misuse, &J0);
        assert(facade.flowmap_phase() == (n - 1) % 5);   // the step in progress
        const std::vector<WallKey> keys = Keys(walls);
        if (n > 1) {   // the warm start reads the previous step's J_c back (its per-cell P), wall by wall
            std::vector<std::pair<WallKey, int>> sorted_prev;
            for (size_t w = 0; w < keys_prev.size(); ++w) sorted_prev.emplace_back(keys_prev[w], int(w));
            std::sort(sorted_prev.begin(), sorted_prev.end());
            double diff = 0;
            for (int w = 0; w < walls.n; ++w) {
                const auto it = std::lower_bound(sorted_prev.begin(), sorted_prev.end(), std::make_pair(keys[w], -1));
                assert(it != sorted_prev.end() && it->first == keys[w]);   // the held plate: the same walls
                diff = std::max(diff, std::abs(J0[w] - J_prev[it->second]));
            }
            assert(int(keys_prev.size()) == walls.n && diff <= 1e-5 * MaxAbs(J_prev));   // P is a float channel: 3e-7 to 4.3e-7 measured
            totals.warm_vs_J_c = std::max(totals.warm_vs_J_c, diff / MaxAbs(J_prev));
        }
        const double next = Commit(facade, walls.n, h, totals, &J_c);
        assert(facade.flowmap_phase() == n % 5);   // after the commit: the next step's
        J_prev = J_c, keys_prev = keys;
        t += h, h = next;
        if (misuse) {
            std::vector<double> buffer(walls.n, 0.0);
            ExpectLogic("a second commit", {"AirSolver::commit", "committed already", "second commit"},
                        [&] { facade.commit(buffer.data(), nullptr); });
            ExpectLogic("robin_solve after the commit", {"AirSolver::robin_solve", "committed already"},
                        [&] { facade.robin_solve(buffer.data(), buffer.data(), nullptr, nullptr, nullptr); });
            ExpectLogic("probe after the commit", {"AirSolver::probe", "committed already"}, [&] { facade.probe(buffer.data()); });
            ExpectLogic("warm_start_J after the commit", {"AirSolver::warm_start_J", "no step in progress", "begin_step first"},
                        [&] { facade.warm_start_J(buffer.data()); });
        }
    }

    // (c) a snapshot before step 7, the step begun and discarded, step 7 again
    facade.snapshot();
    const int walls_dropped = facade.begin_step(t, h, state).n_walls;
    assert(walls_dropped > 0 && facade.walls().n == walls_dropped);
    facade.discard();
    assert(facade.walls().n == 0 && facade.components(nullptr, 0) == 0);
    ExpectLogic("commit after the discard", {"AirSolver::commit", "without begin_step"}, [&] { facade.commit(nullptr, nullptr); });
    const double next = Step(facade, t, h, state, true, totals);
    t += h, h = next;

    // (d) a failed begin_step, undone by restore()
    facade.snapshot();
    ExpectThrow<std::invalid_argument>("begin_step with a sheet without area", {"has no area"}, [&] { facade.begin_step(t, h, flat); });
    std::vector<double> buffer(1, 0.0);
    ExpectLogic("walls() after a failed begin_step", {"AirSolver::walls", "step 8 failed in begin_step"}, [&] { facade.walls(); });
    ExpectLogic("components() after a failed begin_step", {"AirSolver::components", "step 8 failed in begin_step"},
                [&] { facade.components(nullptr, 0); });
    ExpectLogic("initial_dt_cfl() after a failed begin_step", {"AirSolver::initial_dt_cfl", "step 8 failed in begin_step"},
                [&] { facade.initial_dt_cfl(); });
    ExpectLogic("begin_step after a failed begin_step", {"AirSolver::begin_step", "failed in begin_step"}, [&] { facade.begin_step(t, h, state); });
    ExpectLogic("commit after a failed begin_step", {"AirSolver::commit", "failed in begin_step"}, [&] { facade.commit(buffer.data(), nullptr); });
    ExpectLogic("robin_solve after a failed begin_step", {"AirSolver::robin_solve", "failed in begin_step"},
                [&] { facade.robin_solve(buffer.data(), buffer.data(), nullptr, nullptr, nullptr); });
    ExpectLogic("probe after a failed begin_step", {"AirSolver::probe", "failed in begin_step"}, [&] { facade.probe(buffer.data()); });
    ExpectLogic("warm_start_J after a failed begin_step", {"AirSolver::warm_start_J", "failed in begin_step"},
                [&] { facade.warm_start_J(buffer.data()); });
    ExpectLogic("flowmap_phase() after a failed begin_step", {"AirSolver::flowmap_phase", "step 8 failed in begin_step"},
                [&] { facade.flowmap_phase(); });
    ExpectLogic("snapshot() after a failed begin_step", {"AirSolver::snapshot", "failed in begin_step"}, [&] { facade.snapshot(); });
    ExpectLogic("dump after a failed begin_step", {"AirSolver::dump", "failed in begin_step"},
                [&] { facade.dump((kOut / "failed.airdump").string().c_str()); });
    ExpectLogic("ledger_row after a failed begin_step", {"ledger_row", "failed"}, [&] { facade.ledger_row((kOut / "failed.csv").string().c_str()); });
    facade.restore();
    assert(facade.walls().n == 0 && facade.components(nullptr, 0) == 0 && facade.initial_dt_cfl() > 0);
    Step(facade, t, h, state, true, totals);   // step 8

    // (e) the ledger and the dump of step 8
    const fs::path csv = kOut / "ledger.csv", dump = kOut / "step8.airdump";
    facade.ledger_row(csv.string().c_str());
    facade.flush_ledger();   // S7 A14: the rows are buffered until a flush
    facade.dump(dump.string().c_str());
    {
        std::ifstream in(csv);
        std::string first, line;
        std::getline(in, first);
        int header_lines = 1, rows = 0;   // the header lines start with '#', the column names with "step,"
        while (std::getline(in, line)) {
            if (line.rfind("#", 0) == 0 || line.rfind("step,", 0) == 0) ++header_lines;
            else ++rows;
        }
        assert(Contains(first, "# air ledger") && header_lines > 2 && rows == 1);
        char magic[8] = {};
        std::ifstream d(dump, std::ios::binary);
        d.read(magic, 8);
        assert(d.good() && std::memcmp(magic, "AIRDUMP2", 8) == 0);
    }

    for (void* p : {static_cast<void*>(d_x), static_cast<void*>(d_v), static_cast<void*>(d_known), static_cast<void*>(d_flat)})
        CheckCuda(cudaFree(p), "cudaFree");
    std::printf("test_air_facade: OK (%d steps through air_facade.h, one begun and discarded and one failed and restored: %d walls, "
                "%d component(s), the first open; max |J| %.3e kg m/s, max |J0| %.3e kg m/s, sum m_a %.4e kg, h %.4f to %.4f s "
                "(initial_dt_cfl %.4f s); flowmap_phase() the step's; the warm start against the previous J_c within %.1e of max |J_c| at "
                "steps 2 to 6; %d misuses threw)\n",
                totals.steps, totals.walls, totals.components, totals.max_J, totals.max_J0, totals.sum_m_a, totals.h_min, totals.h_max, dt0,
                totals.warm_vs_J_c, g_misuse);
    return 0;
}
