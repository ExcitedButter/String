// The step split of FluidEuler::Advance (S2 section 3.2), the ring's spare grid (S2 section 4.9) and air::AirSolver.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a) app/config/air/box_smokesphere.json, with last_frame 3 and dump_stride 1, runs through Run_FluidEuler (Cirrus's
//     Driver, whose steps call FluidEuler::Advance) and through air::AirSolver (begin_step = AdvanceBegin, commit =
//     AdvanceCommit) stepped by this file's copy of the Driver's step-size rule. The two take the same steps (as many in
//     each frame, of the same sizes), write a byte-identical frame 0, and at frame 3 hold the same leaf tiles with
//     byte-identical cell types and u, v, w, vorticity and dye within the float-atomic noise. The velocities cannot be
//     compared byte for byte: the P2G scatters with float atomicAdd, so two Run_FluidEuler runs of this scene already
//     differ from the first step on (relative L2 about 5e-7 at frame 3, and step sizes by about 3e-7 from frame 2 on,
//     whose first step size is the CFL step size of a field with that noise). The bounds below, 1e-5, are more than 10
//     times that noise (14 times for the vorticity, 20 for u and v, 30 for the step sizes).
// (b) the ring: 1 grid after construction, one more per step, flowmap_stride + 2 from step flowmap_stride + 1 on; the
//     steps after that recycle its oldest grid (steps 7 to 11 here). Also the counts that AirSolver returns.
// Each path runs in a child process (this executable with the argument "driver" or "solver") whose stdout, Cirrus's
// log, goes to a file next to its dumps; the Driver's step sizes are read from its log, where AdvanceBegin prints
// "frame F dt X" (X in fmt's shortest round-trip form).
#include "Common.h"
#include "FluidEulerInitializer.h"
#include "air_dump.h"
#include "air_solver.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kBase = fs::path(CS_TEST_OUTPUT_DIR) / "air_solver_split";
constexpr double kStepSizeTolerance = 1e-5;   // relative, per step
constexpr double kFieldTolerance = 1e-5;      // relative L2 per channel over the INTERIOR cells

// the scene of (a): box_smokesphere.json to frame 3 with a dump every frame, its output in out_dir
static json config(const fs::path& out_dir) {
    std::ifstream in(fs::path(CS_TEST_CONFIG_DIR) / "air" / "box_smokesphere.json");
    assert(in);
    json j;
    in >> j;
    j["driver"]["last_frame"] = 3;
    j["driver"]["output_base_dir"] = out_dir.string();
    j["scene"]["dump_stride"] = 1;
    return j;
}

static fs::path dump_path(const fs::path& dir, int frame) {
    char name[32];
    std::snprintf(name, sizeof name, "fluid%04d.airdump", frame);
    return dir / name;
}

// child "driver": Run_FluidEuler, i.e. FluidEuler::Advance stepped by Cirrus's Driver
static int run_driver() {
    json j = config(kBase / "driver");
    try {
        Run_FluidEuler(j);
    } catch (const std::string& msg) {   // Cirrus's Error()
        std::fprintf(stderr, "driver: %s", msg.c_str());
        return 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "driver: %s\n", e.what());
        return 1;
    }
    return 0;
}

// child "solver": AirSolver stepped by the Driver's step-size rule (src/cirrus/common/Driver.cpp, DriverFunc::Advance),
// with the Driver's arithmetic. Frame f's steps run from Time_At_Frame(f) = f * time_per_frame to that of f + 1 (frame 1
// starts at one frame's time, as in the Driver). A step's size is the CFL step size of the newest grid clamped to
// [min_step_frame_fraction, 1] frame times; a step that reaches the frame's end is cut there and ends the frame, and one
// that would leave less than a step for the next ends half way to the frame's end (the last two steps of a frame are
// shortened, doc/aero-s1-measurements.md section 3). Each step is written to steps.txt: frame, size, ring size,
// StepInfo's leaf cells, particles and band tiles, CommitInfo's iterations, residual, converged and CFL step size.
static int run_solver() {
    const fs::path dir = kBase / "solver";
    fs::create_directories(dir);
    json j = config(dir);
    const json& d = j.at("driver");
    const int fps = d.at("fps"), last_frame = d.at("last_frame");
    const double min_step_frame_fraction = d.at("min_step_frame_fraction");
    const double time_per_frame = 1.0 / fps;   // DriverMetaData::Init
    const int dump_stride = j.at("scene").at("dump_stride");
    try {
        air::AirSolver solver(j);
        std::ofstream steps(dir / "steps.txt");
        steps << "ring " << solver.ring_size() << "\n";
        solver.dump(dump_path(dir, 0).string());
        double math_dt = solver.initial_dt_cfl();
        for (int frame = 1; frame <= last_frame; ++frame) {
            double t = frame * time_per_frame;                        // Time_At_Frame(current_frame)
            const double next_time = (frame + 1) * time_per_frame;   // Time_At_Frame(next_frame)
            while (true) {
                double dt = std::clamp(math_dt, min_step_frame_fraction * time_per_frame, time_per_frame);
                bool last_iter = false;
                if (t + dt >= next_time) {
                    dt = next_time - t;
                    last_iter = true;
                } else if (t + 2 * dt >= next_time) {
                    dt = .5 * (next_time - t);
                }
                const air::StepInfo s = solver.begin_step(t, dt);
                const air::CommitInfo c = solver.commit();
                math_dt = c.dt_cfl;
                t += dt;
                char line[512];
                std::snprintf(line, sizeof line, "%d %.17g %d %d %lld %d %d %.17g %d %.17g\n", frame, dt, solver.ring_size(),
                              s.n_leaf_cells, s.n_particles, s.n_band_tiles, c.solve.iters, c.solve.residual, c.solve.converged,
                              c.dt_cfl);
                steps << line;
                if (last_iter) break;
            }
            if (frame % dump_stride == 0) solver.dump(dump_path(dir, frame).string());
        }
        steps.close();
        return steps ? 0 : 1;
    } catch (const std::string& msg) {
        std::fprintf(stderr, "solver: %s", msg.c_str());
        return 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "solver: %s\n", e.what());
        return 1;
    }
}

// runs this executable with one argument, its stdout into log; the child's exit code
static int run_child(const char* argv0, const char* mode, fs::path log) {
    std::string cmd = "\"" + fs::absolute(argv0).make_preferred().string() + "\" " + mode + " >\"" + log.make_preferred().string() + "\"";
#ifdef _WIN32
    cmd = "\"" + cmd + "\"";   // cmd.exe /c removes the outer pair of quotes
#endif
    return std::system(cmd.c_str());
}

struct Step {
    int frame = 0;
    double dt = 0;
    int ring = 0, leaf_cells = 0;
    long long particles = 0;
    int band_tiles = 0, iters = 0;
    double residual = 0;
    int converged = 0;
    double dt_cfl = 0;
};

// the Driver's steps: frame and size of each, from the "frame F dt X" lines of its log
static std::vector<Step> driver_steps(const fs::path& log) {
    std::ifstream in(log);
    assert(in);
    std::vector<Step> steps;
    for (std::string line; std::getline(in, line);) {
        Step s;
        if (std::sscanf(line.c_str(), "#     frame %d dt %lf", &s.frame, &s.dt) == 2) steps.push_back(s);
    }
    return steps;
}

// AirSolver's steps from steps.txt (run_solver); ring_at_construction from its first line
static std::vector<Step> solver_steps(const fs::path& file, int& ring_at_construction) {
    std::ifstream in(file);
    assert(in);
    std::string line;
    const bool has_header = bool(std::getline(in, line)) && std::sscanf(line.c_str(), "ring %d", &ring_at_construction) == 1;
    assert(has_header);
    std::vector<Step> steps;
    while (std::getline(in, line)) {
        Step s;
        const int n = std::sscanf(line.c_str(), "%d %lf %d %d %lld %d %d %lf %d %lf", &s.frame, &s.dt, &s.ring, &s.leaf_cells,
                                  &s.particles, &s.band_tiles, &s.iters, &s.residual, &s.converged, &s.dt_cfl);
        assert(n == 10);
        steps.push_back(s);
    }
    return steps;
}

static std::vector<char> read_bytes(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    assert(in);
    return std::vector<char>(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "driver") return run_driver();
    if (argc == 2 && std::string(argv[1]) == "solver") return run_solver();
    assert(argc == 1);
    // S7 P6 (the plan's Task 5): the Driver's "frame F dt X" line, which the comparison below reads, is a debug-level line now
    // (Common.h's Debug, AIR_DEBUG_LOG set in the environment); the children inherit the environment
#ifdef _WIN32
    _putenv_s("AIR_DEBUG_LOG", "1");
#else
    setenv("AIR_DEBUG_LOG", "1", 1);
#endif

    fs::remove_all(kBase);   // no dump of an earlier run may stand in for this one
    fs::create_directories(kBase);
    for (const char* mode : {"driver", "solver"}) {
        const fs::path log = kBase / (std::string(mode) + ".log");
        const int rc = run_child(argv[0], mode, log);
        if (rc != 0) std::fflush(stdout), std::fprintf(stderr, "the %s run failed with exit code %d, its log: %s\n", mode, rc, log.string().c_str());
        assert(rc == 0);
    }

    // (a) the same steps: as many in each frame, of the same sizes up to the noise of the CFL step size
    const std::vector<Step> drv = driver_steps(kBase / "driver.log");
    int ring_at_construction = 0;
    const std::vector<Step> sol = solver_steps(kBase / "solver" / "steps.txt", ring_at_construction);
    double dt_dev = 0;
    for (size_t k = 0; k < std::min(drv.size(), sol.size()); ++k) dt_dev = std::max(dt_dev, std::abs(sol[k].dt - drv[k].dt) / drv[k].dt);
    bool same_frames = drv.size() == sol.size() && !drv.empty();
    for (size_t k = 0; same_frames && k < drv.size(); ++k) same_frames = drv[k].frame == sol[k].frame;
    if (!same_frames || !(dt_dev <= kStepSizeTolerance)) {
        std::fflush(stdout);
        std::fprintf(stderr, "steps: the Driver took %zu, AirSolver %zu; largest relative step size difference %.3e\n", drv.size(), sol.size(), dt_dev);
        for (size_t k = 0; k < std::max(drv.size(), sol.size()); ++k)
            std::fprintf(stderr, "  step %2zu  Driver frame %d dt %.17g   AirSolver frame %d dt %.17g\n", k + 1, k < drv.size() ? drv[k].frame : -1,
                         k < drv.size() ? drv[k].dt : 0.0, k < sol.size() ? sol[k].frame : -1, k < sol.size() ? sol[k].dt : 0.0);
    }
    assert(same_frames);
    assert(dt_dev <= kStepSizeTolerance);

    // (b) the ring, and the counts AirSolver returns
    const int stride = config(kBase).at("scene").at("flowmap_stride");
    assert(ring_at_construction == 1);
    for (size_t k = 0; k < sol.size(); ++k) {
        const Step& s = sol[k];
        const int expected_ring = std::min(int(k) + 2, stride + 2);
        if (s.ring != expected_ring) std::fflush(stdout), std::fprintf(stderr, "ring: %d grids after step %zu, expected %d\n", s.ring, k + 1, expected_ring);
        assert(s.ring == expected_ring);
        assert(s.leaf_cells > 0 && s.leaf_cells % air::kDumpCells == 0 && s.particles > 0 && s.band_tiles == 0);
        assert(s.iters >= 1 && s.converged == 1 && s.residual >= 0 && s.residual <= 1e-6);
        assert(std::isfinite(s.dt_cfl) && s.dt_cfl > 0);
    }
    assert(int(sol.size()) > stride + 1);   // at least one step recycled the oldest grid of a full ring

    // (a) frame 0: byte-identical files (the initial state; no atomics before the first step)
    const auto bytes_d0 = read_bytes(dump_path(kBase / "driver", 0)), bytes_s0 = read_bytes(dump_path(kBase / "solver", 0));
    assert(!bytes_d0.empty() && bytes_d0 == bytes_s0);

    // (a) frame 3: the same leaf tiles, byte-identical cell types, every channel within the noise
    const int last_frame = config(kBase).at("driver").at("last_frame");
    const air::Dump a = air::ReadDump(dump_path(kBase / "driver", last_frame)), b = air::ReadDump(dump_path(kBase / "solver", last_frame));
    assert(a.h0 == b.h0 && a.max_level == b.max_level && !a.tiles.empty());
    using Key = std::tuple<int, int, int, int>;
    std::map<Key, const air::DumpTile*> b_tiles;
    for (const auto& t : b.tiles) b_tiles[Key(t.level, t.coord[0], t.coord[1], t.coord[2])] = &t;
    size_t missing = 0, type_differs = 0, identical = 0;
    double num[air::kDumpChannels] = {}, den[air::kDumpChannels] = {}, max_abs[air::kDumpChannels] = {};
    for (const auto& ta : a.tiles) {
        const auto it = b_tiles.find(Key(ta.level, ta.coord[0], ta.coord[1], ta.coord[2]));
        if (it == b_tiles.end()) { ++missing; continue; }
        const air::DumpTile& tb = *it->second;
        if (std::memcmp(ta.type, tb.type, sizeof ta.type) != 0) { ++type_differs; continue; }
        identical += std::memcmp(ta.data, tb.data, sizeof ta.data) == 0;
        for (int c = 0; c < air::kDumpChannels; ++c)
            for (int i = 0; i < air::kDumpCells; ++i) {
                if (!(ta.type[i] & INTERIOR)) continue;
                const double x = ta.data[c][i], dx = double(tb.data[c][i]) - x;
                num[c] += dx * dx;
                den[c] += x * x;
                max_abs[c] = std::max(max_abs[c], std::abs(dx));
            }
    }
    double rel[air::kDumpChannels];
    bool within = true;
    for (int c = 0; c < air::kDumpChannels; ++c) {
        rel[c] = std::sqrt(num[c] / (den[c] + 1e-30));
        within = within && rel[c] <= kFieldTolerance;
    }
    if (a.tiles.size() != b.tiles.size() || missing || type_differs || !within) {
        std::fflush(stdout);
        std::fprintf(stderr, "frame %d: %zu and %zu leaf tiles, %zu of the Driver's missing in AirSolver's, %zu with other cell types\n", last_frame,
                     a.tiles.size(), b.tiles.size(), missing, type_differs);
        for (int c = 0; c < air::kDumpChannels; ++c) std::fprintf(stderr, "  channel %d: relative L2 %.3e, max |difference| %.3e\n", c, rel[c], max_abs[c]);
    }
    assert(a.tiles.size() == b.tiles.size() && missing == 0 && type_differs == 0);
    assert(within);
    assert(sol.back().leaf_cells == int(b.tiles.size()) * air::kDumpCells);   // StepInfo counts the grid that was dumped

    std::printf("test_air_solver_split: OK (%zu steps, step sizes within %.1e; frame %d: %zu leaf tiles, cell types identical, %zu tiles "
                "bit-identical, relative L2 u %.1e v %.1e w %.1e vor %.1e dye %.1e; ring of %d grids)\n",
                sol.size(), dt_dev, last_frame, a.tiles.size(), identical, rel[0], rel[1], rel[2], rel[3], rel[4], stride + 2);
    return 0;
}
