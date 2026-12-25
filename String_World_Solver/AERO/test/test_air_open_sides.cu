// The open-side rule's acceptance on the S1 divergent configuration (S2 P7, section 4.5; section 7 test 13)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// app/config/air/teaser_box_open_sides.json (app/config/air/teaser_box.json with y-, y+ and z+ open, which diverged in
// S1, doc/aero-s1-measurements.md section 3.5), 5 frames through air_run (Cirrus's Driver). Per frame, the largest speed
// cfl dx / dt over the steps the CFL number set (the Driver shortens the last two steps of a frame; tool/air_stats.py
// takes them the same way) is at most 1.15 x 21.1 m/s, the closed-sided run's frame-1 maximum (M1 section 3.4); and in
// the frame-5 dump no open layer cell has its three faces exactly 0 while the cell one cell inward of it has a face that
// is not.
// The run takes about 7.5 minutes and 21.9 GiB of the GPU (run it with nothing else on the GPU), too much for every ctest
// run, so the test has three behaviours (ctest label heavy):
// (i)   with AERO_RUN_HEAVY=1 in the environment it makes the run itself: AIR_RUN_EXE (the build's air_run, which
//       test/CMakeLists.txt passes in) in a child process on a copy of the scene whose output goes to
//       CS_TEST_OUTPUT_DIR/air_open_sides, its stdout to teaser_box_open_sides.log there, and checks that run;
// (ii)  otherwise, when the kept run exists (output/s2/teaser_box_open_sides.log, air_run's stdout, and
//       output/s2/teaser_box_open_sides/fluid0005.airdump) and both files are newer than AIR_RUN_EXE, it checks the kept
//       run (a run older than the binary was made by other code); a kept run must have been made with AIR_DEBUG_LOG=1 in
//       the environment (S7 P6: the "frame F dt X" lines the check reads are debug-level lines), else it is (iii);
// (iii) otherwise it prints why and the command that makes the kept run, and exits with 77, which ctest reports as
//       skipped (SKIP_RETURN_CODE 77, test/CMakeLists.txt).
#include "air_dump.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <regex>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

constexpr int kSkipped = 77;                                                         // ctest's SKIP_RETURN_CODE
constexpr uint8_t kDirichlet = 0x1, kTypeBits = 0x0F;                                // PoissonTile.h's CellType
constexpr double kH0 = 0.125;                                                        // a level-0 cell (m)
static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_open_sides";
static const fs::path kS2 = fs::path(CS_TEST_OUTPUT_DIR).parent_path().parent_path() / "s2";   // output/test/ -> output/s2
static const fs::path kScene = fs::path(CS_TEST_CONFIG_DIR) / "air" / "teaser_box_open_sides.json";
static const char* const kAirRun = AIR_RUN_EXE;   // "" when the build has no air_run (CS_BUILD_APPS off)

static double CellSize(int level) { return kH0 / double(1 << level); }

// the domain's side of the coarse cell G (coarse cells n per axis): x-, x+, y-, y+, z-, z+ as 0 ... 5, the first one it
// touches (FluidParams::queryBoundaryDirection1's order), -1 inside
static int CoarseSide(const int G[3], const int n[3]) {
    for (int a = 0; a < 3; ++a) {
        if (G[a] == 0) return 2 * a;
        if (G[a] == n[a] - 1) return 2 * a + 1;
    }
    return -1;
}

// the step sizes of a run's stdout ("frame F dt X" of FluidEuler::AdvanceBegin), per frame in order
static std::map<int, std::vector<double>> StepSizes(const fs::path& log) {
    std::ifstream in(log);
    std::map<int, std::vector<double>> steps;
    if (!in) return steps;
    const std::regex ansi("\x1b\\[[0-9;]*m"), step("frame (\\d+) dt ([-+0-9.eE]+)");
    for (std::string line; std::getline(in, line);) {
        const std::string text = std::regex_replace(line, ansi, "");
        std::smatch m;
        if (std::regex_search(text, m, step)) steps[std::stoi(m[1])].push_back(std::stod(m[2]));
    }
    return steps;
}

// the dump's leaf containing p: (tile, cell offset), tile -1 outside every leaf
struct DumpIndex {
    const air::Dump& dump;
    std::map<std::tuple<int, int, int, int>, int> at;
    explicit DumpIndex(const air::Dump& d) : dump(d) {
        for (int t = 0; t < int(d.tiles.size()); ++t) at[std::make_tuple(d.tiles[t].level, d.tiles[t].coord[0], d.tiles[t].coord[1], d.tiles[t].coord[2])] = t;
    }
    std::pair<int, int> find(const double p[3]) const {
        for (int level = dump.max_level; level >= 0; --level) {
            const double h = CellSize(level);
            int g[3], tc[3];
            for (int a = 0; a < 3; ++a) g[a] = int(std::floor(p[a] / h)), tc[a] = g[a] >> 3;
            const auto it = at.find(std::make_tuple(level, tc[0], tc[1], tc[2]));
            if (it == at.end()) continue;
            return {it->second, (g[0] - 8 * tc[0]) * 64 + (g[1] - 8 * tc[1]) * 8 + (g[2] - 8 * tc[2])};
        }
        return {-1, -1};
    }
};

struct Result {
    double vmax[5] = {0, 0, 0, 0, 0};
    int zero_layer_cells = 0, layer_cells = 0, steps = 0;
};

// the acceptance on a run: its stdout `log` and its frame-5 dump
static Result Check(const fs::path& log, const fs::path& dump5) {
    Result r;
    const std::map<int, std::vector<double>> steps = StepSizes(log);
    const double cfl = 0.5, dx = CellSize(6);   // the scene's cfl and fine_level
    for (int frame = 1; frame <= 5; ++frame) {
        const auto it = steps.find(frame);
        if (it == steps.end() || it->second.size() < 3)
            std::fprintf(stderr, "frame %d: %zu \"frame %d dt X\" lines in %s (at least 3 expected: a complete frame's CFL steps and the two shortened "
                                 "ones); a run made without AIR_DEBUG_LOG=1 in the environment prints none (S7 P6)\n",
                         frame, it == steps.end() ? size_t(0) : it->second.size(), frame, log.generic_string().c_str());
        assert(it != steps.end() && it->second.size() >= 3);   // a complete frame: its CFL steps and the two shortened ones
        r.steps += int(it->second.size());
        const double dt = *std::min_element(it->second.begin(), it->second.end() - 2);
        r.vmax[frame - 1] = cfl * dx / dt;
        if (!(r.vmax[frame - 1] <= 1.15 * 21.1)) {
            std::fprintf(stderr, "frame %d: the largest speed %.2f m/s is above 1.15 x 21.1 m/s\n", frame, r.vmax[frame - 1]);
            assert(false);
        }
    }
    // the frame-5 dump: a layer cell whose three faces are 0 while the cell one cell inward has a face that is not
    const air::Dump dump = air::ReadDump(dump5);
    const DumpIndex index(dump);
    const int nc[3] = {64, 32, 32};   // the 4 x 2 x 2 m domain in cells of coarse_level 1
    for (const air::DumpTile& tile : dump.tiles) {
        const double h = CellSize(tile.level);
        const int k = tile.level - 1;
        for (int c = 0; c < air::kDumpCells; ++c) {
            if ((tile.type[c] & kTypeBits) != kDirichlet) continue;
            ++r.layer_cells;
            const int g[3] = {tile.coord[0] * 8 + c / 64, tile.coord[1] * 8 + (c / 8) % 8, tile.coord[2] * 8 + c % 8};
            const int G[3] = {g[0] >> k, g[1] >> k, g[2] >> k};
            const int side = CoarseSide(G, nc);
            assert(side >= 0);
            const int axis = side / 2, off = side % 2 ? 1 : -1;
            if (!(tile.data[0][c] == 0 && tile.data[1][c] == 0 && tile.data[2][c] == 0)) continue;
            ++r.zero_layer_cells;
            double p[3] = {(g[0] + 0.5) * h, (g[1] + 0.5) * h, (g[2] + 0.5) * h};
            p[axis] -= off * h;   // one cell inward
            const std::pair<int, int> in = index.find(p);
            assert(in.first >= 0);
            const air::DumpTile& t = dump.tiles[in.first];
            if (t.data[0][in.second] != 0 || t.data[1][in.second] != 0 || t.data[2][in.second] != 0) {
                std::fprintf(stderr, "the layer cell level %d (%d, %d, %d) has its three faces 0, the cell inward of it does not\n", tile.level, g[0], g[1],
                             g[2]);
                assert(false);
            }
        }
    }
    assert(r.layer_cells > 0);
    return r;
}

// (i): the scene with its output under kOut, through the build's air_run in a child process; returns its exit code
static int RunScene(const fs::path& log, const fs::path& out_dir) {
    std::ifstream in(kScene);
    assert(in);
    nlohmann::json j;
    in >> j;
    fs::remove_all(out_dir);   // no dump of an earlier run may stand in for this one
    fs::create_directories(kOut);
    j["driver"]["output_base_dir"] = out_dir.generic_string();
    const fs::path scene = kOut / "teaser_box_open_sides.json";
    {
        std::ofstream s(scene);
        s << j.dump(4);
        assert(s);
    }
    std::string cmd = "\"" + fs::path(kAirRun).make_preferred().string() + "\" \"" + fs::path(scene).make_preferred().string() + "\" >\"" +
                      fs::path(log).make_preferred().string() + "\" 2>&1";
#ifdef _WIN32
    cmd = "\"" + cmd + "\"";   // cmd.exe /c removes the outer pair of quotes
#endif
    return std::system(cmd.c_str());
}

// seconds from the time of `base` to that of `p`
static long long SecondsAfter(const fs::path& p, const fs::path& base) {
    return std::chrono::duration_cast<std::chrono::seconds>(fs::last_write_time(p) - fs::last_write_time(base)).count();
}

static void PrintResult(const char* mode, const Result& r, const std::string& source) {
    std::printf("test_air_open_sides: OK, mode %s (%s): %d steps, the largest speed per frame %.2f %.2f %.2f %.2f %.2f m/s (at most %.2f), "
                "%d of %d layer cells all 0\n",
                mode, source.c_str(), r.steps, r.vmax[0], r.vmax[1], r.vmax[2], r.vmax[3], r.vmax[4], 1.15 * 21.1, r.zero_layer_cells, r.layer_cells);
}

int main() {
    // S7 P6 (the plan's Task 5): air_run's "frame F dt X" lines, which StepSizes reads from the run's log, are debug-level lines now
    // (Common.h's Debug, AIR_DEBUG_LOG set in the environment); the child inherits the environment
#ifdef _WIN32
    _putenv_s("AIR_DEBUG_LOG", "1");
#else
    setenv("AIR_DEBUG_LOG", "1", 1);
#endif
    const char* heavy = std::getenv("AERO_RUN_HEAVY");
    const bool have_air_run = kAirRun[0] != '\0' && fs::exists(kAirRun);
    if (heavy && std::string(heavy) == "1") {   // (i)
        if (!have_air_run) {
            std::fprintf(stderr, "AERO_RUN_HEAVY=1, but the build's air_run (\"%s\") does not exist: build the target air_run\n", kAirRun);
            return 1;
        }
        const fs::path log = kOut / "teaser_box_open_sides.log", out_dir = kOut / "teaser_box_open_sides";
        const int rc = RunScene(log, out_dir);
        if (rc != 0) std::fprintf(stderr, "air_run failed with exit code %d, its log: %s\n", rc, log.string().c_str());
        assert(rc == 0);
        PrintResult("(i)", Check(log, out_dir / "fluid0005.airdump"), "its own run, " + out_dir.generic_string());
        return 0;
    }
    // (ii), or (iii) when the kept run is missing or older than the binary
    const fs::path log = kS2 / "teaser_box_open_sides.log", dump5 = kS2 / "teaser_box_open_sides" / "fluid0005.airdump";
    std::string why;
    if (!have_air_run) {
        why = std::string("the build's air_run (\"") + kAirRun + "\") does not exist, so the kept run cannot be dated against it";
    } else if (!fs::exists(log) || !fs::exists(dump5)) {
        why = "the kept run " + log.generic_string() + " with " + dump5.generic_string() + " does not exist";
    } else {
        const long long dt_log = SecondsAfter(log, kAirRun), dt_dump = SecondsAfter(dump5, kAirRun);
        if (!(fs::last_write_time(log) > fs::last_write_time(kAirRun) && fs::last_write_time(dump5) > fs::last_write_time(kAirRun)))
            why = "the kept run is older than the build's air_run (its log " + std::to_string(dt_log) + " s and its frame-5 dump " + std::to_string(dt_dump) +
                  " s after " + std::string(kAirRun) + "): it was made by other code";
        else if (StepSizes(log).empty())   // S7 P6: the step lines are debug-level lines; a kept run made without the variable has none
            why = "the kept run's log " + log.generic_string() + " has no \"frame F dt X\" line: it was made without AIR_DEBUG_LOG=1 in the environment "
                  "(S7 P6 moved the Driver's step line to the debug level)";
        else {
            PrintResult("(ii)", Check(log, dump5),
                        "the kept run " + log.generic_string() + ", " + std::to_string(dt_log) + " s, and its frame-5 dump, " + std::to_string(dt_dump) + " s after " +
                            std::string(kAirRun));
            return 0;
        }
    }
    std::printf("test_air_open_sides: SKIPPED, mode (iii): %s.\n"
                "Make the kept run from the repository root, with nothing else on the GPU (about 7.5 minutes, 21.9 GiB), with AIR_DEBUG_LOG=1 in\n"
                "the environment (the step lines the check reads; in cmd.exe: set AIR_DEBUG_LOG=1 first):\n"
                "  AIR_DEBUG_LOG=1 build/win-release-double/Release/air_run.exe app/config/air/teaser_box_open_sides.json > output/s2/teaser_box_open_sides.log\n"
                "or run this test with the environment variable AERO_RUN_HEAVY=1, which makes its own run.\n",
                why.c_str());
    return kSkipped;
}
