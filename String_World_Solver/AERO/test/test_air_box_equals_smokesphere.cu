// The box scene with the smoke sphere's parameters reproduces the SMOKESPHERE test case.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// Byte-identical frame 0 (no atomics in the setup) and frame 3 within the float-atomic noise.
// Each scene runs in a child process (this executable, with the test name as its argument).
// Until S2 P12 Cirrus reseeded particles from a process-wide RNG (a static RandomGenerator of
// ReseedParticles, src/cirrus/src/FluidEuler.cu), so a second Run_FluidEuler in one process
// drew other particle positions and differed by ~5e-2 at frame 3 even for the same scene; the
// RNG and the particle counter are FluidEuler members since (src/cirrus/IMPORT.md).
#include "Common.h"
#include "FluidEulerInitializer.h"
#include "air_dump.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;

static std::vector<char> read_bytes(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    assert(in);
    return std::vector<char>(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

static json config(const std::string& test, const std::string& out) {
    json j{{"driver", {{"cfl", 0.5}, {"first_frame", 0}, {"fps", 200}, {"last_frame", 3}, {"min_step_frame_fraction", 0.0},
                       {"output_base_dir", out}, {"queue_size", 2}, {"snapshot_stride", 0}}},
           {"scene", {{"test", test}, {"coarse_level", 1}, {"fine_level", 4}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                      {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 2}, {"dump_stride", 1}}},
           {"simulator", "euler"}};
    if (test == "box")
        j["scene"]["box"] = {{"domain_tiles", {1, 1, 1}},
                             {"boundary", {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}}},
                             {"inflow_velocity", {0.0, 0.0, 0.4}},
                             {"spheres", {{{"center", {0.5, 0.5, 0.3}}, {"radius", 0.05}}}}};
    return j;
}

using Key = std::tuple<int, int, int, int>;
static std::map<Key, const air::DumpTile*> index(const air::Dump& d) {
    std::map<Key, const air::DumpTile*> m;
    for (auto& t : d.tiles) m[Key(t.level, t.coord[0], t.coord[1], t.coord[2])] = &t;
    return m;
}

// relative L2 over common interior cells of channel c; also counts tiles only in one dump
static double rel_l2(const air::Dump& a, const air::Dump& b, int c, int& only_in_one) {
    auto ia = index(a), ib = index(b);
    double num = 0, den = 0; only_in_one = 0;
    for (auto& [k, ta] : ia) {
        auto it = ib.find(k);
        if (it == ib.end()) { ++only_in_one; continue; }
        for (int i = 0; i < air::kDumpCells; ++i) {
            if (!(ta->type[i] & INTERIOR) || !(it->second->type[i] & INTERIOR)) continue;
            double d = double(ta->data[c][i]) - it->second->data[c][i];
            num += d * d; den += double(ta->data[c][i]) * ta->data[c][i];
        }
    }
    for (auto& [k, tb] : ib) if (!ia.count(k)) ++only_in_one;
    return std::sqrt(num / (den + 1e-30));
}

int main(int argc, char** argv) {
    const std::string base = std::string(CS_TEST_OUTPUT_DIR) + "air_equiv/";
    if (argc == 2) {   // child: run one scene
        const std::string test = argv[1];
        json j = config(test, base + (test == "box" ? "box" : "ref")); Run_FluidEuler(j);
        return 0;
    }
    // parent: no dump of an earlier run may stand in for this one
    fs::remove_all(base + "ref");
    fs::remove_all(base + "box");
    for (const char* test : {"smokesphere", "box"}) {
        std::string cmd = "\"" + fs::absolute(argv[0]).make_preferred().string() + "\" " + test;
#ifdef _WIN32
        cmd = "\"" + cmd + "\"";   // cmd.exe /c removes the outer pair of quotes
#endif
        int rc = std::system(cmd.c_str());
        assert(rc == 0);
    }

    // frame 0: the two files are byte-identical, and so is every channel on the common interior cells
    const auto bytes_r0 = read_bytes(base + "ref/fluid0000.airdump"), bytes_b0 = read_bytes(base + "box/fluid0000.airdump");
    assert(!bytes_r0.empty() && bytes_r0 == bytes_b0);
    int only;
    auto r0 = air::ReadDump(base + "ref/fluid0000.airdump"), b0 = air::ReadDump(base + "box/fluid0000.airdump");
    for (int c = 0; c < air::kDumpChannels; ++c) { double e = rel_l2(r0, b0, c, only); assert(e == 0.0 && only == 0); }

    // frame 3: the same tiles, and u, v, w within the float-atomic noise (about 8e-7 measured; two runs of
    // one scene differ by about 3e-6 at frame 10, doc/aero-s1-measurements.md section 2)
    auto r3 = air::ReadDump(base + "ref/fluid0003.airdump"), b3 = air::ReadDump(base + "box/fluid0003.airdump");
    for (int c = 0; c < 3; ++c) {
        double e = rel_l2(r3, b3, c, only);
        std::printf("frame 3 channel %d relL2 %.3e, tiles only in one dump %d\n", c, e, only);
        assert(only == 0);
        assert(e < 1e-4);
    }
    std::puts("test_air_box_equals_smokesphere: OK");
    return 0;
}
