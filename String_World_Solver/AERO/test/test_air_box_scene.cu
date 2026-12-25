// The JSON box scene: runs 2 frames at a small resolution; bad keys and over-large refinements fail loudly.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// 6. (S2 section 4.12, Task 11) particles_per_cell, seed, probe_stride, dump_format and ledger: each bad value refused with a message
//    naming the key; seed together with refine refused; ledger true and dump_format 2 refused for a scene the Driver runs (no
//    sheets, no solids: only air::AirSolver writes them). 7. Through air::AirSolver, in a closed 1 m box at rest at fine_level 3:
//    a seed box [0.25, 0.375]^3 with particles_per_cell 3 starts at fine_level and holds 3 particles in each of its 8^3 cells after
//    one step, all inside it; the seed "band" with particles_per_cell 2 and a static 10 cm plate seeds nothing at the first step
//    (the initial grid has no band) and, at the second, 2 particles in each cell of the first step's band tiles (its locked leaf
//    tiles), all in the band; the defaults (dump_format 1 without sheets or solids, 2 with a sheet; probe_stride 20; ledger off).
// 8. (S2 section 4.12, the final review) the strict top-level keys of a box scene: an unknown key of scene or driver (a misspelled
//    one, and a "_comment", which "box" refuses as well) is refused with std::invalid_argument naming the key and the object's keys,
//    by air::CheckKnownKeys and by air::AirSolver's constructor; a smoke-sphere scene is not checked (read as upstream reads it);
//    every committed scene passes: each app/config/air/*.json, and the air part of each app/config/aero/*.json (its inline "air"
//    section, or the file itself when it is an air scene; an "air": {"scene": path} names one of those files).
#include "Common.h"
#include "FluidEulerInitializer.h"
#include "air_dump.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include <cassert>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static json base_config(const std::string& out_dir) {
    return json{
        {"driver", {{"cfl", 0.5}, {"first_frame", 0}, {"fps", 200}, {"last_frame", 2}, {"min_step_frame_fraction", 0.0},
                    {"output_base_dir", out_dir}, {"queue_size", 2}, {"snapshot_stride", 0}}},
        {"scene", {{"test", "box"}, {"coarse_level", 1}, {"fine_level", 3}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                   {"gravity", 0.0}, {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                   {"box", {{"domain_tiles", {1, 1, 1}},
                            {"boundary", {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "open"}}},
                            {"inflow_velocity", {0.0, 0.0, 0.4}},
                            {"spheres", {{{"center", {0.5, 0.5, 0.3}}, {"radius", 0.05}}}}}}}},
        {"simulator", "euler"}};
}

int main() {
    const std::string out = std::string(CS_TEST_OUTPUT_DIR) + "air_box";
    fs::remove_all(out);   // no dump of an earlier run may stand in for this one

    // 1. runs, and the last frame's dump reaches fine_level
    { json j = base_config(out); Run_FluidEuler(j); }
    { const air::Dump d = air::ReadDump(fs::path(out) / "fluid0002.airdump");
      assert(d.max_level == 3 && !d.tiles.empty()); }

    // 2. a missing required key names itself
    { json j = base_config(out); j["scene"]["box"].erase("domain_tiles");
      bool threw = false;
      try { Run_FluidEuler(j); } catch (std::string& msg) { threw = msg.find("domain_tiles") != std::string::npos; }
      assert(threw); }

    // 3. an unknown key is refused
    { json j = base_config(out); j["scene"]["box"]["domain_tile"] = {1, 1, 1};
      bool threw = false;
      try { Run_FluidEuler(j); } catch (std::string& msg) { threw = msg.find("domain_tile") != std::string::npos; }
      assert(threw); }

    // 4. a refinement beyond the hash capacity is refused before the grid exists, with the level in the message
    { json j = base_config(out); j["scene"]["fine_level"] = 6; j["scene"]["box"]["domain_tiles"] = {4, 4, 4};
      j["scene"]["box"]["refine"] = {{"boxes", {{{"min", {0, 0, 0}}, {"max", {4, 4, 4}}}}}, {"spheres", json::array()}};
      bool threw = false;
      try { Run_FluidEuler(j); } catch (std::string& msg) { threw = msg.find("level 6") != std::string::npos; }
      assert(threw); }

    // 5. the estimate passes (31^3 = 29,791 of the 65,536 level-5 hash entries), but the refined grid holds at least
    //    half of them: tiles that only touch the box are refined too (32^3 = 32,768); refused after the refinement
    { json j = base_config(out); j["scene"]["fine_level"] = 5;
      j["scene"]["box"]["refine"] = {{"boxes", {{{"min", {0, 0, 0}}, {"max", {0.96875, 0.96875, 0.96875}}}}},
                                     {"spheres", json::array()}, {"initial", true}};
      bool threw = false;
      try { Run_FluidEuler(j); } catch (std::string& msg) { threw = msg.find("level 5 holds") != std::string::npos; }
      assert(threw); }

    // 6. the keys of S2 section 4.12 refused by name, before the grid exists
    {
        struct Bad { const char* key; json value; const char* part; };
        const Bad bad[] = {
            {"particles_per_cell", 0, "particles_per_cell must be"}, {"particles_per_cell", 2.5, "particles_per_cell must be"},
            {"probe_stride", -1, "probe_stride must be"}, {"dump_format", 3, "dump_format must be"}, {"ledger", "yes", "ledger must be"},
            {"seed", "band", "seed must be a list"}, {"seed", json::array({"bnd"}), "seed: unknown region"},
            {"seed", json::array({"band", "band"}), "listed twice"}, {"seed", json::array({"nozzle"}), "nozzle needs a dryer"},
            {"seed", json::array({json{{"min", {0, 0, 0}}}}), "misses key max"},
            {"seed", json::array({json{{"min", {0, 0, 0}}, {"max", {1, 1}}}}), "max must be [x, y, z]"},
            {"seed", json::array({json{{"min", {0.5, 0, 0}}, {"max", {0.4, 1, 1}}}}), "must not exceed"},
            {"seed", json::array({json{{"min", {0, 0, 0}}, {"max", {1, 1, 1}}, {"size", 2}}}), "unknown key \"size\" of a box"},
            {"ledger", true, "ledger true needs air::AirSolver"}, {"dump_format", 2, "dump_format 2 needs air::AirSolver"}};
        for (const Bad& b : bad) {
            json j = base_config(out);
            j["scene"]["box"][b.key] = b.value;
            std::string msg;
            try { Run_FluidEuler(j); } catch (std::string& m) { msg = m; }
            if (msg.find(b.part) == std::string::npos) std::fprintf(stderr, "6: %s = %s: expected '%s', got '%s'\n", b.key, b.value.dump().c_str(), b.part, msg.c_str());
            assert(msg.find(b.part) != std::string::npos);
        }
        json j = base_config(out);
        j["scene"]["box"]["seed"] = json::array({"band"});
        j["scene"]["box"]["refine"] = {{"boxes", json::array()}};
        std::string msg;
        try { Run_FluidEuler(j); } catch (std::string& m) { msg = m; }
        assert(msg.find("seed replaces refine") != std::string::npos);
    }

    // 7. seeding through air::AirSolver: a closed 1 m box at rest, fine_level 3 (cells of 1/64 m, tiles of 1/8 m)
    auto closed = [&](const json& extra) {
        json j = base_config(out);
        json& box = j["scene"]["box"];
        box.erase("spheres");
        box["inflow_velocity"] = {0.0, 0.0, 0.0};
        box["boundary"]["z+"] = "neumann";
        for (auto& [k, v] : extra.items()) box[k] = v;
        return j;
    };
    {   // a seed box of 8^3 cells with particles_per_cell 3
        air::AirSolver solver(closed(json{{"seed", json::array({json{{"min", {0.25, 0.25, 0.25}}, {"max", {0.375, 0.375, 0.375}}}})}, {"particles_per_cell", 3}}));
        const air::RunSettings s = solver.run_settings();
        assert(s.dump_format == 1 && s.probe_stride == 20 && !s.ledger && s.dump_stride == 1);
        assert(air::LockedLeafTiles(solver).size() > 3 && air::TileCountsPerLevel(solver)[3] > 0);   // the box's tiles start at fine_level
        solver.begin_step(0, 1.0 / 200);
        solver.commit();
        const std::vector<float> p = air::ParticlePositions(solver);
        assert(p.size() == 3 * 3 * 512);
        for (size_t i = 0; i < p.size(); ++i) assert(p[i] >= 0.25f && p[i] <= 0.375f);
    }
    {   // the band of a static 10 cm plate with particles_per_cell 2
        const json sheet = {{"mesh", std::string(CS_TEST_ASSET_DIR) + "air/plate_10x10.obj"}, {"sigma_s", 0.08}, {"motion", {{"type", "static"}}}};
        air::AirSolver solver(closed(json{{"seed", json::array({"band"})}, {"particles_per_cell", 2}, {"sheets", json::array({sheet})}}));
        assert(solver.run_settings().dump_format == 2);   // a scene with a sheet
        solver.step_prescribed(0, 1.0 / 200);
        assert(air::ParticlePositions(solver).empty());   // the initial grid (the first step's previous grid) has no band
        const int band_tiles = air::LockedLeafTiles(solver)[3];
        assert(band_tiles > 0);
        solver.step_prescribed(1.0 / 200, 1.0 / 200);
        const std::vector<float> p = air::ParticlePositions(solver);
        assert(p.size() == size_t(3 * 2 * 512) * size_t(band_tiles));
        for (size_t i = 0; i < p.size(); ++i) assert(p[i] >= 0.375f && p[i] <= 0.625f);   // the band's tiles around the plate at z = 0.5
    }

    // 8. the strict top-level keys of a box scene
    int committed = 0;
    {
        struct Unknown { const char* object; const char* key; const char* part; const char* listed; };
        const Unknown unknown[] = {{"scene", "fine_levle", "box scene: unknown key scene.fine_levle (the keys of scene: test, ", "reserve_particles_m, box)"},
                                   {"driver", "fsp", "box scene: unknown key driver.fsp (the keys of driver: output_base_dir, ", "snapshot_stride, queue_size)"},
                                   {"scene", "_comment", "box scene: unknown key scene._comment", "reserve_particles_m, box)"}};
        for (const Unknown& u : unknown) {
            json j = base_config(out);
            j[u.object][u.key] = 5;
            std::string checked, built;
            try { air::CheckKnownKeys(j); } catch (const std::invalid_argument& e) { checked = e.what(); }
            try { air::AirSolver solver(j); } catch (const std::invalid_argument& e) { built = e.what(); }
            for (const std::string& msg : {checked, built}) {
                const bool ok = msg.find(u.part) != std::string::npos && msg.find(u.listed) != std::string::npos;
                if (!ok) std::fprintf(stderr, "8: %s.%s: got '%s'\n", u.object, u.key, msg.c_str());
                assert(ok);
            }
        }
        // the smoke sphere: not checked
        std::ifstream in(fs::path(CS_TEST_CONFIG_DIR) / "air" / "smokesphere.json");
        json smoke = json::parse(in);
        assert(smoke.at("scene").at("test") == "smokesphere");
        smoke["scene"]["fine_levle"] = 5;
        smoke["driver"]["fsp"] = 5;
        air::CheckKnownKeys(smoke);
        // every committed scene passes
        for (const char* dir : {"air", "aero"}) {
            const fs::path d = fs::path(CS_TEST_CONFIG_DIR) / dir;
            if (!fs::is_directory(d)) continue;   // app/config/aero/ comes with S3's coupled scenes
            for (const fs::directory_entry& entry : fs::directory_iterator(d)) {
                if (entry.path().extension() != ".json") continue;
                std::ifstream file(entry.path());
                const json f = json::parse(file, nullptr, true, true);   // comments allowed, as in S3's scene files
                const json* scene = nullptr;
                if (f.contains("scene") && f.at("scene").is_object()) scene = &f;   // an air scene
                else if (f.contains("air") && f.at("air").is_object() && f.at("air").contains("scene") && f.at("air").at("scene").is_object())
                    scene = &f.at("air");   // a coupled scene's inline air section
                if (!scene) continue;   // no air part, or "air": {"scene": path}
                try {
                    air::CheckKnownKeys(*scene);
                } catch (const std::exception& e) {
                    std::fprintf(stderr, "8: %s: %s\n", entry.path().string().c_str(), e.what());
                    assert(false);
                }
                ++committed;
            }
        }
        assert(committed >= 20);   // app/config/air/ holds 20
    }

    std::printf("test_air_box_scene: OK (%d committed scenes pass the strict top-level keys)\n", committed);
    return 0;
}
