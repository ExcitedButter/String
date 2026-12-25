// The air-only tests' scenes (S7 phase 1, the plan's P-R12): v6b_folded_jet.json's air with its folded A4 moving, test_air_robin
// (e)'s closed box with the 90 x 90 cm plate sealing two pockets, and the plate box of the plate's tests with its paths made
// absolute. Header-only, C++17 (the air-only tests of Tasks 7-10 include it; the test glob takes test_*.cu, so it is not a test).
// A box scene reads a sheet's mesh at the path given, relative to the working directory (sheets.cu), and ctest runs in the build
// tree: the scenes write their meshes, moved, under CS_TEST_OUTPUT_DIR and give every path absolute
#pragma once
#include "Common.h"   // json
#include "sheets.h"   // air::ReadObj
#include <cassert>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

namespace air_test {

inline json LoadConfig(const std::string& rel) {
    std::ifstream in(std::string(CS_TEST_CONFIG_DIR) + rel);
    assert(in.good());
    return json::parse(in, nullptr, true, true);
}

inline std::string OutputDir(const std::string& name) {
    const std::filesystem::path dir = std::filesystem::path(CS_TEST_OUTPUT_DIR) / "air_scenes" / name;
    std::filesystem::create_directories(dir);
    return dir.string();
}

// the mesh asset (a path under CS_TEST_ASSET_DIR) moved by t, written as OutputDir("meshes")/name; its absolute path
inline std::string WriteMoved(const std::string& asset, const double t[3], const std::string& name) {
    const air::ObjMesh m = air::ReadObj(std::string(CS_TEST_ASSET_DIR) + asset);
    const std::string path = (std::filesystem::path(OutputDir("meshes")) / name).string();
    std::FILE* f = std::fopen(path.c_str(), "w");
    assert(f != nullptr);
    for (int v = 0; v < m.n_vertices(); ++v)
        std::fprintf(f, "v %.17g %.17g %.17g\n", m.x[3 * v] + t[0], m.x[3 * v + 1] + t[1], m.x[3 * v + 2] + t[2]);
    for (int k = 0; k < m.n_triangles(); ++k) std::fprintf(f, "f %d %d %d\n", m.tris[3 * k] + 1, m.tris[3 * k + 1] + 1, m.tris[3 * k + 2] + 1);
    const int closed = std::fclose(f);
    assert(closed == 0);
    (void)closed;
    return path;
}

// v2_plate_impulsive_l5.json (the 1 m open box, L_b 5, the 10 x 10 cm plate rising at 0.2 m/s) with its mesh and output paths
// absolute (the config's are relative to the repository root, which ctest's working directory is not); no ledger, no dumps
inline json PlateScene() {
    json s = LoadConfig("air/v2_plate_impulsive_l5.json");
    json& sheet = s["scene"]["box"]["sheets"][0];
    sheet["mesh"] = std::string(CS_TEST_ASSET_DIR) + "air/plate_10x10.obj";
    s["scene"]["box"]["ledger"] = false;
    s["scene"]["dump_stride"] = 0;
    s["driver"]["output_base_dir"] = OutputDir("plate");
    return s;
}

// P-R12: v6b's air section (the teaser's 4 x 2 x 2 m box, the floor NEUMANN, the dryer ramping to 12 m/s, L_b 5, flowmap_stride 1)
// with v6b's folded A4 (asset/aero/plane_a4.obj at the body's translation; its rotation is 0) as the box scene's sheet, sigma_s 0.08,
// moving at 0.2 m/s along +z so that the band moves under the jet; no ledger, no dumps
inline json V6bAirMoving() {
    const json cfg = LoadConfig("aero/v6b_folded_jet.json");
    const json& body = cfg.at("bodies").at(0);
    double t[3];
    for (int a = 0; a < 3; ++a) {
        assert(body.at("rotation").at(a).get<double>() == 0.0);
        t[a] = body.at("translation").at(a).get<double>();
    }
    json air = cfg.at("air");
    air["scene"]["box"]["sheets"] = json::array({{{"mesh", WriteMoved("aero/plane_a4.obj", t, "v6b_plane_a4.obj")}, {"sigma_s", 0.08},
                                                  {"motion", {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.2}}}}}});
    air["scene"]["box"]["ledger"] = false;
    air["scene"]["dump_stride"] = 0;
    air["driver"]["output_base_dir"] = OutputDir("v6b_air_moving");
    return air;
}

// test_air_robin (e)'s closed box: pocket_landing.json's 1 m box (every side NEUMANN, L_b 5) with the 90 x 90 cm plate
// (asset/air/plate_90x90.obj, centred at (0.5, 0.5, 0.5), reaching into the NEUMANN layers) moved to z = 0.3 m and rising at
// 0.1 m/s: the air below it and above it two pockets, one sealed group (the plate's Robin walls join them)
inline json PocketScene() {
    json sc = LoadConfig("air/pocket_landing.json");
    const double t[3] = {0.0, 0.0, -0.2};
    sc["scene"]["box"]["sheets"] = json::array({{{"mesh", WriteMoved("air/plate_90x90.obj", t, "pocket_plate_90x90.obj")}, {"sigma_s", 0.08},
                                                 {"motion", {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.1}}}}}});
    sc["scene"]["box"]["ledger"] = false;
    sc["scene"]["dump_stride"] = 0;
    sc["driver"]["output_base_dir"] = OutputDir("pocket");
    return sc;
}

// pocket_landing.json's closed box without its sheet: every side NEUMANN, no components (no sheet labels none), so that the
// projection's solve recentres globally (the pure-Neumann recentring of a grid without components); no ledger, no dumps
inline json ClosedBoxScene() {
    json sc = LoadConfig("air/pocket_landing.json");
    sc["scene"]["box"].erase("sheets");
    sc["scene"]["box"]["ledger"] = false;
    sc["scene"]["dump_stride"] = 0;
    sc["driver"]["output_base_dir"] = OutputDir("closed_box");
    return sc;
}

}  // namespace air_test
