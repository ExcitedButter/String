// Scene description parser: every shipped config parses, strictness (unknown keys, missing
// materials, ranges) reports JSON paths, defaults are applied, to_json round-trips, Lamé derivation.
#include "scene/scene_desc.h"

#include <nlohmann/json.hpp>

#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

using json = nlohmann::json;
namespace fs = std::filesystem;

static int g_failures = 0;
#define CHECK(cond)                                                                        \
    do {                                                                                   \
        if (!(cond)) {                                                                     \
            std::fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
            ++g_failures;                                                                  \
        }                                                                                  \
    } while (0)

static bool near(double a, double b, double rel = 1e-12)
{
    return std::fabs(a - b) <= rel * std::max(1.0, std::max(std::fabs(a), std::fabs(b)));
}

static json read_json(const std::string& path)
{
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    return json::parse(in);
}

// Expects parse_scene_desc to throw with a message containing every fragment.
static void expect_error(const json& j, const std::string& base_dir, const std::vector<std::string>& fragments,
                         const char* label)
{
    try {
        cs::parse_scene_desc(j, base_dir);
        std::fprintf(stderr, "expected an error for '%s' but parsing succeeded\n", label);
        ++g_failures;
    } catch (const std::runtime_error& e) {
        const std::string msg = e.what();
        bool ok = true;
        for (const std::string& f : fragments) ok = ok && msg.find(f) != std::string::npos;
        std::printf("  %-28s -> %s\n", label, msg.c_str());
        if (!ok) {
            std::fprintf(stderr, "error message for '%s' lacks the expected fragments\n", label);
            ++g_failures;
        }
    }
}

int main()
{
    const std::string config_dir = CS_TEST_CONFIG_DIR;
    const std::string asset_dir = CS_TEST_ASSET_DIR;

    // 1. Every shipped config parses and its files resolve.
    std::vector<std::string> configs;
    for (const auto& e : fs::directory_iterator(config_dir))
        if (e.path().extension() == ".json") configs.push_back(e.path().string());
    std::sort(configs.begin(), configs.end());
    CHECK(!configs.empty());
    for (const std::string& path : configs) {
        cs::SceneDesc d = cs::load_scene_desc(path);
        int missing = 0;
        for (const cs::BodyDesc& b : d.bodies) missing += !fs::exists(b.file);
        for (const cs::ColliderDesc& c : d.colliders) missing += !fs::exists(c.file);
        std::printf("parsed %s: %zu materials, %zu bodies, %zu colliders, %zu planes%s\n",
                    fs::path(path).filename().c_str(), d.materials.size(), d.bodies.size(), d.colliders.size(),
                    d.planes.size(), missing ? "  (assets not fetched)" : "");
        CHECK(!d.bodies.empty());
        for (const cs::BodyDesc& b : d.bodies) {
            CHECK(fs::path(b.file).is_absolute());
            CHECK(d.materials.count(b.material) == 1);
        }
        for (const cs::ColliderDesc& c : d.colliders) CHECK(fs::path(c.file).is_absolute());
        CHECK(d.base_dir == fs::path(path).parent_path().string());

        // 2. Round trip: parse(to_json(parse(x))) == parse(x), compared through to_json.
        const json j1 = cs::scene_desc_to_json(d);
        const cs::SceneDesc d2 = cs::parse_scene_desc(j1, d.base_dir);
        const json j2 = cs::scene_desc_to_json(d2);
        CHECK(j1 == j2);
        if (j1 != j2) std::fprintf(stderr, "round trip mismatch for %s:\n%s\n---\n%s\n", path.c_str(), j1.dump(2).c_str(), j2.dump(2).c_str());
        CHECK(d2.bodies.size() == d.bodies.size());
        CHECK(d2.contact.K_min == d.contact.K_min);
        CHECK(d2.simulation.dt == d.simulation.dt);
    }

    // 3. Strictness: unknown keys, missing material, bad ranges, bad names — with JSON paths.
    const std::string two_cubes = config_dir + "two_cubes_momentum.json";
    const json base = read_json(two_cubes);
    {
        json j = base;
        j["contact"]["stall"]["foo"] = 1;
        expect_error(j, config_dir, {"contact.stall.foo", "unknown key"}, "nested unknown key");
    }
    {
        json j = base;
        j["bogus"] = true;
        expect_error(j, config_dir, {"bogus", "unknown key"}, "top-level unknown key");
    }
    {
        json j = base;
        j["bodies"][0]["placement"] = json::object();
        expect_error(j, config_dir, {"bodies[0].placement", "unknown key"}, "body unknown key");
    }
    {
        json j = base;
        j["bodies"][1]["material"] = "nope";
        expect_error(j, config_dir, {"bodies[1].material", "nope"}, "missing material");
    }
    {
        json j = base;
        j["simulation"]["dt"] = -1;
        expect_error(j, config_dir, {"simulation.dt"}, "dt range");
    }
    {
        json j = base;
        j["contact"]["mu_mode"] = "banana";
        expect_error(j, config_dir, {"contact.mu_mode", "banana"}, "enum value");
    }
    {
        json j = base;
        j["contact_table"]["friction"][0][1] = "ghost";
        expect_error(j, config_dir, {"contact_table.friction[0][1]", "ghost"}, "contact table name");
    }
    {
        // A file that is nowhere on disk is NOT a parse error (large assets are fetched on
        // demand); it is resolved to an absolute path and reported by the mesh loader later.
        json j = base;
        j["bodies"][1]["file"] = "does_not_exist.bgeo";
        const cs::SceneDesc d = cs::parse_scene_desc(j, config_dir);
        CHECK(fs::path(d.bodies[1].file).is_absolute());
        CHECK(!fs::exists(d.bodies[1].file));
        CHECK(d.bodies[1].file.find("does_not_exist.bgeo") != std::string::npos);
        j["bodies"][1]["file"] = "";
        expect_error(j, config_dir, {"bodies[1].file", "empty"}, "empty file name");
    }
    {
        json j = base;
        j["bodies"][1]["name"] = j["bodies"][0]["name"];
        expect_error(j, config_dir, {"bodies[1].name", "duplicate"}, "duplicate name");
    }
    {
        json j = base;
        j["bodies"][0]["dirichlet"] = json::array({{{"select", "some"}}});
        expect_error(j, config_dir, {"bodies[0].dirichlet[0].select"}, "bad selection");
    }
    {
        json j = base;
        j["bodies"][0]["dirichlet"] = json::array({{{"select", "all"}, {"motion", {{"type", "keyframes"}}}}});
        expect_error(j, config_dir, {"bodies[0].dirichlet[0].motion.file"}, "keyframes without file");
    }
    {
        json j = base;
        j["materials"]["rubber"]["nu"] = 0.5;
        expect_error(j, config_dir, {"materials.rubber.nu"}, "nu range");
    }

    // 3b. Underscore-prefixed keys are comments and ignored at every level; check_interval parses.
    {
        json j = base;
        j["_comment"] = "top level note";
        j["simulation"]["_why"] = "nested note";
        j["contact"]["ccd"]["_note"] = 3;
        j["bodies"][0]["_todo"] = json::array({1, 2});
        j["materials"]["_about"] = "not a material";
        j["linear_solver"]["check_interval"] = 4;
        const cs::SceneDesc d = cs::parse_scene_desc(j, config_dir);
        CHECK(d.materials.size() == 1 && d.materials.count("rubber") == 1);
        CHECK(d.linear_solver.check_interval == 4);
        const json resolved = cs::scene_desc_to_json(d);
        CHECK(resolved.find("_comment") == resolved.end());  // comments are not echoed into resolved_config.json
        json bad = base;
        bad["linear_solver"]["check_interval"] = 0;
        expect_error(bad, config_dir, {"linear_solver.check_interval"}, "check_interval range");
    }

    // 3c. Keys the newer configs rely on: a zero-velocity pinning motion, a slanted plane,
    //     "self_collision": false, and an asset path relative to CS_ASSET_PATH (no "asset/").
    {
        json j;
        j["materials"]["m"] = {{"model", "COR"}, {"E", 1e5}, {"nu", 0.0}};
        json body = {{"name", "bar"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}, {"self_collision", false}};
        body["dirichlet"] = json::array({{{"select", {{"bbox_min", {0.0, 0.0, 0.0}}, {"bbox_max", {0.05, 1.0, 1.0}}}},
                                          {"motion", {{"type", "translation"},
                                                      {"velocity", {0, 0, 0}},
                                                      {"start_frame", 0},
                                                      {"end_frame", -1}}}}});
        j["bodies"] = json::array({body});
        j["planes"] = json::array({{{"point", {0, 0, 0}}, {"normal", {-0.5, 0.8660254037844387, 0}}}});
        const cs::SceneDesc d = cs::parse_scene_desc(j, asset_dir);
        CHECK(d.bodies[0].self_collision.has_value() && *d.bodies[0].self_collision == false);
        CHECK(d.bodies[0].dirichlet.size() == 1);
        CHECK(d.bodies[0].dirichlet[0].motion.type == cs::MotionDesc::Type::Translation);
        CHECK(d.bodies[0].dirichlet[0].motion.velocity == cs::Vec3::Zero());
        CHECK(near(d.planes[0].normal.norm(), 1.0, 1e-9));  // a 30-degree slope normal
        CHECK(d.materials.at("m").model == cs::MaterialModel::COR);
        CHECK(d.materials.at("m").lambda_lame == 0.0 && d.materials.at("m").alpha_hat == 1.0);  // nu = 0
        CHECK(fs::exists(d.bodies[0].file));
        const json r = cs::scene_desc_to_json(d);
        CHECK(cs::scene_desc_to_json(cs::parse_scene_desc(r, asset_dir)) == r);
    }

    // 4. Defaults: an empty document yields the header defaults; a minimal body/material too.
    {
        const cs::SceneDesc d = cs::parse_scene_desc(json::object(), ".");
        CHECK(d.simulation.dt == 0.01);
        CHECK(d.simulation.frames == 100);
        CHECK(d.simulation.gravity == cs::Vec3(0, -9.81, 0));
        CHECK(d.contact.enable);
        CHECK(d.contact.d_hat == 1e-3);
        CHECK(d.contact.K_min == 2);
        CHECK(d.contact.max_outer_iters == 500);
        CHECK(d.contact.decay_factor == 0.9);
        CHECK(d.contact.mu_mode == "diag_max");
        CHECK(!d.contact.mu_fixed.has_value());
        CHECK(d.contact.stall.iters == 50);
        CHECK(d.contact.ccd.s == 0.1);
        CHECK(d.contact.inversion_free == "auto");
        CHECK(d.contact.toi_filter_domain == "paper");
        CHECK(d.contact.friction.normal_force == "paper");
        CHECK(d.newton.inner_max_iters == 8);
        CHECK(d.newton.line_search.max_halvings == 30);
        CHECK(d.linear_solver.preconditioner == "block_jacobi");
        CHECK(d.linear_solver.check_interval == 8);
        CHECK(d.materials.empty() && d.bodies.empty() && d.colliders.empty() && d.planes.empty());
        CHECK(d.logging.level == "info");
        CHECK(d.logging.stats_csv == "stats.csv");
    }
    {
        json j;
        j["materials"]["m"] = json::object();
        j["bodies"] = json::array({{{"name", "a"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}}});
        j["colliders"] = json::array({{{"name", "c"}, {"file", "basic/cube.bgeo"}}});
        j["planes"] = json::array({json::object()});
        j["contact"]["inversion_free"] = true;  // boolean form
        const cs::SceneDesc d = cs::parse_scene_desc(j, asset_dir);
        const cs::MaterialDesc& m = d.materials.at("m");
        CHECK(m.name == "m");
        CHECK(m.model == cs::MaterialModel::SNH);
        CHECK(m.E == 1e6 && m.nu == 0.3 && m.density == 1000.0 && m.snh_lambda_reparam);
        const cs::BodyDesc& b = d.bodies.at(0);
        CHECK(b.type == "tet");
        CHECK(fs::exists(b.file));
        CHECK(!b.placement.move_to_origin && b.placement.scale == cs::Vec3::Ones() &&
              b.placement.rotation_deg == cs::Vec3::Zero() && b.placement.translation == cs::Vec3::Zero());
        CHECK(b.initial_velocity == cs::Vec3::Zero());
        CHECK(b.thickness == 0.0 && b.friction == 0.0);
        CHECK(!b.self_collision.has_value());
        CHECK(b.dirichlet.empty());
        CHECK(b.collision_group == -1);
        const cs::ColliderDesc& c = d.colliders.at(0);
        CHECK(c.type == "tri" && fs::exists(c.file));
        CHECK(c.motion.type == cs::MotionDesc::Type::None);
        CHECK(d.planes.at(0).normal == cs::Vec3(0, 1, 0) && d.planes.at(0).friction == 0.0);
        CHECK(d.contact.inversion_free == "on");
        const json r = cs::scene_desc_to_json(d);
        CHECK(cs::scene_desc_to_json(cs::parse_scene_desc(r, asset_dir)) == r);
    }

    // 5. Dirichlet selections and motions.
    {
        json j;
        j["simulation"]["dt"] = 0.02;
        j["materials"]["m"] = {{"model", "NH"}, {"E", 2e6}};
        json body = {{"name", "a"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}};
        body["dirichlet"] = json::array(
            {{{"select", {{"bbox_min", {0, 0.9, 0}}, {"bbox_max", {1, 1, 1}}}},
              {"motion", {{"type", "rotation"}, {"axis", {0, 1, 0}}, {"center", nullptr}, {"deg_per_second", 90}}}},
             {{"select", {0, 1, 2, 2}}, {"motion", {{"type", "translation"}, {"velocity", {1, 0, 0}}, {"end_frame", 5}}}},
             {{"select", "all"}, {"motion", nullptr}},
             {{"select", {3}}, {"motion", {{"type", "scale"}, {"rate", -0.5}, {"center", {1, 2, 3}}}}}});
        j["bodies"] = json::array({body});
        j["colliders"] = json::array({{{"name", "c"},
                                       {"file", "basic/cube.bgeo"},
                                       {"motion", {{"type", "translation"}, {"velocity", {0, 0, -1}}, {"start_frame", 3}}}}});
        const cs::SceneDesc d = cs::parse_scene_desc(j, asset_dir);
        const auto& dir = d.bodies[0].dirichlet;
        CHECK(dir.size() == 4);
        CHECK(dir[0].select.mode == cs::SelectionDesc::Mode::Bbox);
        CHECK(dir[0].select.bbox_min == cs::Vec3(0, 0.9, 0) && dir[0].select.bbox_max == cs::Vec3::Ones());
        CHECK(dir[0].motion.type == cs::MotionDesc::Type::Rotation);
        CHECK(!dir[0].motion.center.has_value());
        CHECK(dir[0].motion.deg_per_second == 90.0 && dir[0].motion.end_frame == -1);
        CHECK(dir[1].select.mode == cs::SelectionDesc::Mode::Indices && dir[1].select.indices.size() == 4);
        CHECK(dir[1].motion.type == cs::MotionDesc::Type::Translation && dir[1].motion.end_frame == 5);
        CHECK(dir[2].select.mode == cs::SelectionDesc::Mode::All && dir[2].motion.type == cs::MotionDesc::Type::None);
        CHECK(dir[3].motion.type == cs::MotionDesc::Type::Scale && dir[3].motion.rate == -0.5);
        CHECK(dir[3].motion.center.has_value() && *dir[3].motion.center == cs::Vec3(1, 2, 3));
        CHECK(d.colliders[0].motion.type == cs::MotionDesc::Type::Translation && d.colliders[0].motion.start_frame == 3);
        CHECK(d.materials.at("m").model == cs::MaterialModel::NH);
        const json r = cs::scene_desc_to_json(d);
        CHECK(cs::scene_desc_to_json(cs::parse_scene_desc(r, asset_dir)) == r);
        CHECK(r["bodies"][0]["dirichlet"][2]["motion"].is_null());
        CHECK(r["bodies"][0]["dirichlet"][0]["motion"]["center"].is_null());
    }

    // 6. Lamé derivation (MS §3.2) for E = 1e6, nu = 0.3.
    {
        json j;
        j["materials"]["snh"] = {{"model", "SNH"}, {"E", 1e6}, {"nu", 0.3}};
        j["materials"]["snh_raw"] = {{"model", "SNH"}, {"E", 1e6}, {"nu", 0.3}, {"snh_lambda_reparam", false}};
        j["materials"]["nh"] = {{"model", "NH"}, {"E", 1e6}, {"nu", 0.3}};
        j["materials"]["cor"] = {{"model", "COR"}, {"E", 1e6}, {"nu", 0.3}};
        const cs::SceneDesc d = cs::parse_scene_desc(j, ".");
        const double mu = 1e6 / (2.0 * 1.3);                 // 384615.384615...
        const double lambda = 1e6 * 0.3 / (1.3 * 0.4);       // 576923.076923...
        const cs::MaterialDesc& snh = d.materials.at("snh");
        CHECK(near(snh.mu_lame, mu));
        CHECK(near(snh.mu_lame, 384615.38461538462));
        CHECK(near(snh.lambda_lame, lambda));
        CHECK(near(snh.lambda_lame, 576923.07692307700));
        CHECK(near(snh.lambda_hat, lambda + mu));
        CHECK(near(snh.lambda_hat, 961538.46153846162));
        CHECK(near(snh.alpha_hat, 1.4));
        const cs::MaterialDesc& raw = d.materials.at("snh_raw");
        CHECK(near(raw.lambda_hat, lambda));
        CHECK(near(raw.alpha_hat, 1.0 + mu / lambda));
        const cs::MaterialDesc& nh = d.materials.at("nh");
        CHECK(near(nh.mu_lame, mu) && near(nh.lambda_lame, lambda) && near(nh.lambda_hat, lambda));
        CHECK(near(d.materials.at("cor").lambda_hat, lambda));
        std::printf("Lame E=1e6 nu=0.3: mu=%.6f lambda=%.6f lambda_hat=%.6f alpha_hat=%.6f\n", snh.mu_lame,
                    snh.lambda_lame, snh.lambda_hat, snh.alpha_hat);
    }

    // 7. A cloth body's air_triangles (S4 Task 7; S3 §5): [first, count] ranges of the body's own faces, the triangles the air
    //    couples to. Two ranges parse in the order given and round-trip equal; a body without the key writes none. Refused with
    //    the JSON path: the key on a body that is not a cloth, a pair that is not two integers, first < 0, count <= 0, ranges
    //    that overlap (in whatever order they are given), and an empty list (which would read as every triangle). The ranges'
    //    upper end is build_scene's, which knows the mesh (test_scene_build).
    {
        // [[a, b], ...] built explicitly (a one-element braced list is ambiguous in nlohmann::json)
        const auto ranges = [](std::initializer_list<json> pairs) {
            json a = json::array();
            for (const json& p : pairs) a.push_back(p);
            return a;
        };
        json j;
        j["materials"]["paper"] = {{"model", "cloth_stvk"}};
        json body = {{"name", "sheet"}, {"type", "cloth"}, {"file", "air/plate_10x10.obj"}, {"material", "paper"}};
        body["air_triangles"] = ranges({json::array({40, 8}), json::array({0, 20})});
        j["bodies"] = json::array({body});
        const cs::SceneDesc d = cs::parse_scene_desc(j, asset_dir);
        const std::vector<std::array<int, 2>> expect = {{40, 8}, {0, 20}};
        CHECK(d.bodies[0].air_triangles == expect);
        const json r = cs::scene_desc_to_json(d);
        CHECK(r["bodies"][0]["air_triangles"] == body["air_triangles"]);
        const cs::SceneDesc d2 = cs::parse_scene_desc(r, asset_dir);
        CHECK(d2.bodies[0].air_triangles == expect);
        CHECK(cs::scene_desc_to_json(d2) == r);
        json plain = j;
        plain["bodies"][0].erase("air_triangles");
        const cs::SceneDesc p = cs::parse_scene_desc(plain, asset_dir);
        const json pr = cs::scene_desc_to_json(p);
        CHECK(p.bodies[0].air_triangles.empty());
        CHECK(pr["bodies"][0].find("air_triangles") == pr["bodies"][0].end());
        std::printf("air_triangles [[40, 8], [0, 20]] parsed and written back as given; none written without the key\n");

        json tet = base;   // bodies[0] of two_cubes_momentum is a tet body
        tet["bodies"][0]["air_triangles"] = ranges({json::array({0, 4})});
        expect_error(tet, config_dir, {"bodies[0].air_triangles", "cloth"}, "air_triangles on a tet body");
        const auto refused = [&](const json& value, const std::vector<std::string>& fragments, const char* label) {
            json bad = j;
            bad["bodies"][0]["air_triangles"] = value;
            expect_error(bad, asset_dir, fragments, label);
        };
        refused(ranges({json::array({0, 4}), json::array({5})}), {"bodies[0].air_triangles[1]", "[first, count]"},
                "air_triangles not a pair");
        refused(ranges({json::array({0, 1.5})}), {"bodies[0].air_triangles[0][1]", "integer"}, "air_triangles not integers");
        refused(ranges({json::array({-1, 4})}), {"bodies[0].air_triangles[0][0]", ">= 0"}, "air_triangles first < 0");
        refused(ranges({json::array({3, 0})}), {"bodies[0].air_triangles[0][1]", "> 0"}, "air_triangles count <= 0");
        refused(ranges({json::array({10, 5}), json::array({0, 11})}),
                {"bodies[0].air_triangles[0]", "bodies[0].air_triangles[1]", "overlap"}, "air_triangles overlapping");
        refused(json::array(), {"bodies[0].air_triangles", "empty"}, "air_triangles empty");
        refused(json(3), {"bodies[0].air_triangles", "array"}, "air_triangles not an array");
        // ranges that touch do not overlap
        json adjacent = j;
        adjacent["bodies"][0]["air_triangles"] = ranges({json::array({10, 5}), json::array({0, 10})});
        CHECK(cs::parse_scene_desc(adjacent, asset_dir).bodies[0].air_triangles.size() == 2);
    }

    // 8. A cloth body's mass_scale (S5 Task 2, the paper clip): [first, count, factor] ranges of the body's own faces, their mass times
    //    the factor. Two ranges parse in the order given (one with an integer factor in the file) and round-trip equal; a body
    //    without the key writes none. Refused with the JSON path: the key on a body that is not a cloth, a triple that is not two
    //    integers and a number, first < 0, count <= 0, factor <= 0 (zero and negative), ranges that overlap (in whatever order they are
    //    given), and an empty list (which would read as no scaling). The ranges' upper end is build_scene's, which knows the mesh
    //    (test_scene_build).
    {
        const auto triples = [](std::initializer_list<json> items) {
            json a = json::array();
            for (const json& p : items) a.push_back(p);
            return a;
        };
        json j;
        j["materials"]["paper"] = {{"model", "cloth_stvk"}};
        json body = {{"name", "sheet"}, {"type", "cloth"}, {"file", "air/plate_10x10.obj"}, {"material", "paper"}};
        body["mass_scale"] = triples({json::array({40, 8, 2.5}), json::array({0, 20, 3})});
        j["bodies"] = json::array({body});
        const cs::SceneDesc d = cs::parse_scene_desc(j, asset_dir);
        const std::vector<cs::MassScaleRange> expect = {{40, 8, 2.5}, {0, 20, 3.0}};
        CHECK(d.bodies[0].mass_scale == expect);
        CHECK(d.bodies[0].air_triangles.empty());
        const json r = cs::scene_desc_to_json(d);
        CHECK(r["bodies"][0]["mass_scale"] == body["mass_scale"]);
        const cs::SceneDesc d2 = cs::parse_scene_desc(r, asset_dir);
        CHECK(d2.bodies[0].mass_scale == expect);
        CHECK(cs::scene_desc_to_json(d2) == r);
        json plain = j;
        plain["bodies"][0].erase("mass_scale");
        const cs::SceneDesc p = cs::parse_scene_desc(plain, asset_dir);
        const json pr = cs::scene_desc_to_json(p);
        CHECK(p.bodies[0].mass_scale.empty());
        CHECK(pr["bodies"][0].find("mass_scale") == pr["bodies"][0].end());
        // both keys on one body are independent
        json both = j;
        both["bodies"][0]["air_triangles"] = json::array({json::array({0, 10})});
        const cs::SceneDesc bd2 = cs::parse_scene_desc(both, asset_dir);
        CHECK(bd2.bodies[0].mass_scale == expect && bd2.bodies[0].air_triangles.size() == 1);
        std::printf("mass_scale [[40, 8, 2.5], [0, 20, 3]] parsed and written back as given; none written without the key\n");

        json tet = base;   // bodies[0] of two_cubes_momentum is a tet body
        tet["bodies"][0]["mass_scale"] = triples({json::array({0, 4, 2.0})});
        expect_error(tet, config_dir, {"bodies[0].mass_scale", "cloth"}, "mass_scale on a tet body");
        const auto refused = [&](const json& value, const std::vector<std::string>& fragments, const char* label) {
            json bad = j;
            bad["bodies"][0]["mass_scale"] = value;
            expect_error(bad, asset_dir, fragments, label);
        };
        refused(triples({json::array({0, 4, 2.0}), json::array({5, 2})}), {"bodies[0].mass_scale[1]", "[first, count, factor]"},
                "mass_scale not a triple");
        refused(triples({json::array({0, 4})}), {"bodies[0].mass_scale[0]", "[first, count, factor]"}, "mass_scale a pair");
        refused(triples({json::array({0, 1.5, 2.0})}), {"bodies[0].mass_scale[0][1]", "integer"}, "mass_scale count not an integer");
        refused(triples({json::array({0, 4, "heavy"})}), {"bodies[0].mass_scale[0][2]", "number"}, "mass_scale factor not a number");
        refused(triples({json::array({-1, 4, 2.0})}), {"bodies[0].mass_scale[0][0]", ">= 0"}, "mass_scale first < 0");
        refused(triples({json::array({3, 0, 2.0})}), {"bodies[0].mass_scale[0][1]", "> 0"}, "mass_scale count <= 0");
        refused(triples({json::array({0, 4, 0.0})}), {"bodies[0].mass_scale[0][2]", "> 0"}, "mass_scale factor 0");
        refused(triples({json::array({0, 4, -2.0})}), {"bodies[0].mass_scale[0][2]", "> 0"}, "mass_scale factor < 0");
        refused(triples({json::array({10, 5, 2.0}), json::array({0, 11, 3.0})}),
                {"bodies[0].mass_scale[0]", "bodies[0].mass_scale[1]", "overlap"}, "mass_scale overlapping");
        refused(json::array(), {"bodies[0].mass_scale", "empty"}, "mass_scale empty");
        refused(json(3), {"bodies[0].mass_scale", "array"}, "mass_scale not an array");
        // ranges that touch do not overlap
        json adjacent = j;
        adjacent["bodies"][0]["mass_scale"] = triples({json::array({10, 5, 2.0}), json::array({0, 10, 0.5})});
        CHECK(cs::parse_scene_desc(adjacent, asset_dir).bodies[0].mass_scale.size() == 2);
    }

    // S7 section 9.3: the acceleration section, its refusals, its round trip; absent, nothing is written (an uncoupled scene's
    // resolved_config.json is unchanged)
    {
        json j = read_json(two_cubes);
        CHECK(!cs::scene_desc_to_json(cs::parse_scene_desc(j, config_dir)).contains("acceleration"));
        j["acceleration"] = {{"profile", "s7"}, {"step_policy", "cfl"}, {"cfl", 0.75}, {"overshoot", 1.25}, {"substeps", 1}, {"air_cg_graph", false},
                             {"newton_on_device", false}, {"cg", "classic"}, {"sweep_start", "iterate"}, {"relax", 1.3}, {"anderson", 3}};
        const cs::SceneDesc d = cs::parse_scene_desc(j, config_dir);
        CHECK(d.acceleration && *d.acceleration->cfl == 0.75 && *d.acceleration->profile == "s7");
        CHECK(d.acceleration->air_cg_graph && *d.acceleration->air_cg_graph == false);   // S7 A4 (Task 7)
        CHECK(d.acceleration->newton_on_device && *d.acceleration->newton_on_device == false);   // S7 S2 (Task 14)
        CHECK(d.acceleration->cg && *d.acceleration->cg == "classic");                           // S7 S3 (Task 15)
        CHECK(d.acceleration->sweep_start && *d.acceleration->sweep_start == "iterate");         // section 7.1 (phase 2 Task 1)
        // section 7.4 (phase 2 Task 2): the over-relaxation alpha and Anderson's memory m
        CHECK(d.acceleration->relax && *d.acceleration->relax == 1.3 && d.acceleration->anderson && *d.acceleration->anderson == 3);
        CHECK(cs::scene_desc_to_json(d)["acceleration"] == j["acceleration"]);
        auto refused = [&](const char* key, const json& value, std::vector<std::string> fragments, const char* label) {
            json bad = read_json(two_cubes);
            bad["acceleration"] = {{key, value}};
            expect_error(bad, config_dir, fragments, label);
        };
        refused("profile", "fast", {"acceleration.profile", "fast"}, "acceleration profile");
        refused("step_policy", "adaptive", {"acceleration.step_policy", "adaptive"}, "acceleration step_policy");
        refused("cfl", 0.0, {"acceleration.cfl", "(0, 1]"}, "acceleration cfl 0");
        refused("cfl", 1.25, {"acceleration.cfl", "(0, 1]"}, "acceleration cfl > 1");
        refused("overshoot", -1.0, {"acceleration.overshoot", "> 0"}, "acceleration overshoot");
        refused("substeps", 2, {"acceleration.substeps", "1"}, "acceleration substeps");
        refused("air_cg_graph", 1, {"acceleration.air_cg_graph", "boolean"}, "acceleration air_cg_graph not a boolean");
        refused("air_cg_graph", "true", {"acceleration.air_cg_graph", "boolean"}, "acceleration air_cg_graph a string");
        refused("newton_on_device", 1, {"acceleration.newton_on_device", "boolean"}, "acceleration newton_on_device not a boolean");
        refused("newton_on_device", "true", {"acceleration.newton_on_device", "boolean"}, "acceleration newton_on_device a string");
        refused("cg", "fast", {"acceleration.cg", "fast", "expected \"pipelined\" or \"classic\""}, "acceleration cg unknown");
        refused("cg", "Pipelined", {"acceleration.cg", "expected \"pipelined\" or \"classic\""}, "acceleration cg case");
        refused("cg", true, {"acceleration.cg", "string"}, "acceleration cg not a string");
        {   // the other value round trips too
            json jp = read_json(two_cubes);
            jp["acceleration"] = {{"cg", "pipelined"}};
            const cs::SceneDesc dp = cs::parse_scene_desc(jp, config_dir);
            CHECK(dp.acceleration && dp.acceleration->cg && *dp.acceleration->cg == "pipelined");
            CHECK(cs::scene_desc_to_json(dp)["acceleration"] == jp["acceleration"]);
        }
        // section 7.5 (S7 phase 2 Task 5): probe_tol in (0, 1e-2], round trip and refusals
        {
            json jt = read_json(two_cubes);
            jt["acceleration"] = {{"probe_tol", 1e-4}};
            const cs::SceneDesc dt = cs::parse_scene_desc(jt, config_dir);
            CHECK(dt.acceleration && dt.acceleration->probe_tol && *dt.acceleration->probe_tol == 1e-4);
            CHECK(cs::scene_desc_to_json(dt)["acceleration"] == jt["acceleration"]);
        }
        refused("probe_tol", "x", {"acceleration.probe_tol", "number"}, "acceleration probe_tol not a number");
        refused("probe_tol", 0, {"acceleration.probe_tol", "(0, 1e-2]"}, "acceleration probe_tol 0");
        refused("probe_tol", 0.5, {"acceleration.probe_tol", "(0, 1e-2]"}, "acceleration probe_tol 0.5");
        // section 7.5's measured option (S7 phase 2 Task 5b, P-RB13): probe_stream a boolean, both values round trip, refusals
        for (const bool on : {true, false}) {
            json js = read_json(two_cubes);
            js["acceleration"] = {{"probe_stream", on}};
            const cs::SceneDesc ds = cs::parse_scene_desc(js, config_dir);
            CHECK(ds.acceleration && ds.acceleration->probe_stream && *ds.acceleration->probe_stream == on);
            CHECK(cs::scene_desc_to_json(ds)["acceleration"] == js["acceleration"]);
        }
        refused("probe_stream", 1, {"acceleration.probe_stream", "boolean"}, "acceleration probe_stream not a boolean");
        refused("probe_stream", "true", {"acceleration.probe_stream", "boolean"}, "acceleration probe_stream a string");
        // section 7.1 (S7 phase 2 Task 1, P2-RA1): sweep_start "iterate" (above) or "cold"; refused as another word and as a boolean,
        // the message naming the two values
        {
            json jc = read_json(two_cubes);
            jc["acceleration"] = {{"sweep_start", "cold"}};
            const cs::SceneDesc dc = cs::parse_scene_desc(jc, config_dir);
            CHECK(dc.acceleration && dc.acceleration->sweep_start && *dc.acceleration->sweep_start == "cold");
            CHECK(cs::scene_desc_to_json(dc)["acceleration"] == jc["acceleration"]);
        }
        refused("sweep_start", "warm", {"acceleration.sweep_start", "warm", "expected \"iterate\" or \"cold\""}, "acceleration sweep_start unknown");
        refused("sweep_start", true, {"acceleration.sweep_start", "expected \"iterate\" or \"cold\""}, "acceleration sweep_start a boolean");
        // section 7.4 (S7 phase 2 Task 2, P2-RC5): relax a number in (0, 2) exclusive (Eckstein-Bertsekas's range), anderson an
        // integer 0-3
        refused("relax", 0.0, {"acceleration.relax", "(0, 2)"}, "acceleration relax 0");
        refused("relax", 2.0, {"acceleration.relax", "(0, 2)"}, "acceleration relax 2");
        refused("relax", "1.5", {"acceleration.relax", "number"}, "acceleration relax a string");
        refused("anderson", 4, {"acceleration.anderson", "0, 1, 2 or 3"}, "acceleration anderson 4");
        refused("anderson", -1, {"acceleration.anderson", "0, 1, 2 or 3"}, "acceleration anderson -1");
        refused("anderson", 1.5, {"acceleration.anderson", "integer"}, "acceleration anderson not an integer");
        // section 7.3 (S7 phase 2 Task 3, P-RB4): robin_tol "adaptive" or a number in (0, 1e-2], robin_warm a boolean; both round trip as
        // given; another word, 0, 0.1 and a boolean refused, the messages naming the key
        for (const json& v : {json("adaptive"), json(1e-4), json(1e-2)}) {
            json jr = read_json(two_cubes);
            jr["acceleration"] = {{"robin_tol", v}, {"robin_warm", v.is_string()}};
            const cs::SceneDesc dr = cs::parse_scene_desc(jr, config_dir);
            CHECK(dr.acceleration && dr.acceleration->robin_warm && *dr.acceleration->robin_warm == v.is_string());
            if (v.is_string()) CHECK(dr.acceleration->robin_tol_rule && *dr.acceleration->robin_tol_rule == "adaptive" && !dr.acceleration->robin_tol_value);
            else CHECK(dr.acceleration->robin_tol_value && *dr.acceleration->robin_tol_value == v.get<double>() && !dr.acceleration->robin_tol_rule);
            CHECK(cs::scene_desc_to_json(dr)["acceleration"] == jr["acceleration"]);
        }
        refused("robin_tol", "fixed", {"acceleration.robin_tol", "fixed", "\"adaptive\""}, "acceleration robin_tol another word");
        refused("robin_tol", 0.0, {"acceleration.robin_tol", "(0, 1e-2]"}, "acceleration robin_tol 0");
        refused("robin_tol", 0.1, {"acceleration.robin_tol", "(0, 1e-2]"}, "acceleration robin_tol 0.1");
        refused("robin_tol", true, {"acceleration.robin_tol", "\"adaptive\""}, "acceleration robin_tol a boolean");
        refused("robin_warm", 1, {"acceleration.robin_warm", "boolean"}, "acceleration robin_warm not a boolean");
        refused("robin_warm", "true", {"acceleration.robin_warm", "boolean"}, "acceleration robin_warm a string");
        // section 7.3 (iii) (S7 phase 2 Task 4): mg_level_iters an integer >= 1, mg_cycle "V", mg_coarsest_iters an even integer >= 2; they
        // round trip as given; 0, "W" (the controller's ruling on Task 4's hand-back: P-RB11's W-cycle is not symmetric on the composite grid),
        // a cycle of another word or of another type, an odd count and 0 sweeps refused, the messages naming the key
        {
            json jm = read_json(two_cubes);
            jm["acceleration"] = {{"mg_level_iters", 2}, {"mg_cycle", "V"}, {"mg_coarsest_iters", 20}};
            const cs::SceneDesc dm = cs::parse_scene_desc(jm, config_dir);
            CHECK(dm.acceleration && dm.acceleration->mg_level_iters && *dm.acceleration->mg_level_iters == 2);
            CHECK(dm.acceleration->mg_cycle && *dm.acceleration->mg_cycle == "V");
            CHECK(dm.acceleration->mg_coarsest_iters && *dm.acceleration->mg_coarsest_iters == 20);
            CHECK(cs::scene_desc_to_json(dm)["acceleration"] == jm["acceleration"]);
        }
        refused("mg_cycle", "W", {"acceleration.mg_cycle", "W is not accepted", "P-RB11", "not symmetric"}, "acceleration mg_cycle W");
        refused("mg_level_iters", 0, {"acceleration.mg_level_iters", ">= 1"}, "acceleration mg_level_iters 0");
        refused("mg_level_iters", 1.5, {"acceleration.mg_level_iters", "integer"}, "acceleration mg_level_iters not an integer");
        refused("mg_cycle", "F", {"acceleration.mg_cycle", "F", "expected \"V\""}, "acceleration mg_cycle another word");
        refused("mg_cycle", "v", {"acceleration.mg_cycle", "expected \"V\""}, "acceleration mg_cycle lower case");
        refused("mg_cycle", 1, {"acceleration.mg_cycle", "expected \"V\""}, "acceleration mg_cycle a number");
        refused("mg_coarsest_iters", 9, {"acceleration.mg_coarsest_iters", "even", ">= 2"}, "acceleration mg_coarsest_iters odd");
        refused("mg_coarsest_iters", 0, {"acceleration.mg_coarsest_iters", "even", ">= 2"}, "acceleration mg_coarsest_iters 0");
        refused("mg_coarsest_iters", "10", {"acceleration.mg_coarsest_iters", "integer"}, "acceleration mg_coarsest_iters a string");
        refused("nfm_pass", "staged", {"acceleration.nfm_pass", "unknown key"}, "acceleration phase-3a key");
        // section 7.2 (S7 phase 2 Task 7, P2-RA15): shell_preconditioner "auto", "block_jacobi" or "factor"; the three round trip as given;
        // another word ("jacobi") and a boolean refused, the message naming the three
        for (const char* v : {"auto", "block_jacobi", "factor"}) {
            json jp = read_json(two_cubes);
            jp["acceleration"] = {{"shell_preconditioner", v}};
            const cs::SceneDesc dp = cs::parse_scene_desc(jp, config_dir);
            CHECK(dp.acceleration && dp.acceleration->shell_preconditioner && *dp.acceleration->shell_preconditioner == v);
            CHECK(cs::scene_desc_to_json(dp)["acceleration"] == jp["acceleration"]);
        }
        refused("shell_preconditioner", "jacobi",
                {"acceleration.shell_preconditioner", "jacobi", "expected \"auto\", \"block_jacobi\" or \"factor\""},
                "acceleration shell_preconditioner another word");
        refused("shell_preconditioner", true, {"acceleration.shell_preconditioner", "expected \"auto\", \"block_jacobi\" or \"factor\""},
                "acceleration shell_preconditioner a boolean");
    }

    if (g_failures) {
        std::fprintf(stderr, "test_scene_config: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("test_scene_config: OK\n");
    return 0;
}
