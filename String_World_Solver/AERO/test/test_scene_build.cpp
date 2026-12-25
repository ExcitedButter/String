// Scene builder: numbering invariants on two_cubes_momentum, contact table, Dirichlet regions
// with a rotation script, static colliders, keyframes, a plane-only scene.
#include "scene/scene.h"
#include "scene/scene_desc.h"

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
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

static bool near(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol * std::max(1.0, std::max(std::fabs(a), std::fabs(b)));
}

static double surface_signed_volume(const Eigen::Matrix3Xd& X, const std::vector<std::array<int, 3>>& tris,
                                    const std::vector<int>& tri_body, int body)
{
    double v = 0;
    for (size_t f = 0; f < tris.size(); ++f)
        if (tri_body[f] == body) v += X.col(tris[f][0]).dot(X.col(tris[f][1]).cross(X.col(tris[f][2]))) / 6.0;
    return v;
}

static void check_numbering(const cs::Scene& s)
{
    CHECK(s.n_free >= 0 && s.n_free <= s.n_body_vertices && s.n_body_vertices <= s.n_vertices);
    CHECK(s.x0.cols() == s.n_vertices && s.v0.cols() == s.n_vertices);
    CHECK(int(s.mass.size()) == s.n_vertices && int(s.is_prescribed.size()) == s.n_vertices);
    for (int i = 0; i < s.n_vertices; ++i) {
        CHECK(s.is_prescribed[size_t(i)] == (i >= s.n_free ? 1 : 0));
        if (i >= s.n_free) CHECK(s.mass[size_t(i)] == 0.0);
        else CHECK(s.mass[size_t(i)] > 0.0);
        CHECK(s.body_id[size_t(i)] >= 0 && s.body_id[size_t(i)] < int(s.bodies.size()));
        CHECK(s.contact_id[size_t(i)] == s.bodies[size_t(s.body_id[size_t(i)])].contact_id);
        if (i >= s.n_body_vertices) CHECK(s.bodies[size_t(s.body_id[size_t(i)])].kind == cs::BodyKind::Collider);
        else CHECK(s.bodies[size_t(s.body_id[size_t(i)])].kind == cs::BodyKind::Deformable);
    }
    // local_to_global is a bijection onto [0, n_vertices).
    std::vector<int> hits(size_t(s.n_vertices), 0);
    for (size_t b = 0; b < s.bodies.size(); ++b) {
        const cs::BodyInfo& bi = s.bodies[b];
        for (size_t v = 0; v < bi.local_to_global.size(); ++v) {
            const int g = bi.local_to_global[v];
            CHECK(g >= 0 && g < s.n_vertices);
            CHECK(g >= bi.vertex_begin && g < bi.vertex_end);
            CHECK(s.body_id[size_t(g)] == int(b));
            ++hits[size_t(g)];
        }
    }
    for (int h : hits) CHECK(h == 1);
    // tets: global ids of body vertices, positive volume, DmInv/volume sized.
    CHECK(int(s.tets.size()) == s.n_tets && s.DmInv.size() == size_t(9 * s.n_tets) && s.volume.size() == size_t(s.n_tets));
    CHECK(s.tet_material.size() == size_t(s.n_tets));
    for (size_t t = 0; t < s.tets.size(); ++t) {
        // slot 3 = -1 marks a shell triangle in the tet layout (math spec §3.6)
        const int nv = (s.tets[t][3] == -1) ? 3 : 4;
        for (int k = 0; k < nv; ++k) CHECK(s.tets[t][size_t(k)] >= 0 && s.tets[t][size_t(k)] < s.n_body_vertices);
        CHECK(s.volume[t] > 0);
        CHECK(s.tet_material[t] >= 0 && s.tet_material[t] < int(s.materials.size()));
    }
    for (int v : s.surf_vertices) CHECK(v >= 0 && v < s.n_vertices);
    for (const auto& e : s.surf_edges) CHECK(e[0] < e[1] && e[1] < s.n_vertices);
    for (const auto& f : s.surf_tris) CHECK(f[0] != f[1] && f[1] != f[2] && f[0] != f[2] && f[2] < s.n_vertices);
    CHECK(s.surf_vertex_body.size() == s.surf_vertices.size() && s.surf_edge_body.size() == s.surf_edges.size() &&
          s.surf_tri_body.size() == s.surf_tris.size());
    CHECK(int(s.contact_table.enabled.size()) == s.contact_table.n * s.contact_table.n);
    CHECK(s.body_needs_inversion_guard.size() == s.bodies.size());
}

// Rotation angle (degrees) of `d1` relative to `d0` about `axis`, both taken from the center.
static double angle_about(const cs::Vec3& axis, const cs::Vec3& d0, const cs::Vec3& d1)
{
    const cs::Vec3 p0 = d0 - axis * axis.dot(d0), p1 = d1 - axis * axis.dot(d1);
    return std::atan2(p0.cross(p1).dot(axis), p0.dot(p1)) * 180.0 / 3.14159265358979323846;
}

int main()
{
    const std::string config_dir = CS_TEST_CONFIG_DIR;
    const std::string asset_dir = CS_TEST_ASSET_DIR;
    const std::string out_dir = CS_TEST_OUTPUT_DIR;
    fs::create_directories(out_dir);

    // 1. two_cubes_momentum: numbering invariants, friction table, initial velocity, orientation.
    {
        const cs::SceneDesc desc = cs::load_scene_desc(config_dir + "two_cubes_momentum.json");
        const cs::Scene s = cs::build_scene(desc);
        std::printf("%s", cs::scene_summary(s).c_str());
        check_numbering(s);
        CHECK(s.bodies.size() == 2 && s.materials.size() == 1);
        CHECK(s.n_free == s.n_body_vertices && s.n_body_vertices == s.n_vertices);  // no Dirichlet, no colliders
        CHECK(s.n_vertices > 0 && s.n_tets > 0);
        CHECK(s.prescribed.empty());
        CHECK(s.contact_table.n == 2);
        CHECK(s.contact_table.pair_enabled(0, 1) && s.contact_table.pair_enabled(1, 0));
        CHECK(!s.contact_table.pair_enabled(0, 0) && !s.contact_table.pair_enabled(1, 1));  // self_collision_default false
        CHECK(s.contact_table.pair_friction(0, 1) == 0.1 && s.contact_table.pair_friction(1, 0) == 0.1);
        CHECK(s.bodies[0].contact_id == 0 && s.bodies[1].contact_id == 1);
        CHECK(s.bodies[0].material_id == 0 && s.bodies[1].material_id == 0);
        CHECK(!s.bodies[0].self_collision);
        // initial velocity of the moving cube on all its (free) vertices
        for (int g : s.bodies[0].local_to_global) CHECK((s.v0.col(g) - cs::Vec3(2, 0, 0)).norm() == 0);
        for (int g : s.bodies[1].local_to_global) CHECK(s.v0.col(g).norm() == 0);
        // mass per body = density * volume
        for (int b = 0; b < 2; ++b) {
            double mass = 0, vol = 0;
            for (int g : s.bodies[size_t(b)].local_to_global) mass += s.mass[size_t(g)];
            for (size_t t = 0; t < s.tets.size(); ++t)
                if (s.body_id[size_t(s.tets[t][0])] == b) vol += s.volume[t];
            CHECK(near(mass, 1000.0 * vol));
            CHECK(near(vol, 0.2 * 0.2 * 0.2, 1e-6));  // unit cube scaled by 0.2
            CHECK(near(surface_signed_volume(s.x0, s.surf_tris, s.surf_tri_body, b), vol));
        }
        // placement: body 0 centred at (-0.4, 0.05, 0), body 1 at the origin
        for (int b = 0; b < 2; ++b) {
            cs::Vec3 lo(1e300, 1e300, 1e300), hi(-1e300, -1e300, -1e300);
            for (int g : s.bodies[size_t(b)].local_to_global) {
                lo = lo.cwiseMin(s.x0.col(g));
                hi = hi.cwiseMax(s.x0.col(g));
            }
            CHECK((0.5 * (lo + hi) - desc.bodies[size_t(b)].placement.translation).norm() < 1e-9);
        }
        CHECK(s.body_needs_inversion_guard[0] == 0 && s.body_needs_inversion_guard[1] == 0);  // SNH, auto
        CHECK(s.bbox_diagonal > 0.4);
        Eigen::Matrix3Xd target;
        CHECK(!s.evaluate_targets(0, target));
        CHECK(target.cols() == s.n_vertices);
    }

    // 2. Every other shipped config builds, as long as its assets are on disk (the big ones are
    //    fetched on demand, and the keyframe .npy files of some motions are generated by
    //    tool/gen_*.py, so a config whose mesh or keyframe file is missing is skipped, not failed).
    {
        std::vector<std::string> configs;
        for (const auto& e : fs::directory_iterator(config_dir))
            if (e.path().extension() == ".json" && e.path().filename() != "two_cubes_momentum.json")
                configs.push_back(e.path().string());
        std::sort(configs.begin(), configs.end());
        CHECK(!configs.empty());
        const auto keyframes_on_disk = [](const cs::MotionDesc& m) {
            return m.type != cs::MotionDesc::Type::Keyframes || fs::exists(m.keyframe_file);
        };
        for (const std::string& path : configs) {
            const cs::SceneDesc desc = cs::load_scene_desc(path);
            bool have_assets = true;
            for (const cs::BodyDesc& b : desc.bodies) {
                have_assets = have_assets && fs::exists(b.file);
                for (const cs::DirichletDesc& d : b.dirichlet) have_assets = have_assets && keyframes_on_disk(d.motion);
            }
            for (const cs::ColliderDesc& c : desc.colliders)
                have_assets = have_assets && fs::exists(c.file) && keyframes_on_disk(c.motion);
            if (!have_assets) {
                std::printf("%s: assets or keyframe files not on disk, skipping build_scene\n",
                            fs::path(path).filename().string().c_str());
                continue;
            }
            const cs::Scene s = cs::build_scene(desc);
            std::printf("%s", cs::scene_summary(s).c_str());
            check_numbering(s);
            CHECK(s.contact_table.n == int(s.bodies.size() + s.planes.size() + s.spheres.size()));  // ids: bodies, colliders, planes, spheres
            for (const cs::PlaneDesc& p : s.planes) CHECK(near(p.normal.norm(), 1.0));
            // One prescribed region per Dirichlet entry plus one per collider.
            size_t n_dirichlet = 0;
            for (const cs::BodyDesc& b : desc.bodies) n_dirichlet += b.dirichlet.size();
            CHECK(s.prescribed.size() == n_dirichlet + desc.colliders.size());
        }
    }

    // 3. Hand-made scene: Dirichlet bbox selection with a rotation, a static collider, a plane.
    {
        json j;
        j["simulation"]["dt"] = 0.1;
        j["materials"]["m"] = {{"model", "NH"}};
        j["materials"]["snh"] = json::object();
        json body = {{"name", "cube"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}, {"friction", 0.4}};
        body["dirichlet"] = json::array(
            {{{"select", {{"bbox_min", {0, 1, 0}}, {"bbox_max", {1, 1, 1}}}},
              {"motion", {{"type", "rotation"}, {"axis", {0, 2, 0}}, {"deg_per_second", 90}}}},
             {{"select", {{"bbox_min", {0, 0, 0}}, {"bbox_max", {1, 0, 1}}}},
              {"motion", {{"type", "translation"}, {"velocity", {1, 0, 0}}, {"start_frame", 2}, {"end_frame", 5}}}}});
        j["bodies"] = json::array({body});
        j["colliders"] = json::array({{{"name", "floor"}, {"file", "basic/cube.bgeo"}, {"translation", {0, -3, 0}}, {"friction", 0.9}}});
        j["planes"] = json::array({{{"point", {0, -5, 0}}, {"normal", {0, 2, 0}}, {"friction", 0.25}}});
        j["contact_table"]["exclude"] = json::array({{"cube", "floor"}});
        const cs::SceneDesc desc = cs::parse_scene_desc(j, asset_dir);
        const cs::Scene s = cs::build_scene(desc);
        std::printf("%s", cs::scene_summary(s).c_str());
        check_numbering(s);
        CHECK(s.bodies.size() == 2 && s.prescribed.size() == 3);
        CHECK(s.n_free < s.n_body_vertices && s.n_body_vertices < s.n_vertices);
        CHECK(s.n_vertices - s.n_body_vertices == int(s.bodies[1].local_to_global.size()));
        CHECK(s.bodies[1].vertex_begin == s.n_body_vertices && s.bodies[1].vertex_end == s.n_vertices);
        CHECK(s.body_needs_inversion_guard[0] == 1 && s.body_needs_inversion_guard[1] == 0);  // NH under auto

        // contact table: body 0, collider 1, plane 2; exclusion; geometric-mean friction with the plane
        CHECK(s.contact_table.n == 3 && s.plane_contact_id[0] == 2);
        CHECK(!s.contact_table.pair_enabled(0, 1) && !s.contact_table.pair_enabled(1, 0));
        CHECK(s.contact_table.pair_enabled(0, 2) && s.contact_table.pair_enabled(2, 0));
        CHECK(!s.contact_table.pair_enabled(1, 2) && !s.contact_table.pair_enabled(1, 1) && !s.contact_table.pair_enabled(2, 2));
        CHECK(s.contact_table.pair_enabled(0, 0));  // self_collision_default true
        CHECK(near(s.contact_table.pair_friction(0, 1), std::sqrt(0.4 * 0.9)));
        CHECK(near(s.contact_table.pair_friction(0, 2), std::sqrt(0.4 * 0.25)));
        CHECK(near(s.planes[0].normal.norm(), 1.0));

        // Dirichlet region 0: top slab, rotation about y through the slab centroid.
        const cs::PrescribedRegion& top = s.prescribed[0];
        CHECK(top.body == 0 && top.motion.type == cs::MotionDesc::Type::Rotation);
        CHECK(!top.global_vertices.empty());
        CHECK(near(top.motion.axis.norm(), 1.0));
        for (int g : top.global_vertices) CHECK(g >= s.n_free && g < s.n_body_vertices && s.is_prescribed[size_t(g)]);
        const double ymax = s.x0.row(1).maxCoeff();
        for (int g : top.global_vertices) CHECK(near(s.x0(1, g), ymax));
        CHECK(near(top.center.y(), ymax));
        for (int frame : {0, 10}) {
            Eigen::Matrix3Xd target;
            CHECK(top.evaluate(frame, desc.simulation.dt, target));
            CHECK(target.cols() == Eigen::Index(top.global_vertices.size()));
            const double expected = 90.0 * (frame + 1) * 0.1;
            int checked = 0;
            for (Eigen::Index i = 0; i < target.cols(); ++i) {
                const cs::Vec3 d0 = top.captured.col(i) - top.center, d1 = target.col(i) - top.center;
                CHECK(near(d0.norm(), d1.norm()));
                CHECK(near(target(1, i), top.captured(1, i)));
                if (d0.norm() > 1e-6) {
                    double a = angle_about(cs::Vec3(0, 1, 0), d0, d1);
                    if (a < 0) a += 360.0;
                    CHECK(near(a, expected, 1e-9));
                    ++checked;
                }
            }
            CHECK(checked > 0);
        }

        // Dirichlet region 1: translation only between start_frame 2 and end_frame 5, then frozen.
        const cs::PrescribedRegion& bottom = s.prescribed[1];
        {
            Eigen::Matrix3Xd t0, t1, t2, t5, t6, t9;
            CHECK(!bottom.evaluate(0, 0.1, t0));
            CHECK(!bottom.evaluate(1, 0.1, t1));
            CHECK(bottom.evaluate(2, 0.1, t2));
            CHECK(bottom.evaluate(5, 0.1, t5));
            CHECK(!bottom.evaluate(6, 0.1, t6));
            CHECK(!bottom.evaluate(9, 0.1, t9));
            CHECK(t0 == bottom.captured && t1 == bottom.captured);
            CHECK(near((t2.col(0) - bottom.captured.col(0)).x(), 0.1) && near((t2.col(0) - bottom.captured.col(0)).norm(), 0.1));
            CHECK(near((t5.col(0) - bottom.captured.col(0)).x(), 0.4));
            CHECK(t6 == t5 && t9 == t5);
        }

        // Static collider: motion None, evaluate() false, targets equal captured positions.
        const cs::PrescribedRegion& floor = s.prescribed[2];
        CHECK(floor.body == 1 && floor.motion.type == cs::MotionDesc::Type::None);
        CHECK(floor.global_vertices.size() == s.bodies[1].local_to_global.size());
        {
            Eigen::Matrix3Xd target;
            CHECK(!floor.evaluate(0, 0.1, target));
            CHECK(target == floor.captured);
            for (size_t i = 0; i < floor.global_vertices.size(); ++i)
                CHECK(floor.captured.col(Eigen::Index(i)) == s.x0.col(floor.global_vertices[i]));
        }

        // Scene-level targets: only prescribed columns change, free and collider columns keep x0.
        {
            Eigen::Matrix3Xd target;
            CHECK(s.evaluate_targets(0, target));
            std::set<int> moving(top.global_vertices.begin(), top.global_vertices.end());
            for (int i = 0; i < s.n_vertices; ++i) {
                if (moving.count(i)) CHECK((target.col(i) - s.x0.col(i)).norm() > 1e-6);
                else CHECK(target.col(i) == s.x0.col(i));
            }
            CHECK(!s.evaluate_targets(0, target) == false);  // still moving at frame 0
        }
    }

    // 4. Keyframed collider from a .npy written here (float64, then float32), substeps.
    {
        const std::string npy = out_dir + "collider_keys.npy";
        const cs::TriMesh floor_mesh = cs::load_tri_mesh(asset_dir + "basic/cube.bgeo");
        const int n = floor_mesh.n_vertices();
        const int frames = 3;
        // Header for a C-order float64 array [frames, n, 3].
        auto write_npy = [&](const std::string& path, bool f64) {
            std::string dict = "{'descr': '" + std::string(f64 ? "<f8" : "<f4") + "', 'fortran_order': False, 'shape': (" +
                               std::to_string(frames) + ", " + std::to_string(n) + ", 3), }";
            while ((10 + dict.size() + 1) % 64 != 0) dict += ' ';
            dict += '\n';
            std::ofstream o(path, std::ios::binary);
            const unsigned char magic[] = {0x93, 'N', 'U', 'M', 'P', 'Y', 1, 0};
            o.write(reinterpret_cast<const char*>(magic), 8);
            const unsigned short len = static_cast<unsigned short>(dict.size());
            o.write(reinterpret_cast<const char*>(&len), 2);
            o.write(dict.data(), std::streamsize(dict.size()));
            for (int f = 0; f < frames; ++f)
                for (int v = 0; v < n; ++v)
                    for (int k = 0; k < 3; ++k) {
                        const double val = floor_mesh.V(k, v) + (k == 2 ? double(f) : 0.0);
                        if (f64) o.write(reinterpret_cast<const char*>(&val), 8);
                        else {
                            const float fv = float(val);
                            o.write(reinterpret_cast<const char*>(&fv), 4);
                        }
                    }
        };
        for (bool f64 : {true, false}) {
            write_npy(npy, f64);
            json j;
            j["materials"]["m"] = json::object();
            j["bodies"] = json::array({{{"name", "cube"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}}});
            j["colliders"] = json::array(
                {{{"name", "floor"}, {"file", "basic/cube.bgeo"}, {"motion", {{"type", "keyframes"}, {"file", npy}, {"substeps", 2}}}}});
            const cs::Scene s = cs::build_scene(cs::parse_scene_desc(j, asset_dir));
            check_numbering(s);
            CHECK(s.prescribed.size() == 1);
            const cs::PrescribedRegion& r = s.prescribed[0];
            CHECK(r.keyframes.size() == 3 && r.keyframes[0] == r.captured);
            Eigen::Matrix3Xd t;
            CHECK(r.evaluate(0, 0.01, t));  // (0+1)/2 = keyframe 0.5 -> halfway to keyframe 1
            CHECK(near(t(2, 0) - r.captured(2, 0), 0.5, f64 ? 1e-12 : 1e-6));
            CHECK(r.evaluate(1, 0.01, t));  // keyframe 1
            CHECK(near(t(2, 0) - r.captured(2, 0), 1.0, f64 ? 1e-12 : 1e-6));
            CHECK(r.evaluate(3, 0.01, t));  // keyframe 2 (last)
            CHECK(near(t(2, 0) - r.captured(2, 0), 2.0, f64 ? 1e-12 : 1e-6));
            CHECK(!r.evaluate(4, 0.01, t));  // held
            CHECK(near(t(2, 0) - r.captured(2, 0), 2.0, f64 ? 1e-12 : 1e-6));
        }
        // wrong vertex count is rejected
        {
            json j;
            j["materials"]["m"] = json::object();
            j["bodies"] = json::array({{{"name", "cube"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}}});
            j["colliders"] = json::array(
                {{{"name", "s"}, {"file", "basic/sphere.bgeo"}, {"motion", {{"type", "keyframes"}, {"file", npy}}}}});
            bool threw = false;
            try {
                cs::build_scene(cs::parse_scene_desc(j, asset_dir));
            } catch (const std::runtime_error& e) {
                threw = std::string(e.what()).find("colliders[0].motion") != std::string::npos;
            }
            CHECK(threw);
        }
    }

    // 5. Overlapping Dirichlet regions are rejected; a body with all vertices prescribed builds.
    {
        json j;
        j["materials"]["m"] = json::object();
        json body = {{"name", "cube"}, {"file", "basic/cube_tet.bgeo"}, {"material", "m"}};
        body["dirichlet"] = json::array({{{"select", "all"}}, {{"select", {0}}}});
        j["bodies"] = json::array({body});
        bool threw = false;
        try {
            cs::build_scene(cs::parse_scene_desc(j, asset_dir));
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("dirichlet[1]") != std::string::npos;
        }
        CHECK(threw);
        body["dirichlet"] = json::array({{{"select", "all"}}});
        j["bodies"] = json::array({body});
        const cs::Scene s = cs::build_scene(cs::parse_scene_desc(j, asset_dir));
        check_numbering(s);
        CHECK(s.n_free == 0 && s.n_body_vertices == s.n_vertices && s.n_tets > 0);
        Eigen::Matrix3Xd target;
        CHECK(!s.evaluate_targets(0, target));
    }

    // 6. A plane-only scene builds.
    {
        json j;
        j["planes"] = json::array({{{"point", {0, 0, 0}}, {"normal", {0, 1, 0}}, {"friction", 0.5}}});
        const cs::Scene s = cs::build_scene(cs::parse_scene_desc(j, asset_dir));
        check_numbering(s);
        CHECK(s.n_vertices == 0 && s.n_tets == 0 && s.bodies.empty());
        CHECK(s.planes.size() == 1 && s.plane_contact_id.size() == 1 && s.plane_contact_id[0] == 0);
        CHECK(s.contact_table.n == 1 && !s.contact_table.pair_enabled(0, 0));
        CHECK(s.contact_table.pair_friction(0, 0) == 0.5);
        CHECK(s.bbox_diagonal == 0.0);
        CHECK(!cs::scene_summary(s).empty());
        Eigen::Matrix3Xd target;
        CHECK(!s.evaluate_targets(0, target));
    }

    // 7. The air's mask of the cloth triangles (S4 Task 7): two cloth bodies from OBJ files written here, the second with
    //    air_triangles [[2, 3]] and its six faces written in a scrambled order. cloth_triangle_air_mask() follows
    //    cloth_triangles(): every face of the first body is 1, and of the second exactly its OBJ faces 2, 3 and 4, identified by
    //    their vertex ids (the OBJ's, offset by the first body's 4 vertices: no prescribed vertex, so the global ids follow the
    //    bodies). The shell keeps every triangle. A range past the body's last face is refused by build_scene with the body's
    //    name, one that ends on it is taken; the key on a tet body (a SceneDesc built in code) is refused too.
    {
        const std::string obj_a = out_dir + "air_mask_first.obj", obj_b = out_dir + "air_mask_second.obj";
        {
            std::ofstream a(obj_a);
            a << "# test_scene_build: the first body, a unit square\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3\nf 1 3 4\n";
        }
        // the second body: a 4 x 2 grid of vertices 2 m to the side, its 6 triangles in a scrambled order (0-based)
        const std::vector<std::array<int, 3>> faces_b = {{5, 6, 2}, {0, 1, 5}, {2, 3, 7}, {1, 2, 6}, {0, 5, 4}, {2, 7, 6}};
        {
            std::ofstream b(obj_b);
            b << "# test_scene_build: the second body, a 4 x 2 grid, its faces scrambled\n";
            for (int jj = 0; jj < 2; ++jj)
                for (int i = 0; i < 4; ++i) b << "v " << 2 + i << " " << jj << " 0\n";
            for (const auto& f : faces_b) b << "f " << f[0] + 1 << " " << f[1] + 1 << " " << f[2] + 1 << "\n";
        }
        const auto scene_with = [&](const json& air_triangles) {
            json j;
            j["materials"]["paper"] = {{"model", "cloth_stvk"}};
            json second = {{"name", "second"}, {"type", "cloth"}, {"file", obj_b}, {"material", "paper"}};
            if (!air_triangles.is_null()) second["air_triangles"] = air_triangles;
            j["bodies"] = json::array({json{{"name", "first"}, {"type", "cloth"}, {"file", obj_a}, {"material", "paper"}}, second});
            return cs::parse_scene_desc(j, out_dir);
        };
        const cs::Scene s = cs::build_scene(scene_with(json::array({json::array({2, 3})})));
        check_numbering(s);
        const std::vector<int3> tris = s.cloth_triangles();
        const std::vector<uint8_t> mask = s.cloth_triangle_air_mask();
        CHECK(s.n_free == 12 && tris.size() == 8 && mask.size() == 8);
        if (tris.size() == 8 && mask.size() == 8) {
            CHECK(mask[0] == 1 && mask[1] == 1);
            CHECK(tris[0].x == 0 && tris[0].y == 1 && tris[0].z == 2 && tris[1].x == 0 && tris[1].y == 2 && tris[1].z == 3);
            std::vector<std::array<int, 3>> coupled;   // the second body's triangles of mask 1, by their global vertex ids
            for (size_t k = 0; k < faces_b.size(); ++k) {
                const int3 t = tris[2 + k];
                CHECK(t.x == faces_b[k][0] + 4 && t.y == faces_b[k][1] + 4 && t.z == faces_b[k][2] + 4);   // the OBJ's order
                CHECK(mask[2 + k] == ((k >= 2 && k < 5) ? 1 : 0));
                if (mask[2 + k]) coupled.push_back({t.x, t.y, t.z});
            }
            const std::vector<std::array<int, 3>> expect = {{6, 7, 11}, {5, 6, 10}, {4, 9, 8}};   // OBJ faces 2, 3, 4, + 4
            CHECK(coupled == expect);
            std::printf("air mask: %d%d|%d%d%d%d%d%d (the first body | the second's OBJ faces 0-5), the coupled ones (6 7 11) (5 6 10) "
                        "(4 9 8)\n", mask[0], mask[1], mask[2], mask[3], mask[4], mask[5], mask[6], mask[7]);
        }
        // the range's upper end: past the body's 6 faces refused, naming the body; ending on the last face taken
        bool threw = false;
        try {
            cs::build_scene(scene_with(json::array({json::array({2, 5})})));
        } catch (const std::runtime_error& e) {
            const std::string msg = e.what();
            threw = msg.find("bodies[1] 'second'") != std::string::npos && msg.find("air_triangles[0]") != std::string::npos &&
                    msg.find("6 faces") != std::string::npos;
            std::printf("  air_triangles [[2, 5]] on 6 faces -> %s\n", msg.c_str());
        }
        CHECK(threw);
        const std::vector<uint8_t> all = cs::build_scene(scene_with(json::array({json::array({0, 6})}))).cloth_triangle_air_mask();
        CHECK(all == std::vector<uint8_t>(8, 1));
        // the key on a tet body, in a SceneDesc built in code (the parser refuses it in a file)
        cs::SceneDesc tet = cs::load_scene_desc(config_dir + "two_cubes_momentum.json");
        tet.bodies[0].air_triangles = {{0, 1}};
        threw = false;
        try {
            cs::build_scene(tet);
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("air_triangles") != std::string::npos &&
                    std::string(e.what()).find("cloth") != std::string::npos;
            std::printf("  air_triangles on a tet body -> %s\n", e.what());
        }
        CHECK(threw);
        // a non-range on the cloth body, in a SceneDesc built in code (the parser refuses count <= 0 and first < 0 in a file)
        for (const std::array<int, 2> bad : {std::array<int, 2>{0, 0}, std::array<int, 2>{-1, 3}}) {
            cs::SceneDesc d = scene_with(json());
            d.bodies[1].air_triangles = {bad};
            threw = false;
            try {
                cs::build_scene(d);
            } catch (const std::runtime_error& e) {
                const std::string msg = e.what();
                threw = msg.find("bodies[1] 'second'") != std::string::npos && msg.find("is not a range of faces") != std::string::npos;
                std::printf("  air_triangles [[%d, %d]] built in code -> %s\n", bad[0], bad[1], msg.c_str());
            }
            CHECK(threw);
        }
        // without the key every cloth triangle is the air's; a scene without cloth has none
        CHECK(cs::build_scene(scene_with(json())).cloth_triangle_air_mask() == std::vector<uint8_t>(8, 1));
        CHECK(cs::build_scene(cs::load_scene_desc(config_dir + "two_cubes_momentum.json")).cloth_triangle_air_mask().empty());
    }

    // 8. The paper clip (S5 Task 2): a cloth body's mass_scale scales the shell's lumped mass and the areal density the coupling sees.
    //    A body of three triangles of unequal areas written here: v0 (0,0,0), v1 (2,0,0), v2 (2,1,0), v3 (0,1,0), v4 (1,3,0), faces
    //    T0 = (v0 v1 v3) area 1, T1 = (v1 v2 v3) area 1, T2 = (v3 v2 v4) area 2, paper of sigma_s = 800 x 1e-4 = 0.08 kg/m^2 (0.08, 0.08 and
    //    0.16 kg, 0.32 in all). mass_scale [[0, 1, 4], [2, 1, 0.25]] makes them 0.32, 0.08 and 0.04 kg, a third of each on its three
    //    vertices: the total is 0.44 kg, the vertices 0.32/3, 0.4/3, 0.04, 0.44/3 and 0.04/3, and the centre of mass, the triangles'
    //    centroids (2/3, 1/3), (4/3, 2/3) and (1, 5/3) weighted by their masses, (9/11, 17/33, 0) -- by hand. The areal density of
    //    cloth_triangle_areal_density() is 0.32, 0.08 and 0.02 (sigma_s x factor); without the key 0.08 three times, the masses those of
    //    the unscaled body, and a factor of exactly 1 changes no bit. A second, plain body is untouched, and a second body that has its own
    //    mass_scale counts its faces from its own first (its face 1 x 3: fix round 1, review M-3a). build_scene refuses what the
    //    parser cannot see (a SceneDesc built in code): a range past the last face (one that ends on it is taken), the key on a tet
    //    body, not a range, a factor that is not finite and > 0, overlapping ranges.
    {
        const std::string obj_c = out_dir + "mass_scale_triangles.obj", obj_d = out_dir + "mass_scale_square.obj";
        {
            std::ofstream c(obj_c);
            c << "# test_scene_build: three triangles of areas 1, 1 and 2\nv 0 0 0\nv 2 0 0\nv 2 1 0\nv 0 1 0\nv 1 3 0\n"
                 "f 1 2 4\nf 2 3 4\nf 4 3 5\n";
            std::ofstream d(obj_d);
            d << "# test_scene_build: a unit square\nv 5 0 0\nv 6 0 0\nv 6 1 0\nv 5 1 0\nf 1 2 3\nf 1 3 4\n";
        }
        const auto desc_with = [&](const json& mass_scale, bool second_body) {
            json j;
            j["materials"]["paper"] = {{"model", "cloth_stvk"}, {"density", 800.0}, {"thickness", 1e-4}};
            json first = {{"name", "clip"}, {"type", "cloth"}, {"file", obj_c}, {"material", "paper"}};
            if (!mass_scale.is_null()) first["mass_scale"] = mass_scale;
            j["bodies"] = json::array({first});
            if (second_body) j["bodies"].push_back(json{{"name", "plain"}, {"type", "cloth"}, {"file", obj_d}, {"material", "paper"}});
            return cs::parse_scene_desc(j, out_dir);
        };
        const json two_ranges = json::array({json::array({0, 1, 4}), json::array({2, 1, 0.25})});
        const cs::Scene plain = cs::build_scene(desc_with(json(), true));
        const cs::Scene s = cs::build_scene(desc_with(two_ranges, true));
        check_numbering(s);
        CHECK(s.n_free == 9 && plain.n_free == 9);
        const std::vector<double> expect_m = {0.32 / 3, 0.4 / 3, 0.04, 0.44 / 3, 0.04 / 3};   // the clip body's vertices v0..v4
        double total = 0.0, total_plain = 0.0;
        Eigen::Vector3d com = Eigen::Vector3d::Zero();
        for (int v = 0; v < 5; ++v) {
            CHECK(near(s.mass[size_t(v)], expect_m[size_t(v)], 1e-12));
            total += s.mass[size_t(v)];
            total_plain += plain.mass[size_t(v)];
            com += s.mass[size_t(v)] * s.x0.col(v);
        }
        com /= total;
        CHECK(near(total, 0.44, 1e-12) && near(total_plain, 0.32, 1e-12));
        CHECK(near(com.x(), 9.0 / 11.0, 1e-12) && near(com.y(), 17.0 / 33.0, 1e-12) && near(com.z(), 0.0, 1e-12));
        // the plain body's four vertices are the same bits with or without the other body's key
        for (int v = 5; v < 9; ++v) CHECK(s.mass[size_t(v)] == plain.mass[size_t(v)] && s.mass[size_t(v)] > 0.0);
        const std::vector<double> sigma = s.cloth_triangle_areal_density(), sigma_plain = plain.cloth_triangle_areal_density();
        CHECK(sigma.size() == 5 && sigma_plain.size() == 5);
        if (sigma.size() == 5 && sigma_plain.size() == 5) {
            CHECK(near(sigma[0], 0.32, 1e-12) && near(sigma[1], 0.08, 1e-12) && near(sigma[2], 0.02, 1e-12));
            CHECK(sigma[3] == sigma_plain[3] && sigma[4] == sigma_plain[4]);
            for (double x : sigma_plain) CHECK(x == 800.0 * 1e-4);
            // one source of truth: the areal densities and the triangles' areas (1, 1, 2, 0.5, 0.5) sum to the total mass of the scene
            const double areas[5] = {1.0, 1.0, 2.0, 0.5, 0.5};
            double m_sigma = 0.0, m_scene = 0.0;
            for (int f = 0; f < 5; ++f) m_sigma += sigma[size_t(f)] * areas[f];
            for (int v = 0; v < s.n_free; ++v) m_scene += s.mass[size_t(v)];
            CHECK(near(m_sigma, m_scene, 1e-12) && near(m_scene, 0.44 + 0.08, 1e-12));
            std::printf("mass_scale [[0, 1, 4], [2, 1, 0.25]]: total %.9g kg (%.9g unscaled), centre of mass (%.9g, %.9g, %.3g) against "
                        "(9/11, 17/33, 0), areal densities %.4g %.4g %.4g\n", total, total_plain, com.x(), com.y(), com.z(), sigma[0],
                        sigma[1], sigma[2]);
        }
        CHECK(cs::scene_summary(s).find("mass_scale on 2 of 3 triangles in 2 ranges (factors 0.25 to 4)") != std::string::npos);
        CHECK(cs::scene_summary(plain).find("mass_scale") == std::string::npos);
        // a factor of exactly 1 is no change at all, bit for bit
        const cs::Scene ones = cs::build_scene(desc_with(json::array({json::array({0, 3, 1.0})}), true));
        CHECK(ones.mass == plain.mass && ones.cloth_triangle_areal_density() == sigma_plain);
        // one factor is printed once
        CHECK(cs::scene_summary(cs::build_scene(desc_with(json::array({json::array({0, 3, 2.0})}), false)))
                  .find("mass_scale on 3 of 3 triangles in 1 ranges (factor 2)") != std::string::npos);
        // the second body keyed too, so that the faces are counted per body: its face 1 (the square's second triangle) x 3 and the first
        // body's two ranges as before. A face index counted over both bodies would scale the first body's second triangle instead.
        {
            json j;
            j["materials"]["paper"] = {{"model", "cloth_stvk"}, {"density", 800.0}, {"thickness", 1e-4}};
            json first = {{"name", "clip"}, {"type", "cloth"}, {"file", obj_c}, {"material", "paper"}, {"mass_scale", two_ranges}};
            json second = {{"name", "plain"}, {"type", "cloth"}, {"file", obj_d}, {"material", "paper"},
                           {"mass_scale", json::array({json::array({1, 1, 3.0})})}};
            j["bodies"] = json::array({first, second});
            const cs::Scene k = cs::build_scene(cs::parse_scene_desc(j, out_dir));
            const std::vector<double> sk = k.cloth_triangle_areal_density();
            CHECK(sk.size() == 5);
            if (sk.size() == 5) {
                CHECK(near(sk[0], 0.32, 1e-12) && near(sk[1], 0.08, 1e-12) && near(sk[2], 0.02, 1e-12));   // the first body, as before
                CHECK(near(sk[3], 0.08, 1e-12) && near(sk[4], 0.24, 1e-12));                               // the second: its face 1 x 3
            }
            // the square's vertices (global 5..8, its OBJ order): 0.04 kg per triangle, the second one x 3
            CHECK(near(k.mass[5], 0.04 / 3 + 0.12 / 3, 1e-12) && near(k.mass[6], 0.04 / 3, 1e-12));
            CHECK(near(k.mass[7], 0.04 / 3 + 0.12 / 3, 1e-12) && near(k.mass[8], 0.12 / 3, 1e-12));
            double m_first = 0.0, m_second = 0.0;
            for (int v = 0; v < 5; ++v) m_first += k.mass[size_t(v)];
            for (int v = 5; v < 9; ++v) m_second += k.mass[size_t(v)];
            CHECK(near(m_first, 0.44, 1e-12) && near(m_second, 0.16, 1e-12));
        }
        // a prescribed vertex keeps mass 0 and the free ones their scaled share
        {
            json j;
            j["materials"]["paper"] = {{"model", "cloth_stvk"}, {"density", 800.0}, {"thickness", 1e-4}};
            json held = {{"name", "clip"}, {"type", "cloth"}, {"file", obj_c}, {"material", "paper"}, {"mass_scale", two_ranges}};
            held["dirichlet"] = json::array({json{{"select", json::array({0})}}});
            j["bodies"] = json::array({held});
            const cs::Scene h = cs::build_scene(cs::parse_scene_desc(j, out_dir));
            CHECK(h.n_free == 4 && h.mass[size_t(h.bodies[0].local_to_global[0])] == 0.0);
            double mh = 0.0;
            for (int v = 0; v < h.n_free; ++v) mh += h.mass[size_t(v)];
            CHECK(near(mh, 0.44 - 0.32 / 3, 1e-12));
        }
        // build_scene's checks of a SceneDesc built in code
        const auto refused_build = [&](const cs::SceneDesc& d, const std::vector<std::string>& fragments, const char* label) {
            bool threw = false;
            try {
                cs::build_scene(d);
            } catch (const std::runtime_error& e) {
                const std::string msg = e.what();
                threw = true;
                for (const std::string& f : fragments) threw = threw && msg.find(f) != std::string::npos;
                std::printf("  %s -> %s\n", label, msg.c_str());
            }
            CHECK(threw);
        };
        refused_build(desc_with(json::array({json::array({1, 3, 2.0})}), false), {"bodies[0] 'clip'", "mass_scale[0]", "3 faces"},
                      "mass_scale [[1, 3, 2]] on 3 faces");
        CHECK(cs::build_scene(desc_with(json::array({json::array({1, 2, 2.0})}), false)).n_free == 5);   // ends on the last face: taken
        cs::SceneDesc tet = cs::load_scene_desc(config_dir + "two_cubes_momentum.json");
        tet.bodies[0].mass_scale = {{0, 1, 2.0}};
        refused_build(tet, {"mass_scale", "cloth"}, "mass_scale on a tet body");
        for (const cs::MassScaleRange bad : {cs::MassScaleRange{0, 0, 2.0}, cs::MassScaleRange{-1, 2, 2.0}}) {
            cs::SceneDesc d = desc_with(json(), false);
            d.bodies[0].mass_scale = {bad};
            refused_build(d, {"bodies[0] 'clip'", "is not a range of faces"}, "a range that is not one, built in code");
        }
        for (const double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
            cs::SceneDesc d = desc_with(json(), false);
            d.bodies[0].mass_scale = {{0, 1, bad}};
            refused_build(d, {"bodies[0] 'clip'", "factor must be a finite number > 0"}, "a factor that is not finite and > 0");
        }
        {
            cs::SceneDesc d = desc_with(json(), false);
            d.bodies[0].mass_scale = {{0, 2, 2.0}, {1, 2, 3.0}};
            refused_build(d, {"bodies[0] 'clip'", "mass_scale[0]", "mass_scale[1]", "overlap"}, "overlapping ranges built in code");
        }
    }

    if (g_failures) {
        std::fprintf(stderr, "test_scene_build: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("test_scene_build: OK\n");
    return 0;
}
