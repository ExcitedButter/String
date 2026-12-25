// Host-only description using the actual upstream parser and numbering.
// Does not instantiate a Stepper, allocate solver GPU buffers or advance physics.
#include <scene/scene.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) {
    if (argc != 3) { std::cerr << "usage: h4d_al_describe scene.json description.json\n"; return 2; }
    try {
        const auto scene = cs::build_scene(cs::load_scene_desc(argv[1]));
        using json = nlohmann::json;
        json bodies = json::array(), vertices = json::array(), faces = json::array();
        for (size_t i = 0; i < scene.bodies.size(); ++i) {
            const auto& b = scene.bodies[i];
            int elements = 0, free = 0;
            for (int v : b.local_to_global) if (v < scene.n_free) ++free;
            for (const auto& t : scene.tets) if (scene.body_id[size_t(t[0])] == int(i)) ++elements;
            bodies.push_back({{"name",b.name}, {"kind",b.kind == cs::BodyKind::Collider ? "collider" : "deformable"},
                {"vertex_ids",b.local_to_global}, {"free_vertex_count",free}, {"element_count",elements},
                {"material_id",b.material_id}});
        }
        for (int i = 0; i < scene.n_vertices; ++i)
            vertices.push_back({scene.x0(0,i),scene.x0(1,i),scene.x0(2,i)});
        for (const auto& f : scene.surf_tris) faces.push_back({f[0],f[1],f[2]});
        json value = {{"schema_version",1}, {"backend","al_contact"}, {"length_unit","m"},
            {"n_vertices",scene.n_vertices}, {"n_free",scene.n_free}, {"bodies",bodies},
            {"reference_vertices_m",vertices}, {"surface_faces",faces},
            {"surface_face_body",scene.surf_tri_body}, {"resolved_config",cs::scene_desc_to_json(scene.desc)}};
        std::ofstream out(argv[2]);
        if (!out) throw std::runtime_error("Cannot open description output");
        out << value.dump(2) << '\n'; out.flush();
        if (!out) throw std::runtime_error("Cannot write description output");
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
