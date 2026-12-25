// The reproduction target's scene (app/config/animal_well.json, [Z25] Fig. 4 / the libuipc
// AL-release benchmark): check that it builds and report its size. Skipped with a message when
// the 71 MB tet mesh has not been fetched (asset/animal_well/fetch.sh).
#include <core/log.h>
#include <core/timer.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <string>

int main() {
    namespace fs = std::filesystem;
    cs::set_log_level("warn");

    const std::string config = std::string(CS_TEST_CONFIG_DIR) + "animal_well.json";
    const fs::path mesh = fs::path(CS_TEST_ASSET_DIR) / "animal_well" / "animal_well.msh";
    if (!fs::exists(mesh)) {
        std::printf("test_animal_well_scene: SKIPPED (%s not fetched; run asset/animal_well/fetch.sh)\n",
                    mesh.string().c_str());
        return 0;
    }

    const auto t0 = std::chrono::steady_clock::now();
    cs::SceneDesc desc = cs::load_scene_desc(config);
    cs::Scene scene = cs::build_scene(desc);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    std::printf("%s\n", cs::scene_summary(scene).c_str());
    std::printf("build time: %.0f ms\n", ms);
    std::printf("vertices %d (free %d), tets %d, surface: %zu verts / %zu edges / %zu tris, planes %zu\n",
                scene.n_vertices, scene.n_free, scene.n_tets, scene.surf_vertices.size(), scene.surf_edges.size(),
                scene.surf_tris.size(), scene.planes.size());

    int failures = 0;
    auto check = [&](bool ok, const char* what) {
        if (!ok) { ++failures; std::printf("  FAIL %s\n", what); }
        else std::printf("  ok   %s\n", what);
    };
    // The libuipc example fixes every vertex of the pool shell and simulates the animals; here
    // the pool is a collider, so all of its vertices are prescribed and all animal vertices free.
    check(scene.n_tets > 1000000, "the animal mesh has over a million tets");
    check(scene.n_free > 0 && scene.n_free < scene.n_vertices, "free and prescribed vertices both present");
    check(!scene.surf_tris.empty() && !scene.surf_edges.empty(), "a contact surface was extracted");
    check(scene.materials.size() == 1 && scene.materials[0].model == cs::MaterialModel::SNH, "SNH material");
    check(std::abs(scene.desc.simulation.dt - 0.01) < 1e-12, "dt = 0.01");
    // [Z25] Table 2 gives delta = 1e-3 for this scene; the libuipc example sets d_hat to 2e-3.
    // We follow the paper, since the paper's statistics are what doc/animal-well-reproduction.md
    // compares against.
    check(std::abs(scene.desc.contact.d_hat - 0.001) < 1e-12, "d_hat = 1e-3 (the paper's delta)");
    check(scene.desc.contact.K_min == 2, "K_min = 2");
    check(!scene.desc.contact.friction.enable, "friction off, as in the reference run");

    std::printf(failures ? "test_animal_well_scene: %d FAILURES\n" : "test_animal_well_scene: OK\n", failures);
    return failures ? 1 : 0;
}
