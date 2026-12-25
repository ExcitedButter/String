// IS §5.x held free regions (release_frame): a cloth sheet's top row is held and driven for the
// first frames, then released. While held, the row follows its targets exactly as a prescribed
// row would; from the release frame on it is an ordinary free row: it falls, keeping the drive
// velocity it had. The same scene with an ordinary prescribed row is the reference for the held
// phase (identical row positions, the free rows agree to solver tolerance).
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {
int failures = 0;
void check(bool ok, const char* what, double got = 0.0, double want = 0.0) {
    if (!ok) { ++failures; std::printf("  FAIL %s (got %.12g, want %.12g)\n", what, got, want); }
    else std::printf("  ok   %s (%.12g)\n", what, got);
}
}  // namespace

int main() {
    cs::set_log_level("warn");
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    desc.simulation.save_bgeo = false;
    desc.simulation.frames = 12;
    // one region: the top row, driven down at 0.2 m/s for the whole run
    desc.bodies[0].dirichlet.clear();
    cs::DirichletDesc d;
    d.select.mode = cs::SelectionDesc::Mode::Bbox;
    d.select.bbox_min = cs::Vec3(0, 0.995, 0);
    d.select.bbox_max = cs::Vec3(1, 1, 1);
    d.motion.type = cs::MotionDesc::Type::Translation;
    d.motion.velocity = cs::Vec3(0, -0.2, 0);
    desc.bodies[0].dirichlet.push_back(d);
    const int release = 6;
    cs::SceneDesc held_desc = desc;
    held_desc.bodies[0].dirichlet[0].release_frame = release;

    const cs::Scene ref_scene = cs::build_scene(desc);
    const cs::Scene held_scene = cs::build_scene(held_desc);
    std::printf("reference: %d free of %d; held: %d free of %d\n", ref_scene.n_free, ref_scene.n_vertices,
                held_scene.n_free, held_scene.n_vertices);
    check(held_scene.n_free == held_scene.n_body_vertices, "held region keeps its vertices free", held_scene.n_free,
          held_scene.n_body_vertices);
    check(ref_scene.n_free < held_scene.n_free, "the reference has a prescribed row", ref_scene.n_free, held_scene.n_free);
    // the held region's global vertices, and the same rows in the reference by rest position
    const cs::PrescribedRegion& hr = held_scene.prescribed[0];
    const cs::PrescribedRegion& rr = ref_scene.prescribed[0];
    check(hr.global_vertices.size() == rr.global_vertices.size(), "same row size", double(hr.global_vertices.size()),
          double(rr.global_vertices.size()));

    // The same held scene on the CUDA-graph PCG path (the fused kernel serves small systems by
    // default; large scenes fall back to the graph, which once ignored the held mask).
    cs::SceneDesc graph_desc = held_desc;
    graph_desc.linear_solver.fused = false;
    graph_desc.linear_solver.graph = true;
    const cs::Scene graph_scene = cs::build_scene(graph_desc);
    cs::Stepper ref(ref_scene), held(held_scene), held_graph(graph_scene);
    Eigen::Matrix3Xd Xr, Xh, Xg;
    double worst_row = 0.0, worst_free_before = 0.0, worst_row_graph = 0.0, worst_free_graph = 0.0;
    double row_y_before_release = 0.0, row_y_after = 0.0;
    std::vector<double> row_y;
    for (int f = 0; f < desc.simulation.frames; ++f) {
        ref.step(); held.step(); held_graph.step();
        ref.positions(Xr); held.positions(Xh); held_graph.positions(Xg);
        check(Xh.allFinite() && Xg.allFinite(), "positions finite");
        double dy = 0.0;
        for (size_t i = 0; i < hr.global_vertices.size(); ++i) {
            const Eigen::Vector3d a = Xh.col(hr.global_vertices[i]), b = Xr.col(rr.global_vertices[i]);
            dy = std::max(dy, (a - b).norm());
        }
        double mean_y = 0.0;
        for (int g : hr.global_vertices) mean_y += Xh(1, g);
        mean_y /= double(hr.global_vertices.size());
        row_y.push_back(mean_y);
        if (f < release) {
            worst_row = std::max(worst_row, dy);
            double dyg = 0.0, dfg = 0.0;
            for (size_t i = 0; i < hr.global_vertices.size(); ++i)
                dyg = std::max(dyg, (Xg.col(hr.global_vertices[i]) - Xr.col(rr.global_vertices[i])).norm());
            for (int v = 0; v < ref_scene.n_free; ++v) dfg = std::max(dfg, (Xg.col(v) - Xr.col(v)).norm());
            worst_row_graph = std::max(worst_row_graph, dyg);
            worst_free_graph = std::max(worst_free_graph, dfg);
            // free vertices of the held scene versus the reference: same physics, same tolerance
            double dfree = 0.0;
            for (int v = 0; v < ref_scene.n_free; ++v) dfree = std::max(dfree, (Xh.col(v) - Xr.col(v)).norm());
            worst_free_before = std::max(worst_free_before, dfree);
        }
    }
    std::printf("held phase: worst held-row deviation from the prescribed reference %.3e m, free rows %.3e m\n",
                worst_row, worst_free_before);
    check(worst_row <= 1e-9, "held row follows its targets like a prescribed row", worst_row, 1e-9);
    check(worst_free_before <= 1e-6, "the rest of the sheet agrees with the reference while held", worst_free_before, 1e-6);
    std::printf("graph PCG path: worst held-row deviation %.3e m, free rows %.3e m\n", worst_row_graph, worst_free_graph);
    check(worst_row_graph <= 1e-9, "graph path: held row follows its targets", worst_row_graph, 1e-9);
    check(worst_free_graph <= 1e-6, "graph path: the rest of the sheet agrees with the reference", worst_free_graph, 1e-6);
    // after the release the row accelerates downward beyond the drive speed (0.2 m/s + gravity)
    const double h = desc.simulation.dt;
    const double v_drive = (row_y[release - 1] - row_y[release - 2]) / h;
    const double v_after = (row_y[desc.simulation.frames - 1] - row_y[desc.simulation.frames - 2]) / h;
    std::printf("row velocity: driven %.4f m/s, after release %.4f m/s\n", v_drive, v_after);
    check(std::fabs(v_drive + 0.2) < 1e-6, "driven row moves at the prescribed speed", v_drive, -0.2);
    check(v_after < v_drive - 0.05, "released row falls faster than it was driven", v_after, v_drive);
    std::printf(failures ? "test_release_region: %d FAILURES\n" : "test_release_region: OK\n", failures);
    return failures ? 1 : 0;
}
