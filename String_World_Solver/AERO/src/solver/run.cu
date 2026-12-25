// Headless driver (doc/al-ipc-implementation-spec.md §5.1, §5.4).
#include "solver/run.h"
#include <cstdlib>
#include <string>
#include "solver/stepper.h"
#include "scene/scene.h"
#include "io/mesh_io.h"
#include "core/log.h"
#include "core/timer.h"
#include <nlohmann/json.hpp>
#include <Eigen/Core>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace cs {

namespace fs = std::filesystem;

namespace {

// Surface of the whole scene (bodies' boundary triangles + colliders) as one triangle soup
// over the global vertex numbering.
Eigen::Matrix3Xi scene_surface_faces(const Scene& scene) {
    Eigen::Matrix3Xi F(3, int(scene.surf_tris.size()));
    for (size_t i = 0; i < scene.surf_tris.size(); ++i) {
        F(0, int(i)) = scene.surf_tris[i][0];
        F(1, int(i)) = scene.surf_tris[i][1];
        F(2, int(i)) = scene.surf_tris[i][2];
    }
    return F;
}

Eigen::Matrix4Xi scene_tets(const Scene& scene) {
    Eigen::Matrix4Xi T(4, int(scene.tets.size()));
    for (size_t i = 0; i < scene.tets.size(); ++i)
        for (int k = 0; k < 4; ++k) T(k, int(i)) = scene.tets[i][k];
    return T;
}

}  // namespace

int run_simulation(const SceneDesc& desc_in, const RunOptions& options) {
    SceneDesc desc = desc_in;
    if (options.frames) desc.simulation.frames = *options.frames;
    if (options.output_dir) desc.simulation.output_dir = *options.output_dir;
    if (!options.quiet) set_log_level(desc.logging.level);
    // Stage timings only mean anything if each scope waits for the work it launched; see
    // TimerRegistry::set_sync_device. The syncs cost throughput, so they follow logging.timing.
    TimerRegistry::set_sync_device(desc.logging.timing);

    const fs::path out_dir = fs::path(desc.simulation.output_dir).is_absolute()
                                 ? fs::path(desc.simulation.output_dir)
                                 : fs::path(CS_OUTPUT_PATH) / desc.simulation.output_dir;
    fs::create_directories(out_dir);
    {
        std::ofstream f(out_dir / "resolved_config.json");
        f << scene_desc_to_json(desc).dump(2) << "\n";
    }

    Scene scene = build_scene(desc);
    log().info("{}", scene_summary(scene));
    Stepper stepper(scene);

    CsvWriter csv;
    csv.open((out_dir / desc.logging.stats_csv).string(), step_stats_columns());

    const Eigen::Matrix3Xi F = scene_surface_faces(scene);
    const Eigen::Matrix4Xi T = scene_tets(scene);
    Eigen::Matrix3Xd X;

    auto export_frame = [&](int frame) {
        if (!desc.simulation.save_bgeo) return;
        if (desc.simulation.save_every <= 0 || frame % desc.simulation.save_every != 0) return;
        stepper.positions(X);
        if (options.export_surfaces) {
            write_bgeo_tris((out_dir / ("surface_" + std::to_string(frame) + ".bgeo")).string(), X, F);
        }
        if (options.export_tets && T.cols() > 0) {
            write_bgeo_tets((out_dir / ("tets_" + std::to_string(frame) + ".bgeo")).string(), X, T);
        }
    };

    export_frame(0);
    for (int frame = 0; frame < desc.simulation.frames; ++frame) {
        try {
            stepper.step();
        } catch (const std::exception& e) {
            // Log before anything is destroyed: after a sticky CUDA error the unwinding itself
            // aborts (Thrust device vectors throw from their destructors when cudaFree fails),
            // which used to lose the message that names the failing check.
            log().error("fatal in frame {}: {}", frame + 1, e.what());
            spdlog::default_logger()->flush();
            if (std::string(e.what()).find("CUDA") != std::string::npos ||
                std::string(e.what()).find("cuda") != std::string::npos)
                std::_Exit(3);   // the device state is unusable; skip the destructors
            throw;
        }
        const StepStats& s = stepper.last_stats();
        csv.row(step_stats_row(s));
        csv.flush();
        log().info("frame {:4d}  outer {:3d}  newton {:3d}  pcg/avg {:6.1f}  |C| {}  alpha_mean {:.3f}  beta {:.2e}  "
                   "{:8.1f} ms",
                   frame + 1, s.outer_iters, s.inner_newton, s.pcg_iters_avg, s.pairs_pt + s.pairs_ee + s.pairs_ph,
                   s.alpha_mean, s.beta_final, s.time_ms);
        export_frame(frame + 1);
        if (options.on_step && !options.on_step(frame + 1)) break;
    }
    return 0;
}

int run_simulation_file(const std::string& config_path, const RunOptions& options) {
    SceneDesc desc = load_scene_desc(config_path);
    return run_simulation(desc, options);
}

}  // namespace cs
