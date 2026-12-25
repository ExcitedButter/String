#pragma once
// Headless driver used by cs_run and the integration tests: load config -> build scene ->
// step -> export bgeo/obj surfaces and per-step statistics.
#include "scene/scene_desc.h"
#include <functional>
#include <optional>
#include <string>

namespace cs {

struct RunOptions {
    std::optional<int> frames;            // override simulation.frames
    std::optional<std::string> output_dir; // override simulation.output_dir
    bool export_surfaces = true;          // write surface bgeo/obj per saved frame
    bool export_tets = false;             // also write the full tet meshes
    bool quiet = false;
    // Called after every step with the frame index; return false to stop early.
    std::function<bool(int)> on_step;
};

// Returns 0 on success. Writes <output_dir>/resolved_config.json, <output_dir>/stats.csv,
// and <output_dir>/frame_<n>.bgeo (surface) when saving is enabled.
int run_simulation(const SceneDesc& desc, const RunOptions& options);
int run_simulation_file(const std::string& config_path, const RunOptions& options);

}  // namespace cs
