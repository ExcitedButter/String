// Headless runner: cs_run <config.json> [--frames N] [--output DIR] [--tets] [--quiet]
// A scene with an "air" section runs coupled, through aero_run's runner (couple::run_coupled, S3 §3.6), under the legacy profile
// (S7 section 3.6: every key as at 83a5db6, unless the scene's acceleration section says otherwise); every other scene through
// cs::run_simulation as before.
#include <couple/coupled_run.h>
#include <scene/scene_desc.h>
#include <solver/run.h>
#include <core/version.h>
#include <spdlog/spdlog.h>
#include <cstring>
#include <exception>
#include <string>

int main(int argc, char** argv) {
    spdlog::info("contact_solver {}", cs::version_string());
    if (argc < 2) {
        spdlog::error("usage: cs_run <config.json> [--frames N] [--output DIR] [--tets] [--quiet]");
        return 2;
    }
    cs::RunOptions opt;
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) opt.frames = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--output") == 0 && i + 1 < argc) opt.output_dir = argv[++i];
        else if (std::strcmp(argv[i], "--tets") == 0) opt.export_tets = true;
        else if (std::strcmp(argv[i], "--quiet") == 0) opt.quiet = true;
        else {
            spdlog::error("unknown argument {}", argv[i]);
            return 2;
        }
    }
    try {
        const cs::SceneDesc desc = cs::load_scene_desc(argv[1]);
        couple::CoupledRunOptions c;
        c.profile = cs::Profile::Legacy;   // S7 section 3.6: cs_run's profile is legacy (a scene's acceleration.profile still wins)
        if (desc.air) return couple::run_coupled(desc, opt, c);
        if (desc.coupling) spdlog::warn("{}: a coupling section without an air section; the scene runs uncoupled", argv[1]);
        return cs::run_simulation(desc, opt);
    } catch (const std::exception& e) {
        spdlog::error("fatal: {}", e.what());
        return 1;
    }
}
