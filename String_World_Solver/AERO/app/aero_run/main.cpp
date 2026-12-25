// Headless coupled runner (S3 §3.6, P7): aero_run <scene.json> [--frames N] [--output DIR] [--tets] [--quiet] [--stop-speed V] [--check]
//                                                   [--profile s7|legacy] [--set section.key=value ...]
// The scene needs an "air" section (S2's box scene, inline or {"scene": path}; S3 §5). couple::run_coupled (src/couple/coupled_run.h)
// runs it, as cs_run does for such a scene: simulation.frames frames of simulation.dt, the coupled steps' h from the driver, and
// the outputs listed there (resolved_config.json, stats.csv, the ledger, sheet.csv, surface_<n>.bgeo, the air's dumps and ledger).
// --stop-speed V (m/s) ends the run after the first coupled step whose sheet has a vertex faster than V (CoupledRunOptions::
// stop_speed; S3 §7 test 9's blow-up), with exit code 4 (couple::kRunStopped). A sheet state that is not finite ends the run the
// same way whether or not --stop-speed is given (S3 final review: the speed that is a blow-up is the scene's choice, a NaN is
// none). A coupled step whose size cannot advance the clock (t + h == t, as when the air's CFL step has collapsed in a runaway)
// is refused by the driver with an exception: fatal, exit 1. A scene with coupling.k_max 0 (the staggered scheme) runs, with one
// warning at the start. Under the s7 profile's fixed CFL step (S7 section 5), a step whose measured CFL number exceeds 1 ends the
// run before the next step with exit code 6 (couple::kCflStop) and section 5.4's message ("the fixed step's CFL assumption failed
// at step n, ...; rerun with --set acceleration.step_policy=legacy, or with a C below this run's 0.5 (--set acceleration.cfl=<C>)",
// the run's C named: the final review's fix round B).
//
// --check (added by S4 Task 4 for the teaser's dry run; an S3 follow-up): the scene is parsed (the shell's strict parser), what
// the run builds is built (couple::AeroSimulator: the Scene, the stepper, and the air facade from the box scene, whose strict
// parser runs in the facade's constructor; the sheet handed to the air), and the first coupled step is begun at t = 0 on the
// sheet's initial state as the driver begins it (S3 §4.2 step 2: x^0; known = prescribed, or held at t = h; the scripted velocity
// on the known vertices, v^0 on the others), with the first step's h (the step policy's: S7 section 5's fixed step under s7, or
// min(coupling.h0, the air's initial CFL step) under the legacy policy; the settings resolved as a run resolves them), to count the
// walls. It prints the counts and exits 0 without stepping and without writing anything (the air's open step goes with the
// process); a scene that does not parse or build exits 1 with the error, as a run would. Beside the walls it prints the cloth
// triangles the air couples to, N of M (S4 Task 7: a cloth body's air_triangles; N = M without the key), as the driver's log does.
//
// --profile s7|legacy and --set section.key=value (S7 D8, section 9.3; repeatable, applied in order): the run's profile (s7 by
// default: aero_run's; legacy: every key as at 83a5db6, cs_run's) and any scene key, set on the scene's JSON before the shell's strict
// parser (cs::load_scene_desc's overload: the value read as JSON when it parses as such, else as a string; a key under "air." is
// the box scene's, checked by the air facade's parser), so that a variant needs no edited config. --profile P is
// --set acceleration.profile=P. An unknown key or a value of the wrong type is refused with the parser's message (exit 1); a
// malformed option with exit 2.
//
// --api-counts (S7 4.5): a CUPTI runtime-API callback counts each coupled step's kernel launches, graph launches, synchronisations
// and allocations into the ledger's api_* columns (-1 without it); it slows the run, so it is for a separate short run, never a timed one.
// --canary (first argument): prints the canary's JSON line (app/aero_canary, S7 4.1 item 2) and exits 0.
// The run's banner and resolved_config.json name the settings in force and every --set.
// CS_PCG_CROSSCHECK=1 in the environment (S7 S3, linsys/pcg_crosscheck.h): every fused PCG solve of the host path also runs the
// other fused kernel; each solve logs "pcg crosscheck: ..." and the run's end "pcg crosscheck summary: ...".
#include "../aero_canary/canary.h"
#include "api_counts.h"
#include <couple/aero_simulator.h>
#include <couple/coupled_run.h>
#include <couple/facade_air.h>
#include <core/version.h>
#include <linsys/pcg_crosscheck.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/run.h>
#include <spdlog/spdlog.h>
#include <cuda_runtime.h>
#include <Eigen/Core>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

// the air facade over the box scene, its errors with "air: " in front as the runner's (src/couple/coupled_run.cu, make_air)
std::unique_ptr<couple::FacadeAir> make_air(const std::string& json_text) {
    try {
        return std::make_unique<couple::FacadeAir>(json_text);
    } catch (const std::invalid_argument& e) {
        throw std::invalid_argument(std::string("air: ") + e.what());
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("air: ") + e.what());
    }
}

// a host vector copied to the device for the begin_step call (the air copies the sheet state into its own buffers)
template <class T>
class DeviceCopy {
public:
    explicit DeviceCopy(const std::vector<T>& h) {
        if (cudaMalloc(reinterpret_cast<void**>(&p_), sizeof(T) * std::max<size_t>(h.size(), 1)) != cudaSuccess)
            throw std::runtime_error("aero_run --check: cudaMalloc failed");
        if (!h.empty() && cudaMemcpy(p_, h.data(), sizeof(T) * h.size(), cudaMemcpyHostToDevice) != cudaSuccess) {
            cudaFree(p_);
            throw std::runtime_error("aero_run --check: cudaMemcpy failed");
        }
    }
    ~DeviceCopy() { cudaFree(p_); }
    DeviceCopy(const DeviceCopy&) = delete;
    DeviceCopy& operator=(const DeviceCopy&) = delete;
    const T* get() const { return p_; }

private:
    T* p_ = nullptr;
};

int check_scene(const char* path, const cs::SceneDesc& desc, const couple::CoupledRunOptions& coupled) {
    // the settings in force as couple::run_coupled resolves them (S7 section 9.3: the scene's section over aero_run's profile)
    cs::AccelerationSettings acc = cs::resolve_acceleration(desc, coupled.profile);
    acc.overrides = coupled.overrides;
    spdlog::info("{}", cs::acceleration_banner(acc));
    couple::AeroSimulator sim(desc, make_air(desc.air->json_text), acc);
    const cs::Scene& scene = sim.stepper().scene();
    spdlog::info("{}", cs::scene_summary(scene));
    const int nv = scene.n_vertices, nf = scene.n_free;
    const cs::CouplingDesc coupling = desc.coupling ? *desc.coupling : cs::CouplingDesc{};
    const double dt_cfl = sim.air().initial_dt_cfl();
    const double h = sim.fixed_step() > 0.0 ? sim.fixed_step() : std::min(coupling.h0, dt_cfl);

    // S3 §4.2 step 2 at t = 0: known = prescribed or held at the step's end t = h, the scripted velocity on the known vertices
    Eigen::Matrix3Xd target = scene.x0;
    scene.evaluate_targets_at(h, target);
    std::vector<int> held;
    scene.held_mask_at(h, held);
    std::vector<double> x(3 * size_t(nv)), v(3 * size_t(nv));
    std::vector<uint8_t> known(static_cast<size_t>(nv));
    int n_known = 0, n_held = 0;
    for (int i = 0; i < nv; ++i) {
        const bool is_held = i < nf && held[size_t(i)] != 0;
        known[size_t(i)] = (i >= nf || is_held) ? 1 : 0;
        n_known += known[size_t(i)];
        n_held += is_held ? 1 : 0;
        for (int k = 0; k < 3; ++k) {
            const double x0 = scene.x0(k, i);
            x[3 * size_t(i) + size_t(k)] = x0;
            v[3 * size_t(i) + size_t(k)] = known[size_t(i)] ? (target(k, i) - x0) / h : scene.v0(k, i);
        }
    }
    const DeviceCopy<double> d_x(x), d_v(v);
    const DeviceCopy<uint8_t> d_known(known);
    couple::SheetState state;
    state.d_x = d_x.get();
    state.d_v = d_v.get();
    state.d_known = d_known.get();
    const couple::StepInfo info = sim.air().begin_step(0.0, h, state);
    const couple::WallList walls = sim.air().walls();
    int pocket_walls = 0;
    for (int f = 0; f < walls.n; ++f) pocket_walls += walls.host_walls[f].pocket_side ? 1 : 0;
    // the sheet the driver handed the air: the cloth triangles of air mask 1 (S4 Task 7)
    const std::vector<uint8_t> air_mask = scene.cloth_triangle_air_mask();
    const size_t n_cloth = air_mask.size(), n_coupled = size_t(std::count(air_mask.begin(), air_mask.end(), uint8_t(1)));
    spdlog::info("check: {}: the shell's parser and the scene build passed: {} vertices ({} free, {} known at t = h: {} held, "
                 "{} prescribed), {} cloth triangles",
                 path, nv, nf, n_known, n_held, n_known - n_held, n_cloth);
    spdlog::info("check: the air's parser and the facade passed: initial CFL step {:.6g} s, the first step's h = {:.6g} s "
                 "(step policy {}, coupling.h0 {:.6g} s)",
                 dt_cfl, h, cs::step_policy_name(acc.step_policy), coupling.h0);
    spdlog::info("check: at t = 0: {} walls ({} with a pocket side), {} band tiles, dx_band {:.6g} m, {} leaf cells, {} particles, "
                 "{} components, {} pockets, {} solid faces",
                 walls.n, pocket_walls, info.n_band_tiles, info.dx_band, info.n_leaf_cells, info.n_particles, info.n_components,
                 info.n_pockets, info.n_solid_faces);
    spdlog::info("check: walls at t = 0: {} on the air's sheet of {} of {} cloth triangles coupled", walls.n, n_coupled, n_cloth);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    spdlog::info("aero_run: contact_solver {}", cs::version_string());
    if (argc >= 2 && std::strcmp(argv[1], "--canary") == 0) {   // S7 4.1 item 2 (the same code as aero_canary.exe)
        try {
            std::printf("%s\n", canary::to_json(canary::run(CS_SOURCE_ROOT)).c_str());
            return 0;
        } catch (const std::exception& e) {
            spdlog::error("--canary: {}", e.what());
            return 1;
        }
    }
    if (argc < 2) {
        spdlog::error("usage: aero_run <scene.json> [--frames N] [--output DIR] [--tets] [--quiet] [--stop-speed V] [--check] "
                      "[--profile s7|legacy] [--set section.key=value ...] [--api-counts] | --canary");
        spdlog::error("  --stop-speed V: end the run (exit 4) after a step whose sheet has a vertex faster than V m/s; a state that is not "
                      "finite always ends it");
        spdlog::error("  --profile s7|legacy (default s7), --set section.key=value: any scene key, applied to the scene before its "
                      "parser (repeatable, in order)");
        return 2;
    }
    cs::RunOptions opt;
    couple::CoupledRunOptions coupled;
    bool check = false, api_counts = false;
    std::vector<char*> rest;   // the options after the scene, without --check (S4's dry run; the rest is parse_run_args's)
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--check") == 0) check = true;
        else if (std::strcmp(argv[i], "--api-counts") == 0) api_counts = true;
        else rest.push_back(argv[i]);
    }
    std::string error;
    if (couple::parse_run_args(static_cast<int>(rest.size()), rest.data(), opt, coupled, error) != 0) {
        spdlog::error("{}", error);
        return 2;
    }
    try {
        const cs::SceneDesc desc = cs::load_scene_desc(argv[1], coupled.overrides);
        if (!desc.air) {
            spdlog::error("{}: the scene has no \"air\" section; an uncoupled scene runs under cs_run", argv[1]);
            return 2;
        }
        if (check) return check_scene(argv[1], desc, coupled);
        std::unique_ptr<s7::ApiCounter> counter;
        if (api_counts) {   // S7 4.5: the counts of each coupled step into the ledger's api_* columns
            counter = std::make_unique<s7::ApiCounter>();
            coupled.step_end_hook = [&counter](couple::LedgerRow& row) {
                const s7::ApiCounts c = counter->take();
                row.api_launches = c.launches;
                row.api_graph_launches = c.graph_launches;
                row.api_syncs = c.syncs;
                row.api_allocs = c.allocs;
            };
        }
        const int rc = couple::run_coupled(desc, opt, coupled);
        // S7 S3 (CS_PCG_CROSSCHECK=1): the in-process crosscheck's summary over the run's solves; "" without the variable
        if (const std::string xs = cs::pcg_crosscheck_summary(); !xs.empty()) spdlog::warn("{}", xs);
        return rc;
    } catch (const std::exception& e) {
        spdlog::error("fatal: {}", e.what());
        if (const std::string xs = cs::pcg_crosscheck_summary(); !xs.empty()) spdlog::warn("{}", xs);   // the solves before it
        return 1;
    }
}
