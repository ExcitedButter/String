#pragma once
// The headless coupled runner (S3 §3.6, P7, P11): aero_run's, and cs_run's for a scene with an "air" section. It builds
// AeroSimulator over FacadeAir from the scene's air (cs::SceneDesc::air, S2's box scene) and runs simulation.frames output
// frames of simulation.dt each. The frame loop owns the clock: it steps the driver until the frame's end, AeroSimulator::step
// (t_stop) capping the coupled step (the step policy's h: S7 section 5's fixed CFL step under the s7 profile, S3 §4.2 step 1's
// rule under legacy) so that the frame's last step lands on its end. Into
// simulation.output_dir (a relative one below the project's output directory, as cs_run) it writes:
//   resolved_config.json   the scene as parsed (cs::scene_desc_to_json; the air's box scene inline), with the acceleration
//                          settings in force as its "acceleration" block (S7 section 9.3: cs::acceleration_to_json, the
//                          superseded keys and the --set overrides as its comment keys _superseded and _overrides, so that the
//                          file re-parses as a scene)
//   <logging.stats_csv>    the shell's 34-column statistics, one row per coupled step, summed over the solves of the step's
//                          committed attempt (AeroSimulator::shell_stats(); a redone step's discarded attempts are in the ledger's
//                          total_ms only)
//   <coupling.ledger_csv>  the coupled step's ledger (S3 §4.7), one row per coupled step
//   surface_<n>.bgeo       the scene's surface after frame n, n = 0 the initial state (cs_run's writer and save_bgeo, save_every)
//   tets_<n>.bgeo          with RunOptions::export_tets, as cs_run
//   fluid<NNNN>.airdump    the air's grid after frame NNNN in the box scene's dump_format, every scene.dump_stride frames (the
//                          air's key: default 1, 0 for none), named as air_run names them
//   air_ledger.csv         the air's own ledger, a row per coupled step (air::Air::ledger_row), when its scene.box.ledger is true
//   sheet.csv              the sheet after every coupled step, and before the first in a row of step -1: step (the ledger's), t (the
//                          step's end), h, the centre of mass x_c, y_c, z_c and its velocity vx_c, vy_c, vz_c over the free
//                          vertices (Scene::mass, the lumped masses), speed_max (the largest |v_i| over them, m/s) and finite (1 when
//                          every position and velocity of a free vertex is finite); x and v are the committed x^{n+1}, v^{n+1}
// RunOptions as cs_run's (frames, output_dir, export_surfaces, export_tets, quiet, on_step after every frame); CoupledRunOptions
// aero_run's own. Returns 0, or kRunStopped when the run was stopped (stops_run: the sheet's state is not finite, whatever
// CoupledRunOptions::stop_speed is, or its largest speed exceeds stop_speed; the outputs then end with the step that tripped it,
// and the last frame's surface and dump are the last complete frame's), or kCflStop when a step of the fixed step's policy measured
// a CFL number above 1 (S7 section 5.4: the step's rows written and flushed, its message logged, the run ended before the next
// step); the run's end (and a kCflStop) logs section 5.4's monitors (AeroSimulator::monitors()); throws std::invalid_argument for a
// scene without "air"; the box scene's errors, when the air facade is built from it, with "air: " in front of the facade's message
// (std::invalid_argument as the facade's, std::runtime_error for the others: Cirrus's, nlohmann's); and whatever the air, the
// shell or the driver throw during the run (a failed step is logged with its frame first).
#include "couple/air_model.h"
#include "couple/ledger.h"
#include "scene/acceleration.h"
#include "scene/scene_desc.h"
#include "solver/run.h"
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace couple {

struct CoupledRunOptions {
    // m/s; > 0: end the run after the first coupled step whose sheet has a free vertex faster than this (a diverging coupling,
    // e.g. the staggered scheme above an added-mass ratio of about 0.9: S3 §7 test 9); 0: no speed limit. A position or velocity
    // that is not finite ends the run after the step whatever this is (S3 final review: the speed that is a blow-up is the
    // scene's choice, a NaN is none). aero_run --stop-speed V.
    double stop_speed = 0.0;
    // S7 section 3.6: the runner's profile, which a scene's acceleration.profile (or aero_run's --profile, which sets it) overrides:
    // s7 is aero_run's default; cs_run passes Legacy (a coupled scene under cs_run keeps 83a5db6's meaning of every key)
    cs::Profile profile = cs::Profile::S7;
    // S7 D8: aero_run's --profile and --set as given, in order ("acceleration.profile" for --profile), which the caller has applied
    // to the scene (cs::load_scene_desc's overload); the runner only reports them, in its banner and resolved_config.json
    std::vector<std::pair<std::string, std::string>> overrides;
    std::function<void(LedgerRow&)> step_end_hook;   // e.g. aero_run --api-counts's counter
    // test-only: the run's air, built from the scene's air section's JSON text (FacadeAir from the scene's air section when empty)
    std::function<std::unique_ptr<AirModel>(const std::string& air_json)> make_air;
};

constexpr int kRunStopped = 4;   // run_coupled's value for a stopped run (stops_run; aero_run's exit code)
constexpr int kCflStop = 6;      // run_coupled's value when the fixed step's CFL assumption failed (S7 5.4; aero_run's exit code)

int run_coupled(const cs::SceneDesc& desc, const cs::RunOptions& options, const CoupledRunOptions& coupled = {});

// sheet.csv's record of the sheet's committed state: the centre of mass and its velocity over the free vertices (the lumped
// masses), the largest vertex speed among them (a speed that is not finite is left out of it) and whether every position and
// velocity among them is finite
struct SheetRecord {
    double x[3] = {0, 0, 0}, v[3] = {0, 0, 0};
    double speed_max = 0.0;
    bool finite = true;
};

// the record of the first n_free vertices: x and v 3 doubles per vertex (a column-major 3 x n matrix, as Eigen::Matrix3Xd holds
// it), mass one per vertex
SheetRecord sheet_record(const double* x, const double* v, const double* mass, int n_free);

// the runner's stop rule: true when the record is not finite (whatever stop_speed is), or stop_speed > 0 and the record's largest
// speed exceeds it
bool stops_run(const SheetRecord& s, double stop_speed);

// aero_run's options after the scene (app/aero_run/main.cpp): --frames N, --output DIR, --tets, --quiet, --stop-speed V (m/s;
// the whole argument a number > 0), --profile s7|legacy, --set <section.key>=<value> (repeatable, in order: S7 D8; both appended
// to CoupledRunOptions::overrides, --profile P as acceleration.profile=P). Returns 0, or 2 with the reason in error for an unknown
// argument (a flag without its value among them, except --set, whose missing argument is named), a stop speed that is not a number > 0,
// a profile other than s7 and legacy, a --set without a key and its "=", a --set key with a '_'-prefixed (comment) name or the value null.
int parse_run_args(int argc, const char* const* argv, cs::RunOptions& options, CoupledRunOptions& coupled, std::string& error);

}  // namespace couple
