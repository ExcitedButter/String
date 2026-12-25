#pragma once
// Parsed, validated, defaults-filled configuration (doc/al-ipc-implementation-spec.md §5.3).
// Host-only, Eigen types; the device side never sees these structs.
#include <Eigen/Core>
#include <nlohmann/json_fwd.hpp>
#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace cs {

using Vec3 = Eigen::Vector3d;

struct SimulationDesc {
    double dt = 0.01;
    int frames = 100;
    Vec3 gravity = Vec3(0, -9.81, 0);
    std::string output_dir = "output/run";
    bool save_bgeo = true;
    int save_every = 1;
};

struct StallDesc {
    int iters = 50;
    double alpha = 1e-4;
    double mu_factor = 2.0;
    double d_hat_factor = 0.5;
    int max_adaptations = 10;
};

struct CcdDesc {
    double s = 0.1;                     // ACCD early-stop ratio
    int max_iter = 100;                 // ACCD iteration cap
    bool float_screen = false;          // certified float pre-filter (§12.4, off)
    double rebuild_quality_ratio = 1.5; // tree quality trigger for an extra rebuild
};

struct FrictionDesc {
    bool enable = true;
    double eps_v = 1e-3;                // m/s, IPC smoothing velocity
    std::string normal_force = "paper"; // "paper" (MS §13) | "lambda"
};

struct ContactDesc {
    bool enable = true;
    double d_hat = 1e-3;                // contact offset δ̂ (m)
    double epsilon = 1e-3;              // termination ε (MS §15)
    int K_min = 2;
    int max_outer_iters = 500;
    double decay_factor = 0.9;          // Γ
    double decay_remove_threshold = 0.01; // γ_min
    std::string mu_mode = "diag_max";   // "diag_max" | "fixed"
    double mu_scale = 0.1;              // C_μ
    std::optional<double> mu_fixed;     // kg, when mu_mode == "fixed"
    double alpha_lower_bound = 1e-6;
    double toi_tie_tolerance = 1e-6;
    StallDesc stall;
    CcdDesc ccd;
    std::string inversion_free = "auto"; // "auto" | "on" | "off"
    bool self_collision_default = true;
    bool exclude_one_ring_pairs = false;
    bool drop_parallel_edge_pairs = false;
    std::string toi_filter_domain = "paper"; // "paper" (new hits) | "all"
    FrictionDesc friction;
};

struct LineSearchDesc {
    int max_halvings = 30;
    double energy_tolerance = 1e-12;
    bool batched = true;   // IS §12.3 item 10: r, r/2, r/4 evaluated in one pass on small systems
};

struct NewtonDesc {
    int inner_max_iters = 8;
    LineSearchDesc line_search;
    double early_accept_velocity_tol = 0.0; // 0 = off
    // C-IPC-style Newton tolerance (m/s, 0 = off): an accepted full step ends the inner loop
    // only when the RMS increment velocity of the free vertices is below it (MS §7).
    double increment_velocity_tol = 0.0;
};

struct LinearSolverDesc {
    std::string type = "pcg";
    std::string preconditioner = "block_jacobi";
    double rel_tol = 1e-4;
    int max_iters = 2000;
    int check_interval = 8;                  // PCG iterations per captured graph replay (IS §6.6)
    bool graph = true;                       // false = plain launch loop with host reductions
    bool fused = true;                       // IS §12.3 item 14: one cooperative kernel per solve on small systems
    int fused_max_rows = 65536;
};

// The three cloth models are membranes (math spec §3.5); their integer values continue the tet
// models' so the device enum fem::Model matches by construction.
enum class MaterialModel { SNH, NH, COR, ClothStVK, ClothCOR, ClothSNH };
inline bool is_cloth_model(MaterialModel m) { return m >= MaterialModel::ClothStVK; }

struct MaterialDesc {
    std::string name;
    MaterialModel model = MaterialModel::SNH;
    double E = 1e6;
    double nu = 0.3;
    double density = 1000.0;
    bool snh_lambda_reparam = true;
    // Cloth only (MS §3.5, §3.7): membrane shear modulus (given directly as [Z25]'s mu_mem, or
    // derived from E and nu when absent), shell thickness, bending stiffness, bending Hessian.
    std::optional<double> mu_mem;
    double thickness = 1e-3;
    double k_bend = 0.0;
    std::string bending_hessian = "gauss_newton";
    // Derived Lamé parameters (filled by the parser): mu_L, lambda_L, and for SNH the
    // reparameterized lambda_hat and alpha_hat (MS §3.2).
    double mu_lame = 0.0;
    double lambda_lame = 0.0;
    double lambda_hat = 0.0;
    double alpha_hat = 1.0;
};

struct MotionDesc {
    enum class Type { None, Rotation, Translation, Scale, Keyframes };
    Type type = Type::None;
    Vec3 axis = Vec3(0, 1, 0);
    std::optional<Vec3> center;         // none = centroid of the selected vertices at capture
    double deg_per_second = 0.0;
    Vec3 velocity = Vec3::Zero();
    double rate = 0.0;                  // scale rate per second
    int start_frame = 0;
    int end_frame = -1;                 // -1 = never stop
    // S3 §3.4 (P1): the window in seconds instead of frames (never both on one motion), for the
    // coupled runner; only the time-based path (Scene::evaluate_targets_at) evaluates it. Unset
    // start_time = 0, unset end_time = never stop.
    std::optional<double> start_time;
    std::optional<double> end_time;
    std::string keyframe_file;          // .npy [frames x n x 3] for Keyframes
    int substeps = 1;                   // keyframe playback: solver steps per keyframe
};

struct SelectionDesc {
    enum class Mode { All, Indices, Bbox };
    Mode mode = Mode::All;
    std::vector<int> indices;
    Vec3 bbox_min = Vec3::Zero();       // fractions of the placed bounding box
    Vec3 bbox_max = Vec3::Ones();
};

struct DirichletDesc {
    SelectionDesc select;
    MotionDesc motion;
    // IS §5.x: >= 0 makes this a held free region, projected onto its motion's targets until
    // that frame and an ordinary free part of the body from it on (the C-IPC card release).
    int release_frame = -1;
    // S3 §3.4 (P1): the release in seconds instead (never both): a held free region, held while the
    // end t_end of a step is <= release_time (up to a relative 1e-9); only the time-based path
    // (Scene::held_mask_at) evaluates it, and a scene that gives one runs on that path.
    std::optional<double> release_time;
};

struct PlacementDesc {
    bool move_to_origin = false;
    Vec3 scale = Vec3::Ones();
    Vec3 rotation_deg = Vec3::Zero();   // Euler XYZ, degrees
    Vec3 translation = Vec3::Zero();
};

// One range of a cloth body's faces whose mass is scaled (BodyDesc::mass_scale, S5 Task 2): faces [first, first + count) of the body's
// own face order, their mass times `factor`.
struct MassScaleRange {
    int first = 0;
    int count = 0;
    double factor = 1.0;
    bool operator==(const MassScaleRange& o) const { return first == o.first && count == o.count && factor == o.factor; }
};

struct BodyDesc {
    std::string name;
    std::string type = "tet";           // "tet" | "cloth" (a triangle mesh, MS §3.5)
    std::string file;                   // resolved to an absolute path by the parser
    std::string material;
    PlacementDesc placement;
    Vec3 initial_velocity = Vec3::Zero();
    double thickness = 0.0;
    double friction = 0.0;
    std::optional<bool> self_collision; // none = contact.self_collision_default
    std::vector<DirichletDesc> dirichlet;
    int collision_group = -1;
    // The triangles the air couples to (S4 Task 7; S3 §5's "air_triangles", a cloth body's only): [first, count] ranges of the
    // body's own faces in its mesh file's order, disjoint; empty = every triangle. The shell keeps every triangle; only the
    // coupled runner reads it (Scene::cloth_triangle_air_mask). build_scene checks the ranges against the mesh.
    std::vector<std::array<int, 2>> air_triangles;
    // The "paper clip" (S5 Task 2; a cloth body's only): [first, count, factor] ranges of the body's own faces in its mesh file's order,
    // disjoint, factor > 0; empty = factor 1 everywhere. A triangle's mass, and with it the three lumped vertex masses it adds to (a
    // third of density x thickness x area x factor each), is scaled by its factor, and so is the areal density density x thickness x
    // factor that the coupling's wall mass sees (Scene::cloth_triangle_areal_density): one factor for the shell's inertia and the
    // coupling's beta. Only the mass: stiffness, thickness, contact and the air's geometry are the material's. build_scene checks the
    // ranges against the mesh.
    std::vector<MassScaleRange> mass_scale;
};

struct ColliderDesc {
    std::string name;
    std::string type = "tri";
    std::string file;
    PlacementDesc placement;
    double thickness = 0.0;
    double friction = 0.0;
    MotionDesc motion;                  // None = static collider
};

struct PlaneDesc {
    Vec3 point = Vec3::Zero();
    Vec3 normal = Vec3(0, 1, 0);
    double friction = 0.0;
};

// Analytic sphere collider (math spec §4.1 PS, §12.3). inverted = the bodies live inside it.
// radius_keyframes are (time in seconds, radius) pairs, piecewise linear, held after the last;
// empty means the constant `radius`.
struct SphereDesc {
    Vec3 center = Vec3::Zero();
    double radius = 1.0;
    bool inverted = false;
    double friction = 0.0;
    std::vector<std::pair<double, double>> radius_keyframes;
};

struct ContactTableDesc {
    std::vector<std::pair<std::string, std::string>> exclude;
    struct Friction { std::string a, b; double mu; };
    std::vector<Friction> friction;
};

struct LoggingDesc {
    std::string level = "info";
    std::string stats_csv = "stats.csv";
    bool timing = true;
    bool debug_check_penetration = false;
};

// The coupled step's settings (S3 §5, P11; CM §5.8, §8), read by the driver couple::AeroSimulator (src/couple). Present
// only when the scene has a "coupling" section; an uncoupled run never reads it.
struct CouplingBetaDesc {
    std::string rule = "sheet_mass";   // "sheet_mass" (R0) | "scaled" (R1) | "sum" (R2) | "geometric" (R3) | "contact_aware" (R4)
    double alpha = 1.0;                // R1's factor
};

struct CouplingDesc {
    double h0 = 4.9e-5;                // s: the cap on every coupled step
    CouplingBetaDesc beta;
    double tau_min = 1e-3;             // |tau_f| is clamped below at it wherever tau or beta divides (CM §8.1)
    double eps_r = 1e-2;               // the stop test (CM §5.2): r_p and r_d <= eps_a + eps_r dv
    double eps_a = 1e-6;               // m/s
    int k_max = 8;                     // the cap on regular sweeps; 0 is the staggered scheme
    int min_sweeps = 1;                // regular sweeps before the stop test may end a step; 0 only with k_max 0
    std::string snapshot = "when_needed";   // "always" | "when_needed" | "never" (S3 §4.6, the redo)
    int n_redo = 3;                    // redos per step at most
    double c_s = 2.0;                  // the a-priori step's safety factor (CM §9.1)
    int probe_stride = 20;             // steps between added-mass probes
    bool resolve_warm = true;          // Stepper::set_resolve_warm
    bool resolve_from_iterate = false; // Stepper::set_resolve_from_iterate
    std::string ledger_csv = "ledger.csv";  // the per-step ledger (S3 §4.7)
};

// S7 section 9.3: the coupled runner's acceleration settings as the scene gives them. Every key is optional; the profile's defaults
// (aero_run's s7, cs_run's legacy, S7 section 3.6) fill the rest in cs::resolve_acceleration (scene/acceleration.h). Phase 1 knows
// the keys below up to cg, phase 2 the later ones as its tasks add them; a key of a later task is an unknown key until its task adds
// it. Present only when the scene (or aero_run's --set or --profile) has an "acceleration" section; absent from every committed config.
struct AccelerationDesc {                     // S7 section 9.3 as given; every key optional, resolved by resolve_acceleration
    std::optional<std::string> profile;       // "s7" | "legacy"
    std::optional<std::string> step_policy;   // "cfl" | "legacy" | "h0"
    std::optional<double> overshoot;          // f_o > 0
    std::optional<double> cfl;                // C in (0, 1]
    std::optional<int> substeps;              // N_sub; 1 (phase 3b's window is not built)
    std::optional<bool> air_cg_graph;         // S7 A4: the air's CG as a captured graph with the stop on the device (S7 plan Task 7)
    std::optional<bool> newton_on_device;     // S7 S2: the Newton step's decisions on the device (S7 plan Task 14)
    std::optional<std::string> cg;            // S7 S3: "pipelined" | "classic", the fused PCG's kernel (S7 plan Task 15)
    std::optional<std::string> sweep_start;   // S7 section 7.1: "iterate" | "cold" (refused otherwise: "expected \"iterate\" or
                                              // \"cold\""), where a later shell solve of a step starts (S7 phase-2 plan Task 1)
    std::optional<double> relax;      // the consensus's over-relaxation alpha, in (0, 2) (section 7.4: Eckstein-Bertsekas's range)
    std::optional<int> anderson;      // Anderson acceleration's memory m, 0 (off) to 3 (section 7.4; S7 phase-2 plan Task 2)
    std::optional<double> probe_tol;  // S7 7.5: the probe's solves' relative tolerance, in (0, 1e-2] (S7 phase 2 Task 5)
    std::optional<bool> probe_stream; // S7 7.5's measured option: the probe on the air's own stream beside sweep 0's shell solve (Task 5b)
    // S7 7.3 (S7 phase 2 Task 3): robin_tol, the Robin solves' relative tolerance, the string "adaptive" (the per-sweep rule: robin_tol_rule)
    // or a number in (0, 1e-2] (robin_tol_value; at most one of the two is set); robin_warm, the Robin solves and the commit warm-started
    std::optional<std::string> robin_tol_rule;
    std::optional<double> robin_tol_value;
    std::optional<bool> robin_warm;
    // S7 7.3 (iii) (S7 phase 2 Task 4): the air's multigrid preconditioner, mg_level_iters an integer >= 1 (the red-black pairs a level),
    // mg_cycle "V" ("W" refused: Task 4's ruling, the W-cycle not symmetric on the composite grid), mg_coarsest_iters an even integer
    // >= 2 (the coarsest level's sweeps)
    std::optional<int> mg_level_iters;
    std::optional<std::string> mg_cycle;
    std::optional<int> mg_coarsest_iters;
    // S7 7.2 (S7 phase 2 Task 7, P2-RA15): the shell's PCG preconditioner, "auto" | "block_jacobi" | "factor" (refused otherwise: "expected
    // \"auto\", \"block_jacobi\" or \"factor\""); resolved by resolve_acceleration ("auto" through kShellFactorAdopted)
    std::optional<std::string> shell_preconditioner;
};

// The air of a coupled scene (S3 §5, P11): S2's box scene (src/air/README.md, "The box scene"), which the coupled runner hands to
// the air facade as JSON text (air::SceneDesc::json_text), the shell's cloth bodies being its sheet (no "scene.box.sheets").
// Present only when the scene has an "air" section; an uncoupled run never reads it.
struct AirDesc {
    std::string json_text;    // the box scene's JSON ("driver", "scene" with "test": "box", "simulator"), as nlohmann's dump()
    std::string scene_file;   // the file it was read from ("air": {"scene": path}), absolute; empty for an inline object
};

struct SceneDesc {
    SimulationDesc simulation;
    ContactDesc contact;
    NewtonDesc newton;
    LinearSolverDesc linear_solver;
    std::map<std::string, MaterialDesc> materials;
    std::vector<BodyDesc> bodies;
    std::vector<ColliderDesc> colliders;
    std::vector<PlaneDesc> planes;
    std::vector<SphereDesc> spheres;
    ContactTableDesc contact_table;
    LoggingDesc logging;
    std::optional<CouplingDesc> coupling;   // S3 §5: present when the scene has a "coupling" section
    std::optional<AirDesc> air;             // S3 §5: present when the scene has an "air" section (the coupled runner's)
    std::optional<AccelerationDesc> acceleration;   // S7 section 9.3: present when the scene (or --set) has an "acceleration" section
    std::string base_dir;               // directory relative asset paths are resolved against
};

// Parse and validate. Unknown keys are errors. Relative "file" entries are resolved against
// `base_dir` first, then against CS_ASSET_PATH. Throws std::runtime_error with a path-like
// message ("bodies[1].material: unknown material 'x'").
SceneDesc parse_scene_desc(const nlohmann::json& j, const std::string& base_dir);

// Convenience: read the file, derive base_dir from it.
SceneDesc load_scene_desc(const std::string& json_path);

// The same, with `overrides` (aero_run's --set and --profile, S7 D8) applied to the file's JSON before the strict parser: each
// "dotted.key" = value, the value read as JSON when it parses as such (a number, true, false, null, an array, an object), else as a
// string; the dotted key's objects created where absent; a key under "air." first inlines an air section given as {"scene": path}
// (the key "air.scene" with a string value replaces the path instead). An unknown key or a value of the wrong type is refused by
// the parser, with its message; a key that descends into a value that is not an object, with "--set <key>: '<name>' is not an
// object". The air's own keys are checked by the air facade's strict parser when the coupled runner builds it.
SceneDesc load_scene_desc(const std::string& json_path, const std::vector<std::pair<std::string, std::string>>& overrides);

// The fully resolved configuration (all defaults filled), for the run's resolved_config.json; the acceleration section, when the
// scene has one, as given (the coupled runner writes the resolved block over it: cs::acceleration_to_json, scene/acceleration.h).
nlohmann::json scene_desc_to_json(const SceneDesc& desc);

}  // namespace cs
