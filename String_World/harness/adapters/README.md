# Solver adapters

Adapters translate inputs or observations at an engine boundary. They keep
model assumptions and timing explicit. [Robot decision logic](../../../String_Agent/README.md)
and [renderers](../../../Rendering/README.md) have separate owners.

| Module | Scope |
| --- | --- |
| [surface_replay.py](surface_replay.py) | Read every recorded mesh, pose and frame with zero solver steps |
| [mujoco_observer.py](mujoco_observer.py) | Read native contacts, integration state and isolated-body response |
| [mujoco_wasm.py](mujoco_wasm.py) | Install and validate the versioned MuJoCo package used by the humanoid control runner |
| [al_contact.py](al_contact.py) | Drive the external soft-body solver using prescribed collision surfaces |

## Offline soft-body backend

The `al_contact` adapter runs an external C++/CUDA solver on prescribed MANO or robot collision surfaces. It exports a deformable trajectory for a MuJoCo visual skin. With `robot_feedback=false`, reactions from the deformable body cannot change robot motion. Playback only displays the surface. The adapter leaves the MuJoCo core untouched.

## Integration and stages

Keep the calibration and joint 4D stages. Before fitting, select the soft-body backend, material law and discretization. Freeze the same reference geometry and actual numerical definition afterward. A MuJoCo fit needs review before its values can be used with another constitutive law. After freezing, a backend change requires explicit revalidation and a new freeze. The [joint robot search](../../../String_Agent/harness/docs/FIT_GATE.md#joint-robot-search) also permits exploratory offline windows with an explicitly bound physics candidate. Their scope excludes finite-drive robot acceptance.

- `physics_fit` and `physics_validation` retain the joint 4D and fitting dataset gates.
- `offline_evaluation` requires current frozen physics or an explicit `joint_robot` candidate, the same discretization and accepted calibration and joint 4D. Declare `execution_mode=offline_prescribed_motion`, `claim_scope=prescribed_motion_softbody` and `actor_kind` of `mano` or `robot`. The latter also needs `robot_setup`. This phase has no accepted or final candidate mode. Full robot or finite-drive MANO acceptance requires its own execution.
- Reserve `infrastructure` for synthetic interface and numerical tests.

The first implementation supports one cloth or tetrahedral body, multiple triangular collision surfaces and static analytic obstacles. During manipulation, the deformable body must have no Dirichlet constraints. Use `boundary_mode=ideal_gripper_fit` only for fitting, object validation and synthetic infrastructure tests. Remove directly prescribed object vertex motion before manipulation.

## Build

Run these shell commands from the repository root.

Obtain a clean checkout of `ZiXuanVickyLu/sharpa_hand_demo` separately. The validated baseline is `442f7ef`. Exclude assets from earlier object tasks. Check for NVIDIA CUDA, GCC 11 or newer with floating-point `charconv` support and CMake 3.24 or newer. CPU tools can prepare scenes, run forward kinematics and read replays. Native soft-body integration needs a GPU.

```bash
# Example compiler modules on Great Lakes. Use the equivalent tools on your host.
module load gcc/11.2.0 cuda/12.8.2 cmake/3.26.3
bash String_World/harness/adapters/build_al_contact.sh /external/clean_solver /external/al_build
```

Keep source, dependencies, binaries and build records outside the checkout. The script prepares an isolated copy in `build/source`, applies two GCC template compatibility fixes and an explicit, optional native telemetry patch. Material, precision and solver algorithms remain unchanged. The build manifest binds patch and observer sources. A CMake project include adds `h4d_al_describe`. It uses the native parser and `build_scene` to export indices, reference vertices, faces and resolved parameters without constructing a dynamics `Stepper`. Find the binaries in `build/cmake`.

The recorded build used GCC 11.2 and CUDA 12.8. The baseline `cuda-api-wrappers` dependency had an event name conflict with CUDA 13.1. Match architecture to the target GPU. Check CUDA and C++ runtime compatibility when moving builds and preserve `build_manifest`. The build script does not allocate a GPU or choose a server.

## Input

A worker request has this form.

```json
{
  "execution_mode": "offline_prescribed_motion",
  "object_model_manifest": "/task/object.json",
  "motion_manifest": "/task/motion.json",
  "solver_binary": "/external/al_build/cmake/cs_run",
  "describe_binary": "/external/al_build/cmake/h4d_al_describe",
  "evaluation_window_s": [12.0, 18.0],
  "output_stride": 5,
  "wall_timeout_s": 600,
  "stall_timeout_s": 120,
  "max_array_bytes": 536870912
}
```

In `object.json` supply `backend=al_contact`, `length_unit=m`, a nonempty `world_frame`, `solver_scene_path`, `reference_mesh_path` and `roles={name:{entity, rgba?}}` for every native body or collider. Review the mapping between reference surface and solver tetrahedra or shell during reconstruction. Recording both files establishes their identities only.

In `motion.json` supply the same SI world frame, `time_origin_s`, `sample_dt_s`, `actors` and motion provenance. Bind each actor by native collider name.

| Representation | NPY shape | Coordinates |
| --- | --- | --- |
| `rigid_transforms` | `[T,4,4]` | Right-handed rigid transforms from placed reference vertices in the native scene to world coordinates |
| `world_vertices` | `[T,V,3]` | World positions in the same vertex order, suitable for MANO surfaces |

The uniform sampling interval must be an integer multiple of solver `dt`. Start at `time_origin_s` and cover the simulation prefix and end. Native linear interpolation of world vertices approximates rotations by chords. Check speed and clearance or sample more frequently. Supply the complete motion.

`String_World.harness.adapters.offline_motion.export_mujoco_motion` uses forward kinematics on private `MjData` to export body transforms relative to the reference pose. It neither steps nor modifies online state. Verify registration between collision surfaces and body frames at `reference_qpos` first. Check IK, limits, self-collision and action intent separately.

## Execution and outputs

In the experiment spec set `argv` to `[python, -B, -m, String_World.harness.adapters.al_contact, /task/request.json]` using the actual executable. Register the phase, physics version, discretization digest, files for inputs, code and binaries, and expected outputs. Run through the harness.

```bash
bash String_Agent/harness.sh run /task/experiment.json /task/new_run
```

Require at least `status=PASS`, `claim_scope=prescribed_motion_softbody` and `robot_feedback=false` in `result.json`, plus `replay_manifest.json` and `trajectory/vertices.npy`. Set `progress_file=progress.json` and express `min_progress_step` in actual integration steps. The worker reads complete new CSV rows for progress. It detects failed exits, missing or nonfinite values, iteration limits and prescribed-only collisions. Worker and solver share a process group for runner shutdown.

The native description and `resolved_config` determine `effective_parameters` and `effective_discretization`. Frozen runs call the physics usage hooks at the beginning and end. Check asset hashes before and after. An intact trajectory yields `numerical_trajectory_valid=true` and `task_success=not_assessed`. Evaluate events, contact, release, jitter and geometry separately.

The external run directory contains `prepared/scene.json`, `prepared/native_scene.json`, `input_manifest.json`, `effective_parameters.json`, `effective_discretization.json`, native logs and statistics, `trajectory/{vertices,faces,times,face_body}.npy`, `replay_manifest.json` and `result.json`. Estimate prefix array sizes against the storage budget. Generate video and advanced diagnostics on demand. After a verified bundle, duplicate native `x_N.npy` files are removed by default. Preserve failure evidence.

## Initial state and replay

This implementation reruns the full prefix from the same native initial scene to the end of the evaluation interval. `evaluation_window` may cover a later section alone. `simulated_window` and elapsed cost include the prefix. An `x/v` restart loses contact history. Exact continuation requires an independently checked warm checkpoint.

```bash
MUJOCO_GL=egl python -B -m Rendering.harness.replay.offline_contact /task/new_run/replay_manifest.json /task/replay.mp4
```

The default front, side and top views are illustrative. Use `--cameras` to supply lookat, distance, azimuth and elevation. The playback model has `nq=nv=nflex=0`. It updates a visual skin without `mj_step`. The resulting movie displays the offline trajectory.

## Contact loads and diagnostics

The build script applies the registered `telemetry.patch` to the isolated checkout. Keep active experiment drafts separate from the registered source. Set `contact_stride` in solver steps, `max_contacts_per_frame` (default 4,096) and `max_contact_bytes` (default 64 MiB) to sample inside the evaluation window. Contact export is disabled by default. Existing CSV statistics are still read incrementally.

A missing hook, budget overrun or incompatible solver state yields `unavailable`. Preserve complete packets at other instants and mark partial windows with the missing indices. Neither absent samples nor partial coverage imply zero load.

At each sampled step the native hook saves the last subproblem's gradient scalars, linearized normals, original lambda and corresponding mu in independent GPU buffers before updating multipliers. Read them together before `k_finish` overwrites previous positions. Provide loads only when the subproblem positions are numerically equivalent to the accepted state. Python converts `-gradient(E_incremental)/dt^2` to newtons. Lambda and AL mu retain their native meanings. Use the actual lagged friction snapshot for that step. Keep the numerical normal and tangential basis from the evaluation, identify `evaluation_stage` and preserve earlier accepted-state gradient semantics. Without convergence, avoid claims of exact momentum balance. These are simulated loads.

Expand force pairs at actual node positions. The packet's `position_on_a_world_m` and `position_on_b_world_m` preserve both endpoints across a finite gap. `contact_distribution` computes separate spatial moments. Normal and friction rows represent contributions. Row count can differ from the number of contacts. Preserve stable global vertex IDs, primitive kinds, identifiers, time, units and `world_frame`. Analytic sphere load positions remain unverified and return `unavailable`. Pressure and stress require the appropriate area and stress hooks.

Find raw records and packets under `contacts/` as `contact_<step>.json`, `packet_<step>.json` and `index.json`. `diagnostics.json` preserves extrema, times, source CSV paths, bounded summaries and packet references. The runner returns `result.json`'s `diagnostic_summary` up to 8,192 bytes. Context can expose this same summary on resume or diagnosis. Preserve available diagnostics on failure. Use the summary to locate packets before querying individual quantities.

Alpha is the accepted fraction of the outer step, beta is the native remaining fraction and mu is a scaled AL penalty. The CSV exposes PCG iteration counts. Missing PCG residuals stay `unavailable`. Small tests cover unit conversion, discrete moments, friction direction and equal trajectories with export enabled and disabled. Bidirectional feedback, full warm checkpoints and cross-engine restart remain unavailable.

## Validation

[The offline tests](test_offline_backend.py) use synthetic CLI fixtures for the protocol, faults, frozen parameter checks, private forward kinematics and visual skin. For a native CUDA probe, [offline_contact_probe.py](offline_contact_probe.py) generates a free sheet falling onto a support, the support moving away and the sheet falling to the table. Execute it through the runner and record device, revision, duration and results.

The 2026-10-06 probe used revision `442f7efb9c946c6c4d825b9fd9963e5efe6d71a8`, the two compatibility fixes, GCC 11.2, CUDA 12.8, double precision and an H200 (`compute_90`). Three free cloth vertices and three moving support vertices ran for 100 steps of 0.005 s, covering 0.5 s with 101 states. No iteration caps or prescribed-only collisions occurred. The support shifted 0.25 m along x. The sheet separated and ended near x = 0.014 m and z = 0.0023 m. Worker time was about 0.98 s and native mean time about 1.72 ms per step. A MuJoCo 3.3.7 replay encoded 26 frames across the three display views with `nq=nv=nflex=0`. This tiny case gives no performance or task-success estimate for a real object, tetrahedral specimen, bimanual manipulation or complete robot task.
