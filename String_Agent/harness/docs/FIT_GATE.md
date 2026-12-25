# Accept a fit and freeze one discretized object

The task configuration selects the route described in the [pipeline](PIPELINE.md) and [transfer gate](TRANSFER_GATE.md). The default for new tasks starts with complete joint 4D evidence, then combines physical initialization and parameter exploration with robot research. Independent identification and physical MANO validation remain available.

## Joint robot search

With `physics_workflow=joint_robot` and `require_mano_physics=false`, use exploratory physics candidates for `manipulation`, `interaction_transfer` or `offline_evaluation`. Hold parameters fixed during each execution. Alternate or jointly search motion and parameters between candidates. Optimize actions against task outcomes and material parameters against observed object responses. Internal forces and task success alone cannot establish the material properties of a sample. Keep poorly observed quantities as sourced assumptions.

Register initial values or candidate parameters as a `mode=physics_fit` candidate. This exploratory definition requires no prior fit policy or separate fitting run. Supply calibration and `target_4d` in `prerequisites`, actual `artifacts` including the mesh, and `physics_model={parameters: file_record, discretization: file_record, model_files: [file_record]}`. The run spec includes `physics_candidate_id`, `physics_version=candidate:<id>`, its `discretization_digest` and the robot-stage receipts.

The runner uses `H4D_PHYSICS_LOCK` and checks actual initial and final usage. The lock records `EXPLORATORY_NOT_FIT_ACCEPTED`. An exploratory robot candidate can be `working`. For `accepted` or `final`, select a frozen version and validate the complete run against it. A pass under different parameters cannot transfer to that version. Evaluate the chosen values with `fit-policy` and `freeze-physics` below. A new video or separate stage is optional. With `fit_datasets=[]`, identification `source_datasets` may reference the target video. An explicit fitting set restricts sources to that set.

Older tasks default to `fit_then_freeze`. Preserve existing valid freezes. Change task configuration using `steer` and recheck dependencies. Reopen explicitly before exploring parameters after a freeze. Preserve the history.

Apply [quality targets](QUALITY_TARGETS.md) for error budgets, review and stopping. One parameter set means the complete effective definition. Use a single selected reference mesh for subsequent MuJoCo interaction. Hold node and element counts, connectivity and discretization fixed. Compare different resolutions before freezing. Nodes can still move and deform.

Accept the [reviewed reference surface](OBJECT_GEOMETRY.md) and its evidence at the fitting boundary. Bind the mapping and solver discretization. Keep geometry fixed for a search. Include the actual surface, mapping and solver mesh in `artifacts` and `model_files`. Check the compiled shape against the object delivered in `target_4d`. An old hash alone cannot verify the compiled object.

## When to proceed

Declare metrics, limits, units and reasons before comparison. Base them on observation accuracy, scale, relevant deformation and numerical error. Cover free-region shape, key dynamic response and sensitivity to numerical changes relative to the error budget. Compare real and simulated movies from the same view. Inspect local failures even when the mean is low. A qualifying candidate can proceed without further loss minimization.

Three checks are essential.

- `finite_stable_dynamics` includes [temporal review](TEMPORAL_QUALITY.md) for artificial chatter.
- `valid_geometry` checks the actual initial surface, dimensions and topology. Improving one width by changing stiffness cannot establish geometric accuracy.
- `valid_boundary` checks input and relative motion, activation, force transmission and release.

Reject large distortions, persistent penetration, wrong boundaries and full-object tracking driven by observations. A lower loss cannot excuse these failures. `FIT_ACCEPTABLE` supports continued engineering work. Report material uniqueness, strict mesh convergence and independent validation separately with their actual status.

During an ideal-fixture fit, impose the supported hand motion only on declared material regions and intervals. Let the remaining object evolve dynamically and remove the local boundary at release. Record grip location, timing, rotation constraints and slip assumptions. The fixture abstracts how fingers create force. Compare object parameters and active contact pairs such as table–object friction when excitation and evidence permit. An ideal fixture cannot identify real gripping ability or hand–object friction. Use the [MANO contact model](MANO_OPTIMIZATION.md#contact-model-and-stage-transition) for subsequent hand manipulation.

## What to freeze

Record `observation_prerequisites` and the corresponding source evidence hashes. Recheck bindings after upstream observation changes.

- **Effective parameters.** One JSON file defines units, mass or density, dimensions, section and rest metrics, material stiffness, damping, friction, contact pairs and priors. Identify unobservable quantities fixed by assumption. Bind constructors, static assets and numerical settings by hash. Keep event initial states, fixture tracks and robot controls separate. Initial states can differ between events without changing rest dimensions, mass or material.
- **Contact scope.** Record both materials and their domain. A table–object or self-contact setting covers that pair. Review every new partner, including human hands and robot pads, and bind its effective settings to the execution version.
- **Discretization.** One `discretization_path` JSON includes `representation`, `node_count`, `element_count`, `mesh_path`, `collision_representation` and `numerics`. At `mesh_path` provide a nonempty reference file with positions and connectivity, such as NPZ or an explicit model asset. Record the actual step size, integrator, solver and related settings. Include auxiliary collision assets and all include dependencies in `model_files`. Define the counts, distinguishing segments from nodes. Hash the mesh and discretization file separately.

After freezing, motion, timing, control gains and grasp candidates may change. Keep object parameters fixed. Record hand friction and solver softness explicitly. Reopen, review, revalidate and publish a new version for a change to physics or numerics. Keep old results bound to their original versions and report success rates separately.

## Commands and file contract

Run from `String_Agent/`.

1. Register `bash harness.sh fit-policy research policy.json` before formal `physics_fit` observation evaluation. Initialization and exploratory robot motion can proceed earlier. The JSON contains current `task_revision`, `rationale` and `metrics`. Each metric has `maximum`, `unit` and `rationale`. A registered policy is immutable.
2. At fit launch, adoption and freezing, supply current calibration and `target_4d` receipts. Bind their hashes in both candidate and acceptance `prerequisites`. Declare permitted `source_datasets`. Register the `mode=physics_fit` candidate with parameter JSON, discretization file, selected reference mesh, model dependencies and acceptance evidence as artifacts.
3. Run `bash harness.sh freeze-physics research freeze.json`. The request contains `task_revision`, a unique `version`, `candidate_id`, `parameters_path`, `discretization_path`, `model_files` as path and role pairs, and `evidence_path`.

The evidence JSON contains `candidate_id`, registered `policy_sha256`, raw file hashes `parameters_sha256`, `discretization_sha256` and `mesh_sha256`, `metrics` with matching names and units, `coverage`, `limitations` and the three required `checks` above. Support each with observations and runs on the selected mesh. Exceeding a metric limit or failing a required check prevents freezing. A lower loss at another resolution cannot qualify this mesh.

Every run spec declares `phase`. See `PHASES` and `FROZEN_PHASES` in [the physics gate](../physics_gate.py). Regular physical tasks require a `workspace` matching its current `task_revision`. A formal `physics_fit` needs a registered policy and an unfrozen model. Except for explicitly bound `joint_robot` explorations, frozen stages require `FIT_ACCEPTABLE` and matching `physics_version` and `discretization_digest` from the freeze record. See [offline evaluation](../../../String_World/harness/adapters/README.md#integration-and-stages) for the scope of prescribed motion. Reassess older parameter-only freezes with the selected mesh.

[Solver self-evolution](../../../String_World/harness/self_evolution/GUIDE.md) uses `solver_regression` with dedicated validators for the prescribed string benchmark and `film-chains` exercise. The string benchmark checks the selected integrator against two plucks. The film exercise checks the declared chain equations. Neither qualifies an object fit or robot task.

Use `infrastructure` for environment probes and `observation` for read-only source processing. Run contact dynamics through the applicable physical stage and runner. Register `physics_version` and `discretization_digest` for `mano_replay`, `manipulation` and `interaction_transfer` candidates. Adoption rechecks the active model and mesh.

## Worker readback

```python
from harness.physics_gate import load_frozen_parameters, load_frozen_discretization, record_physics_usage

physics = load_frozen_parameters()
mesh = load_frozen_discretization()
# Load mesh["mesh_path"] without resampling. Build the model from physics.
# Read the compiled object's node and element counts and actual numerics into mesh.
# Check reference positions and connectivity. Scene nbody counts all bodies.
record_physics_usage(physics, "initial", mesh)
# Integrate. Nodes may move while parameters, topology and discretization stay fixed.
record_physics_usage(physics, "final", mesh)
```

Pass the complete effective definitions including overrides. The runner checks parameter, mesh and dependency hashes before and after, current task and freeze status during execution, and initial and final usage declarations. The adapter must read and verify the compiled object. This cooperative research interface cannot inspect all internal Python state or isolate malicious code.

## Reopen a fit

Run `bash harness.sh reopen-physics research --reason 'model issue and supporting evidence'` to archive the prior version, clear the active freeze and policy, increment the revision and invalidate the old final result. Review and refit the affected scope, then activate one new version. If only a previously unused hand contact is new and the object and fitting conditions are unchanged, reuse checked evidence and bind it again to the current revision and freeze. Any steering that changes revision requires a freeze review and updated experiment specs.
