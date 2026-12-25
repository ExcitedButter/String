# Mechanics queries for agents

For prescribed-motion soft-body simulation and MuJoCo visual replay, see the [offline backend](../../../String_World/harness/adapters/README.md). It provides one-way evaluation. Two-way force coupling and continuing MuJoCo dynamics from an injected external terminal state remain unavailable.

See [contact loads and diagnostics](../../../String_World/harness/adapters/README.md#contact-loads-and-diagnostics) for sampled AL contacts, scaled gradients and summaries. A packet can provide `position_on_a_world_m` and `position_on_b_world_m`. Load queries use the point on the selected side. Without those fields, the original common-point convention applies.

## Capabilities and model requirements

| Interface | Result | Input and scope |
| --- | --- | --- |
| [`utra550_motion`](../robot_arm/README.md#mounting) | Joint ranges, interval speeds and gripper pose differences | Physical joint windings, two rigid transforms and ordered times. Sampled geometry only. |
| [`utra550_reach`](../robot_arm/README.md#reachability) | Check continuous shoulder, wrist and elbow branches | Ordered gripper targets and fixed rigid transforms. Singular cases are unresolved. |
| [`project_landmarks`](../robot_arm/README.md#camera) | Project named landmarks with per-frame camera parameters | Calibrated intrinsics and world transforms. Occlusion is explicit. |
| [`reference_alignment`](../robot_arm/README.md#timing) | Image motion errors and event order | Co-registered landmark observations on a common source clock. |
| `contact_distribution` | Resultant, full first and second spatial moments, independent couples, normal load center, covariance and principal axes | Positions, forces, both entities and materials, common evaluation time. Summarizes discrete loads. |
| `pressure` inside that query | Patch-averaged pressure and traction, area-weighted quantiles | Requires disjoint current surface quadrature areas from the model. |
| `lace_threading` | Signed 3D passages, material coordinates and length to the tip | Supply the full opposing strand. Use [neck searches and a distance band](../manipulation/README.md#shoelace) to compare sampled and interpolated closures. |
| `lace_tail_lengths` | Remaining length and grip margin for each of two wound ends | Pass open 3D tails and a distance threshold. Supply [rest lengths](../manipulation/README.md#how-much-lace-remains-past-the-last-turn) to measure material outside the last near region. |
| `mesh_section` | Triangle–plane intersections with face and material IDs. Coplanar and degenerate cases reported separately. | Needs the actual finite-width mesh. Point ordering in a band and continuous collision detection are separate operations. |
| `pad_coordinates` | Local pad coordinates and edge margin in an explicit rectangular chart | Requires the pad frame. Margins measure chart distances, which can differ from geodesic distances. |
| `deformation_state` | F, Green–Lagrange strain, J, principal stretches and Cauchy stress if P is available | Needs a reference configuration and material mapping. Geometry alone cannot determine stress. |
| `tetrahedron_states` | Element deformation gradients, strains and reference volumes | Reference and current positions with identical material connectivity. Rejects inverted and degenerate elements. |
| `neo_hookean` | First Piola and Cauchy stress, fourth-order tangent and energy per reference volume for the log-J law | Requires explicit E, ν and constitutive law. This computes a reference response. |
| `thickness_compression` | `1-h/h0`, positive in compression | Requires a thickness degree of freedom or physical spacing between material surfaces. A fixed collision radius cannot measure compression. |
| `rod_geometry` | Material edge stretch, engineering axial strain and discrete curvature binormal | Ordered centerline and rest edge lengths. Endpoint distance alone cannot give tension. Centerline geometry alone cannot give material twist. |
| `energy_balance` | Change in stored energy by component, external work, internal dissipation and unexplained residual | Synchronized physical time and a declared system boundary. Missing terms can contribute to the residual. |
| `isolated_body_response` | Five finite-horizon MuJoCo perturbations, step-scale comparison and contact signatures | A complete independent open-loop state with no custom callback or plugin. Gives a transient response. |
| `compare_prefix` | Prefix comparison at matching times with declared fields, tolerances and model identity | Include controls and material state explicitly where needed. Unrecorded fields remain unchecked. |

For garment edits, material tracking, crossing order and post-release loading, see the [soft-body guide](../manipulation/README.md). In particular, `lace_release` checks load direction and motion at supplied marks. Compare the geometry of both strands with `lace_threading` and inspect changes across several spans. Native constitutive telemetry still needs backend hooks. The field contract below describes the intended integration.

## Query envelope

```json
{
  "provenance": {
    "candidate_id": "candidate_003",
    "model": "model/hash",
    "source": "native snapshot path/hash",
    "time_s": 12.05,
    "frame": "world SI",
    "material_mapping": "mesh/material-region mapping identity"
  },
  "arguments": {"named_argument": "replace with the selected function's arguments"}
}
```

The CLI requires nonempty `provenance` and `arguments` and records the request SHA-256. The caller verifies source accuracy and coverage. `contact_distribution` also checks complete contact coverage, entity mapping and matching force and geometry time. The packet's `entities` and `material_regions={entity:[region_ids]}` define queryable objects and regions. Unknown entities or regions remain unknown. Contact rows can establish an entity's presence. An empty set needs an entity catalog to support a zero load. Record the selected origin and basis. A zero load has no defined center. Unsupported quantities return `unavailable`.

From `String_Agent/`, run the example with a writable external destination.

```bash
bash harness.sh --out /external/task/load_example.json query contact_distribution harness/examples/contact_request.json
```

These quantities summarize the candidate model. Keep physical sensor readings separate. Match coordinate frames, reference points and material selections before comparing components across time or candidates.

## Spatial moments and pressure

Each contact row stores `force_on_b_world_N`. Reverse its sign when querying side A. Exclude pairs internal to the queried system from net external loads. Self-contact across two material regions can supply an external load to one selected region.

Let `r = x - o` in the query frame with origin `o`.

```text
F_k       = sum_a f[a,k]                           N
M1_ij     = sum_a r[a,i] f[a,j]                    N*m
M2_ijk    = sum_a r[a,i] r[a,j] f[a,k]             N*m^2
tau       = sum_a (cross(r[a], f[a]) + c[a])       N*m
```

The native couple `c[a]` captures rolling and torsional torque independently. Sum it into total torque and report it separately. Point-force moments alone cannot recover it. Spatial moments describe the shape of the load distribution at one instant. Many pressure fields can share the same moments.

Normal loads give nonnegative weights for the position center in meters and covariance in square meters. Their scalar sum can differ from resultant magnitude when normals vary. Square roots of covariance eigenvalues give characteristic widths. Repeated eigenvalues admit multiple principal directions. One 10 N load and two symmetric 5 N loads can have equal force and torque but different second moments.

For `normal_load_N/area_m2`, supply `area_m2`, `area_source` and `area_semantics=nonoverlapping_current_surface_quadrature`. Report maxima of patch averages separately from peaks of a continuous field. Point counts, collision radius, gap and indentation do not independently establish area. Native MuJoCo point contacts therefore return unavailable pressure.

## Capture a native MuJoCo step

```python
from String_World.harness.adapters.mujoco_observer import capture_after_step

start = float(data.time)
velocity = data.qvel.copy()
mujoco.mj_step(model, data)  # The step the task already performs
snapshot = capture_after_step(
    model, data,
    step_started_at_s=start,
    velocity_before_step=velocity,
    model_identity={"compiled_model_and_assets": "actual manifest digest"},
    roles={"geom:0": {"entity": "table"},
           "geom:1": {"entity": "rope", "material_region": "material_segment_0"}},
)
```

The read-only observer performs no step or forward call. It leaves the integrator, contacts and parameters unchanged. The MuJoCo 3.3.7 timing contract covers Euler, implicit and implicitfast and rejects RK4 multistage caches. See [engine_forward.c](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_forward.c). The three supported integrators advance state after forward evaluation. `state_time_s` gives post-integration time. Force caches and contact geometry belong to `step_started_at_s`. Capture immediately after the native step. The observer cannot detect every intervening forward call from `mjData`. Recomputing from saved positions loses the original cache. `capture_after_euler_step` retains its Euler-only check.

Native box tests for implicit and implicitfast compare integration states at each step, gravity balance and the first and second moments of symmetric loads. They leave rope-plugin stress and energy unverified. Sample packets and run `contact_distribution` where needed.

Snapshot schema **2** omits duplicate `qpos_after_step` and `qvel_after_step` arrays. The task still owns trajectories and checkpoints. The observer retains the integration state hash and invariance check. `contact_semantics` at the top level replaces repeated null area and explanation fields. Missing area still makes pressure unavailable. Historical schema 1 loads remain readable by `contact_distribution`.

Additional fields cover passive components, actuator and constraint forces, flex edge lengths, reference lengths, strains and rates. Compute component power with the saved `qvel` from before that same step. Count `qfrc_passive` or its components once. Constraint power may include effects beyond frictional dissipation. Generalized applied forces may omit Cartesian inputs. When the model has energy tracking disabled, return `unavailable` without changing the setting.

`flex:<id>` can identify a whole flex. A local material query needs actual contact element or vertex IDs mapped to fixed regions. The adapter preserves native indices. Higher-resolution correspondence needs independent support. Compiled flex stiffness cannot identify a unique E. Native Young's modulus and stress need reliable hooks.

Try [the native probe](../../../String_World/harness/adapters/native_probe.py). The implementation references the MuJoCo 3.3.7 [simulation loop](https://mujoco.readthedocs.io/en/3.3.7/programming/simulation.html#simulation-loop) and [API functions](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html).

## Contact-coupled response

```python
from String_World.harness.adapters.mujoco_observer import isolated_body_response

answer = isolated_body_response(
    model, data, body_id=1, point_local_m=[0, 0, 0],
    generalized_force_direction=direction_nv,  # Unit norm, translation DOFs only
    epsilon=0.01, steps=10, model_identity=model_manifest,
    control_sequence=planned_ctrl,  # Omit to retain checkpoint controls
)
```

Run five trials at zero, ±epsilon and ±epsilon/2 from independent full `MjData` copies with the same model, material, contact and actuation. Report the body point position, the differential displacement in m/N, actual horizon, step size, controls and integration state identity. Perform final forward evaluation only on the copies.

The finite-time response includes inertia, damping, constraints and contact. It differs from inverse static stiffness. Use a local estimate when both perturbation sizes agree and contact pair and element signatures remain stable. A matching signature can still conceal a stick–slip transition. One finite difference or contact control cannot establish global identifiability or causality.

The native adapter rejects custom callbacks and plugins that may carry Python, controller, random or external state. To extend it, meet the `directional_response(replay=...)` contract and verify restoration of every state component. Third-party replay must establish its own isolation. The native shortcut accepts translational generalized forces only. Mixed torque and translation perturbations need separate units.

## Constitutive law and internal fields

Rows of a solid's F denote current spatial components and columns denote reference material components. Use `E_GL=(F.T@F-I)/2`, `J=det(F)>0` and, given actual first Piola stress P, `sigma=P@F.T/J`. The reference configuration may be stressed.

The [reference Neo-Hookean law](https://docs.fenicsproject.org/dolfinx/v0.9.0/cpp/demos/demo_hyperelasticity.html) uses `Psi=mu/2*(tr(F.T F)-3)-mu*log J+lambda/2*(log J)^2`. It returns `A[i,J,k,L]=dP[i,J]/dF[k,L]` in Pa. E and ν are caller-supplied parameters. Use the calculator to test a hook or a model with this explicit law. Cable and shell models require their own constitutive laws.

Capture internal quantities directly in the solver evaluation path with `model`, `code`, `material`, `time`, `frame`, `configuration`, `source_callsite` and `fields`. The former `internal_record` entry point checked fields alone and has been removed. This table specifies expected units for a future hook.

| Representation | Fields | Units |
| --- | --- | --- |
| Solid | `cauchy_stress`, `first_piola`, `tangent_dP_dF` | Pa |
| Solid | `F`, `energy_density_reference` | 1, J/m³ |
| Shell | `membrane_resultant`, `bending_resultant` | N/m, N |
| Shell | `energy_per_reference_area` | J/m² |
| Rod | `section_force`, `section_moment`, `curvature` | N, N·m, 1/m |
| Rod | `energy_per_reference_length` | J/m |

Define semantics and units for additional viscoelastic, plastic and anisotropic state, and test the native hook. Preserve the units of each representation.

## Further integration

1. Capture custom hand controller and cable plugin state in complete checkpoints before testing remote material and contact responses to local loads. Check restart equivalence and sensitivity to contact mode in addition to forward kinematics.
2. For pressure fields, thickness compression or a flattening lace section, use a model with the relevant physical degrees of freedom. Validate area integration, load conservation, time-step and mesh sensitivity and sample evidence independently of logging.
