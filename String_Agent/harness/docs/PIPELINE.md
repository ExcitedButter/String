# Research pipeline

For a known humanoid rig and scene, start with the
[short-task guide](../humanoid/GUIDE.md#new-humanoid-task). Use `humanoid new` or
`new --profile humanoid_short`. Named drives and numerical replay have a
separate scope from object identification, hand transfer and hardware tests.

For object research, identify the requested material, intervals, development
data, holdouts, resource limits and acceptance scope first. The usual setup
uses synchronized RGB and stereo IR, two MANO hands, a YAM box and Sharpa
hands. Use the task's declared setup if it differs.

## Stages

Read the relevant guidance when you reach each stage. Preparation can overlap
while formal dependencies stay in order.

| Stage | Output and evidence | Method |
| --- | --- | --- |
| Calibration | Current extrinsics, timing, scale and RGB/IR alignment. Reuse verified intrinsics with matching profiles. | [Capture](CAPTURE.md) |
| Reference surface and joint geometry | Build or verify the surface from unoccluded static views. Iterate with hand and object reconstruction. Deliver a complete mesh replay with dynamics, collision detection and response disabled. | `multiview-reconstruction`, [geometry](OBJECT_GEOMETRY.md), [joint 4D](JOINT_4D.md), `hand-model-selection` as needed |
| Initial physics | Use the same reference geometry. Identify starting values, unknowns and discretization from material evidence and observations. A separate fitting clip is optional. | `object-physical-identification`, [fit contract](FIT_GATE.md), [object research](OBJECT_RESEARCH.md) |
| Robot exploration | Verify assembly and world registration. Bind a physical candidate to every experiment. Evaluate actions against the intended result and parameters against real observations. | `interaction-transfer`, [robot setup](YAM_BOX_SETUP.md), [identification](PHYSICAL_IDENTIFICATION.md) |
| Final verification | Choose one observation-tested model. Lock its parameters and numerics, then run the chosen controls through release from the declared initial state. | [Fit](FIT_GATE.md), [transfer checks](TRANSFER_GATE.md) |

Hand–object relations and fit-event observations belong to `target_4d`.
Observation acceptance can precede knowledge of physical parameters.
Fit launch, adoption and freezing require this evidence. On recovery,
recheck affected dependencies and retain valid work. The
[transfer contract](TRANSFER_GATE.md) specifies receipt fields, hashes and
required entries.

## Profiles

| Profile | Scope |
| --- | --- |
| `reconstruction` | Calibration and geometry |
| `physical_identification` | Calibration, boundary and object observations, fitting and freeze verification |
| `robot_manipulation` | Robot interaction with the declared setup and either a fixed model or joint exploration |
| `human_object_transfer` | Joint hand and object geometry through robot execution |

New transfer workspaces set `physics_workflow=joint_robot`,
`require_mano_physics=false` and `fit_datasets=[]`. The target video can
supply identification evidence. Full joint 4D checks remain in place.
Legacy configurations without these fields retain `fit_then_freeze` and
`require_mano_physics=true`. An explicit configuration can request a
separate fit or a MANO physics stage. Use normal steering and version checks
to change the configuration. Keep the original receipts. For other
profiles, review the actual participants in the joint observations.

## Task intent

In the existing task record, distinguish what happened in the demonstration,
what the user requires and what is uncertain. Cite time windows. Keep the
goal, necessary folds or topology and final state. Preserve an ordering
when the task depends on it or the user requests it. Hand roles, grip
locations, material nodes, hand shapes, paths, speed and preparation usually
remain free.

For a two-fold demonstration, verify both fold relationships and the
settled result. Counting two movements tells you little about the layers.
The robot may switch hands, rearrange the material or retry. Recheck intent
at the start of robot work and after substantial strategy changes. Compare
the predicted and actual object response. Use short intervals to assess an
edit, then extend to the complete run. Ordinary local trials need no repeated
full-video review or separate model call.

## Where to look next

| Question | Reference |
| --- | --- |
| What must be bound or retained? | `agentic4d-harness` and [state](STATE_CONTRACT.md) |
| When is quality sufficient? | [Quality](QUALITY_TARGETS.md) and [temporal checks](TEMPORAL_QUALITY.md) |
| Which contact or material data exist? | `interaction-evidence`, [simulator](SIMULATOR.md) and [capabilities](../config/capabilities.json) |
| How do we retain and reuse lessons? | `propose-physical-events`, `induce-physical-schema`, `use-physical-schema` and [Events](EVENTS.md) |
| What failed first? | `diagnose-failure` and the relevant measurement interface |
| Does the claim pass? | `verify-stage` and the relevant acceptance evidence |
| How do we expose a missing measurement? | `agent-tool-interface-adaptation`, with separate review of any model change |
| How do we evaluate prescribed hand motion? | [Offline contact](../../../String_World/harness/adapters/README.md) |
| What is slowing an experiment? | [Efficiency](EFFICIENCY.md) |
| How do optional reviewers work? | [Review roles](../subagents/README.md) |
