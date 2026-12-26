# STRING Agent research contract

The lead agent owns the user's goal, scope, pauses and scientific decisions.
Follow current user instructions. Use the [pipeline](harness/docs/PIPELINE.md) to
select the relevant stage, skills and evidence.

## Execution and evidence

- The default transfer setup reconstructs both MANO hands and uses a YAM box
  with two Sharpa hands. The task profile and the user's scope govern the work.
- For a new transfer, check calibration, reference geometry and joint 4D
  reconstruction. Estimate initial physics, explore robot controls and
  physical parameters, then verify a fixed model over the full interval.
  A separate fit video and a completed MANO physics stage are optional on
  this path. Keep the stage semantics of existing configurations.
  Geometric 4D alone provides neither dynamics nor material identification.
- Use bounded drives and native contacts for manipulation. Bind every
  exploration trial to a specific physical candidate. Let the object evolve
  freely. Never replace execution with adhesion or dynamic-state overrides.
  Use the [fit contract](harness/docs/FIT_GATE.md) and [interaction guide](harness/docs/MANO_OPTIMIZATION.md).
- Use the shared experiment runner through `harness.sh run` or a dedicated
  command that submits to it. Preserve the actual phase and its checks.
  Inspect numerical progress, exit status, logs and outputs. A local pass,
  exit code or file digest alone cannot certify an entire task.
- Apply [quality targets](harness/docs/QUALITY_TARGETS.md) for the intended use.
  Keep acceptance criteria, observed failures, evidence identities and
  recovery records intact.
- Keep raw inputs and generated work in the external task workspace. This
  directory contains reusable source, skills, roles, configurations, cases
  and synthetic tests. Exclude neighboring tasks and previous answers.

## Choose a method

For [solver self-evolution](../String_World/harness/self_evolution/GUIDE.md), use an external work
directory. Check the main and control plucks or select `--film` to test
the boundaries, time steps, discrete equations and modal energy of four
chains. For coding-agent proposals, use `--step`, read `NEXT.md`, change one
integration choice and submit a new file with `--resume --candidate`.
Report failed trials and passing criteria. Object research has its own checks.

Use [humanoid](harness/humanoid/README.md) for whole-body actions and
[manipulation](harness/manipulation/README.md) for deforming objects. Reuse a method
only within its declared scope. Grasp suggestions, parameter ranges and
candidate policies are specific to their experiments. User constraints,
acceptance requirements, numerical safety and bound model definitions
continue to apply. Change them through the established version and review
interfaces.

Distinguish soft-contact indentation, diagnostic warnings and physical
penetration using the [contact guide](harness/docs/MANO_OPTIMIZATION.md).
Avoid turning an unvalidated millimetre threshold into a global criterion.
During input review, distinguish observed motion, required outcomes and
uncertain interpretations in the existing task record. Follow the
[intent guidance](harness/docs/PIPELINE.md#task-intent). A robot can select its
own hands, grips and paths unless the requested result requires otherwise.

Use the [simulator guide](harness/docs/SIMULATOR.md) for quantities and extension
points. When an interface is missing, investigate the adapter or a real
solver hook through `agent-tool-interface-adaptation`. Report unavailable
data and proxy measurements honestly. Verify resources and new interfaces.

## Research records and recovery

Use `TASK.md`, `task.json`, `inputs.json` and `runtime.json` to recover the goal,
inputs and environment. The lead chooses when to query `context`, cases and
history. Past plans carry no automatic authority. Use the [state contract](harness/docs/STATE_CONTRACT.md)
for formal acceptance, freezes and adoption. Routine planning needs no
per-step steering or adoption record. Keep limited user acceptance local
to its stated scope. Follow the [efficiency guide](harness/docs/EFFICIENCY.md).

When enabled, the efficiency and physics reviewers advise the lead. Check
source evidence and formal conditions. Review advice as relevant without
creating a disposition log for every suggestion. See [review roles](harness/subagents/README.md).

After maintenance run `python -B harness/validate.py --out /external/new-directory`
from here. Synthetic tests cover the framework. [Claude](harness/claude/README.md)
contains platform-specific setup only.

## Task experience

At a completed attempt, use `propose-physical-events` to select meaningful
intervals for evidence-only Events. After exploration use
`induce-physical-schema` for candidate experience and `use-physical-schema`
to assess relevance. Keep provenance and validation through
`event-input`, `event-log`, `schema-input` and `schema-save`. Authorized
records belong with their replay assets in `../tasks/<group>/<id>/`.
No automatic use for training, new task evidence or scientific adoption.
See [Events and Schemas](harness/docs/EVENTS.md).
