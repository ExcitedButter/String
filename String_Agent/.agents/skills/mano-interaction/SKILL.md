---
name: mano-interaction
description: Optimize a MANO sequence on a frozen object with finite drives and native MuJoCo contact, using joint 4D as a reference. Use for physical validation or an explicit MANO-first route.
---

# Optimize a physical MANO interaction

Start with accepted joint 4D and a single frozen object. The [optimization guide](../../../harness/docs/MANO_OPTIMIZATION.md) covers goals, boundaries, the rough arm, execution and acceptance.

Follow the intent of the demonstration. Use actual contacts and finite drives to achieve the task and leave an executed state suitable for the next action. The lead agent chooses grasps, actions, controls and optimization methods. Use diagnostics and standalone contact tests where useful.

Save the required controls, executed trajectories, time mapping and execution record. Hold the selected model and controls fixed for a full run from a consistent initial state. Check the entire sequence as well as individual events.

Choose an optimizer based on cost and evidence. This skill does not include a MANO controller. The compatibility field `phase=mano_replay` means physical action optimization and reproduction.
