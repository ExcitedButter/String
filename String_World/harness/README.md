# Solver harnesses

Use these tools to prepare inputs or evaluate solver outputs. Robot control is
in [STRING Agent](../../String_Agent/README.md) and display code is in
[Rendering](../../Rendering/README.md).

| Harness | Use |
| --- | --- |
| [adapters](adapters/README.md) | Translate engine-specific input, read recordings and collect state or contact measurements |
| [aero](aero/) | Build the coupled paper and air solver and check the outputs of a full trajectory |
| [mpm](mpm/) | Check particle trajectories, material response and saved solver clocks |
| [fem](fem/) | Build stock and patched FEM, generate common geometry and run contact segments and audio batches |
| [measurements](measurements/) | Calculate geometry, loads, material response and energy from physical observations |
| [realtime](realtime/README.md) | Measure the six reduced tasks at 30 Hz with the original MPM, FEM and AERO solvers |
| [self_evolution](self_evolution/README.md) | Propose a numerical method, test it against an independent reference and resume or verify the trial history |

Start with `bash String_World/harness.sh build-fem --help` or
`bash String_World/harness.sh evolve-solver --help` from the checkout root.
The [task launcher](../../tasks/run.py) selects a build for each task and keeps
per-run data separate from shared dependencies.
