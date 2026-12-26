# STRING World

Start with the operation you need. Each top-level directory has one job.

| Area | Responsibility |
| --- | --- |
| [solvers](solvers/) | Advance the state of a physical system |
| [sensors](sensors/README.md) | Convert state and contact measurements to sound and touch |
| [harness](harness/README.md) | Build and run engines, adapt inputs, assess results and improve solvers |

[env.sh](env.sh) provides shell paths, [paths.py](paths.py) their Python
equivalents and [harness.sh](harness.sh) the solver command line. Use [tasks](../tasks/README.md)
for a runnable experiment. [STRING Agent](../String_Agent/README.md) selects
robot actions. [Rendering](../Rendering/README.md) consumes saved states.

## Select a solver

| Implementation | Method | Typical use |
| --- | --- | --- |
| [AERO](solvers/AERO/README.md) | Two-way coupling of deformable thin shells and incompressible air | Paper plane in a jet |
| [FEM](solvers/FEM/README.md) | Finite element method for solids, thin shells, strings and contact | Hand manipulation, impacts and plucks |
| [MPM](solvers/MPM/README.md) | Material point method with particle-to-grid transfers | Fracture, granular materials and pouring |
| [mujoco](solvers/mujoco/README.md) | MuJoCo articulated rigid bodies, URDF import, drive and state handling | [Robot arm](../tasks/daily_life/robot_arm_lab/README.md) and [humanoid controls](../tasks/Olympics/basketball/README.md) |
| [realtime](solvers/realtime/README.md) | Native task benchmarks with particle counts adjustable on water and snow | [Timing interpretation](solvers/realtime/TIMING.md) |
| [reduced_cpu](solvers/reduced_cpu/README.md) | Independent CPU example with air, liquid, a rigid sphere, cloth, an elastic solid and impact audio | [Standalone timing tests](solvers/reduced_cpu/TIMING.md) |

The former `Robotics` directory supplied MuJoCo model import, resumable simulation
and tool-centre-point checks. It is now `solvers/mujoco`. Robot strategies live in
the agent harness. The native timing entry point uses the same task launcher.

[FEM extensions](solvers/FEM/extensions/) include [filament contact](solvers/FEM/extensions/filament_contact/README.md)
and [bimanual contact patches](solvers/FEM/extensions/bimanual/README.md).
[MPM extensions](solvers/MPM/extensions/README.md) include surface tension and wall
adhesion. Build variants stay outside the checkout.

## Run from the repository root

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py battery --plan
bash String_World/harness.sh evolve-solver "$SW_OUT/a4" --require-control
bash String_World/harness.sh evolve-solver "$SW_OUT/a4" --verify
```

The string example uses a Python interpreter with NumPy. Set `SW_PY` to choose
one. For a simulator task, follow [the installation steps](../REPRODUCIBILITY.md).

## Retained backend examples

These examples remain inside the original source snapshot with their documented
run sections. They are baseline/reproduction material, not additional task roots.
New managed applications should be registered in tasks.

| Example | Run documentation |
| --- | --- |
| FEM card shuffle | [FEM: card shuffle](solvers/README.md#fem-card-shuffle) |
| FEM concert harp | [FEM: harp](solvers/README.md#fem-harp) |
| MPM bread tear | [MPM: bread tear](solvers/README.md#mpm-bread-tear) |
| MPM snowball | [MPM: snowball](solvers/README.md#mpm-snowball) |
| MPM water pour | [MPM: water pour](solvers/README.md#mpm-water-pour) |
| AERO paper plane and air jet | [AERO README](solvers/AERO/README.md), section "Reproducing the h100 scene" |

## Source boundary

The 1,477 original solver files are pinned by
[String_World-solver-files.json](solvers/String_World-solver-files.json).
The manifest records the complete upstream distribution. This release omits
the 31 standalone `AERO/tool/plane/test_*.py` modules. The 1,446 retained files
match the original hashes, including licenses. The historical README
describes that snapshot. Current launchers, sensor models and additional solvers
are checked separately. See [license and provenance](../README.md#license-and-provenance).

Verify source identities against the pinned manifests. Numerical changes also require physical regression tests.
