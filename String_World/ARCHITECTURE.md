# Solver architecture

This is the current directory guide. The original [README](README.md) and backend
sources are retained as a pinned upstream snapshot; its historical environment
and demo instructions should be read with the current [repository setup](../GUIDE.md#get-the-source-and-resolve-paths).

## Capability directories

```text
String_World/
  Robotics/               # fixed-base arm models, MuJoCo state control and metrology
  FEM/
    src/fem/                 # deformable solids and shells
    src/strings/             # vibrating strings
    src/contact/  src/ccd/    # contact and collision
    src/solver/  src/linsys/  # nonlinear/linear numerical solves
    app/cs_run/  app/cs_view/ # headless solver and viewer
    extensions/bimanual/     # compliant fingers and explicit build patches
  MPM/                       # particle/grid simulation and material kernels
    extensions/              # surface tension, cup/cone shell colliders and their gates
  AERO/
    src/air/  src/cirrus/    # air solver and adaptive flow implementation
    src/couple/              # shell-air coupling
  Tactile/
    fem/                     # sensor maps and saved-state force reconstruction
    mujoco/                  # MuJoCo hand adapter, contact readout, Tacmap, pinch IK
  Audio/                     # physical acoustics and binaural models
  paths.py                   # checkout, dependencies and external output paths
  extensions_env.sh          # portable task environment setup
```

| Capability | Implementation and documentation | Typical consumers |
| --- | --- | --- |
| [Filament contact](FEM/extensions/filament_contact/README.md) | CPU filament, deformable solid and rigid contact with optional moving guides | Dry mechanical regression fixtures |
| [Robotics](Robotics/README.md) | Rigid articulated dynamics through MuJoCo, URDF and drive import, resumable model state and measured TCP checks | Interactive robot arm design bench |
| [FEM](FEM/README.md) | C++/CUDA solids, shells, strings, contact and collision | Bimanual tasks, audio scene dynamics and string probes |
| [Bimanual extensions](FEM/extensions/bimanual/README.md) | Compliant fingers; spring, buckle and checkpoint patches as separate build variants | `Objects/bimanual/<task>/` names its required build |
| [MPM](MPM/README.md) | Warp particle/grid transfers, fracture, snow, water, rigid shell boundaries | Retained bread, snowball and pour examples; future managed MPM tasks |
| [MPM extensions](MPM/extensions/README.md) | Water surface tension and wall adhesion; cup and cone shell colliders beside the pinned `rigid_shell.py` | `Objects/pipette/pour/` |
| [AERO](AERO/README.md) | Coupled deformable shells and incompressible air; separate build and tests | Retained paper-plane/hair-dryer example |
| [Tactile](Tactile/README.md) | Shared sensor geometry, maps, force extraction and backend-specific tests | `Objects/tactile/{fem,mujoco}/` |
| [Audio](Audio/README.md) | `physaudio.py`, `binaural.py` and model validation | `Objects/audio_signal/`; original harp soundboard code remains in FEM |

## Ownership and dependencies

Tasks select a backend and call its capabilities:

```text
Objects/<family>/<task> ----> String_World/<capability>
String_Agent ---------------> task/backend interfaces
Rendering -----------------> saved simulation state / geometry
```

Scene goals, policies, seeds, evaluation and task-specific assets belong to
[Objects](../Objects/README.md#task-directory). Reusable numerical methods,
material/contact models, sensor APIs and their physical checks belong here.
A reusable solver module must not import a task policy or load recorded answers.
Shared rendering belongs to `Rendering`; a task owns its camera presets.

Tactile FEM currently reconstructs signals after a saved run and only recovers
the recorded model's elastic normal force. MuJoCo tactile uses MuJoCo contact
forces and an independent Tacmap implementation. These are different backends;
the directory layout does not make either a validated real sensor model.

## Retained backend examples

These examples remain inside the original source snapshot with their documented
run sections. They are baseline/reproduction material, not additional task roots.
New managed applications should be registered in Objects.

| Example | Run documentation |
| --- | --- |
| FEM card shuffle | [FEM: card shuffle](README.md#fem-card-shuffle) |
| FEM concert harp | [FEM: harp](README.md#fem-harp) |
| MPM bread tear | [MPM: bread tear](README.md#mpm-bread-tear) |
| MPM snowball | [MPM: snowball](README.md#mpm-snowball) |
| MPM water pour | [MPM: water pour](README.md#mpm-water-pour) |
| AERO paper plane and air jet | [AERO README](AERO/README.md), section "Reproducing the h100 scene" |

## Source boundary

The 1,613 original solver files are pinned by
[String_World-solver-files.json](../String_Agent/integrations/String_World-solver-files.json).
Keep their bytes and licenses intact; extensions are tracked separately in
`Audio/`, `Tactile/`, `Robotics/`, `FEM/extensions/`, `MPM/extensions/` and the allowed support files. This guide
does not replace the snapshot's README or change its provenance manifest.
See [contributors](../GUIDE.md#contributors-and-provenance) for the work recorded
in this repository and the backend notices for upstream attribution.

Run `python -B Objects/validate_repository.py` from the repository root to verify
source identities. Numerical changes additionally require the affected backend's
physical regressions; directory and documentation checks alone do not validate
physics. New outputs and caches belong under `SW_OUT` outside the checkout.
