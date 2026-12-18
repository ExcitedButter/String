# STRING repository guide

[Paper and quick start](README.md) · [Reproduction guide](REPRODUCIBILITY.md) · [Contribution instructions](#commit-protocol-for-people-and-codex-agents)

String World has four code areas. **All maintained object/task applications belong
in `Objects/`; reusable simulator and sensor changes belong in
`String_World/`.** Classify a change by what it does, not by its author or
feature branch. The exact directory name is `Objects/` (plural).

| Directory | Responsibility | Examples |
| --- | --- | --- |
| [Objects](Objects/README.md) | Task definitions, scenes, policies, task-specific adapters, inputs, configurations, evaluation and curated evidence | Audio tasks, bimanual tasks, tactile probe tasks, seven existing object libraries |
| [String_World](String_World/ARCHITECTURE.md) | Reusable physics, contact, materials, sensors, sound models, solver extensions and their tests | FEM, MPM, AERO, Tacmap, contact-force sensing, compliant fingers, physical acoustics |
| [String_Agent](String_Agent/README.md) | Agent workflow, experiment orchestration, physical queries, Event/Schema generation | Solver adapters and reusable research tools |
| [Rendering](Rendering/README.md) | Shared visualization, geometry capture and cached-state replay | Lab/Cycles pipeline and portable replay |

Dependencies flow from tasks/Harness to the simulator. A reusable solver module
must not import a task's policy or read its recorded answers. Task-specific render
orchestration stays with the task; shared rendering code belongs in `Rendering/`.
Camera/material presets belong to the task that owns them.

Start with the [task directory](Objects/README.md#task-directory) to find a task,
its code and its run instructions, or the [solver architecture](String_World/ARCHITECTURE.md)
to find a reusable simulation capability. Each task has either its own folder and
README or a named section in its family's README with an exact task ID, config
and shared runner. Parameter variants use the same task entry.

The [humanoid short-task module](String_Agent/docs/HUMANOID.md) runs named position commands on a free base. The [O01 basketball task](Objects/humanoid/O01_basketball/README.md) generates walking, jogging, changes of pace, a two-hand gather and two alternating hand exchanges with a G1 and dual W02 model. The [family runner](Objects/humanoid/README.md) also compares fixed commands, delayed ball feedback and [whole-body control](Objects/humanoid/O01_basketball/README.md#o01drive-control-全身反馈) on the same initial displacement. Create a fresh draft with `bash String_Agent/harness.sh humanoid new "$SW_OUT/my-task" --task-id my-task`, or select `--profile humanoid_short` in the shared `new` command. Use `humanoid prepare` to snapshot the model and joint keys, then `humanoid run` and `humanoid trace` to simulate and inspect one joint. The [29-axis dribble](Objects/humanoid/O01_basketball/README.md#o01drive-coupled-29-轴运球反馈) uses the same runner. The existing transfer workflow still defaults to the dual YAM and Sharpa setup. The [O01 set shot](Objects/humanoid_shot/README.md) uses the same module and records how the fitted motion becomes joint targets and torques.

The [basketball Olympics](Objects/humanoid/O01_olympics/README.md) adds three short tasks, a continuous running dribble with two hand changes and a pull-up, and a one-on-one finish. Use `bash Objects/humanoid/olympics.sh all` to generate commands from the static robot, run the humanoid harness for each player and check the two robots together in a native 142-axis simulation.

The [interactive robot arm design bench](Objects/robot_arm_lab/README.md) runs MuJoCo dynamics in a standalone browser file. It includes Franka Panda, UFACTORY Lite 6 and an editable six-axis design. The [robotics backend](String_World/Robotics/README.md) compiles arm models, restores integration state and checks independent TCP measurements.

## Current layout

```text
Objects/
  box/ bread/ cloth/ pipette/ rope/ shoelace/ shuffle/  # existing replay + Events/Schemas
  pipette/pour/         # pipette_pour: the pour's water re-simulated with MPM at the recorded timing
  humanoid/             # G1 and W02 short tasks plus O01 basketball
  humanoid_shot/        # set shot and viewer inputs
  robot_arm_lab/        # browser arm design bench and numerical checks
  bimanual/             # VVeiCao's 15 tasks, common task helpers, videos and render_presets/
  audio_signal/         # wx83's plucks, shakebox, basketball, tabledrop, selfdrop, clutter, console
  tactile/
    fem/                # harp/probe configurations, generators and recorded tactile examples
    mujoco/             # ten task scenes, task visualization, reports and recorded outputs
String_World/
  FEM/                  # original C++/CUDA contact and deformable-solid implementation
    extensions/bimanual/  # compliant_hand.py and separately maintained solver patches
    extensions/filament_contact/  # dry rod, solid and moving surface contact
  MPM/                  # Warp Material Point Method
    extensions/         # surface tension, cup/cone shell colliders (pinned rigid_shell.py kept)
  AERO/                 # coupled shell/contact and air solver
  Tactile/
    fem/                # sensor maps, ray casting, hand registration, state-to-Tacmap conversion
    mujoco/             # MuJoCo hand/sensor adapter, Tacmap and pinch IK
  Audio/                # physical acoustics, binaural filters and validation
  Robotics/             # arm model import, MuJoCo state and TCP checks
  paths.py              # shared checkout/output/dependency path resolution
  extensions_env.sh     # portable environment setup for integrated extensions
Rendering/
  robot_viewer/         # MuJoCo poses and tool frames in the browser
  bimanual/             # shared capture, Blender/Cycles rendering and encoding
  replay/               # existing portable saved-state replay
  pipette_pour/         # close-up Cycles renderer of the pipette pour
  source/               # retained original rendering source snapshots
String_Agent/           # reusable agent framework, the Harness (its own AGENTS.md applies)
```

The integrated source tips are recorded in
[layout-migration.json](Objects/layout-migration.json). The import preserves Git
ancestry and curated result files. It is a directory/interface migration, not a
new physical validation of historical results.

| Previous feature-branch location | Current task location | Current reusable implementation |
| --- | --- | --- |
| `Bimanual_Tasks/` (`bimanual-tasks`, VVeiCao) | `Objects/bimanual/` | `String_World/FEM/extensions/bimanual/`; shared renderer in `Rendering/bimanual/` |
| `audio_signal/` (`audio_signal`, `audio_signal_out`, wx83) | `Objects/audio_signal/` | `String_World/Audio/` for physical sound and binaural primitives |
| `tactile/` (`tactile`, wx83) | `Objects/tactile/fem/` | `String_World/Tactile/fem/` |
| `tactile_mujoco/` (`tactile`, `tactile_mujoco_out`, wx83) | `Objects/tactile/mujoco/` | `String_World/Tactile/mujoco/` |

Do not recreate these old root-level directories when bringing in later commits.
The `_out` tips include their respective feature tips; do not import them as
independent implementations. Branch names describe work in progress, not a second
permanent repository layout.

`String_World/` and `String_Agent/` were named `String_World_Solver/` and
`String_World_Harness/` until 2026-12-11. Branches cut before that rename still
use the old names; map them (the last two moves in
[layout-migration.json](Objects/layout-migration.json)) instead of recreating
the old directories.

## How the simulator is organized

**FEM — deformable solids, shells, strings and contact.** The C++20/CUDA solver
lives in `FEM/src/`: `fem/` contains deformation models, `strings/` the vibrating
string module, `contact/` and `ccd/` contact/collision handling, `solver/` and
`linsys/` nonlinear and linear solves, `scene/` scene descriptions, and `io/`,
`geometry/`, `gpu/`, `core/`, `libculbvh/` support these layers. `app/cs_run/` is
the headless entry point; `app/cs_view/` is the interactive viewer. `app/config/`,
`asset/`, `tool/`, `doc/` contain the original solver's examples and tooling.
New managed task applications go under `Objects/`, rather than adding another
independent demo tree to the solver.

**MPM — particles, grid transfers and material models.**
`MPM/mpm_solver_warp.py` implements the Warp solver; `mpm_utils.py` contains
material/transfer kernels, `rigid_shell.py` rigid shell colliders, and
`coupling.py` / `hand_boundary.py` couple boundaries and hands. Existing examples
cover bread fracture, elastoplastic snow and weakly compressible water. See the
[MPM README](String_World/MPM/README.md) for assumptions and checks.
[MPM/extensions/](String_World/MPM/extensions/README.md) adds surface tension
with wall adhesion and cup/cone shell colliders beside the pinned files; the
[pipette pour](Objects/pipette/pour/README.md) uses them.

**AERO — coupled deformable shells and incompressible air.** `AERO/src/air/` wraps
the air library, `src/cirrus/` contains the retained adaptive flow implementation,
and `src/couple/` couples it to the shell/contact solver. Entries are
`app/air_run/`, `app/aero_run/`, `app/aero_view/`; `test/` covers air and coupling.
This backend has its own build/platform history: do not assume the FEM build also
builds AERO. See the [AERO README](String_World/AERO/README.md).

**Tactile is a simulator capability, not a task directory.**
`Tactile/fem/{tacmap,raycast,hand,tactile_from_run}.py` converts saved FEM hand and
string states into Tacmap images. Its normal force reconstruction includes the
elastic normal term; it does not recover unrecorded tangential/damping terms or
make the historical kinematic hand dynamically coupled. `Tactile/mujoco/`
contains the MuJoCo hand/sensor adapter (`tm.py`), Tacmap model (`tacmap.py`) and
pinch IK (`pinch.py`). It uses MuJoCo contact forces; it is an independent Tacmap
implementation, not Sharpa's unreleased MuJoCo sensor. The scenarios using these
APIs belong in `Objects/tactile/`.

**Audio separates the physical model from the scenario.**
`Audio/physaudio.py` implements modal sound, Hertz impacts, plate response and
room acoustics; `Audio/binaural.py` provides the shared head-shadow/delay and
resonator models. Task-specific impacts, trajectories, synthesis orchestration,
labels and ablations stay in `Objects/audio_signal/`. The original harp soundboard
model remains part of the retained FEM implementation.

**Bimanual solver extensions are explicit.**
`FEM/extensions/bimanual/compliant_hand.py` implements reusable force-capped
compliant fingers. Its `patches/` contains the spring, buckle and checkpoint
solver deltas required by particular tasks. These patches are not silently
applied to the stock solver, and the binaries are not included. A task must name
its required patch/build in its README. The policy, hidden scene variation and
evaluation remain under `Objects/bimanual/<task>/`.

**Source provenance stays checkable.** The original solver snapshot is indexed in
`String_Agent/integrations/String_World-solver-files.json`. Its source,
licenses, bundled examples and recorded values are retained byte-for-byte. New
extension paths are checked separately; do not regenerate that manifest to hide
a source change. If future work intentionally changes original kernels, record
the upstream base, a reviewable delta and numerical regression results as a
separate solver change.

## Contributors and provenance

This table summarizes the authors recorded in this repository's Git history; it
does not assign authorship of imported upstream libraries to the integrator.
Original commits, source manifests and third-party licenses remain authoritative.
Integrations preserve the feature branches as ancestors rather than replacing
their work with a single newly attributed implementation commit.

| Contributor | Work recorded in this repository | Current locations |
| --- | --- | --- |
| [VVeiCao](https://github.com/VVeiCao) | 15 bimanual tasks, policies, task checks and 33 demonstration videos; compliant-finger extensions and solver patches | [Objects/bimanual](Objects/bimanual/README.md), [FEM extensions](String_World/FEM/extensions/bimanual/README.md), [Rendering/bimanual](Rendering/bimanual/) |
| [wx83](https://github.com/wx83) | Harp plucks and audio scenarios; physical acoustics and binaural models; FEM tactile reconstruction, string probes, ten MuJoCo tactile scenes and curated outputs | [Objects/audio_signal](Objects/audio_signal/README.md), [Objects/tactile](Objects/tactile/README.md), [Audio](String_World/Audio/README.md), [Tactile](String_World/Tactile/README.md) |
| [ZiXuanVickyLu](https://github.com/ZiXuanVickyLu) | FEM vibrating strings, harp soundboard/cavity and plastic bending; MPM snowball, water pour, surface tension and the pipette pour re-simulation; AERO shell-air coupling import | [FEM](String_World/FEM/README.md), [MPM](String_World/MPM/README.md), [AERO](String_World/AERO/README.md) |
| [SenmiaoORZ](https://github.com/SenmiaoORZ) | Consolidation of Harness, solver, rendering and seven object asset libraries; individual physical Schema records | [Harness](String_Agent/README.md), [Objects](Objects/README.md), [Rendering](Rendering/README.md) |
| [Zhi Cao / ExcitedButter](https://github.com/ExcitedButter) (also recorded as Zhi) | Initial shared FEM/MPM repository, project rename, feature-branch integration, portable paths, repository architecture and contributor documentation | Repository setup, [migration manifest](Objects/layout-migration.json), [AGENTS.md](AGENTS.md) and shared path support |

The imported FEM/MPM/AERO implementations retain their own upstream provenance.
See the [solver source boundary](String_World/ARCHITECTURE.md#source-boundary)
and the backend license notices. Recorded videos and numerical results are
historical evidence; merging their commits is not a new physics validation.

## Get the source and resolve paths

```sh
git clone https://github.com/ExcitedButter/String.git
cd String
source String_World/extensions_env.sh
```

No solver submodule is required. Historical environment/build instructions remain
in the backend READMEs; run their commands from that backend's directory. The
portable extension setup selects an existing environment and does not install
packages, build a solver or select a GPU.

| Variable | Default / purpose |
| --- | --- |
| `SW_SOLVER` | This checkout's `String_World` |
| `STRING_WORLD_FEM` | Optional FEM source/build override |
| `SW_PY` | Existing `String_World/env/bin/python`, otherwise active `python3` |
| `SW_OUT` | Sibling `String_World_runs/`, outside the checkout |
| `SW_FEM_OUTPUT` | `$SW_OUT/fem`, for integrated audio/probe runs |
| `SW_SPRING_SRC`, `SW_CS_RUN_SPRING` | Separately built spring-patched FEM source and executable |
| `SW_SHARPA_WAVE` | Path to external Sharpa `wave_01` assets; default `$SW_OUT/dependencies/sharpa-urdf-usd-xml/wave_01` |

The Sharpa MuJoCo hand package, built solvers, CUDA/Blender environments and
untracked historical simulation dumps are external prerequisites. Their absence
must be reported, not replaced with fabricated outputs. A moved task's own
README provides its exact run/evaluation commands and limitations.

## Adding or changing a task

1. Use `Objects/<family>/<task>/` (or an existing object directory). If several
   tasks share a runner, give each task a named README section with a stable task
   ID, its config/assets, invocation and checks. Link it from the family index.
   A family may share helpers, configs and a suite-level runner; do not duplicate
   a simulator. Seeds, camera angles and parameter sweeps stay under their task.
2. Keep a README, task code/runner, configs, evaluation and required small inputs
   together. Document the goal, source/maintainer, solver/backend + build/patches,
   dependencies, input provenance, units/coordinate frames, commands from the
   repository root, output location, success checks and known limitations.
3. Put reusable material/contact/sensor/sound changes and their tests in Solver;
   shared rendering in Rendering; agent orchestration in Harness. A task-specific
   tactile policy is still a task, while a generic force/sensor implementation is
   a simulator extension.
4. Resolve code paths from the checkout or explicit environment variables. Never
   commit a contributor's `/home/...` or `/scratch...` runtime path. Task configs
   may use paths relative to the FEM working directory; `paths.load_json`
   resolves their repository references for Python consumers.
5. Write new raw simulations, captures, caches, models and large result sets
   outside the repository. Curated small evidence may be deliberately committed
   with provenance; large replay payloads use versioned assets and checksums.
   Imported `out/` examples remain historical evidence, not default scientific
   acceptance for a new run.
6. Keep immutable Events, candidate Schema identities, motion timing and source
   boundaries intact. Existing object experience is never automatically loaded
   as a new task's answer. Preserve honest distinctions between contact physics,
   kinematic replay, reconstructed sensing and rendered appearance.

## Commit protocol for people and Codex agents

Codex reads [AGENTS.md](AGENTS.md) automatically when working in this repository.
Read it, the [root README](README.md), this guide and applicable nested instructions before editing. Shared
rules belong in these tracked files, not just in a contributor's private prompt.

Use this commit subject format:

```text
<type>(<scope>): <specific imperative summary>
```

Types: `feat`, `fix`, `refactor`, `docs`, `test`, `chore`. Scopes:
`objects/<family-or-task>`, `solver/fem`, `solver/mpm`, `solver/aero`,
`solver/tactile`, `solver/audio`, `rendering`, `harness`, or `repo`.

```text
feat(objects/bimanual): add force-controlled button task
feat(solver/tactile): expose normal contact force per fingertip
fix(solver/audio): resolve acoustic cache outside the checkout
refactor(repo): consolidate task and simulator directories
```

For implementation or migration commits, include a body using this structure
(the repository also provides [.gitmessage](.gitmessage)):

```text
Changes: What changed and why; identify task vs simulator ownership.
Validation: Exact commands run and their results.
Limits: Tests not run, unavailable assets/builds, or physical-model limitations.
Data: Input/output locations and provenance; state whether recorded results changed.
```

Keep independent solver and task changes in separate commits when possible.
A directory migration may be one coherent commit when imports, scripts and docs
must change together. Preserve contributor ancestry when integrating branches;
do not attribute all imported implementation to the person moving it. Before
committing, review the diff and staged paths, update affected READMEs, and use
`git diff --check`. Never claim physics validation from a syntax check, path
check, replay video or a pre-existing result file. Do not commit generated
checkpoints, virtual environments, caches or raw run directories.

Suggested local template setup: `git config --local commit.template .gitmessage`.
A clone does not automatically install Git hooks or run physics tests; AGENTS.md
is the instruction entry point for Codex, and contributors must run the checks
relevant to their change.

## Validation

From the repository root:

```sh
python -B Objects/validate_repository.py
python -B -m unittest discover -s Objects/tests
```

The layout checks protect source hashes, the four-directory boundary, migrated
imports/paths and existing Event/Schema records. They do not prove physical
correctness. For changes to numerical code, run the affected backend's documented
checks with its required environment/assets, and record commands and outcomes.
For Harness changes, follow its AGENTS.md and validation command.

## Existing object data, replay and Harness

Small records and manifests are in Git. Large exact state/mesh/texture payloads
are versioned [release assets](https://github.com/ExcitedButter/String/releases/tag/objects-20261116)
with SHA-256 verification, installed in each `Objects/<case>/replay/`. See
[Objects](Objects/README.md) for download prerequisites and `--from-dir`.

```sh
export SW_OUT="$(mktemp -d)"
python Objects/fetch_assets.py --all
python Objects/verify_experience.py
python -m pip install -r Rendering/replay/requirements.txt
python Rendering/replay/replay.py rope --output "$SW_OUT/rope.mp4"
```

Original Lab materials use Blender 4.5/bpy. State replay is not physics
resimulation. Existing [migration checks](Objects/validation/full-repository-migration.json)
are historical evidence with their original scope, not results of this directory
integration. Use `python Objects/fetch_assets.py --all --verify` for installed data.

```sh
python -m pip install -e './String_Agent[mujoco,validation]'
bash String_Agent/harness.sh --help
python String_Agent/scripts/validate.py --out /external/path/String_World-validation
```
