# STRING repository guide

[Paper and quick start](README.md) · [Reproduction guide](REPRODUCIBILITY.md) · [Contribution instructions](#commit-protocol-for-people-and-codex-agents)

Choose a directory by the job the code performs. The four maintained areas are
listed below. A task keeps one stable ID across its scenarios and sensor variants.

| Area | Owns | Start here |
| --- | --- | --- |
| [String_World](String_World/README.md) | Physics solvers, sensor models, building and measuring solvers, solver self-evolution | [Solver harness](String_World/harness/README.md) |
| [String_Agent](String_Agent/README.md) | Robot control, planning, delegation, experimental records and analysis | [Robot harness](String_Agent/harness/README.md) |
| [Rendering](Rendering/README.md) | Replay, camera, lighting, compositing, capture and frame jobs | [Rendering harness](Rendering/harness/README.md) |
| [tasks](tasks/README.md) | Individual scenes, policies, inputs, variants, checks, camera presets and curated evidence | [37 task directories](tasks/README.md#task-directory) |

The separate [documentation media](docs/media/world/) directory holds the six animated previews in the project README.

Each task has its own README. Run `python3 -B tasks/run.py --list` to see the
current variants. [Reproduction](REPRODUCIBILITY.md#reproduce-one-task) covers
installation, device selection, numerical trials and replay checks. Shared
engines must be independent of task policies and recorded answers.
The command-line task runner works without rendering.

The [humanoid short-task module](String_Agent/harness/humanoid/GUIDE.md) runs named position commands on a free base. The [O01 basketball task](tasks/basketball/drills/README.md) generates walking, jogging, changes of pace, a two-hand gather and two alternating hand exchanges with a G1 and dual W02 model. The [family runner](tasks/basketball/CONTROLS.md) also compares fixed commands, delayed ball feedback and [whole-body control](tasks/basketball/drills/README.md) on the same initial displacement. Create a fresh draft with `bash String_Agent/harness.sh humanoid new "$SW_OUT/my-task" --task-id my-task`, or select `--profile humanoid_short` in the shared `new` command. Use `humanoid prepare` to snapshot the model and joint keys, then `humanoid run` and `humanoid trace` to simulate and inspect one joint. The [29-axis dribble](tasks/basketball/drills/README.md) uses the same runner. The existing transfer workflow still defaults to the dual YAM and Sharpa setup. The [O01 set shot](tasks/basketball/shot/README.md) uses the same module and records how the fitted motion becomes joint targets and torques.

The [basketball Olympics](tasks/basketball/olympics/README.md) adds three short tasks, a continuous running dribble with two hand changes and a pull-up, and a one-on-one finish. Use `bash tasks/basketball/olympics.sh all` to generate commands from the static robot, run the humanoid harness for each player and check the two robots together in a native 142-axis simulation.

The [interactive robot arm design bench](tasks/robot_arm_lab/README.md) runs MuJoCo dynamics in a standalone browser file. It includes Franka Panda, UFACTORY Lite 6 and an editable six-axis design. The [robotics backend](String_World/solvers/mujoco/README.md) compiles arm models, restores integration state and checks independent TCP measurements.

## Current layout

```text
String_World/
  solvers/       FEM, MPM, AERO, mujoco, realtime, reduced_cpu
  harness/       adapters, aero, fem, mpm, measurements, self_evolution
  sensors/       audio, tactile
String_Agent/
  harness/       humanoid, robot_arm, manipulation, subagents and shared workflow
Rendering/
  source/        preserved upstream rendering code
  harness/       shared scene, replay and rendering workflows
  viewers/       interactive inspection and WebGL stages
tasks/
  <id>/          one task with its own variants and README
```

Use [String_World/paths.py](String_World/paths.py) for portable Python paths
and [String_World/env.sh](String_World/env.sh) for shell commands. `harness.sh`
in each of `String_Agent` and `String_World` is a launcher. Its implementation
and documentation live under the corresponding `harness/` directory.

[Manipulation](String_Agent/harness/manipulation/README.md) covers actions and
diagnostics for objects such as cloth and rope. A solver adapter translates a
scene, contact force or state at an engine boundary. Those adapters live in
[String_World](String_World/harness/adapters/README.md). The
[self-evolution harness](String_World/harness/self_evolution/GUIDE.md)
generates and checks numerical methods. Its optional presentation tools live
under [Rendering](Rendering/harness/self_evolution/).

## How the simulator is organized

Paths within each engine section are relative to `String_World/solvers/`.
The [MuJoCo backend](String_World/solvers/mujoco/README.md) compiles robot
models, restores integration states and checks forward kinematics. The
[robot control harness](String_Agent/harness/README.md) decides what to do.

**[Realtime](String_World/solvers/realtime/README.md)** uses the original
physical variants and their own clocks. Use `python3 -B tasks/run.py --realtime --list`
to see which scenes expose an independent particle count. Water and snow
accept `--per-cell`. The [reduced CPU example](String_World/solvers/reduced_cpu/README.md)
retains the earlier six-component demonstration and its own presets.

**FEM — deformable solids, shells, strings and contact.** The C++20/CUDA solver
lives in `FEM/src/`: `fem/` contains deformation models, `strings/` the vibrating
string module, `contact/` and `ccd/` contact/collision handling, `solver/` and
`linsys/` nonlinear and linear solves, `scene/` scene descriptions, and `io/`,
`geometry/`, `gpu/`, `core/`, `libculbvh/` support these layers. `app/cs_run/` is
the headless entry point; `app/cs_view/` is the interactive viewer. `app/config/`,
`asset/`, `tool/`, `doc/` contain the original solver's examples and tooling.
New managed task applications go under `tasks/`, rather than adding another
independent demo tree to the solver.

**MPM — particles, grid transfers and material models.**
`MPM/mpm_solver_warp.py` implements the Warp solver; `mpm_utils.py` contains
material/transfer kernels, `rigid_shell.py` rigid shell colliders, and
`coupling.py` / `hand_boundary.py` couple boundaries and hands. Existing examples
cover bread fracture, elastoplastic snow and weakly compressible water. See the
[MPM README](String_World/solvers/MPM/README.md) for assumptions and checks.
[MPM/extensions/](String_World/solvers/MPM/extensions/README.md) adds surface tension
with wall adhesion and cup/cone shell colliders beside the pinned files; the
[pipette pour](tasks/cell_culture/pour/README.md) uses them.

**AERO — coupled deformable shells and incompressible air.** `AERO/src/air/` wraps
the air library, `src/cirrus/` contains the retained adaptive flow implementation,
and `src/couple/` couples it to the shell/contact solver. Entries are
`app/air_run/`, `app/aero_run/`, `app/aero_view/`; `test/` covers air and coupling.
This backend has its own build/platform history: do not assume the FEM build also
builds AERO. See the [AERO README](String_World/solvers/AERO/README.md).

**Tactile sensing** models the forces a fingertip would measure.
`sensors/tactile/backends/fem/{tacmap,raycast,hand,tactile_from_run}.py` converts saved FEM hand and
string states into Tacmap images. Its normal force reconstruction includes the
elastic normal term; it does not recover unrecorded tangential/damping terms or
make the historical kinematic hand dynamically coupled. `sensors/tactile/backends/mujoco/`
contains the MuJoCo hand/sensor adapter (`tm.py`), Tacmap model (`tacmap.py`) and
pinch IK (`pinch.py`). It uses MuJoCo contact forces; it is an independent Tacmap
implementation, not Sharpa's unreleased MuJoCo sensor. The scenarios using these
APIs belong in `tasks/<id>/tactile/`.

**Audio** covers acoustic response and signal synthesis.
`sensors/audio/physaudio.py` implements modal sound, Hertz impacts, plate response and
room acoustics; `sensors/audio/binaural.py` provides the shared head-shadow/delay and
resonator models. Task-specific impacts, trajectories, synthesis orchestration,
labels and ablations stay under each `tasks/<id>/`. The original harp soundboard
model remains part of the retained FEM implementation.

**Bimanual solver extensions are explicit.**
`FEM/extensions/bimanual/compliant_hand.py` implements reusable force-capped
compliant fingers. Its `patches/` contains the spring, buckle and checkpoint
solver deltas required by particular tasks. These patches are not silently
applied to the stock solver, and the binaries are not included. A task must name
its required patch/build in its README. The policy, hidden scene variation and
evaluation remain under `tasks/<task>/`.

**Source provenance stays checkable.** The original solver snapshot is indexed in
`String_World/solvers/String_World-solver-files.json`. Its source,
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
| [VVeiCao](https://github.com/VVeiCao) | 15 bimanual tasks, policies, task checks and 33 demonstration videos; compliant-finger extensions and solver patches | [tasks](tasks/BIMANUAL.md), [FEM extensions](String_World/solvers/FEM/extensions/bimanual/README.md), [Rendering/harness/bimanual](Rendering/harness/bimanual/) |
| [wx83](https://github.com/wx83) | Harp plucks and audio scenarios; physical acoustics and binaural models; FEM tactile reconstruction, string probes, ten MuJoCo tactile scenes and curated outputs | [Audio tasks](tasks/AUDIO.md), [Tactile tasks](tasks/TACTILE.md), [Audio](String_World/sensors/audio/README.md), [Tactile](String_World/sensors/tactile/README.md) |
| [ZiXuanVickyLu](https://github.com/ZiXuanVickyLu) | FEM vibrating strings, harp soundboard/cavity and plastic bending; MPM snowball, water pour, surface tension and the pipette pour re-simulation; AERO shell-air coupling import | [FEM](String_World/solvers/FEM/README.md), [MPM](String_World/solvers/MPM/README.md), [AERO](String_World/solvers/AERO/README.md) |
| [SenmiaoORZ](https://github.com/SenmiaoORZ) | Consolidation of Harness, solver, rendering and seven object asset libraries; individual physical Schema records | [Harness](String_Agent/README.md), [tasks](tasks/README.md), [Rendering](Rendering/README.md) |
| [Zhi Cao / ExcitedButter](https://github.com/ExcitedButter) (also recorded as Zhi) | Initial shared FEM/MPM repository, project rename, feature-branch integration, portable paths, repository architecture and contributor documentation | Repository setup, [migration manifest](tasks/layout-migration.json), [AGENTS.md](AGENTS.md) and shared path support |

The imported FEM/MPM/AERO implementations retain their own upstream provenance.
See the [solver source boundary](String_World/README.md#source-boundary)
and the backend license notices. Recorded videos and numerical results are
historical evidence; merging their commits is not a new physics validation.

## Get the source and resolve paths

```sh
git clone https://github.com/ExcitedButter/String.git
cd String
source String_World/env.sh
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

`tasks/run.py <id> --setup` installs managed dependencies outside the checkout.
The [environment table](REPRODUCIBILITY.md#environments-and-external-data)
lists each profile. CUDA and Blender installations, the optional original
production records and the external source required by the legacy AL adapter
remain separate prerequisites for their respective workflows.

## Adding or changing a task

1. Use `tasks/<id>/` and add its README to the task directory. A shared
   runner can serve multiple tasks. Keep seeds, parameter sweeps, sensor
   variants and camera angles under their task.
2. Keep a README, task code/runner, configs, evaluation and required small inputs
   together. Document the goal, source/maintainer, solver/backend + build/patches,
   dependencies, input provenance, units/coordinate frames, commands from the
   repository root, output location, success checks and known limitations.
3. Put reusable material, contact, sensor and sound changes and their tests in
   `String_World`. Put shared rendering in `Rendering` and robot orchestration in
   `String_Agent`. A task-specific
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
python -B tasks/validate_repository.py
python -B -m unittest discover -s tasks
```

The layout checks protect source hashes, the four-directory boundary, migrated
imports/paths and existing Event/Schema records. They do not prove physical
correctness. For changes to numerical code, run the affected backend's documented
checks with its required environment/assets, and record commands and outcomes.
For Harness changes, follow its AGENTS.md and validation command.

## Existing object data, replay and Harness

The [public replay archives](https://github.com/ExcitedButter/String/releases/tag/objects-20261116)
hold large mesh, state and texture payloads. The launcher verifies their SHA-256
digests before reading the surfaces. Its cache is `$SW_OUT/replays/<id>/replay/`.
For offline archive parts see [replay setup](REPRODUCIBILITY.md#download-only-the-cases-you-need).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py rope --setup
python3 -B tasks/run.py rope --check
python3 -B tasks/run.py rope
python3 -B tasks/verify_experience.py
```

A recording preserves the motion and performs zero dynamics steps.
[Historical migration checks](Rendering/harness/replay/verification/full-repository-migration.json)
cover the original replay import. For fresh robot experiments, see the
[agent workspace guide](REPRODUCIBILITY.md#create-an-agent-workspace).

```sh
python3 -m pip install -e '.[mujoco,validation]'
bash String_Agent/harness.sh --help
python3 -B String_Agent/harness/validate.py --out "$SW_OUT/agent-validation"
```
