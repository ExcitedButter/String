# Reproducing STRING

[Overview](README.md) · [Paper tasks](#paper-tasks) · [Replay](#render-a-replay) · [Agent](#create-an-agent-workspace) · [Solvers](#run-a-simulation) · [Checks](#check-a-checkout)

A replay reads recorded states. A simulation recomputes the dynamics of a specified scene. A hardware evaluation measures outcomes on a physical robot. The commands below say which of these they run and what to expect.

Use a Linux shell at the root of the checkout. The examples use Python 3.11. Keep new runs and environments outside the source tree.

```sh
export SW_OUT="$HOME/string-runs"
mkdir -p "$SW_OUT"
git rev-parse HEAD
```

## Paper tasks

The [paper](https://arxiv.org/abs/2611.39251) reports 20 real-robot trials per task. The [project page](https://excitedbutter.github.io/STRING_web/#qualitative) shows examples. These percentages come from the paper. The last column identifies the specific resource available in this release.

| Task | Robot success | Available here |
| --- | ---: | --- |
| Knot a rope | 65% | [Rope records](tasks/rope/experience/README.md) and `rope` replay |
| Tie a shoelace | 25% | [Shoelace records](tasks/shoelace/experience/README.md) and `shoelace` replay |
| Fold a T-shirt | 60% | [Cloth records](tasks/cloth/experience/README.md) and `cloth` replay |
| Shuffle cards | 80% | [Shuffle records](tasks/shuffle/experience/README.md) and `shuffle` replay |
| Fold a paper plane | 30% | [Shell model and plastic bending](String_World/FEM/README.md) · no separate folding replay |
| Fold a paper box | 40% | [Box records](tasks/box/experience/README.md) and `box` replay |
| Use a pipette | 40% | [Pipette records](tasks/B13/experience/README.md) and `B13` replay |
| Cut and serve bread | 65% | [Bread records](tasks/bread/experience/README.md) and `bread` replay |
| Make a snowball | 65% | [MPM example](String_World/MPM/run_snowball.py) and [checks](String_World/MPM/check_snow.py) |
| Fly a paper plane with a hair dryer | 30% | [Shell–air solver and launch scene](String_World/AERO/README.md) |
| **Mean over ten tasks** | **50.0%** | [Evaluation and comparisons](https://excitedbutter.github.io/STRING_web/#results) |

The task libraries contain selected simulation states and research records. They do not provide all 200 raw robot trials or a single command to reproduce the hardware study. The additional [humanoid](tasks/basketball/CONTROLS.md) and [robot arm](tasks/robot_arm_lab/README.md) examples are outside this ten-task average.

### Follow one physical schema

1. Start with the [bread history](tasks/bread/experience/HISTORY.md). The knife can finish the cut before a later attempt to lift the two pieces fails.
2. Read [the candidate schema](tasks/bread/experience/schemas/bread_cut_not_sustained_carry.json). It identifies the evidence, diagnostic signals, known limits and transfer hypothesis.
3. Follow its `event_id` values through the [event index](tasks/bread/experience/event-index.json). Inspect the referenced samples and their source time ranges.
4. Run `python3 -B tasks/verify_experience.py`. This checks stored references and numerical consistency. Whether the schema transfers to another object remains an experimental question.

Each object also has a local HTML view under `tasks/<case>/experience/index.html`. Read about [how these records are formed](String_Agent/docs/EVENTS.md) or browse the [complete object index](tasks/README.md#object-replay-and-experience-libraries).

## Render a replay

### Download only the cases you need

Use a clean checkout with the corresponding [manifest](tasks/downloads.json). The [public object release](https://github.com/ExcitedButter/String/releases/tag/objects-20261116) contains 18 archive parts, seven file manifests and two historical catalog files. The version in Git selects the correct files and any recorded metadata overrides.

| Case | Approximate download | Archive parts |
| --- | ---: | ---: |
| `box` | 59 MB | 1 |
| `rope` | 119 MB | 1 |
| `B13` (pipette) | 328 MB | 1 |
| `shoelace` | 519 MB | 1 |
| `shuffle` | 689 MB | 1 |
| `cloth` | 1.14 GB | 2 |
| `bread` | 7.06 GB | 11 |

```sh
python3 -B tasks/fetch_assets.py box
python3 -B tasks/fetch_assets.py box --verify
```

The second command should print `box: already verified`. Replace `box` with several names or `--all` to get more cases. Downloading all seven transfers 9.92 GB. Allow room for the parts and the unpacked data at the same time. About 20 GB of free space beyond the checkout is a useful allowance for a full installation.

The installer checks SHA-256 before installation, verifies each unpacked member, and stops if an existing file conflicts. It keeps the recorded state next to its object under `tasks/<case>/replay/`. For an offline copy, use `--from-dir /path/to/release-parts`. If you hit GitHub's anonymous API limit, the installer can read an existing `GH_TOKEN` or `GITHUB_TOKEN` from the environment.

### Make a short preview

```sh
python3 -m venv "$SW_OUT/replay-env"
. "$SW_OUT/replay-env/bin/activate"
python -m pip install -r Rendering/replay/requirements.txt
python -B Rendering/replay/replay.py box --frames 0,450,899 --output "$SW_OUT/box.mp4"
```

On a headless Linux system, choose a working OpenGL backend before invoking the renderer. An EGL installation can use `export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl`. With OSMesa installed, use `export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa` instead. The preview uses MuJoCo 3.3.7.

Inspect `$SW_OUT/box.render.json`. The preview should contain 3 frames at 30 fps and report `dynamics_steps` equal to 0. For the entire 900-frame sequence, run

```sh
python -B Rendering/replay/replay.py box --output "$SW_OUT/box-full.mp4"
```

[Blender replay](Rendering/replay/README.md) restores the recorded materials and lighting. The simplified preview and Blender share the recorded state sequence. Rendering differences can arise from materials, cameras and hardware.

## Create an agent workspace

The harness creates an external workspace for a new task. The following commands set up the CLI and write a draft. They do not start a robot or a training job.

```sh
python3 -m venv "$SW_OUT/agent-env"
. "$SW_OUT/agent-env/bin/activate"
python -m pip install "numpy>=1.24,<3"
export H4D_PYTHON="$(command -v python)"
bash String_Agent/harness.sh --help
bash String_Agent/harness.sh new "$SW_OUT/first-task" --object-id demo
```

Choose a fresh task directory each time. Review `TASK.md`, `task.json`, `inputs.json` and `runtime.json` inside that directory. See [the workflow](String_Agent/docs/PIPELINE.md), [simulation queries](String_Agent/docs/SIMULATOR.md) and [state contract](String_Agent/docs/STATE_CONTRACT.md) before supplying task-specific inputs.

For the [humanoid profile](String_Agent/docs/HUMANOID.md) and the complete synthetic checks, use a **separate environment from the replay renderer**. From the active agent environment, run

```sh
python -m pip install "mujoco==3.7.0" "scipy>=1.10" "PyYAML>=6"
bash String_Agent/harness.sh new "$SW_OUT/g1-example" --object-id g1-example --profile humanoid_short
bash String_Agent/harness.sh humanoid --help
python -B String_Agent/scripts/validate.py --out "$SW_OUT/agent-check"
```

Use a new output path for each validation. The receipts are `validation.json` and `tests.txt`. This suite exercises synthetic mechanics, command flow and packaging. The [configuration](String_Agent/pyproject.toml) also supports package installation with the `mujoco` or `humanoid` extra. Select one MuJoCo version per environment.

## Run a simulation

Each backend has its own dependencies and entry points. Use the build specified by the task. Record the commit, selected backend, model inputs, camera, material parameters and any solver patches with new results.

| Goal | Start here | What to check |
| --- | --- | --- |
| Test contact on a CPU | [Filament extension](String_World/FEM/extensions/filament_contact/README.md) | Run the contact tests and, for the optional build, the moving-guide tests. |
| Simulate elastic contact and shells | [FEM](String_World/FEM/README.md) and [bimanual tasks](tasks/BIMANUAL.md) | Match the task's solver build and patch set. |
| Model snow, fracture or liquids | [MPM](String_World/MPM/README.md) and [material extensions](String_World/MPM/extensions/README.md) | Use the corresponding material and contact checks. |
| Couple a paper plane to air | [AERO](String_World/AERO/README.md) | Check both the shell and air builds and their coupling. |
| Work with sound and touch | [Acoustics](String_World/Audio/README.md) and [tactile models](String_World/Tactile/README.md) | Identify which signals come from native forces and which are reconstructed. |
| Inspect a robot model | [Robotics](String_World/Robotics/README.md) and [arm bench](tasks/robot_arm_lab/README.md) | Compare browser and native poses. Keep synthetic checks separate from measured calibration. |

## Check a checkout

```sh
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
```

The validator checks 1,613 pinned solver files, 184 retained rendering sources and the seven object libraries. A successful check establishes file identity, layout and record consistency. Consult the [repository guide](GUIDE.md#validation) for numerical regression and contribution requirements.

In a Git checkout, the documentation and script scans cover tracked files and
new source files. Git-ignored local archives and run outputs stay outside those
scans. A source ZIP works without Git history. Only the test that compares
files against the original upstream commits requires a full clone.
