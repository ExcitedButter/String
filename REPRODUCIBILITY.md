# Reproducing STRING

[Overview](README.md) · [Paper tasks](#paper-tasks) · [Replay](#render-a-replay) · [Agent](#create-an-agent-workspace) · [Solvers](#run-a-simulation) · [Checks](#check-a-checkout)

A replay reads recorded states. A simulation recomputes the dynamics of a specified scene. A hardware evaluation measures outcomes on a physical robot. The commands below say which of these they run and what to expect.

Use a Linux shell at the root of the checkout. The examples use Python 3.11. Keep new runs and environments outside the source tree.

```sh
export SW_OUT="$HOME/string-runs"
mkdir -p "$SW_OUT"
git rev-parse HEAD
```

## Reproduce one task

Use a checkout containing [tasks/run.py](tasks/run.py) and install `uv` on
`PATH`. The launcher itself uses only the Python standard library. Run the
following from the repository root. For a different task, replace `box`
throughout, including during setup.

```sh
python3 -B tasks/run.py --list
python3 -B tasks/run.py box --plan
python3 -B tasks/run.py box --setup
python3 -B tasks/run.py box --check
python3 -B tasks/run.py box
```

| Option | Effect |
| --- | --- |
| `--list` | Show stable task IDs and variants, default first |
| `--plan` | Print the exact commands and expected files with `RUN` as a directory placeholder |
| `--setup` | Create or reuse the profile under `$SW_OUT/envs`, install locked model inputs and compile the chosen FEM build when needed |
| `--check` | Check interpreter packages, local models, tools and visible device settings. Runtime failures such as a hung driver still require a real run. |
| `--prepare` | Limit setup, checks or execution to CPU input generation and fixture checks. Recordings may download their payload. |
| `--out PATH` | Use a new directory outside the checkout. Existing directories are refused. |
| `--exact` | Fail the tactile comparison if any array differs from the archive |
| `--records-root DIR` | Read the original W2 numeric records for a trajectory or film check, full harp performance or card solve. See the [local transfer guide](tasks/README.md#transfer-the-original-numerical-records). |
| `--film-root DIR` | Use local reference clips for a read-only `film` check |
| `--reuse-device` | Keep a CUDA context across supported [segmented FEM policies](tasks/BIMANUAL.md) or independent audio batches. Use it for setup, check and simulation. |

Use the same `--variant` and `--prepare` options across setup, check and execution.
For example, `python3 -B tasks/run.py battery --setup --prepare` installs the CPU
preparation dependencies. `python3 -B tasks/run.py battery --prepare` builds the
dry motion. Later run setup without `--prepare` before the full solve.

### Results

Each invocation that runs a task prints the new directory under
`$SW_OUT/reproductions/<id>/`. Inside, `receipt.json` lists the variant,
versions, commands, per-stage logs, status, expected products and their hashes.
A failed step returns a nonzero status. Check `logs/` first, then any solver
log named in the task guide. Use a fresh run directory to retry.
`prepared` means the CPU preparation finished. `completed` means the named
workload and its checks ran to completion. A valid control can fail to grasp
an object. Compare task scores and ground truth separately. For touch, read
`arrays_equal` and `comparison.json` before claiming numerical agreement.

### Audit existing runs

To execute related runs and audit them together, use the [suite
commands](tasks/README.md#check-a-group-of-tasks). The [safety and reproduction
report](SAFETY_CHECK.md) separates input preparation, reconstruction, dynamics,
control timing and contact measurements.

Run the audit on one or more external directories. It reads saved receipts
and recomputes the required output paths from the current checkout. It never
executes the commands in the receipts.

For an optional `water_pour --variant robot --wall-tick` capture, the audit
also checks that the recorded numeric tick agrees between capture and
analysis, and that the step range in `wall.json` matches the solver metadata.
The saved states and both reports are covered by the output digests.

```sh
python3 -B tasks/audit.py "$SW_OUT/reproductions" --out "$SW_OUT/audit.json"
python3 -B tasks/audit.py "$SW_OUT/reproductions" --require defaults --strict-source
```

Every failed, interrupted or invalid run in a selected tree causes a nonzero
exit. Use individual successful run directories to audit a specific retry.
Each group counts distinct task and variant pairs once.

| Additional requirement | What must be covered |
| --- | --- |
| `--require inputs` | Every variant has a prepared or completed run |
| `--require defaults` | All 37 default workflows completed |
| `--require references` | All six published clips decoded and checked |
| `--require trajectories` | All six CPU reconstructions of shot times and measurements completed |
| `--require full-trajectories` | All six use the [production records](tasks/README.md#transfer-the-original-numerical-records) and full numerical checks. No clips are needed. |
| `--require archive` | All six clip checks include the original record digests and all six reconstructions include their production measurements |
| `--require shots` | Each shot's named experiment or reconstruction completed |
| `--require all` | All variants completed, including comparisons and controls |

The audit checks stage completion, declared results, sizes and SHA-256
digests. It reports old logs without digests and changes to recorded source
files. Add `--strict-source` to reject source changes. Historical touch
comparisons must be exact to pass the audit. The report checks consistency
of local files. It cannot certify who generated them, hash every intermediate
state, guarantee a successful grasp, or demonstrate pixel agreement with a
film. The knife experiment reconstructs the saved trajectory without running
dynamics. For clip-specific limits see [the six measurements](tasks/README.md#six-string-world-shots).

### Environments and external data

[Runtime definitions](tasks/runtime.py) separate incompatible Python packages.
With `--setup`, touch and AERO use Python 3.12. Other simulation profiles use 3.11. Select an existing
interpreter with `--python /path/to/python3.11`. For an existing manual environment
set `SW_PY` before running `--check`. The matching managed environment takes
precedence when present. Use a separate `SW_OUT` to compare environments.

| Profile | Primary versions | Additional requirements |
| --- | --- | --- |
| `recording` | MuJoCo 3.3.7, NumPy 2.4.6 | Public release archives or offline parts |
| `film` | NumPy 2.4.6 | FFmpeg and ffprobe on PATH for full in-memory decoding, existing reference clips or internet access |
| `numeric` | NumPy 2.4.6, SciPy 1.17.1 | CPU trajectory reconstruction |
| `robot` | MuJoCo 3.7.0, NumPy 2.4.6, SciPy 1.17.1 | Arm model blobs or Node.js and matching MuJoCo WASM for basketball controls |
| `touch` | MuJoCo 4.0.1, NumPy 2.5.2, SciPy 1.18.1 | [Pinned Wave hand meshes](String_World/sensors/tactile/backends/mujoco/wave.json) |
| `filament` | NumPy 1.26.4, SciPy 1.15.3, pybind11 3.1.0 | C++ compiler, Eigen 3 headers under `EIGEN` or `/usr/include/eigen3` for the friction study |
| `aero` | [Plane tools](String_World/solvers/AERO/tool/plane/uv.lock), NumPy 2.5.3, SciPy 1.18.1 | CUDA toolkit, GCC, CMake ≥ 3.26, Ninja and zlib headers for the coupled run |
| `mpm` | [Frozen MPM environment](String_World/solvers/MPM/uv.lock), Warp 1.16.0, Newton 1.5.1, PyTorch 2.13.0 | NVIDIA GPU for dynamics |
| `fem` | [Frozen solver environment](String_World/solvers/FEM/uv.lock) with Newton 1.6.0 and Warp 1.17.0 | NVIDIA GPU and CUDA toolkit, C++20, CMake, Ninja, Git, patch and zlib headers for full FEM runs |

Setup uses the network for missing packages, build dependencies and model
inputs. Keep `$SW_OUT/dependencies`, `$SW_OUT/build` and `$SW_OUT/replays` to
reuse verified inputs. Existing overrides include `SW_SHARPA_WAVE`,
`SW_ARM_ASSETS` and `MJ_WASM`. Supply `--wasm-archive PATH` to install a local
package for `basketball --variant controls`. For GPU builds and offline sources
see [bimanual setup](tasks/BIMANUAL.md#building-the-solver).

## Paper tasks

The [paper](https://arxiv.org/abs/2611.39251) reports 20 real-robot trials per task. The [project page](https://excitedbutter.github.io/STRING_web/#qualitative) shows examples. These percentages come from the paper. The last column identifies the specific resource available in this release.

| Task | Robot success | Available here |
| --- | ---: | --- |
| Knot a rope | 65% | [Rope records](tasks/daily_life/rope/experience/README.md) and `rope` replay |
| Tie a shoelace | 25% | [Shoelace records](tasks/daily_life/shoelace/experience/README.md) and `shoelace` replay |
| Fold a T-shirt | 60% | [Cloth records](tasks/daily_life/cloth/experience/README.md) and `cloth` replay |
| Shuffle cards | 80% | [Shuffle records](tasks/daily_life/shuffle/experience/README.md) and `shuffle` replay |
| Fold a paper plane | 30% | [Shell model and plastic bending](String_World/solvers/FEM/README.md) · no separate folding replay |
| Fold a paper box | 40% | [Box records](tasks/daily_life/box/experience/README.md) and `box` replay |
| Use a pipette | 40% | [Pipette records](tasks/daily_life/cell_culture/experience/README.md) and `cell_culture` replay |
| Cut and serve bread | 65% | [Bread records](tasks/daily_life/bread/experience/README.md) and `bread` replay |
| Make a snowball | 65% | [MPM example](String_World/solvers/MPM/run_snowball.py) and [checks](String_World/solvers/MPM/check_snow.py) |
| Fly a paper plane with a hair dryer | 30% | [Shell–air solver and launch scene](String_World/solvers/AERO/README.md) |
| **Mean over ten tasks** | **50.0%** | [Evaluation and comparisons](https://excitedbutter.github.io/STRING_web/#results) |

The task libraries contain selected simulation states and research records. They do not provide all 200 raw robot trials or a single command to reproduce the hardware study. The additional [humanoid](tasks/Olympics/basketball/CONTROLS.md) and [robot arm](tasks/daily_life/robot_arm_lab/README.md) examples are outside this ten-task average.

### Follow one physical schema

1. Start with the [bread history](tasks/daily_life/bread/experience/HISTORY.md). The knife can finish the cut before a later attempt to lift the two pieces fails.
2. Read [the candidate schema](tasks/daily_life/bread/experience/schemas/bread_cut_not_sustained_carry.json). It identifies the evidence, diagnostic signals, known limits and transfer hypothesis.
3. Follow its `event_id` values through the [event index](tasks/daily_life/bread/experience/event-index.json). Inspect the referenced samples and their source time ranges.
4. Run `python3 -B tasks/verify_experience.py`. This checks stored references and numerical consistency. Whether the schema transfers to another object remains an experimental question.

Each object also has a local HTML view under `tasks/daily_life/<case>/experience/index.html`. Read about [how these records are formed](String_Agent/harness/docs/EVENTS.md) or browse the [complete object index](tasks/README.md#object-replay-and-experience-libraries).

## Render a replay

### Download only the cases you need

Use a clean checkout with the corresponding [manifest](tasks/downloads.json). The [public object release](https://github.com/ExcitedButter/String/releases/tag/objects-20261116) contains 18 archive parts, seven file manifests and two historical catalog files. The version in Git selects the correct files and any recorded metadata overrides.

| Case | Approximate download | Archive parts |
| --- | ---: | ---: |
| `box` | 59 MB | 1 |
| `rope` | 119 MB | 1 |
| `cell_culture` (pipette) | 328 MB | 1 |
| `shoelace` | 519 MB | 1 |
| `shuffle` | 689 MB | 1 |
| `cloth` | 1.14 GB | 2 |
| `bread` | 7.06 GB | 11 |

```sh
python3 -B tasks/run.py box --setup
python3 -B tasks/run.py box
python3 -B tasks/fetch_assets.py box --verify --root "$SW_OUT/replays"
```

The default cache is `$SW_OUT/replays/<id>/replay/`. The download tool
verifies archive parts, extracted files and committed metadata overrides
before the reader checks every pose and mesh. It releases temporary parts
as it streams the archive. The seven downloads total about 9.92 GB.
Budget space for unpacked data plus a temporary part. Use `--from-dir PATH`
with local release parts, or `--replay-root PATH` with an existing external
cache. A GitHub token in `GH_TOKEN` or `GITHUB_TOKEN` is optional for API limits.

The legacy downloader accepts `--all` and defaults to `tasks/` without
`--root`. Use the explicit external root for a clean checkout.
[Optional replay rendering](Rendering/harness/replay/README.md) reads
recorded surfaces. The numerical reader needs no display or graphics context.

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

Choose a fresh task directory each time. Review `TASK.md`, `task.json`, `inputs.json` and `runtime.json` inside that directory. See [the workflow](String_Agent/harness/docs/PIPELINE.md), [simulation queries](String_Agent/harness/docs/SIMULATOR.md) and [state contract](String_Agent/harness/docs/STATE_CONTRACT.md) before supplying task-specific inputs.

For the [humanoid profile](String_Agent/harness/humanoid/GUIDE.md) and the complete synthetic checks, use a **separate environment from the replay renderer**. From the active agent environment, run

```sh
python -m pip install "mujoco==3.7.0" "scipy>=1.10" "PyYAML>=6"
bash String_Agent/harness.sh new "$SW_OUT/g1-example" --object-id g1-example --profile humanoid_short
bash String_Agent/harness.sh humanoid --help
python -B String_Agent/harness/validate.py --out "$SW_OUT/agent-check"
```

Use a new output path for each validation. The receipts are `validation.json` and `tests.txt`. This suite exercises synthetic mechanics, command flow and packaging. The [configuration](pyproject.toml) also supports package installation with the `mujoco` or `humanoid` extra. Select one MuJoCo version per environment.

## Run a simulation

Each backend has its own dependencies and entry points. Use the build specified by the task. Record the commit, selected backend, model inputs, camera, material parameters and any solver patches with new results.

| Goal | Start here | What to check |
| --- | --- | --- |
| Test contact on a CPU | [Filament extension](String_World/solvers/FEM/extensions/filament_contact/README.md) | Run the contact tests and, for the optional build, the moving-guide tests. |
| Simulate elastic contact and shells | [FEM](String_World/solvers/FEM/README.md) and [bimanual tasks](tasks/BIMANUAL.md) | Match the task's solver build and patch set. |
| Model snow, fracture or liquids | [MPM](String_World/solvers/MPM/README.md) and [material extensions](String_World/solvers/MPM/extensions/README.md) | Use the corresponding material and contact checks. |
| Couple a paper plane to air | [AERO](String_World/solvers/AERO/README.md) | Check both the shell and air builds and their coupling. |
| Work with sound and touch | [Acoustics](String_World/sensors/audio/README.md) and [tactile models](String_World/sensors/tactile/README.md) | Identify which signals come from native forces and which are reconstructed. |
| Inspect a robot model | [Robotics](String_World/solvers/mujoco/README.md) and [arm bench](tasks/daily_life/robot_arm_lab/README.md) | Compare browser and native poses. Keep synthetic checks separate from measured calibration. |

## Check a checkout

```sh
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
```

The validator checks 1,477 pinned solver files, 184 retained rendering sources and the seven object libraries. A successful check establishes file identity, layout and record consistency. See [how to contribute a task](README.md#how-to-contribute-a-task) and the [validation requirements](AGENTS.md#before-completing-a-change).

In a Git checkout, the documentation and script scans cover tracked files and
new source files. Git-ignored local archives and run outputs stay outside those
scans. A source ZIP works without Git history. Only the test that compares
files against the original upstream commits requires a full clone.
