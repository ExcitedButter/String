# Basketball · O01

[Demo 01 · A1](videos/A1.mp4) · [Demo 02 · A2](videos/A2.mp4) · [Demo 03 · A3](videos/A3.mp4) · [Demo 04 · A4](videos/A4.mp4) · [Demo 05 · A5](videos/A5.mp4) · [Run review](../../README.md#task-directory)

Replay the eight G1 and Sharpa W02 basketball clips or inspect either half of the
one-on-one sequence. The [film collection](https://excitedbutter.github.io/STRING_web/real-world.html?lang=en&group=olympics#reel-a1)
uses the same A1–A8 identifiers. This directory includes the articulated scene,
the measured traces and all 2,915 display poses. A fresh checkout is sufficient
for the frame inspector.

See [humanoid control](../../../String_Agent/harness/humanoid/README.md#basketball) for the shared motion and contact analysis tools.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py basketball --setup
python3 -B tasks/run.py basketball --check
python3 -B tasks/run.py basketball
```

The default `recording` variant checks all eight clips and 2,915 poses using
MuJoCo 3.7.0. Read `recording.json` for each clip's maximum height error
and frame count, including the 608-pose special sequence. The reported
error covers every height column checked against forward kinematics.
Select a variant on all three commands to run an additional experiment.

- `--variant controls` uses Node.js and the pinned WASM package for a walk
  and set shot. Inspect `O01/walk/score.json` and `O01/shot-scheduled/evidence/check.json`.
- `--variant olympics` runs and verifies [five G1 sequences](olympics/README.md).
  Inspect `O01/olympics/all/suite.json`.
- `--variant audio` uses stock FEM on CUDA to synthesize seven listening angles.
  Inspect `basketball/audio/out/bb_labels.json` and [the audio protocol](../../AUDIO.md#task-index).

Read `receipt.json` and `logs/` in the printed run directory.

## Quick start

Run from the repository root with Python 3.11 or newer.

~~~bash
python -B tasks/Olympics/basketball/verify.py
python -B Rendering/harness/replay/basketball.py A1 --frame 135
python -B -m unittest discover -s tasks/Olympics/basketball
~~~

Frame 135 is 2.70 seconds into A1. The inspector prints the source tick, robot
base and ball positions in metres, and all 71 named joint angles in radians.
The original 500 Hz clock can jump backwards during a slow replay.

For the graphical player and forward kinematics, use MuJoCo 3.7.0 and NumPy
(tested with 2.4.6). The optional still exporter uses Pillow and a working
OpenGL context. Set `SW_OUT` to an external output directory first.

~~~bash
python -B tasks/Olympics/basketball/verify.py --kinematics
python -B Rendering/harness/replay/basketball.py A2 --play
python -B Rendering/harness/replay/basketball.py Special --frame 360 --play
python -B Rendering/harness/replay/basketball.py A3 --frame 90 --still
~~~

The desktop viewer starts at the selected zero-based frame. Press Space to
pause or resume, and the arrow keys to step. Drag to orbit. The blue skeleton
uses the recorded link centres of the fictional adult player 37. The still
command writes `$SW_OUT/basketball/A3-0090.png` and refuses to overwrite it.

## Tasks and inputs

| ID | Action | Frames | Measurements | Recorded pose |
| --- | --- | ---: | --- | --- |
| [A1](A1_pullup/A1-motion.json) | Between the legs to pull-up | 234 | [CSV](A1_pullup/ABD-A1-motion.csv) | [G1](A1_pullup/poses.csv) |
| [A2](A2_layup/A2-motion.json) | Crossover to layup | 291 | [CSV](A2_layup/ABD-A2-motion.csv) | [G1](A2_layup/poses.csv) |
| [A3](A3_double_change/A3-motion.json) | Double change | 164 | [CSV](A3_double_change/ABD-A3-motion.csv) | [G1](A3_double_change/poses.csv) |
| [A4](A4_chain/A4-motion.json) | Continuous drive to jump shot | 476 | [CSV](A4_chain/ABD-A4-motion.csv) | [G1](A4_chain/poses.csv) |
| [A5](A5_dribble/A5-motion.json) | Running dribble | 259 | [CSV](A5_dribble/ABD-A5-motion.csv) | [G1](A5_dribble/poses.csv) |
| [A6](A6_crossover/A6-motion.json) | Crossover | 264 | [CSV](A6_crossover/ABD-A6-motion.csv) | [G1](A6_crossover/poses.csv) |
| [A7](A7_between/A7-motion.json) | Between the legs | 259 | [CSV](A7_between/ABD-A7-motion.csv) | [G1](A7_between/poses.csv) |
| [A8](A8_jump_shot/A8-motion.json) | Pull-up jump shot | 360 | [CSV](A8_jump_shot/ABD-A8-motion.csv) | [G1](A8_jump_shot/poses.csv) |
| [Special](Special/extra-motion.json) | Offense and defense | 608 | [CSV](Special/ABD-extra-motion.csv) | [G1](Special/poses.csv) · [37](Special/player37.csv) |

The [main edit](cuts/A-Court.json) runs for 2,307 frames (46.14 s).
The [special](cuts/A-Special.json) runs for 608 frames (12.16 s), switching
from attack to defense at frame 360. Both are 50 fps. A5 replays at 0.4×,
and A6–A8 at 0.2×. The earlier [eight-take pack](source/index.json) includes
the two one-on-one clips in place of A3 and A4. Its 2,275-frame count applies
to that earlier selection only.

The [catalog](catalog.json) maps each display frame to a view and source tick.
Each pose row starts with the frame and absolute tick, then contains the
157 coordinates of [the original model](source/scene.xml) in order. These are
the floating base (7), body and both hands (29 + 21 + 21), net (72) and ball
(7). Positions use metres with Z up, rotations use wxyz quaternions. The
[A3 home key](source/change-keyframe.xml) is the only XML difference between
the two scene variants. Player 37 has 52 link transforms in the original
link order. See [model sources and licenses](source/NOTICES.md).

## Verification and provenance

The chapter JSON, FFmetadata, per-clip motion descriptions and measurement
tables come from the O01 production edits. The [readback script](source/o01_readback.py)
uses the original camera ticks. The [height checks](source/press_heights.py)
adapt the production landmark calculation to the bundled scene. The standard
check verifies [file digests](SHA256SUMS), chapter boundaries, frame clocks,
quaternions, and ball and pelvis heights. MuJoCo also reconstructs wrist heights
for the clips that record them. The tolerance of 0.501 mm accounts for the
original millimetre rounding.

The original movies, high-rate archives and production workspaces remain
external. If available, point `O01_PACKS` at the archive directory and
`O01_EDITS` at the original A directory.

~~~bash
python -B tasks/Olympics/basketball/verify.py --media "$O01_EDITS" --packs "$O01_PACKS"
python -B tasks/Olympics/basketball/from_archives.py "$O01_PACKS"
python -B tasks/Olympics/basketball/from_archives.py "$O01_PACKS" --export
~~~

The first command checks both movies, their cuts and all four archive hashes.
The other two need only the motion and Olympics trace ZIPs. They compare
every stored position with its original sample, including A3/A4 ball speeds,
or write a fresh set of tables under `$SW_OUT/basketball/frames`.

This is a kinematic replay. It cannot establish hand forces, dynamic stability
or hardware feasibility. For new trials use the existing
[whole-body controls](drills/README.md),
[Olympics tasks](olympics/README.md) or
[set shot](shot/README.md).

## Benchmark a generated trial

Use [timing.py](timing.py) after running the walk or scheduled shot below.
The script reads a trusted local trial, loads its recorded **inputs**, resets
the 71-axis model and integrates it again in native MuJoCo 3.7.0. It compares
the new state with the saved reference after timing. It never writes a state
back into a trial. Use NumPy and the same Python environment as the task.

```sh
python3 -B tasks/Olympics/basketball/timing.py "$SW_OUT/O01/shot-scheduled/trial" --repeat 3 --out "$SW_OUT/shot-times.json"
python3 -B tasks/Olympics/basketball/timing.py "$SW_OUT/O01/walk/trial" --repeat 3 --out "$SW_OUT/walk-times.json"
```

The original control period remains 2 ms. Use `--profile 1ms-cg` to measure
only the faster preview. The default compares three profiles on the same
inputs. RTF divides simulated time by measured time for target assignment,
physics and one in-memory state copy per control update. It excludes model
loading, rendering, disk writes and independent re-verification.

| Trial | Step and solver | Median RTF | Worst p99 | Over 2 ms | Max pelvis deviation | Max ball deviation |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Shot | 0.25 ms Newton 35 | 0.34× | 10.42 ms | 5,040 / 5,040 | <0.01 mm | <0.01 mm |
| Shot | 1 ms Newton 35 | 1.25× | 3.16 ms | 309 / 5,040 | 50.9 mm | 3.06 m |
| Shot | 1 ms CG 34 | 1.29× | 1.98 ms | 8 / 5,040 | 11.5 mm | 0.18 m |
| Walking dribble | 0.25 ms Newton 35 | 0.44× | 6.12 ms | 7,980 / 7,980 | <0.01 mm | <0.01 mm |
| Walking dribble | 1 ms Newton 35 | 1.59× | 1.48 ms | 4 / 7,980 | 10.6 mm | 2.87 m |
| Walking dribble | 1 ms CG 34 | 1.44× | 1.64 ms | 0 / 7,980 | 12.0 mm | 2.45 m |

Three repetitions on one Xeon Platinum 8480+ CPU thread. Solver numbers are
iteration caps. CG 34 was chosen after trying several caps on the scheduled
shot. It is sensitive to the inputs. The ball crossed the hoop plane 21.4 mm
from the centre in this preview, versus 9.5 mm in the original. A nominal
crossing checks only the aperture. The walking dribble diverged substantially
even when every update met its deadline. Keep the original settings for
scoring, interaction evidence and contact-sensitive motion. The independent
[reduced CPU example](../../../String_World/solvers/reduced_cpu/README.md) uses a single sphere.

## Run a control trial

The same directory contains the [control guide](CONTROLS.md), [drills](drills/README.md),
[Olympics sequences](olympics/README.md), [set shot](shot/README.md) and
[binaural dribble](../../AUDIO.md#task-index). For a fresh trial set `SW_OUT` outside
the checkout, `H4D_PYTHON` to the simulation interpreter and `MJ_WASM` to the
installed `@mujoco/mujoco` 3.7.0 package directory.

```sh
bash tasks/Olympics/basketball/basketball.sh walk
bash tasks/Olympics/basketball/basketball.sh shot scheduled
```

[court.py](court.py) derives a control model from the included scene and checks
its SHA-256 before use. An existing `O01_MODEL` can supply the same XML.
The dribble generator writes new inputs under `$SW_OUT/basketball/audio/inputs/`.
Inspect `$SW_OUT/O01/walk` and `$SW_OUT/O01/shot-scheduled` for the drive,
trajectory and measured checks. Use a fresh output directory for another run.
