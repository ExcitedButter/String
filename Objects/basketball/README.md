# Basketball · O01

Replay the eight G1 and Sharpa W02 basketball clips or inspect either half of the
one-on-one sequence. The [film collection](https://excitedbutter.github.io/STRING_web/real-world.html?lang=en&group=olympics#reel-a1)
uses the same A1–A8 identifiers. This directory includes the articulated scene,
the measured traces and all 2,915 display poses. A fresh checkout is sufficient
for the frame inspector.

## Quick start

Run from the repository root with Python 3.11 or newer.

~~~bash
python -B Objects/basketball/verify.py
python -B Objects/basketball/replay.py A1 --frame 135
python -B -m unittest discover -s Objects/basketball
~~~

Frame 135 is 2.70 seconds into A1. The inspector prints the source tick, robot
base and ball positions in metres, and all 71 named joint angles in radians.
The original 500 Hz clock can jump backwards during a slow replay.

For the graphical player and forward kinematics, use MuJoCo 3.7.0 and NumPy
(tested with 2.4.6). The optional still exporter uses Pillow and a working
OpenGL context. Set `SW_OUT` to an external output directory first.

~~~bash
python -B Objects/basketball/verify.py --kinematics
python -B Objects/basketball/replay.py A2 --play
python -B Objects/basketball/replay.py Special --frame 360 --play
python -B Objects/basketball/replay.py A3 --frame 90 --still
~~~

The desktop viewer starts at the selected zero-based frame. Press Space to
pause or resume, and the arrow keys to step. Drag to orbit. The blue skeleton
uses the recorded link centres of the fictional adult player 37. The still
command writes `$SW_OUT/basketball/A3-0090.png` and refuses to overwrite it.

## Tasks and inputs

| ID | Action | Frames | Measurements | Recorded pose |
| --- | --- | ---: | --- | --- |
| [A1](A1_pullup/A1-motion.json) | 胯下接急停跳投 · Between the legs to pull-up | 234 | [CSV](A1_pullup/ABD-A1-motion.csv) | [G1](A1_pullup/poses.csv) |
| [A2](A2_layup/A2-motion.json) | 变向接顺步上篮 · Crossover to layup | 291 | [CSV](A2_layup/ABD-A2-motion.csv) | [G1](A2_layup/poses.csv) |
| [A3](A3_double_change/A3-motion.json) | 体前接胯下 · Double change | 164 | [CSV](A3_double_change/ABD-A3-motion.csv) | [G1](A3_double_change/poses.csv) |
| [A4](A4_chain/A4-motion.json) | 跑动换手接跳投 · Continuous drive to jump shot | 476 | [CSV](A4_chain/ABD-A4-motion.csv) | [G1](A4_chain/poses.csv) |
| [A5](A5_dribble/A5-motion.json) | 跑动运球 · Running dribble | 259 | [CSV](A5_dribble/ABD-A5-motion.csv) | [G1](A5_dribble/poses.csv) |
| [A6](A6_crossover/A6-motion.json) | 体前变向 · Crossover | 264 | [CSV](A6_crossover/ABD-A6-motion.csv) | [G1](A6_crossover/poses.csv) |
| [A7](A7_between/A7-motion.json) | 胯下运球 · Between the legs | 259 | [CSV](A7_between/ABD-A7-motion.csv) | [G1](A7_between/poses.csv) |
| [A8](A8_jump_shot/A8-motion.json) | 急停跳投 · Pull-up jump shot | 360 | [CSV](A8_jump_shot/ABD-A8-motion.csv) | [G1](A8_jump_shot/poses.csv) |
| [Special](Special/extra-motion.json) | 一对一攻防 · Offense and defense | 608 | [CSV](Special/ABD-extra-motion.csv) | [G1](Special/poses.csv) · [37](Special/player37.csv) |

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
python -B Objects/basketball/verify.py --media "$O01_EDITS" --packs "$O01_PACKS"
python -B Objects/basketball/from_archives.py "$O01_PACKS"
python -B Objects/basketball/from_archives.py "$O01_PACKS" --export
~~~

The first command checks both movies, their cuts and all four archive hashes.
The other two need only the motion and Olympics trace ZIPs. They compare
every stored position with its original sample, including A3/A4 ball speeds,
or write a fresh set of tables under `$SW_OUT/basketball/frames`.

This is a kinematic replay. It cannot establish hand forces, dynamic stability
or hardware feasibility. For new trials use the existing
[whole-body controls](../humanoid/O01_basketball/README.md),
[Olympics tasks](../humanoid/O01_olympics/README.md) or
[set shot](../humanoid_shot/README.md).
