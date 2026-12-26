# Thread a nut onto a bolt

[Demo 29 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

The two Sharpa index fingers take turns pushing a four-lobed nut round a threaded bolt. The thread is 36 mm across
(major diameter) with a 10 mm pitch, single start, rounded profile and 0.8 mm radial clearance.

Each stroke works the same way:
1. A finger, pointing down, drops into the gap behind a lobe.
2. It pushes the lobe clockwise (seen from above) about 90 degrees.
3. It backs off, lifts and returns, while the other hand does the same on the opposite side.

The nut is a free FEM body. The bolt is a static collider. Each hand is a moving triangle collider baked from the
joint trajectory. There is no hinge or screw constraint: the nut moves down only through thread contact.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py nut --setup
python3 -B tasks/run.py nut --check
python3 -B tasks/run.py nut
```

Use the [`stock` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `nut/screw8_i3.json`.
The full run executes `motion bake scene sim analyze check` in order. Inspect
`render_audit/nut/pen_screw8_i3.json` relative to the run directory.
Read the fitted nut rotation and rise in `nut/logs/screw8_i3_analysis.txt`.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: screw8_i3 (16.4 s)

The gallery shows this run as `nut/screw8_i3`; its Lab capture is `nut_s8i3`.

- Open loop: one fixed joint trajectory (8 strokes, alternating left/right), no tactile decisions. There is no
  closed-loop policy and no separate open-loop control for this task.
- Result (from `analyze_nut.py screw8_i3 25`):
  - Eight pushes turn the nut -720.3 deg (2.00 turns) and move it 20.0 mm down the bolt.
  - Measured from t = 0.5 s, when the nut has settled on the thread, the descent is 20.02 mm; pitch x turns gives
    20.01 mm. From t = 0 the descent is 20.35 mm, which includes the first settling onto the thread.
  - The fitted lead is 10.006 mm/turn. The maximum tilt is 1.2 deg.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py nut --plan` before a long run. The CPU stages
are `motion bake scene`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/nut/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver build

This task uses the stock `String_World` FEM build, `$SW_CS_RUN`, with no patch.

## Ground truth

`analyze_nut.py` makes a rigid fit of the nut's rest mesh to its simulated nodes at every saved state. It reports:
- the rotation about the bolt axis (unwrapped) and the axial position;
- the deviation from pitch x turns, which stays within the thread's axial play of +-0.64 mm;
- tilt and lateral drift;
- the rotation and descent of each stroke against the plan.

`check_nut.py` checks the drawn picture: drawn robot links vs the simulated nut and the bolt (`Rendering/harness/bimanual/common/pencheck.py`).
The worst overlap was 0.13 mm, and no frame reached 0.3 mm.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/nut.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#nut).

## Caveats (as stated on the page)

- There is no hinge or screw constraint: the nut goes down only through thread contact.
- The nut is four-lobed so that a fingertip can push it. The thread is coarse (36 mm across, 10 mm pitch).

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands of run screw8_i3, stage by stage |
| `nut_mesh.py` | bolt (threaded collider with hex head) and four-lobed nut (tet mesh) geometry; rigid pose fit of the nut |
| `hand/gen_nut_motion.py` | IK of both arms: alternating index-finger strokes that follow the nut down by pitch x planned rotation |
| `hand/calib_cache.json` | finger-to-lobe contact offsets from an earlier run (skips the slow calibration) |
| `gen_nut_hand.py` | nut and bolt meshes into the hand asset, and the solver config |
| `analyze_nut.py` | ground truth: nut rotation, descent, lead, tilt, per-stroke numbers |
| `check_nut.py` | overlap check of the drawn robot vs the nut and bolt (render audit) |
