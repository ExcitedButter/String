# nut: screw a nut down a bolt

The two Sharpa index fingers take turns pushing a four-lobed nut round a threaded bolt. The thread is 36 mm across
(major diameter) with a 10 mm pitch, single start, rounded profile and 0.8 mm radial clearance.

Each stroke works the same way:
1. A finger, pointing down, drops into the gap behind a lobe.
2. It pushes the lobe clockwise (seen from above) about 90 degrees.
3. It backs off, lifts and returns, while the other hand does the same on the opposite side.

The nut is a free FEM body. The bolt is a static collider. Each hand is a moving triangle collider baked from the
joint trajectory. There is no hinge or screw constraint: the nut moves down only through thread contact.

## The run on the page: screw8_i3 (16.4 s)

The gallery shows this run as `nut/screw8_i3`; its Lab capture is `nut_s8i3`.

- Open loop: one fixed joint trajectory (8 strokes, alternating left/right), no tactile decisions. There is no
  closed-loop policy and no separate open-loop control for this task.
- Result (from `analyze_nut.py screw8_i3 25`):
  - Eight pushes turn the nut -720.3 deg (2.00 turns) and move it 20.0 mm down the bolt.
  - Measured from t = 0.5 s, when the nut has settled on the thread, the descent is 20.02 mm; pitch x turns gives
    20.01 mm. From t = 0 the descent is 20.35 mm, which includes the first settling onto the thread.
  - The fitted lead is 10.006 mm/turn. The maximum tilt is 1.2 deg.

## Commands

Paths come from `../common/env.sh`. Outputs go to `$SW_OUT/nut`.

```sh
bash run.sh                      # all stages, in order
bash run.sh motion bake scene    # CPU stages only
```

| stage | command (cwd) | output |
|---|---|---|
| motion | `hand/gen_nut_motion.py --out v3 --calib-cache calib_cache.json` (cwd `$SW_OUT/nut/hand`; `run.sh` copies `hand/calib_cache.json` there first) | `hand/v3/motion.npz` |
| bake | `$SW_FEM/tool/bake_hand_motion.py --motion hand/v3/motion.npz --out hand/asset_v3` | hand colliders + keyframes |
| scene | `gen_nut_hand.py screw8_i3 --asset hand/asset_v3 --incr 1e-3 --no-coarse --eps-v 1e-4` | `screw8_i3.json`, `screw8_i3_meta.json`, `hand/asset_v3/{nut.msh,bolt.obj}` |
| sim | `$SW_FEM/build/release/cs_run $SW_OUT/nut/screw8_i3.json` (cwd `$SW_FEM`; GPU, about 15 min on one H200) | `screw8_i3/x_<step>.npy` |
| analyze | `analyze_nut.py screw8_i3 25` | `logs/screw8_i3_analysis.txt`, `screw8_i3_pose.npy` |
| check | `check_nut.py screw8_i3 2` | `$SW_OUT/render_audit/nut/pen_screw8_i3.json` |
| render | `render_nut.py --run .../screw8_i3 --config .../screw8_i3.json --out ...` (EGL GPU) | tri-view mp4 |

`hand/calib_cache.json` holds the finger-to-lobe contact offsets. They were measured by an earlier run of
`gen_nut_motion.py` (run v2s) with the same finger options. With the cache the script skips the slow mesh calibration.

## Solver build

This task uses the stock `String_World_Solver` FEM build, `$SW_FEM/build/release/cs_run`, with no patch.
Override it with `SW_CS_RUN`.

## Ground truth

`analyze_nut.py` makes a rigid fit of the nut's rest mesh to its simulated nodes at every saved state. It reports:
- the rotation about the bolt axis (unwrapped) and the axial position;
- the deviation from pitch x turns, which stays within the thread's axial play of +-0.64 mm;
- tilt and lateral drift;
- the rotation and descent of each stroke against the plan.

`check_nut.py` checks the drawn picture: drawn robot links vs the simulated nut and the bolt (`common/pencheck.py`).
The worst overlap was 0.13 mm, and no frame reached 0.3 mm.

## Video

The Lab video was made with the shared pipeline in `../lab_render/` (see its README):
1. `capture.py` recorded the draw calls of `render_nut.py` on the CPU, at 25 fps (411 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `../lab_render/tasks/nut.json` (close view) and
   `../lab_render/tasks/nut_wide.json` (wide view).
   These are identical to `../lab_render/tasks/nut.json` and `nut_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

```sh
source ../common/env.sh
../lab_render/capture.sh nut_s8i3 $SW_BT/nut/render_nut.py --run $SW_OUT/nut/screw8_i3 --config $SW_OUT/nut/screw8_i3.json --every 2 --ss 1 --out $SW_OUT/lab_render/cap/nut_s8i3/_null.mp4
../lab_render/render_all.sh nut_s8i3 nut close wide     # GPU; -> $SW_OUT/lab_render/videos/nut_s8i3_{close,wide}.mp4
```

This task had no render-audit fix; the original renderer is used.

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
| `render_nut.py` | tri-view renderer used for the Lab capture |
| `../lab_render/tasks/nut.json`, `../lab_render/tasks/nut_wide.json` | Lab render task files: close and wide cameras, materials (kept in the shared `../lab_render/tasks/`) |
