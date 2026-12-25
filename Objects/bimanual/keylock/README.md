# keylock: open a lock with a key

The left YAM arm and Sharpa hand hold a key in a lateral pinch (thumb pad against the side of the index middle phalanx),
insert it along the keyway and turn it about 90 degrees. A cam pin on the back of the plug pushes the bolt out.
The plug, bolt and key are simulated FEM bodies; the housing and the bolt guide are static colliders; the hand is a
moving triangle collider baked from the arm/hand joint trajectory. The right arm stays parked.

## The run on the page: f000 (8.0 s)

- Open loop: one fixed joint trajectory, no tactile decisions. There is no closed-loop policy and no separate
  open-loop control for this task.
- Key held by the hand: the key's bow nodes are prescribed only for the first 100 solver steps (0.2 s,
  `--release-step 100`). After that, only finger friction holds the key (`mu_grip` 0.8 between the key and the hand).
- Result (from `analyze_keylock.py f000`):
  - The key goes in and turns: bow turned 93.5 deg, blade 92.6 deg, tip 36.3 mm deep.
  - The plug follows to 92.1 deg (lag 1.4 deg at the end).
  - The bolt is pushed out 9.64 mm along the lock's x axis.
  - Over the run, the key moves at most 4.3 mm relative to the pose fixed in the hand.

## Commands

Paths come from `../common/env.sh` (`SW_SOLVER`, `SW_PY`, `SW_OUT`, ...). Outputs go to `$SW_OUT/keylock`.

```sh
bash run.sh                      # all stages, in order
bash run.sh motion bake scene    # CPU stages only
```

| stage | command (cwd) | output |
|---|---|---|
| motion | `hand/gen_key_motion.py --out ik_f000 --start 5.0 --gap 0.0` (cwd `$SW_OUT/keylock/hand`) | `hand/ik_f000/motion.npz`, `key_poses.npy` |
| bake | `$SW_FEM/tool/bake_hand_motion.py --motion hand/ik_f000/motion.npz --out hand/asset_f000` | hand colliders + keyframes |
| scene | `gen_keylock.py f000 --pos -0.09 0.403 0.26 --yaw -60 --psi0 0 --poses hand/ik_f000/key_poses.npy --asset hand/asset_f000 --hands left --release-step 100` (cwd `$SW_OUT/keylock`) | `f000.json`, `f000_meta.json`, `asset_f000/` |
| sim | `$SW_FEM/build/release/cs_run $SW_OUT/keylock/f000.json` (cwd `$SW_FEM`; GPU, about 42 min on one H200) | `f000/x_<step>.npy` |
| analyze | `analyze_keylock.py f000` | `logs/f000_analysis.txt`, `f000_trace.npz` |
| check | `check_keylock.py f000 4 $SW_OUT/keylock/hand/asset_f000` | `$SW_OUT/render_audit/keylock/pen_f000.json` |
| render | `render_keylock_fix.py --name f000 --asset .../hand/asset_f000 --every 2 --out ...` (EGL GPU) | tri-view mp4 |

`gen_keylock.py` is run from `$SW_OUT/keylock` with relative `--poses`/`--asset` paths. The original run did the same,
so the hand collider paths in `f000.json` are relative to the config file, as in the original.

## Solver build

This task uses the stock `String_World_Solver` FEM build, `$SW_FEM/build/release/cs_run`, with no patch.
Override it with `SW_CS_RUN`.

## Ground truth

`analyze_keylock.py` fits each body's rest shape to its simulated nodes with a rigid (Kabsch) fit, in the lock frame. It
reports:
- the plug angle about the keyway axis, the plug's shift and tilt;
- the bolt's travel;
- the key bow and blade angles, and the tip depth;
- how far the bow and tip drift from the pose fixed in the hand.

The "key turns, bolt out" result is the final plug angle (about 90 deg) together with the bolt travel (about 9.6 mm).

`check_keylock.py` checks the drawn picture: it tests the drawn robot links against the simulated bodies and the
static housing (`common/pencheck.py`). The worst overlap was 0.27 mm (left index PP vs key), and no frame reached 0.3 mm.

## Video

The Lab video was made with the shared pipeline in `../lab_render/` (see its README):
1. `capture.py` recorded the draw calls of the fixed renderer on the CPU, at 25 fps (201 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `../lab_render/tasks/keylock.json` (close view) and
   `../lab_render/tasks/keylock_wide.json` (wide view).
   These are identical to `../lab_render/tasks/keylock.json` and `keylock_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

```sh
source ../common/env.sh
../lab_render/capture.sh keylock_f000 $SW_BT/keylock/render_keylock_fix.py --name f000 --asset $SW_OUT/keylock/hand/asset_f000 --every 2 --ss 1 --out $SW_OUT/lab_render/cap/keylock_f000/_null.mp4
../lab_render/render_all.sh keylock_f000 keylock close wide     # GPU; -> $SW_OUT/lab_render/videos/keylock_f000_{close,wide}.mp4
```

In the renderer, the housing is drawn cut open so the plug, cam pin and bolt are visible. The pedestal is only a
visual prop.

## Caveats (as stated on the page)

- The lock is scaled up and simplified: there are no pins.
- Only the left hand is simulated; the right arm stays at home.
- After the first 0.2 s the key is held by finger friction alone.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands of run f000, stage by stage |
| `hand/gen_key_motion.py` | IK of the left arm carrying the key: approach, insert, turn; writes `motion.npz` and the key poses |
| `hand/grasp.py` | the scripted lateral key pinch (hand joints and key frame in the wrist frame), used by `gen_key_motion.py` |
| `gen_keylock.py` | lock and key meshes (plug, bolt, key, housing, guide), the key's keyframes and release, and the solver config |
| `analyze_keylock.py` | ground truth: plug, bolt and key poses from `x_<step>.npy` (rigid fits) |
| `check_keylock.py` | overlap check of the drawn robot vs the simulated bodies (render audit) |
| `render_keylock_fix.py` | fixed tri-view renderer used for the Lab capture (housing cut open) |
| `../lab_render/tasks/keylock.json`, `../lab_render/tasks/keylock_wide.json` | Lab render task files: close and wide cameras, materials (kept in the shared `../lab_render/tasks/`) |
