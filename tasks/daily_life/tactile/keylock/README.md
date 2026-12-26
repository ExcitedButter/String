# Open a lock with a key

[Demo 26 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

The left YAM arm and Sharpa hand hold a key in a lateral pinch (thumb pad against the side of the index middle phalanx),
insert it along the keyway and turn it about 90 degrees. A cam pin on the back of the plug pushes the bolt out.
The plug, bolt and key are simulated FEM bodies; the housing and the bolt guide are static colliders; the hand is a
moving triangle collider baked from the arm/hand joint trajectory. The right arm stays parked.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py keylock --setup
python3 -B tasks/run.py keylock --check
python3 -B tasks/run.py keylock
```

Use the [`stock` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `keylock/f000.json`.
The full run executes `motion bake scene sim analyze check` in order. Inspect
`render_audit/keylock/pen_f000.json` relative to the run directory.
Use the plug angle and bolt travel in `keylock/logs/f000_analysis.txt`.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: f000 (8.0 s)

- Open loop: one fixed joint trajectory, no tactile decisions. There is no closed-loop policy and no separate
  open-loop control for this task.
- Key held by the hand: the key's bow nodes are prescribed only for the first 100 solver steps (0.2 s,
  `--release-step 100`). After that, only finger friction holds the key (`mu_grip` 0.8 between the key and the hand).
- Result (from `analyze_keylock.py f000`):
  - The key goes in and turns: bow turned 93.5 deg, blade 92.6 deg, tip 36.3 mm deep.
  - The plug follows to 92.1 deg (lag 1.4 deg at the end).
  - The bolt is pushed out 9.64 mm along the lock's x axis.
  - Over the run, the key moves at most 4.3 mm relative to the pose fixed in the hand.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py keylock --plan` before a long run. The CPU stages
are `motion bake scene`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/keylock/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver build

This task uses the stock `String_World` FEM build, `$SW_CS_RUN`, with no patch.

## Ground truth

`analyze_keylock.py` fits each body's rest shape to its simulated nodes with a rigid (Kabsch) fit, in the lock frame. It
reports:
- the plug angle about the keyway axis, the plug's shift and tilt;
- the bolt's travel;
- the key bow and blade angles, and the tip depth;
- how far the bow and tip drift from the pose fixed in the hand.

The "key turns, bolt out" result is the final plug angle (about 90 deg) together with the bolt travel (about 9.6 mm).

`check_keylock.py` checks the drawn picture: it tests the drawn robot links against the simulated bodies and the
static housing (`Rendering/harness/bimanual/common/pencheck.py`). The worst overlap was 0.27 mm (left index PP vs key), and no frame reached 0.3 mm.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/keylock.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#keylock).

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
