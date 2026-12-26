# Open a cat’s cradle with two hands

[Demo 22 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

This is an elastic-band cat's cradle, not a string one. The loop starts on both thumbs and little fingers.

1. A first pick makes the opening figure: the right index picks the left palmar string.
2. A second pick turns it into Opening A: the left index hooks the right palmar string through the right index loop.

The loop moves only through contact with the hands: no point of it is fixed or scripted. The two hands never overlap
(at most 0.06 mm).

- **The loop.** A soft elastic band: a cloth_stvk ribbon, E 1.5e5 Pa, 1.5 mm wide and thick, 430 vertices.
  - Its rest length is 45 cm. It starts on the hands stretched to 86 cm and is stretched to 107-113 cm during the
    picks: about 2.5x, locally 3.5x.
  - Friction is 0.5 against the hands and 0.3 against itself.
- **Hands.** Every hand link is a kinematic collider. On each hand, six finger links are force-controlled bodies
  capped at 8 N (`common/fc_util.py`): thumb PP + tip, index MP + tip, little finger MP + tip.
- **Control.** Both picks are fixed, planned motions (open loop, no tactile decisions).
  - Every commanded keyframe is checked for exact hand-hand clearance before the scene is written. The minimum
    commanded clearance in s2c is 2.36 mm.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py cats_cradle --setup
python3 -B tasks/run.py cats_cradle --check
python3 -B tasks/run.py cats_cradle
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `cats_cradle/assets/fd1/meta.json`.
The full run executes `s1gen s1sim s1fix s1resim s2gen s2sim truth` in order. Inspect
`cradle_open/logs/truth_s2c_final.json` relative to the run directory.
Inspect the OA1–OA4 tests and stretch over the final hold.

The spring launcher preserves previous runs and logs. Start each attempt in
a fresh output directory. Each simulation stage has a two-hour wall-clock
limit. On a shared or slower device, set `SW_CRADLE_TIMEOUT=21600` for six
hours per stage, or `SW_CRADLE_TIMEOUT=0` to disable that limit. The physics
time step and number of frames stay the same.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run

The run has two stages; stage 2 starts from the end state of stage 1.

| stage | run | what | output dir |
|---|---|---|---|
| 1 | `fd1` | First pick (13 s), as originally generated. Its commanded hands overlapped by up to 7.7 mm. | `$SW_OUT/cats_cradle` (originally a separate `cats_cradle/` workspace folder) |
| 1 | `fd1r` | `fd1` re-simulated with only the middle / ring fingers re-posed where the hands overlapped. These fingers never touch the loop. String, solver settings and every other joint are unchanged. | `$SW_OUT/render_audit/cats_cradle/sim` |
| 2 | `s2c` | Second pick (11 s) from `fd1r`'s last state, then a still hold. | `$SW_OUT/cradle_open` |

**Result: Opening A forms and holds for 4 s**, judged by the ground truth OA1-OA4, which was declared before the run.

- `truth.py`: every saved frame of the last 4 s (t 7.0-11.0 s, 201 frames) passes.
- Contact sequence: Lindex Rpinky Lpinky Rindex Lthumb Rthumb.
- 6 strands cross between the hands, and the index loops cross on the same side.
- Largest cross-strand sag 0.06-0.33 cm over the window (limit 1 cm).

Measured with `stretch.py` and `audit.py`:

| | loop length | median / max edge stretch | other |
|---|---|---|---|
| `fd1r` | 49-107 cm | 2.40 / 3.66 | hand-hand penetration at most 0.058 mm |
| `s2c` | 53-113 cm | 2.47 / 3.48 | closest left-right link gap 3.35 mm; the string never enters a link |

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py cats_cradle --plan` before a long run. The CPU stages
are `s1gen`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/cats_cradle/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver

The spring build of the solver (`String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`, `$SW_CS_RUN_SPRING`, run in `$SW_SPRING_SRC`) for all
three simulations: dt 2 ms, PCG 1e-4, Newton 4 inner iterations, IPC contact with `mu_max` 0.03.

## Ground truth

`truth.py <root> <run> --hold T` reads only the simulated string and link geometry, never the script. The criteria were
written on 2026-12-01 before the runs (full text in the file header):

- **OA1 anchors.** Walking once round the loop, the fingers it lies on are exactly Lthumb, Rthumb, Lindex, Rpinky,
  Lpinky, Rindex (within 1.5 mm of a link surface).
- **OA2.** Six strands cross between the hands.
- **OA3.** The left index loop went through the right index loop. Both X crossings of the index loops have the left
  strand on the same side in depth.
- **OA4 held.** OA1-OA3 hold at every saved frame of the hold window, and no cross strand sags more than 1 cm.

Other checks:

- `stretch.py`: loop length and stretch per frame against the rest mesh.
- `audit.py`: hand-hand and arm-hand penetration in solver geometry, and the string inside links.
- `selfcheck.py`: same-hand finger-finger penetration.
- `tubecheck.py`: how far the drawn 1.2 mm tube sinks into links.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/cats_cradle.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#cats_cradle).

## Caveats

- **This is not a real string cat's cradle.** The band stretches like rubber: 45 cm at rest, 107-113 cm in use, about
  2.5x and locally 3.5x.
  - With a nearly inextensible string (E 8e7) the same motion fails, because the loop goes slack and slips off.
  - Those stiff-string attempts are not included.
- Open loop: both picks are scripted, with no tactile feedback.
- `fd1r` differs from the original `fd1` only in the re-posed middle / ring fingers; `fd1` itself is kept as stage 1's
  base.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one stage per argument |
| `run_sim.sh` | runs the spring-build solver on `<root>/configs/<name>.json` (root default `$SW_OUT/cradle_open`) |
| `gen_pick.py` | stage 1 generator (`fd1`): loop on thumbs + little fingers, hands draw apart, right index picks the left palmar string; bake, scene config |
| `ref/e1/meta.json`, `ref/e1/x_2300.npy` | reference state of the earlier pick run `e1` read by `gen_pick.py --ref e1` |
| `ns_opt.py` | re-poses the middle / ring fingers per keyframe to remove hand-hand overlap -> `fd1r_nsq.npy` |
| `cradle_resim.py` | builds `fd1r` (motion re-bake, scene config, start state) from `fd1` with the re-posed joints (`--q`) |
| `gen_s2.py` | stage 2 generator (`s2c`): left-index hook path, clearance check, bake, config continuing from `fd1r` |
| `common.py` | stage 2 constants (output roots) and helpers (previous state, joint setting, min-jerk) |
| `geo.py` | exact link-mesh geometry of both arms for planning (FK, signed distances, hand-hand clearance) |
| `ccio.py` | run I/O: string centre line and per-link vertices as the solver had them |
| `anchors.py` | contact sequence of the loop on the fingers (used by `truth.py`) |
| `truth.py` | ground truth OA1-OA4 |
| `stretch.py` | loop length and stretch per frame |
| `audit.py`, `selfcheck.py`, `tubecheck.py` | interpenetration audits (hand-hand, same hand, drawn tube) |
