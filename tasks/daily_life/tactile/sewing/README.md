# Stitch two cloth panels

[Demo 31 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

Two overlapping cloth panels have four pre-punched eyelets along a vertical seam. The right hand works on the front
side and the left hand on the back. They pass a twin-pointed needle (eye in the middle) back and forth through the
eyelets and hand it over at every stitch. The thread follows the needle and ends in a crossbar that stands in for the
knot.

All of these are simulated FEM bodies: the panels (cloth), the needle (a stiff tet rod with a square section) and the
thread (a tet rod). The needle is a free body held only by contact and friction. In each hand, the index and middle
fingers are rigid and the thumb's distal link is force-controlled: it is tied to its IK pose by force-capped springs
(`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, K = 2700 N/m, F_max = 4 N).

The thread's top end is tied to the needle's eye by one spring (force cap 3 N, `--eye-cap`). Tension-only springs
along the thread's centre line (`--core-EA 60`) make the thread nearly inextensible. Both spring types come from the
spring build.

After the stitches, the hands release the needle and the panels are unclamped. A pull test then moves panel B's far edge
30 mm sideways.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py sewing --setup
python3 -B tasks/run.py sewing --check
python3 -B tasks/run.py sewing
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `sewing/c4.json`.
The full run executes `motion bake scene sim analyze check` in order. Inspect
`render_audit/sewing/pen_c4_fixed.json` relative to the run directory.
Check stitch crossings, handovers and the pull test in `sewing/logs/c4_analysis.txt`.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: c4 (48.8 s)

- Open loop: one fixed joint trajectory, no tactile decisions. There is no closed-loop policy and no separate
  open-loop control for this task.
- The needle is prescribed only until step 700 (1.4 s), while the right hand closes on it. After that, it is held by
  friction alone. There are four handovers (switch events at frames 266, 770, 1250, 1705), each with a short phase
  where both hands hold the needle.
- Result (from `analyze_sew.py c4`):
  - Four stitches: at the end the thread passes eyelet 1 to the back, 2 to the front, 3 to the back and 4 to the front
    (`h1>B h2>F h3>B h4>F`).
  - The segment-triangle penetration test finds 0 thread or needle segments through the cloth.
  - In the pull test the thread tension rises to about 4.1 N (max 4.23 N), and the stitch topology is unchanged: the
    thread holds.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py sewing --plan` before a long run. The CPU stages
are `motion bake scene`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/sewing/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver build

This task uses the spring build: `String_World/solvers/FEM` patched with `../String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`, run as
`$SW_CS_RUN_SPRING` with cwd `$SW_SPRING_SRC`. It is needed for the force-capped thumb ties, the eye spring and the
thread's core springs. The original job ran `sewing/bin/cs_run_spring2`, which has the same md5 as that build.
The older `sewing/bin/cs_run_spring` was not used for c4.

## Ground truth

`analyze_sew.py` reports:
- per sampled step: the needle centre and its clearance to the eyelet rims, and the thread topology (on which side of
  each panel the thread crosses at each eyelet);
- the thread tension, from its stretch, and the eye-spring force;
- the distance from the stopper to eyelet 1;
- per stitch: the thread length pulled through and the slack;
- the needle against the plan, per phase: deviation, tilt, axial slip;
- the thumb tie forces;
- a segment-triangle penetration test over every saved step;
- the pull test: seam separation, thread tension, eyelet elongation.

`check_sew.py` checks the drawn picture: drawn robot vs panels, needle and thread. The force-controlled thumbs are drawn
as in the fixed renderer. The worst overlap was 0.22 mm, and no frame reached 0.3 mm.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/sewing.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#sewing).

## Caveats (as stated on the page)

- The holes are pre-punched: the needle does not pierce the cloth.
- A crossbar on the thread stands in for the knot.
- The needle has a square section.
- The scene is scaled up about 4-5x (see `sew_common.py`). Run c4 uses 11 mm eyelets at a 25 mm pitch, a 4 mm needle
  160 mm long, and a 2.4 mm thread.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands of run c4, stage by stage |
| `plan_c4.json` | the plan options of c4: geometry overrides (square needle, eyelets, crossbar), grasp, pull distances |
| `sew_common.py` | geometry, meshes (panels with eyelets, needle, thread with stopper or crossbar) and the stitch plan (`make_plan`) |
| `cord_ik.py` | shared IK pieces (pinch frame on the index middle phalanx) |
| `gen_sew_motion.py` | the plan and the IK of both arms (cross grasp, handovers) |
| `gen_sew_scene.py` | the scene, force-controlled thumbs (`--hold contact`), eye and core springs, clamps, pull test, solver config |
| `analyze_sew.py` | ground truth: stitches, topology, handovers, penetration test, pull test |
| `check_sew.py` | overlap check of the drawn robot vs panels, needle and thread (render audit) |

### Relation to the needle task

`cord_ik.py` is a verbatim copy of `ndl_ik.py` from the thread-a-needle task, apart from the path normalisation. That
task (`String_World_runs/needle`) is not on the page. The copy already sat in the sewing source directory, and no other
sewing file imports from the needle task. Only `explore1.py`, an exploration script left out here, imported `ndl_ik`
from there directly.
