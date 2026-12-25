# sewing: sew a running stitch

Two overlapping cloth panels have four pre-punched eyelets along a vertical seam. The right hand works on the front
side and the left hand on the back. They pass a twin-pointed needle (eye in the middle) back and forth through the
eyelets and hand it over at every stitch. The thread follows the needle and ends in a crossbar that stands in for the
knot.

All of these are simulated FEM bodies: the panels (cloth), the needle (a stiff tet rod with a square section) and the
thread (a tet rod). The needle is a free body held only by contact and friction. In each hand, the index and middle
fingers are rigid and the thumb's distal link is force-controlled: it is tied to its IK pose by force-capped springs
(`common/compliant_hand.py`, K = 2700 N/m, F_max = 4 N).

The thread's top end is tied to the needle's eye by one spring (force cap 3 N, `--eye-cap`). Tension-only springs
along the thread's centre line (`--core-EA 60`) make the thread nearly inextensible. Both spring types come from the
spring build.

After the stitches, the hands release the needle and the panels are unclamped. A pull test then moves panel B's far edge
30 mm sideways.

## The run on the page: c4 (48.8 s)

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

## Commands

Paths come from `../common/env.sh`. Outputs go to `$SW_OUT/sewing`.

```sh
bash run.sh                      # all stages, in order
bash run.sh motion bake scene    # CPU stages only
```

| stage | command | output |
|---|---|---|
| motion | `gen_sew_motion.py --out ik_c4 --plan "$(cat plan_c4.json)"` | `ik_c4/motion.npz` (plan + IK of both arms) |
| bake | `$SW_FEM/tool/bake_hand_motion.py --motion ik_c4/motion.npz --out asset_c4` | hand colliders + keyframes |
| scene | `gen_sew_scene.py c4 --asset asset_c4 --hold contact --E-thread 1e6 --rho-thread 1500 --E-needle 1e9 --kmin 3 --inner 10 --F-max 4 --K-tie 2700 --vtol 1e-3 --solver bin/cs_run_spring2 --eye-cap 3 --core-EA 60` | `c4.json`, `c4_meta.json`, `scene_c4/` |
| sim | `$SW_CS_RUN_SPRING $SW_OUT/sewing/c4.json` (cwd `$SW_SPRING_SRC`; GPU, about 3.7 h on one H200) | `c4/x_<step>.npy`, `springs_<step>.npy` |
| analyze | `analyze_sew.py c4` | `logs/c4_analysis.txt`, `c4_trace.npy`, `scene_c4/gidx.npz` |
| check | `check_sew.py c4 5 fixed` | `$SW_OUT/render_audit/sewing/pen_c4_fixed.json` |
| render | `render_sew_fix.py --name c4 --every 2 --out ...` (EGL GPU) | tri-view mp4 |

`--solver bin/cs_run_spring2` is only recorded in `c4_meta.json`; the original queue script read it there. That
binary was byte-identical to the spring build, so `run.sh` calls `$SW_CS_RUN_SPRING` directly. The option is kept so
that the generated files match the original ones.

## Solver build

This task uses the spring build: `String_World_Solver/FEM` patched with `../solver_patches/springs.diff`, run as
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

## Video

The Lab video was made with the shared pipeline in `../lab_render/` (see its README):
1. `capture.py` recorded the draw calls of `render_sew_fix.py` on the CPU, at 25 fps (1221 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `../lab_render/tasks/sewing.json` (close view) and
   `../lab_render/tasks/sewing_wide.json` (wide view, fixed camera).
   These are identical to `../lab_render/tasks/sewing.json` and `sewing_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

```sh
source ../common/env.sh
../lab_render/capture.sh sewing_c4 $SW_BT/sewing/render_sew_fix.py --name c4 --every 2 --ss 1 --out $SW_OUT/lab_render/cap/sewing_c4/_null.mp4
../lab_render/render_all.sh sewing_c4 sewing close wide     # GPU; -> $SW_OUT/lab_render/videos/sewing_c4_{close,wide}.mp4
```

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
| `sew_ik.py` | shared IK pieces (pinch frame on the index middle phalanx) |
| `gen_sew_motion.py` | the plan and the IK of both arms (cross grasp, handovers) |
| `gen_sew_scene.py` | the scene, force-controlled thumbs (`--hold contact`), eye and core springs, clamps, pull test, solver config |
| `analyze_sew.py` | ground truth: stitches, topology, handovers, penetration test, pull test |
| `check_sew.py` | overlap check of the drawn robot vs panels, needle and thread (render audit) |
| `render_sew_fix.py` | fixed tri-view renderer used for the Lab capture |
| `../lab_render/tasks/sewing.json`, `../lab_render/tasks/sewing_wide.json` | Lab render task files: close and wide cameras, materials (kept in the shared `../lab_render/tasks/`) |

### Relation to the needle task

`sew_ik.py` is a verbatim copy of `ndl_ik.py` from the thread-a-needle task, apart from the path normalisation. That
task (`String_World_runs/needle`) is not on the page. The copy already sat in the sewing source directory, and no other
sewing file imports from the needle task. Only `explore1.py`, an exploration script left out here, imported `ndl_ik`
from there directly.
