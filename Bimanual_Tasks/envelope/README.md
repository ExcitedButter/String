# envelope: put a letter into an envelope

The envelope stands in a holder with its mouth up. Its bottom seam is clamped (a prescribed region); the stand itself
is drawn only. The left index finger reaches into the mouth and pulls the front sheet open. The right hand holds the
letter from above, between a force-controlled thumb and the rigid index and middle fingers, and lowers it into the gap.
Then the thumb opens, and the letter's last half drops in by gravity.

The objects have real sizes:
- envelope: 220 x 112 mm, 0.2 mm paper, with a flap and side gussets;
- letter: 200 x 96 mm, 0.3 mm paper.

Both are simulated cloth (membrane + bending). The hands are moving triangle colliders baked from the joint trajectory.
The right thumb's distal link is a separate force-controlled FEM body: it is tied to its IK pose by force-capped springs
(`common/compliant_hand.py`, K = 1333 N/m, F_max = 2 N).

## The run on the page: f2 (11.5 s)

- Open loop: one fixed joint trajectory, no tactile decisions. There is no closed-loop policy and no separate
  open-loop control for this task. The thumb's force limit is part of the physics, not a feedback controller.
- The letter's grip patch is prescribed only until step 250 (0.5 s). After that, the pinch holds the letter by friction.
  The thumb opens at 6.44 s.
- Result (from `analyze_envelope.py f2`):
  - The letter ends 100% inside the envelope, 109.6 mm deep, its top edge 11.2 mm below the lip.
  - At the release it was 56% inside, 59.8 mm deep.
  - The mouth opened to a 29 mm gape during insertion.
  - The solver reported no penetration.

## Commands

Paths come from `../common/env.sh`. Outputs go to `$SW_OUT/envelope`.

```sh
bash run.sh                      # all stages, in order
bash run.sh motion bake scene    # CPU stages only
```

| stage | command (cwd) | output |
|---|---|---|
| motion | `gen_env_motion.py --out ik_fc1 --dip 2.2 --pull 1.8 --fc` (cwd `$SW_OUT/envelope`) | `ik_fc1/motion.npz` |
| bake | `$SW_FEM/tool/bake_hand_motion.py --motion ik_fc1/motion.npz --out asset_fc1` | hand colliders + keyframes |
| scene | `gen_envelope.py f2 --asset asset_fc1 --fc --fmax 2.0 --K 1333 --eps-v 2e-4 --check-pen` | `f2.json`, `f2_meta.json`, `scene_f2/` (incl. `scene_f2/fc/`) |
| sim | `$SW_CS_RUN_SPRING $SW_OUT/envelope/f2.json` (cwd `$SW_SPRING_SRC`; GPU, about 3.5 h on one H200) | `f2/x_<step>.npy`, `springs_<step>.npy` |
| analyze | `analyze_envelope.py f2`; `analyze_fc.py f2` | `f2_summary.json`, `f2_fc_summary.json` |
| check | `check_envelope.py f2 5 fixed` | `$SW_OUT/render_audit/envelope/pen_f2_fixed.json` |
| render | `render_envelope_fix.py --name f2 --every 2` (EGL GPU) | `$SW_OUT/render_audit/envelope/f2_fix.mp4` |

## Solver build

This task uses the spring build: `String_World_Solver/FEM` patched with `../solver_patches/springs.diff`, run as
`$SW_CS_RUN_SPRING` with cwd `$SW_SPRING_SRC`. The force-controlled thumb needs its force-capped springs. The original
job ran `envelope/bin/cs_run_spring`, which is byte-identical to that build (same md5).

## Ground truth

`analyze_envelope.py` computes the following for each sampled frame:
- the mouth gape;
- the letter's depth below the lip;
- the fraction of the letter's area inside the pocket (between the two sheets and below the lip);
- the letter's top edge relative to the lip, its largest fold angle and edge strain;
- the envelope's displacement.

It then gives a summary at the key times; `final_inside_pct` is the page's "100% inside".

`analyze_fc.py` reports the thumb tie force and tracking error per phase (about 2.4 N while it holds the letter) and the
letter's creep in the grip.

`check_envelope.py` checks the drawn picture: drawn robot vs envelope and letter, with the force-controlled thumb
drawn as in the fixed renderer. The worst overlap was 0.22 mm, and no frame reached 0.3 mm.

## Video

The Lab video was made with the shared pipeline in `../lab_render/` (see its README):
1. `capture.py` recorded the draw calls of `render_envelope_fix.py` on the CPU, at 25 fps (288 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `../lab_render/tasks/envelope.json` (close view) and
   `../lab_render/tasks/envelope_wide.json` (wide view).
   These are identical to `../lab_render/tasks/envelope.json` and `envelope_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

```sh
source ../common/env.sh
../lab_render/capture.sh envelope_f2 $SW_BT/envelope/render_envelope_fix.py --name f2 --every 2 --ss 1
../lab_render/render_all.sh envelope_f2 envelope close wide     # GPU; -> $SW_OUT/lab_render/videos/envelope_f2_{close,wide}.mp4
```

The fixed renderer draws the simulated thumb-tip body at its simulated vertex positions and hides the robot's own
thumb DP and elastomer meshes. It also re-solves the thumb joints so the drawn thumb meets the simulated tip
(`common/fcdraw.py`).

## Caveats (as stated on the page)

- The objects have real sizes.
- The thumb lowers the letter only part of the way: the last half drops in by gravity, after the thumb opens.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands of run f2, stage by stage |
| `env_common.py` | layout and meshes (envelope with flap and gussets, letter), shared by all scripts |
| `gen_env_motion.py` | IK of both arms: the left index opens the mouth, the right hand pinches and lowers the letter, then opens and leaves |
| `gen_envelope.py` | the cloth scene, the force-controlled thumb (`--fc`), and the solver config |
| `analyze_envelope.py` | ground truth: depth, inside fraction, gape, folds, strain |
| `analyze_fc.py` | thumb force and tracking error; letter creep in the grip |
| `check_envelope.py` | overlap check of the drawn robot vs envelope and letter (render audit) |
| `render_envelope_fix.py` | fixed tri-view renderer used for the Lab capture |
| `../lab_render/tasks/envelope.json`, `../lab_render/tasks/envelope_wide.json` | Lab render task files: close and wide cameras, materials (kept in the shared `../lab_render/tasks/`) |
