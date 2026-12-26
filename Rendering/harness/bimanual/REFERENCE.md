# Recorded bimanual views

These notes describe the archived camera choices, display corrections and
cuts. The [current harness](run.sh) contains the optional display stages.
The [simulation guide](../../../tasks/BIMANUAL.md) describes numerical reruns.
Historical stage names and frame selections below identify the original recordings.

## battery

1. `scenes/battery.py` is the render-audit GL tri-view. It shows:
   - the whole robot (IK replay) and every simulated body;
   - a cut-away of the box, drawn in the box's frame so the held box does not move through the fixed camera;
   - a strip of the tactile signals.

   The force-controlled fingertips are drawn as their simulated envelopes at actual size. The robot's own copies of
   those links are removed (`Rendering/harness/bimanual/audit/fixcommon.TipHider`).
2. `lab_render/capture.py --cpu --fps 25` records it (`--every 2 --ss 1`; captures `battery_v14s4f`, `battery_o14s4f`).
3. `lab_render.py` renders it with three task files:
   - `tasks/daily_life/tactile/battery/render_presets/battery.json`: close view, pass 1;
   - `tasks/daily_life/tactile/battery/render_presets/battery_wide.json`: wide view, pass 0;
   - `tasks/daily_life/tactile/battery/render_presets/battery_cut.json`: cut-away, pass 2.

   Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in run.sh).
4. **Audit.** `Rendering/harness/bimanual/audit/audit_run.py adapter_bat.py <run>` finds no hand-hand and no hand-object or hand-table
   overlap of the drawn links in v14s4 or o14s4. Two overlaps remain:
   - fingertip envelopes inside their own phalanx: up to 3.9 / 4.1 mm (force-control lag, hidden in the finger);
   - the undrawn IK fingertip copies vs the battery: up to 1.9 / 2.6 mm.

## buckle

1. `scenes/buckle.py --hide-arms` is the render-audit GL tri-view with only the two hands drawn, from the flange.
   - The arms are not simulated, and in this IK motion the two wrists cross by 26-28 mm in nearly every frame (audit
     below). So there is no whole-robot view.
   - The force-controlled fingertips are drawn as their simulated envelopes. The robot's own copies of those links are
     removed (`tools/fixcommon.TipHider`).
   - The cut-away is drawn in the housing's frame. The close-up camera target is smoothed.
2. `lab_render/capture.py --cpu --fps 25` records it (`--every 2 --ss 1`).
3. `lab_render.py` renders it with two task files:
   - `tasks/daily_life/tactile/buckle/render_presets/buckle.json`: close view;
   - `tasks/daily_life/tactile/buckle/render_presets/buckle_cut.json`: cut-away, pass 2.

   No wide view. `buckle.json` has `sheet_fix`: the strap sheets are deduplicated and given 1 mm thickness for
   rendering only. Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in
   run.sh).
4. **Audit.** `tools/audit_run.py adapter_bk.py <run>` checks the IK-drawn robot. Its findings for r7_L135:
   - hand-hand: left_link4 / right_link5 up to 27.9 mm in 650 of 684 frames (the wrists);
   - simulated fingertip envelope inside its own phalanx: up to 6.7 mm (force-control lag, hidden inside the finger);
   - IK fingertip copies vs the male: up to 3.9 mm (those copies are not drawn).

   `--fixed` audits the fixed drawing, and `tools/summ_audit.py` summarises it.

## button

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `scenes/button.py` hides the robot's IK copies of the force-controlled thumb tips and draws
   only the simulated tip bodies. With `--flex`, the finger joints are re-solved so the drawn finger meets its tip.

   `Rendering/harness/bimanual/capture.sh button_v51p3x scenes/button.py --name v51p3 --out $LR/cap/button_v51p3x/_null.mp4 --every 2 --ss 1 --flex`
   (512 frames). It does the same for `ol_shift2` (346 frames). The name `button_v51p3x` only separates this capture from
   an older pre-audit capture of the same run.

   uses `tasks/daily_life/tactile/button/render_presets/button.json` and `button_wide.json`.

`audit_button.py` is the CPU interpenetration audit of the drawn frames (`bash run.sh audit`, `--mode flex --clear` as
drawn).

## cardtable

1. `scenes/cardtable.py` is the render-audit GL tri-view.
   - Force-controlled fingertips are drawn as their simulated envelopes. The robot's own copies of those links are
     moved out of view (`fixcommon.TipHider`).
   - Every other link is drawn at its IK / collider pose.
2. `lab_render/capture.py` records it at 25 fps (`--every 4`) with ViewerGL swapped for a recorder.
3. `lab_render.py` renders the capture with `tasks/daily_life/tactile/cardtable/render_presets/cardtable.json` (close: renderer pass 2) and
   `tasks/daily_life/tactile/cardtable/render_presets/cardtable_wide.json` (pass 0).
   - The scene is shifted by +4 cm in z so the table top sits on the Lab worktop.
   - The rig plate and the table legs are hidden.
4. The frames are encoded from frame 1. See `Rendering/harness/bimanual/README.md`.

`adapter_cpt.py` is the render audit's per-frame interpenetration check of the same geometry. It reported:

- fingers and hand vs table: 0 mm in both runs;
- hand vs hand: none;
- IK-drawn index MP vs card: up to 1.05 mm in one frame (visual vs collision mesh);
- fingertip envelopes inside their own phalanx: up to 3.2 mm (force-control lag, hidden inside the finger).

Its driver (`audit_run.py`, `ra_core.py`, `summ_audit.py`, originally `render_audit/buckle/tools/`) is shared with
other tasks. It is kept in `Rendering/harness/bimanual/audit/`; `run.sh audit` uses it from there (override with `RA_TOOLS`).

## cats_cradle

1. `scenes/cats_cradle.py` draws what the solver simulated:
   - rigid links as their collider meshes (`/hand/*`);
   - the 12 force-controlled links as simulated envelopes (`/fc/*`);
   - the band as a 1.2 mm tube pushed out of the links;
   - the arms from the IK joints.
2. `lab_render/capture.py` records `fd1r` followed by `s2c` at 25 fps (`--stride 2`): 600 frames, 24 s.
3. `lab_render.py` renders the capture:
   - `tasks/daily_life/tactile/cats_cradle/render_presets/cradle.json` (close) uses a custom front camera (pos [0, 70, 50] cm), because the renderer's own front pass
     sits behind the Lab curtains;
   - `tasks/daily_life/tactile/cats_cradle/render_presets/cradle_wide.json` uses renderer pass 1 at 1.25x field of view;
   - the hands are shaded silver (`silver_rx`) and the band red.
4. The frames are encoded from frame 1. See `Rendering/harness/bimanual/README.md`.

## childcap

1. `scenes/childcap.py` is the render-audit GL tri-view. It shows:
   - the whole robot (IK replay) and the simulated bottle and caps;
   - the force-controlled fingertips at their simulated poses;
   - a cut-away of the outer cap (exact clip at its centroid plane);
   - a strip of the tactile signals.

   Render-side changes:
   - The robot's own IK copies of the force-controlled links are hidden (`common/fixdraw.py`).
   - `--flex` re-solves each such finger's joints so the drawn finger meets its simulated tip.
   - `--qfix` opens the idle left ring and little fingers by 0.2 rad. They touch nothing.
2. `lab_render/capture.py --cpu --fps 25` records the renderer's geometry (`--every 4 --ss 1`).
3. `lab_render.py` (Blender) renders the capture with three task files:
   - `tasks/daily_life/tactile/childcap/render_presets/childcap.json`: close view, renderer pass 1;
   - `tasks/daily_life/tactile/childcap/render_presets/childcap_wide.json`: wide view, pass 0;
   - `tasks/daily_life/tactile/childcap/render_presets/childcap_cut.json`: cut-away, pass 2.

   Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in run.sh).
4. **Audit.** `audit_cap.py <run> <out> --mode flex --qfix ...` checks the geometry as drawn. In f5 and rr5, no finger
   goes into the bottle, the caps or the table. In rr5, the right index and middle phalanges touch each other by up to
   4 mm.

## envelope

The Lab video was made with the shared pipeline in `Rendering/harness/bimanual/` (see its README):
1. `capture.py` recorded the draw calls of `scenes/envelope.py` on the CPU, at 25 fps (288 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `tasks/daily_life/tactile/envelope/render_presets/envelope.json` (close view) and
   `tasks/daily_life/tactile/envelope/render_presets/envelope_wide.json` (wide view).
   These are identical to `tasks/daily_life/tactile/envelope/render_presets/envelope.json` and `envelope_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

The fixed renderer draws the simulated thumb-tip body at its simulated vertex positions and hides the robot's own
thumb DP and elastomer meshes. It also re-solves the thumb joints so the drawn thumb meets the simulated tip
(`common/fcdraw.py`).

## jenga

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `scenes/jenga.py` hides the robot's IK copies of the force-controlled links and draws the
   simulated tip bodies. With `--flex`, the finger joints are re-solved so the drawn fingers meet them.

   `Rendering/harness/bimanual/capture.sh jenga_c9r scenes/jenga.py --runs $SW_OUT/render_audit/jenga/resim --name c9r --every 4 --ss 1 --flex --out $LR/cap/jenga_c9r/_null.mp4`
   (1717 frames). For `o9r` it adds `--skip 26.4:28.2` (1070 frames).

   `tasks/daily_life/tactile/jenga/render_presets/jenga.json` and `jenga_wide.json`.

`scenes/jenga.py --runs` defaults to `$SW_OUT/sweep/jenga`, the renderer's original default. The page runs need
`--runs <resim dir>`, which `run.sh` passes.

`audit_jenga.py` is the CPU interpenetration audit (`bash run.sh audit`, `--mode flex`). For `c9r` the worst table hit is
1.52 mm (left pinky MC, t = 56.2 s); the worst block hit is 1.14 mm.

## keylock

The Lab video was made with the shared pipeline in `Rendering/harness/bimanual/` (see its README):
1. `capture.py` recorded the draw calls of the fixed renderer on the CPU, at 25 fps (201 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `tasks/daily_life/tactile/keylock/render_presets/keylock.json` (close view) and
   `tasks/daily_life/tactile/keylock/render_presets/keylock_wide.json` (wide view).
   These are identical to `tasks/daily_life/tactile/keylock/render_presets/keylock.json` and `keylock_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

In the renderer, the housing is drawn cut open so the plug, cam pin and bolt are visible. The pedestal is only a
visual prop.

## lockpick

1. `scenes/lockpick.py` is the render-audit GL tri-view. It shows:
   - the whole robot and the simulated lock, pins and tools;
   - the fingertip bodies at their simulated poses;
   - a cut-away of the plug and pins;
   - a strip of the tactile signals.

   Render-side changes: the robot's own IK copies of the force-controlled links are hidden (`common/fixdraw.py`), and
   `--flex` re-solves those fingers' joints so the drawn finger meets its simulated tip.
2. `lab_render/capture.py --cpu --fps 25` records the geometry (`--every 4 --ss 1`; r15 with `--t1 22.7`).
3. `lab_render.py` renders it with three task files:
   - `tasks/daily_life/tactile/lockpick/render_presets/lockpick.json`: close view, pass 1;
   - `tasks/daily_life/tactile/lockpick/render_presets/lockpick_wide.json`: wide view, pass 0;
   - `tasks/daily_life/tactile/lockpick/render_presets/lockpick_cut.json`: cut-away, pass 2.

   Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in run.sh).
4. **Audit.** `audit_lock.py <run> <out> --mode flex` checks the geometry as drawn. In f5, one frame has the left index
   MP 0.11 mm into the lock stand. In r15, the left index MP is up to 1.3 mm into the wrench, in 12 frames between 22.5 and
   23.0 s, around the 22.7 s cut.

## necklace

The Lab video was made with the shared pipeline in `Rendering/harness/bimanual/` (see its README):
1. `capture.py` recorded the draw calls of `scenes/necklace.py`, cut at `--tmax 18.6`, on the CPU at 25 fps
   (466 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `tasks/daily_life/tactile/necklace/render_presets/necklace.json` (close view) and
   `tasks/daily_life/tactile/necklace/render_presets/necklace_wide.json` (wide view).
   These are identical to `tasks/daily_life/tactile/necklace/render_presets/necklace.json` and `necklace_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

## nut

The Lab video was made with the shared pipeline in `Rendering/harness/bimanual/` (see its README):
1. `capture.py` recorded the draw calls of `scenes/nut.py` on the CPU, at 25 fps (411 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `tasks/daily_life/tactile/nut/render_presets/nut.json` (close view) and
   `tasks/daily_life/tactile/nut/render_presets/nut_wide.json` (wide view).
   These are identical to `tasks/daily_life/tactile/nut/render_presets/nut.json` and `nut_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

This task had no render-audit fix; the original renderer is used.

## onesheet

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `scenes/onesheet.py` draws the tri-view. The robot's IK copies of the force-controlled links are
   hidden (`common/fixdraw.Hider`), and only the simulated tip bodies are drawn.

   and does the same for `o1`. This gives 261 and 123 frames at 25 fps.

   It uses the task files `tasks/daily_life/tactile/onesheet/render_presets/onesheet.json` and `onesheet_wide.json`.

`audit_one.py` is the CPU interpenetration audit of what the renderer draws. Run it with `bash run.sh audit`; `--mode env`
is the fixed drawing. In the original audit (`f1_env`) the worst hit is 0.24 mm, the left index MP in sheet 0.

## pageturn

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `scenes/pageturn.py` draws the tri-view plus the tactile strip `pt_strip.py`. The robot's IK copies of
   the force-controlled links are hidden (`common/fixdraw.Hider`), and the simulated envelope bodies are drawn. With
   `--flex`, the finger joints are re-solved so that the drawn finger meets its simulated tip.

   `Rendering/harness/bimanual/capture.sh pageturn_fDx scenes/pageturn.py --name pt-fD --every 4 --ss 1 --flex --out $LR/cap/pageturn_fDx/_null.mp4`
   and does the same for `pt-oD`. This gives 747 and 276 frames at 25 fps.

   It uses `tasks/daily_life/tactile/pageturn/render_presets/pageturn.json` and `pageturn_wide.json`.

`audit_pt.py` is the CPU interpenetration audit of the drawn frames (`bash run.sh audit`, `--mode flex`).

## sewing

The Lab video was made with the shared pipeline in `Rendering/harness/bimanual/` (see its README):
1. `capture.py` recorded the draw calls of `scenes/sewing.py` on the CPU, at 25 fps (1221 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `tasks/daily_life/tactile/sewing/render_presets/sewing.json` (close view) and
   `tasks/daily_life/tactile/sewing/render_presets/sewing_wide.json` (wide view, fixed camera).
   These are identical to `tasks/daily_life/tactile/sewing/render_presets/sewing.json` and `sewing_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.
