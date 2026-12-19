# buckle: release a stiff side-release buckle by feel (closed loop)

The buckle starts latched, with prongs 35% stiffer than nominal (hidden from the policy). The left hand holds the male
part. Two right fingers (thumb from below, middle from above) press the two side buttons. Touch tells whether the
buttons are fully in and whether the plug has let go. The left hand then pulls the plug out.

- **Scene** (`bk_geom.py`, `bk_scene.py`).
  - The male tongue and female housing are free voxel-tet Neo-Hookean bodies. The male's Young's modulus is
    3.5e7 x `k_scale`: its prongs are the springs.
  - Two straps are cloth sheets with their far ends pinned.
  - The geometry is about 2x a 25 mm buckle.
  - `--start latched` begins with the hooks engaged. Nothing is scripted into place during the release.
- **Hands.** Two YAM arms with Sharpa hands. Every hand link is a kinematic collider. The six thumb, index and middle tips
  are force-controlled bodies (`common/compliant_hand.py`, K 3000 N/m, F_max 10 N). No pads.
- **Policy** (`run_bk8.py`, release v3.4 with `--force-only`). It reads only the fingertip tie forces, the per-finger
  normal forces and its own commands.
  1. **Re-grasp:** feel for the housing's mid rib.
  2. **Touch:** feel both buttons.
  3. **Squeeze** under force control (`--sq-mode force`) until both buttons are bottomed.
  4. **Probe:** a force-capped pull (about 2.5-3 N at most by construction).
     - Held: back off and re-centre the male (sequence +-0.7 ... +-2.8 mm), then probe again.
     - Clear: keep pulling with the buttons kept squeezed.
  5. **Verify:** open, retake and pull 28 mm. A pull below 2.5 N means released.
  - `--p-end-clear 0.9` (run_bk8.py) also requires the mean final probe pull to be below 0.9 N before "clear".

## The runs on the page

| run | mode | result (`analyze_bk3.py`) |
|---|---|---|
| `r7_L135` | closed loop, prongs x1.35 (shown) | Both buttons pressed after two force probes. The buckle releases and the plug is pulled out to -44.01 mm, with both ears clear: SEPARATED. 13.7 s simulated, 154 segments, 2180 s wall. |
| `r7_open_L135` | open-loop control, x1.35 | `r6_L13g`'s commands are replayed frame by frame, including its per-segment force caps and segments. `r6_L13g` is the same policy on the x1.3 start. The prongs are not pressed in and the buckle stays LATCHED: the plug ends at -2.15 mm with both ears engaged. |

- **Page statement.** On the four stiffest starts (x1.15, x1.25, x1.35, x1.45), closed loop releases 4/4 and the fixed
  motion 1/4.
  - x1.15 was explored earlier and also releases open loop.
  - On the three new stiffnesses it is 3/3 against 0/3.
- **Stiffness.** Stiffness is hidden from the policy but known to the experimenter. A softer buckle also opens open loop.

## Commands (`run.sh <step>`)

Outputs go to `SP.out("buckle")` = `$SW_OUT/buckle/runs/<name>/`.

```bash
REL="--sq-mode force --ipress 0 --sq-max-mm 10 ... --force-only"         # full list in run.sh
$SW_PY -B run_bk8.py r7_L135 --start latched --fasten none --k-scale 1.35 $REL --p-end-clear 0.9 --fmax 10 --regrip-left 12   # closed (page)
$SW_PY -B run_bk7.py r6_L13g --start latched --fasten none --k-scale 1.3 $REL --regrip-left 12 --fmax 10                     # replay source
$SW_PY -B run_bk8.py r7_open_L135 --start latched --k-scale 1.35 --replay r6_L13g                                            # open (page)
$SW_PY -B analyze_bk3.py r7_L135; $SW_PY -B analyze_bk3.py r7_open_L135                                                      # ground truth
```

- **Steps:** `keys`, `dry`, `source`, `closed`, `open`, `truth`, `video`, `capture`, `audit`.
- **Cost on one H200:** about 35 min per run.
- **Duplicate option.** The submitted commands contain `--regrip-left` twice; the last value (12) is used.
- **Replay.** `--replay` copies the hidden-start arguments and every command of the source run. The arguments it
  overwrites (`fasten`, `release`, `fmax`) come from the source.

## Solver: modified outside the repository

- **Build: `cs_run_patched`.** It is `solver_patches/springs.diff` + `solver_patches/buckle_patched.diff`. Point
  `SW_CS_RUN_PATCHED` at the binary (default `$SW_OUT/buckle/cs_run_patched`); it runs in `$SW_SPRING_SRC`. The binary
  is not committed.
  - `--solver cs_run_spring` selects the unpatched spring build.
- **What the patch does.** On the first step after a segment restart, the friction snapshot is re-taken once contact
  detection has rebuilt the active set. This removes the one friction-free step per restart: the grip sag per restart
  goes from 0.156 mm to -0.045 mm.
- **Provenance.** The patch is the battery task's solver source (`battery/solver_src`). Its build is byte-identical to the
  `cs_run_patched` binary used here and in `../battery` (md5 a6962b36...). Stock `FEM/src` + `springs.diff` +
  `buckle_patched.diff` reproduces that source tree exactly.
- **Settings:** dt 2 ms, Newton increment tolerance 0.005, 20 inner iterations, friction eps_v 3e-4.

## Ground truth

`analyze_bk3.py <run>` reads the simulated parts (`x_<step>.npy`) and writes `analysis.json` and `truth.npz`:

- the male origin along the insertion axis in the female frame;
- prong deflection;
- engagement of each ear behind its catch bar;
- the parts' height change.

The end state is SEPARATED when both ears are clear and the male is out, and LATCHED when the ears are engaged. The
policy's own verdict ("felt: released") is printed beside it.

## Video

1. `render_bk_fix.py --hide-arms` is the render-audit GL tri-view with only the two hands drawn, from the flange.
   - The arms are not simulated, and in this IK motion the two wrists cross by 26-28 mm in nearly every frame (audit
     below). So there is no whole-robot view.
   - The force-controlled fingertips are drawn as their simulated envelopes. The robot's own copies of those links are
     removed (`tools/fixcommon.TipHider`).
   - The cut-away is drawn in the housing's frame. The close-up camera target is smoothed.
2. `lab_render/capture.py --cpu --fps 25` records it (`--every 2 --ss 1`).
3. `lab_render.py` renders it with two task files:
   - `../lab_render/tasks/buckle.json`: close view;
   - `../lab_render/tasks/buckle_cut.json`: cut-away, pass 2.

   No wide view. `buckle.json` has `sheet_fix`: the strap sheets are deduplicated and given 1 mm thickness for
   rendering only. Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in
   run.sh).
4. **Audit.** `tools/audit_run.py adapter_bk.py <run>` checks the IK-drawn robot. Its findings for r7_L135:
   - hand-hand: left_link4 / right_link5 up to 27.9 mm in 650 of 684 frames (the wrists);
   - simulated fingertip envelope inside its own phalanx: up to 6.7 mm (force-control lag, hidden inside the finger);
   - IK fingertip copies vs the male: up to 3.9 mm (those copies are not drawn).

   `--fixed` audits the fixed drawing, and `tools/summ_audit.py` summarises it.

## Caveats

- Only the hands and the buckle are drawn: the arms are not simulated and would cross.
- The solver is modified outside the repository (`buckle_patched.diff`). This is a material numerical change from the
  spring build.
- A small engineered bank of four stiffnesses, not a reliability estimate. x1.15 is a regression start.
- The fixed commands come from a different start (x1.3) and keep their own segment schedule.
- Dimensions, the nominal approach / regrasp waypoints, the 6 mm back-off, force caps, thresholds and the search order
  are scripted priors.
- A low probe force means the residual contact eased; separation is confirmed by the verification pull.
- The strap ends are pinned.
- Simulation only.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one step per argument |
| `bk_geom.py` | buckle geometry (male with prongs and hooks, female housing with catch bars and buttons), voxel tet meshes, frames |
| `bk_scene.py` | solver scene without hands (two parts, two pinned straps, hidden `k_scale`, solver block) |
| `bk_robot.py` | two YAM arms + Sharpa hands: IK, FK, finger tables, collider keyframes; builds `keys.npz` / `tables.npz` if missing (uses `../childcap/keys.npz`, `cap_mesh.py`) |
| `keys.npz`, `tables.npz` | key poses and finger gap tables (1 KB, 6.5 KB) |
| `bk_signals.py` | tactile signal series of a run as the policy computes them |
| `run_bk8.py` | episode runner v8 (release v3.4 + `--p-end-clear`): page runs r7_L135 and r7_open_L135 (`--replay`) |
| `run_bk7.py` | runner v7, which recorded r6_L13g, the source of the replayed commands |
| `analyze_bk3.py` | ground truth from the simulated states: `analysis.json`, `truth.npz` |
| `render_bk_fix.py` | render-audit GL tri-view (input of the Lab capture); `--armq` needs `tools/make_armq.py`, not included and not used for the page |
| `adapter_bk.py` | adapter of the render audit's interpenetration check for buckle runs |
| `tools/fixcommon.py` | drawing helpers (`TipHider`, envelope meshes) for the fixed renderers; also used by `../battery` |
| `tools/fixdraw_snap.py` | `TipFixer` (fingertips at their simulated pose, finger joints re-solved) for `audit_run.py --fixed` |
| `tools/ra_core.py` | interpenetration-audit core (robot shapes, fingertip links, recorder); also used by `../battery` |
| `tools/audit_run.py` | per-frame interpenetration audit of one run through a task adapter |
| `tools/summ_audit.py` | summary of an audit rows file as the fixed renderer draws |
| `tools/robot_only_audit.py` | hand-hand / robot-table audit of a joint trajectory alone (dry runs) |
| `../lab_render/tasks/buckle.json`, `../lab_render/tasks/buckle_cut.json` | Lab-render task files (close with `sheet_fix`, cut-away) (kept in the shared `../lab_render/tasks/`) |
