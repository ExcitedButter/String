# button: push a 40 mm button edge-first through a buttonhole (closed loop)

Two cloth panels are simulated as FEM cloth. A 40 mm button disc (an FEM solid) is sewn to panel A with four
tension-only thread springs. Panel B has a 55 mm buttonhole slit. The right hand holds panel B with a force-controlled
thumb pinch. The left hand pinches the button between its index finger and its force-controlled thumb tip. It tilts the
button, passes it edge-first into the slit, and then the thumb tip pushes the trailing rim through. In the record pull test
afterwards, panel A's edge is pulled 15 mm toward the robot and 50 mm down. The button is FASTENED if at least 99 % of the
rim is beyond panel B and the thread carries at least 8 N under that pull.

The start is perturbed by shifting the buttonhole cloth (panel B) along x by `--b-shift` cm, and optionally turning it by
`--b-yaw` degrees. The policy never reads this. It uses only the tie forces of the two force-controlled thumb links
(`common/compliant_hand.py`, no pads) and its own commands. No object pose is read. It runs on
`onesheet/tactile_loop.SegmentRunner` (via `SP.task_dir("onesheet")`). The phases (see the docstring of
`tactile_button51.py`) are:

- **A–C.** Guarded thumb closure, then the tilt, then the pinch pass in one segment. During the pass the slit's lip reaches
  the thumb, and the delay of that force rise gives the slit's lateral offset.
- **D.** The hand steps back and sideways by the sensed offset, and the thumb re-closes deeper.
- **E.** The hand taps forward until the thumb feels the trailing rim.
- **F.** The thumb pushes the rim in 4 mm steps. Then the through test: the pinch retreats 4 mm. If the slit is not
  holding, the hand backs out, re-pinches and pushes again, at most 2 times.
- **G.** Snag-aware withdrawal of the left hand.
- **H.** Retention check with the right thumb under the garment pull.
- **I.** The right hand lets go and holds.

If a solver segment aborts, it is retried with tighter Newton settings. Only the numerics change, not the commands.

## The run on the page: `button/v51p3`

`v51p3` is the closed-loop policy v5.1 with the buttonhole cloth shifted +3 mm (`--b-shift 0.3`). It ran 10230 steps
(20.5 s) in 71 segments.

- **Policy:**
  - The slit is sensed at +2.46 mm (the true shift is +3 mm), and the hand corrects by 2.5 mm sideways.
  - Push 0 peaks at 19.1 N.
  - All three through tests read "not held" (push 0 and 2 re-pinches, the limit), then the policy releases.
  - The retention check (right-thumb tug under the pull, 3.39 N) reads RETAINED.
- **Ground truth** (`analyze_button3.py v51p3`):
  - After the release the whole rim stays beyond panel B (rim fraction 100 %, nearest rim point +0.3 mm).
  - At the end, under the pull, the thread carries 14.85 N (the sum of the 4 springs). The button is FASTENED.
- **Open-loop control `ol_shift2`, same +3 mm shift:** the open-loop thumb-push motion (`hand/ik_tp2`, the same options as
  the nominal open-loop run `tp4`). The rim ends 0 % through and the thread carries
  2.4 N, so it is NOT fastened.

Page summary:
- With the buttonhole cloth shifted 3 mm, closed loop fastens and open loop does not.
- On a 5-start re-test open loop fastened 4 and closed loop 2 (2 crashed in the solver), so the advantage is not
  established.
- **Result:** rim 100 % through, holds 14.9 N on the thread.

## Commands

Paths come from `common/env.sh` / `common/swpaths.py`. Outputs go to `$SW_OUT/button`. Override the sub-directory with
`SW_BUTTON_DIR`.

```sh
bash run.sh hand     # CPU: open-loop hand motion and its baked colliders (needed by both runs):
                     #   hand/gen_thumbpush.py --out $SW_OUT/button/hand/ik_tp2 --meas hand/meas_pg1_2000.npz --push 3.2   (base: hand/ik_p7)
                     #   cd $SW_FEM; tool/bake_hand_motion.py --motion .../hand/ik_tp2/motion.npz --out .../hand/asset_tp2
bash run.sh closed   # = $SW_PY -B tactile_button51.py v51p3 --b-shift 0.3; fix_gidx.py v51p3; analyze_button3.py v51p3; pinch_metrics.py v51p3
bash run.sh open     # = gen_button3.py ol_shift2 <tp4 options> --b-shift 0.3; (cd $SW_SPRING_SRC; $SW_CS_RUN_SPRING $SW_OUT/button/ol_shift2.json);
                     #   analyze_button3.py ol_shift2; pinch_metrics.py ol_shift2
bash run.sh summary  # summary5.py v51p3 ol_shift2: one line per run, FASTENED or not
bash run.sh retest   # 5-start re-test: tactile_button51.py c<k> / open o<k> with (b_shift, b_yaw) = (-0.19,0) (-0.16,3.9) (-0.26,2.9) (0.16,3.0) (0.16,1.5)
```

Notes on the commands:
- `run.sh` lists the full open-loop option list. It equals the recorded options of `ol_shift2` (and of `tp4` apart from the
  shift).
- `hand/ik_p7/motion.npz` (364 KB) is committed. It is the base motion that `gen_thumbpush.py` modifies. It was made by
  `hand/gen_button_motion3.py` with the options recorded in its `scene` string, including
  `--push-rim hand/push_rim_pf2.npy --push-len 3.4`. That generator was edited after `ik_p7` was made. Re-running it
  today does not reproduce the file: its thumb calibration converges differently, and joint angles differ by up to 0.08 rad.
  `ik_tp2` and `asset_tp2` made from the committed `ik_p7` have arrays identical to the originals (only the recorded `--meas` path differs).
- `v51p3` took 75 min on one GPU and `ol_shift2` took 40 min.
- The re-test originally used `sweep/button/gen_ol.py`, which reads `button/tp4_meta.json` and calls `gen_button3.py` with
  tp4's options. `run.sh` passes those options directly.

## Solver

The spring build of the FEM solver (`solver_patches/springs.diff`): `$SW_CS_RUN_SPRING`, run with cwd `$SW_SPRING_SRC`. The
original runs used a copy, `button/bin/cs_run_spring2`, which is byte-identical to `fem_spring/src/build/release/cs_run`
(the springs.diff build). It is not committed. `gen_button3.py` records the binary path in `<name>_meta.json` only.

## Ground truth

`analyze_button3.py <name>` reads `x_<step>.npy` after the run (the policy never sees it). Per phase it prints:
- the signed distance of the disc and of its rim from panel B, and the fraction of the rim beyond it;
- the thread forces;
- the slit opening;
- the pinch force on panel B.

It writes `<name>_trace.npz`. `pinch_metrics.py` gives the slip and rotation of the button in the left pinch
(`<name>_pinch.npz`). `summary5.py` applies the FASTENED criterion above.

`fix_gidx.py` is needed after every closed-loop run, before the analysis. It shifts the prescribed vertices' global ids
by the number of force-controlled link vertices, which are numbered first.

## Video

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `render_button5_fix.py` hides the robot's IK copies of the force-controlled thumb tips and draws
   only the simulated tip bodies. With `--flex`, the finger joints are re-solved so the drawn finger meets its tip.
2. **Capture on the CPU.** `bash run.sh capture` runs
   `../lab_render/capture.sh button_v51p3x render_button5_fix.py --name v51p3 --out $LR/cap/button_v51p3x/_null.mp4 --every 2 --ss 1 --flex`
   (512 frames). It does the same for `ol_shift2` (346 frames). The name `button_v51p3x` only separates this capture from
   an older pre-audit capture of the same run.
3. **Blender render and encode.** `bash run.sh render` runs `../lab_render/render_all.sh button_v51p3x button close wide`. It
   uses `../lab_render/tasks/button.json` and `button_wide.json`.

`audit_button.py` is the CPU interpenetration audit of the drawn frames (`bash run.sh audit`, `--mode flex --clear` as
drawn).

## Caveats (as on the page)

- The advantage is not established. On the 5-start re-test (starts 3–7) open loop fastened 4 of 5. Closed loop completed
  2 successes (`c6`, `c7`) and 1 failure (`c5`). `c3` and `c4` crashed in the solver; `c4` was physically fastened at the
  crash but had no final verdict and is not counted.
- Starts with negative yaw were infeasible (the cloth started inside the hand), so they were excluded and replaced.
- The through test gives false negatives: in `v51p3`, `c6` and `c7` it read "not through", yet the button ended fastened.
- From 8.2 to 8.7 s the drawn thumb tip trails the finger by 3–8 mm.
- Known output artifact: `springs_<boundary>.npy` shows about 2x tension at segment restarts.
- The sensitivity of the slit sensing was calibrated on the open-loop runs, including `ol_shift2`, so it is in-sample.

## Files

| File | Purpose |
|---|---|
| `tactile_button51.py` | Closed-loop policy v5.1 and episode runner (phases A–I, snag-aware withdrawal, solver retry, `--fork`) |
| `gen_button3.py` | Scene/config generator: panels, slit, disc, thread springs, hand colliders, force-controlled links; also the open-loop scene |
| `plan3.py` | Task geometry and planned motion (v3 mirrored pinch pass), shared by the scene generator, the IK generator and the analysis |
| `fix_gidx.py` | Post-run fix of prescribed-vertex global ids in closed-loop runs |
| `analyze_button3.py` | Ground truth per phase → `<name>_trace.npz` |
| `pinch_metrics.py` | Slip/rotation of the button in the left pinch, fingertip forces → `<name>_pinch.npz` |
| `summary5.py` | One line per run with the FASTENED verdict |
| `render_button5_fix.py` | Fixed tri-view renderer; the Lab capture source |
| `audit_button.py` | CPU interpenetration audit of a rendered run |
| `hand/btn_kin.py`, `hand/btn_kin3.py` | Button-task kinematics: stud/patch frames, scripted grasps, pose → arm IK; v3 two-finger pinch on the trailing part |
| `hand/grasp.py` | Scripted lateral (key) pinch of the Sharpa hand (thumb pad against the index phalanx) |
| `hand/gen_button_motion3.py` | Open-loop IK motion generator (made `hand/ik_p7`) |
| `hand/gen_thumbpush.py` | Thumb-push finish of a base motion: thumb opens, hand steps back, thumb tip pushes the trailing rim (`ik_p7` → `ik_tp2`) |
| `hand/ik_p7/motion.npz` | Base hand motion (364 KB), input of `gen_thumbpush.py` |
| `hand/meas_pg1_2000.npz` | Button pose measured in an earlier run before the push (aim of the thumb push) |
| `hand/push_rim_pf2.npy` | Trailing rim point measured in an earlier run (input of `ik_p7`) |
| `hand/prior_release.npy` | Constant prior from an earlier run: the button lies about 26° flatter after a thumb release (phase D aim) |
| `run.sh` | Exact commands: hand motion, closed/open runs, summary, re-test, capture/render, audit |
