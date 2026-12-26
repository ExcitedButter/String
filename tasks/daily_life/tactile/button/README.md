# Fasten a button through a buttonhole

[Demo 20 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

Two cloth panels are simulated as FEM cloth. A 40 mm button disc (an FEM solid) is sewn to panel A with four
tension-only thread springs. Panel B has a 55 mm buttonhole slit. The right hand holds panel B with a force-controlled
thumb pinch. The left hand pinches the button between its index finger and its force-controlled thumb tip. It tilts the
button, passes it edge-first into the slit, and then the thumb tip pushes the trailing rim through. In the record pull test
afterwards, panel A's edge is pulled 15 mm toward the robot and 50 mm down. The button is FASTENED if at least 99 % of the
rim is beyond panel B and the thread carries at least 8 N under that pull.

The start is perturbed by shifting the buttonhole cloth (panel B) along x by `--b-shift` cm, and optionally turning it by
`--b-yaw` degrees. The policy never reads this. It uses only the tie forces of the two force-controlled thumb links
(`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, no pads) and its own commands. No object pose is read. It runs on
[`SegmentRunner`](../../../../String_World/harness/fem/segments.py). The phases (see the docstring of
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

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py button --setup
python3 -B tasks/run.py button --check
python3 -B tasks/run.py button
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `button/hand/asset_tp2/hand_meta.json`.
The full run executes `hand closed open summary` in order. Inspect
`button/v51p3_trace.npz` and `button/ol_shift2_trace.npz` relative to the run directory.
Compare button passage in both traces and the final summary.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: `button/v51p3`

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

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py button --plan` before a long run. The CPU stages
are `hand`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/button/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver

The spring build of the FEM solver (`String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`): `$SW_CS_RUN_SPRING`, run with cwd `$SW_SPRING_SRC`. The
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

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/button.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#button).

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
