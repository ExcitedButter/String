# Lift one sheet from a stack

[Demo 29 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

A fanned pile of six card-stiff sheets (0.3 mm, FEM cloth) lies on a platform with its near edge overhanging. The left hand,
palm up, puts its index middle phalanx under the overhang and closes the thumb on the pile from above. The right index
fingertip holds the pile down on sheet 1's exposed strip. The set-back of sheet 1 behind the top sheet's edge (`--s2`) decides
whether the first pinch takes one sheet or two; the policy never reads it.

**The policy uses touch only.** The thumb tip and the right index tip are force-controlled links (`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`,
no pads). The policy reads their tie forces, with the free-motion tare removed, plus its own commands:

1. **Hold down.** The right fingertip lowers until it presses with 0.25 N.
2. **Pinch.** The thumb closes until the normal force N reaches 0.5 N.
3. **Rub.** The thumb shears 2 mm toward the robot. This happens inside one solver segment, because a segment restart releases stored friction (see `String_World/harness/fem/segments.py`).
4. **Decide.** If the largest T/N in that segment is at least 0.45, one sheet is in the pinch: two sheets cannot carry more than paper-on-paper friction. Below 0.45 means two sheets. Then the thumb drags the top sheet 1 cm off the lower one, lets go, moves back 1.4 cm, pinches again and repeats the test (at most 3 retries).
5. **Lift.** The hand lifts the sheet 5 cm.

The shared [SegmentRunner](../../../../String_World/harness/fem/segments.py) restarts
a solver segment and returns the fingertip tie forces after each command.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py onesheet --setup
python3 -B tasks/run.py onesheet --check
python3 -B tasks/run.py onesheet
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `sweep/onesheet/runs/dry_one/motion.npz`.
The full run executes `closed open` in order. Inspect
`sweep/onesheet/runs/f1/episode.json` and `sweep/onesheet/runs/o1/episode.json` relative to the run directory.
Compare the number of sheets lifted from the same starting geometry.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: `onesheet/f1`

`f1` runs 10.4 s of simulation: 5210 steps in 44 segments.

- **Hidden start** (start 1 of the re-test): s2 = 0.9 cm, paper-paper μ = 0.24, finger-paper μ = 0.74, hand depth error +0.5 mm.
- **Policy:** the first rub reads T/N = 0.245, so the verdict is "two". The thumb drags the top sheet 11.6 mm. The second pinch reads T/N = 0.658, so the verdict is "one", and the hand lifts.
- **Ground truth:** only sheet 0 is lifted, its centroid +50.2 mm and the whole sheet 46.8–52.6 mm above the pile. Sheet 1 moved −0.07 mm in z. Solver max penetration −3e−7 m (checked).
- **Open-loop control `o1`, same start:** fixed thumb closure and lift, no test. Sheets 0 and 1 both come up (+34.2 / +28.3 mm).

Page summary:
- **Development set: 5 of 5 correct, lifting one sheet each time.** These are episodes `f1b, f2, r1, r2, r3` in
  `$SW_OUT/onesheet/runs`, run by `run_episode.py`. Without the check (open loop `o2`) the hand takes two sheets.
- **6-start re-test: 6 of 6 against 1 of 6.** These are closed `f1–f6` and open `o1–o6` in `$SW_OUT/sweep/onesheet/runs`.
  `f1–f6` used `run_episode_force.py`, a stricter variant whose verdict uses the force ratio only. `run_episode.py` also used
  the measured thumb slip, which is not a force reading.
- **Result:** only the top sheet is lifted.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py onesheet --plan` before a long run. The CPU stages
are `prepare`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/onesheet/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver

The episodes use the spring build of the FEM solver, built with `String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`. The default is
`$SW_CS_RUN_SPRING`, run with cwd `$SW_SPRING_SRC`; override `SW_CS_RUN_SPRING` to use another binary. The copies used
originally (`onesheet/cs_run_spring`, `pageturn/bin/cs_run_spring`) are byte-identical to `fem_spring/src/build/release/cs_run`.

## Ground truth

`analyze_one.py <name>` writes `runs/<name>/analysis.json` and reads the simulated sheet vertices after the episode; the
policy never sees them. Per sheet it reports:
- the displacement from the pre-pinch state (end of `still`) to the end;
- `lifted`: centroid more than 10 mm up;
- `clear of the pile`: the whole sheet more than 5 mm above the pile top;
- the largest fold angle and the gap to the sheet below.

It also reports the solver's penetration sweep (`--check-pen`), the policy events and the costs.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/onesheet.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#onesheet).

## Caveats (as on the page)

- The sheets are card-stiff (0.3 mm, bending stiffness 3.7e−3).
- One decision margin was only 0.03: the re-pinch of `r2` read T/N 0.48 against the 0.45 threshold.
- In the 6-start re-test the starts were already explored, not newly held out.
- The open-loop `o3` (s2 = 1.4 cm) also took one sheet: on that start, closed and open loop do equally well.

## Files

| File | Purpose |
|---|---|
| `one_scene.py` | Sheet pile, platform and the solver scene dict (geometry, materials, contact) |
| `one_ik.py` | IK pieces of the left pinch hand (index-phalanx pinch frame, thumb pose by mesh calibration) |
| `one_robot.py` | Two-arm command interface: commands → IK → baked hand collider keyframes; `save_motion` |
| `run_episode_force.py` | Episode runner, strict force-only verdict (max T/N ≥ 0.45); made `f1–f6` |
| `run_episode.py` | Episode runner with the original verdict (T/N or slip onset); closed `f1b,f2,r1–r3`, all open-loop runs (`--mode open`), char/plate modes |
| `analyze_one.py` | Ground truth of an episode → `analysis.json` |
| `audit_one.py` | CPU interpenetration audit of a rendered run |
| `run.sh` | Exact commands of the page runs, the re-test, the Lab capture/render and the audit |
