# onesheet: pick up exactly one sheet (closed loop)

A fanned pile of six card-stiff sheets (0.3 mm, FEM cloth) lies on a platform with its near edge overhanging. The left hand,
palm up, puts its index middle phalanx under the overhang and closes the thumb on the pile from above. The right index
fingertip holds the pile down on sheet 1's exposed strip. The set-back of sheet 1 behind the top sheet's edge (`--s2`) decides
whether the first pinch takes one sheet or two; the policy never reads it.

**The policy uses touch only.** The thumb tip and the right index tip are force-controlled links (`common/compliant_hand.py`,
no pads). The policy reads their tie forces, with the free-motion tare removed, plus its own commands:

1. **Hold down.** The right fingertip lowers until it presses with 0.25 N.
2. **Pinch.** The thumb closes until the normal force N reaches 0.5 N.
3. **Rub.** The thumb shears 2 mm toward the robot. This happens inside one solver segment, because a segment restart releases stored friction (see `tactile_loop.py`).
4. **Decide.** If the largest T/N in that segment is at least 0.45, one sheet is in the pinch: two sheets cannot carry more than paper-on-paper friction. Below 0.45 means two sheets. Then the thumb drags the top sheet 1 cm off the lower one, lets go, moves back 1.4 cm, pinches again and repeats the test (at most 3 retries).
5. **Lift.** The hand lifts the sheet 5 cm.

`tactile_loop.py` is the segmented closed-loop framework (`SegmentRunner`). The pageturn, button, jenga and other tasks import
it from this folder through `SP.task_dir("onesheet")`. Its API and file name must stay unchanged.

## The run on the page: `onesheet/f1`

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

## Commands

All paths come from `common/env.sh` / `common/swpaths.py`. Outputs go to `$SW_OUT/sweep/onesheet/runs/<name>`, where the page
runs were made. Set `SW_ONESHEET_DIR=onesheet` to write to the original development directory instead.

```sh
bash run.sh closed    # = $SW_PY -B run_episode_force.py f1 --mode closed --s2 0.9 --mu-pp 0.24 --mu-fp 0.74 --depth-err 0.05 <fixed args>; analyze_one.py f1
bash run.sh open      # = $SW_PY -B run_episode.py o1 --mode open --s2 0.9 --depth-err 0.05 --mu-pp 0.24 --mu-fp 0.74 --check-pen; analyze_one.py o1
bash run.sh retest    # f2..f6 / o2..o6 (the other five hidden starts)
bash run.sh dev5      # f1b, f2, r1, r2, r3 (closed, run_episode.py) and o2 (open), in $SW_OUT/onesheet
```

`run.sh` lists the full fixed argument list; it equals the recorded `episode.json` args of `f1`. One closed episode takes
about 45 min on one GPU (the solver uses about 0.5 s per step); one open episode takes about 30 min. The IK runs on the CPU
between segments.

Other modes of `run_episode.py`:
- `--mode char` runs the rub characterisation.
- `--mode plate` runs the sensor calibration on a fixed plate.
- `--replay <run dir> --pieces 1` replays the same commands in one piece.
- `--dry` runs only the IK and geometry, no solver.

## Solver

The episodes use the spring build of the FEM solver, built with `solver_patches/springs.diff`. The default is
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

## Video

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `render_one_fix.py` draws the tri-view. The robot's IK copies of the force-controlled links are
   hidden (`common/fixdraw.Hider`), and only the simulated tip bodies are drawn.
2. **Capture on the CPU.** `bash run.sh capture` runs `../lab_render/capture.sh onesheet_f1 render_one_fix.py --name f1 --every 4 --ss 1 --out $LR/cap/onesheet_f1/_null.mp4`
   and does the same for `o1`. This gives 261 and 123 frames at 25 fps.
3. **Blender render and encode.** `bash run.sh render` runs `../lab_render/render_all.sh onesheet_f1 onesheet close wide`.
   It uses the task files `../lab_render/tasks/onesheet.json` and `onesheet_wide.json`.

`audit_one.py` is the CPU interpenetration audit of what the renderer draws. Run it with `bash run.sh audit`; `--mode env`
is the fixed drawing. In the original audit (`f1_env`) the worst hit is 0.24 mm, the left index MP in sheet 0.

## Caveats (as on the page)

- The sheets are card-stiff (0.3 mm, bending stiffness 3.7e−3).
- One decision margin was only 0.03: the re-pinch of `r2` read T/N 0.48 against the 0.45 threshold.
- In the 6-start re-test the starts were already explored, not newly held out.
- The open-loop `o3` (s2 = 1.4 cm) also took one sheet: on that start, closed and open loop do equally well.

## Files

| File | Purpose |
|---|---|
| `tactile_loop.py` | Segmented closed-loop runner (`SegmentRunner`, `concat`, `compare_runs`); shared by other tasks |
| `one_scene.py` | Sheet pile, platform and the solver scene dict (geometry, materials, contact) |
| `one_ik.py` | IK pieces of the left pinch hand (index-phalanx pinch frame, thumb pose by mesh calibration) |
| `one_robot.py` | Two-arm command interface: commands → IK → baked hand collider keyframes; `save_motion` |
| `run_episode_force.py` | Episode runner, strict force-only verdict (max T/N ≥ 0.45); made `f1–f6` |
| `run_episode.py` | Episode runner with the original verdict (T/N or slip onset); closed `f1b,f2,r1–r3`, all open-loop runs (`--mode open`), char/plate modes |
| `analyze_one.py` | Ground truth of an episode → `analysis.json` |
| `render_one_fix.py` | Fixed tri-view renderer with the tactile strip; the Lab capture source |
| `audit_one.py` | CPU interpenetration audit of a rendered run |
| `run.sh` | Exact commands of the page runs, the re-test, the Lab capture/render and the audit |
