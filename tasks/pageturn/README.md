# pageturn: turn exactly one page by feel (closed loop)

A thick open book lies on the table. The lower pages and the cover form one static block. The leaves on top are
simulated 0.2 mm paper shells (FEM cloth), pinned along the spine. The task is to turn the top right leaf over to the
left stack, and only that leaf.

The hidden start (`--dz` book height offset, `--mu-pp` paper-paper friction, `--mu-pair` friction of the top two right
leaves, which makes a stuck pair) is never read by the policy. The policy reads only the tie forces of three
force-controlled fingertip links (`common/compliant_hand.py`, no pads; tare removed), plus its own commands. The three links
are the right index tip, the left middle tip and the left index tip. The loop runs on `onesheet/tactile_loop.SegmentRunner`,
imported through `SP.task_dir("onesheet")`.

1. **Touch and rub.** The right fingertip finds the paper. The press ends when the normal force reaches N*. It rubs 1.5 cm
   toward the spine in one segment. If T/N ≥ 0.9 the tip slid on the paper, so N* is raised and the rub repeats. Otherwise
   the leaf has buckled and follows the tip.
2. **Insert and probe.** The left middle finger goes under the arch and lifts it in 1 mm steps. If the stiffness exceeds
   70 mN/mm, two leaves came up. The policy lets them down, lays them back, lowers N* by bisection and tries again (up to
   `--max-tries`).
3. **Release (yield).** The right tip follows the force it feels until the leaf stops pushing, then leaves sideways.
4. **Carry and catch.** The leaf is carried over the spine. It counts as "caught" when the left index tip feels it. Only
   then does it go down onto the left stack.

## The run on the page: `pageturn/pt-fD`

The hidden start D is a book 1.0 mm lower than nominal, with the top pair stuck at μ 0.5. The run is one uninterrupted episode of 128 segments.

- **Policy:**
  - The tip slides on the first rub, so N* is doubled.
  - Probe: 82 mN/mm, judged TWO leaves. The policy lets them down and N* becomes 0.85.
  - Probe: 55 mN/mm, judged ONE leaf, so the leaf is turned.
- **Ground truth** (`analyze_pt.py pt-fD`):
  - Only the top leaf was lifted at the weighing (`pR4`).
  - Final angles: top leaf 180.2°, the leaf below 0.0°. Result: ONE leaf turned.
  - The other leaves drift at most 0.10 mm.
  - Release peak speed 140 °/s, way down 76 °/s.
- **Open-loop control `pt-oD`:** it replays the commands of the reference episode `pt-m1` on start D. Result: NOT turned.

Page summary:
- **4 unseen starts:**
  - Closed loop turned exactly one page 3 times: `pt-yA`, `pt-yB`, `pt-fD`.
  - On `pt-eC` it gave up after three two-leaf verdicts. That is a safe abort: the book was left undisturbed.
  - Open loop (`pt-oA..oD`) turned exactly one page on 1 of 4. `pt-oB` and `pt-oD` were not turned; `pt-oC` turned two leaves.
- **Probe threshold:** it was calibrated on starts A, B, C (`pt-bA..bC`), so only D is unseen.
- **5-start re-test** (`$SW_OUT/sweep/pageturn`, starts 1/2/3/4/6):
  - Closed loop: one leaf twice (`c2`, `c6`), safe abstentions on the stuck-pair starts (`c1`, `c3`, `c4`).
  - Open loop: one leaf twice (`o2`, `o6`), none twice, and two leaves once (`o3`).
- **Result:** the hand feels two pages come up, retries, and turns exactly one.

## Commands

Paths come from `common/env.sh` / `common/swpaths.py`. Outputs go to `$SW_OUT/pageturn/runs/<name>`. Override the
sub-directory with `SW_PAGETURN_DIR`.

```sh
bash run.sh closed   # = $SW_PY -B run_pt.py pt-fD --mode closed --dz -1.0 --mu-pair 0.5 --max-tries 4; analyze_pt.py pt-fD
bash run.sh open     # = $SW_PY -B run_pt.py pt-oD --mode open --replay data/pt-m1 --dz -1.0 --mu-pair 0.5;  analyze_pt.py pt-oD
bash run.sh starts   # starts A, B, C (closed and open)
bash run.sh retest   # the 5-start re-test
```

Notes on the runs:
- `data/pt-m1/commands.json` holds the recorded command list of the reference episode `pt-m1`. Every open-loop control
  replays it. `--replay` takes a directory, either relative to the output dir (as `runs/pt-m1` originally) or absolute.
- `pt-eA/eB/eC` were run with round 2 of the policy (`run_pt_v2.py`). That file is identical to `run_pt.py --release v2`;
  `run.sh` uses the latter.
- `pt-yA/yB` continue `pt-eA/eB` from their last drag (`--branch`) with the final policy.
- `pt-fD` took 2.8 h on one GPU and `pt-oD` took 31 min.

## Solver

The spring build of the FEM solver (`solver_patches/springs.diff`): `$SW_CS_RUN_SPRING`, run with cwd `$SW_SPRING_SRC`. The
original copy `pageturn/bin/cs_run_spring` is byte-identical to `fem_spring/src/build/release/cs_run` and is not committed.

## Ground truth

`analyze_pt.py <name>` reads the simulated leaf vertices after the episode (the policy never sees them). It prints, per policy
phase:
- the rise and angle of the top leaf and of the leaf below, and the drift of the other leaves;
- the leaves lifted more than 3 mm at the weighing;
- the final angles, giving the verdict ONE / TWO / NOT turned;
- the release swing and its speeds.

## Video

The page video is a Lab render made with the shared tools in `../lab_render` (README there):

1. **Fixed renderer.** `render_pt_fix.py` draws the tri-view plus the tactile strip `pt_strip.py`. The robot's IK copies of
   the force-controlled links are hidden (`common/fixdraw.Hider`), and the simulated envelope bodies are drawn. With
   `--flex`, the finger joints are re-solved so that the drawn finger meets its simulated tip.
2. **Capture on the CPU.** `bash run.sh capture` runs
   `../lab_render/capture.sh pageturn_fDx render_pt_fix.py --name pt-fD --every 4 --ss 1 --flex --out $LR/cap/pageturn_fDx/_null.mp4`
   and does the same for `pt-oD`. This gives 747 and 276 frames at 25 fps.
3. **Blender render and encode.** `bash run.sh render` runs `../lab_render/render_all.sh pageturn_fDx pageturn close wide`.
   It uses `../lab_render/tasks/pageturn.json` and `pageturn_wide.json`.

`audit_pt.py` is the CPU interpenetration audit of the drawn frames (`bash run.sh audit`, `--mode flex`).

## Caveats (as on the page)

- On the 5-start re-test both modes succeed twice, but closed loop never turns two pages.
- Tightly stuck pages remain unsolved: the closed loop abstains (start C, re-test starts 1/3/4).
- The probe threshold was calibrated on starts A–C; only D is unseen (margins +17 % / −21 %).
- Prescribed parts: the leaves are pinned at the spine (the book's binding), the arm motion is IK, and the carry way-points
  are fixed.
- Closed and open runs have different segment counts. Segment restarts release stored friction, which is a numerical
  confound.

## Files

| File | Purpose |
|---|---|
| `run_pt.py` | Episode runner: closed-loop policy (`--mode closed`), open-loop replay (`--mode open --replay`), `--branch`, `--release yield|v2` |
| `pt_scene.py` | Book scene for the solver (leaves, binding pins, static block, contact/friction table; hidden start parameters) |
| `pg_common.py` | Book layout and leaf meshes (sizes, pin lines, fan, gutter) |
| `pt_robot.py` | Two-arm command interface: commands → IK → FK → hand collider keyframes (CPU) |
| `analyze_pt.py` | Ground truth of an episode (leaf rise/angles per phase, final verdict) |
| `pt_strip.py` | Tactile strip drawn under the video (PIL); standalone `python pt_strip.py <name> <t,t,...>` writes strip PNGs to `$SW_OUT/pageturn/frames` |
| `render_pt_fix.py` | Fixed tri-view renderer; the Lab capture source |
| `audit_pt.py` | CPU interpenetration audit of a rendered run |
| `data/pt-m1/commands.json` | Recorded commands of the reference episode `pt-m1` (the open-loop script) |
| `run.sh` | Exact commands of the page runs, the other starts, the re-test, capture/render and audit |
