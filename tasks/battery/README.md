# battery: put a battery into a hand-held box by feel (closed loop)

The left hand lifts a battery box by its handle and holds it. Three fingers of the right hand pinch the battery, carry it
over and insert it. Touch tells whether the minus end has pushed into the spring and whether the plus end has dropped
into place. A final tug checks that the snap tabs retain it.

- **Scene** (`bat_geom.py`, `bat_box.py`, `bat_scene2.py`).
  - **Battery:** a free stiff tet cylinder, 2x AA size (29 x 101 mm, 65.5 g).
  - **Box:** one free stiff tet body, 83.6 g. It has a V-groove, a back wall, the + post, two flexible snap tabs and a
    vertical handle.
  - **Spring plate:** a free tet tied to the back wall by 4 springs.
  - **Static:** the pedestal the box starts on and the V-cradle the battery starts in, 80 mm beside the box.
  - After the box is lifted 12 mm off the pedestal, it is held only by the left fingertips' contact. The battery is held
    only by the right fingertips' contact. Nothing is fixed or scripted.
- **Hands.** Two YAM arms with Sharpa hands. Every hand link is a kinematic collider. The thumb, index and middle tips of
  both hands are force-controlled bodies (`common/compliant_hand.py`): right K 5000 N/m, left K 6000 N/m, F_max 12 N.
  No pads.
- **Hidden start s4** (scene only). Box pose offset -2 / +1 mm with 1 deg yaw (so the box sits differently in the left
  hand), spring stiffness x1.2, and the battery lying 4 mm along its axis in the cradle (so it sits 4 mm off in the
  hand).
- **Sensing.** The policy uses the summed right-fingertip forces minus a hold tare: the compartment's force and moment on
  the battery. It reads nothing else besides its own commands, never a simulated pose.
- **Policy v14** (`run_bat.py`).
  1. **Settle** the minus end into the groove.
  2. **Push** along the groove, classifying the force slope: spring contact, false contact or blocked.
  3. **Lower** the plus end in pitch steps.
     - A click is a 45% drop in upward force.
     - Blocked (force at least 12.5 N): yaw toward a tab top if the force sits there, otherwise push 1 mm further into
       the spring.
  4. **Seat:** give back the extra pushes until the + post pushes back.
  5. **Tug:** a pull of at least 0.6 N means retained.
  - The left hand runs no feedback after its grasp.

## The runs on the page

| run | mode | result (`analyze_bat2.py`, `summarize.py`) |
|---|---|---|
| `v14s4` | closed loop, s4 (shown) | The battery sits 4 mm off in the hand and still seats: + end 0.16 mm from the post, tilt -0.07 deg, lips 0.71 mm open. Tug 0.75 N, so it is retained. Its own part took 28 segments, 820 s solver wall. |
| `o14s4` | open-loop control, s4 | `v14n`'s commands (v14 on the nominal start) are replayed frame by frame in the same segments. Not seated: the battery jams on top of the + post, tilted 11.9 deg (+ end 2.9 mm short). |

- **Page statement.** Closed loop seats it in 6 of 6 starts (nominal and s1-s5). The open-loop replay of v14n seats it
  in 3 of 5: s1-s3 seat, s4 and s5 do not.
  - On s1-s3 the V-groove, the lip ramps and the grip align the battery passively.
- **Branch runs.** Both page runs continue from earlier runs on the same start. `run_bat.py --branch SRC --branch-phase
  push` rebuilds SRC's commands up to the start of its push phase (CPU), copies its states and the checkpoint there, and
  continues.
  - v14s4 continues from v10s4 (closed loop, v10 policy, from t = 0).
  - o14s4 continues from o10s4 (replay of v10n, from t = 0).
  - Up to the push phase, v10 and v14 are the v7 policy. v14 changed only push and later.

## Commands (`run.sh <step>`)

Outputs go to `SP.out("battery")` = `$SW_OUT/battery/runs/<name>/`.

```bash
S4="--off -2 1 --yaw 1 --k-scale 1.2 --bat-dx 4"; X="--solver cs_run_patched"
$SW_PY -B run_bat.py v7n $X --f-block 9                                       # sources, in this order (run.sh source)
$SW_PY -B run_bat.py v10n $X --branch v7n --branch-phase press --f-lat-settle 0.3 --f-block 9
$SW_PY -B run_bat.py v14n $X --branch v7n --branch-phase push                 # the commands the control replays
$SW_PY -B run_bat.py v10s4 $X $S4 --f-block 9
$SW_PY -B run_bat.py o10s4 $X --replay v10n $S4 --f-block 9
$SW_PY -B run_bat.py v14s4 $X --branch v10s4 --branch-phase push $S4          # closed loop (page)
$SW_PY -B run_bat.py o14s4 $X --replay v14n --branch o10s4 --branch-phase push $S4   # open-loop control (page)
$SW_PY -B analyze_bat2.py v14s4; $SW_PY -B analyze_bat2.py o14s4              # ground truth (FINAL line)
```

- **Steps:** `keys`, `dry`, `source`, `closed`, `open`, `truth`, `video`, `capture`, `audit`.
- **Cost on one H200:** about 14 min of solver time for v14s4's own segments, 12 min for o14s4's.
- **Exactness.**
  - The v14n, v14s4 and o14s4 commands give exactly the recorded arguments.
  - v7n, v10n, v10s4 and o10s4 were recorded by earlier revisions of `run_bat.py`. Options added later take their
    current defaults:
    - `--r-post` and `--k-false`, and for v7n also `--f-lat-mend`, `--r-seat` and `--comp-max`, act only from the push
      phase on, which the page runs do not take from these sources.
    - `--f-lat-settle` acts in the settle phase, but its default (99 N) switches that extra test off.
    - `--bat-dx` defaults to 0, which is the nominal start.
  - The rebuilt sources are not verified bit-identical (no GPU here).

## Solver: modified outside the repository

- **Build: `cs_run_patched`.** It is `solver_patches/springs.diff` + `solver_patches/buckle_patched.diff`, the same patch
  and the same binary as `../buckle` (md5 a6962b36...). Point `SW_CS_RUN_PATCHED` at the binary (default
  `$SW_OUT/battery/cs_run_patched`); it runs in `$SW_SPRING_SRC`. Not committed.
- **What the patch does.** On the first step after a segment restart, the friction snapshot is re-taken after contact
  detection. This removes one friction-free step per restart: grip sag 0.156 mm becomes -0.045 mm.
- **Provenance.** The patch is the diff of this task's original solver source (`battery/solver_src`) against the spring
  build. That tree's build is byte-identical to the binary the runs used.
- **Settings:** dt 2 ms, Newton increment tolerance 0.005, 20 inner iterations, friction eps_v 3e-4.

## Ground truth

`analyze_bat2.py <run>` reads the simulated battery, box and plate (`x_<step>.npy`) and writes `truth.npz`. Its FINAL
line gives:

- the `seated` flag;
- both ends' height and lateral offset in the channel;
- tilt and yaw;
- the + end's gap to the post;
- the tab opening and the plate position;
- the box's motion in the left hand and the left grip's T/N.

`summarize.py` prints, per run, the policy's felt events next to that truth.

## Video

1. `render_bat_fix.py` is the render-audit GL tri-view. It shows:
   - the whole robot (IK replay) and every simulated body;
   - a cut-away of the box, drawn in the box's frame so the held box does not move through the fixed camera;
   - a strip of the tactile signals.

   The force-controlled fingertips are drawn as their simulated envelopes at actual size. The robot's own copies of
   those links are removed (`../buckle/tools/fixcommon.TipHider`).
2. `lab_render/capture.py --cpu --fps 25` records it (`--every 2 --ss 1`; captures `battery_v14s4f`, `battery_o14s4f`).
3. `lab_render.py` renders it with three task files:
   - `../lab_render/tasks/battery.json`: close view, pass 1;
   - `../lab_render/tasks/battery_wide.json`: wide view, pass 0;
   - `../lab_render/tasks/battery_cut.json`: cut-away, pass 2.

   Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in run.sh).
4. **Audit.** `../buckle/tools/audit_run.py adapter_bat.py <run>` finds no hand-hand and no hand-object or hand-table
   overlap of the drawn links in v14s4 or o14s4. Two overlaps remain:
   - fingertip envelopes inside their own phalanx: up to 3.9 / 4.1 mm (force-control lag, hidden in the finger);
   - the undrawn IK fingertip copies vs the battery: up to 1.9 / 2.6 mm.

## Caveats

- The battery is 2x AA size (and lighter than a scaled cell).
- The snap tabs are 0.4x the first round's stiffness, a known design change.
- The solver is modified outside the repository (`buckle_patched.diff`).
- The page's runs are branches of earlier runs (see above); the starts are known to the experimenter.
- The left hold is at its limit: the box moved 1.6-3.9 mm and up to 4.5 deg, with momentary slip, but held in every run.
- Known geometry, the nominal approach, thresholds and step sizes are scripted priors.
- Simulation only.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one step per argument |
| `bat_geom.py` | battery / plate / tab geometry, tet meshes and static colliders (compartment frame) |
| `bat_box.py` | the free box: groove, back wall, + post, snap tabs, handle; pedestal and cradle |
| `bat_scene.py` | first-round scene (solver block, `D_HAT`; imported by `bat_scene2.py`) |
| `bat_scene2.py` | bimanual scene without hands (battery, plate on 4 springs, free box, hidden start) |
| `bat_robot.py` | two YAM arms + Sharpa hands: IK, FK, finger tables, collider keyframes; builds `robot/*.npz` if missing (uses `../childcap/keys.npz`) |
| `robot/keys.npz`, `robot/keys_left.npz`, `robot/tables.npz`, `robot/tables_left.npz` | key poses and finger gap tables (0.5-3 KB each) |
| `run_bat.py` | episode runner: closed loop (v14), `--replay` open-loop control, `--branch` continuation |
| `analyze_bat2.py` | ground truth from the simulated states: `truth.npz`, FINAL line |
| `summarize.py` | one block per run: hidden start, felt events, truth, left hold, cost |
| `render_bat_fix.py` | render-audit GL tri-view (input of the Lab capture) |
| `adapter_bat.py` | adapter of the render audit's interpenetration check for battery runs |
| `../lab_render/tasks/battery.json`, `../lab_render/tasks/battery_wide.json`, `../lab_render/tasks/battery_cut.json` | Lab-render task files (close, wide, cut-away) (kept in the shared `../lab_render/tasks/`) |
