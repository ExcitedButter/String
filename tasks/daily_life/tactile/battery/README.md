# Seat a battery in a hand-held box

[Demo 18 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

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
  both hands are force-controlled bodies (`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`): right K 5000 N/m, left K 6000 N/m, F_max 12 N.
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

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py battery --setup
python3 -B tasks/run.py battery --check
python3 -B tasks/run.py battery
```

Use the [`buckle` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `battery/runs/dry_v14s4/motion.npz`.
The full run executes `source closed open truth` in order. Inspect
`battery/runs/v14s4/truth.npz` and `battery/runs/o14s4/truth.npz` relative to the run directory.
Compare the seating flag, end gap and tilt for both controls.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference runs

| run | mode | result (`analyze_bat2.py`, `summarize.py`) |
|---|---|---|
| `v14s4` | closed loop, s4 (shown) | The battery sits 4 mm off in the hand and still seats: + end 0.16 mm from the post, tilt -0.07 deg, lips 0.71 mm open. Tug 0.75 N, so it is retained. Its own part took 28 segments, 820 s solver wall. |
| `o14s4` | open-loop control, s4 | `v14n`'s commands (v14 on the nominal start) are replayed frame by frame in the same segments. Not seated: the battery jams on top of the + post, tilted 11.9 deg (+ end 2.9 mm short). |

- **Historical outcome.** Closed loop seats it in 6 of 6 starts (nominal and s1-s5). The open-loop replay of v14n seats it
  in 3 of 5: s1-s3 seat, s4 and s5 do not.
  - On s1-s3 the V-groove, the lip ramps and the grip align the battery passively.
- **Branch runs.** Both page runs continue from earlier runs on the same start. `run_bat.py --branch SRC --branch-phase
  push` rebuilds SRC's commands up to the start of its push phase (CPU), copies its states and the checkpoint there, and
  continues.
  - v14s4 continues from v10s4 (closed loop, v10 policy, from t = 0).
  - o14s4 continues from o10s4 (replay of v10n, from t = 0).
  - Up to the push phase, v10 and v14 are the v7 policy. v14 changed only push and later.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py battery --plan` before a long run. The CPU stages
are `prepare`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/battery/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver build

- **Build: `cs_run_patched`.** It is `String_World/solvers/FEM/extensions/bimanual/patches/springs.diff` + `String_World/solvers/FEM/extensions/bimanual/patches/buckle_patched.diff`, the same patch
  and the same binary as `../buckle` (md5 a6962b36...). Point `SW_CS_RUN_PATCHED` at the binary (default
  `$SW_OUT/build/fem/buckle/build/release/cs_run`); it runs in `$SW_SPRING_SRC`. Not committed.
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

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/battery.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#battery).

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
| `adapter_bat.py` | adapter of the render audit's interpenetration check for battery runs |
