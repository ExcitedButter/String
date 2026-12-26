# Open a child-resistant cap

[Demo 22 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

The left hand holds a free bottle. Three fingers of the right hand (thumb, index, middle) press the cap down and twist it.
Touch tells whether the inner and outer teeth have engaged and whether the thread has run out. The hand then lifts the cap
off, carries it and sets it upright on the table.

- **Scene** (`cap_mesh.py`, `cap_scene.py`).
  - Bottle, inner cap and outer cap are three free stiff tet bodies.
  - The push-and-turn closure is about 2x real size: outer cap 60 mm across, neck thread 36 mm. The thread has two
    starts with a 20 mm lead, so 194 deg of turning takes the cap off.
  - The outer cap touches the inner cap only through contact (skirt, 8 dog teeth on each). Two springs on the axis
    complete it: a lift spring (400 N/m, compression only) and a tension-only retainer.
  - Friction: 0.1 bottle-table, 0.3 thread, 0.8 finger.
- **Hands.** Two YAM arms with Sharpa hands. Every hand link is a kinematic collider. The thumb, index and middle tips
  are force-controlled bodies (`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, K 3000 N/m, F_max 6 N). No pads.
- **Hidden start** (`--seed`, scene only): bottle offset up to 1.5 mm, outer-cap dog phase +-22.5 deg, lift-spring
  preload 0.7-1.3 N.
- **Policy** (`run_cap_force.py --mode closed`, strict force-only). The policy reads only fingertip tie forces minus their
  tares, resolved about the grasp axis, plus its own commands. It never reads an object pose.
  1. **Grasp** to target normal forces.
  2. **Push** until the summed axial force reaches F*.
  3. **Turn** in 9 deg segments, correcting the height from the force error before each segment.
     - Engagement: resisting torque of at least 0.02 N m. If the hand has turned past the backlash with no torque, F* is
       raised.
     - Slip: grip targets are multiplied by 1.25.
  4. **Tug** at the end of each stroke.
     - Pull above 1.2 N: the thread still holds.
     - The cap rises with only its own weight: the thread has run out, so the hand lifts, carries and puts the cap down.
       The landing is felt.
  5. **Re-grasp** for the next stroke.
  - The torque uses the measured tie-force vectors at the commanded anchor points. That is the only change from
    `run_cap.py`, which uses the simulated anchor points.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py childcap --setup
python3 -B tasks/run.py childcap --check
python3 -B tasks/run.py childcap
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `sweep/childcap/runs/dry_f5/motion.npz`.
The full run executes `source closed open truth` in order. Inspect
`sweep/childcap/runs/f5/truth.npz` and `sweep/childcap/runs/rr5/truth.npz` relative to the run directory.
Compare measured cap lift and rotation with the policy decisions.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference runs

| run | mode | result (`analyze_cap.py`, `coord_completed.py`) |
|---|---|---|
| `f5` | closed loop, seed 5 (shown, 44.3 s) | Six press-and-twist strokes. The cap is free, then set upright on the table 134.05 mm from the bottle (bottom 0.20 mm above the table, tilt 0.0 deg, last-second drift 0.0008 mm). 364 solver segments, 6452 s wall. |
| `rr5` | open-loop control, seed 5 | `c2`'s commands (closed loop on seed 2) are replayed frame by frame in the same segments. After five strokes the cap is not removed: it is still on the bottle (lateral shift 3.0 mm, bottom 107 mm above the table). |

- **Historical outcome.** On 7 unseen starts the cap comes off every time; replaying a successful run's commands opens it
  in 4 of 6.
  - Strict closed loop on seeds 1-7 (`f1`-`f7`): 7/7 removed and upright.
  - `c2`'s commands on the six other seeds: 4/6. `rr4` and `rr5` fail. `rr2`, on c2's own start, reproduces c2 bit for
    bit and is not counted.
- **Video.** In the page video only, the left hand's idle ring and little fingers are opened slightly (`--qfix`).

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py childcap --plan` before a long run. The CPU stages
are `prepare`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/childcap/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver

- **Build: spring solver.** `String_World/solvers/FEM/extensions/bimanual/patches/springs.diff` gives `$SW_CS_RUN_SPRING`, run in `$SW_SPRING_SRC`. It is
  not patched beyond the springs.
- **Settings:** dt 2 ms, Newton increment tolerance 0.005, 20 inner iterations, friction eps_v 3e-4, d_hat 0.2 mm.

## Ground truth

`analyze_cap.py <run>` reads the simulated vertices (`x_<step>.npy`) and writes `analysis.json` and `truth.npz`:

- the inner-cap rise along the thread;
- the outer-cap pose;
- whether the dog teeth are meshed;
- fingertip forces and tracking.

`coord_completed.py <run>` applies the success criteria, which were fixed before the bank was run. It writes
`coord_outcome.json`. The criteria:

- lateral separation above 40 mm;
- maximum inner rise above 10 mm;
- cap bottom between -0.5 and 1.5 mm above the table;
- tilt below 5 deg;
- drift below 1 mm in the last second.

These are post-hoc checks and never policy inputs.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/childcap.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#childcap).

## Caveats

- The cap is about 2x real size, because a Sharpa fingertip is about 15 mm thick.
- The strict closed-loop runs reuse starts already explored; they are not seven new held-out samples.
  - Closed loop needed 8 and 6 strokes on seeds 4 and 5; the fixed sequence has 5. The adaptive number of strokes is
    part of the controller.
- Known dimensions, search directions, force thresholds and the nominal IK motion are scripted priors.
- The solver is the spring build. The first step after each segment restart is friction-free (the limitation that
  `buckle_patched.diff` fixes). The sweep runs did not use that patch.
- Simulation only.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one step per argument |
| `cap_mesh.py` | closure geometry and tet meshes (bottle, inner cap with thread and teeth, outer cap) |
| `cap_scene.py` | solver scene without hands (bodies, lift spring, retainer, contact / Newton / PCG blocks) |
| `cap_robot.py` | two YAM arms + Sharpa hands: IK, FK, finger tables, collider keyframes |
| `keys.py` | CPU IK of the hand key poses, writes `keys.npz` |
| `keys.npz` | key poses (1.5 KB; also read by `../buckle` and `../battery`) |
| `cap_signals.py` | tactile signal series of a run as the policy computes them (caches `moments.npz` in the run dir) |
| `run_cap_force.py` | episode runner, strict force-only closed loop (f1-f7, page run f5) |
| `run_cap.py` | the same runner with simulated anchor points (recorded c2, the source of the fixed commands) |
| `replay_cap.py` | open-loop control: replays a reference run's commands with its segmentation (rr1-rr7) |
| `analyze_cap.py` | ground truth from the simulated states: `analysis.json`, `truth.npz` |
| `coord_completed.py` | success criteria on the finished run: `coord_outcome.json` |
| `audit_cap.py` | per-frame interpenetration check of the drawn geometry (`common/audit_core.py`) |
