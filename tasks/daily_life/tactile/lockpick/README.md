# Pick a pin-tumbler lock

[Demo 27 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

One hand keeps a light torque on the plug: the left index finger presses the tension wrench's handle. The other hand
holds a pick and pushes the three pins up one by one. Touch tells which pin binds and when the torque gives (a pin has
set). Once all pins are set, the finger turns the plug.

- **Scene** (`lock_mesh.py`, `lock_scene.py`).
  - A pin-tumbler lock scaled about 2.5x: plug R 20 mm, 46 mm long; three 6 mm key pins and 8 mm drivers.
  - The plug, the pins, the wrench and the pick are free tet bodies. Each driver is pushed down by a compression
    spring. The plug has a return spring.
  - The housing is a static collider.
- **Hidden lock** (`--seed`): binding order (driver-chamber offsets), key-pin lengths, pin friction and return-spring
  preload. The policy never reads the seed, the lock parameters, or any simulated pose of the plug, pins or tools.
- **Hands.** Two YAM arms with Sharpa hands. Every hand link is a kinematic collider. The force-controlled links
  (`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`) are:
  - the right thumb, index and middle tips and the middle phalanx, which hold the pick (K 6000 N/m, F_max 5 N);
  - the left index tip on the wrench (K 60 N/m, F_max 1 N).
- **Sensing.**
  - `F_pick`: vertical sum of the five pick links' tie forces, i.e. the force of the pick tip on a pin.
  - `tau_w`: moment about the plug axis of the wrench finger's tie force.
- **Policy** (`run_lock_force.py --mode closed`, strict force-only).
  1. **Tension:** hold `tau_w` at a target (P control through the soft tie).
  2. **Probe** each unset pin with one pump, all in one solver segment. A pin whose force stands out (at least 1.3x the
     lowest) is the binding pin. If none stands out, torque is raised.
  3. **Lift** the binding pin higher pump by pump.
     - A drop in `tau_w` means the pin has set.
     - Force above 0.7 N without a set is a jam: the torque is lowered.
  4. **Yield check:** after each set, test whether the plug is free.
  5. **Turn** the plug in 10 deg segments to 92 deg, with a wrench check after each segment.
  - The torque uses the measured tie forces at the commanded anchors. This differs from `run_lock.py`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py lockpick --setup
python3 -B tasks/run.py lockpick --check
python3 -B tasks/run.py lockpick
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `sweep/lockpick/runs/dry_f5/motion.npz`.
The full run executes `source closed open truth` in order. Inspect
`sweep/lockpick/runs/f5/truth.npz` and `sweep/lockpick/runs/r15/truth.npz` relative to the run directory.
Compare the measured plug and pin states to the feedback decisions.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference runs

| run | mode | result (`analyze_lock.py`) |
|---|---|---|
| `f5` | closed loop, seed 5 (shown, 29.4 s) | Pins set in order 0, 1, 2. The plug turns 117.6 deg and all three drivers are trapped above the shear line: the lock is open. 53 segments, 65 min wall. |
| `r15` | open-loop control, seed 5 | `k1`'s commands (closed loop on seed 1) are replayed frame by frame in the same segments. Only the first driver sets. The plug turns 3.1 deg (at most 3.5 deg): not open. |

- **Historical outcome.** 5 of 5 unseen locks open; replaying one lock's motion opens none. This is the original evaluation:
  - closed loop `k0`-`k4` (seeds 0-4) opened 5/5;
  - `k1`'s or `k0`'s commands replayed on the other seeds (`r10`, `r13`, `r12`, `r14`, `r01`) opened 0/5;
  - the later seeded sweep: `k5`-`k8` 4/4, replays `r15`-`r18` 0/4.

  The page's f5/r15 pair comes from the strict force-only recheck on seed 5.
- **Video.** The open-loop video is cut at 22.7 s (`--t1 22.7`). After that, the commanded fingers fly about 5 cm from
  the stuck fingertips.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py lockpick --plan` before a long run. The CPU stages
are `prepare`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/lockpick/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver

- **Build: spring solver.** `String_World/solvers/FEM/extensions/bimanual/patches/springs.diff` gives `$SW_CS_RUN_SPRING`, run in `$SW_SPRING_SRC`.
- **Settings:** dt 2 ms, Newton increment tolerance 0.005, 20 inner iterations, friction eps_v 3e-4, PCG relative
  tolerance 1e-3, pick density 700 kg/m3.

## Ground truth

- `analyze_lock.py <run>` reads the simulated plug and pins and writes `truth.npz` and `result.json`. It reports:
  - the plug angle;
  - key-pin and driver heights;
  - which drivers are trapped above the shear line.

  The lock counts as open when every driver is trapped and the plug has turned.
- `eval_events.py` scores each policy decision against the truth: set detection, binding-pin choice, torque drop. For
  f5: 3 sets hit, 0 missed, 0 false; 3/3 binding pins chosen correctly.
- `replay_truth.py` gives the truth phase by phase for a replay.
- `summary.py` prints one line per run.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/lockpick.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#lockpick).

## Caveats

- The lock is scaled 2.5x so the Sharpa fingertips can work in it.
- The strict seeds 5 and 6 are a subset of the starts already used, not new independent samples.
- The lock housing is a fixed fixture.
- Nominal geometry, IK motion, thresholds and the search order are scripted priors.
- The solver is the spring build: the first step after each restart is friction-free. The friction-critical pumps are
  each run in one segment.
- Simulation only.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one step per argument |
| `lock_mesh.py` | lock geometry and tet meshes (plug, pins, housing collider, wrench, pick) |
| `lock_scene.py` | solver scene without hands (driver / return springs, hidden lock parameters per seed) |
| `lock_robot.py` | two YAM arms + Sharpa hands: IK, FK, collider keyframes |
| `keys.py` | CPU IK of the hand key poses, writes `keys.npz` |
| `keys.npz` | key poses (1.5 KB) |
| `run_lock_force.py` | episode runner, strict force-only closed loop (page run f5) |
| `run_lock.py` | runner with the wrench check; `--mode replay` is the open-loop control (page run r15) |
| `run_lock_v1.py` | the runner before the wrench check (11-26 to 11-28), which recorded k1, the replay source |
| `analyze_lock.py` | ground truth from the simulated states: `truth.npz`, `result.json` |
| `eval_events.py` | policy decisions vs ground truth, pump by pump |
| `replay_truth.py` | ground truth of a replay, phase by phase |
| `summary.py` | one-line table per run |
| `audit_lock.py` | per-frame interpenetration check of the drawn geometry (`common/audit_core.py`) |
