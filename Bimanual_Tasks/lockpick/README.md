# lockpick: pick a pin-tumbler lock by feel (closed loop)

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
  (`common/compliant_hand.py`) are:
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

## The runs on the page

| run | mode | result (`analyze_lock.py`) |
|---|---|---|
| `f5` | closed loop, seed 5 (shown, 29.4 s) | Pins set in order 0, 1, 2. The plug turns 117.6 deg and all three drivers are trapped above the shear line: the lock is open. 53 segments, 65 min wall. |
| `r15` | open-loop control, seed 5 | `k1`'s commands (closed loop on seed 1) are replayed frame by frame in the same segments. Only the first driver sets. The plug turns 3.1 deg (at most 3.5 deg): not open. |

- **Page statement.** 5 of 5 unseen locks open; replaying one lock's motion opens none. This is the original evaluation:
  - closed loop `k0`-`k4` (seeds 0-4) opened 5/5;
  - `k1`'s or `k0`'s commands replayed on the other seeds (`r10`, `r13`, `r12`, `r14`, `r01`) opened 0/5;
  - the later seeded sweep: `k5`-`k8` 4/4, replays `r15`-`r18` 0/4.

  The page's f5/r15 pair comes from the strict force-only recheck on seed 5.
- **Video.** The open-loop video is cut at 22.7 s (`--t1 22.7`). After that, the commanded fingers fly about 5 cm from
  the stuck fingertips.

## Commands (`run.sh <step>`)

Outputs go to `SP.out("sweep", "lockpick")` = `$SW_OUT/sweep/lockpick/runs/<name>/`.

```bash
POL="--tau0 15.0 --tau-max 30.0 ..."                                   # full list in run.sh (all defaults, written out)
$SW_PY -B run_lock_force.py f5 --seed 5 --mode closed $POL             # closed loop (page)
$SW_PY -B run_lock_v1.py k1 --seed 1 --mode closed $POL                # source of the replayed commands
$SW_PY -B run_lock.py r15 --seed 5 --mode replay --ref k1 $POL         # open-loop control (page)
$SW_PY -B analyze_lock.py f5; $SW_PY -B analyze_lock.py r15            # ground truth
```

- **Steps:** `keys`, `dry`, `source`, `closed`, `open`, `truth`, `video`, `capture`, `audit`.
- **Cost on one H200:** f5 about 65 min, r15 about 52 min.
- **Source run k1.** It was recorded on 11-26 by the runner version of that date. The 11-28 update added a wrench check
  to the turn, and that earlier version was kept as `run_lock_v1.py`. k1 itself is not in the repository; `run.sh
  source` regenerates it. Its `motion.npz` is 0.5 MB.
- **Replay.** `--mode replay` reuses the reference run's segmentation, so the replay restarts the solver at the same
  steps.

## Solver

- **Build: spring solver.** `solver_patches/springs.diff` gives `$SW_CS_RUN_SPRING`, run in `$SW_SPRING_SRC`.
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

## Video

1. `render_lock_fix.py` is the render-audit GL tri-view. It shows:
   - the whole robot and the simulated lock, pins and tools;
   - the fingertip bodies at their simulated poses;
   - a cut-away of the plug and pins;
   - a strip of the tactile signals.

   Render-side changes: the robot's own IK copies of the force-controlled links are hidden (`common/fixdraw.py`), and
   `--flex` re-solves those fingers' joints so the drawn finger meets its simulated tip.
2. `lab_render/capture.py --cpu --fps 25` records the geometry (`--every 4 --ss 1`; r15 with `--t1 22.7`).
3. `lab_render.py` renders it with three task files:
   - `../lab_render/tasks/lockpick.json`: close view, pass 1;
   - `../lab_render/tasks/lockpick_wide.json`: wide view, pass 0;
   - `../lab_render/tasks/lockpick_cut.json`: cut-away, pass 2.

   Frames are encoded at 25 fps from frame 1. The Lab pipeline is not part of this folder (`$LAB` in run.sh).
4. **Audit.** `audit_lock.py <run> <out> --mode flex` checks the geometry as drawn. In f5, one frame has the left index
   MP 0.11 mm into the lock stand. In r15, the left index MP is up to 1.3 mm into the wrench, in 12 frames between 22.5 and
   23.0 s, around the 22.7 s cut.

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
| `render_lock_fix.py` | render-audit GL tri-view (input of the Lab capture) |
| `audit_lock.py` | per-frame interpenetration check of the drawn geometry (`common/audit_core.py`) |
| `../lab_render/tasks/lockpick.json`, `../lab_render/tasks/lockpick_wide.json`, `../lab_render/tasks/lockpick_cut.json` | Lab-render task files (close, wide, cut-away) (kept in the shared `../lab_render/tasks/`) |
