# Release a side-release buckle

[Demo 18 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

The buckle starts latched, with prongs 35% stiffer than nominal (hidden from the policy). The left hand holds the male
part. Two right fingers (thumb from below, middle from above) press the two side buttons. Touch tells whether the
buttons are fully in and whether the plug has let go. The left hand then pulls the plug out.

- **Scene** (`bk_geom.py`, `bk_scene.py`).
  - The male tongue and female housing are free voxel-tet Neo-Hookean bodies. The male's Young's modulus is
    3.5e7 x `k_scale`: its prongs are the springs.
  - Two straps are cloth sheets with their far ends pinned.
  - The geometry is about 2x a 25 mm buckle.
  - `--start latched` begins with the hooks engaged. Nothing is scripted into place during the release.
- **Hands.** Two YAM arms with Sharpa hands. Every hand link is a kinematic collider. The six thumb, index and middle tips
  are force-controlled bodies (`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, K 3000 N/m, F_max 10 N). No pads.
- **Policy** (`run_bk8.py`, release v3.4 with `--force-only`). It reads only the fingertip tie forces, the per-finger
  normal forces and its own commands.
  1. **Re-grasp:** feel for the housing's mid rib.
  2. **Touch:** feel both buttons.
  3. **Squeeze** under force control (`--sq-mode force`) until both buttons are bottomed.
  4. **Probe:** a force-capped pull (about 2.5-3 N at most by construction).
     - Held: back off and re-centre the male (sequence +-0.7 ... +-2.8 mm), then probe again.
     - Clear: keep pulling with the buttons kept squeezed.
  5. **Verify:** open, retake and pull 28 mm. A pull below 2.5 N means released.
  - `--p-end-clear 0.9` (run_bk8.py) also requires the mean final probe pull to be below 0.9 N before "clear".

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py buckle --setup
python3 -B tasks/run.py buckle --check
python3 -B tasks/run.py buckle
```

Use the [`buckle` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `buckle/runs/dry_r7_L135/motion.npz`.
The full run executes `source closed open truth` in order. Inspect
`buckle/runs/r7_L135/truth.npz` and `buckle/runs/r7_open_L135/truth.npz` relative to the run directory.
Compare release and ear engagement for the feedback and replay policies.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference runs

| run | mode | result (`analyze_bk3.py`) |
|---|---|---|
| `r7_L135` | closed loop, prongs x1.35 (shown) | Both buttons pressed after two force probes. The buckle releases and the plug is pulled out to -44.01 mm, with both ears clear: SEPARATED. 13.7 s simulated, 154 segments, 2180 s wall. |
| `r7_open_L135` | open-loop control, x1.35 | `r6_L13g`'s commands are replayed frame by frame, including its per-segment force caps and segments. `r6_L13g` is the same policy on the x1.3 start. The prongs are not pressed in and the buckle stays LATCHED: the plug ends at -2.15 mm with both ears engaged. |

- **Historical outcome.** On the four stiffest starts (x1.15, x1.25, x1.35, x1.45), closed loop releases 4/4 and the fixed
  motion 1/4.
  - x1.15 was explored earlier and also releases open loop.
  - On the three new stiffnesses it is 3/3 against 0/3.
- **Stiffness.** Stiffness is hidden from the policy but known to the experimenter. A softer buckle also opens open loop.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py buckle --plan` before a long run. The CPU stages
are `prepare`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/buckle/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver build

- **Build: `cs_run_patched`.** It is `String_World/solvers/FEM/extensions/bimanual/patches/springs.diff` + `String_World/solvers/FEM/extensions/bimanual/patches/buckle_patched.diff`. Point
  `SW_CS_RUN_PATCHED` at the binary (default `$SW_OUT/build/fem/buckle/build/release/cs_run`); it runs in `$SW_SPRING_SRC`. The binary
  is not committed.
  - `--solver cs_run_spring` selects the unpatched spring build.
- **What the patch does.** On the first step after a segment restart, the friction snapshot is re-taken once contact
  detection has rebuilt the active set. This removes the one friction-free step per restart: the grip sag per restart
  goes from 0.156 mm to -0.045 mm.
- **Provenance.** The patch is the battery task's solver source (`battery/solver_src`). Its build is byte-identical to the
  `cs_run_patched` binary used here and in `../battery` (md5 a6962b36...). Stock `FEM/src` + `springs.diff` +
  `buckle_patched.diff` reproduces that source tree exactly.
- **Settings:** dt 2 ms, Newton increment tolerance 0.005, 20 inner iterations, friction eps_v 3e-4.

## Ground truth

`analyze_bk3.py <run>` reads the simulated parts (`x_<step>.npy`) and writes `analysis.json` and `truth.npz`:

- the male origin along the insertion axis in the female frame;
- prong deflection;
- engagement of each ear behind its catch bar;
- the parts' height change.

The end state is SEPARATED when both ears are clear and the male is out, and LATCHED when the ears are engaged. The
policy's own verdict ("felt: released") is printed beside it.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/buckle.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#buckle).

## Caveats

- Only the hands and the buckle are drawn: the arms are not simulated and would cross.
- The solver is modified outside the repository (`buckle_patched.diff`). This is a material numerical change from the
  spring build.
- A small engineered bank of four stiffnesses, not a reliability estimate. x1.15 is a regression start.
- The fixed commands come from a different start (x1.3) and keep their own segment schedule.
- Dimensions, the nominal approach / regrasp waypoints, the 6 mm back-off, force caps, thresholds and the search order
  are scripted priors.
- A low probe force means the residual contact eased; separation is confirmed by the verification pull.
- The strap ends are pinned.
- Simulation only.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one step per argument |
| `bk_geom.py` | buckle geometry (male with prongs and hooks, female housing with catch bars and buttons), voxel tet meshes, frames |
| `bk_scene.py` | solver scene without hands (two parts, two pinned straps, hidden `k_scale`, solver block) |
| `bk_robot.py` | two YAM arms + Sharpa hands: IK, FK, finger tables, collider keyframes; builds `keys.npz` / `tables.npz` if missing (uses `../childcap/keys.npz`, `cap_mesh.py`) |
| `keys.npz`, `tables.npz` | key poses and finger gap tables (1 KB, 6.5 KB) |
| `bk_signals.py` | tactile signal series of a run as the policy computes them |
| `run_bk8.py` | episode runner v8 (release v3.4 + `--p-end-clear`): page runs r7_L135 and r7_open_L135 (`--replay`) |
| `run_bk7.py` | runner v7, which recorded r6_L13g, the source of the replayed commands |
| `analyze_bk3.py` | ground truth from the simulated states: `analysis.json`, `truth.npz` |
| `adapter_bk.py` | adapter of the render audit's interpenetration check for buckle runs |
