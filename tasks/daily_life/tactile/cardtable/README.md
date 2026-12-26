# Stand two cards together on a table

[Demo 20 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

The first step of a card pyramid on a bare table, with no rack. Each hand (YAM arm + Sharpa hand) lifts a card from
the table edge, stands it up and leans the two cards together. It lowers each card until the fingertips feel the
table, which here is 8 mm higher than assumed. The open-loop control lowers by a fixed depth instead, and the frame
falls. The full pyramid is not built.

- **Scene.** Two free FEM cards, 8.89 x 6.35 cm (cloth shells: E 3 GPa, 0.3 mm, 800 kg/m3). They lie flat with one
  long edge 2.6 cm over the table's near edge. The table is a fixed box. Friction is 0.8 for card-card, card-table and
  card-finger contacts. No card vertex is fixed or scripted at any time.
- **Hands.** Every hand link is a kinematic collider. The thumb and index distal links are force-controlled bodies:
  `String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, K 1000 N/m, F_max 6 N. No pads and no added geometry.
- **Motion (per hand).**
  1. Pinch: index under the overhang, thumb on top.
  2. Raise: turn the card up about its foot edge, which stays on the table.
  3. Lift 3 cm, carry, lower.
  4. Lean 25 deg. A known 3 deg lag compensation (`--lean-comp 3`) is added.
  5. Release, park, then a 3 s watch.
- **Closed loop.** The hand lowers in 1 mm steps. It stops when the vertical tie force on its two fingertips rises by
  more than 0.08 N twice in a row (or by more than 0.16 N, or jumps by more than 0.25 N in one step).
  - The lean itself is not tactile (`--lean-tactile 0`). With the tactile lean, the force drift was larger than the
    signal from the partner card.
- **Unknown start.** `--du 0.8`: each card lies 8 mm along its length from where both policies assume it is.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py cardtable --setup
python3 -B tasks/run.py cardtable --check
python3 -B tasks/run.py cardtable
```

Use the [`checkpoint` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `render_audit/cardpyr_table/sim/runs/dry_f0_*/motion.npz`.
The full run executes `closed open truth` in order. Inspect
`render_audit/cardpyr_table/sim/runs/f0_*/analysis.json` relative to the run directory.
Check both `analysis.json` files for stability after release.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run

| run | mode | result (cp_analyze.py) |
|---|---|---|
| `f0_c7u_hg45` | closed (shown) | Both cards stand: lean 28.8 / 22.9 deg (nominal 25), centroid error 1.69 / 0.96 mm, drift 0.10 / 0.09 mm over the 3 s watch. Table felt after 17 mm (left) / 15 mm (right) of lowering; nominal is 8 mm. 13.58 s, 23 solver segments. |
| `f0_o5u_hg45` | open-loop control | Lowers the fixed 8 mm, so the cards are released 5-6 mm above the table. The frame collapses: A0 falls off the table, B0 ends flat. |

- Both runs are fresh simulations from t = 0 with the grip 5 mm higher (`--hg 4.5`) than the development pair
  `f0_c7u` / `f0_o5u`. In the drawing of `f0_c7u`, the kinematic right index went 1.5 mm into the table.
- The render audit made the pair. Its outputs are under `$SW_OUT/render_audit/cardpyr_table/sim/` (`runs/`, `logs/`).

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py cardtable --plan` before a long run. The CPU stages
are `dry`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/cardtable/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver

- **Build: `cs_run_ckpt`.** It is the spring build (`String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`) plus
  `String_World/solvers/FEM/extensions/bimanual/patches/ckpt.diff`. The binary is not committed.
- **What the patch does.** Every checkpoint also saves the contact active set with its augmented-Lagrangian
  multipliers (`ckpt_contact_<step>.bin`). `simulation.restart.contact` restores it, so a restarted segment does not
  take its first step frictionless.
- **Provenance.** The patch was recovered from the source tree that built the binary.
  - The build output there has the same md5 as the binary the runs used.
  - Stock `String_World/solvers/FEM/src` + `springs.diff` + `ckpt.diff` reproduces that source tree exactly.
- **Paths.** `$SW_CS_RUN_CKPT` sets the binary (default `$SW_OUT/build/fem/checkpoint/build/release/cs_run`). The solver runs in
  `$SW_SPRING_SRC`.
- **Settings.** PCG relative tolerance 1e-7 (1e-6 while the hands move), friction eps_v 1e-4 (3e-4 while moving),
  16 inner Newton iterations, dt 2 ms.

## Ground truth

`cp_analyze.py <run>` measures each card from its simulated vertices (`x_<step>.npy`):

- the foot and top edges and the lean from vertical;
- the centroid error against the nominal final pose;
- the drift after release and over the watch (hands parked).

A card counts as standing when its final lean is within 5 deg of nominal and no vertex is more than 2 mm below the
table top.

- `cp_table.py` prints a one-line summary per run.
- `frame_check.py` prints leans, feet and the A0-B0 gap at release, at the end of the park and at the last step.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/cardtable.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#cardtable).

## Caveats

- One A-frame of two free cards, not the pyramid.
  - Later work toward the 2-level pyramid (`cardpyr3_open`) built only the first A-frame, open loop. Placing the
    second frame knocked the first over. That work is not included.
- The solver is modified outside the repository (`ckpt.diff`).
- The start offset is hidden from the policy but known to the experimenter.
- The lean uses a calibrated prior (3 deg lag compensation), not touch.
- Across the 10 development runs, closed and open separated only once the lag compensation was added. Those runs are
  not a held-out success rate.
- The outcome after release is sensitive: the apex is edge on edge, and the feet slide 2-16 mm at release.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one step per argument |
| `cpt_paths.py` | runs root (`CPT_ROOT` / `SP.out("cardpyr_table")`), solver binary, render-audit root (new, like `run.sh`) |
| `cpt_build.py` | episode builder: scene, IK motion, closed / open lowering policy, segment runner, `--dry` clearance check |
| `cp_geom.py` | card / grip / box geometry (cm), final A-frame poses, lying poses |
| `cp_scene.py` | solver scene dict without hands (cards as cloth shells, box colliders, contact / Newton / PCG blocks) |
| `cp_robot.py` | two YAM arms + Sharpa hands: IK, FK, thumb gap table, collider keyframes |
| `cp_check.py` | CPU clearance check of hands vs cards / boxes (used by `--dry`) |
| `dryrep.py` | summary of a dry run's clearance table and joint speeds |
| `cp_analyze.py` | ground truth per card (lean, centroid error, drift, standing); writes `analysis.json` |
| `cp_table.py` | one-line summary per run (events + analysis) |
| `frame_check.py` | A-frame state at release, end of park and last step |
| `adapter_cpt.py` | adapter of the render audit's interpenetration check for these runs |
