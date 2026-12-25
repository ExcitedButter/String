# cardtable: stand two cards into an A-frame on the table (closed loop)

The first step of a card pyramid on a bare table, with no rack. Each hand (YAM arm + Sharpa hand) lifts a card from
the table edge, stands it up and leans the two cards together. It lowers each card until the fingertips feel the
table, which here is 8 mm higher than assumed. The open-loop control lowers by a fixed depth instead, and the frame
falls. The full pyramid is not built.

- **Scene.** Two free FEM cards, 8.89 x 6.35 cm (cloth shells: E 3 GPa, 0.3 mm, 800 kg/m3). They lie flat with one
  long edge 2.6 cm over the table's near edge. The table is a fixed box. Friction is 0.8 for card-card, card-table and
  card-finger contacts. No card vertex is fixed or scripted at any time.
- **Hands.** Every hand link is a kinematic collider. The thumb and index distal links are force-controlled bodies:
  `common/compliant_hand.py`, K 1000 N/m, F_max 6 N. No pads and no added geometry.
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

## The run on the page

| run | mode | result (cp_analyze.py) |
|---|---|---|
| `f0_c7u_hg45` | closed (shown) | Both cards stand: lean 28.8 / 22.9 deg (nominal 25), centroid error 1.69 / 0.96 mm, drift 0.10 / 0.09 mm over the 3 s watch. Table felt after 17 mm (left) / 15 mm (right) of lowering; nominal is 8 mm. 13.58 s, 23 solver segments. |
| `f0_o5u_hg45` | open-loop control | Lowers the fixed 8 mm, so the cards are released 5-6 mm above the table. The frame collapses: A0 falls off the table, B0 ends flat. |

- Both runs are fresh simulations from t = 0 with the grip 5 mm higher (`--hg 4.5`) than the development pair
  `f0_c7u` / `f0_o5u`. In the drawing of `f0_c7u`, the kinematic right index went 1.5 mm into the table.
- The render audit made the pair. Its outputs are under `$SW_OUT/render_audit/cardpyr_table/sim/` (`runs/`, `logs/`).

## Commands (`run.sh <step>`)

`run.sh` sets `CPT_ROOT=$SW_OUT/render_audit/cardpyr_table/sim`, the layout of the page's runs. With `CPT_ROOT`
unset, the scripts write to `SP.out("cardpyr_table")` = `$SW_OUT/cardpyr_table` (`runs/<name>/`, `logs/`).

```bash
COMMON="--ops f0 --lean-comp 3.0 --du 0.8 --hg 4.5"
$SW_PY -B cpt_build.py dry_f0_c7u_hg45 $COMMON --mode closed --lean-tactile 0 --dry   # CPU check, no solver
$SW_PY -B cpt_build.py f0_c7u_hg45 $COMMON --mode closed --lean-tactile 0              # closed loop (page)
$SW_PY -B cpt_build.py f0_o5u_hg45 $COMMON --mode open                                 # open-loop control
$SW_PY -B cp_analyze.py f0_c7u_hg45; $SW_PY -B cp_analyze.py f0_o5u_hg45               # ground truth
```

- Steps: `dry`, `closed`, `open`, `truth`, `video`, `capture`, `audit`.
- Cost on one H200: closed about 2.3 h, open about 2.1 h. The dry check takes about 4 min on CPU.
- `cpt_build.py` cuts the episode into solver segments (`tactile_loop.SegmentRunner`). Each segment restarts from the
  last checkpoint, and the policy reads the fingertip tie forces between segments.
- `--branch SRC:PHASE --replay-touch SRC` continues another run from a saved phase. The page's runs do not use it.

## Solver

- **Build: `cs_run_ckpt`.** It is the spring build (`solver_patches/springs.diff`) plus
  `solver_patches/ckpt.diff`. The binary is not committed.
- **What the patch does.** Every checkpoint also saves the contact active set with its augmented-Lagrangian
  multipliers (`ckpt_contact_<step>.bin`). `simulation.restart.contact` restores it, so a restarted segment does not
  take its first step frictionless.
- **Provenance.** The patch was recovered from the source tree that built the binary.
  - The build output there has the same md5 as the binary the runs used.
  - Stock `String_World_Solver/FEM/src` + `springs.diff` + `ckpt.diff` reproduces that source tree exactly.
- **Paths.** `$SW_CS_RUN_CKPT` sets the binary (default `$SW_OUT/cardpyr_table/cs_run_ckpt`). The solver runs in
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

## Video

1. `render_cp_fix.py` is the render-audit GL tri-view.
   - Force-controlled fingertips are drawn as their simulated envelopes. The robot's own copies of those links are
     moved out of view (`fixcommon.TipHider`).
   - Every other link is drawn at its IK / collider pose.
2. `lab_render/capture.py` records it at 25 fps (`--every 4`) with ViewerGL swapped for a recorder.
3. `lab_render.py` renders the capture with `../lab_render/tasks/cardtable.json` (close: renderer pass 2) and
   `../lab_render/tasks/cardtable_wide.json` (pass 0).
   - The scene is shifted by +4 cm in z so the table top sits on the Lab worktop.
   - The rig plate and the table legs are hidden.
4. The frames are encoded from frame 1. See `../lab_render/README.md`.

`adapter_cpt.py` is the render audit's per-frame interpenetration check of the same geometry. It reported:

- fingers and hand vs table: 0 mm in both runs;
- hand vs hand: none;
- IK-drawn index MP vs card: up to 1.05 mm in one frame (visual vs collision mesh);
- fingertip envelopes inside their own phalanx: up to 3.2 mm (force-control lag, hidden inside the finger).

Its driver (`audit_run.py`, `ra_core.py`, `summ_audit.py`, originally `render_audit/buckle/tools/`) is shared with
other tasks. It is kept in `../buckle/tools/`; `run.sh audit` uses it from there (override with `RA_TOOLS`).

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
| `tactile_loop.py` | `SegmentRunner`: runs the solver in restartable segments and reads the fingertip tie forces (contact checkpoint aware) |
| `cp_check.py` | CPU clearance check of hands vs cards / boxes (used by `--dry`) |
| `dryrep.py` | summary of a dry run's clearance table and joint speeds |
| `cp_analyze.py` | ground truth per card (lean, centroid error, drift, standing); writes `analysis.json` |
| `cp_table.py` | one-line summary per run (events + analysis) |
| `frame_check.py` | A-frame state at release, end of park and last step |
| `render_cp_fix.py` | render-audit GL tri-view (input of the Lab capture) |
| `fixcommon.py` | drawing helpers for `render_cp_fix.py` (`TipHider`, `envelope_meshes`); copy of the render audit's shared `fixcommon.py` |
| `adapter_cpt.py` | adapter of the render audit's interpenetration check for these runs |
| `../lab_render/tasks/cardtable.json`, `../lab_render/tasks/cardtable_wide.json` | Lab-render task files (close, wide) (kept in the shared `../lab_render/tasks/`) |
