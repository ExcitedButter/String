# Method B — dual-arm tear trajectory + non-penetrating IK

Status: **implemented, V2 passing** (2026-08-28). Code: `robot_scene.py`
(`ScriptedTearTrajectory`, `track_with_table_clearance`, dual-arm helpers);
check demo: `check_ik_clearance.py`.

## Trajectory

`ScriptedTearTrajectory(end_l, end_r, grasp_z, ...)` generalizes the proven
single-arm grasp phasing to two mirrored arms. Per-arm phase plan
(smoothstep-interpolated at 30 Hz, TCP targets in rig meters):

| phase | duration | target |
|-------|----------|--------|
| start | 0.5 s | hold at home TCP |
| via | 1.5 s | high point above the loaf end (z = 0.26) |
| hover | 1.0 s | above the end (z = 0.16) |
| descend | 1.2 s | grasp point (z = `grasp_z` ≈ loaf mid-height) |
| close | 0.6 s | fingers 0 → 1 (engagement fires here) |
| settle | 0.4 s | hold |
| lift | 0.8 s | +3 cm — off the table **before** pulling, so the table cannot grab the underside (the failure mode the pure-MPM bread scene documents) |
| pull | `pull_dx/pull_speed` (0.8 s) | ±12 cm outward along the loaf axis at 0.15 m/s |
| hold | 1.0 s | — |

Grasp points sit at the center of the outer ~5 cm of each end
(`x = ∓(half_length + radius − 0.025)`), so the pinch is on the unbreakable
grip zone and the long free span between the hands localizes the tear at the
scored middle.

## Dual-arm support

The bench builds both arms but historically exposed collider spheres and
finger control only for the *active* one. New module-level helpers:

- `build_second_hand(bench, arm)` — sphere specs + pad anchoring for the
  other arm (temporarily swaps `bench.active`, restores after);
- `set_fingers_for(bench, arm, frac)` / `sphere_state_for(specs, body_q)` —
  per-arm variants of the active-arm methods;
- one `EETracker` per arm (`EETracker(bench, arm=bench.left)` etc.) — each
  solves only its own 6 arm DOFs, so the two solves compose on the shared
  `joint_q`.

## Piano grasp (the delivered strategy)

Final revision after review: the hover pose must read as **palms almost
covering the bread, like hands over piano keys** — nearly horizontal palms
directly above the loaf ends, fingers arched. Facts that made it work:

- **The piano pose is an IK *basin*, not an objective.** Gradient IK from
  the home basin saturates at 27–40° palm tilt with position sacrificed;
  random-restart search found a distinct basin at **15° (left) / 20°
  (right) palm tilt with 0.00 cm position error** — the mount's physical
  limit. The right arm's basin is the left's mirror
  (`q_R = [−q1, q2, q3, q4, −q5, −q6]`), found by testing sign flips via
  FK. The basin joints are stored in `calib/piano_seed.npz`
  (regenerated WITH the clearance projection and a hover height that
  clears the loaf entirely).
- **Runtime uses no orientation objective at all**: the lead-in
  joint-lerps from home into the seed, and warm-started position-only IK
  stays in the basin (its natural orientation IS the piano attitude).
  Orientation objectives only degraded position from inside the basin.
- Phases: lerp-in → hover (palms over the ends, fingers arched,
  thumb at 0.3) → descend onto the bread → curl fingers (contact-aware) →
  clamp thumbs (contact-aware, = engagement) → lift → pull → tear. The
  freeze/engagement checks are **gated on the trajectory phase** — with a
  nonzero thumb rest posture, command-level gates misfire during the
  lead-in (measured: a mid-lerp graze engaged a hand 90 frames early).
- **Placement couplings** (all measured): the palm body sits ~12 cm behind
  the TCP along the fingers, so "palms covering the bread" means TCP
  targets near the midline (X_END 0.08); the closed thumb lands at the
  commanded TCP y, so Y_GRASP must stay within reach of the loaf
  (≤ far face + pad radius) — y-staggering the hands to separate their
  interleaving fingers moves a thumb off the bread (measured miss);
  instead the **finger arch (0.45) shortens tip reach** and keeps the two
  hands' tips at positive separation.
- **Press-down clamping**: with deep-arched fingers, the curled tips can
  own the clearance floor and hold the thumb too high to ever touch
  (measured: no engagement at all). During clamp/settle an unengaged hand
  lowers its target ~4.5 cm/s (the projection still guards the table)
  until the thumb presses the bread — robust to target mis-tuning, and the
  human motion anyway. Engagement folds the pressed depth into the z
  rebase.

## Previous revision: top grasp with vertical palms (superseded)

`TopGraspTearTrajectory`, matching the user's top-view sketch: **open
hands hover ON TOP of the loaf ends → descend so the open fingers straddle
the loaf (hands offset 4 cm to the near side so fingers pass beside the
face, not through the top) → curl the fingers until they touch the table
→ close the thumbs until the bread is held → lift → pull → tear.**

- Orientation: the **approach-down axis** (`wrist +z → world −z`) — the
  one orientation this slanted wrist mount tracks to 0.00 cm. Exact
  palm-down and exact palm-up both saturate centimeters off (measured);
  the approach-down basin makes the open hand hang over the bread with
  fingers reaching down across it, which is what the sketch needs.
- **"Curl until the fingers touch the table" is enforced by the clearance
  projection, not a freeze**: the fingertips ride the 5 mm floor while the
  wrist descends through the curl. Freezing the curl at first table or
  bread *contact* strands the wrist high and the thumb never reaches the
  loaf (measured failure mode); the curl stops only when pressed into the
  bread (gap < −4 mm) or complete.
- Thumb close is contact-aware and *is* the engagement event (frozen at
  0.40/0.57 in the delivered run, pressed on the loaf top).

## Scoop-and-clamp (previous strategy — superseded by the top grasp)

The final grasp strategy (user-specified): **flat palms low by the table →
slide inboard so the loaf ends ride onto the flat fingers (the bread rests
on the palms) → thumbs clamp down on top → lift → pull apart.**
`ScoopTearTrajectory` phases: start → via → stage (palm-up, low, outboard
of the ends) → scoop (slide inboard, fingertips wedge under the end caps)
→ clamp (thumb-only close, contact-aware) → lift 5 cm → pull ±12 cm → hold.

Key findings that shaped it:

- **Palm-up is reachable, fingers-inboard is not.** The wrist-local palm
  normal (measured from collider geometry: `PALM_AXIS`, ≈ ∓ŷ per hand)
  tracks world-up to 0–2° with ~0 cm position error — but adding a
  fingers-inboard axis is kinematically infeasible everywhere (a grid
  search over orientation targets found no pose under 9.5 cm position
  error). With palm-up alone the fingers naturally point *outboard*, which
  is exactly what makes the axial scoop from outside the ends work.
- **The cross-product axis error stalls at 180°** (zero gradient), so a
  flipped palm never turns; the axis objective uses the difference form
  `a_des − a_cur`, which is singularity-free. `axis_pair` also accepts a
  list of pairs (full orientation) with a variable-size DLS.
- **Open fingertips overshoot the TCP by ~10 cm** (the tracked point is the
  *closed*-pad centroid), so the scoop TCP target is ∓0.05 — nearly at the
  midline — to place the fingertips under the end caps at ∓0.15. The
  wrists stay 3.4 cm apart at closest (V2-K2 guards this).
- **Thumb-only control**: `set_hand_groups(bench, arm, fingers, thumb)`
  drives the thumb separately (joint names exposed by the shim); the four
  fingers stay flat for the whole run. The thumb close is contact-aware —
  it freezes when the thumb pad presses the loaf top (measured freeze at
  0.90 of full close), which is also the engagement event.

## Grasp posture (the earlier fingertip-pinch revision — superseded)

Three mechanisms turn the original "stick and drag" contact into a visible
pinch grasp (added 2026-08-28 after review):

1. **Palm-down axis tracking.** `EETracker` gained an `axis_pair` objective:
   align one wrist-local axis with a world direction (2 rotational DOFs,
   yaw left free). Full-R tracking fights reachability (position error
   exploded to 25 cm); the axis form converges to 0.00 cm position AND 0.0°
   axis error. The wrist's local +z is the natural approach axis of the
   position-only basin, so `DOWN_AXIS = (+z_local → −z_world)` is a soft
   correction the basin absorbs. It must be **staged**: the lead-in
   (start + via) runs position-only, and the axis objective switches on at
   the hover transition with one long solve — engaging it from home traps
   the warm-started right arm in a bad basin (16 cm errors).
2. **Pre-shaping.** During descend the fingers pre-curl to 0.35 (a claw),
   which raises the fingertip colliders so the table-clearance projection
   lets the wrist descend to a centered pinch — with a flat open hand the
   projection holds the wrist ~7 cm high and only the fingertips ever
   reach the loaf.
3. **Contact-aware closing** (in `run_tear.py`): each hand's fingers advance
   toward the commanded close but **freeze when the pads reach the loaf
   surface** (min pad gap < 1 mm) instead of closing through the material —
   the grasp ends at a held posture ON the bread. Engagement (sticky pads +
   grip bridge) fires only when the *trajectory's* close is commanded and
   the pads are on the surface; at that moment the hand's remaining
   z-targets are **rebased on the achieved grasp height**, so lift and pull
   are real motions above the projection floor (without the rebase, the
   commanded lift can sit below the already-projected wrist height and the
   "lift" is a no-op — measured before the fix).

## Non-penetration by constraint projection

`track_with_table_clearance(ik, bench, specs, target, margin=5 mm, tries=3)`:
solve IK → FK all collider spheres → clearance
`c = min(z_i − r_i) − z_table`. If `c < margin`, re-solve with the target
raised by the deficit (z responds monotonically; 2–3 iterations converge).
If still violating, the previous joint state is restored — **a penetrating
pose is never emitted**. In V2/V3 runs the projection is demonstrably
active: during grasp and close the logged clearance clamps at exactly the
5 mm margin, meaning unprojected IK would have dipped below.

Hand–hand separation is kept by construction (mirrored targets never cross
the midline) and *checked* at runtime: the true minimum inter-hand
sphere-surface distance is logged every frame (V2-K2 / V3-S4b).

## V2 — check_ik_clearance.py (verdict: PASS)

Kinematic replay, no MPM. `uv run python check_ik_clearance.py` → verdict +
`outputs/check_ik/check_ik.mp4` (top + side views, all 72 collider spheres,
loaf outline, table line).

| gate | measured | bound | result |
|------|----------|-------|--------|
| K1 min table clearance, every frame | +5.0 mm | ≥ 0 | PASS |
| K2 min inter-hand separation, every frame | +148 mm | > 0 | PASS |
| K3 max IK error after lead-in | 0.00 cm | < 2 cm | PASS |

(numbers from the axis-tracked trajectory; the earlier position-only run
measured +4.9 mm / +161 mm / 0.00 cm)

Notes:

- A3 (calibrating sphere radii against the visual meshes) was reduced in
  scope: the V2 overlay makes sphere/mesh mismatch *visible* rather than
  numerically calibrated — the heuristic radii proved sufficient for both
  the grasp and tear demos, and recalibration risks regressing the verified
  grasp. Revisit only if a future demo shows visible gap artifacts.
- The IK is position-only (all `rot_weight=0`); hand orientation comes from
  the arm's natural configuration in the IK basin. The pad-anchoring in
  `_anchor_pad_spheres` makes the grasp orientation-insensitive by
  construction.
