# tear_the_bread — task & method design

Goal: the dual **YAM + Sharpa** bench pinch-grasps a loaf at both ends and
pulls it apart until it fractures across the middle — the robot drives the
MPM continuum through moving boundary conditions, and the loaf tears with the
solver's existing von Mises damage model.

This document designs the task, the three methods that make it possible, and
the visual check demo that verifies each method. Every method ships with its
own doc (see §6); this file is the umbrella design.

---

## 1. Task definition & success criteria

Scene: a **long baguette-shaped loaf** — a capsule lying along x (total
length ≈ 0.28 m, cross-section radius ≈ 0.032 m, squashed to ~0.85 in z so
it rests flat, height ≈ 5.5 cm), centered between the two arms at
x = 0, ends at x = ∓0.14. Plasticine material with a scored yield band
across the middle, as in the proven pure-MPM `bread` scene in `run_mpm.py`.
Both hands pinch the loaf ends top-down (the outer ~5 cm of each end),
engage adhesion at the pads, lift ~3 cm, then pull apart along ±x
(≈0.15–0.2 m/s for 0.3–0.5 s — the `bread` scene's working numbers) and
hold. The elongated shape gives a long free span between the grips, so the
tear localizes cleanly at the scored middle instead of near the pads.

Geometry needs one new sampler next to `lattice_cuboid` / `lattice_cylinder`
in `run_mpm.py`: `lattice_capsule(center, axis, half_length, radius,
z_squash)` — jittered lattice filtered by the capsule SDF
(`‖p − clamp(p·axis)·axis‖ ≤ r`, z scaled by 1/z_squash before the test),
per-particle volume = cell volume, same as the existing samplers.

Success criteria (all machine-checkable, reported by the demo):

| # | criterion | check |
|---|-----------|-------|
| S1 | loaf separates into exactly 2 fragments | connected components on the particle proximity graph |
| S2 | each fragment follows its hand | fragment centroid vs hand pad centroid, ‖Δ‖ < 2 cm |
| S3 | no pre-contact response ("adhesion" bug fixed) | loaf centroid displacement < 1 mm until first sphere–surface contact |
| S4 | no penetration | min(sphere-bottom − table) ≥ 0 and min inter-hand sphere distance > 0 for the whole run |

## 2. What exists / gap analysis

Working today: plasticine + von Mises **damage/softening fracture**
(`run_mpm.py bread` snaps a loaf held by two kinematic grid-box "hands");
sphere grid-BC coupling verified on a single-hand grasp-lift; per-arm DLS IK
(`EETracker`), scripted trajectories, interactive viewer, mesh rendering.

Gaps this design closes:

- **G1 (bug)** — approach-phase "adhesion": material responds before visible
  contact. Root causes in `coupling.py::_hand_spheres_collide`:
  (a) *sticky* mode pins **every grid node inside the sphere volume** to the
  hand velocity, unconditionally — the interpolation stencil is ~1.5 dx wide,
  so material 1–2 cells away from the pad surface is dragged, on approach and
  on retreat alike;
  (b) *friction* mode pads **every** radius by +dx (1 cm at 100³) — a force
  field one full cell beyond the pad surface;
  (c) the collider spheres are not calibrated to the visual mesh, so the
  rendered hand can be visibly clear of the loaf while its spheres already
  overlap it.
- **G2 (bug)** — the hand can command targets that put collider spheres below
  the tabletop; IK happily reaches them.
- **G3** — no dual-arm coordinated trajectory (grasp demo is single-arm).
- **G4** — coupled demos so far use non-breaking jelly; fracture has never
  run under the robot coupling.

## 3. Method A — contact BC rework (fixes G1)

Three changes, applied in this order:

**A1 — skin activation, per-sphere padding.** *(implemented — details
refined during M1, see CONTACT_BC.md)* Mass-carrying nodes are constrained
anywhere inside the sphere (penetrating material must be handled); massless
nodes participate only in a one-cell **skin** `[r − dx, r + pad]` — they are
the moving wall the g2p stencil interpolates from, and pinning them any
deeper was the adhesion bug. Padding is per-sphere and only for sub-cell
tips: `pad = max(0, 0.75·dx − r)`. This removes the 1-cell force field.

**A2 — engagement-gated stickiness + grip bridges.** *(implemented)*
`sticky` is per-sphere and state-driven: approach and pre-close always use
one-sided contact (`v_rel·n < 0` required, so receding hands can never
attract); sticky is enabled only after the driver's **engagement test**
(gripper closure above threshold, opposing pads on material). An engaged
sphere glues with a half-cell capture skin — and, crucially, an engaged pad
*pair* also contributes a virtual **grip-bridge sphere** spanning the pinch
gap, gluing the whole pinched column: M1 measurements showed skin glue
alone slips under load (g2p dilution), while the bridge carries a lift with
0.4 mm tracking error. Opening the gripper clears flags and bridge
(release works). Same mechanism as the `bread` scene's proven box hands.

**A3 — sphere calibration.** One-off script measures each collider body's
visual-mesh vertices and sets the sphere radius to the actual pad surface
distance; the V1/V2 demos overlay spheres on the mesh so any residual
mismatch is visible.

*Fallback (kept in reserve):* per-particle sphere contact (SDF push-out
before p2g). Cleaner at sub-cell scales but touches the solver inner loop;
only if the grid shell still proves too coarse for the 4 mm fingertips.

## 4. Method B — dual-arm trajectory + non-penetrating IK (fixes G2, G3)

**Trajectory** (`ScriptedTearTrajectory`, generalizing the existing
`ScriptedGraspTrajectory` machinery to two mirrored arms): per-arm phase
plan `hover(end_i) → descend → close (sticky engages) → co-lift 3 cm →
pull ±x → hold`, smoothstep-interpolated at 30 Hz. Pull direction is along
the loaf axis; targets are TCP (closed-pad centroid) positions in rig meters.

**Table clearance by constraint projection.** After each frame's IK solve:
FK → all sphere centers; clearance `c = min_i(z_i − r_i) − z_table`. If
`c < margin` (5 mm), re-solve with the target raised by `margin − c`
(2–3 iterations converge; z responds monotonically). If still violating,
keep the previous joint state and report — the trajectory never emits a
penetrating pose. Same projection guards the *descend* depth against the
loaf top so the pads pinch the sides of the ends rather than crushing down.

**Hand–hand separation.** By construction the two target sequences keep
`|x_L − x_R|` ≥ hand-width + margin; a runtime monitor logs the true minimum
inter-hand sphere distance every frame (S4) so the guarantee is checked, not
assumed.

## 5. Method C — the coupled tearing scene (fixes G4)

`run_tear.py`, assembled from A + B on the existing solver:

- geometry: the capsule loaf from §1, sampled with `lattice_capsule`,
  long axis along x, resting on the table;
- material: plasticine, E ≈ 4–6 kPa, ν 0.3; yield ≈ 5 kPa in the body,
  ≈ 25 Pa in a scored band across the middle, softening 1e4 (the `bread`
  scene's proven numbers, rescaled to loaf size);
- **unbreakable grip margins**: particles under the initial pad contact
  zones get `yield = 1e9` (same trick as the `bread` scene) so the loaf
  tears in the middle instead of crumbling out of the grip;
- domain: `RigToMPM` centered on the loaf, table friction collider
  registered after the hand BC, domain guard installed;
- logging: fragment count (union-find on particle proximity, every N
  frames), fragment centroids vs pad centroids, the S1–S4 verdicts;
- rendering: `render_mesh.py` (multi-object colors show the two fragments)
  plus `viz_coupling.py` for the quick particle view.

## 6. Visual check demos — one per method, each ships a doc

| demo | verifies | what you see | pass gate |
|------|----------|--------------|-----------|
| **V1** `check_contact.py` (Method A) — **PASSING** | BC acts only at contact; engaged pinch holds | scripted spheres vs soft block, no robot: hover 1 mm (1 s), press, retreat, then 2-sphere pinch + engage + lift + release; mp4 with sphere/bridge overlay | hover 0.0 mm ✓, press dimple 2.3 mm ✓, retreat no pull ✓, pinch lifts 59.6/60 mm ✓, release drops ✓ (full table: CONTACT_BC.md) |
| **V2** `check_ik_clearance.py` (Method B) — **PASSING** | trajectory is penetration-free | kinematic dual-arm replay (no MPM): top+side views with all 72 collider spheres + loaf outline; clearance/separation/error logs | clearance min +4.9 mm ✓ (clamped at the 5 mm margin — projection actively working), separation min 161 mm ✓, IK err 0.0 cm ✓ (TRAJECTORY.md) |
| **V3** `run_tear.py` (Method C) — **PASSING** | the task | full coupled run; particle + mesh-rendered mp4s; fragment-count timeline | S1 2 fragments ✓, S2 tracking 36.8 mm ✓, S3 pre-contact 0.6 mm ✓, S4 clearance/separation ✓ (TEAR_DEMO.md) |

Docs shipped under `docs/bread_tear/`: `DESIGN.md` (this file),
`CONTACT_BC.md` (A: math, kernel interface, V1 usage + results),
`TRAJECTORY.md` (B: phase plan, projection algorithm, V2 usage + results),
`TEAR_DEMO.md` (C: scene parameters, V3 usage + final results). Each doc
gains a filled-in results section as its method lands.

## 7. Milestones

1. **M1** — Method A + V1 passing (BC rework is the highest-risk item; do it first).
2. **M2** — Method B + V2 passing (kinematic only — cheap to iterate). **DONE 2026-08-28.**
3. **M3** — Method C: coupled tear, S1–S4 passing at particle rendering. **DONE 2026-08-28.**
4. **M4** — mesh-rendered final video + docs completed. **DONE 2026-08-28**
   (`outputs/tear/mesh_render.mp4`; docs: CONTACT_BC.md, TRAJECTORY.md,
   TEAR_DEMO.md).

## 8. Risks & fallbacks

- **Grid BC vs 4 mm fingertips**: the shell may still be coarse at 100³
  (dx = 1 cm). Mitigations: 128³ grid (dx = 7.8 mm) first, per-particle
  contact fallback second.
- **Sticky release dynamics**: engagement gating must clear cleanly on open;
  V1's retreat leg tests exactly this.
- **One-way coupling**: the robot feels no reaction force — acceptable for
  the demo (kinematic replay), noted as a known limit in `TEAR_DEMO.md`.
- **Slip before tear**: if pads slip under full pull, raise grip margin
  yield zone size or pull slower — the pure-MPM scene shows 0.2 m/s works
  when the grip cannot fail.
