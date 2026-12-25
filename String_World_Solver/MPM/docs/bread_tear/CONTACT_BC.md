# Method A — contact boundary conditions (hand spheres → MPM grid)

Status: **implemented, V1 passing** (2026-08-28). Kernel:
`coupling.py::_hand_spheres_collide`; check demo: `check_contact.py`.

## The bug this replaces

The original kernel had three sources of "adhesion at a distance" (material
responding before visible contact):

1. **sticky mode pinned every grid node inside the sphere volume** to the
   hand velocity, unconditionally — on approach, on retreat, engaged or not.
   Through the ~1.5-cell g2p stencil this dragged material 1–2 cells away
   from the pad surface.
2. **friction mode padded every radius by +dx** (1 cm at 100³) — a force
   field one full cell beyond the pad surface.
3. The collider spheres were never calibrated against the visual meshes, so
   the rendered hand could look clear of the material while its spheres
   already overlapped it (A3, still pending — see below).

## The new contact model

Per grid node, per sphere (`r` = sphere radius, `dx` = cell size):

- **Activation region.** Mass-carrying nodes (`grid_m > 0`) are eligible
  anywhere inside the sphere (penetrating material must be handled).
  Massless nodes participate only in a one-cell **skin**
  `[r − dx, r + pad]`: they are the moving "wall" the g2p stencil
  interpolates from. Deep massless nodes are skipped — pinning them was
  cause (1) above.
- **Padding** is per-sphere and only for sub-cell tips:
  `pad = max(0, 0.75·dx − r)`. A 4 mm fingertip still cannot sweep between
  nodes; a 2 cm pad acts exactly at its surface. This deletes cause (2).
- **Contact (default).** One-sided rigid contact + Coulomb friction:
  applied only when the node approaches the sphere
  (`v_rel · n < 0`). A static sphere 1 mm from the surface does nothing
  (V1-C1); a receding sphere can never pull (V1-C3).
- **Sticky (engaged glue).** Per-sphere flag, set by the *driver* only once
  contact is established ("engagement"). An engaged sphere pins active
  nodes to its velocity outright, and its outer bound extends half a cell
  (`r + 0.5·dx`) — the capture skin. Without it, g2p averaging dilutes the
  glued layer and the pad slips free under load. The temporal engagement
  gate — not a spatial mass gate — is what carries the no-adhesion
  guarantee; V1-C1/C3 verify it.

### Penetration recovery (`_push_out`)

The one-sided projection above only stops material from moving *into* a
shell. Material already inside one was pinned to the shell's velocity by
the contact branch and carried away as a grab (the docstring's case: a
hand rotating into snow that the other hand presses against the table,
measured at about 2400 particles per hand after the cupped pick's turn).
`coupling.py::_push_out` is the recovery step for it. It runs in the same
grid post-process pass, right after the per-sphere constraints of a node
have been applied, in both kernels (`_hand_spheres_collide` and
`_grouped_spheres_collide`):

- **Which nodes, which spheres.** Only mass-carrying nodes (`grid_m > 0`)
  and only spheres whose `sticky_flag` is 0. Engaged (glued) spheres are
  skipped, and a massless node is never pushed.
- **Which shell.** For every non-sticky sphere the node lies inside, the
  kernel takes its depth below the sphere's padded surface,
  `depth = r + max(0, 0.75·dx − r) − |node − c|`, the same outer radius
  the contact model activates at. The node is assigned to the
  *shallowest* shell it sits in (the smallest positive depth), and that
  sphere's outward normal `(node − c) / |node − c|` and velocity are
  used. The flat kernel searches all spheres; the grouped kernel searches
  per hand, inside the hand's AABB and then only the links whose AABBs
  contain the node, and applies the push once for each hand whose shells
  the node is inside.
- **Band.** `band = 0.25·dx`. A node within a quarter cell of the surface
  (`depth ≤ band`) is left alone: that is the resting contact.
- **Time constant.** `PUSH_TAU = 1/15 s` (two control frames at 30 Hz).
  The required outward speed is `push = (depth − band) / PUSH_TAU`, so
  the excess depth would be returned to the band over `PUSH_TAU`.
- **Action.** With `vn = (v_node − v_sphere) · n` the node's normal
  velocity relative to the sphere, if `vn < push` the node velocity
  becomes `v_node + (push − vn)·n`: its outward normal speed relative to
  the sphere is raised to at least `push`, the tangential velocity is
  untouched, and a node already leaving faster is untouched. Unlike the
  contact branch this is not gated on approach; a node deeper than the
  band is pushed whether it was moving in or out.

The bread demo's flat `HandColliderBC` (`run_tear.py`) registers
`_hand_spheres_collide`, which shares this code path, so its contact now
includes the recovery too.

### The grip bridge (how a pinch actually holds)

Skin glue alone cannot carry a body: the glued interface layer's particles
average constrained and unconstrained nodes, lag the hand, and detach within
a few control frames (measured: a 2-sphere side pinch tugged 0.5 mm and
slipped). The robust mechanism — the same one the pure-MPM `bread` scene
uses with its kinematic box hands — is to glue the **whole pinched
column**: when a pad pair engages, the driver adds a virtual **grip-bridge
sphere** at the pair midpoint with radius = half the center distance, also
flagged sticky. Everything between the pads then moves rigidly with the
hand; release removes the bridge and the material drops cleanly.

Driver contract (`HandColliderBC.update`):

```python
bc.update(centers, velocities, radii, sticky_mask=mask)
# mask: bool per sphere. Omitted + sticky=True -> all engaged (legacy).
# Engaged pinch: append a bridge sphere (midpoint, r = |c1-c2|/2,
# velocity = pair mean) with mask=True.
```

Legacy note: the earlier soft-block grasp demo (`run_coupling.py --sticky`)
and the benchmark envs, not part of this repository, used the all-engaged
legacy path (no engagement gating, no bridges); they migrate in
M3 when the robot driver grows the engagement test.

## V1 — check_contact.py (verdict: PASS)

Scripted spheres against a soft jelly block (E 20 kPa, 2048 particles,
100³ grid, dx = 1 cm), no robot. `uv run python check_contact.py` → verdict
table + `outputs/check_contact/check_contact.mp4`.

| gate | scenario | measured | bound | result |
|------|----------|----------|-------|--------|
| C1 | hover 1 mm above block, 1 s | 0.00 mm centroid motion | < 0.5 mm | PASS |
| C2 | press 12 mm from above | 2.3 mm surface dimple | > 2 mm | PASS |
| C3 | retreat after press | −0.0 mm lift | < 1 mm | PASS |
| C4 | 2-sphere pinch, engage, lift 6 cm | +59.6 mm centroid rise | > 25 mm | PASS |
| C5 | release mid-air | 50.3 mm drop back | > 20 mm | PASS |

Notes and known limits:

- **Contact softness** (C2: 2.3 mm dimple for a 12 mm press) is grid-bound:
  one-sided node constraints at dx = 1 cm let sub-cell material squeeze
  between nodes. Finer grids sharpen it (128³ → dx 7.8 mm); the tear demo's
  grip does not rely on contact stiffness (bridges carry the hold).
- C4 tracking is near-perfect: 59.6 mm rise for a 60 mm commanded lift.
- A3 (radius calibration against the visual meshes) is scheduled with V2,
  where the sphere/mesh overlay makes mismatch visible.
