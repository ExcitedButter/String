# Method C — tear_the_bread, the coupled demo

> Note: the material, time step and timings below are the original
> plasticine configuration (`--material plasticine`). The shipped default is
> the CD-MPM bread of [MATERIAL.md](MATERIAL.md) (E 160 kPa, CFL time step;
> a 128³ run takes a few minutes), and the reference run replays recorded
> keyframes -- see the README.

Status: **implemented, V3 passing** (2026-08-28). Code: `run_tear.py`;
sampler: `run_mpm.py::lattice_capsule`.

## Run it

```
uv run python run_tear.py                    # sim + S1-S4 verdict (~50 s on a 4090)
uv run python viz_coupling.py outputs/tear   # quick particle mp4
EGL_DEVICE=0 uv run python render_mesh.py outputs/tear \
    --cam-pos 0 130 50 --cam-target 0 30 8   # real-geometry mp4
```

## Scene

- **Loaf**: capsule along x (`lattice_capsule`), cylindrical half-length
  0.108 m + end caps of radius 0.032 m (total ≈ 0.28 m), z-squash 0.85 →
  ~5.4 cm tall, resting on the table at rig (0, 0.30). ≈ 11.9 k particles
  on a 128³ grid (dx = 7.8 mm), dt = 1e-4, 333 substeps per 30 Hz frame.
- **Material**: the pure-MPM `bread` scene's proven recipe — plasticine
  (von Mises + damage softening), E 4 kPa, ν 0.3, density 450; yield 5 kPa
  in the body, 25 Pa in a one-particle-layer scored band across the middle,
  softening 1e4 (brittle failure, not taffy flow).
- **Grip zones**: particles in the outer gripped ends (|x offset| > 0.08 m)
  get yield 1e9 — unbreakable in the grip, so the loaf must fail at the
  score, exactly as the bread scene does.
- **Robot**: dual-arm trajectory + clearance projection from Method B; the
  hand spheres drive the MPM through Method A's contact BC.

## The grasp: piano grasp

Nearly horizontal palms (15–20° — the mount's limit, reached via a
dedicated IK basin stored in `calib/piano_seed.npz`) hover directly over
the loaf ends with fingers arched, descend onto the bread, the fingers
curl around it (contact-aware), and the thumbs clamp until pressed on the
loaf — that thumb contact is the engagement event. Nothing closes through
material; z-targets rebase on the achieved clamp height so the lift is
real. See TRAJECTORY.md for the basin story and phase plan.

## Engagement & grip bridges (driver side of Method A)

Per hand, per frame: `engaged := the trajectory's close is commanded AND
min(pad-surface → nearest particle) < 1 mm` (the same event freezes that
hand's fingers). Once engaged, that hand's `*_dp` pad spheres turn sticky
and a **grip-bridge** sphere is appended at the pad centroid with radius
`max(pad spread + pad r + dx/2, loaf_r + 1.5 dx)` (≈ 4.4 cm, capped 5 cm) —
big enough to glue the whole pinched cross-section.

The floor on the bridge radius is the one non-obvious constant: the closed
pads meet *at* the TCP, so spread alone gives a pad-sized (~2.6 cm) bridge,
and 4 kPa material simply pulls free around it — measured: lift rose 1.7 mm
instead of 30 mm and the pull never tore the loaf. With the cross-section
floor the lift carries and the tear happens on the first try.

## Measured run (verdict: PASS)

Timeline: first sphere–material contact frame 102 (the descending palms
meeting the bread — inert before that, S3 = 0.6 mm), thumbs clamp and
engage frames 158/159 (frozen at 0.65/0.70 pressed on the loaf), the lift
raises the held loaf, the scored middle fractures during the pull, halves
carried apart to a 37 cm centroid gap — each held under its covering
hand.

| gate | criterion | measured | bound | result |
|------|-----------|----------|-------|--------|
| S1 | major fragments (≥5 % of particles) | 2 | == 2 | PASS |
| S2 | fragments attached at their pads & carried apart | attach −6.9 mm, gap 382 mm | attach < 25 mm, gap > 150 mm | PASS |
| S3 | centroid motion before first contact | 0.6 mm | < 1 mm | PASS |
| S4a | min sphere–table clearance, whole run | +5.0 mm | ≥ 0 | PASS |
| S4b | min inter-hand separation, whole run | +193 mm | > 0 | PASS |

Notes / refinements vs the original design:

- S1 counts **major** fragments (≥ 5 % of particles): the scored band
  particles become loose crumbs by design (the bread scene documents this),
  so "exactly 2 connected components" would fail on debris.
- S2 was refined twice: from a static centroid-distance bound, to
  displacement tracking, to the final **attachment + separation** form — a
  torn half dangles from its gripped end, so its centroid legitimately
  swings ~5 cm inboard of rigid tracking; the physical meaning of "follows
  its hand" is that the fragment stays attached at the pads (negative
  attachment distance = pads pressed into the material) while the halves
  are carried apart.
- **Known limit**: one-way coupling — the arms feel no reaction force
  (kinematic replay); fine for this demo, would matter for force control.
- Fragment analysis: connected components on the particle proximity graph
  (cKDTree pairs within 2.2 × particle spacing), every 15 frames.
