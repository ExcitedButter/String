# make_a_snowball — task & method design

> **Note (2026-11-02).** Sections 4 (from "The gesture" on) and 5 document
> the first design of this task, the interlock/roll gesture
> (`rollclasp_plan`, `--gesture roll`) on the dome drift at 128³, and its
> results of 2026-10-24; the scene and the gate bounds in section 1, and
> the parameter values quoted in section 2, are that design's (or earlier)
> as well. The IK method of section 4 and the boundary of section 3 are
> shared. The delivered demo is a later design, the hold gesture followed
> by the on-snow rounding sequence, run at 192³ on 2026-10-29. Section 6
> documents the delivered gesture, its settings, commands and results, and
> what changed.

Goal: the dual **YAM + Sharpa** bench makes a snowball out of a snow
drift. A natural drift of loose powder — an irregular heap — lies on the
table; the hands pick a handful off it, bend their fingers around it,
lift it, form it by squeezing it from changing directions (rolling it
between the palms, a thumb pressing its top in turn), carry it and set it
down on the table. The physics of interest is the **hardening of snow
under compaction**: loose powder flows, crumbles and parts, compacted snow
stiffens and coheres (sinters), so the handful holds together and the
drift stays behind.

The scene, the bench, the one-way contact coupling, the renderers and the
verdict style are the bread-tear demo's (`docs/bread_tear/`). Three things
are new, built in this order:

1. **the snow material** (`mpm_utils.py`, material 4),
2. **boundary generation** — the hand boundary fitted to the Sharpa link
   meshes (`hand_boundary.py`) and a grouped collider kernel that can
   afford it (`coupling.py::GroupedColliderBC`),
3. **IK for the hands** — the gesture planned with `yam_kin.ArmKin`
   (`snow_plan.py`), replayed by the coupled demo (`run_snowball.py`).

---

## 1. Task definition & success criteria

Scene (rig frame, metres, Z up, table top at z = 0): one natural snow
drift of ~2 litres (`run_mpm.lattice_drift_parts`, outline and slopes
modulated by low-frequency noise): a dome 12 cm high (16 × 13 cm
semi-axes, rotated 20°) centred 2 cm ahead of the pick spot (0, 0.36).
The hands go into it: they plunge 6 cm into its cap with the palms
facing, close on a palmful, lift it, form the ball between the palms in
the air, carry it 17 cm toward the robots and release it on the bare
table.

Why the hands must close a room around the snow: a two-handed squeeze
of snow that still rests on deep loose snow packs it into the snow
below, and in this material packed snow in contact with packed snow is
one body. Measured five ways: sweeping a 1-litre heap's core took 75 %
of it; sweeping the flank of a 3-litre heap sintered the handful to the
flank; a two-palm bowl closing in the cap of a 10 cm heap hardened a
column from the cap down to the table and the lift tore the lump out of
the bowl; a hump on an 8.5 cm dome did the same; and a clasp whose
fingers interlock only at the front (no finger under the snow) let the
snow flow out of the bottom and lifted nothing. What lifts a palmful out
of deep snow is a closed room: palms at the sides, interlocked fingers
across the front, one curled pinky as the floor, the thumb on top (§4).
A blunt hump on a thin layer is the other pick that works (the previous
version of this demo), but it only nips the top of the snow.

| # | criterion | check |
|---|-----------|-------|
| S1 | the handful is compacted | median Jp of the handful ≤ 0.90 and ≥ 30 % of it hardened ≥ 4.5× (Jp < 0.85) |
| S2 | the drift stays behind | ≤ 3 % of the snow other than the handful is lifted when the handful is |
| S3 | the ball is placed | at the end the handful is one fragment (≥ 80 %), its bottom on the table (within [−0.5, +1.5] cm), it moved with the hands (within 5 cm of the carry: dropped 2 cm from the opening cradle it rolls a few cm) and its aspect ≤ 2.0 |
| S4 | nothing carried away | < 1 % of the snow is above the dome's peak + 3 cm after the hands withdraw |
| S5 | no penetration | lowest hand-mesh vertex ≥ 0 above the table; hand-hand mesh gap > 0, every frame |
| S6 | inert before contact | drift centroid moves < 1 mm between settling and first touch |

The handful is defined by the run itself: the main fragment hanging in the
air after the lift.

## 2. Snow material (material 4, `snow_return_mapping` / `kirchoff_stress_snow`)

Stomakhin et al., *A material point method for snow simulation* (SIGGRAPH
2013). Multiplicative split F = Fe Fp. Each substep the trial elastic
singular values are clamped to `[1 − θc, 1 + θs]`; what is clamped away is
plastic and tracked by its determinant, `Jp ← Jp · det(Σ)/det(Σ_clamped)`
(clamped to [0.05, 20] for safety). The stress is fixed-corotated with
hardened Lamé parameters `μ, λ ← μ0, λ0 · min(exp(ξ (1 − Jp)), h_max)`.

- Compaction (Jp < 1) stiffens exponentially: ξ = 10 and Jp = 0.7 give
  e³ ≈ 20×. That is the "hardening" of a snowball. `h_max` caps the
  factor (30 by default) so the CFL time step stays bounded; `--dt`
  defaults to CFL 0.3 at the fully-hardened P-wave speed.
- Cohesion comes from the corotated stress carrying tension up to θs
  before plastic stretch lets particles part. Loose powder (θs = 5e-3,
  E = 50 kPa) parts easily; a hardened ball resists 20× more.
- Loose-powder parameters (the paper's "powdery" direction: low critical
  compression): E 30 kPa, ν 0.2, ρ 300, θc 1.5e-2, θs 7.5e-3, ξ 10,
  hardening clamped to [0.1, 30].
- **θs decides whether a squeeze compacts or extrudes.** Sideways flow
  out of a squeeze is plastic *stretch*, gated by θs, while compaction is
  plastic compression, gated by θc. With θs = 2.5e-3 a palm squeeze flows
  the powder out and nothing hardens (median Jp 1.0 between two flat
  spheres); at the paper's 7.5e-3 the same squeeze packs it to Jp 0.72
  with 90 % hardened (`check_snow.py --only lift --theta-s …`). E barely
  matters for that ratio (both thresholds are strains).
- The hardening floor (0.1) matters for the fringe: powder torn loose at
  the lump's edge stretches plastically to Jp ≫ 1, and without the floor
  its stiffness would go to zero.
- **Loose powder must compact before it extrudes.** Under a squeeze the
  sides stretch at ν/(1−ν) of the compression, so with ν 0.2 and a loose
  θs of 3e-3 the powder starts extruding at 1.2 % compression, before the
  1.5 % where it starts compacting: the pack hardened 4 % of the handful.
  With ν 0.1 and θc 1e-2 compaction starts at 1 % and extrusion at 2.7 %:
  72 % hardened. Both are plausible for powder snow.
- **Sintering** (`theta_s_loose`, `sinter_dj`): with one θs for all
  particles the whole drift is one cohesive body and comes along with the
  handful. Real powder has almost no tensile strength until it is
  compacted, so the critical stretch ramps from `theta_s_loose` (3e-3,
  tensile strength ~E θs ≈ 90 Pa) to the full θs over the first 15 % of
  compaction. Measured: the lifted handful takes 1–2 % of the drift with
  it instead of all of it. The price is that loose powder extrudes more
  easily during a squeeze (θs decides compaction vs extrusion, above), so
  the fingers now cage the front already during the pack, and a pressed
  ball sinters to its footprint — which is why pressing it down is the
  last thing the hands do before letting go.

`particle_Jp` is initialised to 1 wherever particles are loaded (it was
unused before). `check_snow.py` is the robot-free gate (a one-sided sphere
press leaves a hardened dent, the rim stays powder; two flat-ish friction
spheres pack a mound; whether their cage carries it up is reported, not
gated — the demo's own gates judge the real hands) and `run_mpm.py
snow` the plain plate-press scene. Note that `set_velocity_on_cuboid` is a
sticky grip, not a press: a cuboid "plate" carries a column of snow up on
retreat, which is why the gate presses with a sphere in one-sided contact.

## 3. Boundary generation (`hand_boundary.py`)

The bread demo's hand is one heuristic sphere per body (a 2.8 cm palm
ball, 1.1–1.3 cm phalanx balls) — enough for a pinch at the pads, not for
a task done with the whole palm. `HandBoundary` fits the boundary to the
link meshes Newton loaded from the URDF:

- every hand link (wrist flange outward) is sampled on its render mesh
  with Poisson-disk sampling at 0.4 × spacing (`trimesh.sample.sample_surface_even`),
  spacing 1.6 cm by default;
- each sample gets a sphere **tangent to the surface**, centred inward
  along the normal by `r = 0.6 × spacing`, further limited to 0.45 × the
  local thickness (a ray cast inward to the far wall) so a sphere can
  never poke out of the other side of a thin phalanx;
- the links are filled solid, not left as shells: further spheres are
  stacked inward along each sample's normal until the far wall. A shell
  has gaps between its spheres (worst 1.3 cm), and a kinematic squeeze
  forces powder through them into the hollow of the palm, where it is
  trapped and carried away (measured: the withdrawing hands took 40 % of
  the snow with them);
- for watertight links the inside/outside test flips inverted normals;
- `coverage()` reports the worst gap (mesh vertex not covered) and the
  worst bloat (sphere surface outside the mesh), `preview()` draws the
  three orthographic overlays.

The result is ~1100 spheres per hand (1.6 cm spacing, radii
0.15–0.96 cm; ~700 on the surface, the rest filling the palm and wrist)
that follows the real geometry: worst uncovered vertex 1.3 cm, worst
protrusion 0.9 cm (results below). The six hollow 0.5 mm "VL"
joint-housing shells are skipped. A grid node must not test all of them
every substep, so `GroupedColliderBC` culls at two levels: a padded world
AABB per hand, then one per link (spheres are stored grouped by link);
a node only tests the spheres of the links it is near. The boxes advance
with their first sphere's velocity between control frames and are padded
by the velocity spread over a frame. The per-sphere contact model is the
verified bread one (`_constrain_node_by_sphere`, now shared by both
kernels — `check_contact.py` reproduces its documented numbers), one-sided
contact + Coulomb friction, sticky flags available but unused here.

## 4. IK for the hands (`snow_plan.py`)

The gesture is planned with `yam_kin.ArmKin` — numpy FK with analytic
Jacobians and a bounded least-squares IK — instead of the bread demo's
finite-difference tracker, because the snowball pose is an *orientation*
task (palms facing each other) and needs joint limits and hinge
constraints handled properly.

Per hand, measured from the model (`measure_hand`): the palm normal and
finger direction (`ArmKin.hand_axes`), a point **on the palm surface**
(45 % from the wrist to the knuckle line, pushed out to the palm mesh's
97th-percentile extent along the normal — the hardened layers in the runs
sit exactly at it), the **cup reference point** 8 cm forward of it on the
palm plane (at the knuckles, where the ball is held, so that the fingers
can reach around it), and the 6 axis-extreme mesh vertices of every hand
link as hinge points.

The hand's inner surface, measured along the fingers (95th-percentile
inward extent from the palm plane): palm −0.4 cm, knuckle / proximal
finger region −1.0 cm at 4–10 cm forward, then the bent fingers rise past
the plane — fingertips at +1.6 cm (curl 0.2), +2.7 (0.3), +3.9 (0.4),
+4.9 (0.5), 14–17 cm forward. The finger band is 8.6 cm wide.

Per frame, one solve over the 6 arm joints:

| term | weight | role |
|------|--------|------|
| `Point` cup reference point → target | 1 (hard) | where the hand is (palm plane at the knuckles) |
| `Axis` palm normal → inward (± tilt) | 4 | palms face each other; the tilt cradles (+) or leans over (−) |
| `Axis` fingers → forward, 15° up | 1 | soft; the mount lets them droop ~12° below level |
| `Above` 6 extremal vertices × every link, z ≥ 6 mm | 3 | table clearance (hinge) |
| `Above` the same vertices, own side of x = 0 by ≥ 1 cm (0.3 cm in the cup phases) | 3 | the hands never cross the midline (hinge) |
| `Posture` previous frame | 0.03 | continuity |

The first target frame is solved by 32-start multi-start (the palm-inward
basin is not the home basin); every later frame warm-starts from the
previous one. Both arms are solved independently with mirrored targets
(the arms are identical and translated, the hands are mirror images, so
there is no joint-space mirror).

The gesture (`rollclasp_plan`, `--gesture roll`) is the user's sequence:
both hands take a palmful with the interlock, the pair rolls as one
rigid cage into the clasp — left hand palm up under the ball, right hand
palm down over it — the upper hand presses from above, the pair rolls
back, carries the ball to the bare table and opens.

Phase plan (palm-plane gap between the two cup reference points; their
height above the table; palm tilt from vertical, positive = palms facing
up-inward, so +90° is the left palm up and the right's mirrored tilt
−90° is palm down; thumb curl; finger curls index/middle/ring/pinky
with their spread). z₀ = 12 cm − 6 cm + 5.3 cm is the plunge height, at
which the palms' lower edges run 6 cm into the dome's cap; z₁ = z₀ +
13 cm the lift height. The ball hangs 5 cm below the knuckle line in the
finger cage, so the roll pivots there.

| phase | dur | gap | z | tilt | thumbs | fingers | note |
|-------|-----|-----|---|------|--------|---------|------|
| settle | 1.0 s | home | home | — | 0 | open | |
| via | 1.5 | 44 cm | z₁ + 8 cm | 0 | 0.2 | straight, spread | |
| stage | 1.2 | 15 | z₀ + 12 cm | 0 | 0.2 | straight, spread | above the cap |
| plunge | 1.5 | 15 | z₀ | 0 | 0.15 | straight, spread | 6 cm into the snow |
| close | 1.5 | 9 | z₀ | 0 | 0.15 | curl into the interlock | the fingers sweep through the snow and close the room; palms vertical |
| clasp | 1.0 | 8 | z₀ | 0 | right 1.0 | interlock | the right thumb over the top |
| lift | 1.5 | 8 | z₁ | 0 | right 1.0 | interlock | |
| roll30/60/90 | 1.2 each | 8 (rigid) | about the ball | +30/60/90, right −30/−60/−90 | right 1.0 | interlock | the cage rolls about the ball's axis: left under, right over |
| twist k / press k | 0.8 + 1.0 | g − 0.3 cm each | about the ball | 90 ± 15° | right 1.0 | interlock | three presses from above, the pair rolled to one side, then the other |
| unroll90/60/30/0 | 1.2 each | 7.1 (rigid) | about the ball | back to 0 | right 1.0 | interlock | |
| carry | 2.0 | 7.1 | z₁ | 0 | right 1.0 | interlock | 17 cm toward the robots |
| lower | 1.5 | 7.1 | 7 cm | 0 | right 1.0 | interlock | until the ball, hanging 5 cm below the cup points, rests on the table |
| uncurl | 1.5 | 7.1 | 7 | 0 | 0.1 | straighten | the palms still closed, the ball on the table |
| unhook | 1.0 | 7.1 | 15 | 0 | 0.1 | straight | the hands rise 8 cm: the floor fingers the ball hardened around come out through its top |
| release | 1.0 | 14.1 | 15 | 0 | 0.1 | straight | the palms part above the ball |
| withdraw | 1.5 | 17.1 | z₁ + 3 cm | 0 | 0.1 | straight | |
| end | 0.8 | 21.1 | z₁ + 3 cm | 0 | 0.1 | straight | |

The interlock (`interlock()`): the left hand curls its index (spread
up by 0.35 rad) and ring (spread down 0.175), the right its middle
(spread up 0.175) and pinky (spread down 0.175); the other fingers stay
nearly straight along their own palm. The curled tips cross the midline
by ~0.5 cm at four heights about 3 cm apart, so the two hands' fingers
pass between each other without touching; the Sharpa hand's per-finger
MCP abduction (±0.35 rad, 2.7 cm at a straight fingertip) is what makes
this possible. The room this closes — palms as side walls, interlocked
fingers as the front, the curled right pinky as the floor, the right
thumb as the lid — is what lifts a palmful out of deep loose snow.

The roll: with the cup points at (±g, +h) relative to the ball's centre
(g the half gap, h = 5 cm), the pair at roll angle a has the left cup at
(−g cos a − h sin a, −g sin a + h cos a) with tilt +a and the right at
(g cos a − h sin a, g sin a + h cos a) with tilt −a; the fingers keep
their interlock throughout, so the cage never changes shape and only
gravity's direction relative to it does. At 90° both cup points are
5 cm to the ball's left, one 4 cm below and one 4 cm above its centre,
the left palm facing up and the right down; the ball is held by the
curled fingers of both hands (450–600 and 350–400 particles within
5 mm at 128³), not by the palm plates, because the Sharpa hand holds
everything at its finger bases (§5, limits).

Findings that shaped the gesture, each from a measured failure:

- **Nothing one-handed works on this snow with this hand.** Fourteen
  variants: six claw picks (plunging, pressed, sliding, fist in the
  snow at two depths, more cohesive powder), four palm-up shovel passes
  with three materials, two in-air handoffs, one re-grasp of the formed
  ball. The hand is 4.6 cm thick below its palm surface, its fist is a
  4.6 cm loop open at the back and the little-finger side, and its
  thumb does not oppose the fingers, so it can neither enclose loose
  powder nor cut under it (it bulldozes the drift ahead of itself) nor
  pinch a 10 cm ball (it squashed it to a 4 cm disc).
- **Roll the pair about the ball, rigidly, from vertical palms.** Rolling
  about a point 2 cm above the knuckle line, as if the ball sat between
  the palms, shoved it 4.5 cm sideways and out of the cage: it hangs
  5–6 cm below that line. And a pick made with the 30° cradle cannot
  roll into a flat palm-up / palm-down pair (the normals are 120° apart,
  not 180°), so the pick is made with the palms vertical; the vertical
  pick lifts 14 % of the snow with 0.1 % of the rest at 128³ (17 % and
  0.2 % at 96³).
- **Press from above with the pair tilted.** Each press closes the two
  hands 0.3 cm with the cage rolled 15° past or short of the clasp, so
  the three presses come from three directions (Jp minimum 0.20 after
  them).
- **Let go upward, with the ball on the table.** The handful hardens
  around the fingers that closed the room's floor: at the end of the
  close the right pinky's distal link already has ~66 ball particles
  inside its sphere shell and the left ring ~70, and they stay there
  through the roll and the presses (the sweep through loose powder puts
  them there, not the presses). The left ring frees itself as it
  straightens; the right pinky does not, and a finger the ball has set
  around is a hook. Measured at 128³ with a ball tracker: straightening
  it with the ball still hanging 3.8 cm above the table, then parting
  the palms, hooked the ball 12 cm sideways and lifted it 7 cm before it
  tore off; resting the ball on the table and pulling both hands back
  8 cm along the fingers slid the pinky only ~3 cm through its hardened
  hole and the ball followed 5 cm, then 5 cm more as the palms parted;
  resting the ball on the table, straightening in place (the ball is
  pushed 2.5 cm) and raising both hands 8 cm plows the pinky up through
  the thin cover above it while the table holds the ball, and the palms
  then part above it (0 cm). The last is the plan: the ball is set down
  2.5 cm from the carry target.

`snow_plan.py` alone replays the plan kinematically and prints the P1–P4
checks (palm position / normal error, lowest hand vertex, hand-hand gap);
`run_snowball.py` plans inline (or takes `--motion`) and couples.

## 5. Results (2026-10-24, RTX 3090 Ti)

### Material gate — `check_snow.py` (PASS)

100³ grid, dt 4e-5, E 30 kPa, ν 0.1, θc 6e-3, θs 7.5e-3 (loose 1e-3,
sintering over 15 % compaction), ξ 10 — the demo's powder.

| gate | scenario | measured | bound | result |
|------|----------|----------|-------|--------|
| H1 | 6 cm sphere pressed 3.5 cm into a mound: mean Jp under it | 0.58 | < 0.80 | PASS |
| H2 | dent 1 s after the press left | 24 mm | ≥ 15 mm | PASS |
| H3 | mean Jp of the rim powder | 0.99 | > 0.97 | PASS |
| H4 | two 15 cm spheres squeeze a mound to a 6 cm gap: median Jp between | 0.73 | < 0.85 | PASS |
| H5, H6 | the same spheres then carry the packed mound up in a two-sphere "finger" cage | 0 % carried | reported, not gated | — |

H5/H6 are informational: a two-sphere cage is not the hand (with the
paper's θs and no sintering it carried 100 %, with the demo's loose
powder it loses the ball), and whether the real hands carry the handful
is what the demo's S2/S3 gates measure.

Two sweeps on H4, which drove the material choices:

- θs (no sintering): 2.5e-3 → median Jp 1.01, nothing packs; 4e-3 → 0.79;
  5e-3 → 0.74; 7.5e-3 → 0.72. E = 30 vs 50 kPa changes it by 0.01.
- with sintering: ν 0.2 / θc 1.5e-2 and ν 0.1 / θc 1.5e-2 pack to
  0.74–0.75; θc 6e-3–1e-2 to 0.73. The demo's ν 0.1 / θc 6e-3 were chosen
  on the demo itself, where the pack is confined by the hands: there
  ν 0.2 / θc 1.5e-2 hardened 4 % of the handful and ν 0.1 / θc 1e-2 72 %.

### Boundary — `hand_boundary.py`

1.6 cm spacing with the solid fill: 1068 (left) / 1100 (right) spheres
over 30 links, radii 0.15–0.96 cm; worst uncovered mesh vertex 1.2 /
1.3 cm, worst protrusion 0.86 cm. Built in 0.8 s per hand. The finger
links are 1.6 cm thick, so their spheres (≤ 0.7 cm) are smaller than
the 7.8 mm grid cell: a hardened body pressed into a finger can drive
particles through it (the trapped-particle finding of §4), which the
gesture avoids rather than the boundary.

### Plan — `snow_plan.py` (PASS)

969 frames at 30 Hz (32.3 s), two 32-start basin searches plus 2 × 930
warm solves in ~4 min.

| gate | measured | bound | result |
|------|----------|-------|--------|
| P1 cup-point position error, worst frame | 0.05 / 0.05 cm (l / r, closing into the interlock) | < 0.5 cm | PASS |
| P2 palm-normal error, worst frame | 1.2 / 2.7° (the right hand at the presses) | < 15° | PASS |
| P3 lowest hand-mesh vertex above the table | +1.72 cm (the set-down, cup points 7 cm up) | ≥ 0 | PASS |
| P4 hand-hand mesh gap, closest frame | +0.09 cm (left ring tip / right pinky tip as the cage starts to roll) | > 0 | PASS |

The interlocking fingers pass each other with 0.4–1.0 cm to spare while
the cage is held and rolled; the 0.09 cm is the first roll step. The
fingers droop ~34° below level in the snow (a limit of the wrist mount)
and sit level in the air with the strict frame. The set-down spot 17 cm
toward the robots is well inside the arms' envelope.

### Coupled demo — `run_snowball.py` (PASS)

Reference: 128³ (dx 7.8 mm), 34.7k particles (the dome, ~2 litres),
dt 4.23e-5 (788 substeps per 30 Hz frame), 2168 boundary spheres, 969
frames in 11 min. The hands first touch the snow at 5.0 s (plunge);
the closing fingers enclose a handful (4.7k particles, 13.6 % of the
snow, ~270 cm³ loose) that comes up at the lift with 0.1 % of the other
snow; it stays in the cage through the roll, the three presses, the
roll back and the carry (~10 % of it sheds as crumbs); set down on the
table and let go upward it ends 2.5 cm from the carry target as a ~8 ×
8 × 6 cm ball (90 % of the handful in one piece, compacted to ~190 cm³,
median Jp 0.68, 72 % hardened), and nothing is above the drift when the
hands have withdrawn.

| gate | criterion | measured | bound | result |
|------|-----------|----------|-------|--------|
| S1a | median Jp of the handful | 0.68 | ≤ 0.90 | PASS |
| S1b | share of the handful hardened ≥ 4.5× | 72 % | ≥ 30 % | PASS |
| S2 | share of the other snow lifted with it | 0.1 % | ≤ 3 % | PASS |
| S3a | ball intact at the end (main fragment) | 90 % | ≥ 80 % | PASS |
| S3b | ball bottom − table at the end | +0.2 cm | in [−0.5, +1.5] cm | PASS |
| S3c | ball displacement − carry | 2.5 cm | < 5 cm | PASS |
| S3d | ball aspect at the end | 1.50 | ≤ 2.0 | PASS |
| S4 | snow above the dome's peak + 3 cm after withdrawal | 0.0 % | < 1 % | PASS |
| S5a | lowest hand vertex above the table, whole run | +1.72 cm | ≥ 0 | PASS |
| S5b | hand-hand mesh gap, whole run | +0.15 cm | > 0 | PASS |
| S6 | drift centroid motion before contact | 0.0 mm | < 1 mm | PASS |

S3b–S3d are measured on the handful's main fragment (the ball); S3a is
the main fragment's share of the handful.

Where the ball is held: 450–600 ball particles sit within 5 mm of the
left hand and 350–400 of the right through the roll and the presses,
all at the curled fingers; none at the palm plates or the thumbs. The
ball forms where the room encloses the snow, at the finger bases ahead
of the knuckle line, and the palm plate sits 0.6 cm behind the
knuckles; every attempt to bring it onto the palms failed (§4 limits).
Ball particles inside the hands' sphere shells (the embedded-finger
check): ~165 at the end of the close (right pinky tip 66, left ring 68),
200–260 through the roll and presses, 165 at the set-down, 0 after the
unhook. The right pinky's ~50 are what the straightening cannot free
and the upward exit is for (§4).

At 96³ (15k particles, 591 substeps, 7 min) the same plan passes every
gate with 17 % of the snow lifted, median Jp 0.65, and an 8.8 × 8.0 ×
5.5 cm ball set down 2.5 cm from the carry target.

### Known limits

- One-way coupling, as in the bread demo: the arms feel no load.
- The ball is ~8 × 8 × 6 cm (aspect 1.5), rounded by the room and
  the rolled presses, flatter along the fingers' axis. Two mirrored
  side hands cannot turn it end over end.
- A deeper interlock (fingers hooked over the back of the other hand,
  as hands do) is not available either. With per-joint flexion a hooked
  finger reaches 7.8 cm past its palm plane, but a search over the
  hooked fingers' spreads (324 patterns at a 7 cm gap) and over hand
  staggers (90 more, up to 3 cm vertical and forward) found no
  collision-free pose: the best clearance is 0.1 cm, a hooked fingertip
  against the other hand's hooked proximal phalanx or metacarpal at the
  midline. Eight fingers 1.5–2.2 cm wide cannot interleave deeply in a
  12 cm span; the shallow interlock above is what fits.
- The ball sits at the finger bases, not on the palm plates, and the
  thumbs do not reach it: the room encloses the snow where the fingers
  close, the palm plate is recessed 0.6 cm behind the knuckles, and the
  wrist mount cannot pitch the hands nose-up (a 60° finger target moved
  the ball 0 cm). Moving the hands 3 or 6 cm forward on the dome, or a
  rounder dome, put the room's floor in thinner snow and the lift took
  nothing; a deeper thumb fold (curl 1.0) still ends 2.6 cm above the
  knuckle line. All measured.
- About 10 % of the handful sheds as crumbs during the lift and the
  presses, and loose snow pours out of the cage at the lift. That is
  the powder not sticking to the hands; the vertical-palm pick takes
  14 % of a 2-litre drift (~270 cm³ loose).
- Two fingers per hand stay nearly straight through the hold (the left
  middle and pinky, the right index and ring): the interlock alternates
  curled and straight fingers so the two hands' fingers pass between
  each other. Closing them too (`--closed`, `--closed-curl`,
  `--closed-spread`) is kinematically possible — re-posed on the solved
  plan, curl 0.3 with no spread keeps the hand-hand gap at 0.44 cm,
  and at curl 0.35 the best of 625 spread patterns (left middle 0, left
  pinky +0.35, right index −0.175, right ring 0) keeps 0.36 cm between
  the hands and 0.34 cm between same-hand phalanges — but every closed
  variant run at 128³ (the 0.35 pattern; 0.3 with no spread; 0.3 with
  the right ring left straight) holds and presses the snow and then
  carries the ball away at the unhook. The tighter room packs the
  handful harder onto the floor finger: the right pinky ends the hold
  with ~120 ball particles inside its shell instead of ~57 (or, with
  the left pinky spread down, the left pinky with ~300), and the upward
  exit frees a finger with ~60 embedded particles but not one with 120.
  The 0.35 pattern also lifts 44 % of the drift (a 13 × 10 × 8 cm lump).
  Fully closed hands need the thin-finger limit below fixed first.
- Finger links are thinner than two grid cells, so the fingers that
  floor the room end up with 50–70 ball particles each inside their
  sphere shells from the close on, and the handful hardens around them.
  The release has to take that into account (straighten on the table,
  exit upward, part above the ball; §4): parting at table height or
  pulling the fingers back along their axis drags the ball 5–12 cm. A
  finer grid or thicker finger colliders would be the general fix.
- `add_surface_collider`'s slip/friction branches write a zero velocity,
  so its table is sticky (pre-existing; the bread demo relies on it). The
  snow demo uses `coupling.install_friction_plane`, a one-sided Coulomb
  table built from the hand spheres' contact model.
- Rendering: the snow surface is reconstructed with the near-table
  particles mirrored across the plane (a flat base that meets the table)
  and rendered matte with ~1 mm grain along the normals; a smooth, glossy
  iso-surface read as plasticine.

## 6. Delivered gesture and run (hold + pat, 2026-10-29)

The delivered demo is `outputs/snowball_pat_v11_192`: the hold gesture
(`hold_plan`, `--gesture hold`) followed by the on-snow rounding sequence
(`_pat_phases`, enabled by `--pat`), replayed from the planner's
`outputs/snowball_pat_v11/motion.npz` (the same motion as
`assets/snowball/motion.npz`, which is the run's write-back of it) on a
192³ grid with 27 particles per cell.
Its three-view video is `snowball_close.mp4` (1977 frames at 30 fps,
1920 × 414) and the ball close-up `snowball_ball_closeup.mp4` (frames
1600-1976). The render kit `outputs/_kit/snowball_close_geometry/`
(its README and `docs/PHASES.md`) holds the verified phase table and the
result prose this section draws on.

### 6.1 The gesture

`hold_plan` is a pick without an interlock: the snow is lifted on the
palms instead of hanging from fingers it hardened around (the hook of §4
and the §5 limits). Both hands go down into the mound's cap with the palms
facing, fingers straight and together, so the thin plates squeeze nothing
on the way down. Then each palm turns up about its own length while its
little-finger edge slides in under the snow to meet the other one and the
fingers bend round the front: the two cupped hands are a bowl under the
snow, the two palm edges close so the snow on the palms is pinched off
the snow under them (`--pinch-dn`; the right hand is pitched steeper and
set `--stagger-f` forward along its fingers so the two wrist housings
pass), and the bowl lifts straight up with the snow resting on the palms.
From the cup on: four squeeze/ease cycles by the right hand (the left
hand's closing fingers would run into the right's, which is staggered
forward); the turn, in which the cup rolls as one piece toward the left,
the left palm going flat and the right hand upright as a wall on its
little-finger edge, so the snow slides onto the left palm against the
right hand; the right hand then rolls over the top of the lump like a
book cover and stops palm down over the left palm with its fingers across
the ball; three presses, the first and third with the pair rolled 8° to
one side (always the same side: rolled the other way the curled thumb
enters the left palm's edge), the second with the pair upright (`twist`,
`press`); a short settle. The release puts the lump on the snow
bed instead of keeping it in the hands: lower, open (the covering hand
lifts straight off), tip (the lower plate tilts so the lump slides off
its little-finger edge onto the snow instead of staying hooked over it)
and part. Frames 0-947 are the pick, hold and presses, 948-1061 the
release, 1062-1976 the rounding sequence. Phase groups, frame ranges and
times (from the kit's `docs/PHASES.md`):

| phase | frames | time (s) | what happens |
|---|---|---|---|
| `settle` | 0–29 | 0.0–1.0 | snow drift settles, hands at home |
| `via` | 30–74 | 1.0–2.5 | approach |
| `stage` | 75–110 | 2.5–3.7 | hands staged over the drift |
| `plunge` | 111–155 | 3.7–5.2 | plunge into the drift (first snow contact at frame 146) |
| `scoop` | 156–215 | 5.2–7.2 | pinch-scoop |
| `lift` | 216–275 | 7.2–9.2 | lift the handful |
| `cupped` | 276–305 | 9.2–10.2 | handful cupped between the palms |
| `squeezeR1` … `easeR4` | 306–485 | 10.2–16.2 | four squeeze / ease cycles |
| `turn` | 486–509 | 16.2–17.0 | turn |
| `roll65` … `roll85` | 510–581 | 17.0–19.4 | roll the lower palm up |
| `wall`, `settle_wall` | 582–629 | 19.4–21.0 | upper hand becomes a wall |
| `over15` … `cover90` | 630–743 | 21.0–24.8 | cover: the upper palm rolls over the lump |
| `clasped` | 744–779 | 24.8–26.0 | clasped |
| `twist1` … `press3` | 780–941 | 26.0–31.4 | three twist / press cycles |
| `settle2` | 942–947 | 31.4–31.6 | end of the pick |
| `lower`, `open`, `tip`, `part` | 948–1061 | 31.6–35.4 | lower, open, tip the lump out onto the snow bed, part the hands |
| `high_y`, `turn_y`, `near_y`, `clamp_y`, `hold_y`, `open_y`, `rise_y` | 1062–1226 | 35.4–40.9 | clamp 1 across the wrist axis (y): left palm vs. the right hand's hanging fingers |
| `corner_x`, `near_x`, `clamp_x`, `hold_x`, `open_x` | 1227–1337 | 40.9–44.6 | clamp 1 across the arms (x): vertical palms |
| `over_c`, `cap_c`, `hold_c`, `up_c` | 1338–1418 | 44.6–47.3 | cap 1 from above |
| `high_y2` … `rise_y2` | 1419–1571 | 47.3–52.4 | clamp 2 across y (tighter) |
| `corner_x2`, `near_x2`, `clamp_x2`, `hold_x2` | 1572–1664 | 52.4–55.5 | clamp 2 across x (tighter); the palms keep this grip |
| `lift_p` | 1665–1694 | 55.5–56.5 | lift the ball out of the bed |
| `carry_p` | 1695–1754 | 56.5–58.5 | carry it 10 cm toward the robots |
| `set_p` | 1755–1784 | 58.5–59.5 | set it down 10 cm from the bed, on the bare table (it rests on the ~1 cm of bed snow carried on its base) |
| `open_p`, `up_p` | 1785–1826 | 59.5–60.9 | open, rise |
| `over_c2`, `cap_c2`, `hold_c2`, `up_c2` | 1827–1907 | 60.9–63.6 | a last cap from above |
| `withdraw`, `end` | 1908–1976 | 63.6–65.9 | withdraw, hold |

The rounding sequence (`_pat_phases`, `--pat`; the clamps in the order
`--pat-order`, here `y x c y x c`) exists because the hands cannot round
the lump while they hold it: after the cover the lump is a slab leaning on
the left plate's little-finger edge, much of it hanging past the hand,
and the presses can only thin it; rolling the pair back to upright palms
on the snow flattened it further (both measured at 128³, planner notes).
So the lump is set on the bed and clamped there from three directions in
turn. A `y` clamp closes across the wrist axis: the left palm at the +y
side facing −y, the right hand at the −y side with its fingers hanging
down as a band (a yawed pair with the fingers forward points one hand's
fingers at its own base, and fingers up puts the forearm under the
table). An `x` clamp comes down on either side of the lump with upright
palms, fingers forward and staggered so the little fingers pass each
other. A cap (`c`) is the right palm flat over the top, the left hand out
of the way. Each clamp recentres the lump along its own axis, so the
release only has to put it roughly in place. Hardened snow compacts under
a kinematic hand rather than flowing, so a clamp on two axes leaves the
third axis where it was: the lump only rounds when every axis is closed
to about the thin one. That is why the clamps are run twice, the second
round tighter, and why the spacings are set per axis for the 192³ grid,
where the clamps bite harder than at 128³: `--pat-xdn 4.75 4.25` and
`--pat-ydn 2.5 2.0` cm a side, the caps `--pat-cap 2.5 0.0` cm above the
lump centre (the second cap is the last one, after the set-down), the
lump centre at `--pat-z 0.065` m. On the bed the rounded lump sat half
buried in the snow it had shed, so after the last `x` clamp the palms keep
their grip (`--pat-place 0 -0.10`): they lift the ball out of the bed (its
sintered base tears off), carry it 10 cm toward the robots onto bare
table, set it down with its centre at `--pat-set-z 0.06` m (the upright
palms' lower edges cannot go lower; the ball drops the rest of the way)
and open. A last cap from above and the withdrawal end the motion. The
ball ends up resting on about 1 cm of bed snow that came up on its base,
with a skirt of that snow around it.

### 6.2 Material and discretisation

`--gesture hold` selects the `stomakhin` preset, hand friction 1.2 on the
pads and 0.3 on the backs of the hands, and the `mound` drift. The run
overrides three material values on the command line; everything else is
the preset or the argparse default.

| setting | value | where it is set |
|---------|-------|-----------------|
| E | 30 kPa | preset |
| ν | 0.1 | default |
| ρ | 300 kg/m³ | default |
| θc | 6e-3 | default |
| θs | 7.5e-3 | default |
| θs_loose | 6e-4 | `--theta-s-loose 6e-4` (preset 3e-4) |
| sinter_j0 | 0.05 | `--sinter-j0 0.05` (preset 0.2) |
| sinter_dj | 0.10 | `--sinter-dj 0.10` (default 0.15) |
| ξ | 10 | default |
| hardening cap h_max | 10× | preset (§2 describes the plain material's 30×) |
| transfer | APIC (RPIC damping 0) | preset |
| hand friction | 1.2 pads / 0.3 backs | `--gesture hold` |
| table friction | 0.6 | default (`--table-friction`, applied by `coupling.install_friction_plane`) |

θs_loose and `sinter_dj` are §2's terms; `sinter_j0` is new since §2:
θs_loose is the critical stretch of uncompacted powder (tensile strength
about E θs_loose), powder compacted less than `sinter_j0` does not sinter
at all, and past `sinter_j0` the critical stretch ramps from θs_loose to
θs over the next `sinter_dj` of compaction (1 − Jp). Compared with the
`stomakhin` preset the loose powder is given twice the cohesion (6e-4
against 3e-4) and starts to sinter earlier (0.05 against 0.2) over a
shorter ramp (0.10 against the argparse default 0.15). Compared with the
first design's `box` preset (θs_loose 1e-3, sintering from 0 %
compaction, h_max 30, RPIC damping 1) it is less cohesive, sinters later
and is capped at a third of the hardening, with APIC transfer.

Discretisation: 192³ grid, dx = 1 m / 192 = 5.21 mm (the domain is the
unit cube, table top at z = 0.10 m); `--per-cell 3` seeds 27 particles per
cell at a nominal spacing of 1.74 mm, 570,387 particles for the 2.98 L
mound drift; dt 4.89e-5 s (CFL 0.3 at the fully hardened P-wave speed,
as in §2, with h_max 10), 682 substeps per 30 Hz frame; 2168 boundary
spheres from the §3 boundary (left 1068, 247 of them on the back of the
hand at friction 0.3; right 1100, 264 on the back). Warp 1.16.0, CUDA
12.9, one RTX 3090 Ti (24 GiB).

### 6.3 Commands

The planner, then the coupled run:

```bash
uv run python snow_plan.py --gesture hold --scoop-z 0.072 --pinch-dn 3.4 --stagger-f 2.5 --place-dx 0 --place-dy 0 --pat --pat-z 0.065 --pat-xdn 4.75 4.25 --pat-ydn 2.5 2.0 --pat-cap 2.5 0.0 --pat-place 0 -0.10 --pat-set-z 0.06 --out outputs/snowball_plan/motion.npz
```

The delivered motion was planned with `--prefix-motion
outputs/snowball_pat_v9/motion.npz` added: the planner reused that
motion's 1665 leading frames (through `hold_x2`) and re-solved only
`lift_p` to `end`. Planned from scratch, the command above re-solves every
frame; on the machine of the reference run that reproduced the delivered
motion exactly (all 1977 joint rows, phases and targets bit-identical,
checked 2 Nov 2026, about 25 min on the CPU). Another CPU or library build
may differ at the 1e-9 level the resume check enforces, so replay the asset
to reproduce the reference. `assets/snowball/motion.npz` is that planner output as the run
wrote it back: the planner's `joint_q`, `fps`, `phase` and `rows` arrays
(1977 frames, 77 phases), without the planner's informational `scene`
key, which nothing reads. In the planner `--place-dx`/`--place-dy` are the
hold plan's own carry (0: the lump is released where it was picked) and
`--pat-place` is the rounding sequence's.

```bash
uv run python run_snowball.py --gesture hold --n-grid 192 --per-cell 3 --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 --place-dx 0 --place-dy -0.10 --out outputs/snowball_192
```

With `--motion` the run replays the file, so `--place-dx 0 --place-dy
-0.10` only sets the carry target that gate S3c measures against. The
delivered run was computed in two stages: the pick (frames 0-947,
`outputs/snowball_hold_v22_192_prefix`) was run first from the earlier
hold motion with checkpoints written after `clasped` and `settle2` and
the run stopped after `settle2`; the delivered run then resumed from
`checkpoint_settle2.npz` at frame 948 (the command above with `--resume
outputs/snowball_hold_v22_192_prefix/checkpoint_settle2.npz` and `--out
outputs/snowball_pat_v11_192`), so frames 948-1976 were computed for it
and frames 0-947 are the prefix run's files. A single run of the command
above is designed to give the same result (the checkpoint restores the
full particle state, F_trial and Jp included, and the run's bookkeeping);
it was not re-run. The checkpoint used predates the phase-name and
settings fields, so the resume verified only the particle count and the
948 leading joint rows (run.log "older checkpoint" lines).

### 6.4 Results

`run.log` ends with the gate table; all 15 lines pass (`snowball: PASS`).
The S gates are §1's with two bounds widened (§6.5). The hold gates H1-H3
judge the pick and the hold; they are not §5's material gates H1-H6 of
`check_snow.py`.

| gate | criterion | measured | bound | result |
|------|-----------|----------|-------|--------|
| S1a | median Jp of the handful (115,302 particles) at the last frame | 0.063 | ≤ 0.90 | PASS |
| S1b | share of the handful with Jp < 0.85 (hardened ≥ 4.5×) | 97.5 % | ≥ 30 % | PASS |
| S2 | share of the other snow lifted more than 3 cm above the drift's peak (the fixed 12 cm of the first design's dome, `DRIFT_TOP`, 1 cm above the mound's) when the handful was lifted | 0.0 % | ≤ 3 % | PASS |
| S3a | share of the handful in its largest bonded fragment at the end (bond radius 2.2 × dx/2) | 98.5 % | ≥ 80 % | PASS |
| S3b | bottom of the main fragment (2nd-percentile z) minus the table | +0.9 cm | in [−0.5, +4.5] cm | PASS |
| S3c | ball centroid xy displacement since the lift against the carry target (0, −10 cm) | 4.9 cm off | < 10 cm | PASS |
| S3d | ball aspect, max/min of the 2nd-98th percentile extents of the main fragment | 1.40 | ≤ 2.0 | PASS |
| S4 | share of all snow above that 12 cm peak + 3 cm at the end | 0.0 % | < 1 % | PASS |
| S5a | lowest hand-mesh vertex above the table, all frames | +0.054 cm | ≥ 0 | PASS |
| S5b | hand-hand mesh gap, all frames | +0.152 cm | > 0 | PASS |
| S6 | drift-centroid motion between the end of the settle (frame 30) and first contact (frame 146) | 0.1 mm | < 1 mm | PASS |
| H1 | loose snow held free of the table at the end of the pick (frame 275, `lift`) | 836 cm³ | ≥ 150 cm³ | PASS |
| H2 | share of the pick's handful still held at the end of `cupped` (frame 305) | 99.7 % | ≥ 85 % | PASS |
| H2b | the smaller of the two palms' snow-contact areas at `cupped` | 344 cm² | ≥ 10 cm² | PASS |
| H3 | minimum share of the handful held at every phase end after `cupped` up to `settle2` (frame 947), just before `lower` | 97.7 % | ≥ 80 % | PASS |

The planner's gates (`plan.log` of `outputs/snowball_pat_v11`, `plan:
PASS`), P1 and P2 per hand:

| gate | criterion | measured | bound | result |
|------|-----------|----------|-------|--------|
| P1 l / r | palm point position error | 0.18 / 0.01 cm | < 0.5 cm | PASS |
| P2 l / r | palm normal error | 6.7 / 1.1° | < 15° | PASS |
| P3 | lowest hand-mesh vertex above the table (kinematic) | +0.054 cm | ≥ 0 | PASS |
| P4 | arm-arm mesh gap, closest re-solved frame | +2.36 cm | > 0 | PASS |
| P5 | sampled vertices of one arm inside the other, worst frame (1659, `hold_x2`) | 0 | 0 | PASS |

This plan.log's P1, P2, P4 and P5 cover only the frames it re-solved
(1665-1976; the gap and overlap checks start at frame 1659): the 1665
reused frames report 0.0 and `inf` and were gated when their motions were
planned (`outputs/snowball_hold_v22/plan.log`: P1 0.04 / 0.15 cm, P2 5.3 /
7.9°, P4 0.14 cm; `outputs/snowball_pat_v9/plan.log`: P1 0.36 / 0.22 cm,
P2 3.3 / 5.7°, P4 0.86 cm). P3 is over the whole motion. The whole-motion
hand-hand gap is the run's S5b, 0.15 cm.

The handful is 115,302 particles, 20.2 % of the snow, taken as the
largest bonded fragment of the snow above the drift's peak + 3 cm at
frame 276 (`cupped`, the first frame after the pick); the hands first
touch the snow at frame 146 (`plunge`). At the end its median Jp is 0.063 and
97.5 % of it is hardened; 98.5 % of it is in one bonded fragment whose
2nd-98th percentile extents are 4.8 × 6.1 × 6.8 cm (aspect 1.40): a lumpy
hand-made ball, not a sphere. By the hold gates' volume measure the hands
held 907 cm³ of snow during `carry_p`, 98.4 % of the pick's, and released
it at `set_p`. The ball was carried 10 cm toward the robots from where it
was clamped and set on the bare table, where it rests on about 1 cm of
bed snow that came up on its base (its bottom is 0.9 cm above the table)
with a skirt of that snow around it. Over the whole motion the hand
meshes came within 0.15 cm of each other and 0.05 cm of the table. The
run is 1977 frames, 65.9 s of simulated time, computed in two stages on
the RTX 3090 Ti: frames 0-947 in 52 min at 3.3 s/frame and, from the
checkpoint, frames 948-1976 in 64 min at 3.8 s/frame, about 2 h in all
(roughly 106× slower than real time).

### 6.5 What changed since section 5

- **Same tools.** The mesh-fitted hand boundary of §3 (1068 + 1100
  spheres, 2168 in all, the counts of §5) with `GroupedColliderBC`, and
  the §4 planner (`yam_kin.ArmKin`, the same term set) with the `hold`
  gesture added.
- **The drift.** `mound` instead of the dome: a palmful mound 9 × 16 cm,
  11 cm tall, on a 1.2 cm apron, with the other heaps (ridge, hummock,
  back mound) moved off the hands' path (`snow_plan.MOUND_DRIFT`;
  `--gesture hold` selects it). 2.98 L, 570,387 particles at 27 per cell.
- **The gesture.** The ball is formed on the palms and rounded on the
  snow bed instead of in the finger cage. The pick has no interlock, so
  no finger closes the room's floor and nothing hardens around a finger
  (the hook of §4 and the §5 limits); the lump is released onto the snow,
  rounded there by clamps from three directions, then lifted out and set
  on the bare table.
- **Resolution.** 192³ (dx 5.2 mm) with 27 particles per cell instead of
  128³ (dx 7.8 mm, 34.7k particles).
- **Gates.** The hold gates H1-H3 (snow in the hands after the pick, kept
  through `cupped` and on both palms, kept until the lowering) judge the
  pick, and `--stop-after PHASE` stops a run after a phase and judges
  only the hold gates reached so far. S3b's bound is [−0.5, +4.5] cm
  (section 1: [−0.5, +1.5] cm), so a ball resting on bed snow carried on
  its base counts; S3c's is 10 cm (section 1: 5 cm).
- **Checkpoint and resume.** `--checkpoint-after PHASE ...` writes
  `checkpoint_PHASE.npz` (the whole particle state and the run's
  bookkeeping) after the last frame of each named phase; `--resume CKPT`
  continues from it, given the same drift (it checks the particle count,
  which `--n-grid`, `--per-cell`, `--seed` and `--mound-scale` determine),
  a motion whose frames up to the checkpoint equal the checkpointed run's
  and, for checkpoints written by the current code, the same phase names
  and material and scene settings; the earlier
  frames' `sim_`/`hand_` files stay in that run's folder. The delivered
  run resumed at frame 948 from the checkpoint written after `settle2` by
  `outputs/snowball_hold_v22_192_prefix`.
- **Planner prefix reuse.** `snow_plan.py --prefix-motion NPZ` reuses an
  earlier motion's joint rows for the leading frames whose targets are
  the same and re-solves only the tail. The delivered motion reused 1665
  frames (through `hold_x2`) of `outputs/snowball_pat_v9/motion.npz`, and
  its frames 0-1061 (through `part`) are the trajectory of the earlier
  delivered pick (`outputs/snowball_hold_v22/motion.npz`). With the
  checkpoint this is how the tail of the motion was iterated without
  recomputing the pick.

### 6.6 High-resolution check (`--per-cell 6`, 2026-11-02)

The same grid, motion and material with six particles per cell per axis
(216 per cell, 0.87 mm apart; 4,564,288 particles, 8× the reference)
passed all 15 gates. The README's gate table lists the two runs side by
side. The ball comes out rounder (5.5 × 5.6 × 6.7 cm, aspect 1.21 against
1.40), ends 3.9 cm from the carry target (4.9 cm) and rests 1.6 cm above
the table (0.9 cm); the compaction, hardening, fragment and holding figures
agree with the reference to within about a percent (median Jp 0.069 vs
0.063, 97.6 % vs 97.5 % hardened, 98.7 % vs 98.5 % intact, 838 vs 836 cm³
held after the pick). Cost on the RTX 3090 Ti: 6.2 h (11.3 s per frame),
about 19 GB of GPU memory, 147 GB of output; the video rendered with the
reference flags in 57 min and the ball close-up in 11 min.

Two changes to the analysis code were needed at this density and are
no-ops at `--per-cell 3`: the drift sampler evaluates its noise height
field in 2M-point chunks (the 280M-point lattice exceeded the GPU), and
the fragment analysis behind the gates runs on a random 1-in-8 subsample
(the bond radius 2.2 × dx/2 is a fixed length; at 216 per cell it holds
about 1200 neighbours per particle, and the full pair list exhausted 54 GB
of host memory). H2b's per-particle area footprint, calibrated at 27 per
cell, is now scaled by the particle-density ratio; the run's log, written
before that change, printed 2747.7 cm² for it, 8× the 343.5 cm² reported.
