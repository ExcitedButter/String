# Force-controlled fingers (no pads): `compliant_hand.py`

Replacement for the soft fingertip pads. Nothing is added to the hand. A chosen finger link stops being a kinematic
collider and becomes a stiff free tet body of the link's own outer shape, tied to the link's recorded (IK) motion by
springs whose force is capped. The link follows the commanded pose and cannot push harder than `F_max`.

Status: validated on a two-finger pinch and lift with real Sharpa fingertip links, and on the Jenga single-block
poke-and-pull without pads (numbers below).

## What you need

- Solver: the spring build, **not** the stock binary (the stock one rejects `"springs"`):
  `$SW_CS_RUN_SPRING <config.json>`, cwd
  `$SW_SPRING_SRC`. Spring-free scenes give bitwise the stock results.
- A baked hand asset (`tool/bake_hand_motion.py` output: `hand_<side>.obj`, `hand_<side>_kf.npy`, `hand_meta.json`).
- The scene must start at the asset's first baked frame (the link bodies are written at that pose).

## Use in a scene generator

```python
import sys; sys.path.insert(0, os.path.join(<task dir>, "..", "common"))
import compliant_hand

# cfg = your scene dict with its own bodies already in cfg["bodies"]; drop your pads and your hand colliders
sub = int(round(1.0 / fps / dt))                       # solver steps per keyframe, as for any keyframed collider
ch = compliant_hand.build(asset_dir, os.path.join(asset_dir, "fc"),   # generated files go to the second directory
                          ["right_thumb"],             # distal link + elastomer cover as one body; or "right_index_MP"
                          K=3000.0, F_max=4.0, zeta=1.0, friction=0.8, mu_hand=0.5, substeps=sub)
ch.install(cfg, objects=["block"], mu=0.8)             # adds bodies, colliders (hand_left / hand_right are replaced
                                                       # by the hands without the compliant links), springs, material,
                                                       # contact_table; sets friction (link, object) = mu
json.dump(cfg, open(config_path, "w"), indent=1)

# after the run
r = compliant_hand.read_run(run_dir, os.path.join(asset_dir, "fc", "compliant_meta.json"))
tip = r["right_thumb_tip"]            # t, error_mm, force (world, N), force_norm, force_axes, saturated
R, p, verts = compliant_hand.link_pose(run_dir, meta_file, "right_thumb_tip", step)   # simulated pose, for rendering
```

Names: body `fc_<finger>_tip`, ghost collider `fc_ghost_<finger>_tip`. `install` excludes each ghost from contact
with every body present in `cfg["bodies"]` at that moment, so call it last. Add your own `contact_table` entries
for the link bodies as for any other body. The solver writes `springs_<step>.npy` with every saved frame;
`read_run` needs those and, for the world-frame force, the `x_<step>.npy` of the same steps.

## How the tie works

Per link, 12 springs in three families, one family per link axis (along the link, and the two directions across).
A spring of a family runs from a surface vertex of the link body along that axis to a ghost point 40 mm away that
moves with the commanded link pose. Each family has stiffness `K`, damping, and the cap `F_max`
(solver option `"max_force"`). The attachment points of each family are spread across the other two axes, so the
families that are not saturated keep the link's orientation.

An earlier version used 8 zero-length capped springs. It failed: once saturated the link lost its orientation
stiffness, rolled on its round tip and slid off the block. Do not go back to it.

## Recommended settings

| Parameter | Value | Why |
|---|---|---|
| Which fingers | Every link that touches the object, on both sides of the grasp (see the Jenga section). One-sided compliance with a rigid opposing finger is cheaper and worked in the free-block pinch, but only when the rigid side is calibrated to just touch. | A rigid link in contact still has infinite force. |
| `F_max` | About 3 times the force the task needs, per finger | The cap is a safety limit, not a minimal grip. A grip sized to exactly carry the load slipped (first tests: 72 g block, friction demand 0.78 of capacity, dropped). |
| `K` | `F_max` / 1.5 mm (3000 N/m for 4 N) | Saturates 1.5 mm past contact; free tracking error stays below 0.1 mm (gravity sag m g / K). |
| Commanded over-closure | 2 to 3 mm past contact | Enough to saturate, so the force is `F_max` regardless of calibration error. |
| `zeta` | 1.0 | Critical damping of the link mass on the tie. |
| `friction` | The pad friction you used before (0.8) | The link body carries it; `install(..., mu=)` sets the pair value. |
| Body stiffness `E` | 5e7 (default) | Stiff link; `rigid_coarse: true` in `linear_solver` keeps the cost down. |

## Validation numbers (pinch and lift, `fem_spring/pinch/`)

Two real links (left thumb and index distal link with elastomer), stiff block (E 5e7, 18 g), commanded 3 mm past
contact, `K` 1000 N/m, `F_max` 1 N, dt 2 ms, 1400 steps.

| Run | Fingers | mu | Grip force per finger | Lift 40 mm | ms/step free / hold / lift |
|---|---|---|---|---|---|
| `one_hold` | thumb compliant, index rigid | 0.8 | 1.12 N | held (39.96 mm) | 44 / 68 / 144 |
| `one_slip` | same | 0.05 | 1.09 N | slipped (block stays down) | 38 / 63 / 155 |
| `two_hold` | both compliant | 0.8 | 1.01 N, 1.01 N | held (39.92 mm) | 41 / 204 / 213 |
| `rigid_ok` | both rigid, 0.05 mm past contact | 0.8 | not measurable | held | 12 / 18 / 33 |
| `rigid_3mm` | both rigid, 3 mm past contact | 0.8 | not measurable | held | 12 / 32 / 60 |

- Tracking error when free: 0.056 mm (thumb), 0.036 mm (index). That is the gravity sag at K = 1000 N/m.
- No capped steps, no solver warnings in any run.
- The rigid 3 mm run did not jam here: the free block escaped by turning between the fingers. This test does not
  reproduce the jam that rigid over-closure causes on a constrained object.

## Jenga poke-and-pull without pads (`fem_spring/jenga_fc/`, run `fc11`)

Five compliant links on the pulling hand: thumb tip capped at 2.5 N (pressing down), index and middle middle phalanges
at 0.8 N each and their tips at 0.3 N each (pushing up); `K = F_max / 1.5 mm` per link. IK commanded the thumb 2 mm
into the top face and the supporting fingers 0.5 mm into the bottom face.

- Block pulled out 159.5 mm and carried to the release point; rest of the tower drifts 1.7 mm, no block falls.
- Measured forces while pulling: thumb 1.3 N (max 2.0), index phalanx 0.71 N, middle phalanx 0.50 N, tips 0.23 to 0.27 N.
- Cost: 110 ms/step mean (the all-rigid run of a similar motion: 53 to 73 ms/step).

What it took, so you do not repeat it:

- **Every link that touches the object must be compliant, or exactly calibrated.** With only the thumb compliant, the
  rigid supporting fingers either lifted the block into the layer above (tower collapsed) or did not touch it (thumb
  slid off, block stayed). With the fingertips compliant but the middle phalanges rigid, the phalanges carried the
  block and the tower collapsed again. Check `read_run` forces: a compliant link that reads only its own weight is not
  the one in contact.
- **Balance the caps.** Sum of the caps pushing one way must stay below the caps (plus weight) pushing the other way,
  or the object is driven into whatever is next to it. Here: 2.2 N up against 2.5 N + 0.72 N down.
- **Command the supporting links slightly into the object** (0.5 mm) so contact does not depend on calibration.
- Per-finger values: `K` and `F_max` accept dicts, e.g. `F_max={"right_thumb": 2.5, "right_index_MP": 0.8}`.

## Four blocks, both hands (`fem_spring/jenga_fc4/`, run `fourc`)

Same recipe on both hands, 10 compliant links, 120 springs: per hand thumb tip 2.5 N, index and middle middle phalanges
0.8 N, index tip 1.0 N (it also pokes; 0.3 N would be too weak), middle tip 0.3 N. Layers 8, 6, 10, 4, hands alternating.

- All four blocks out 158 to 159 mm, tower standing, drift 1.26 mm at the end, no block falls. 129 ms/step, 41690 steps.
- Forces: thumb 1.4 to 1.65 N while pulling (max 2.6), poking index tip 0.39 to 0.48 N, never at its cap.
- With the pulled blocks only 0.3 mm thinner (instead of 1 mm) the pull of layer 10 failed in 2 of 3 runs (thumb lost
  its grip after 10 to 18 mm; thumb force peaked at 2.8 to 2.9 N); the other three pulls worked every time and the tower
  stood (drift 3.8 to 6.1 mm). A higher thumb cap with matching supporting caps is the untested fix.
- Release: the hand opens and the block falls from about 10 cm; carry it at least 18 cm from the tower (`--carry-y -18`)
  or the first blocks end leaning on the tower's foot.
- A finger that pokes with its tip and supports with the same tip needs a cap that serves both; keep the sum of the
  upward caps (2.9 N here) below the thumb cap plus the block's weight (3.2 N).

## Known limits

- **The cap is per link axis, not on the force magnitude.** Pushing along a direction between two axes can reach
  1.41 `F_max` (1.12 measured above), all three 1.73 `F_max`.
- **Shape error.** The link meshes are not watertight (15 to 45 parts, inner structure), and no tetrahedraliser is
  installed, so the body is the link's outer envelope sampled by rays from its axis (32 around, every 1.5 mm).
  Surface vertices lie on the real surface. Measured on thumb and index tips: the new surface stands off the real
  one by 0.03 mm median, 0.17 to 0.19 mm at the 90th percentile, 0.8 mm at worst; real vertices stick out of the body
  by 0.08 to 0.09 mm median, 0.43 to 0.53 mm at the 90th percentile, 1.2 to 1.7 mm at worst (thin rims). The open
  joint end is closed with the convex hull. Recalibrate contact heights if your task depends on 0.1 mm.
- **Torque is capped too**, at roughly `F_max` times 7 mm. A contact far off the link axis can turn the link.
- **Cost.** A compliant link is 650 to 750 vertices and 1700 to 2000 tets. Free motion costs about 3 times a rigid
  hand in this small scene; contact phases show bursts of Newton iterations (worst seen 280 ms/step).
- **Disk.** `build` writes the reduced hand keyframes again (about 240 MB per hand for a 3165-frame asset).
- **Links are straight pieces.** The envelope assumes the link's principal axis lies inside it; fine for the distal
  and middle phalanges, untested for the palm and the thumb metacarpal.
- **Initial gaps** still apply: the link body is a free body, keep 0.3 mm or more to every other surface at t = 0.
- **Renderers** that replay the robot from `joint_q` draw the commanded fingertip. Draw `<body>_surface.obj` at
  `link_pose` to show the simulated one.
