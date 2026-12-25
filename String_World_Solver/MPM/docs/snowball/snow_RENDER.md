# Rendering a snowball run

What `run_snowball.py` writes, what is in each file, and how to turn it
into pictures — with the repo's renderer or your own. Numbers in square
brackets are those of the delivered run, `outputs/snowball_pat_v11_192`
(192³ grid, `--per-cell 3`, 570,387 particles, 1977 frames; its video is
`snowball_close.mp4` in that folder).

## 1. What a run directory holds

`uv run python run_snowball.py --out outputs/snowball` writes, per saved
frame `f` (every frame unless `--save-every N`; 30 frames per simulated
second):

| file | what | format |
|------|------|--------|
| `sim_0000000123.ply` | every snow particle's position | binary little-endian PLY, `element vertex N`, three `float` properties x y z, nothing else; frame number zero-padded to 10 digits [6.8 MB per frame] |
| `hand_000123.npz` | the hands' collider spheres, the robot's joint vector and the particles' plastic state at that frame | numpy archive, keys below; frame number padded to 6 digits [2.4 MB] |

and once, at the end:

| file | what |
|------|------|
| `log.npz` | per-frame diagnostics and the handful mask: `ball` (bool, one entry per particle: the handful, i.e. the largest bonded fragment of the snow more than 3 cm above the mound's peak at the first frame after the pick phases [115,302 particles]), `phase` (str per frame), `centroid` (F×3, all-snow centroid, domain m), `lifted` (share of the snow more than 3 cm above the mound's peak: domain z > 0.25), `low` (lowest hand mesh point above the table, cm), `gap` (closest hand-hand distance, cm), `jp` (mean Jp), `n_drift` (particle count), `contact_frame` (first snow-hand contact [146]), `hold` (one dict per phase end — snow volume in the hands, share kept, particles touching each hand part; an object array, so `allow_pickle=True`) |
| `motion.npz` | the joint trajectory the run replayed: `joint_q` (F×56), `fps` (30), `phase` (str per frame), `rows` (F×59, the planner's per-frame targets; `snow_plan.py --prefix-motion` reuses the leading frames whose rows match). `snow_plan.py` writes the same file with one more key, `scene` (a dict of the drift parts and gesture parameters, object array); either file is what `--motion` takes |
| `checkpoint_<PHASE>.npz` | with `--checkpoint-after PHASE ...`, after the last frame of each named phase: the particle state (`x`, `v`, `F`, `C`, `F_trial`, `jp`), the solver clock, the motion prefix, the hands' previous sphere centres, the handful masks and the logs so far. `--resume CKPT` continues at the next frame with a motion that shares every frame up to the checkpoint, and writes only the frames from there on [frames 0–947 of the delivered run are symlinks into the prefix run's folder] |
| `hold.npz` | with `--stop-after PHASE`, in place of `log.npz` and `motion.npz`: the per-phase `hold` log, the reference handful `grab0` and the frame it `stopped` at |
| `triview.mp4`, `triview_*.mp4`, `triview_png/`, `triview_cache/`, `coupling.mp4` | outputs of the two renderers (§6); `--out` names the video otherwise [`snowball_close.mp4`] |

`hand_000123.npz` keys:

| key | shape | meaning |
|-----|-------|---------|
| `centers` | (2168, 3) | sphere centres, **domain metres** (§2). The left hand's spheres come first (1068 at the default 1.6 cm spacing), then the right hand's (1100) |
| `radii` | (2168,) | sphere radii, domain metres (0.0015–0.0096) |
| `sticky` | (2168,) bool | per-sphere glue flag; all false in the snow demo (the ball is held by contact, not glue) |
| `joint_q` | (56,) | the whole bench's joint vector at this frame: both YAM arms and both Sharpa hands, in `robot_scene.YamSharpaBench` order (= `motion.npz["joint_q"][f]`) |
| `map_offset`, `map_scale` | (3,), () | the rig → domain map (§2) |
| `jp` | (N,) float32 | each particle's plastic volume ratio Jp, kept in [0.05, 20]: 1 = loose powder, smaller = compacted [the ball ends near 0.06], larger = plastically stretched, loosened grains. The material hardens by exp(10 (1 − Jp)), clamped at `--hardening-max` (10× for the `stomakhin` model the hold gesture uses, 30× for `box`); the demo's gates call a particle "hardened" below 0.85 (≥ 4.5×) |

Pair a PLY with the NPZ of the same frame number; both are written in the
same step, after the frame's substeps. The `jp` array is in the PLY's
particle order, and so is `log.npz["ball"]`.

## 2. Coordinate frames

The MPM domain is the unit cube, grid `--n-grid`³ (128 by default, cells
of 7.8 mm; 192 for the delivered run, 5.2 mm; 64 or 128 for the README's
quick check). The table top is the plane z = `--table-z` = 0.10 (domain).
The drift stands on it.

The robots live in the **rig frame** (Z up, table top at z = 0, the two
arm bases at x = ±26.67 cm, y = 0, the pick point — where the planner
aims the hands' cups — at (0, 36) cm, the mound's peak at about (0, 38)).
The bench, the planner and the renderers all work in rig **centimetres**
(the URDF is loaded at scale 100); the map to the domain is written in
metres and is a translation (scale 1):

    p_domain = p_rig_m * map_scale + map_offset        # map_offset = (0.5, 0.14, 0.10)
    p_rig_cm = (p_domain - map_offset) / map_scale * 100
    r_rig_cm = r_domain / map_scale * 100               # lengths (sphere radii): no offset

so rig (0, 36, 0) cm — the pick point on the table — is domain
(0.5, 0.5, 0.1). `to_cm` in `render_triview.load_snow_run` is the second
line; every `hand_*.npz` carries `map_offset` and `map_scale`.

## 3. The snow

Positions are in the PLY, Jp in the NPZ of the same frame. A minimal
loader:

```python
import numpy as np, re

def read_ply(path):
    with open(path, "rb") as f:
        h = b""
        while not h.endswith(b"end_header\n"):
            h += f.readline()
        n = int(re.search(rb"element vertex (\d+)", h).group(1))
        return np.fromfile(f, dtype=np.float32, count=n * 3).reshape(n, 3)

f = 300
x = read_ply(f"outputs/snowball/sim_{f:010d}.ply")          # (N, 3) domain m
h = np.load(f"outputs/snowball/hand_{f:06d}.npz")
jp = h["jp"]                                                 # (N,)
x_cm = (x - h["map_offset"]) / h["map_scale"] * 100.0        # rig cm
ball = np.load("outputs/snowball/log.npz")["ball"]           # (N,) bool
```

Colouring: Jp is the physically meaningful channel (loose vs packed
snow). `viz_coupling.py` maps it with `Blues_r` over 0.4–1.0. For a
white-snow look use one colour and let the surface reconstruction carry
the shape (§5); if you want the ball to stand out, `ball` picks its
particles (a particle identity, not a shape: at the end it also covers
the snow the hands shed at the pick spot and strays on the hands).

Particle spacing is `dx / --per-cell` (`--per-cell` particles per cell
along each axis, 2 by default: 3.9 mm at 128³, 7.8 mm at 64³; the
delivered run's 192³ with `--per-cell 3` gives 1.7 mm and 570k particles
for the 2.98 L mound); the snow is loose powder, so a raw particle splat
looks like sand. Reconstruct a surface (§5) for anything beyond a
diagnostic view.

## 4. The hands and arms

Two ways to draw them.

**As the robot** (what the videos show): pose the bench with the frame's
`joint_q` and draw its link meshes.

```python
from robot_scene import YamSharpaBench
bench = YamSharpaBench(device="cpu", with_table=False)
bench.joint_q[:] = h["joint_q"]
bench._fk()                 # bench.state now holds every link's world transform
```

`render_triview.py` hands `bench.state` to Newton's `ViewerGL`
(`viewer.set_model(bench.model)`, `viewer.log_state(bench.state)`), which
draws every link mesh in the per-link palette. For another renderer,
take the link transforms that `bench._fk()` returns (`body_q`, one
7-vector per body: position in rig cm + quaternion in x y z w order) and
the meshes from the bench's model, or use `yam_kin.ArmKin.fk(q)` per arm,
which returns rotation matrices `fk.R[b]` and positions `fk.p[b]` per
link in rig cm.

**As the colliders** (what the snow actually feels): the spheres in
`centers` / `radii`. They are the mesh-fitted boundary of
`hand_boundary.py`: every hand link sampled on its render mesh at
`--spacing` cm (1.6), each sample a sphere tangent to the surface, plus a
solid fill inward, about 1100 spheres per hand. To know which link a
sphere belongs to, build the same boundary and read its per-sphere body
index:

```python
from snow_plan import SnowPlanner
pl = SnowPlanner(bench, spacing_cm=1.6, verbose=False)
hb_l, hb_r = pl.hb["l"], pl.hb["r"]           # sphere order in the NPZ: all of hb_l, then all of hb_r
names = ([pl.kin["l"].names[b] for b in hb_l.body]
         + [pl.kin["r"].names[b] for b in hb_r.body])   # e.g. "index_DP", "palm", "thumb_MP"
```

Drawing the spheres is the honest picture of the contact
(`viz_coupling.py` does, §6); the link meshes are the pretty one. The two
agree to ~1 cm (worst uncovered mesh vertex 1.3 cm, worst protrusion
0.9 cm; `hand_boundary.py` prints both).

## 5. The snow surface

`render_triview.py --snow` builds one white surface per frame from all
particles (`load_snow_run`):

1. **Particle spacing** `s` is estimated from the first frame's bounding
   box (`(box · π/6 / N)^(1/3)`) and printed [0.32 cm: the lattice is
   jittered and the mound is no half-ellipsoid, so this is coarser than
   the nominal 1.7 mm].
2. **Density field**: particles are splatted on a voxel grid of
   `--voxel` cm, smoothed with a Gaussian of `--sigma` voxels, and the
   iso-level is `--iso-frac × (voxel / s)³`, i.e. at 0.5 half the
   density of a filled region. The defaults (0.20, 0.9, 0.5) are the
   bread's; the delivered run used `--voxel 0.15 --sigma 1.0 --iso-frac 0.5`
   [iso level 0.05].
3. **The base**: particles below z = −0.2 cm are dropped, then every
   particle within `3 · sigma · voxel + 1` cm of the table plane
   [1.45 cm] is mirrored across it before splatting. Without this the
   blurred surface lifts off the table and a drift on a white table
   reads as a floating ball; with it the surface meets the table flat
   (the mirrored half of the mesh lies inside the table box).
4. **Marching cubes** (`skimage.measure.marching_cubes`) gives vertices,
   faces and normals.
5. **Grain**: vertices are displaced along their normals by two octaves
   of value noise seeded in world space, so the grain does not swim on a
   resting drift: cells 0.6 / 0.25 cm and amplitude `--snow-grain` cm
   (0.10) by default; with `--snow-look`, cells 0.3 / 0.12 cm and
   ±0.05 cm, which glints like crystals.
6. **Material and light**: by default colour `SNOW_COL` = (0.93, 0.96,
   1.00), roughness 1 (the glossy bread shader made the same mesh look
   like plasticine) on the bread layout's black background. With
   `--snow-look` (the delivered video) the surface is (0.97, 0.98, 1.0),
   roughness 0.85, and the scene is lit like a snow field: sun (0.92,
   0.90, 0.86), sky ambient (0.50, 0.60, 0.86), ground ambient (0.30,
   0.33, 0.44), background (0.78, 0.81, 0.86), exposure `--look-exposure`
   (1.4), soft shadows (radius 5). Either way metallic 0, no backface
   culling.

Meshes are cached per frame in
`<run>/triview_cache/snow_v0.150_s1.00_i0.50/f0300.npz` (the folder
named after voxel / sigma / iso-frac, the frame zero-padded to four
digits; `v0`, `f0` = vertices in rig cm and faces, plus `stamp`; no
normals), keyed by the PLY's name, size and mtime (to the nanosecond),
the voxel / sigma / iso settings, the grain amplitude and cells,
`--snow-flakes` and `CACHE_VERSION` (3) [12.8 MB per frame, 25 GB (24 GiB)
for the run]. A second render with other cameras or captions reuses them and
takes a fraction of the time. Your own renderer can read those NPZs
directly instead of re-running marching cubes.

## 6. The repo's renderers

Three-view video: three cameras side by side (640×340 panels) under a
40 px title bar with the simulation clock (`frame / 30` s) and over a
34 px caption bar, 1920×414 in all, 30 fps = real time. The cameras are
`--cams FILE.json`, a list of exactly three `{name, pos, target, fov}`
(rig cm, fov in degrees), or without it the bread demo's `DEFAULT_CAMS`
(CAM2 over the shoulder, HEAD front-high, CAM1 low side). The delivered
video and its close-up were rendered with the two files in
`assets/snowball/`:

| file | FRONT | ABOVE | SIDE |
|---|---|---|---|
| `cams_hold_close.json` (the video) | (0, 80, 34) → (0, 36, 15), 38° | (0, 52, 70) → (0, 35, 14), 36° | (60, 42, 24) → (0, 35, 15), 38° |
| `cams_ball.json` (the close-up) | (2, 62, 16) → (−4, 27, 4), 30° | (−4, 42, 48) → (−4, 27, 3), 30° | (42, 32, 14) → (−4, 27, 4), 30° |

FRONT stands at +y looking toward −y, so +x is on the viewer's left;
SIDE stands at +x, so the snow bed (+y) is on the viewer's right.

The delivered run's renders (`EGL_DEVICE` selects the GPU for the
headless GL context; 0 on a single-GPU machine, the renderer's default):

    R=outputs/snowball_pat_v11_192
    CAP='IK-planned scoop, lift, hand-over, cover, presses; the lump is clamped round on the snow bed (both axes, capped), lifted and set on the bare table.  Snow: Stomakhin elastoplastic with hardening and sintering.  YAM arms: planned trajectory replay.'

    # the video: every frame of the folder
    uv run python render_triview.py $R --out $R/snowball_close.mp4 --cams assets/snowball/cams_hold_close.json \
        --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --caption "$CAP"
    # stills: the composite and one PNG per camera into --png-dir
    uv run python render_triview.py $R --frames 141,305,485,629,743,941,1061,1181,1310,1391,1526,1655,1694,1754,1784,1976 \
        --png-dir $R/png_look --cams assets/snowball/cams_hold_close.json \
        --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --caption "$CAP"
    # the ball close-up, frames 1600-1976 from the low cameras: the renderer draws
    # every frame of the folder it is given, so make a folder with only those frames
    # (symlinks; --copy copies)
    uv run python tools/subset_run.py $R $R/ball_clip 1600 1976
    CAP2='The finished snowball: the palms keep their last clamp, lift it out of the bed, carry it 10 cm and set it on the bare table.  Snow: Stomakhin elastoplastic solid with compaction hardening and sintering.  YAM arms: planned joint-space trajectory replay.'
    uv run python render_triview.py $R/ball_clip --out $R/snowball_ball_closeup.mp4 --cams assets/snowball/cams_ball.json \
        --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --caption "$CAP2"

Start with a two-frame test (`--frames 1000,1976 --png-dir test_png` and
the other flags). The first pass over the 1977 frames took about 31 min on
an RTX 3090 Ti, almost all of it surface reconstruction; a pass from the
cache is a fraction of that. Useful flags:

| flag | effect |
|------|--------|
| `--out V.mp4` | the video (default `<run>/triview.mp4`); `--isolated` adds one 1280×680 stand-alone video per camera, `<stem>_<NAME>.mp4` |
| `--frames 141,305` | stills only, no video: `triview_0141.png` composite and `<CAM>_0141.png` per camera (frame numbers zero-padded to four digits) under `--png-dir` (default `<run>/triview_png/`); a comma list, no ranges |
| `--cams FILE.json` | the three cameras (above) |
| `--voxel`, `--sigma`, `--iso-frac` | surface reconstruction (§5); a change starts a new cache folder |
| `--snow-look`, `--look-exposure`, `--snow-grain` | the snow-field lighting and the grain (§5) |
| `--snow-points R`, `--snow-flakes`, `--snow-alpha A` | particles as lit spheres of radius R cm instead of the surface; `--snow-flakes` draws only the scattered grains as spheres and the rest as the surface, translucent with `--snow-alpha` |
| `--motion assets/snowball/motion.npz` | robot-only preview of a planned trajectory, no particles (the run directory is then only the output folder; run it on the plan before a simulation that takes about two hours at 192³) |
| `--panel W H`, `--iso-size W H`, `--ss 2`, `--fps` | resolutions (same aspect for both), supersampling, playback rate (30 = real time) |
| `--case-id`, `--title`, `--right-text`, `--caption` | the text bar (defaults "05", "YAM + SHARPA", "IK-planned motion \| Stomakhin snow, 570k particles", a stock caption); `--no-labels` drops the camera tag on the stand-alone videos |
| `--no-shadows`, `--shadow-extents` | shadow map |

The caption is one line of 13 px text; whatever runs past the right edge
of the 1920 px canvas is cut off (about 290 characters of prose).

Quick particle video (matplotlib, Jp-coloured, with the hand spheres;
writes `<run>/coupling.mp4` or `--out`):

    uv run python viz_coupling.py outputs/snowball --stride 3 --elev 22 --azim -65

Hand poses alone (mesh points of both hands in three views at the end of
plunge, scoop, lift, cupped, clasped, press1 and lower, no physics):
`uv run python snow_plan.py --pose-png outputs/snowball/pose.png`.

Extracting stills from a finished video without ffmpeg (`imageio-ffmpeg`
brings its own):

```python
import imageio.v3 as iio
for i, fr in enumerate(iio.imiter("outputs/snowball_pat_v11_192/snowball_close.mp4")):
    if i in (141, 1310, 1976):
        iio.imwrite(f"still_{i}.png", fr)
```

## 7. Gotchas

- The PLY has positions only. Jp, the handful mask and everything else
  per particle come from the NPZ of the same frame and from `log.npz`;
  they share the particle order.
- `--save-every N` thins both the PLYs and the NPZs; the renderer pairs
  files by frame number and skips frames that lack either. A resumed run
  (`--resume`) writes only the frames after its checkpoint: link or copy
  the prefix run's earlier frames into its folder for a complete run.
- Sphere centres are in domain metres; the robot's `joint_q` poses the
  bench in rig centimetres. Convert one or the other (§2) before drawing
  both.
- The hand NPZ's `centers` are the spheres at the frame's pose
  `joint_q[f]`, from which they advance with their finite-difference
  velocity during the frame's substeps; the PLY is the particles after
  those substeps.
- `log.npz["hold"]`, `hold.npz["hold"]`, `checkpoint_*.npz["hold_log"]` and
  the planner's `motion.npz["scene"]` are object arrays and need
  `np.load(..., allow_pickle=True)`; nothing else does.
- A coarser run (64³, or `--per-cell 2`) has larger particles and a
  coarser surface for the same voxel; raise `--voxel` (0.3–0.4) if the
  reconstruction looks holey. 0.15 suits the 1.7 mm spacing of the
  delivered run.
- The surface cache is keyed on each PLY's mtime to the nanosecond: a
  copy of the run made with plain `cp` or Python's `zipfile` misses the
  cache and the renderer rebuilds it (nothing breaks); `cp -p` or
  `rsync -t` keeps it.
- Bump `CACHE_VERSION` in `render_triview.py` whenever the surface recipe
  changes, or stale meshes will be reused.
