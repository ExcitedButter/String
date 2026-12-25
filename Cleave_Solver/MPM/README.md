# mpm-sim — bread tearing and snowball making with the YAM + Sharpa bench

A Material Point Method solver written in [NVIDIA Warp](https://nvidia.github.io/warp/),
coupled to a [Newton](https://github.com/newton-physics/newton)-simulated dual-arm
bench (two YAM arms with Sharpa hands). Two demos run on it. In the first,
both hands pinch-grasp a loaf of bread at its ends, lift it off the table and
pull until it tears; the loaf is a CD-MPM phase-field fracture solid. In the
second, the hands scoop a palmful of powder snow out of a drift, pack it
between the palms, round it on the snow bed and set the finished snowball on
the bare table; the snow is the Stomakhin elastoplastic model with compaction
hardening and sintering. In both, the hands drive the material as moving
boundary conditions. A third, robot-free demo pours water from a test tube
into a container of water: a weakly compressible water material and moving
thin-walled rigid colliders.

This repository ships

- the bread demo, `run_tear.py`, with the keyframe trajectory and the parameters of
  the reference run (`tear_fiber_hi8x_v2`: 384³ grid, 903k particles);
- the snowball demo, `run_snowball.py`, with the planned trajectory it replays
  and the cameras of its reference run in `assets/snowball/` (192³ grid,
  570k particles, 1977 frames);
- the three-view renderer, `render_triview.py`, that produces the case videos,
  and the render helpers in `tools/` (`subset_run.py`, `contact_sheet.py`);
- the kinematics / IK tools: `yam_kin.py` (numpy FK + analytic Jacobians +
  bounded multi-start IK over arm and hand joints), `robot_scene.py` (the
  Newton bench, trajectories, end-effector tracker), `pose_studio.py`
  (interactive keyframe authoring) and `snow_plan.py` (the IK planner of the
  snowball gesture);
- `hand_boundary.py`, the collider spheres fitted to the Sharpa link meshes
  that the snow feels;
- the water demo: the `pour` scene of `run_mpm.py`, the water material in
  `mpm_utils.py`, `rigid_shell.py` (the container and test-tube colliders)
  and its renderer `render_pour.py`;
- the validation gates (`check_contact.py`, `check_ik_clearance.py`,
  `check_cdmpm_ref.py`, `check_snow.py`, `check_water.py`) and the design
  documents in `docs/bread_tear/` and `docs/snowball/`.

For the method itself, see the [MPM course notes](https://www.math.ucla.edu/~cffjiang/research/mpmcourse/mpmcourse.pdf),
Wolper et al., *CD-MPM* (SIGGRAPH 2019) for the fracture model and
Stomakhin et al., *A Material Point Method for Snow Simulation* (SIGGRAPH
2013) for the snow.

## Prerequisites

- Linux, an NVIDIA GPU with a recent driver. The bread reference run (384³)
  took about an hour on an RTX 4090 and fits its 24 GB; a 128³ run takes
  about three minutes, 64³ about twenty seconds. The snowball reference run
  (192³, `--per-cell 3`, 570k particles) took about 2 h on an RTX 3090 Ti and
  writes about 18 GB; its high-resolution variant (`--per-cell 6`, 4.6M
  particles) took 6.2 h, used about 19 GB of GPU memory and wrote 147 GB.
  Rendering the snowball video adds a 25 GB (24 GiB) surface cache. The
  water pour (144³, 343k particles, 108 frames) takes about 2 min on the
  3090 Ti and writes 428 MB; its gates (`check_water.py`) about 4 min; the
  high-resolution pour (288³, 2.75M particles) about 35 min and 3.4 GB.
- Python >= 3.10.
- Headless OpenGL (EGL) for the renderers.

Verified with Python 3.12, Warp 1.16.0, PyTorch 2.13.0+cu130 and Newton 1.5.1
on Ubuntu 24.04 (RTX 4090 and RTX 5090). The snowball reference run and its
renders were made on an RTX 3090 Ti (Warp 1.16.0, CUDA toolkit 12.9, CUDA
driver 13.4 / NVIDIA driver 615.71).

## Installation

With [uv](https://docs.astral.sh/uv/) (recommended):
```
uv sync
```
This creates `.venv` with the versions pinned in `uv.lock` (`torch-backend =
"auto"` in `pyproject.toml` picks the CUDA wheel matching your driver). Run
everything with `uv run <command>`.

With plain pip, install the packages listed under `dependencies` in
`pyproject.toml` (Newton is pinned to 1.5.1: `render_triview.py` patches its
viewer's shaders and `roborender_sim/` builds on its 1.5 API; `trimesh` is
what Newton's URDF loader needs for the meshes; `rtree` is new with the
snowball demo, trimesh's spatial queries in `hand_boundary.py` need it).

## The bread demo

`run_tear.py` replays a recorded dual-arm keyframe trajectory on the Newton
bench, samples a capsule loaf on the table, and steps the MPM with the hands'
collider spheres as contact boundary conditions (`coupling.py`). The reference
run:

```
uv run python run_tear.py --traj-file calib/tear_keyframes.npz \
    --loaf-y 0.300 --loaf-r 0.048 --loaf-hl 0.13 --settle-s 1.5 \
    --n-grid 384 --dt 3.5e-5 --psi-cr 700 --damage-eta 0.02 \
    --out outputs/tear_fiber_hi8x_v2
```

- `calib/tear_keyframes.npz` is the trajectory the reference run used
  (authored with `pose_studio.py`, see below): four keyframes per arm —
  approach, pinch, lift, pull apart — with a grip flag per hand and keyframe
  that engages the hand/bread glue on replay. Interpolated at 30 Hz with
  `--settle-s 1.5` they give the run's 335 frames (1.5 s settle, 8.7 s
  motion, 1 s hold).
- `--loaf-y/-r/-hl`: the capsule loaf, in metres in the rig frame (Z up,
  table top at z = 0): centre 0.30 m in front of the robots, radius 4.8 cm,
  cylindrical half-length 13 cm. `--settle-s`: gravity settling before the
  trajectory starts.
- `--n-grid 384 --dt 3.5e-5`: 903k particles, 952 substeps per frame. Drop
  `--n-grid` to 128 (and omit `--dt`, it is then chosen from the CFL
  condition) for a few-minute run; 64 runs in under a minute.
- `--psi-cr`, `--damage-eta`: the tensile-energy threshold and the damage
  relaxation time of the fracture model. The material defaults are the
  CD-MPM paper's bread (E = 160 kPa, ν = 0.4, ρ = 250 kg/m³, pure PIC,
  softening scale α from the paper's recipe); `--help` documents every
  parameter, `docs/bread_tear/MATERIAL.md` the model.

The run writes `sim_<frame>.ply` (particle positions), `hand_<frame>.npz`
(collider spheres), `damage.npz` and `log.npz` into `--out` (20 MB at 64³,
about 8 GB at 384³), and ends with the V3 verdict table (exactly two
fragments, each carried by its hand, no pre-contact motion, no table or hand
interpenetration). The exit code is 0 only on a full pass.

Without `--traj-file`, `run_tear.py` runs its built-in scripted grasp on a
smaller default loaf (half-length 10.8 cm, radius 3.2 cm, 255 frames) — the
scene the V2/V3 gates use — so pass the keyframes and the loaf flags above
for the recorded demo.

## Rendering

The three-view case video — CAM2 (over the shoulder), HEAD (front, high) and
CAM1 (low, from the side) under a title bar with the simulation clock, black
background, white table, the robot in the viewer's per-link colours and the
bread as a crust/crumb surface reconstructed from the particles:

```
uv run python render_triview.py outputs/tear_fiber_hi8x_v2 --isolated
```

writes `triview.mp4` (the 1920×414 composite) and, with `--isolated`, one
stand-alone 1280×680 video per camera (`triview_CAM2.mp4`, `triview_HEAD.mp4`,
`triview_CAM1.mp4`) into the run directory; about two minutes for 335 frames.
`--frames 10,190,334` renders stills instead of a video (camera checks; into
`<run>/triview_png/` or `--png-dir <dir>`), `--cams <json>` overrides the
three cameras, `--title/--case-id/--caption` the labels. The reconstructed
bread surfaces are cached under `<run>/triview_cache/` (a few GB per run,
safe to delete), so a second pass with other cameras takes seconds.

Quick previews: `uv run python viz_coupling.py <run>` (matplotlib particle
video, `<run>/coupling.mp4`) and `EGL_DEVICE=0 uv run python render_mesh.py
<run> --cam-pos 0 130 50 --cam-target 0 30 8` (one camera, robot meshes +
bread surface, `<run>/mesh_render.mp4`; its surface reconstruction is sized
for 128³ and finer runs — add `--iso-frac 0.2` for a 64³ run).

Headless GL: the renderers open an off-screen EGL context through pyglet.
`EGL_DEVICE` selects the EGL device; `render_triview.py` defaults it to 0,
`render_mesh.py` to 1 (set `EGL_DEVICE=0` on a single-GPU machine). If EGL
picks a non-NVIDIA driver, point `__EGL_VENDOR_LIBRARY_FILENAMES` at the
NVIDIA vendor file (usually `/usr/share/glvnd/egl_vendor.d/10_nvidia.json`).

## Kinematics and IK

- `yam_kin.py` — `ArmKin(bench, side)` lifts one arm + hand (6 + 22 joints,
  43 links) out of the Newton model into numpy: forward kinematics in
  ~0.3 ms, analytic Jacobians for points and directions on any link, and a
  bounded, multi-start least-squares IK over any subset of the joints with
  `Point`, `Axis`, `Above` (half-space hinge) and `Posture` terms and joint
  ties. `Proxies` fits covering spheres to the link meshes for clearance
  checks; `exact_gap` / `exact_table` use the meshes themselves. Units are the
  rig's: centimetres, Z up, table at z = 0. The module docstring has the API;
  `uv run python yam_kin.py` runs the self-test (numpy FK vs Newton FK,
  Jacobians vs finite differences, the hand mirror map).
- `robot_scene.py` — `YamSharpaBench` (the two arms from
  `assets/yam_sharpa/*.urdf` via `roborender_sim/`), `EETracker` (damped
  least-squares end-effector tracking through `newton.eval_fk`), the scripted
  and keyframe trajectories, and the collider-sphere bookkeeping the demo uses.
- `pose_studio.py` — author keyframes interactively in a Newton ViewerGL
  window (needs a display): drag each hand with a 3D gizmo and the arm follows
  by live IK, or pose joints and finger curl with sliders; a grip flag per
  keyframe marks where the hand holds the bread; Play previews the
  interpolated trajectory; Save writes `outputs/keyframes.npz` (`--out`;
  `--load <npz>` resumes from a file), which `run_tear.py --traj-file`
  replays. `check_ik_clearance.py` replays the scripted tear trajectory
  kinematically and checks table clearance, hand separation and IK error
  (the V2 gate).

## Validation gates

The first three print a PASS/FAIL table and exit 0 only on a full pass
(their preview videos go to `outputs/check_contact/`, `outputs/check_ik/`;
`--no-video` skips them):

```
uv run python check_contact.py        # V1: contact BC on a soft block (one sphere, no robot)
uv run python check_ik_clearance.py   # V2: scripted trajectory feasibility / clearance
uv run python run_tear.py             # V3: the coupled demo on the scripted grasp (128³, ~3 min)
uv run python check_cdmpm_ref.py      # material kernels vs a NumPy transcription of ZIRAN
```

`check_cdmpm_ref.py` takes no arguments and prints the relative errors of
the Warp kernels against a NumPy transcription of ZIRAN's NeoHookeanBorden
energy and phase-field law (the official code,
https://github.com/penn-graphics-research/ziran2019, is only needed to
re-read that transcription; `docs/bread_tear/CDMPM_VERIFICATION.md` has the
element-by-element correspondence). `docs/bread_tear/` has the design (`DESIGN.md`), the contact
model (`CONTACT_BC.md`), the trajectory (`TRAJECTORY.md`), the material
(`MATERIAL.md`, `CDMPM_VERIFICATION.md`) and the demo write-up
(`TEAR_DEMO.md`).

## The snowball demo

`run_snowball.py` is the second task on the same bench. A powder drift lies
between the robots: a palmful mound, 9 × 16 cm and 11 cm tall on a 1.2 cm
apron, with a ridge, a hummock and a back mound moved off the hands' path
(the `mound` drift, 2.98 L; 570,387 particles at 192³ with `--per-cell 3`).
The two hands plunge into it with facing palms, turn up into a cup under the
mound and lift the handful on the palms (first snow contact at frame 146,
4.9 s). Four squeeze and ease cycles follow. The pair then turns and rolls
the lower palm up; the upper hand becomes a wall, rolls over the lump as a
cover and presses it in three twist and press cycles. The hands lower, open
and tip the lump out onto the snow bed, and the rounding begins: a clamp
across y (the left palm against the right hand's hanging fingers), a clamp
across x (upright palms), a cap from above, then the same three again,
tighter. The palms keep the last clamp, lift the ball out of the bed, carry
it 10 cm toward the robots and set it down. A last cap from above, and the
hands withdraw. The motion is 1977 frames at 30 fps, 65.9 s, in 77 named
phases (`motion.npz["phase"]`, one name per frame), grouped:

| phases | frames | time (s) | what happens |
|---|---|---|---|
| `settle`, `via`, `stage` | 0-110 | 0.0-3.7 | the drift settles; the hands approach and stage over it |
| `plunge`, `scoop`, `lift`, `cupped` | 111-305 | 3.7-10.2 | plunge (first contact at frame 146), pinch-scoop, lift; the handful cupped between the palms |
| `squeezeR1` ... `easeR4` | 306-485 | 10.2-16.2 | four squeeze / ease cycles |
| `turn`, `roll65` ... `roll85` | 486-581 | 16.2-19.4 | turn, roll the lower palm up |
| `wall`, `settle_wall`, `over15` ... `cover90` | 582-743 | 19.4-24.8 | the upper hand becomes a wall, then rolls over the lump as a cover |
| `clasped`, `twist1` ... `press3`, `settle2` | 744-947 | 24.8-31.6 | three twist / press cycles; end of the pick |
| `lower`, `open`, `tip`, `part` | 948-1061 | 31.6-35.4 | lower, open, tip the lump out onto the snow bed, part the hands |
| `high_y` ... `rise_y`, `corner_x` ... `open_x`, `over_c` ... `up_c` | 1062-1418 | 35.4-47.3 | rounding 1: clamp across y, clamp across x, cap from above |
| `high_y2` ... `hold_x2` | 1419-1664 | 47.3-55.5 | rounding 2, tighter; the palms keep the last x clamp |
| `lift_p`, `carry_p`, `set_p`, `open_p`, `up_p` | 1665-1826 | 55.5-60.9 | lift the ball out of the bed, carry it 10 cm toward the robots, set it down, open, rise |
| `over_c2` ... `up_c2`, `withdraw`, `end` | 1827-1976 | 60.9-65.9 | a last cap from above, withdraw |

The snow is the Stomakhin et al. 2013 elastoplastic model (`material:
snow` in `mpm_utils.py`; `--snow-model stomakhin`, the default for the hold
gesture). Compaction lowers each particle's plastic volume ratio Jp (kept in
[0.05, 20]) and the material hardens by exp(ξ(1 − Jp)) with ξ = 10, capped at
10×. On top of the paper's model the critical stretch sinters: it stays at
`--theta-s-loose` (6e-4 in the reference run, a tensile strength of about
E × 6e-4 = 18 Pa) until the compaction 1 − Jp exceeds `--sinter-j0` (0.05,
i.e. until Jp drops below 0.95), then ramps to `--theta-s` (7.5e-3, the
paper's) over the next `--sinter-dj` (0.10) of compaction. Loose snow parts
from the handful and snow only nudged a few percent stays powder, while the
packed ball coheres. The other parameters: E 30 kPa, ν 0.1, ρ 300 kg/m³,
θc 6e-3 (well below the paper's 2.5e-2: with the small ν, loose powder then
compacts before it extrudes), APIC transfer. The hands are Coulomb friction 1.2 on
the pads and 0.3 on their smooth backs, the table 0.6. There is no glue: the
ball is held by the squeeze and carried by friction.

Three things are new under it:

- **Boundary generation**: `hand_boundary.py` fits the collider spheres to
  the Sharpa link meshes: every hand link is sampled on its render mesh
  (Poisson-disk at the 1.6 cm `--spacing`, exclusion radius 0.4 × spacing)
  and each sample gets a sphere tangent to the surface, offset inward and
  limited by the local mesh thickness, and more spheres are stacked inward
  to the far wall, so the union is a solid hand hugging the real geometry
  (1068 spheres on the left hand, 1100 on the right, about 700 of each on
  the surface) instead of the bread demo's one ball per body. `uv run python
  hand_boundary.py` prints the per-link sphere counts and coverage (worst
  uncovered vertex, worst protrusion) and writes overlays to
  `outputs/hand_boundary/`.
- **Contact**: `coupling.py::GroupedColliderBC` applies such a set with
  two-level box culling (hand, then link) using the same per-sphere contact
  model as the bread demo, and takes a friction coefficient per sphere: the
  247 and 264 spheres on the backs of the hands get 0.3, the rubber pads
  1.2.
- **IK for the hands**: `snow_plan.py` plans the gesture with
  `yam_kin.ArmKin`: per frame a bounded least-squares solve over the arm
  joints with a palm-surface point target, a palm-normal (face the other
  hand) and finger-direction term, hinge constraints keeping every
  extremal mesh vertex of every hand link above the table, and a posture
  term for continuity; the contact basin is found by multi-start.
  `hold_plan` is the pick, clasp and release; `--pat` appends the rounding
  sequence (`_pat_phases`). Run it alone for the P1-P5 kinematic checks
  (palm position and normal error per hand, lowest hand vertex above the
  table, arm-arm mesh gap, no vertex of one arm inside the other) and a
  `motion.npz` that `render_triview.py --motion` previews and
  `run_snowball.py --motion` replays.

### Running it

The reference run, in one stage:

```bash
uv run python run_snowball.py --gesture hold --n-grid 192 --per-cell 3 \
    --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 \
    --place-dx 0 --place-dy -0.10 --out outputs/snowball_192
```

- `--gesture hold` must be passed (the default is `roll`, an older gesture).
  It selects the `stomakhin` model, hand friction 1.2 with 0.3 on the backs
  and the `mound` drift. `--motion` replays the shipped trajectory; without
  it the script plans `hold_plan` inline, which has no rounding sequence.
- `--n-grid 192 --per-cell 3`: cells of 5.2 mm, three particles per cell
  per axis (27 per cell, 1.7 mm lattice), 570,387 particles. `--dt` is
  chosen from the CFL condition of the fully hardened snow unless given:
  4.89e-5 s, 682 substeps per frame.
- `--theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10` override the
  defaults (the stomakhin preset's 3e-4 and 0.2, the flag's 0.15), see
  above. `--place-dx 0 --place-dy -0.10` is the carry target the S3c gate
  judges: with `--motion` the hands' path is fixed, so these only tell the
  gate where the ball was planned to go (10 cm toward the robots).
- Cost: about 2 h on an RTX 3090 Ti, 3.3-3.8 s per frame for the 1977
  frames (the progress line's `s/f` is the cumulative mean since the start;
  after `--resume` it is meaningless, divide the `[done]` time by the frames
  computed instead). Output: about 18 GB of `sim_<frame>.ply` (particle
  positions, 6.8 MB) and `hand_<frame>.npz` (collider spheres, joint vector,
  Jp per particle, 2.4 MB), plus `log.npz` and a copy of the motion. It ends
  with the verdict table (S1-S6 and H1-H3, 15 lines) and exits 0 only on a
  full pass.

The delivered run was computed in two stages: frames 0-947 come from an
earlier run with the same leading motion, checkpointed after `settle2`
(`--checkpoint-after settle2`), and frames 948-1976 were resumed from that
checkpoint with the final motion (`--resume <ckpt>`). The command above is
its single-stage equivalent. `--resume` needs the same `--n-grid`,
`--per-cell`, `--seed` and `--mound-scale`, a motion whose joints equal the
checkpointed run's through the checkpoint frame (to 1e-9), the same phase
names through the frame after it and, for checkpoints written by the current
code, the same material and scene settings (the delivered checkpoint predates
that check: its run.log says "an older checkpoint: settings not verified");
the earlier frames stay in the first run's folder, so link them into the
resumed one before rendering. `--stop-after
PHASE` ends a run after that phase and judges only the H gates reached so far
(`cupped` checks the pick).

The high-resolution run, the same grid with twice as fine particle sampling
(six per cell per axis, 216 per cell) and 8× the particles:

```bash
uv run python run_snowball.py --gesture hold --n-grid 192 --per-cell 6 \
    --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 \
    --place-dx 0 --place-dy -0.10 --out outputs/snowball_192_pc6
```

Measured on the RTX 3090 Ti: 4,564,288 particles (0.87 mm apart), 6.2 h for
the 1977 frames (11.3 s per frame on average; 12.5 s before contact, 11.3 s
with the snow in the hands), about 19 GB of GPU memory, 147 GB of output
(55 MB per PLY, 18 MB per NPZ). At this density the fragment analysis
behind the gates (the handful, the H gates, S3) runs on a random 1-in-8
subsample of the particles: the bond radius is a fixed length, 2.2 × dx/2,
tuned at 27 particles per cell, and at 216 per cell every particle has
about 1200 neighbours within it. The drift sampler evaluates its noise
height field in chunks (about 280M lattice points at this density exceeded
the 24 GB GPU). Neither changes a `--per-cell 3` run: the subsample stride
is 1 there (the analysis runs on every particle), and the chunked evaluation
is pointwise, so it gives the same drift.

The high-resolution run passed all 15 gates too; the [gate table](#gates)
lists both runs side by side. The finer sampling changes the ball's shape
more than anything else: it comes out rounder, 5.5 × 5.6 × 6.7 cm (aspect
1.21 against 1.40 at the reference density), its centroid ends 3.9 cm from
the carry target (4.9 cm) and it rests on 1.6 cm of carried bed snow
(0.9 cm). The compaction and holding figures agree to within about a
percent: the handful is 922,239 particles, again 20.2 % of the snow, with a
median Jp of 0.069 (0.063), 97.6 % hardened (97.5 %), 98.7 % in one fragment
(98.5 %) and 838 cm³ held after the pick (836 cm³). The hand gates S5a and
S5b are identical because the motion is the same. Its video renders with the
same flags as the reference (the 0.87 mm spacing is finer than the 0.15 cm
voxel): the first pass took 57 min, the ball close-up 11 min, with a 22 GB
(21 GiB) cache; see [Rendering the snowball](#rendering-the-snowball).

A quick check at low resolution runs the same flags and motion on a coarser
grid:

```bash
uv run python run_snowball.py --gesture hold --n-grid 64 --per-cell 3 \
    --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 \
    --place-dx 0 --place-dy -0.10 --out outputs/snowball_64
```

(or `--n-grid 128`). The shipped motion's clamp spacings were tuned at 192³,
where the clamps bite harder than on a coarse grid, so a low-resolution run
checks that everything runs rather than the verdict. The 64³ check above
(21,149 particles, 227 substeps per frame) took 50 min on the RTX 3090 Ti
while sharing the GPU with another run; 13 of its 15 gate lines passed and
S3c and S3d failed (the lump stayed a 7 × 10 × 4 cm slab and was not
carried), so it exits 1.

### Gates

The run judges the snow gates S1-S6 at the end and the hold gates H1-H3 at
phase ends. Both 192³ runs passed all 15 lines (the reference run with
`--per-cell 3`, the high-resolution run with `--per-cell 6`):

| gate | criterion | reference | `--per-cell 6` | bound |
|---|---|---|---|---|
| S1a | median Jp of the handful at the last frame | 0.0629 | 0.0688 | <= 0.90 |
| S1b | share of the handful hardened >= 4.5× (Jp < 0.85) | 0.9750 | 0.9761 | >= 0.30 |
| S2 | share of the other snow lifted > 3 cm above the drift's peak with the handful | 0.0000 | 0.0000 | <= 0.03 |
| S3a | share of the handful in its largest bonded fragment at the end | 0.9854 | 0.9873 | >= 0.80 |
| S3b | bottom (2nd percentile) of that fragment above the table, m | 0.0093 | 0.0158 | in [-0.005, 0.045] |
| S3c | the ball's xy displacement since the lift vs the carry target, m | 0.0492 | 0.0392 | < 0.10 |
| S3d | aspect of the fragment's 2nd-98th percentile extents | 1.3963 | 1.2097 | <= 2.0 |
| S4 | share of all snow above the drift's peak + 3 cm at the end (on the withdrawn hands) | 0.0000 | 0.0000 | < 0.01 |
| S5a | lowest hand-mesh vertex above the table over all frames, cm | 0.0543 | 0.0543 | >= 0 |
| S5b | hand-hand mesh gap over all frames, cm | 0.1523 | 0.1523 | > 0 |
| S6 | drift centroid motion between the settle and first contact, m | 0.0001 | 0.0002 | < 0.001 |
| H1 | loose snow held free of the table when the pick ends (frame 275), cm³ | 836.4 | 838.4 | >= 150 |
| H2 | share of it still held at the end of `cupped` (frame 305) | 0.9969 | 0.9962 | >= 0.85 |
| H2b | snow-contact area of the smaller palm at `cupped`, cm² | 343.8 | 343.5 \* | >= 10 |
| H3 | minimum share held at every phase end after `cupped` and before `lower` | 0.9771 | 0.9774 | >= 0.80 |

\* H2b counts the particles touching the palm and turns the count into an
area with a per-particle footprint calibrated at 27 particles per cell. The
high-resolution run's log printed 2747.7 cm², eight times that, before the
count was normalised by the particle density (`run_snowball.py`; a no-op at
`--per-cell 3`); 343.5 cm² is the same count divided by 8.

In numbers, for the reference run: the handful is 115,302 particles, 20 % of the snow. The finished
ball has a median Jp of 0.063 with 97.5 % of it hardened, 98.5 % in one
fragment, and measures 4.8 × 6.1 × 6.8 cm (2nd-98th percentile of the main
fragment, aspect 1.40): a lumpy hand-made ball. It was carried 10 cm toward
the robots (its centroid ended 4.9 cm from the carry target) and rests on
about 1 cm of bed snow it carried along on its base. The hands never touched
each other (closest 0.15 cm) or the table (0.05 cm).

### The planner

`assets/snowball/motion.npz` was made with

```bash
uv run python snow_plan.py --gesture hold --scoop-z 0.072 --pinch-dn 3.4 --stagger-f 2.5 --place-dx 0 --place-dy 0 \
    --pat --pat-z 0.065 --pat-xdn 4.75 4.25 --pat-ydn 2.5 2.0 --pat-cap 2.5 0.0 --pat-place 0 -0.10 --pat-set-z 0.06 \
    --out outputs/snowball_plan/motion.npz
```

`--scoop-z` is the cup's ball centre in the drift (m), `--pinch-dn` the
ball's distance from each palm in the cup (cm), `--stagger-f` the right
hand's forward offset along its fingers (cm); `--place-dx 0 --place-dy 0`
tips the lump out at the pick spot. `--pat` appends the rounding: `--pat-z`
the lump centre height for the clamps (m), `--pat-xdn` and `--pat-ydn` the
x and y clamp half spacings per round (cm), `--pat-cap` the cap's palm
height above the lump centre for the first and second cap (cm),
`--pat-place 0 -0.10` lifts the ball after the last x clamp and sets it down
10 cm toward the robots, `--pat-set-z` the ball centre height at the
set-down (m). The planner prints the P1-P5 gate table; the shipped motion
passed all seven lines (palm position error 0.18 and 0.01 cm, normal error
6.7° and 1.1°, lowest vertex 0.05 cm above the table, arm-arm gap 2.4 cm, no
vertex inside). Preview the robot alone, no particles, with

```bash
EGL_DEVICE=0 uv run python render_triview.py outputs/snowball_plan --motion outputs/snowball_plan/motion.npz
```

(`snow_plan.py --pose-png FILE` draws both hands' mesh points in three views
at the end of plunge, scoop, lift, cupped, clasped, press1 and lower).
The shipped file was planned with `--prefix-motion` on an earlier motion
that is not in the repo: its first 1665 frames were reused and only the tail
from `lift_p` on was re-solved. Without `--prefix-motion` every frame is re-solved
(about 25 min on the CPU); on the reference machine that reproduced the asset
exactly (all 1977 frames bit-identical), but another CPU or library build may
differ at the 1e-9 level that `--resume` checks, so replay the asset to
reproduce the reference. The asset is the copy the reference run re-wrote at its end
(keys `joint_q` (1977 × 56), `fps` 30, `phase`, `rows`); the planner's own
output adds a `scene` key that nothing reads.

### Rendering the snowball

The three cameras are in `assets/snowball/`: `cams_hold_close.json` (FRONT,
ABOVE, SIDE around the pick point, for the video and the stills) and
`cams_ball.json` (the same three names, low and close, aimed at the ball's
resting place, for the close-up). From a finished run:

```bash
R=outputs/snowball_192
CAP='IK-planned scoop, lift, hand-over, cover, presses; the lump is clamped round on the snow bed (both axes, capped), lifted and set on the bare table.  Snow: Stomakhin elastoplastic with hardening and sintering.  YAM arms: planned trajectory replay.'

# 1. the three-view video (1920 x 414, every frame)
EGL_DEVICE=0 uv run python render_triview.py $R --out $R/snowball_close.mp4 --cams assets/snowball/cams_hold_close.json \
    --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --caption "$CAP"

# 2. sixteen stills (composite + one PNG per camera) and the contact sheet (2 columns)
EGL_DEVICE=0 uv run python render_triview.py $R --frames 141,305,485,629,743,941,1061,1181,1310,1391,1526,1655,1694,1754,1784,1976 \
    --png-dir $R/png_look --cams assets/snowball/cams_hold_close.json \
    --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --caption "$CAP"
uv run python tools/contact_sheet.py $R/png_look $R/png_look/contact_sheet.png 2

# 3. the ball close-up, frames 1600-1976 from the low cameras: the renderer draws
#    every frame of the folder it is given, so make a folder with only those frames
uv run python tools/subset_run.py $R $R/ball_clip 1600 1976
CAP2='The finished snowball: the palms keep their last clamp, lift it out of the bed, carry it 10 cm and set it on the bare table.  Snow: Stomakhin elastoplastic solid with compaction hardening and sintering.  YAM arms: planned joint-space trajectory replay.'
EGL_DEVICE=0 uv run python render_triview.py $R/ball_clip --out $R/snowball_ball_closeup.mp4 --cams assets/snowball/cams_ball.json \
    --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --caption "$CAP2"
```

`--snow` reconstructs one white surface per frame from the particles
(`--voxel 0.15 --sigma 1.0 --iso-frac 0.5` suit the 1.7 mm spacing; raise
`--voxel` to 0.3-0.4 for a coarse run), `--snow-look` lights it like a snow
field. The first pass over the 1977 frames took about 31 min on the RTX
3090 Ti, almost all of it surface reconstruction; the meshes are cached
under `$R/triview_cache/`, 25 GB (24 GiB), so the stills and any second
pass with other cameras or captions take well under a second per frame
(about 0.4 s from the cache, about 15 min for the whole video). The
close-up took about 7 min with its own 5 GB cache under the subset folder.
The high-resolution run (`--per-cell 6`) renders with the same flags; its
first pass took 57 min (1.7 s per frame), the close-up 11 min, and its
cache is 22 GB (21 GiB).
`--frames` takes a
comma list, not a range, which is why step 3 goes through `subset_run.py`
(symlinks by default; `--copy` copies). Start with a two-frame test,
`--frames 1000,1976 --png-dir $R/test_png` and the flags of step 2. Both
videos play at real time (30 fps) with the simulation clock in the title bar.

Checks: `uv run python check_snow.py` is the material gate (a sphere pressed
into a mound leaves a hardened dent and the rim stays powder; two friction
spheres squeeze a mound to a packed core). `uv run python run_mpm.py snow
--dt 4e-5 --substeps 833 --frames 90` is the robot-free plate-press scene.
`docs/snowball/DESIGN.md` has the design and the measurements behind every
step (its §6 describes the delivered gesture), `docs/snowball/snow_RENDER.md`
what a run writes (file formats, coordinate frames, the camera files) and how
the renderer turns it into pictures.

## Water: pouring a test tube into a container

An open container holds 4.5 cm of water. A test tube holding 6 cm of water
hangs upright above it, turns about its mouth and pours its water into the
pool. No robot: the scene is `pour` in `run_mpm.py`, and it exercises two new
pieces, the water material and the moving shell colliders.

### The water model

Material `water` (id 6; `fluid` is an alias), `mpm_utils.kirchoff_stress_water`:
a weakly compressible Newtonian fluid,

```
sigma = -p I + 2 mu D,        p = (K / gamma) (J^-gamma - 1),        D = sym(grad v),
```

the Tait equation of state (Monaghan 1994; Becker and Teschner 2007) with
gamma = 7 for water. The `set_parameters_dict` keys are `bulk_modulus` (K),
`fluid_gamma`, `fluid_viscosity` (mu, Pa s), `fluid_tension` (0 or 1) and
`density`; `run_mpm.WATER` holds the values the scenes use.

- K is the bulk modulus at rest (dp/dJ = -K at J = 1) and the stiffness
  grows as J^-(gamma + 1) under compression. It is an artificial stiffness,
  not water's 2.2 GPa: the density error of a flow is about rho v² / K and
  the sound speed c = sqrt(K / rho) sets the time step, (c + v) dt below
  about half a cell. The scenes use K = 4e5 Pa, c = 20 m/s, a 1 % density
  error at 2 m/s; `run_mpm.py` prints c dt / dx for each run.
- `fluid_tension` 0 (the default): a stretched fluid (J > 1) carries no
  pressure, so drops in flight do not pull their neighbours back, which is
  what keeps a splash from clumping. 1 allows negative pressure.
- D comes from the APIC affine velocity C, which is grad v for the quadratic
  kernel. Water's 1 mPa s is far below the scheme's numerical viscosity; the
  term is there for thicker liquids.
- A fluid has no shear memory. `g2p` advances only the volume ratio,
  J <- J (1 + dt div v), and stores F = J^(1/3) I, so F stays isotropic and
  well conditioned however far the fluid flows. The trace form matters: the
  usual multiplicative update det(I + dt grad v) is 1 + dt² w² for a rotation
  at rate w, so vortical noise inflates J by a few 1e-5 every step, and with
  no tension nothing ever pulls an expanded fluid back. With that update a
  resting pool read 3 % over its volume within a second (measured on the
  hydrostatic check below); the trace form holds it.
- Transfers: the water scenes blend 80 % FLIP into the grid-to-particle
  velocity update (`flip` in `WATER`, `mpm_utils.g2p`: the particle keeps its
  own velocity plus the grid's change over the step, 20 % of the grid
  velocity mixed in; positions always move with the grid velocity, as in
  Stomakhin et al. 2013). Pure APIC is too dissipative for the water to look
  like water: a 12 cm pool 8 cm deep kicked at 0.3 m/s (5 mm cells) sloshes
  at the theoretical 0.40 s period but loses 15 % of its amplitude per half
  period, and the short ripples a jet raises are gone within a tenth of a
  second, so the pool reads as jelly. FLIP 0.8 loses 5 % per half period
  (0.9: 3.5 %) and keeps the ripples. Its price is particle-level velocity
  jitter that the grid never sees (and no viscosity can reach: shear 0.01 and
  0.03 Pa s and a Monaghan bulk viscosity, `fluid_bulk_alpha`, changed the
  kicked pool's numbers in the fourth digit): about 0.1 m/s at the 99th
  percentile after a shake at 0.8, 0.9 m/s at 0.9, where it grows rather than
  persists, and 0.99 threw particles out of the grid. The pool also packs
  about 2 % looser. The pour therefore settles its pool with APIC and
  switches to FLIP when the tube starts to move, and `check_water.py` tests
  the material and the colliders with APIC unless given `--flip`.

### Shell colliders

`rigid_shell.ShellCollider` puts a thin rigid wall on the grid: an open box
(dims hx, hy, H: the inner half-widths and height; its origin is the centre of
the inner floor) or a test tube (dims r, L: the inner radius and the length
of the cylinder from the mouth to the centre of the hemisphere that closes it;
origin at the mouth centre, axis +z out of the mouth), each a signed-distance
field of a wall `thickness` thick, static (`pose`) or moving along
`pose_fn(t) -> (center, R)`; the body velocity v + omega x r is the central
difference of the pose over a substep. Every substep:

- grid nodes within `margin` (1.5 cells) of a wall face, on either side,
  lose the approaching normal component of their velocity relative to the
  body and keep the tangential one (`slip`, the default, with Coulomb
  `friction` on that contact; `sticky` nodes inside the wall and within
  `skin` of a face take the body velocity instead); nodes deeper inside the
  wall than `skin` (half a cell) lose the normal component both ways, since a
  node there cannot tell which side a particle came from;
- before the transfer to the grid, a particle found inside the wall is put
  back a tenth of a cell outside the nearest face and loses its velocity into
  the wall (`shell_push_out`).

The approach-only constraint leaves fluid free to leave a wall and lets it
rest at the face itself; the push-out keeps it from ever reaching the wall's
middle, since it would have to cross half the thickness in one substep, so a
two-cell wall is watertight. The gates below measure zero particles through
and zero penetration. Two earlier versions are worth recording: with the
constraint only inside the wall, pressure from particles that had entered it
pushed the face node outward and carried 1 % of a resting pool through a
two-cell wall; constraining the face nodes both ways stopped that but held
drops against the wall, and with FLIP transfers, which drive particles into
walls harder than APIC, a quarter of a poured tube clung to its lip. Give
walls at least two cells. The same signed distances in numpy
(`cavity_sdf_np`, `solid_sdf_np`, `shell_mesh`) sample the fluid inside a
shell and mesh it for the renderer.

### The pour scene

```bash
uv run python run_mpm.py pour                       # outputs/pour: sim_*.ply + shells.npz
EGL_DEVICE=0 uv run python render_pour.py outputs/pour --out outputs/pour/pour.mp4
EGL_DEVICE=0 uv run python render_pour.py outputs/pour --frames 0,45,60,80,107 --png-dir outputs/pour/png
# high resolution: 288^3, 2.75M particles (about 35 min), rendered with a 0.1 cm voxel
uv run python run_mpm.py pour --n-grid 288 --dt 2.08333333e-5 --substeps 1600 --output outputs/pour_288
EGL_DEVICE=0 uv run python render_pour.py outputs/pour_288 --voxel 0.1 --out outputs/pour_288/pour.mp4
```

The container is 12 x 12 x 12 cm inside with its floor 3 cm up and 4.5 cm of
water; the test tube has an inner radius of 1.25 cm, a 9 cm cylinder over a
hemispherical bottom and 6 cm of water, and hangs upright with its bottom
4.75 cm above the rim and its axis 2.5 cm past the centre. It stands still
for 0.4 s, then turns about its mouth by 135 degrees over 1.6 s (a smoothstep
in the angle, about -y, so the mouth comes to face down and toward the centre
of the pool) while the mouth descends as far as keeps every part of the tube
over the container 3 cm above the rim (the body swings up and outward as it
tilts): it reaches 4.75 cm above the rim at 90 degrees and stays there, so the
water leaves a lip 3.5 cm over the rim, falls 11-14 cm into the pool, and the
7.5 cm of wall above the pool keep the splash inside (the first version, an
upright-cleared mouth 16 cm up over an 8 cm container, splashed 0.7 % of the
poured water onto the table). The two clearance rules behind the descent
(the body's tip over the pool, then its underside over the wall) meet at 31
degrees, and the descent ends at 90; both joins are soft (a 1.5 cm scale), so
the mouth's speed is continuous. With hard joins the descent speed jumped
from 0.10 to 0.39 m/s at 31 degrees, and at 288³ that kick sent a 0.05 ml
tongue of water up the tube wall and out of the mouth at 60 degrees, 0.3 s
before the pour; 40 of its particles cleared the far wall. The tube holds to
the end at 3.6 s: 108 frames at 30 fps. Both shells are slip walls at least two cells and 4 mm thick, and a friction plane
at the container's outer bottom is the table. The pool settles with APIC
transfers for the first 0.4 s and switches to the scene's FLIP share when the
tube starts to move. At setup the tube's outer surface is swept along the
schedule against the container and the table and the clearance printed (a
collision is an error), and at the last frame the run reports how much water
lies outside the container. The scene's defaults, a 144³ grid over 36 cm (2.5 mm cells,
1.25 mm particle spacing, 343k particles) and dt = 1/24000 s in 800
substeps per frame, come from the `@scene` decorator and apply unless the
flag is given; `--n-grid 72 --dt 8.3333e-5 --substeps 400` is a 20 s check
once the kernels are cached, about a minute the first time (43k particles;
render it with `--voxel 0.4`). The time step scales with the cell: keep
c dt / dx at 1/3 (dt = dx / 60 m/s) when changing `--n-grid`. `--per-cell`
sets the particles per cell along each axis (2 by default, 8 per cell; 3
gives 27), independently of the grid.
The scene writes `shells.npz` (kinds, dims, thickness and the pose of every
shell at every frame) next to the `.ply` files; `render_pour.py` meshes the
shells from their signed distance, draws the water as a reconstructed glossy
surface with stray particles (fewer than 6 neighbours within two spacings)
as drops of 0.8 spacings' radius, and blends the shells in as glass
where they are in front, from two cameras (a 3/4 view and the side the tube
tilts in).

The reference run (RTX 3090 Ti, 2026-11-10): 342,997 particles (331,776 in
the pool, 648 cm³; 11,221 in the tube, 22 cm³), about 2 min for the 108
frames (117 s alone on the GPU), 428 MB of output; the tube clears the
container by 20.5 mm and the table by 142 mm throughout. The water reaches
the lip at 1.43 s (a tilt of 96 degrees; the tilt outruns the water, which
stays at the bottom until the tube is past horizontal), the tube is empty at
1.9 s, and the stream, leaving the lip at about 1 m/s along the tube, lands
3-4.5 cm past the pool's centre on the side away from the tube, 1.5-3 cm
from the far wall. At the end no particle lies outside the container or
inside its wall; all 11,221 of the tube's are in the pool, which rose from
4.5 to 4.55 cm. The pool's free surface (95th-percentile heights on 1 cm
columns): 6 mm of relief at the impact, a crater and crown; 1.4 mm 0.1 s
after the pour; then a sustained lateral slosh of about ±1.5 mm at the 0.4 s
period to the end. With APIC transfers the same pour left 1.3 mm at 2.0 s, 0.5-0.7 mm
from 2.4 s on and a slosh of ±0.6 mm (`outputs/pour_apic`). Those are the real amplitudes of a
gentle 22 ml pour; `render_pour.py` draws them with a 0.2 cm voxel and a 0.7
voxel blur (sharper settings show particle-scale roughness instead).
`render_pour.py` took 96 s for the 109 frames (1920 x 614, 30 fps, real
time; the surface reconstruction of 343k particles is most of it) and about
20 s for seven stills.

The high-resolution run (`outputs/pour_288`, 2026-11-10) doubles the grid to
288³ (1.25 mm cells, 0.625 mm spacing, 8 particles per cell) and halves the
step (dt = 1/48000 s, 1600 substeps): 2,754,732 particles (2,654,208 in the
pool; 100,524 in the tube, 25 cm³, since the lattice now fills the tube to
within 0.6 mm of its wall), 34 min for the 108 frames with other jobs on the
GPU (31 min alone), 3.4 GB of output. The walls are 4 mm (3.2 cells) and the
tube clears the container by 19.6 mm and the table by 140 mm. The pour is the
same event: the water reaches the lip at 1.4 s, the tube is empty at 1.9 s,
the stream lands 3-4.5 cm past the centre, and at the end no particle lies
outside the container or inside its wall. What the finer grid changes is what
it keeps: the impact relief is the same 6 mm, but the sheet and crown break
into drops instead of blobs, the relief is still 5.8 mm at 1.8 s (4.1 mm at
144³), and the sustained slosh is ±2.2 mm against ±1.5 mm at 144³, because
the coarser grid dissipates more of the motion. Render it with `--voxel 0.1`
(the same 1.6 voxels per particle spacing, so the same iso level): 206 s for
the video and 17 s for seven stills.

### Water checks

`uv run python check_water.py` runs three tests on the GPU (a few minutes):
a 12 x 12 x 8 cm pool settling in an open box (64³, 5 mm cells), a dam break
(a 10 x 10 x 20 cm slab released in a 60 cm channel) and a test tube of
water shaken sideways (1 cm at 2 Hz under a sin² envelope for 1 s, then
held). The gates run with APIC transfers (they test the material and the
colliders); all 15 pass (RTX 3090 Ti, 2026-11-09):

| gate | criterion | measured | bound |
|---|---|---|---|
| W1 | pool at rest after 1.2 s: 99th-percentile particle speed, m/s | 0.0027 | < 0.02 |
| W2 | compression 1 - J of the layer 2-3 cm above the bottom / Tait(rho g h) at its depth | 0.88 | in [0.5, 1.5] |
| W3a | particles beyond the box wall | 0 | = 0 |
| W3b | penetration into the wall, 99.9th percentile, mm | 0.0 | < 5 (half the wall) |
| W4 | volume change, sum(J V0) / sum(V0) - 1 | -0.0006 | abs < 0.01 |
| W5 | stand-off of the water's bottom from the floor, mm | 0.4 | in [0, 7.5] |
| W6 | water height against the 8 cm it was sampled with, mm | -1.2 | abs < 7.5 |
| D1 | dam-break toe past the face at 0.15 s, cm | 15.8 | in [8.3, 42.0] |
| D2a | particles beyond the channel wall | 0 | = 0 |
| D2b | penetration into the wall, mm | 0.0 | < 5 |
| D3 | volume change | +0.007 | abs < 0.02 |
| T1a | particles beyond the tube wall after the shake | 0 | = 0 |
| T1b | penetration into the tube wall, mm | 0.0 | < 5 |
| T2 | the water's centroid off the tube's axis at the end, mm | 0.02 | < 3 |
| T3 | at rest after the shake: 99th-percentile speed, m/s | 0.0024 | < 0.10 |

The hydrostatic profile, 1 - J measured against the Tait law at depths of
7.4, 4.4 and 1.4 cm: 0.00017, 0.00096, 0.00029 against 0.00180, 0.00107,
0.00034. The interior matches; the bottom two cells read a tenth of the law
because the grid constraint, not pressure, carries them. The dam-break toe
at 0.15 s (tau = t sqrt(2 g / a) = 2.1) is 1.58 column widths past the face,
between a free-falling toe (11 cm) and Ritter's hydrostatic front (42 cm).
The 0.7 % volume gain in the dam break is the price of the explicit J update
under violent flow; at rest the volume holds to 0.05 %. With `--flip 0.8`,
the scenes' transfer scheme, the dynamic gates (D1-D3, T1, T2) still pass but
the at-rest ones read FLIP's particle jitter: W1 0.096 m/s, T3 0.10 m/s, and
W2 3.9 (the jitter scatters J); at `--flip 0.9` these are 0.17, 0.86 and 7.5.
Before the fixes described above (the trace update of J, the push-out
collider) the same script read a 3 % expansion of the resting pool, 605
particles through the box wall and 327 of 1076 through the tube wall; it is
the record of why the model is written the way it is.

## Pure-MPM scenes

`run_mpm.py` runs the robot-free scenes (the bread demo's capsule sampler,
`lattice_capsule`, lives here). List them with
```
uv run python run_mpm.py --list
```
then, for example,
```
uv run python run_mpm.py sand
uv run python run_mpm.py fluid      # a water column collapsing in an open box (dam break), 2 s
uv run python run_mpm.py pour
uv run python run_mpm.py bread
```
Frames are written as `.ply` to `./outputs/<scene>/`; resolution, time step,
frame count, sampling and output are flags (`--help`). A scene may carry its
own defaults for them (`fluid` and `pour` do); an explicit flag wins.

A scene is one function `(solver, args)` registered with the `@scene`
decorator in `run_mpm.py`: it loads the particles (`load_cuboid` /
`load_cylinder` fill a primitive with a jittered lattice at `--n-grid`
resolution), sets the material and adds the boundary conditions; stepping and
output are shared. It may return a callable `hook(frame, out_dir)` that runs
after every saved frame (the pour scene writes its shells' poses with it).

## Layout

| file | role |
|---|---|
| `mpm_solver_warp.py`, `mpm_utils.py`, `warp_utils.py`, `engine_utils.py` | the MPM solver (materials incl. `cdmpm`, `snow` and `water`, kernels, I/O) |
| `rigid_shell.py` | the shell colliders (open box, test tube): signed-distance walls on the grid, static or moving, and their numpy twins for sampling and meshing |
| `coupling.py` | hand-sphere contact boundary conditions (`HandColliderBC`, `GroupedColliderBC`) + rig-frame → MPM-domain mapping |
| `robot_scene.py`, `roborender_sim/`, `assets/yam_sharpa/` | the Newton bench: URDFs, meshes, trajectories, tracker |
| `run_tear.py`, `calib/tear_keyframes.npz` | the bread demo and its recorded trajectory |
| `run_snowball.py`, `snow_plan.py`, `hand_boundary.py`, `check_snow.py` | the snowball demo: the coupled run and its gates, the IK planner, the mesh-fitted hand boundary, the snow material gate |
| `assets/snowball/` | `motion.npz` (the planned trajectory the reference run replayed: 1977 frames, 30 fps, 77 phases), `cams_hold_close.json` and `cams_ball.json` (the video and close-up cameras) |
| `render_triview.py`, `render_mesh.py`, `viz_coupling.py`, `render_pour.py` | three-view video, single-camera mesh render, particle preview, the water renderer (glossy surface, glass shells) |
| `tools/` | `subset_run.py` (a run folder holding one frame range, for clips), `contact_sheet.py` (tiles stills into one sheet) |
| `yam_kin.py`, `pose_studio.py`, `check_ik_clearance.py` | kinematics / IK tools |
| `check_contact.py`, `check_cdmpm_ref.py`, `check_water.py` | contact and material verification (`check_water.py`: hydrostatics, dam break, shaken tube) |
| `run_mpm.py` | pure-MPM scenes (`sand`, `fluid`, `pour`, `bread`, `snow`) and the particle samplers (incl. the snow drift) |
| `calib/` | `home_joint_q.npz` (home pose), `piano_seed.npz` (the grasp basin), `tear_keyframes.npz` (the demo trajectory); the `env2_*` files are the rig calibration they came from |
| `docs/bread_tear/`, `docs/snowball/` | design and method documents (`DESIGN.md` and `snow_RENDER.md` for the snowball) |
