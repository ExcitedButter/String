# contact_solver demos

A CUDA implementation of the barrier-free, augmented-Lagrangian contact solver of
*Robust and Efficient Penetration-Free Elastodynamics without Barriers* (Zheng, Luo, Li, 2025,
arXiv 2512.12151), packaged with the demo scenes below and the assets they need:

| demo | config | what it is | steps | time on an RTX 4090 / 5090 |
| --- | --- | --- | --- | --- |
| rods | `app/config/rod_twist_paper.json` | IPC's "rods twist" (Li et al. 2020, Table 1) on IPC's 53 k-vertex `rod300x33.msh`, 100 s | 4000 | 0.1-0.5 s per step (30 s of the 100 s verified) |
| animal well | `app/config/animal_well.json` | [Z25] Fig. 12: 71 MB tet mesh of animals dropped into a pool | 300 | about 13 min |
| trapped balls | `app/config/trapped_balls.json` | [Z25] Fig. 1 / 21: squishy balls pressed in a cylinder | 300 | about 4 min |
| hand shuffle, moving boundary | `app/config/hand_shuffle_mb.json` | two Sharpa hands riffle-shuffle 54 playing cards; the hands are keyframed colliders from a recorded motion, but the thumb is not one: each card's top rows are a Dirichlet boundary condition that rides the thumb until that card's scheduled release, so the grip and the release timing are prescribed and only the fall, landing and push are contact | 6660 | about 32 min |
| hand shuffle, physical grip | `app/config/hand_shuffle_phys.json` | the same shuffle by real physical interaction: the thumb is a collider and the cards are held and released by its contact and friction, not by a scripted animation | 3630 | about 13 min |
| playing the harp | `app/config/harp_play.json` | a concert pedal harp (47 strings C1-G7, a measured instrument's lengths and gauges in nylon, gut and steel-wound wire) stands on the floor in front of the rig, whose table is at a harpist's lap height, and the two hands pluck a tune on it, each from its own side of the strings; the hands are keyframed colliders from the IK recording, every string is a simulated vibrating string (its own fine-stepped module, `doc/strings.md`), and the clip's sound is synthesised from the simulated bridge forces | 11270 | about 9 min |


## Requirements

* Linux, an NVIDIA GPU with at least 4 GB free (the paper-mesh rods use 3 GB), a driver for the toolkit below.
* CUDA toolkit 12.8 or newer (developed on 13.0), CMake 3.24 or newer, Ninja, gcc 12 or newer (C++20).
* Network access during the first configure: Eigen, nlohmann/json, spdlog, cuda-api-wrappers and
  (for the viewer) polyscope are fetched by CMake's FetchContent into `build/*/_deps`.
* For the viewer (`cs_view`): OpenGL and X11 development packages
  (`libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev`).
* Python 3 with numpy for the scene generators (`tool/gen_*.py`). The motion generator, the bake and the clip renderer
  under `tool/` need more (warp, newton, scipy, imageio, ...), declared in `pyproject.toml` and installed with
  [uv](https://docs.astral.sh/uv/): `uv sync` once, then `uv run python tool/...`.

The CUDA architecture is auto-detected from the installed GPU at configure time. If you move the
folder to a machine with a different GPU, delete `build/` and configure again.

## Build

```bash
cmake --preset release                       # headless runner, build/release
cmake --build --preset release -j

cmake --preset release-gui                   # the polyscope viewer, build/release-gui
cmake --build --preset release-gui --target cs_view -j
```

Asset, config and output paths are compiled into the binaries relative to this folder
(`asset/`, `app/config/`, `output/`); the config argument is a path relative to the current directory, so run the
commands below from the repository root.

## Run

Headless:

```bash
build/release/cs_run app/config/animal_well.json
build/release/cs_run app/config/trapped_balls.json
build/release/cs_run app/config/hand_shuffle_mb.json
build/release/cs_run app/config/hand_shuffle_phys.json          # also writes .bgeo surfaces
build/release/cs_run app/config/harp_pluck_angled.json          # harp: a plectrum plucks the A4 string, ~1 min
build/release/cs_run app/config/harp_play.json                  # harp: the two hands roll arpeggios on a concert harp with three fingers each, ~9 min
build/release/cs_run <config> --frames 50      # stop early
```

Each run writes to `output/<output_dir of the config>/`: `stats.csv` with one row per step
(outer and Newton iterations, PCG iterations, contact pairs, CCD hits, the accepted fraction
alpha, beta, the penalty mu, energy, maximum penetration, per-phase timings, guard counters),
Houdini `.bgeo` surfaces when `save_bgeo` is on, `x_<step>.npy` positions when `save_npy` is on,
and `ckpt_x/v_<step>.npy` checkpoints every `checkpoint_every` steps. `tool/summarize_stats.py`
prints a per-run summary of `stats.csv`.

Live, in the viewer:

```bash
build/release-gui/cs_view app/config/rod_twist_paper.json --play
build/release-gui/cs_view app/config/hand_shuffle_mb.json --play --record output/frames
```

`--play` starts stepping at once; the panel has pause, single step, steps per drawn frame and a
"pause at frame" field. `--record DIR` saves one PNG per drawn frame (make a video with ffmpeg).

Restart from a checkpoint: set `simulation.restart` in the config (`tool/make_restart_variant.py`
derives such a config from a run and a step) and run as usual.

## Regenerating the scene configs

The configs are generated files; the generators are the reference for every parameter.

```bash
python3 tool/gen_rod_twist.py --name rod_twist_paper --mesh rod/rod300x33.msh --mu-max 6.67 --ramp 0.5 --save-every 4 --no-bgeo
python3 tool/gen_hand_shuffle.py --asset hand_shuffle_mb --name hand_shuffle_mb \
        --ride-stride 3 --newton-rule cipc --inner-max 4 --mat 0.005 --mu-card 0.05      # about 10 min (numpy ray casting)
python3 tool/gen_hand_shuffle.py --asset hand_shuffle_phys --name hand_shuffle_phys \
        --ride-stride 3 --newton-rule cipc --inner-max 4 --mat 0.005 --mu-card 0.02 --mu-mat 0.5 --bend-scale 0.5 \
        --thumb-collider --mu-thumb 0.7 --thumb-surface collider --thumb-clear 0.2e-3 --thumb-perp 0.15e-3 \
        --release-all-at 185 --hinge-frames 10 --save-bgeo
```

The harp configs (`harp_rest`, `harp_pluck`, `harp_pluck_angled`, `harp_play`) come from
`tool/gen_harp.py`, section "Playing the harp" below.

## The hand shuffle, in more detail

**What is prescribed in the moving-boundary demo.** The two hands are keyframed triangle colliders,
but the thumb is left out of them. Each card instead carries one Dirichlet set of 14 vertices, its two
upper-inner rows, whose keyframes make them ride the rendered thumb tip; those vertices stay prescribed
until the card's own `release_frame`, and the release frames are scheduled per card, from step 860 to
4190, one card at a time alternating hands. So in this demo the grip and the timing of every release are
boundary conditions; what the contact solver decides is everything after a release: the fall, the
landing on the other hand's cards, and the push. The physical-grip demo below removes that: it prescribes
the same rows only to form the grasp (released at steps 450 and 550, 20 frames into the bow) and makes
the thumb a collider, so from then on no card has a prescribed vertex.

`asset/hand_shuffle_mb/` holds everything the scene needs:

* `hand_left.obj`, `hand_right.obj`, `hand_left_kf.npy`, `hand_right_kf.npy`: the two Sharpa hands as
  triangle colliders with one vertex position per recorded frame, baked from a recorded
  inverse-kinematics motion (`motion.npz`, `hand_meta.json`, `cams.json`). The motion itself was
  produced by a separate robot-simulation pipeline that is not part of this folder; the baked
  keyframes are all the solver needs.
* `thumb_tip_*.npz`, `thumb_ride_*.npz`: the thumb-tip surface per frame and a cache used by the
  generator to let the top card rows ride the thumb until released.
* `hand_shuffle_mb_*`: the per-run files the shipped config points at (decimated hand
  colliders and keyframes, card meshes, per-card release rows). `gen_hand_shuffle.py` rewrites
  them together with the config.

The scene runs at 2 ms substeps with a small card-to-card friction, a bounded contact penalty
(`contact.mu_max`) and a thin mat; each was chosen against a measured failure (cards catching tip to tip
in the push, resting cards jittering, card feet wedging under the fingertips). Its clips are `output/demo/hand_shuffle_mb.mp4` (three views side by side)
and `hand_shuffle_mb_CAM1/_CAM2/_HEAD.mp4`. To look at a run here, use `cs_view` or load the `.bgeo` files in Houdini.

**Rendering the clips.** `tool/render_hand_shuffle.py` made every clip in `output/demo/`: it replays the
hand IK recording (`asset/<asset>/motion.npz`) on the robot model (`asset/robot/`, URDF and meshes) and draws
the simulated cards from the run's `x_<step>.npy`, into the three-view composite and, with `--isolated`, one
video per camera. It needs the Python environment of `pyproject.toml` (`uv sync`) and a GPU with EGL:

```bash
EGL_DEVICE=0 uv run python tool/render_hand_shuffle.py \
    --run output/output/hand_shuffle_phys --config app/config/hand_shuffle_phys.json \
    --sim asset/hand_shuffle_phys/hand_shuffle_phys_sim.json --cams asset/hand_shuffle_phys/cams.json \
    --out output/demo/hand_shuffle_phys.mp4 --isolated
```

and the same with `hand_shuffle_mb` in the four names for the moving-boundary demo (`--frames 0,60,120
--png-dir DIR` renders single frames instead). `tool/bake_hand_shuffle.py`, which bakes a recording into the
hand colliders and keyframes of an asset directory, uses the same environment (`uv run python tool/bake_hand_shuffle.py ...`).

`asset/hand_shuffle_phys/` is a second bake of the same rig for the physical-grip variant, from a motion
generated with extra options of that pipeline's IK: the bow is done by the thumb alone, the riffle ends
with the thumb's last knuckle opening, and the hands push the piles together without lifting off. The
bare thumb is a collider of its own; the cards' top rows ride it only to form the grasp and are freed
early in the bow, and from then on holding, releasing, falling, landing and the push are contact and
friction. The directory holds the files the run reads (`hand_shuffle_phys_*`) and the inputs
`gen_hand_shuffle.py` needs to regenerate them (`motion.npz`, `hand_meta.json`, the full-resolution bake
`hand_left/right.obj` and `_kf.npy`). The run writes `surface_<step>.bgeo` every 10 steps; its four
clips are `output/demo/hand_shuffle_phys.mp4` (three views side by side) and `_CAM1`, `_CAM2`, `_HEAD`.

## Regenerating the hand motions (IK)

`tool/ik/gen_shuffle_motion.py` is the inverse-kinematics generator that produced both recordings: it plans the two
arms and hands (the robot model of `asset/robot/`) around the card packets, frame by frame at 50 Hz, and writes
`shuffle_motion.npz` (joint trajectory, link transforms, targets, clearances) plus a report. The bake then turns a
recording into an asset directory, and `tool/gen_hand_shuffle.py` builds the config from that. Both shipped
recordings reproduce from this folder alone (the physical-grip one bit for bit, the moving-boundary one to
below 1e-6 rad):

```bash
uv sync                                                    # once: the Python environment of pyproject.toml
# the moving-boundary demo's recording (0.24 s per card, the left hand 0.12 s behind)
uv run python tool/ik/gen_shuffle_motion.py --riffle-step 0.24 --release-lag 0.12 --out output/ik/mb
# the physical-grip demo's recording
uv run python tool/ik/gen_shuffle_motion.py \
    --riffle-step 0.32 --release-lag 0.4 --packet-thick 0.65 --thumb-inset 0.45 --bow-dir card \
    --bow-fingers 0 --bow-thumb 0.7 --riffle-lift 0.3 --direct-push --push-pause 0.5 --square-slack 1.6 \
    --riffle-knuckle 30 --riffle-knuckle-from 25 --riffle-knuckle-frames 200 --riffle-knuckle-mode freeze \
    --riffle-knuckle-press 1.0 400 --riffle-knuckle-press-from 45 --riffle-cut 85 --out output/ik/phys
uv run python tool/bake_hand_shuffle.py --motion output/ik/phys/shuffle_motion.npz --out asset/hand_shuffle_phys
```

Each run takes about 2.5 minutes on the CPU. The physical-grip options, in order: the riffle's pace and the lag
between the hands, the packet stacked at the cards' own thickness, the thumb target 4.5 mm over the packet's end
face, the bow done by the thumb alone along the card axis, the thumb's 3 mm withdrawal during the slide, the push
with no lift-off (a 0.5 s pause, stopping 16 mm short of the card's half length), the last knuckle opening 30
degrees over 200 frames from frame 25 of the riffle with a 1 cm descent from frame 45, and the riffle cut after 85
frames. `gen_shuffle_motion.py --help` documents every option; each was added for a measured effect on the cards.

`tool/ik/gen_harp_motion.py` is the harp's generator on the same framework (`tool/ik/yam_kin.py`, section "Playing the
harp"); `tool/ik/hand_points.py` holds the hand's contact points and the motion profiles it uses.

## Playing the harp

`app/config/harp_play.json` and `asset/harp/`: a concert pedal harp, 47 strings C1 to G7, 1.76 m tall, stands on the floor in
front of the rig the way a harp stands in front of a seated harpist: the robot's table is at lap height, 0.75 m above the
floor, the soundbox leans back between the two arms up to its shoulder 10 cm in front of the bases, the column is 85 cm out,
and the string plane is x = 0, so the left hand plays from one side of the strings and the right hand from the other. Together
they roll a 22 s sequence of arpeggios over seven chords (C, F, G, C, A minor, G, C): the left hand's three fingers on the
beats in the 3rd octave, the right hand's on the half-beats in the 4th and 5th, 56 notes on 17 strings from C3 to E5, at a
playing height 28 cm above the table, 1.03 m above the floor, where a harpist's hands are. The hands are keyframed colliders from the IK recording; the strings are simulated, and the sound of the
clip is synthesised from the forces the simulated strings exert on their soundboard anchors. The clips crop the harp: its
column top is 1 m above the table and its base 0.75 m below it.

**The strings (`src/strings`, `doc/strings.md`).** The contact solver's 2 ms implicit step cannot carry a vibration at 33-3136
Hz (backward Euler damps everything above about 80 Hz within a few steps, and 2 ms is above every string's Nyquist limit), so
the strings are a module of their own: a chain of nodes 3 mm apart (5.7 mm on the 1.45 m bass wires: a string has at most 256
nodes, one CUDA block) under the exact axial force of a prestressed string (the tension carries the transverse waves, the
axial stiffness EA the longitudinal ones and the tension modulation of a large pluck), Euler-Bernoulli bending (the stiff
string's inharmonicity), the two-parameter loss of Bilbao's stiff string (2 sigma0 u_t + 2 sigma1 u_txx) and gravity,
integrated by symplectic Euler at half the longitudinal Courant limit, 1 to 2 us, 1000 to 2200 fine steps inside every 2 ms
solver step, with the nodes in shared memory. The strings touch the colliders the config names (the two hands) through a
penalty with Coulomb friction, evaluated every four fine steps against the triangles found by a broad phase that runs once
per solver step (per group of six nodes, with lists that grow rather than drop candidates, and a bounding-sphere test per
pair); they never enter the contact solver, so this scene has no linear system at all. Every string's bridge force is
recorded at 48 kHz in two polarisations (`audio.f32`), the node positions with every saved frame (`strings_<step>.npy`).

**A measured harp, in its real materials.** The strings are those of the Camac Atlantide Prestige measured by Le Carrou
(*Vibro-acoustique de la harpe de concert*, Université du Maine, 2006, Annexe A): for each of the 47 strings its frequency,
speaking length (7.7 to 154 cm), diameter (0.5 to 2.96 mm), the angle it makes with the soundboard (44 degrees at the treble
to 31 at the bass) and its anchor's position along the board (the anchors 2.0 cm apart at the treble, 3.2 at the bass), and
the harp's height (1708 mm). The table is the pedals' flat position; here the pedals are in the natural position (C major),
so every string's first disc shortens it by a semitone and the string's fixed upper end is that disc. The top eight strings
(G6-G7) are nylon monofilament, density 1100 kg/m3, Young's modulus 3.0 GPa, breaking stress 307 MPa (Lynch-Aird and
Woodhouse's harp-string study gives 1080-1150 kg/m3; Sligo Harps' string-design table 0.0385 lb/in3 and 44,600 psi for
Tynex); the 27 from A2 to F6 are natural gut, 1320 kg/m3 (Lynch-Aird and Woodhouse 2023, 2024), 3.0 GPa (Bell and Firth's
values, the ones Le Carrou uses); the 12 bass wires C1-G2 are steel-core wound strings, a music-wire core sized for a core
stress of 0.9 GPa and a copper wrap over a fibre underlay to the measured outer diameter. Every tension follows from the
pitch, the length and the linear density: 45 N at the top, 73-320 N in the gut, 290-510 N in the wires, 9.9 kN in all
(Camac quotes 12-20 kN for the structure); the gut runs at 21-62 % of its breaking stress, the top nylon at 70-76 % of its
own, and the feel of the strings (four times the tension over the length) is 0.8-2.5 N per millimetre, the range Lynch-Aird
and Woodhouse plot for pedal harps. The losses come from Cuesta and Valette's air-damping formula (the string's radius and
density, the air's density and viscosity; as given by Desvages, Bilbao and Ducceschi, ICA 2016), Woodhouse's bending loss
with the material's loss factor (0.04 for nylon, 0.02 for gut, 0.001 for steel), and one calibrated number, a constant Q of
700 for the soundboard and the string ends: Le Carrou measured the first partial of the real harp's 5th-octave C decaying
at 0.68 per second in the polarisation the soundboard takes energy from, and the model's C3 decays at 0.71 per second
(T60 9.7 s; the fundamentals run from 42 s on the bass wires, which ring until a harpist damps them, to 0.4 s at the top).
sigma0 and sigma1 are fitted to each string's loss curve over its first eight partials, weighted toward the fundamental
(`asset/harp/harp_layout.json` lists every string's gauge, tension, stress, feel, wave speeds, inharmonicity, decay times
and the gap to its neighbours at the playing point).

**The harp on the floor, and why.** A concert harp cannot stand on the table and be played: its strings a harpist reaches
are 0.8 to 1.2 m above the floor, the strings nearest the player are the short treble at the shoulder, 1.3 m up, and the long
bass is at the column, 0.8 m away. So `tool/gen_harp.py` stands it on the floor with the table at a harpist's lap height
(the table slab is cut short where the soundbox leans in, as a harpist's lap is). The frame is built in Blender by
`tool/blender_harp.py` from the measured geometry (Blender 4.5, headless; `gen_harp.py --blender <exe>` runs it, and without
Blender the generator's own simple frame is used): the soundbox is a loft of sections along the soundboard with a flat front
and a rounded back, 50 cm wide and 40 deep at the base tapering to 12 x 12 at a domed shoulder, under a subdivision surface
with the board's edges creased; the neck is a rounded-rectangle profile swept along a smooth curve through the 47 string ends
(the harmonic curve the measured lengths and angles give) that plunges into the shoulder at one end and into the column at
the other, with brass action plates along its lower half and the discs and tuning pins of every string; the column is turned
with a slight swell, a foot ring and plinth, a capital and a crown; the base is the rounded pedal box on the floor with its
seven pedals. Soundbox, neck, column, capital and base are joined by boolean union into one shell (50k triangles, the
renderer colours the parts by name); `harp_frame_simple.obj`, the generator's convex-part frame, is what the IK's clearance
check uses, since it contains the rounded body. The strings lean 3 degrees (bass) to 16 degrees (treble) toward the column,
as the measured angles say; the thesis gives the angles to the degree and they are smoothed by a cubic, because two
neighbours whose listed angles differ by a degree would come 7 mm closer half-way up. What placed the harp was a reach map
made before any geometry: the IK's fingertip, pointing straight into the string plane as the pluck does, solved on a 5 cm grid
of the plane, is roomy (every joint more than 8 degrees from a limit) over y 15-65 cm and z 10-55 cm; the playing height of
28 cm puts the played strings at y 35-55 cm, and a pluck point is moved up its string until it is 14 cm from the soundboard's
plane (the 5th-octave strings, 27-31 cm long, are plucked at 0.77-0.8 of their length): the hand, palm toward the harpist,
is 14-16 cm deep, and at the 8-12 cm the playing height alone gave at those strings the IK had to tilt the hand 20-32 degrees
off its finger direction to keep it out of the soundboard. At that height neighbouring strings are 13.2-13.9 mm apart perpendicular to
their length (14-16.5 mm at the anchors, closer up the string as the pins converge).

**The pluck, the fingers and the fingering.** The Sharpa fingertip bulb is 14.7 mm across, more than the gap between
strings, so it cannot be placed between two strings the way a harpist places a finger pad (the lap-harp version of this demo
tried that first; the back of the finger pushed the next string up by 7.6 mm at every note and both strings sounded). The
hand's posture is dictated by the wrist: with the fingers pointing straight into the string plane, the only palm direction
the Sharpa wrist holds with room to spare is the palm toward the harpist (17-30 degrees of joint margin for the index, middle
and ring fingers at every played string; the palm turned down, which would line the fingers up across the strings as a
harpist's are, pins a wrist joint at 1-5 degrees from its limit at the 4th octave, measured on 16-start key poses, with the
harp where it is and 10 cm further out). In that posture the fingers sit one above the other along the string, 2 cm apart,
so the fingering staggers them down the strings instead of across: a group of up to three adjacent strings is played by the
index (its treble-most string), the middle and the ring finger, each 2 cm lower on its string than the finger above, as a
harpist's fingers stagger; a note outside the group places the hand over a new group chosen from the notes ahead (the thumb
is held clear: in this posture it points up, away from the strings). The grouping is a harpist's: consecutive notes are grouped while they use at most three distinct strings within a sixth,
and within the group the highest string is the index's, the next the middle's, the next the ring's, so every arpeggio of the
piece is played ring, middle, index (C3 G3 E3 G3 in the left hand: ring, index, middle, index; E4 G4 C5 G4 in the right: ring,
middle, index, middle), and the hand is placed afresh for every chord. The pluck itself is a strum with the fingertip: the finger half-extends on the way to the string (0.5 rad at its two
knuckles), extends at it (0.35 rad, the fingertip 6 mm before the plane), then sweeps across the string along its in-plane
normal toward the palm, 17 mm in 0.15 s, dipping into the plane on a parabola, while the finger closes toward the palm
(to 0.6 rad: 0.47-0.49 rad of flexion over the two knuckles per strum, the six arm joints moving 0.15-0.50 rad in all);
the hand then eases back 2.5 cm from the plane in 0.15 s and the finger relaxes. Measured on the recording (the link meshes
at every pluck frame), only the rounded tip crosses, 6-7 mm deep, with a section 1.9 cm wide along the strings' in-plane
normal, centred on the string to within 0.1 mm (the strum is offset 5.5 mm from the pad point for that, since a closing
finger's bulb drifts toward the pad side as it crosses), 3.4 mm or more from every other string. The string rides over the
bulb and slides off its side, and whether and when it leaves is the contact and friction of the string module, not a
schedule. Between notes of a group the hand moves 2 cm; between groups the arm carries it, taking 90 % of the time
between notes. Three things keep the motion smooth, and the joint rates say so (the arm joints' 99th-percentile rate is
2.6 rad/s; the holds are still, the plucks run at 1.9 rad/s, a few move-to-place transitions at finger changes peak at
8 rad/s): the fingers follow their schedules exactly and only the arm solves the fingertip path; the orientation terms
hold the palm, not the playing finger's last link, so a finger flexing does not drag the arm after it; and every move
starts from where the fingertip actually is. With the palm toward the harpist the curled fingers reach 16 cm back from the
fingertip and the soundboard is only 14 cm behind the 4th-octave strings at the playing height, so the IK keeps every part
of the hand and the wrist 1.5 cm in front of the soundboard's plane (`--board-gap`), the elbow 15 cm out of the string
plane (the soundbox is 11 cm wide at the elbow's height) and checks every arm link against the frame (lowest clearance
1.29 cm).

**What the plectrum test measures (`harp_pluck_angled.json`, 1654 steps, 60 s).** An 8 mm sphere crosses the A4 string
(gut, 36.8 cm, 146 N) at 0.3 m/s, 2.5 cm past the plane, with a component across the string. The string wraps the sphere, is
carried 17.5 mm (peak bridge force 29.6 N) and released; its bridge force afterwards has its peak at 440.04 Hz (the design
pitch is 440.00: +0.1 cents), partials at 880.0 and 1320.7 Hz (stretched by the bending stiffness as a stiff string's must be)
and the first longitudinal mode at 2094 Hz, which is the longitudinal speed of the prestressed string, sqrt((EA + T) / mu),
over twice its length; the fundamental's envelope decays with T60 = 2.90 s against the loss fit's 2.88 s; the neighbours G4
and B4 stay silent. `tool/analyze_harp.py` makes these measurements on any run (peak frequency and cents, partials, T60,
displacement, and with `--notes` the pluck size and selectivity of every note of a recording).

**The shipped run (`harp_play.json`, 11270 steps of 2 ms, 8.6 minutes on an RTX 3090 Ti).** 56 notes in 22.5 s, 28 per hand, every
hand using its index, middle and ring. Every note sounded its own string and no other: the plucks displaced the target
4.8-8.1 mm (the left hand's 3rd-octave strings 6.4-8.1 mm, the right hand's 4th and 5th 4.8-6.2; the fingertip raising the bridge
force by 2.4-6 N, 15 N on the short D5 plucked near its end), and no neighbouring string moved more than a millimetre: the only
other strings moving during a note are strings still ringing from their own earlier plucks. Measured on the bridge forces after
each string's last pluck, the fifteen played strings sound at their design pitches to within 0.1 cents (C3 130.82 Hz, E3 164.82,
F3 174.62, G3 196.00, A3 220.01, B3 246.95, C4 261.64, D4 293.68, E4 329.64, F4 349.24, G4 392.01, A4 440.02, B4 493.90,
C5 523.27, D5 587.35) with their partials in place, and their fundamentals decay with T60 = 9.7 s (C3), 7.7 (E3), 7.2 (F3),
6.4 (G3), 5.7 (A3), 5.1 (B3), 4.8 (C4), 4.3 (D4), 3.8 (E4), 3.6 (F4), 3.2 (G4), 2.9 (A4), 2.6 (B4), 2.4 (C5) and 2.2 s (D5), the
loss fit's values to the second decimal: nothing in the time-domain string was tuned to the measurements. The strings cost
34 ms per step when no hand is near them and up to 83 ms during a strum, 46 ms on average; 3126 of the 11270 steps had a string
in contact with a hand. The two hands come within 2.1 cm of each other; every arm and hand link stays clear of the harp's body
(the check is against the convex envelope of the generator's simple frame, which the right wrist link grazes by a few
millimetres at one note, frame 772, within the envelope's margin over the rounded body).
The clips are `output/demo/harp_play.mp4` (three views side by side) and `harp_play_LEFT.mp4`, `harp_play_FRONT.mp4`,
`harp_play_RIGHT.mp4`, each with the sound track of `tool/harp_sound.py`; `harp_play.wav` is the track alone and
`harp_play_sound.json` the body model it came from. The track is simulated, not synthesised: the solver records every string's
force on its soundboard anchor at 48 kHz (`audio.f32`, the bridge force of the simulated string under the fingertip's contact),
and `harp_sound.py` drives a model of the instrument's body with those forces and takes the sound pressure at a microphone 1 m
in front of the soundboard. The body: the tapered soundboard of the layout (1.33 m, 50 to 12 cm wide) as an orthotropic
Kirchhoff plate with its centre bar, thickness 10 to 3 mm, all edges clamped, discretised with Morley triangles (scikit-fem,
2880 elements) and solved for its 400 modes up to 6 kHz; the air of the soundbox (the measured 29 litres) as a compliance on
every mode's volume displacement, and the air plug of the five measured sound holes as the mass it works against, which gives
the harp its T1 / A0 pair; the radiation of the board as a baffled planar source (the Rayleigh integral, every element's
acceleration at its retarded time) plus the sound holes as a monopole. Three constants are calibrated to Le Carrou's
measurements of the Camac's body (its T1 and A0 modes at 152.2 and 168.5 Hz with the strings damped, the uncoupled board and
air frequencies of his identified two-degree-of-freedom model, 162.5 and 166.4 Hz, and that model's drive-point mobility at
the G2 anchor, 4.4e-3 m/s per N at T1): the board's areal mass, 7.5 times the spruce plate's, because the body's first mode
carries the box with it (the model's mobility at the G2 anchor comes out at 4.0e-3 at T1 and 5.0e-3 at A0 against the
identified 4.4e-3 and 0.9e-3: right at T1, five times too mobile at A0); the plate's moduli, scaled so that the board's
first mode sits at 158 Hz, which makes the plate's effective modulus 40 GPa across the grain, a carbon laminate's number, and
the Camac's board is a carbon-fibre laminate with maple veneers, a spruce centre bar and an aluminium bar, as the thesis
describes it; and the cavity's compliance, 1.6 times the rigid box's, standing for the give of the plywood back. The
calibrated model's coupled modes come out at 152.0 and 168.1 Hz, with the measured dampings 2.3 % and 1.4 % on them and 2 % on
the other modes; the plate's higher modes are its own. Measured on the track: the pressure peaks at 0.61 Pa (90 dB SPL)
with an RMS of 0.08 Pa (72 dB) at 1 m, a harp's level in a room; the first second is silence; the notes' levels in the quarter
second after each pluck span 32 dB, the 3rd, 4th and 5th octaves averaging 71, 63 and 68 dB SPL: the body is a resonant
thing and plays favourites among the notes, as a real body does, and the bass carries the most because its strings pull
hardest and sit on the T1 / A0 pair. The plain weighted sum of the forces is still available as `--sound mix`
(`tool/harp_audio.py`). Before step 0 the strings settle for a second under gravity with their losses raised fifty-fold
(`strings.settle`): they are built straight, and released from that shape the 47 strings hummed at -31 dB for a second
before the first note.

```bash
uv run python tool/gen_harp.py --blender /path/to/blender                            # asset/harp: the Blender frame, strings, layout; harp_rest / harp_pluck configs
uv run python tool/gen_harp.py --blender /path/to/blender --plectrum-dir 0.8,0.6,0 --out-name harp_pluck_angled   # the plectrum test
uv run python tool/ik/gen_harp_motion.py --out output/ik/harp                         # the recording, 7 min on the CPU
uv run python tool/bake_hand_motion.py --motion output/ik/harp/motion.npz --out asset/harp
uv run python tool/gen_harp.py --blender /path/to/blender --hands                     # app/config/harp_play.json from the bake
build/release/cs_run app/config/harp_pluck_angled.json                                # 1 min
build/release/cs_run app/config/harp_play.json                                        # 9 min
uv run python tool/analyze_harp.py output/output/harp_play --notes output/ik/harp/notes.json --settle 0.3
EGL_DEVICE=0 uv run python tool/render_harp.py --run output/output/harp_play --config app/config/harp_play.json \
    --sim asset/harp/harp_play_sim.json --out output/demo/harp_play.mp4 --isolated --audio
```

What is prescribed: the hands (the IK recording, 50 frames per second, 10 solver steps each: the fingering, each finger's
closing and the arm's path) and the harp frame; the hands' motion was shaped by the fingertip's measured footprint, the wrist's
limits and the frame's geometry, never by the strings' response. What is
simulated: every string, all the time, including whether and when a string leaves the fingertip, and the sound, which is
the recorded force of the simulated strings on their anchors. What is modelled by one number: the soundboard, which is
rigid here and enters only as the constant end loss Q = 700 of every string; a real harp's body colours the sound through
its own modes, and the clip's track has none of that. The first version of this demo, a 22-string lap harp standing on the
table (53 cm tall), is superseded: a harp is a floor instrument.

## Documents

* `doc/al-ipc-math-spec.md`: the algorithm as implemented, with every deviation from the paper dated and measured.
* `doc/al-ipc-implementation-spec.md`: data model, kernels, the JSON configuration schema (section 5.3).
* `doc/al-ipc-math-spec.md` section 3.7b and the implementation spec: the plastic bending model (a hinge's reference angle
  carries a plastic part, scalar or tensor hardening; `src/fem/bending.cu`, `plastic_update` after every step, its state in
  `ckpt_plastic_<step>.npy`). It ships here as code and specification only, without a demo scene.
* `doc/strings.md`: the vibrating-string module of the harp demo (model, integrator, contact, the strings' data, the configuration and the output).
* `doc/acceleration-inner-rule-and-mu-bound.md`: the two changes that made the wound rods and the resting cards work (inner Newton rule, penalty bound), written as a reproduction guide.
* `doc/references.md`: the papers and repositories referenced.
* The paper: Zheng, Luo, Li 2025, https://arxiv.org/abs/2512.12151 (not included; see `doc/references.md`).

## Layout

```
CMakeLists.txt CMakePresets.json cmake/   build system (presets: release, release-gui, debug, ...)
ext/        vendored HouGeoIO (bgeo I/O), cnpy, warp_svd; FetchContent for the rest
src/        the solver: core, ccd, geometry, scene, gpu, fem, contact, linsys, solver, io; strings (the harp's vibrating strings)
app/        cs_run (headless), cs_view (viewer), config/ (the demo scenes)
tool/       scene generators and analysis scripts (gen_harp / blender_harp / analyze_harp / harp_sound / harp_audio / render_harp for the
            harp; bake_hand_motion bakes any recording into colliders; make_restart_variant also carries a plastic bending state); ik/ (the motion generators), robot/ (the robot model loader),
            render/ (the clip renderer's modules); pyproject.toml at the root declares their Python environment
asset/      meshes and keyframes of the demos
doc/        the math and implementation specifications, the acceleration guide, references
```

`asset/animal_well/fetch.sh` and `asset/trapped_balls/fetch.sh` record where the two large
meshes came from (libuipc's assets and the paper's supplementary repository); the files are
already here.

## License

This project's code, configurations and documents are released under the MIT License (`LICENSE`).
Third-party components keep their own licenses, found in their directories: `ext/cnpy` (MIT),
`ext/warp_svd` (NVIDIA Warp's SVD, Apache-2.0), `src/libculbvh` and `src/ccd/libcuGTE` (see their
`LICENSE` files), `ext/HouGeoIO`; the demo meshes came from the sources recorded in `asset/*/fetch.sh`
and `doc/references.md`, and the robot description under `asset/robot/` belongs to its manufacturers. `THIRD_PARTY_NOTICES.md` lists every
third-party component with its origin and license.
