# Tactile sensing for String_World

Simulated tactile signals for the Sharpa hands of String_World's harp scenes, in the representation Sharpa uses on the
real Wave hand (Tacmap deform maps), computed as a post-process on a finished solver run. The shared implementation is in `String_World/sensors/tactile/backends/fem/`; this directory owns the task configs and curated results.

## Task index

- [harp_sensing](#harp_sensing): reconstruct fingertip signals from a saved harp run.
- [Probe task directory](probes/README.md): one named section and config/asset set
  per runnable probe ID. There are seven IDs; the vibration mute clip is an eighth
  presentation variant of the same simulation.

## harp_sensing

Goal: inspect fingertip contact geometry and reconstructed elastic normal force
while the harp is played. Inputs are a saved `harp_play` run or the fine-sampled
run defined by [harp_fine.json](configs/harp_fine.json). The commands below are
the entry point; [Tests](#tests) describes the source checks and [Limits](#limits)
states what the saved data cannot recover. This workflow is postprocessing.

For an existing harp run, start at the repository root and activate the required
Python environment. Set the input run path to your saved simulation:

```sh
source String_World/env.sh
mkdir -p "$SW_OUT/harp/tactile/out"
"$SW_PY" String_World/sensors/tactile/backends/fem/tactile_from_run.py "$SW_FEM_OUTPUT/harp_play" --out "$SW_OUT/harp/tactile/out/harp_play_tacmap.npz"
"$SW_PY" Rendering/harness/tactile/fem.py video "$SW_OUT/harp/tactile/out/harp_play_tacmap.npz" --out "$SW_OUT/harp/tactile/out/harp_play_tactile.mp4"
"$SW_PY" Rendering/harness/tactile/fem.py sheet "$SW_OUT/harp/tactile/out/harp_play_tacmap.npz" --out "$SW_OUT/harp/tactile/out/pluck.png" --sensor left_ring
```

Needs the solver's Python environment (numpy, scipy, warp, trimesh, matplotlib, imageio); no GPU.

![one pluck](out/harp_fine_left_ring_C3.png)

The left ring finger plucking C3, from a run saved at every 2 ms step (`configs/harp_fine.json`). The stripe is the string
lying across the pad; it deepens as the finger carries the string, then slides toward the fingertip and leaves.
`out/harp_play_tactile.mp4` shows all ten fingertips under the repository's `harp_play` clip, with its sound.

## Results

These are historical measurements imported with the feature branch; the directory
migration did not rerun these simulations or sensor checks. New results go under
`SW_OUT`; committed `out/` files retain the original evidence.

Two runs, both in `out/`. "Contact episode" is a run of consecutive saved frames in which a fingertip's map is non-zero.
Force is contact stiffness times peak depth (the depth definition is explained below).

`harp_play` (the repository's 22.5 s tune, 1128 frames saved every 20 ms): 228 frames with contact, 57 contact episodes.

| Fingertip | Episodes | Strings | Peak depth, median (range), mm | Force, median, N |
| --- | --- | --- | --- | --- |
| left index | 14 | G3 C4 D4 E4 | 0.42 (0.32 to 0.50) | 8.3 |
| left middle | 7 | E3 A3 B3 C4 | 0.45 (0.39 to 0.48) | 8.9 |
| left ring | 7 | C3 F3 G3 A3 | 0.46 (0.40 to 0.48) | 9.2 |
| right index | 8 | C5 D5 | 0.61 (0.48 to 1.14) | 12.1 |
| right middle | 14 | G4 A4 B4 | 0.44 (0.32 to 0.48) | 8.8 |
| right ring | 7 | E4 F4 G4 | 0.46 (0.38 to 0.48) | 9.1 |
| both thumbs, both pinkies | 0 | | 0 | 0 |

The motion plays with the index, middle and ring fingers only, and the maps say the same: the thumbs and pinkies never
read. The right index plays the two shortest strings of the tune and reads deepest.

`tactile_harp_fine` (its first 3 s, 1501 frames saved every 2 ms): six plucks, 201 frames with contact.

| Fingertip | String | Peak depth, mm | Peak level (0 to 255) | Force, N | Duration, ms |
| --- | --- | --- | --- | --- | --- |
| left ring | C3 | 0.48 | 88 | 9.7 | 74 |
| left index | G3 | 0.41 | 73 | 8.2 | 64 |
| left middle | E3 | 0.48 | 89 | 9.7 | 64 |
| right ring | E4 | 0.46 | 80 | 9.2 | 62 |
| right middle | G4 | 0.37 | 64 | 7.4 | 70 |
| right index | C5 | 0.61 | 97 | 12.1 | 64 |

At this time resolution a pluck has 31 to 37 frames. The depth rises for about 30 ms while the finger carries the string,
drops as the string starts to slide toward the fingertip, and ends within one 2 ms step when it leaves (figure above). The
stripe covers 200 to 400 of the pad's 42 000 pixels and is 0.9 to 1.4 mm wide. After two of the six releases the string
brushes the same finger once more, for a single 2 ms frame (0.05 and 0.10 mm).

## Probe tasks: what touch tells and a camera does not

[tasks/README.md](probes/README.md) indexes the individual scenes built for touch.
One Sharpa fingertip (the right index of the harp bake, cut out as a rigid
keyframed collider) follows a scripted path against a few strings. Each scene is built so the picture is the same across
its cases and the tactile reading is not. Every run is saved at each 2 ms step; clips are in `out/share/task_*.mp4`.

The seven `tasks/assets/*/probe_kf.npy` motion files are generated inputs, not
shipped in Git. From the repository root, regenerate the selected task before
running (this requires the FEM harp assets and the Python dependencies above):

```sh
source String_World/env.sh
"$SW_PY" tasks/daily_life/harp/tactile/probes/gen_string_task.py tension
(cd "$SW_FEM" && "$SW_CS_RUN" "$SW_OUT/harp/tactile/probes/inputs/tension.json" --output "$SW_FEM_OUTPUT/tactile_task_tension")
mkdir -p "$SW_OUT/harp/tactile/out"
"$SW_PY" String_World/sensors/tactile/backends/fem/tactile_from_run.py "$SW_FEM_OUTPUT/tactile_task_tension" --out "$SW_OUT/harp/tactile/out/task_tension_tacmap.npz"
"$SW_PY" Rendering/harness/tactile/probes.py tension
```

| Task | What differs | Tactile reading |
| --- | --- | --- |
| `tension` | three strings that look the same, at 100, 200, 400 N, each pressed 4 mm | force 3.4, 6.6, 12.5 N; peak depth 0.19, 0.35, 0.57 mm |
| `thickness` | diameters 0.5, 1.5, 3.0 mm at the same tension | stripe 4, 6, 11 pixels wide at half its peak |
| `count` | the fingertip sweeps across five strings 12 mm apart | five separate peaks in the depth trace |
| `two_strings` | one press on two strings 7 mm apart, then on one | two stripes 75 pixels apart, or one |
| `vibration` | the same light touch on a silent string and on one plucked a second earlier | silent: steady 0.24 mm, 0.1 N; ringing: contact breaks and returns 24 times in 0.4 s, up to 3.3 N |
| `vibration` (mute clip) | the finger presses the ringing string to damp it | the reading stops flickering (standard deviation 0.126 mm to 0.005 mm) |
| `loudness` | one string plucked from 2, 4 and 8 mm | force before release 4.1, 7.0, 12.5 N; the ring that follows is 1.6, 2.6, 4.6 N rms at the bridge |
| `slip_off` | the pad presses a string and slides along it | the stripe travels 82 pixels across the pad toward the fingertip, then contact ends |

Two things learnt building them. A pluck made by pulling the finger away must clear the string within one solver step: a
string let go from 8 mm reaches 12 m/s, and a slower finger stays in its way and damps it (the first version rang less the
harder it was plucked). And a string has at most 256 nodes, so a 1 m string has nodes 3.9 mm apart instead of 3 mm.

## Force

`tacmap.npz` also holds the normal contact force of the strings on each fingertip: `force_N` (frames, 10, 3; world frame),
`force_normal_N`, `force_point_m` (where it acts) and `nodes_in_contact`. It is the string module's own rule applied to the
saved state: every node within `r + offset` of the fingertip's collider is pushed along the line from its nearest surface
point with `k (r + offset - d)`, and the finger gets the opposite. It is the elastic normal part only. The solver also
applies a damping term in the normal velocity and Coulomb friction; both need velocities it does not save, so there is no
tangential force here.

Checked against two records that neither the ray caster nor the penalty rule has a part in (`String_World/sensors/tactile/backends/fem/tests/test_force.py`):

| Reference | Force output | Reference value | Ratio |
| --- | --- | --- | --- |
| the solver's bridge force (`audio.f32`) during three static holds, scaled by the lever | 4.1, 6.6, 12.3 N | 4.1, 6.7, 12.0 N | 1.00, 0.99, 1.03 |
| tension times the string's bend, three tensions | 3.4, 6.6, 12.5 N | 3.1, 6.2, 12.0 N | 1.09, 1.06, 1.04 |

The force points back along the press direction (cosine 0.995). `k` times the peak depth of the image is close to this
force when nodes are 3 mm apart (median ratio 0.92 to 0.96 over the runs) but overstates it for a coarsely discretised
string: 4.5 times on the 1 m bass string of the vibration task, where the chord between nodes 3.9 mm apart sags into the
pad while the nodes themselves barely touch. Use `force_N` for force and the image for geometry.

## Tacmap

Sharpa's tactile simulator is Tacmap (Su et al., "Tacmap: Bridging the Tactile Sim-to-Real Gap via Geometry-Consistent
Penetration Depth Map", arXiv:2602.21625; code: sharpa-robotics/sharpa-tacmap, Isaac Lab only; the paper's MuJoCo version is
not released). It does not simulate the elastomer deforming. It computes, per pixel, how deep an object reaches into the
undeformed pad: the "deform map", one 240 x 240 uint8 image per fingertip. On the real hand a learned encoder
(sharpa-robotics/sharpawave-deform-encoder) maps the tactile camera's image to the same deform map, so simulation and
hardware meet in that representation.

The original sensor (`tacmap_sensor/sharpa_tacmap_vbts.py`) does four things per step, all reproduced in `tacmap.py`:

1. Sensor map: a 240 x 240 grid of points and outward normals on the pad, in the fingertip's elastomer frame (one map for
   the four fingers, one for the thumb; about 0.1 mm per pixel). Copied to `assets/sharpa/` with Sharpa's licence.
2. One ray per pixel from the surface along the inward normal, up to 15 mm; the hit distance is the pixel's depth.
3. Inside test: a second ray cast back from just before the hit; a pixel whose start point is not inside the object reads zero.
4. Quantisation (below 0.5 mm one level per 0.005 mm, above it one per 0.03 mm, capped at 255, about 5.15 mm), then a
   9 x 9 Gaussian blur (sigma 1.5).

## What is different here, and why

**A post-process, not a sensor in the loop.** The hands are keyframed colliders and nothing reads the tactile signal during
the run, so the maps are computed afterwards from the saved string nodes (`strings_<step>.npy`) and the hands' keyframes.

**Strings are intersected analytically.** A string is a chain of capsules through its nodes, with its own radius
(0.25 to 1.48 mm). A triangle-mesh target with the original's two-pass test is there too (`MeshTarget`) and agrees with the
analytic path to under a micron; it is not yet wired to a scene with FEM bodies.

**The sensing surface is the collider moved outward by the contact offset.** The string module never lets a string into a
collider: it pushes a node away once its axis is within `r + offset` of the surface, with `f = k (r + offset - d)`
(`offset` 0.5 mm, `k` 2e4 N/m). Plain Tacmap on the collider would read zero for every pluck. With the surface moved out by
`offset`, what reaches into it is the string's own surface, and the peak depth is that same `r + offset - d`: contact force
over contact stiffness at a node, plus the sag of the straight chord between nodes 3 mm apart (0.05 mm typical). A 0.4 mm
reading is an 8 N pluck. This is the solver's contact stiffness, not the real elastomer's: the maps are consistent with the
simulation, and their scale against a real Wave pad is not calibrated.

**Pixels are snapped onto the collider the solver uses.** Sharpa's map lies on the pad of the current Wave model
(`elastomer.STL`, 0.001 mm median distance). The robot description in this repository carries an older pad
(`elastomer_HB1_*.STL`) that stands 0.5 mm (fingers) to 1.1 mm (thumb) proud of it, and the bake decimates it. Each pixel is
therefore moved along its own normal onto the baked collider; the pixel grid and the ray directions stay Sharpa's.

**Pixels ride their collider triangles.** Between keyframes the solver moves collider vertices linearly, which is not a
rigid motion of a fingertip: a rigid fit is off by up to 0.08 mm during a pluck, a fifth of the signal. Each pixel is
attached to the triangle under it, so it is where the solver's surface is at every step.

## Files

Shared implementation paths in this table are relative to
`String_World/sensors/tactile/backends/fem/`; task paths are relative to this directory.

| File | Content |
| --- | --- |
| Solver: `tacmap.py` | sensor maps, quantisation, blur, capsule-chain and mesh targets, exact point-to-mesh distance |
| Solver: `raycast.py` | first hit and closest point on a triangle mesh with NVIDIA Warp (CPU by default, `TACTILE_DEVICE=cuda:0`) |
| Solver: `hand.py` | the ten fingertips of a run as sensors: registration, snapping, the offset surface |
| Solver: `tactile_from_run.py` | run directory to `tacmap.npz` |
| Solver: `view.py` | contact sheet of one pluck; video of all fingertips, optionally stacked under a rendered clip |
| `String_World/sensors/tactile/backends/fem/tests/` | the test scripts below, and `test_force.py` (Force, above) |
| `tasks/` | probe-task generator, per-task clip maker, assets and configs |
| `make_clips.py` | slow-motion and 3D clips of the harp plucks |
| `configs/harp_fine.json` | the first 3 s of `harp_play` saved at every step |
| `out/` | `harp_play_tacmap.npz`, `harp_fine_tacmap.npz`, the figure and the clip |

`tacmap.npz`: `deform` (frames, 10, 240, 240) uint8; `depth_mm` (frames, 10), the deepest pixel before quantisation;
`area_px` (frames, 10); `string` (frames, 10), index of the string that reaches deepest, -1 for none; `force_N`,
`force_normal_N`, `force_point_m`, `nodes_in_contact` (see Force); `steps`, `time_s`,
`sensors` (left then right; thumb, index, middle, ring, pinky), `strings`, `valid` (10, 240, 240), `offset_m`,
`stiffness_N_per_m`.

## Tests

### Reproduce the short and full contact checks

From the repository root, set `SW_OUT` to an absolute external directory,
run `python3 -B tasks/run.py harp --setup` and choose an available GPU.
Use a new output directory for each simulation.
The 3 s test keeps every solver step. The full score saves one in ten.

```sh
export SW_PY="$SW_OUT/envs/fem/bin/python"
source String_World/env.sh
sensor=String_World/sensors/tactile/backends/fem
work="$SW_OUT/harp-contact"
mkdir -p "$work"
cfg="$PWD/tasks/daily_life/harp/tactile/configs/harp_fine.json"
(cd "$SW_FEM" && "$SW_CS_RUN" "$cfg" --output "$work/fine")
"$SW_PY" -B "$sensor/tactile_from_run.py" "$work/fine" --out "$work/fine.npz"
"$SW_PY" -B tasks/daily_life/harp/tactile/compare.py --fine "$work/fine.npz" --exact
"$SW_PY" -B "$sensor/tests/test_against_solver.py" "$work/fine" "$work/fine.npz"
```

For an existing `harp --variant performance` run, set `RUN` to the directory
containing its receipt. The last command reports the failed full-score checks
and exits with status 1 on the reference build.

```sh
"$SW_PY" -B "$sensor/tactile_from_run.py" "$RUN/run" --out "$work/full.npz"
"$SW_PY" -B tasks/daily_life/harp/tactile/compare.py --full "$work/full.npz" --exact
"$SW_PY" -B "$sensor/tests/test_against_solver.py" "$RUN/run" "$work/full.npz"
```

The full score has 228 sensor-frames in contact. The right index on D5 at
steps 4250, 4270 and 8450 exceeds the 20 µm depth tolerance. Step 4270 also
exceeds the 250 µm axis-to-node tolerance. The ray depth at that step exceeds
the string diameter, outside the range of the chord model. These samples come
after the first 3 s. See [the measured values](../../../../SAFETY_CHECK.md#竖琴).

### Check all seven probes

After `python3 -B tasks/run.py harp --variant probes --reuse-device`,
set `PROBES` to its run directory. Use the same `sensor` and `SW_PY` as above.

```sh
"$SW_PY" -B tasks/daily_life/harp/tactile/compare.py --probes "$PROBES" --exact --out "$work/probes.json"
"$SW_PY" -B "$sensor/tests/test_force.py" "$PROBES/fem" "$PROBES/harp/tactile/out"
```

The first comparison checks all fields, including the mask where force points
are undefined. `depth_only` counts image contacts without a loaded string
node. `force_only` counts loaded nodes without a contact on the sensor grid.
Both can occur because the sensor samples rays and the FEM solver samples
nodes. The second test compares force with the soundboard load and string bend.

### Original short-run measurements

The original branch reports the checks below as passing. Numbers are from
`output/tactile_harp_fine` (1501 steps, six plucks, 201 sensor-frames in contact).
They are not new results from this migration. Invoke these scripts from the
repository root with the sensor environment and required saved runs.

`python String_World/sensors/tactile/backends/fem/tests/test_closed_form.py` (no run needed)

- Quantisation equals Sharpa's formula; all 256 levels round-trip. The blur equals torchvision's `GaussianBlur(9, 1.5)` on
  uint8 to within one level (checked in an environment that has torchvision; the solver's does not, and the test skips it).
- A cylinder pressed to a known depth into a flat patch: the depth profile matches the closed form to 1e-16 m, for four
  radius and depth pairs.
- The analytic capsule against the same capsule as a mesh through the two-pass path: 0.9 um. A bent chain against ray
  marching: 0.2 um.
- A 5 mm ball pressed 0.4 mm into Sharpa's index-finger map: 0.4 um from the closed form, 442 pixels in contact against 443.
- A ball inside the finger, behind the surface, is hit by 3666 rays and reads zero (the inside test). A ball 0.5 mm clear
  of the pad reads zero.

`python String_World/sensors/tactile/backends/fem/tests/test_registration.py <run_dir> [--sharpa-assets <sharpa-urdf-usd-xml clone>]`

- The elastomer link poses of `motion.npz` reproduce the keyframed collider vertices to 6e-8 m, for all ten fingertips.
- Pixels stay on the moving collider between keyframes to 0.5 um (the rigid fit: 82 um).
- The sensing surface is 0.5 mm from the collider for 90% (thumb) and 93% (fingers) of the pixels and never farther; the
  rest are in the groove where the pad meets the shell around it.
- Rays point into the finger for every pixel. Every finger pixel and 99.7% of the thumb's have collider under them.

`python String_World/sensors/tactile/backends/fem/tests/test_against_solver.py <run_dir> <tacmap.npz>` (references computed without the ray caster)

- Non-zero maps occur only in steps where the solver's `stats.csv` reports string contact: 201 of 201.
- Peak depth equals the deepest `r + offset - d` along the string's axis, by exact point-to-triangle distance: median
  difference 1.9 um, 95% under 14 um, largest 25 um, for depths of 82 to 485 um (140 sensor-frames with the deepest point
  over a pixel). In the 34 sensor-frames where the string is leaving over the fingertip, past the map's edge, the map reads
  less (down to -223 um) and never more than 9 um above.
- Force: `k` times the node gaps against `T |bend|`, the force the string's tension needs to hold its kink at the finger:
  median ratio 1.10, quartiles 1.08 to 1.14, over 1.6 to 12 N. Depth rises with that force (Spearman 0.86).
- The stripe runs along the string (median 0.5 degrees off, 95% under 1.3) and is as wide as the string's chord at that
  depth (median ratio 0.94): 0.9 mm for the thinnest string plucked (radius 0.53 mm), 1.4 mm for the thickest (1.05 mm).
- Time alignment: saved step N goes with the collider at keyframe N / substeps. One solver step (2 ms) early or late turns
  a 0.7 N rms force residual into 10 N.
- Negative controls: both thumbs and both pinkies read zero for the whole run and have no string within reach; with the
  strings moved 3 mm off the pad, none of 101 contact frames reads anything.

## Limits

- The depth scale is the solver's penalty stiffness, not a measured elastomer (above). No comparison against Sharpa's own
  implementation has been run: their repository ships press trajectories but no reference output, and Isaac Lab is not
  installed here.
- Only strings are sensed. Contacts with FEM bodies (cards, dropped objects) need `MeshTarget` wired to `x_<step>.npy` and a
  check of what gap the main contact solver leaves; not done.
- The map covers the pad. A string that slides onto the fingertip's cap, as at the end of most plucks, leaves the image
  while still touching the finger.
- `harp_play` is saved every 20 ms and a pluck lasts 62 to 74 ms, so its maps have three or four frames per pluck (228 frames
  with contact of 1128). `configs/harp_fine.json` saves every step.
- One pluck in `harp_play` reads 1.14 mm (right index on D5, the short string the solver's README already lists as its
  hardest pluck): beyond 0.5 mm the string's surface is inside the collider itself.
