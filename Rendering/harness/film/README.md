# Rendering the STRING films

[Compare six shots](index.html) · [Project film](https://excitedbutter.github.io/STRING_web/) · [Cycles stills](shot.py) · [Rendering tools](../../README.md)

Open `Rendering/harness/film/index.html` in a browser from a local checkout. Pick a scene to compare its materials on the left with the physical field on the right. The two panels start at different times in the same clip. Click a picture to play or pause, or step one frame at a time with ±1. The viewer loads the published clips by default and also accepts a local copy of the selected MP4. GitHub previews the HTML as source.

To make a still from a scene, start with the [Blender example](#blender). To check a contact, [align the camera, source frame and measurements](#replay) before changing the view.

## Six source clips

For the current feature, use the [frame map](../../../tasks/README.md#locate-a-physical-sample-in-the-feature).
The pour changes views during one continuous motion and the room shot
of the harp is shorter. [edits.py](edits.py) reads luminance from existing
clips in memory and checks the aligned and time-shifted samples.

For a simulated deformable mesh, [registration.py](registration.py) aligns
corresponding vertices with a recorded pose using only a proper rotation and
translation. The [paper-plane example](../../../tasks/daily_life/paper_plane/README.md#place-a-deformed-sheet-on-the-recorded-path)
keeps both sets of positions and compares their projected outlines. Use
the original solver positions for physical measurements.

Use the [task map](../../../tasks/README.md#six-string-world-shots) to find
the scene, source clock and available physics for each clip. From the checkout
root, run the read-only reference check with Python and FFmpeg.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py paper_plane --variant film --setup
python3 -B tasks/run.py paper_plane --variant film --check
python3 -B tasks/run.py paper_plane --variant film
```

[check_clip.py](check_clip.py) checks the edition, byte digest, decoded YUV
frames, timestamps and three frame anchors in memory. It writes a JSON report.
Each task's `shot.json` also stores the complete primary readout in
`panel_frames`. Rows start with the zero-based frame and follow the label
order in `field_readout`. The six tables cover 894 frames. The reader
checks ordering, length and digest. With the production records available,
the [source checks](../../../tasks/check_shots.py) compare every entry
against its original value. Panel text is transcribed evidence. The decoder
does not infer numbers by reading text pixels.
Use `--film-root DIR` for an offline collection. `--records-root DIR` additionally
reads original production records if separately available. Neither step solves
a scene or renders new frames.

Frames start at F0 in each standalone clip. The table gives a suggested material frame, the onset of the diagnostic readout and a suggested field frame. The project film has its own edit timeline.

| Clip | Frames | Material | Readout starts | Field | What color represents |
| --- | ---: | ---: | ---: | ---: | --- |
| [Paper plane](https://excitedbutter.github.io/STRING_web/media/w2/air.mp4?v=e315a033267f) | 393 | 146 | 236 | 315 | Relative tracer concentration |
| [Pouring water](https://excitedbutter.github.io/STRING_web/media/w2/liquid.mp4?v=0534b4a09c19) | 335 | 124 | 212 | 268 | Particle speed |
| [Card shuffle](https://excitedbutter.github.io/STRING_web/media/w2/cards.mp4?v=a6a37efa2563) | 360 | 134 | 192 | 288 | Resultant contact force per node |
| [Bread](https://excitedbutter.github.io/STRING_web/media/w2/bread.mp4?v=61df0d4a40c0) | 361 | 134 | 252 | 289 | Fraction of neighbor bonds broken over time |
| [Packing snow](https://excitedbutter.github.io/STRING_web/media/w2/snow.mp4?v=d46a0fbfd854) | 341 | 127 | 212 | 273 | Relative packing density |
| [Harp](https://excitedbutter.github.io/STRING_web/media/w2/harp.mp4?v=1690bae11542) | 552 | 205 | 344 | 442 | Distance from the resting string centerline |

The six web clips contain 2,342 frames in total. Each is a silent 1280 × 720 H.264 video at 30 fps with YUV 4:2:0 sampling. The settings below come from the scene scripts and shot configurations. Each task README describes the available backends, experiments and replay data.

### Contour checks

The [reader](contours.py) works on an existing clip. It never writes
frames. The [task entry point](../../../tasks/README.md#compare-projected-geometry-to-existing-clips)
projects scene geometry onto a 1280 × 720 image. At each probe it
samples luminance along the contour normal. A sample counts when a
four-pixel span centred within ±3 px of the prediction changes by at
least 30 on a 0–255 scale. Two control probes repeat the test 24 px
to either side. The outer 31 px are excluded to keep both controls
in bounds. Compare fractions within the same shot. Nearby strings,
text, highlights, shading and motion blur can all affect them.

For projected line segments the report includes two estimates. `fraction`
gives every probe the same weight. `length_fraction` weights a probe by
its share of the projected segment length. This keeps a highly subdivided
area of a mesh from dominating the score. Use the corresponding
`length_shifted_minus_24_px` and `length_shifted_plus_24_px` as controls.
Both estimates only cover segments that generated probes in bounds.

| Scene | Samples and omissions |
| --- | --- |
| Knife | Outline of the 26 blade cross sections. A foreground particle within a projected radius of 1.5 mm puts that probe in a separate occluded group. Omit the 12-frame fade. |
| Pour | Fitted beaker and tube rims and tangent lines. Omit the 12-frame fade and covered areas of the annotations. The source clip was also used to fit this camera. |
| Plane | Projected paper, dryer housing (`dryer`) and its separate physics mesh (`dryer_collider`). Frames 182–233 contribute dryer samples only. |
| Shuffle | Outer boundary of the union of all projected card faces. Internal seams and hidden edges do not contribute. |
| Snow | Union of convex hulls of individual hand and pad links. Arm links are excluded. The snow itself may hide parts of this outline. |
| Harp | Centre lines of the 47 strings during the first 330 room frames. The fade and the sound close-up have different clocks and are excluded. |

### Camera tracks

The [numeric camera reader](camera.py) uses the task presets for
[cards](../../../tasks/daily_life/shuffle/camera.json), [snow](../../../tasks/daily_life/snowball/camera.json)
and [the harp room](../../../tasks/daily_life/harp/camera.json). It interpolates position,
target, focus point, focal length, aperture and shift with smoothstep on
the 30 Hz edit clock. These are the recorded presets. Command-line lens
overrides and later edits may affect the final appearance.

The [air trajectory](../../../tasks/daily_life/paper_plane/README.md) supplies a
projection for each of 393 recorded camera samples. The [liquid
trajectory](../../../tasks/daily_life/water_pour/README.md#compare-the-estimated-camera-against-the-published-clip)
uses 215 estimated views across 347 layers. Its contour check reads the
published clip and compares displaced control samples. Keep these fitted
views separate from original production controls.

In `trajectory.npz`, multiply `camera_projection[f]` by the homogeneous point
`[x, y, z, 1]` in world metres. Divide the first two coordinates by the
positive third coordinate to obtain pixel coordinates from the top left
of the 1280 × 720 frame. The projection includes the shift. The sensor is
36 mm wide. See `shot_camera` in the [knife reader](../../../tasks/daily_life/bread/README.md)
and `camera` in the [plane reader](../../../tasks/daily_life/paper_plane/README.md)
for their separate clocks and layouts. A liquid display mask alone cannot
recover the liquid camera.

### Paper plane · Volume and shell

Frame the outlet, jet and edge of the paper from the side. Give the dark gray outlet a separate fill light. Reconstruct the tracer volume per frame in OpenVDB. Density controls extinction and a separate channel stores relative concentration. Start with red tracer to show the flow direction. Switch to concentration at F234, keeping the triangulated paper surface and outline visible. At F236 add the comparison of surface normals, aerodynamic force and gravity.

During the slow motion from F234 to F392, output frame `f` maps to simulation time `1.06 + (f − 234) / 360` seconds. Read concentration, air speed and aerodynamic force from their individual channels. Use the solver log to check fluid–structure coupling residuals. See [AERO](../../../String_World/solvers/AERO/README.md).

### Pouring water · Transmission and particles

Use [the water task](../../../tasks/daily_life/water_pour/README.md#compare-a-fresh-pour-in-the-original-views)
to compare a new particle cloud with the recording at the same cameras.
[Projected distance](particles.py) compares sorted coordinates in eight
directions. It remains defined when particles change order or the two
samples have different sizes. Inspect the particle counts separately.

Put bright and dark reflectors on opposite sides of the glass. Let the highlight follow the rim and focus on the landing point of the stream. Show the continuous surface in the material view. Keep the glass, lights and camera fixed for the field view and instance spheres at the recorded particle positions. The particle script defaults to a display radius of 0.34 mm and scales speed with `clamp(|v| / 1.5 m·s⁻¹, 0, 1)`.

Read signed distances and crossing records separately at the cup wall. The vorticity view uses a 5 mm axial slice and a 2 mm grid. Changing the visible radius changes the silhouette. Keep the collision radius independent. The [glass close-up](../pipette/README.md) shows the glass and liquid surface as separate layers.

### Card shuffle · Contact on both sides of a shell

Use a low angle to preserve the white edges and gaps between cards. Keep the wrists near the top of the image. Start with the printed surfaces of all 54 cards. Map nodal contact force `F` onto a fixed logarithmic range of `0.02–3 N` with `clamp(log(F / 0.02) / log(3 / 0.02), 0, 1)`. Assign the lowest color to values below the lower bound. Normalize the simulation nodes before interpolating onto the subdivided mesh. Both faces share the scalar.

The lower-left side view shows the exclusion zone and the lower-right curve tracks minimum separation. Check spacing, contact thickness and edge–face intersections together. Read peaks from the original field wherever colors saturate. See [shuffle](../../../tasks/daily_life/shuffle/README.md).

### Bread · Grain and damage near the cut

Use distinct particle colors for crust and crumb. Drive fine grains with neighborhood weights from the rest state to keep crumbs aligned with the recorded motion. Track the blade and light the cut from the side. Cap the color scale at a historical broken-neighbor fraction of 0.40. Fade in over fractions of 0.015–0.07 and fade out 14–24 mm from the cutting plane so the intact loaf retains its material.

Log cut depth, resultant blade force and broken-neighbor fraction independently. The original inspection found a few crumbs overlapping the tool, so this image cannot establish zero penetration. See [bread](../../../tasks/daily_life/bread/README.md).

### Packing snow · Fine detail that follows the material

Place diffuse white snow on a dark table. Anchor grain and glints in rest coordinates. For stationary particles the display reuses the previous positions, radii and orientations. For snow moved by the hands, it follows the saved particle states and keeps loose grains in view. Relative density shows compaction between the palms. A section reveals motion near each palm.

Read normal gap changes, slip and plastic volume ratio from the underlying records. State how you select particles moving with the hand for a momentum comparison. The display filter changes the apparent boundary. Use the contact data for collision checks. See [MPM](../../../String_World/solvers/MPM/README.md).

### Harp · Thin tubes, displacement and audio timing

Sweep an octagonal tube along each sampled string centerline. Begin with the string colors and switch to `|x − x₀|`, capped at 6 mm by default. Maintain contrast against the wood so the point where the fingertip leaves the string is easy to see.

The shape cache runs at 50 Hz. The default clip starts at source frame 36, so output frame `f` maps to source position `36 + 50 f / 30`. Estimate pitch from the high-rate acoustic signal, compare the fundamental with `√(T/μ)/(2L)` and check drift at the fixed ends separately. The 30 fps pictures show only the motion envelope. See [harp](../../../tasks/daily_life/harp/README.md) and [string modes](../../../String_World/sensors/audio/string_modes.py).

<a id="replay"></a>
## Choosing a shot

| Question | How to check | Starting point |
| --- | --- | --- |
| Is motion aligned? | Read the root pose, joints and object transforms from one state. Lock the camera for the start, contact and release frames, then orbit to inspect occlusions. | [MuJoCo and Blender replay](../replay/README.md) · [WebGL 2](../../viewers/mesh.js) |
| When does the gripper make contact? | Cut from the full scene to the equipment, contact and a return view. For surgery, keep full-body and detail views tied to the grip-force trace by frame number. | [Surgery viewer](../../../tasks/daily_life/surgery/README.md) |
| Is the shirt bunching under the arm? | Check the cuffs, shoulders and print from the front, then inspect the underarm from below and to the side. Turn off the fabric normal map and inspect the silhouette. | [Cloth](../../../tasks/daily_life/cloth/README.md) · [Track the fabric](#fabric-check) |
| Does the red liquid change color? | Lock transmission, absorption and exposure. Keep the Sharpa hand, bench and background. Use a separate diagnostic render for false-color speed. | [Cell culture](../../../tasks/daily_life/cell_culture/README.md) · [Reflections and transmission](#glass-check) |
| Does the ball slip or a foot slide? | Keep body, feet and hoop in a wide shot and check release and entry from the side. Share the ball trajectory and source frames across cameras. Label source rate and playback speed in slow motion. | [Basketball](../../../tasks/Olympics/basketball/README.md) · [Film chapter](https://excitedbutter.github.io/STRING_web/?chapter=olympics) |
| Do touch and sound match the image? | Match finger identity and timestamp to the hand close-up. Map source events to audio samples before muxing. Identify Foley and solver-generated acoustics separately. | [Touch](../tactile/README.md) · [Audio](../audio/Audio_for_Embodied_Manipulation.md) |
| Is a comparison fair? | Keep each column, lens and crop consistent. Show human demonstrations, simulation and hardware, then trial count, success rate and duration. Phase-align the motion and report statistics from independent records. | [Results](https://excitedbutter.github.io/STRING_web/?chapter=results) |

### How the project film combines shots

- [Real Application](https://excitedbutter.github.io/STRING_web/?chapter=deployment) places a 1920 × 960 picture below a 120 px title area on a 1920 × 1080 canvas. Both panes use the same source frame. A detail cut changes the crop on the right.
- [Simulator Self-Evolution](https://excitedbutter.github.io/STRING_web/?chapter=self-evolution) shows constraints, failures, candidate code and reruns in sequence. [String World’s `--film` experiment](../../../String_World/harness/self_evolution/GUIDE.md#reproduce-the-four-chains) checks candidate equations over three rounds and exports numerical reports and WAV samples. The [presentation harness](../self_evolution/) is separate. The four simplified chains are teaching examples. Their checks make no claim about physical robot performance.
- [Agent](https://excitedbutter.github.io/STRING_web/?chapter=agent) pairs actions with solver records. Annotations follow source events while code and interface animation use edit time.
- [Results](https://excitedbutter.github.io/STRING_web/?chapter=results) scales each of three views to 416 × 234. Four pages show ten tasks in groups of 3, 3, 3 and 1. The [hardware overview](https://excitedbutter.github.io/STRING_web/?chapter=rollout) plays them side by side.
- Master version 23 has 9,538 images at 30 fps and 1,600 audio samples per frame at 48 kHz. Edit on integer frames and sample indices before converting to seconds. The mixed 24 and 25 fps compilation uses a 120,000 Hz timebase with 5,000 and 4,800 ticks per frame respectively.

<a id="blender"></a>
## A still in Blender

Run these commands at the repository root. They use Blender 4.3 in background mode with the [Studio device selector](../studio/README.md). Cycles prefers CUDA. Append `--device CPU` to the script arguments for a CPU comparison. First render a known linear ramp to check lighting and color management.

```sh
export SW_OUT="$HOME/string-results"
blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
  -P Rendering/harness/film/shot.py -- --swatch --profile preview
```

Open `$SW_OUT/Rendering/preview-00001.png`. For your own scene, choose a frame with an active camera. The next example expects `SCENE` to point to the file and a mesh named `Deck` with a per-point float attribute `contact_N` on the base mesh.

```sh
blender -b --disable-autoexec "$SCENE" --python-exit-code 1 \
  -P Rendering/harness/film/shot.py -- --profile tile --frame 193 \
  --out "$SW_OUT/Rendering/deck.png"
blender -b --disable-autoexec "$SCENE" --python-exit-code 1 \
  -P Rendering/harness/film/shot.py -- --profile tile --frame 193 \
  --field Deck contact_N 0.02 3 --log --out "$SW_OUT/Rendering/contact.png"
```

Check the frame offset first. F192 maps to Blender frame 193 only if the sequence is one-to-one and Blender starts at 1. The script keeps the lights, transforms and camera. It temporarily replaces the material on the selected mesh and leaves the saved scene unchanged. It reads existing attributes. Prepare volumes, particle selections, neighborhood interpolation and local damage masks in the source scene. Use a new output path outside the repository for each render.

| Profile | Pixels | Sample cap | Adaptive threshold | Total / diffuse / glossy / transmission bounces | Use |
| --- | --- | ---: | ---: | --- | --- |
| `preview` | 640 × 360 | 32 | 0.08 | 10 / 3 / 8 / 10 | Camera and color ramp |
| `tile` | 1280 × 720 | 128 | 0.03 | 16 / 3 / 8 / 16 | Starting point for the six clips |
| `still` | 1920 × 1080 | 256 | 0.02 | 24 / 3 / 8 / 24 | Material inspection |
| `film` | 1920 × 1200 | 128 | 0.03 | 16 / 3 / 8 / 16 | 60 px of crop room above and below |
| `focus` | 1920 × 1080 | 28 | 0.042 | 10 / 2 / 3 / 9 | Equipment and gripper details |
| `fabric` | 1920 × 1080 | 10 | Fixed | 4 / 1 / 2 / 4 | Cloth and silhouettes |
| `glass` | 1920 × 1080 | 14 | Fixed | 13 / 2 / 4 / 12 | Layered glass and red liquid |

The first four profiles use Cycles, AgX Medium High Contrast and OpenImageDenoise. The last three preserve the scene’s color management. All profiles produce one RGB PNG with motion blur and the compositor disabled. Try `--width 640 --samples 8` for a quick preview. Individual shots have further adjustments. Reproducing a specific shot also requires its geometry, textures, caches and camera.

Start a new camera with a 36 mm horizontal sensor, a 50 mm lens and f/4. Focus on the interaction. Inspect contact with a locked camera before adding movement. Keep one scene-linear RGB ramp and a fixed scalar range throughout the shot. Logarithmic mapping needs a positive lower bound. Read quantitative values from the data files because lighting and color transforms affect the image.

## Using geometry to explain a change in the image

<a id="fabric-check"></a>
### Track folds as the arms move

Use `fabric` to inspect arm lift, arm lowering, hem adjustment and release. In a standing pose, mark the front of both armholes and record the triangle IDs on the fabric midsurface. Track these triangles in each frame and project each region’s center into the current camera for a close-up. This keeps the same patch in view as the body turns or the camera moves. If topology or indexing changes between versions, establish correspondence in material coordinates first.

1. For each interior edge in the region, use consistent winding to compute adjacent unit normals `n₁` and `n₂`. The fold angle is `2 × asin(min(1, ‖n₁ − n₂‖ / 2))`. Multiply by `180 / π` for degrees.
2. Track the 95th percentile of these angles per side and frame. Review peaks from the front and side. A lower value means gentler local bending. Check that the shoulders, print and hem still move naturally.
3. Smooth only the local correction in torso coordinates. Keep binding and seams attached to the same material points. Reopen the scene and check both thickened fabric layers for self-intersection. Include seams when testing against the body. Frame checks cover sampled instants only.

<a id="glass-check"></a>
### Separate reflections from changes in liquid color

Use `glass` and fix the materials, lighting, exposure and color transform. Check the liquid shader and node tree for animation before reviewing the film. When fingers obscure the vessel, the visible liquid may consist mostly of a top surface reflecting an overhead light.

1. Project the liquid mesh through the film camera. Use face IDs to separate the sides and top. Keep the nearest liquid surface per pixel and exclude fingers, labels and other opaque occluders by depth. Define sampling regions from geometry alone.
2. Decode with the film’s declared color matrix. For each region, record the visible pixel count, median of `R − max(G, B)` and fraction of positive values. Mark empty regions as hidden. Keep the records separate to check narrow gaps between fingers.
3. A positive difference indicates red dominance on screen. When the top brightens, inspect the side and light reflections in that frame. The projection omits refraction through glass, so errors are possible near the silhouette. Color differences alone cannot establish that shader parameters stayed constant.

## Comparing sound over identical pictures

The [ball and tabletop scenes](../../../tasks/AUDIO.md#task-index) use two views. The front camera hides the landing point. All sounds in one group share that picture. A side or overhead camera shows the actual landing point or drop order for each trial. Listen to the front clip before checking the corresponding verification view.

The [paired-view script](../audio/paired_views.py) renders the common front image once. The [listening controls](../audio/stereo.sh) copy the video stream and mute, average the two channels into both ears or swap left and right. Compare video packets, check decoded silence for zero samples and verify channel equality for mono. Cross-check the swapped channels against the original audio.

Try the included drop clips with FFmpeg on the CPU. Choose a fresh external `SW_OUT`.

```sh
export SW_OUT="$HOME/string-results/listening"
bash Rendering/harness/audio/selfdrop_controls.sh
```

Compare the `_mute`, `_mono` and `_swap` files under `$SW_OUT/selfdrop/out_ablation/`. Originals live in [selfdrop/out](../../../tasks/daily_life/selfdrop/out/). The room-acoustics and robot versions go to `out_phys_ablation` and `out_robot_ablation` respectively.

## Compositing and review

1. Save a clean plate and the source frame map. Record state, camera, physical quantity, film frame and playback speed together.
2. Produce material and field images from the same state. Compare pixels only when cameras match. Add plots and text as separate layers clear of the contact. The six clips put values and trends on the right and usually show a constraint or section at lower left.
3. Check the frame before, at and after each cut. Read endpoints, velocities, gaps and finger contact from the source. Look for occlusion, drifting texture, dark glass edges and flicker in the pictures.
4. Encode a continuous silent sequence of 30 fps PNGs with the commands below. Adjust `-start_number` if the first frame is F1. Soundtracks, mixed frame rates and slow motion need their own timing.

```sh
ffmpeg -n -framerate 30 -start_number 0 -i "$SW_OUT/frames/%04d.png" \
  -c:v libx264 -preset slow -crf 20 -pix_fmt yuv420p -movflags +faststart \
  -an "$SW_OUT/film.mp4"
ffprobe -v error -select_streams v:0 -count_frames \
  -show_entries stream=width,height,avg_frame_rate,nb_read_frames,pix_fmt \
  -of default=nw=1 "$SW_OUT/film.mp4"
ffmpeg -v error -xerror -i "$SW_OUT/film.mp4" -f null -
```

Confirm the frame count, duration and endpoints. The clip scripts use CRF 14 for clean plates and CRF 20 by default for web copies. Retain the source sequence for subsequent edits.

### Partial renders and lossless joins

Render long shots in chunks. For example, use 15-frame chunks for a 30 fps shirt shot or 10-frame chunks for a 25 fps glass shot. Start each chunk on a keyframe. Record the frame range and checksums for the camera, project and deformation caches. Decode each chunk completely before marking it done.

After a shape edit, compare geometry, seams, camera, object transforms and visibility on every frame. Reuse a chunk only when those match throughout and materials, lighting, sampling and color settings are unchanged. Include neighboring samples and dependent frames for motion blur, temporal denoising or cross-frame compositing.

Join compatible streams with FFmpeg stream copy. At 120,000 ticks per second, 30 and 25 fps correspond to 4,000 and 4,800 ticks per frame. Verify presentation times in display order and increasing DTS in decode order. Compare decoded pixel checksums frame by frame before and after the join to catch missing or duplicated frames. When retaining sound, also compare audio packets, endpoints and total duration.
