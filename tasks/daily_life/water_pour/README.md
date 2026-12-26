# Water pouring

[Demo 07 · Film excerpt](video.mp4) · [Run review](../../README.md#task-directory)

Tilt a robot-held tube over a glass beaker and track the water. The task ID is `water_pour`.

## Reproduce

The robot variant uses the Python 3.11 MPM environment. Use `uv` and the launcher from the checkout root.
Select an available device in `CUDA_VISIBLE_DEVICES` for full physics.
See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py water_pour --setup
python3 -B tasks/run.py water_pour --check
python3 -B tasks/run.py water_pour
```

Use `--prepare` on all three commands for a CPU input check.
Read `receipt.json` and `logs/` in the printed directory.

The `robot` run reuses the [original liquid scene](../cell_culture/pour/README.md)
and the checksummed [motion](../cell_culture/replay/frames.json). The
`cell_culture --variant pour` command runs the same source interval.
This keeps the prescribed poses, tip and container geometry in one place.
Read `inputs.json`, `cell_culture/pour/run/run.json` and `comparison.json`.
The run starts at 61 s with 160,344 particles. It must finish 1,056,000
substeps through 83 s with finite coordinates and a closed volume budget.
The source clock is quantized to whole native steps. The requested range
maps to frames 1829–2489, spanning 22 s and ending at 82.9666875 s.

`comparison.json` includes `timing` for the 660 synchronized source
intervals. RTF is simulated time divided by total synchronized solve time.
The p99 and maximum refer to per-step averages within each interval.
`intervals_over_budget` counts intervals whose average step exceeded the
physical step. Read `receipt.json` separately for total elapsed time.

For the shot, [measure.py](measure.py) checks the original pose and geometry
file digests, then compares all 386 [reference observations](observations.json).
Read `clock.json`, `cell_culture/pour/run/samples.json` and `transport.json`.
The comparison uses 127 source frames and 259 quarter-frame samples from
2130¼ through 2216¼. Extra samples read the nearest integration step
(within 10.42 µs) without interpolating positions or changing the integrator.
The full 661-frame time series remains available in `run/particles/`.
Capture and reconstruction share the same [integer clock](../cell_culture/pour/sampling.py).
An exact half step selects the later step. The panel continues to use its
published nominal 120 Hz differences.
The historical observations use the unfiltered particle positions, with
centroids rounded to micrometres in the table frame. A particle that has
entered the beaker and moves outside below the rim by more than 2 mm is
counted once. Inspect the measured count even if the volume budget closes.
The report separates completed integration from agreement with the film.

### Vary only the particle count

After the same setup, run `python3 -B tasks/run.py water_pour --realtime`
for the reference or append `--per-cell 1` for a coarser particle lattice.
Both use the same 1.25 mm MPM grid, 1,056,000 steps, 0.072 N/m surface
tension, wall adhesion, robot motion and 920 observation times. The native
sampler changes spacing and volume per particle. Rounding to whole layers
gives 20,020 particles and 39.102 mL at one particle per axis, versus
160,344 and 39.146 mL at two. The solver computes its own stress calibration
for each density.

Read `comparison.json` for the clock, volume budget and moving-wall tests.
The lower density skips the film comparisons that assume the original
particle IDs and volumes. Use `receipt.json` for the sampling settings and
[native timing scope](../../../String_World/solvers/realtime/README.md).

### Inspect both moving containers

Read `boundaries` in `comparison.json` for all 920 saved states.
The same field in `flow_comparison.json` and in the full original
`trajectory.json` covers the 386 shot observations. The
[container check](../cell_culture/pour/containment.py) rebuilds the
two collision frames, validates native shell poses and measures each
particle centre against the closed bottom and cylindrical side. It uses
the solver radii of 12.30 and 32.85 mm and the effective 2.5 mm walls.

* `initial.in_material` counts overlap at the first saved state. The
  original stratified placement jitters points near the tube boundary.
  The first frame of a full run can have overlap even if the excerpt starts
  well inside the tube. `worst_after_first_save` excludes only that first state.
* `exits_below_rim` counts unique particles observed inside the cavity and
  later outside the **outer** shell without a saved state at or above the rim.
  Above-rim motion resets the test until another entry. Inspect `first_exit`,
  `particles_in_material` and `worst` independently. Interior contact can
  occur with zero exits. Only saved states are tested. Motion between saves
  can hide a crossing in either direction.
* Indices refer to stable particle IDs. Divide `quarter_tick` by four to
  obtain the source frame. Distances are in millimetres. The
  [cup test](../../../String_World/harness/measurements/cup.py) matches the signed
  solid function used by MPM. It does not approximate the water display
  surface or measure Euclidean distance at the sharp corners.

The [velocity and flow comparison](trajectory.py) writes
`flow_comparison.json` after a full run. It measures vertical acceleration
by a quadratic fit across five consecutive samples inside the beaker.
Stream speed is the mean speed in a 20 mm slab, 55–75 mm above the
beaker origin. Inflow uses the time derivative of the contained volume.
The 123 readouts use the original finite differences, smoothing windows
and missing-value rules. Check error magnitudes and the number of valid
samples in each column. The display's nominal 33.5 mm radius is separate
from the wall geometry used by the escape check.

### Check motion between saved states

The [path check](check_paths.py) first transforms both endpoints into
the moving local frame of each container. It then assumes a straight
segment in that frame. At each overlap depth it intersects the
segment with the axial limits of the wall and floor, then evaluates
the extremes of the squared radius on that interval. A binary search
brackets the largest overlap within 10⁻⁶ mm for that interpolation.

```sh
PY="$SW_OUT/envs/numeric/bin/python"
"$PY" -B tasks/daily_life/water_pour/check_paths.py --records-root "$RECORDS" \
  --out "$SW_OUT/original-paths.json"
SOURCE="$SW_OUT/replays/cell_culture/replay/native_sources"
"$PY" -B tasks/daily_life/water_pour/check_paths.py --source "$SOURCE" \
  --run "$TRIAL/cell_culture/pour/run" --out "$TRIAL/paths.json"
```

The first command uses the offline numerical archive. Both cover 385
intervals. For a computed run add `--whole` with a new output path to
include the rest of the 22 s. `between_only` counts segments exceeding
a given depth between endpoints when neither endpoint exceeds it.
The original recording has 589 such particles at zero depth in the
tube, with the largest estimated overlap between quarter ticks 8730
and 8731. This estimate alone cannot establish a solver error.

To inspect that interval at the actual MPM rate, run the following
after setup. This requests about 770 MB of additional disk space.

```sh
python3 -B tasks/run.py water_pour --variant robot --wall-tick 8730
```

Any starting tick from 8521 to 8864 is valid. The option records every
state from that quarter tick through the next in `cell_culture/pour/run/wall.npy`.
The [window check](check_window.py) requires exact agreement with both
endpoint files, reconstructs each wall pose at the actual solver time
and writes `wall.json`. Compare `solver_samples` with `by_depth_mm` and
`peaks` for the same run. `predicted_only` counts particle IDs with a
hidden overlap on the chord but none in the saved substeps.
`measured_only` counts the reverse. This single interval does not cover
all 1,056,000 integration steps.

To share every step in one window, set `TRIAL` to the independent
`robot` result and `NATIVE` to the replay's `native_sources` directory
containing `scene.json` and `scene.npz`. Use the numeric environment
from the trajectory task and a new external destination `DEST`.

```sh
py="$SW_OUT/envs/numeric/bin/python"
script=tasks/daily_life/water_pour/check_window.py
"$py" -B "$script" --source "$NATIVE" --run "$TRIAL/cell_culture/pour/run" \
  --tick 8730 --export-window "$DEST/window.npz" --out "$DEST/original.json"
"$py" -B "$script" --source "$NATIVE" --run "$DEST/window.npz" \
  --tick 8730 --out "$DEST/restored.json"
cmp "$DEST/original.json" "$DEST/restored.json"
```

The portable file keeps the two independently recorded endpoints and
the run metadata. Its integer differences recover every float32 bit,
including signed zero. The reader verifies the SHA-256 of all restored
coordinates before evaluating the two walls. It needs about 2 GB of
working memory. This data covers one saved interval only.

### Reconstruct the original motion on CPU

```sh
python3 -B tasks/run.py water_pour --variant trajectory --setup
python3 -B tasks/run.py water_pour --variant trajectory --check
python3 -B tasks/run.py water_pour --variant trajectory
```

The numeric profile uses the same public `cell_culture` replay cache.
Read `trajectory.npz` and `trajectory.json`. Each `shot_frame` and `layer`
selects the saved state in `sample`. The material view uses original frames
430–639, holding 639 during a 12-frame overlap. The field uses 520–644.
The archive contains 64 [recorded particle tracks](flow.json), particle
speeds in m/s, five prescribed body poses, quarter ticks and integration
times. This path performs zero dynamics steps.

Add `--records-root DIR` to reconstruct all 160,344 particles and recompute
the complete panel from `DIR/仿真记录/pipette_pour2/frames`. Allow 1 GB
for the new array archive. The reader compares 129 measurements including
neighbouring samples needed for the edit. All displayed flow values must
agree at their original precision. Display-only particle removal and
shading are excluded from these measurements.

#### Measure display selection

For the full recorded trajectory, set `TRIAL` to its output directory.
The [selection check](visibility.py) recovers the display box and both
density thresholds on the 125 field frames. It reads the original particle
IDs, writes packed bits and counts, and leaves all motion and volume
measurements untouched. To inspect only the field anchor add `--frames 268`.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/water_pour/visibility.py \
  "$TRIAL/trajectory.npz" --out "$SW_OUT/water-selection"
```

Read `selection.json` and `selection.npz`. Use `np.unpackbits(masks, axis=2)`
and take the first 160,344 bits of each row. Row 0 selects particles
inside the display box. Rows 1 and 2 use a [0.4 mm grid](../../../Rendering/harness/film/particles.py),
Gaussian smoothing at 2.3 cells and local volume fractions of at least
0.16 and 0.32 respectively. The first includes the fringe. The second
uses the surface threshold. At F268 the counts are 160,082, 156,579 and
144,188. The original per-frame optional masks and camera controls
are unavailable. These counts compare the selection rules. They cannot
establish exactly which particles were visible after shading, occlusion
and editing.

### Compare the estimated camera against the published clip

The [camera measurements](camera.json) estimate 215 source views from
the beaker and test-tube contours. The fit uses the moving vessels' known
poses, a centred perspective model, vertical world Z, and a 36 mm horizontal
sensor convention. It smooths the fitted pose and focal parameters in time.
Reflections, transparency, lens ambiguity and the imprecise glass profile
limit recovery. The original lens, focus, lights and shading are unknown.

`trajectory.npz` now includes `camera_eye_m` and `camera_forward` in the same
table frame as `positions_m`, plus `camera_lens_mm`, `camera_source_frame`
and a 3 × 4 `camera_projection` per layer. Multiply the matrix by a homogeneous
point and divide the first two results by the third for pixel coordinates.
The 347 layers cover 335 frames. The two overlapping views use separate
times and share the same estimate where their source frames coincide.

Set `TRIAL` to a trajectory output and `CLIPS` to the existing W2 clips.
The optional [alignment check](check_camera.py) needs FFmpeg. It decodes
the original in memory, skips the 12 blended frames and checks the remaining
323 frames. It does not write images.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/water_pour/check_camera.py \
  "$TRIAL/trajectory.npz" "$CLIPS/liquid.mp4" --out "$TRIAL/camera-check.json"
```

A sample has edge support when a four-pixel intensity difference reaches
30 gray levels within three pixels of the predicted contour along its
normal. The comparison offsets the same probes by ±24 pixels. This measures
alignment with visible contrast. It cannot establish a unique pose or
pixel identity. The fit and this diagnostic use the same published clip.

### Recover the beaker section

Run the [inset check](../../README.md#recover-the-six-scientific-insets)
with `--task water_pour`. [inset.py](inset.py) samples a 5 mm slab through
the beaker and measures distances to the visible base and 16 wall pieces.
The label search includes particles up to 10 mm below the visible floor
and 2 mm beyond the displayed inner radius. A negative label can therefore
come from a droplet outside the beaker. For each such particle in the
123 shown frames, `inset.json` includes a `negative_markers` entry. It
checks the same ID at all 386 saved shot times against the moving solver
shell. Inspect `ever_inside`, `touched_material` (centre overlap) and
`exited_below_rim`. Each `negative_readouts` row includes the display
distance and solver coordinates relative to the inner floor. Motion
between observations still requires the separate substep check.

`samples.npz` contains 129 states. The 123 visible times are indices 2–124.
The 36 by 32 grid spans x = −36 to 36 mm and z = −2 to 62 mm, with
2 mm cells. `field_m_s` holds the world velocities rotated to the beaker
axes and averaged in cells containing at least 20 particles, with Gaussian
smoothing of width 0.7 cells. `curl_s` is the y component of vorticity
in inverse seconds, estimated from the four centred neighbours. A valid
stencil can have fewer than 20 points at its centre. Use `count` to
exclude those cells when testing for local water.

Add `--water-run "$TRIAL"` to sample a new `robot` solve. Omit `--strict`
when allowing differences. To compare against the recorded section, add
`--compare-water "$SW_OUT/insets/water_pour/samples.npz"` and use a new
output directory. Inspect `common` and `union` alongside `rms_per_s`.
Only shared finite stencils enter the RMS calculation.

### Compare a fresh pour in the original views

Use the original [detailed numerical records](../../README.md#transfer-the-original-numerical-records)
and a complete `water_pour --variant robot` trial. The [projection check](projection.py)
uses the fitted cameras without decoding video. Set `TRIAL` to the robot run
directory and `RECORDS` to the directory containing `仿真记录`.

```sh
"$SW_OUT/envs/mpm/bin/python" -B tasks/daily_life/water_pour/projection.py \
  --records-root "$RECORDS" --run "$TRIAL/cell_culture/pour/run" \
  --out "$TRIAL/projected-water.json"
```

The report lists the 215 distinct camera times. The held wide view and
the field view can share a source state. `wide` and `field` map it back
to the 335 output frames, including the overlap. Each state has the same
weight in `unique`. The check uses all 160,344 points, then separately
measures the station 55–75 mm above the beaker origin within a 33 mm
radius. It retains particle counts even if one set has fewer than 20
points and the station comparison is omitted.

`centroid_px` measures the separation of the projected means.
`transport_px` compares the projected distributions along eight evenly
spaced directions. It integrates squared differences between sorted
quantiles and reports the square root of twice their average. A uniform
shift of five pixels gives five pixels. Each set has unit total mass, so
compare the station counts as well. At field F268 the original station
has 5,450 points. The calculation includes hidden particles and omits
refraction, shading and occlusion. Neither metric measures pixel colors
or assumes the same particles stay in the water stream.

### Compare a native-only run

For an ordinary `cell_culture --variant pour` run, compare just the common
127 observations using the Python environment installed by setup. Set
`TRIAL` to the printed run directory.

```sh
"$SW_OUT/envs/mpm/bin/python" -B tasks/daily_life/water_pour/measure.py \
  "$SW_OUT/replays/cell_culture/replay/native_sources" "$TRIAL/transport.json" \
  --run "$TRIAL/cell_culture/pour/run" --native-only
```

Use `--variant scripted` to test the [ungrasped tube](scripted.json) on a
144³ grid. This example uses 342,997 particles and 108 frame intervals.
Read `run/shells.npz`, `run/sim_*.ply` and `comparison.json`. Verify the
initial state plus 108 saves and the complete shell clock. The two setups
use different collision and motion inputs.

### Recover the jet cross-section

The published liquid clip and the current feature replace the earlier
vorticity inset with surface tension and the Weber number. The archived
version-12 inputs still support the earlier check. Both use the same MPM
states. Use the full numerical records and the numeric Python environment.

```sh
PY="$SW_OUT/envs/numeric/bin/python"
"$PY" -B tasks/daily_life/water_pour/jet.py --records-root "$RECORDS" --out "$SW_OUT/jet-reference"
"$PY" -B tasks/daily_life/water_pour/jet.py --records-root "$RECORDS" \
  --run "$TRIAL/cell_culture/pour/run" --out "$SW_OUT/jet-comparison"
```

The second command also needs a completed `robot` solution in `TRIAL`.
Read `jet.json` for 123 samples at F212–334, sourced from frames 522–644.
The recorded branch checks the SHA-256 of the rounded particle count,
speed, diameter and Weber number rows against the original stream table.
The optional new solve reports deviations and matches at display precision.
Use the half-open ranges in `section.npz`'s `offsets` for particle IDs and
projected coordinates in millimetres. The projection subtracts the fitted
lateral tilt. The stress ratio uses all particles inside the probe.

The probe spans 55–75 mm above the beaker origin at radius below 33 mm.
Divide the sampled volume by 20 mm for its mean section area A. With
d = 2√(A/π), density 1,000 kg/m³, surface tension 0.072 N/m and particle
mean speed u, the panel compares ρu² and γ/d in pascals. Their ratio
is We = ρu²d/γ. It measures a scale ratio, without estimating a surface
tension force on a particular particle.

At F268 the recorded station contains 5,450 particles. The panel rounds
the equivalent diameter to 9.20 mm and We to 138.5. This is F574 in the
[feature cut](../../README.md#locate-a-physical-sample-in-the-feature).
The wipe uses F220–239, then F240–334 appear full frame.

## STRING World shot

The [shot record](shot.json) maps `liquid` at 30 fps to the task.
The material frame is F124. The readout begins at F212.
Compare particle speed in m/s at F268.

The display switches to speed-colored particles. The zero-crossing count is for the beaker wall, evaluated on saved states. It does not bound motion between states or certify the tube.

```sh
python3 -B tasks/run.py water_pour --variant film --setup
python3 -B tasks/run.py water_pour --variant film --check
python3 -B tasks/run.py water_pour --variant film
```

The [clip reader](../../../Rendering/harness/film/check_clip.py) checks all
335 frames and writes `reference.json`. Use `--film-root DIR`
to read local clips or `--records-root DIR` to additionally check the original
production records. These checks generate no images or movies. They verify
reference material and do not stand in for a new physical run.
