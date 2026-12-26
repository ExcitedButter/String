# Paper plane in a dryer jet

[Demo 04 · Fold](foldplane.mp4) · [Demo 08 · Launch](video.mp4) · [Run review](../../README.md#task-directory)

Demo 04 is an archived folding render. The flight task below starts with a folded plane.

Release a folded A4 plane across the jet and measure the flight. The task ID is `paper_plane`.

## Reproduce

The coupled solver uses the AERO plane tools on Python 3.12. Use `uv` and the launcher from the checkout root.
Select an available device in `CUDA_VISIBLE_DEVICES` for full physics.
See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py paper_plane --setup
python3 -B tasks/run.py paper_plane --check
python3 -B tasks/run.py paper_plane
```

Use `--prepare` on all three commands for a CPU input check.
Read `receipt.json` and `logs/` in the printed directory.

Preparation also writes `flight.npz` and `flight.json`. They reconstruct
the paper motion on the film clock using the retained mesh and the first
53 prescribed poses. The remaining 56 [reference poses](flight.json) identify
observations, camera fits, transitions and extrapolated motion separately.
[flight.py](flight.py) interpolates translations linearly and rotations by
spherical interpolation. Frames 0–233 advance at 1/120 s per picture.
Frames 234–392 restart at 1.06 s and advance at 1/360 s per picture.
Read the local vertices, triangles, rotation and translation for each of the
393 output frames. This is a rigid display track with zero solver steps.

The [scene](scene.py) uses the retained [two-arm rig](../../../String_World/solvers/AERO/app/config/aero/teaser_rig_h100.json).
The dryer blows at 12 m/s. The throwing hand releases the plane at 1.05 s
at 2.8 m/s. The 480 frames at 200 Hz cover 2.4 s. Read `inputs.json`,
`geometry/comparison.json`, `physics.log`, `run/ledger.csv`, `timing.json`,
`throw.json` and `glide.json`. Both flight validators must pass. The
[geometry comparison](check_geometry.py) reports the original byte checks
and a separate 10⁻¹² m comparison after the prescribed opening of close
triangle pairs. This leaves the original solver and its strict tests intact.
After integration, `flight_comparison.json` compares the
actual deformable mesh and the display track at all 109 original keys
in the coupled run. The no-air control covers the first 101 keys.
This diagnostic never feeds the fitted flight back into the solver. The
vertex centroid and the mass-weighted centre in `sheet.csv` differ.

The runner computes the comparison before checking launch and glide.
On rejection it returns a failure code and keeps the measurements in the run
directory. Check `glide.json` against the target glide ratio of at least 3,
pitch within 30° of release throughout the flight, and flight duration of
at least 0.9 s. A run can reproduce the measured trajectory and still fail
these targets. The no-air control checks launch and timing separately.

### Compare a saved solver sheet without a GPU

Use the numeric environment from the trajectory task. Set `TRIAL` to a
completed integration, including one rejected by the glide check, and
`DEST` to a fresh external directory. The first command is for the person
with the native AERO output. It reads every surface, checks the face order,
then saves just the paper. Both commands produce `flight_comparison.json`.

```sh
py="$SW_OUT/envs/numeric/bin/python"
spec=tasks/daily_life/paper_plane/flight.json
"$py" -B tasks/daily_life/paper_plane/flight.py "$spec" --run "$TRIAL/run" --export-sheet --out "$DEST/native"
"$py" -B tasks/daily_life/paper_plane/flight.py "$spec" --run "$DEST/native/sheet.npz" --out "$DEST/copy"
cmp "$DEST/native/flight_comparison.json" "$DEST/copy/flight_comparison.json"
```

To repeat only the comparison, take `sheet.npz` and run the second Python
command with its path. The `--run` option of [register.py](register.py)
also accepts the same file. Each export contains `time_s`, `triangles`
and `sheet_m` (metres, one row per saved time, 2,963 vertices per row).
These are the original unaligned coordinates. A float32 conversion must
round-trip exactly. The coupled run has 481 states and the no-air control
has 2,001, including their initial states. Compare matching physical times.
Changing the numerical environment can affect the last digits of the
kinematic estimates. The export contains neither air velocities nor
contact forces. It cannot restart the integrator.

### Solver timing and camera checks

In `timing.json`, `phase_timings` breaks down the median, 99th percentile
and maximum per step for the sheet, airflow, Robin coupling and final commit.
The phase names include the unit (ms). Use `step_time_s` for end-to-end
solver timing. Independent percentiles cannot be added. Device stalls affect
the recorded step times. Inspect `convergence_events` for every capped or
flagged iteration, its starting time (s), sweep count and residuals. A complete
flight can still contain steps that reached the sweep limit.

For a screen-space comparison, `flight.npz` also contains the 3 × 4
`camera_projection` for every frame. `view_comparison` in
`flight_comparison.json` samples the deformed mesh between 200 Hz
coupled saves or 1,000 Hz control saves
on both edit clocks, using the recorded camera and a 36 mm sensor. It
compares projected corresponding vertices in pixels before release, in
the wide free-flight shot and in the close-up. Frames 182–233 have no
reference vertices in the area available for contour probes. Their
errors are grouped separately under `outside_probe_area`. Every vertex
contributes to its group's geometric error, including hidden vertices.

Using the full records also checks 393 nozzle locations, projected
vertex means and bounding boxes against the original annotation table.
Read `projection_error` in `flight.json`. The 0.2 px landmark and
4 px box limits account for rounded camera keys and integer boxes.
For a comparison to the published clip, [check the
contours](../../README.md#compare-projected-geometry-to-existing-clips)
of both the dryer and paper. These tests do not evaluate shading
or image identity.

To measure a new solve against the existing clip, set `TRACK` to a
completed `trajectory` directory and `TRIAL` to the output directory of
the `coupled` or `shell` run. Supply the local clips in `FILM_ROOT`.
You may pass the [exported sheet](#compare-a-saved-solver-sheet-without-a-gpu)
instead of the native directory to `--simulation`. The reader uses the
solver's actual output interval, including the 1 ms no-air control.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/check_views.py paper_plane "$TRACK" \
    --simulation "$TRIAL/run" --film-root "$FILM_ROOT" --out "$TRIAL/contours.json"
```

Compare `held`, `released` and `close` to their `simulation_` and `registered_` counterparts
and check the frame counts. The comparison probes simulated geometry only
on frames with visible reference edges. A carried plane can match well
even if the free flight diverges.

### Place a deformed sheet on the recorded path

Use the original `trajectory` result for the target poses and the physical run
for the changing mesh. This option preserves the recorded clock, camera and
all distances within each simulated mesh. It fits one rotation and translation
per frame. It never changes the results of `flight_comparison.json`.

```sh
PY="$SW_OUT/envs/numeric/bin/python"
"$PY" -B tasks/daily_life/paper_plane/register.py "$TRACK/flight.npz" \
    --run "$TRIAL/run" --out "$SW_OUT/plane-fit"
```

`registration.json` reports vertex RMS errors in millimetres and pixels on
both paths. `registration.npz` keeps the original sampled sheet coordinates
`solver_m`, the triangle indices, the frame and time, and a separate pose
correction. At frame `i`, the display vertices in metres are
`solver_m[i] @ rotation[i].T + translation_m[i]`. The film revisits the
release in close-up. Keep the frame order even when physical time decreases.

To measure the same geometry on another machine, substitute
`--sampled /path/to/registration.npz` for `--run "$TRIAL/run"` and use a
new output path. For the contour check, pass the NPZ file to `--simulation`.
Both commands recompute the alignment from the unadjusted coordinates.
Use the physical run for forces, speed, trajectories and prediction error.
The [postprocessing check](../../../SAFETY_CHECK.md#吹风机与纸飞机) measures
appearance using a known path. It cannot establish that the solver predicted it.

### Control run and build

Use `--variant shell` for the control without air. On Linux the
[build harness](../../../String_World/harness/aero/build.py) stages a GCC-compatible
constructor and consistent Thrust includes outside the checkout. It uses
CCCL 3.4.0 and the solver's own fmt adaptation. An offline `--deps` folder
must supply `cccl`, `fmt`, `eigen`, `json` and `spdlog`. The default is
double precision. The flight and landing can vary on repeat runs.

## STRING World shot

The [shot record](shot.json) maps `air` at 30 fps to the task.
The material frame is F146. The readout begins at F236.
Compare relative tracer concentration at F315.

Recover the display motion on a CPU from the checked-in assets.

```sh
python3 -B tasks/run.py paper_plane --variant trajectory --setup
python3 -B tasks/run.py paper_plane --variant trajectory --check
python3 -B tasks/run.py paper_plane --variant trajectory
```

Read `flight.npz` for the folded plane, dryer, 72 robot mesh transforms,
393 camera samples and the key source labels. The 109 poses at 50 Hz include
53 saved poses, 37 tracked or fitted poses and 19 continued poses. The edit
switches from motion at one quarter speed to a closer view starting at 1.06 s
on F234. Add `--records-root DIR` for the 109 original dye projections
in `DIR/world/air` and a comparison of the robot and dryer geometry.

### Compare the measured tracer with the simulated jet

Use the [numerical record pack](../../README.md#transfer-the-original-numerical-records)
and an environment containing NumPy and SciPy. Set `TRIAL` to the printed
directory of a completed `coupled` run. The numerical check never generates
a picture or movie.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/paper_plane/jet.py \
    --records-root "$RECORDS" --run "$TRIAL/run" --out "$SW_OUT/jet"
```

Omit `--run` to check the records alone. [jet.py](jet.py) checks the raw
109 × 702 × 380 optical depth samples including their SHA-256 and 50 Hz
clock. Within each section it labels four-connected regions above 0.004,
keeps the one with the greatest integrated optical depth and removes
other regions with maxima below 0.08. It checks the full cleaned array
against the digest of the production data and writes `optical-depth.npz`.
The raw field remains available in `flight.npz`. The lab measurement
includes estimates behind occluders and has finite spatial coverage.

With `--run` the check reads `fluid0000.airdump` through `fluid0432.airdump`
at every fourth 200 Hz frame. The [air reducer](../../../String_World/harness/aero/tracer.py)
measures the advective x-momentum flux at seven stations. It integrates
`ρ u_x²` on lower x faces within 0.25 m of the axis and reports sampled
area. The pressure term and forces on the paper are outside this flux.
The report lists the signed range of the passive scalar and the ratio
of its integrated negative magnitude to the integrated positive part.
Add `--strict-scalar` to exit unsuccessfully if any interior value lies
outside [0, 1] by more than 10⁻⁶. The report is saved even on that finding.

For comparison to the optical record, only positive tracer is projected
from adaptive cell centres through the lab eye onto the y = 1 m plane.
The weight includes cell volume, perspective area and the ray angle.
Each 2.5 mm horizontal or vertical profile is normalized before taking
the first Wasserstein distance (mean quantile displacement, in mm).
Read `jet.json` for each 20 ms sample. Empty profiles have no distance.
Use `--profiles "$SW_OUT/jet/profiles.npz"` in place of `--run` with a new
output path to repeat the comparison without storing the air grid.
This compares the extent and location of two distributions. Dye is a
passive scalar. Optical depth also depends on visibility, extinction
and the measurement process. Their difference cannot directly measure
wind speed, the paper's displacement or a pixel error.

Measure velocities independently with the original AERO probe tool.
Use the AERO environment created by `tasks/run.py paper_plane --setup`.

```sh
"$SW_OUT/envs/aero/bin/python" -B String_World/solvers/AERO/tool/plane/air_relwind.py \
    "$TRIAL/run" $(seq 4 4 432) --json "$SW_OUT/relative-wind.json"
```

The 108 samples use physical frame numbers at 200 Hz, starting at
0.020 s. The velocity estimate needs frames on both sides. For each
frame compare `v_rel_speed` to `v_rel_near_speed` and `v_rel_far_speed`.
The velocity of the surrounding air changes over the wingspan, so report
the probe geometry along with the angle of attack.

### Compare the dryer housing and collider

`dryer_vertices_m` and `dryer_triangles` are the stationary AERO collider.
The [production profiles](housing.json) independently reconstruct the
head, tapered nozzle, grip and three buttons in `housing_vertices_m` and
`housing_triangles`. `housing_parts` labels them 0 through 5.
`housing_zones` retains the surface region of each triangle. Both models
keep the jet outlet at (0.875, 1, 1) m. The housing never drives the air
or contact solvers. In the [projected comparison](../../check_views.py),
`dryer` measures the housing and `dryer_collider` the physics model.

For the [grip check](grip.py) use the original robot mesh archive and
the numerical environment above. Keep the optional mesh library external.

```sh
py="$SW_OUT/envs/numeric/bin/python"
uv pip install --python "$py" --target "$SW_OUT/grip-check" --no-deps python-fcl==0.7.0.11
PYTHONPATH="$SW_OUT/grip-check" "$py" -B tasks/daily_life/paper_plane/grip.py \
    --records-root "$RECORDS" --out "$SW_OUT/dryer-grip.json"
```

The two collider surfaces are 1.089 mm apart. The displayed hand has
13 links intersecting the housing. A separate sample of 378,744 points
finds a peak overlap of 4.870 mm at the index pad against the 32 mm
diameter handle cylinder. This approximation leaves out grooves and
buttons. `--strict` returns failure on mesh intersection. The measurements
cannot establish contact forces or the stability of a real grasp.

### Check the side view and the solver residuals

Run the [inset check](../../README.md#recover-the-six-scientific-insets)
with `--task paper_plane`. [inset.py](inset.py) checks all 157 side
diagrams against the reconstructed normal, chord, velocity and force.
The equivalent pressure divides the projected normal force by the
resultant projected paper area, 0.040782 m². This estimate comes from
the shot motion. It gives no local pressure or flow residual.

For a new coupled run, inspect the actual stopping tolerance,
`eps_a + eps_r * dv`, against both residuals at every step.

```sh
python3 -B String_World/harness/aero/verify.py "$TRIAL/run" "$TRIAL/strict.json" --strict
```

The report retains the per-step timing, solver flags, impulse error bound,
peak Poisson residual and any flagged events. Strict mode returns nonzero
when tolerances cannot be checked, when the iteration cap is hit without
convergence, on residual or momentum bound failures and on a failed wall
check. An otherwise completed throw may fail this stricter diagnostic.

### Check the load readout

[loads.py](loads.py) estimates forces from the mass and a quadratic fit to the
centre of mass over up to nine keys. The 157 panel rows check this estimate
against the edited track. At F315, the track indicates 2.814 m/s and air
support of 86.98% of weight. Treat those numbers as kinematic estimates.
The independent `coupled` and `shell` runs write `flight_comparison.json`
with mesh errors by pose source and estimates derived from the deformed sheet.
Inspect `timing.json` for individual substep deadlines, iteration caps
and flags. The display fit never enters the solver as a free-flight
constraint.

The `shell` control has 2,000 steps of 1 ms. Its last saved state is at
2.00 s. The coupled run writes every 5 ms through 2.40 s. Use the time in
`key_times_s` to compare their shared 101 poses at 50 Hz. The control lists
2.02–2.16 s under `unavailable_key_times_s`. Both runs cover the full edit
of 393 frames, including the slow-motion insert. When using older results,
rerun the comparison to avoid interpreting control data at the coupled rate.
Use a separate output directory.

```sh
"$SW_OUT/envs/aero/bin/python" -B tasks/daily_life/paper_plane/flight.py tasks/daily_life/paper_plane/flight.json \
  --run "$RUN/run" --out "$SW_OUT/plane-comparison-01"
```

Compare `load_comparison.computed_com_m` with `reference_com_m` at those
times. The 157 slow-motion rows use the same fit for both runs. The field
`air_load_mN` estimates the net force beyond gravity. Contact and fitting
error also contribute. A vector rounded to zero at 0.001 mN precision has
no direction. Its normal share is `null`, its frame is listed separately
and its speed and force remain in the comparison. The original controls
also differ in time step, contact `K_min` and linear solve tolerance.
These differences prevent attributing the entire trajectory change to wind.

```sh
python3 -B tasks/run.py paper_plane --variant film --setup
python3 -B tasks/run.py paper_plane --variant film --check
python3 -B tasks/run.py paper_plane --variant film
```

The [clip reader](../../../Rendering/harness/film/check_clip.py) checks all
393 frames and writes `reference.json`. Use `--film-root DIR`
to read local clips or `--records-root DIR` to additionally check the original
production records. These checks generate no images or movies. They verify
reference material and do not stand in for a new physical run.
