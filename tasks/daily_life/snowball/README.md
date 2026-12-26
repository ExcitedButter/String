# Packing a snowball

[Demo 11 · Film excerpt](video.mp4) · [Run review](../../README.md#task-directory)

Compact loose snow between two palms and measure retention and drift. The task ID is `snowball`.

## Reproduce

Use the Python 3.11 MPM environment. Use `uv` and the launcher from the checkout root.
Select an available device in `CUDA_VISIBLE_DEVICES` for full physics.
See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py snowball --setup
python3 -B tasks/run.py snowball --check
python3 -B tasks/run.py snowball
```

Use `--prepare` on all three commands for a CPU input check.
Read `receipt.json` and `logs/` in the printed directory.

The [scene](scene.json) selects the [hold trajectory](../../../String_World/solvers/MPM/assets/snowball/motion.npz)
with 1,977 poses at 30 Hz, a 192³ grid and three particles per axis
per occupied cell. Allow about 18 GB for a solver run. The hands drive the
snow one way. The solver uses an elastoplastic snow model with hardening.

Read `inputs.json`, `run/log.npz`, `run/motion.npz`, `run/hand_*.npz`,
`run/sim_*.ply` and `comparison.json`. The [solver](../../../String_World/solvers/MPM/run_snowball.py)
checks compaction, hardening, retention, hand clearance, drift and shape.
The [reader](../../../String_World/harness/mpm/trajectory.py) also requires
complete, finite particles and a positive plastic volume ratio at every save.
Hand clearance in the native log is recorded in centimetres once every
three frames. The comparison converts these measurements to metres.

### Vary only the particle count

After setup, run `python3 -B tasks/run.py snowball --realtime --per-cell 2`.
The [native benchmark](../../../String_World/solvers/realtime/README.md) accepts
1, 2 or 3 particles along each axis per cell, with 3 as the reference.
It passes the original motion and material settings to the same solver
on the 192³ grid. Inspect the effective arguments in `inputs.json` and
the native checks in `logs/01.log`. A faster run can still fail the grasp.
The timing in `receipt.json` uses the nominal motion duration and the
native loop time including saves.

### Check the final grasp independently

If the 15 native checks finish but a physical gate fails, the launcher
leaves the failed receipt and the saved states in place. Set `TRIAL` to
the printed output directory. This diagnostic reads the same picked
particle IDs at 19 phase ends, including the second turn, lift and carry.

```sh
"$SW_OUT/envs/mpm/bin/python" -B tasks/daily_life/snowball/carry.py "$TRIAL/run" --out "$TRIAL/carry.json"
```

Inspect `change_of_grasp_mm`, `lift_mm` and `transfer_mm`. The planned carry
is 100 mm along negative y. A hand can reach its final pose after dropping
the lump. On one H100 run 14 gates passed and S3c failed with 193.2 mm
error. Between `rise_y2` and `near_x2` the median y of the handful moved
122.1 mm. It rose only 0.89 mm in the last lift and did not follow the
hands in the carry. The medians follow the whole selected group. The
native S3c verdict uses the centroid of its largest remaining fragment
and the original 100 mm error limit. The diagnostic leaves that verdict intact.

### Compare two full runs

With the same motion, seed and particle numbering, set `OTHER` to a
second complete trial. This reads every saved particle position in both
directories, including those from a failed physical check.

```sh
"$SW_OUT/envs/mpm/bin/python" -B tasks/daily_life/snowball/carry.py "$TRIAL/run" \
    --compare "$OTHER/run" --out "$OTHER/drift.json"
```

Compare `rms_mm` for all IDs with `common_mm` for the particles picked
in both runs. The latter set is selected retrospectively at frame 276.
The script checks the joint sequence, phases, mask dimensions and counts.
Verify the same initialization and seed in the run commands. Positions
are compared by ID in the table frame without a rigid fit.

In a second H100 run with the same seed, 15 checks passed. The S3c
error was 45.3 mm. The median of the picked group rose 99.29 mm
and moved −101.74 mm in y during the carry. The two runs already
differed before hand contact, with RMS over all particles exceeding
1 mm at F237 and peaking at 145.87 mm at F1754. The second trial
also wrote optional solver checkpoints. Neither the pass nor the
failure establishes a success probability.

## STRING World shot

The [shot record](shot.json) maps `snow` at 30 fps to the task.
The material frame is F127. The readout begins at F212.
Compare relative packing density at F273.

The independent MPM experiment initialized 570,518 particles on the tested
H100 run and uses a different clock. Check the live particle count in the
initialization log and the saved states for your run.
Use the following numerical reconstruction for the shot's original motion.

```sh
python3 -B tasks/run.py snowball --variant trajectory --setup
python3 -B tasks/run.py snowball --variant trajectory --check
python3 -B tasks/run.py snowball --variant trajectory
```

The [recorded measurements](observations.json) supply all 72 fitted
link poses, 64 particle tracks at 249 saved states, and 24-bin packing
histograms. [The reader](trajectory.py) reconstructs the first 341 frames
of the 420-frame edit using the original clock. The shot ends at 40.308393 s
of a 49.674167 s source. PCHIP interpolates particle coordinates and the
distance to the eighth neighbour. The relative density is the cube of
3.341465 mm divided by that distance. Recover the median from the
histogram on a logarithmic scale. The palm gap and both packing readouts
must agree on all 129 annotated frames.

Read `trajectory.json` and `trajectory.npz`. The archive holds positions,
neighbour distances, density ratios, robot link matrices and the table
`[frame, palm gap in mm, snowball share in percent, median packing]`.
Pass `--records-root DIR` on execution for all 86,581 particles. This
requires the original `仿真记录/fields/snow.npz` and
`world/snow/data7/tile/links.npy` under that directory. The reader checks
both checksums and validates the compact traces against the complete arrays.
The production display filters and holds loose snow near the boundary.
The numerical reconstruction keeps the raw trajectories and takes zero
solver steps.

### Check the held snow and nearby hand motion

Run the [inset check](../../README.md#recover-the-six-scientific-insets)
with `--task snowball`. [inset.py](inset.py) follows the 70,029 particle
IDs continuously more than 12 mm above the initial first-percentile
height at all states 125–201. It differentiates their mean position at
the recorded irregular times, using 9.8 m/s² for the weight convention.
This estimates support from acceleration. The material point method's
contact forces and final grasp are separate measurements.

The 91 saved states cover the 129 visible rows. In `samples.npz` use
`offsets[i]:offsets[i+1]` to read `slice_id`, `slice_mm` and
`volume_ratio` for the 8 mm cut. The spacing calibration in this layer
is 3.341 mm. `cp` and `cv` are the sampled positions and velocities in
mm and mm/s. `gn` and `slip` give the median relative normal and tangential
speeds in m/s within 4 mm of a sampled hand point. This proximity alone
cannot establish mechanical contact.

### Check the displayed snow separately

The optional `snow-display.npz` in the offline kit reconstructs the
production display rules at 341 cut times. Supply a complete `trajectory`
run in `TRACK` and the unpacked kit in `KIT`.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/snowball/display.py \
    "$TRACK/trajectory.npz" "$KIT/snow-display.npz" --out "$TRACK/display.json"
```

[The comparison](display.py) checks the file, particle order, clock,
initial state and four production counts at each of 340 transitions.
`observations` measures offsets of matching particle IDs. At F273, 22,858
centres differ by over 1 mm, including 22,542 that contribute to a layer.
`nearest_center_mm` instead measures distance to the closest centre in
the other cloud, irrespective of ID.

`position_m` contains adjusted positions. Positive `surface_radius_m`
selects surface samples, with an extra 1.8 mm when forming the surface.
Positive `crumb_radius_m` selects crumbs independently. `density_field`,
`turn_xyzw` and `d8_m` track the displayed field, local orientation and
eighth-neighbour distance. In `mode` the low bit marks carried particles
and the next bit marks adjusted motion. `part` distinguishes the initial
pile (0), bed (1) and lump (2). Use the raw trajectory for physics and
packing. The optional `rebuild-snow.sh` in the kit regenerates the arrays
from the saved motion and checks whether changed regions connect to a hand.
It makes no new physical predictions or images.

The [camera keys](camera.json) recover the original tile's view at 30 Hz.
Read the 341 [camera samples](../../../Rendering/harness/film/README.md#camera-tracks)
in `trajectory.npz`. The shift is in pixels at 1280 × 720.

```sh
python3 -B tasks/run.py snowball --variant film --setup
python3 -B tasks/run.py snowball --variant film --check
python3 -B tasks/run.py snowball --variant film
```

The [clip reader](../../../Rendering/harness/film/check_clip.py) checks all
341 frames and writes `reference.json`. Use `--film-root DIR`
to read local clips or `--records-root DIR` to additionally check the original
production records. These checks generate no images or movies. They verify
reference material and do not stand in for a new physical run.
