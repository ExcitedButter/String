# Bread cutting

[Demo 10 · Film excerpt](video.mp4) · [Run review](../../README.md#task-directory)

Cut and serve bread. The task ID is `bread`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py bread --setup
python3 -B tasks/run.py bread --check
python3 -B tasks/run.py bread
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/bread/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.

## STRING World shot

The [shot record](shot.json) maps `bread` at 30 fps to the task.
The material frame is F134. The readout begins at F252.
Compare fraction of broken neighbour bonds at F289.

The film uses the knife pass. Select `trajectory` (alias `knife`) to recover its original states
and motion from the public recording without access to the film workspace.

```sh
python3 -B tasks/run.py bread --variant trajectory --setup
python3 -B tasks/run.py bread --variant trajectory --check
python3 -B tasks/run.py bread --variant trajectory
```

[knife.json](knife.json) gives the 157 source indices and the two timelines
for all 361 output frames, including the 12-frame overlap. [knife.py](knife.py)
checks the original clock and all 11,447,655 particle positions against saved
digests. Read `knife.npz` for the 72 native link transforms, blade transform
relative to the first source pose, particle samples and layer timing. The
result `knife.json` reports the sample counts. Passing `--records-root DIR`
also checks these poses against the original production files after a
single initial change of each link’s local frame.

With the [offline scene bundle](../../README.md#transfer-the-original-numerical-records)
the reader loads the selected 157 particle states from the production
record and checks their digest against the public selection. It still
reads the full 2,691-pose public scene. See `position_source` in the report.
Supply `--replay-root` with the public cache to read the second copy of the
particles directly and compare both arrays.

Use `shot_frame`, `layer` and `source_time_s` together. The 373 rows
contain the material and field samples, including both layers of the fade.
[playback.py](playback.py) transforms the links into the display bases
before interpolating them, then normalizes the interpolated quaternions.
`shot_links`, `shot_blade`, `shot_edge_m` and `shot_camera` give all 72 link
matrices, the blade transform, the 26 edge points in metres and the camera
keys for each row. The report specifies the camera column order.

The [observations](observations.json) add the recorded display field and
111 blade readings. In `knife.npz`, `display_damage` is the maximum so far
of the separated-neighbour fraction averaged within 3 mm on the same half.
There are 157 samples for each of 72,915 material points. The compact table
reconstructs all 11,447,655 binary16 values by applying only increases.
`force_N`, `depth_mm`, `area_cm2` and `work_upper_mJ` use frames 250–360.
Force magnitude integrated over edge travel bounds the work from above.
These recorded signals never drive the reconstructed poses. At F289 check
2.5493 N, 50.931 mm, 43.636 cm² and a work upper bound of 179.069 mJ.

`measured_depth_mm` independently uses the highest particle in a 6 mm
radius column at each blade sample, excluding the 286 loose pieces.
The largest positive difference from blade height must agree within
0.001 mm on all 111 readings. `lost_ever_interpolated` counts broken
neighbours on the field clock. Check all 109 visible readouts after the
two-frame lead-in.

With `--records-root DIR` the reader also checks the original binding
files in `DIR/world/bread/data`. It saves 1,836,386 selected grain centres
and damage values at F134, F252 and F289, plus the translations, rotations,
scales and local offsets of 19,697 crumb points for the complete edit.
The last field sample at 173.32 s has 162 active clumps. The uncut source
ends later with 186. To inspect another instant, use the numeric Python
environment from setup and run this from the repository root, with
`TRIAL` set to the printed run directory and `RECORDS` to `DIR`.

```sh
"$SW_OUT/envs/numeric/bin/python" -B - "$TRIAL" "$RECORDS" <<'PY'
from pathlib import Path
import sys
import numpy as np
from Rendering.harness.film.sampling import Samples
from tasks.daily_life.bread.playback import GrainTrack

with np.load(Path(sys.argv[1]) / "knife.npz", allow_pickle=False) as data:
    curve = Samples(data["time_s"], data["particles"])
    track = GrainTrack(Path(sys.argv[2]) / "world/bread/data", curve, data["display_damage"])
    xyz, damage = track.at(data["source_time_s"][-1])
    print(xyz.shape, damage.max())
PY
```

This is a state reconstruction with zero integration steps. The public data
does not include an end-to-end knife solver. The separate two-hand `tear` experiment uses the
[CD-MPM settings](tear.json). Check its fragment count, carry and clearance
in `run/damage.npz`, `run/log.npz` and `comparison.json`.

### Recover individual grain attributes

With the detailed records, [material.py](material.py) applies the original
crust and damage rules to all 1,836,386 selected grains. The six neighbours
used to expose the interior differ from the twelve used for motion. The
material layer covers F0–261, the field layer F250–360. Choose the layer
explicitly during the 12-frame fade.

```sh
PY="$SW_OUT/envs/numeric/bin/python"
"$PY" -B tasks/daily_life/bread/material.py "$TRIAL/knife.npz" --records-root "$RECORDS" \
  --frame 289 --layer field --out "$TRIAL/grains-289"
"$PY" -B tasks/daily_life/bread/material.py "$TRIAL/knife.npz" --records-root "$RECORDS" \
  --all --out "$TRIAL/all-layers"
```

The first command writes `grains.npz` with positions and radii in metres,
linear RGB, glow, damage, crust weights and active crumbs. F289 has
397,232 grains with a positive field weight, 7,629 grains past the
halfway point of crust removal and 496 active crumb points.
The second evaluates all 373 samples, saving just counts and array
digests to `material.json`. Lighting, occlusion, compositing and the
effect of camera exposure remain outside this check.

### Check the blade against the material points

The [contact reader](contact.py) works with either the public or the
detailed `knife.npz`. Use the output directory from `--variant trajectory`.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/bread/contact.py \
  "$TRIAL/knife.npz" --out "$TRIAL/contact.json"
```

Compare the 157 original saves and the 254 distinct edit times. A ray
along the blade thickness intersects the two triangulated sides.
`peak_mm` is the distance from the deepest material point centre to
the nearer face along that ray. `--strict` fails for any centre inside
the blade. The first set has 85 such saves and the second 86 such times.

For side changes, the point must lie within 5 mm of the mid-plane
and project onto both sides at both ends of the interval.
`opposite_outside` counts transitions with both endpoints outside
the blade. `interpolated_crossings` locates a zero of signed distance
and checks that it is inside the blade. These are crossings of the
reconstructed motion. The integration substeps and force law used
to make the original recording are unavailable.

### Check the blade continuously

Use the completed `trajectory` directory as `TRACK`. The [clearance
check](clearance.py) needs the two unmodified scene files in
`native_sources` from the bread replay. With the offline records, use
`NATIVE="$RECORDS/scenes/bread/replay/native_sources"` in place of the
second line. Install the optional geometry library outside the checkout.

```sh
py="$SW_OUT/envs/numeric/bin/python"
NATIVE="$SW_OUT/replays/bread/replay/native_sources"
uv pip install --python "$py" --target "$SW_OUT/blade-check" --no-deps python-fcl==0.7.0.11
PYTHONPATH="$SW_OUT/blade-check" "$py" -B tasks/daily_life/bread/clearance.py "$TRACK/knife.npz" \
    --native "$NATIVE" --out "$TRACK/clearance"
```

`clearance.json` measures the 130-vertex display blade against the 72
arm and hand meshes and a horizontal plane at z = 0. The handle is
excluded. `shot` uses the original 157 pose keys. `dense_review` uses all
2,691 saved poses to evaluate a separate track at the same cut times.
Both restrict continuous checks to 145.00–174.88 s. `recorded` additionally
checks the discrete source poses outside that interval. In `poses.npz`,
`dense_links` and `dense_blade` are for review only. The comparison
preserves the production data, including its depth and damage readings.

The [motion bound](../../../String_World/harness/measurements/rigid_clearance.py)
subdivides each interpolation interval, bounding point movement by
translation and rotation about the local origin. It subtracts the maximum
possible relative motion from the closest measured blade-to-link distance.
For the worktop, the same method brackets the lowest point to 0.0005 mm.
These bounds apply to the interpolated meshes, without calibration or
tracking error. They provide no physical robot safety margin.

Add `--strict` to require positive lower bounds for the production shot.
This currently fails at F207 and F331. Both use source time 169.84 s,
where the blade dips 0.0161 mm below the plane. The denser track clears
the plane within the edit. It shifts some blade vertices by up to
11.532 mm elsewhere and cannot replace the original cut.

### Check the cut across the blade

Run the [inset check](../../README.md#recover-the-six-scientific-insets)
with `--task bread`. [inset.py](inset.py) uses the inset's linear
interpolation and orthogonalized blade pose. The separate display mesh
uses cubic interpolation. The 6 mm section follows 7,261 material points
on 111 source samples. The first 2 samples precede the 109 visible rows.

The 12 reference neighbours are chosen at rest. Separation at or above
1.5 times the pre-cut bond length excludes a neighbour from the local
deformation fit. At least 5 retained bonds are needed. Once 3 or more
have separated at a sample the point stays marked torn. The reported
stretch is the 99.5th percentile of maximum principal stretch among
eligible intact points within 15 mm of the blade plane.

In `samples.npz` use `valid` to mask unavailable fits. The archive has
198 unavailable fits and 64 negative local determinants, all 64 on torn
points. Avoid interpreting these fits as constitutive stress or a volume
measurement. F289 gives 41 points within 1.2 mm of or inside the projected
blade polygon, 1.3206 for stretch and 67 torn points. These counts have
different domains from the full loaf and the 3D overlap test.

### Verify the existing clip

```sh
python3 -B tasks/run.py bread --variant film --setup
python3 -B tasks/run.py bread --variant film --check
python3 -B tasks/run.py bread --variant film
```

The [clip reader](../../../Rendering/harness/film/check_clip.py) checks all
361 frames and writes `reference.json`. Use `--film-root DIR`
to read local clips or `--records-root DIR` to additionally check the original
production records. These checks generate no images or movies. They verify
reference material and do not stand in for a new physical run.
