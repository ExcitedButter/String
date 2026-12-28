# Card shuffling

[Demo 09 · Film excerpt](video.mp4) · [Run review](../../README.md#task-directory)

Shuffle cards. The task ID is `shuffle`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py shuffle --setup
python3 -B tasks/run.py shuffle --check
python3 -B tasks/run.py shuffle
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/shuffle/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.

## STRING World shot

The [shot record](shot.json) maps `cards` at 30 fps to the task.
The material frame is F134. The readout begins at F192.
Compare resultant contact force per mesh node in N at F288.

```sh
python3 -B tasks/run.py shuffle --variant trajectory --setup
python3 -B tasks/run.py shuffle --variant trajectory --check
python3 -B tasks/run.py shuffle --variant trajectory
```

Read `trajectory.npz` and `trajectory.json`. The [W2 camera](camera.json)
changes from the wide shot to the closer lens at F192. The 360
[camera samples](../../../Rendering/harness/film/README.md#camera-tracks)
use `camera_projection`. The three public camera views use `release_cameras`.
The CPU reader recovers the
mid-surfaces of all 54 cards from the 210 native public snapshots. It
interpolates the 360 shot poses at the two display speeds and checks the
168 panel rows against measurements from the denser G2 recording.
Use `--records-root DIR` for the 362 original states, all force vectors,
the fitted hand transforms and new measurements of the field. Positions
are in metres and forces in newtons.

The displayed gap check uses the 40 nearest triangle centroids per node
over 76 stored states. It excludes triangles belonging to the same card.
An unsigned vertex-to-face sample cannot rule out edge intersections
or contact between saved states.

### Check deck clearance independently

The [mesh check](clearance.py) uses the Flexible Collision Library to test
triangle intersections and distances between all 1,431 pairs of cards at
every saved state. The 0.1 mm threshold comes from the two 0.05 mm contact
offsets in this scene. Only the simulated mid-surfaces of different cards
are covered. This test excludes fingers, smoothed display geometry, each
card's own folds and the intervals between saves.

Set `TRIAL` to a completed trajectory directory. Use `release` for its 210
public samples or `original` for the 362 G2 samples when supplied. On a
fresh `--variant contact` run use `--mode contact` with that run directory.

```sh
uv venv --python 3.11 "$SW_OUT/envs/clearance"
py="$SW_OUT/envs/clearance/bin/python"
uv pip install --python "$py" numpy==2.4.6 python-fcl==0.7.0.11
"$py" -B tasks/daily_life/shuffle/clearance.py "$TRIAL" --mode release --strict --out "$TRIAL/release.json"
"$py" -B tasks/daily_life/shuffle/clearance.py "$TRIAL" --mode edit --out "$TRIAL/edit.json"
"$py" -B tasks/daily_life/shuffle/clearance.py "$TRIAL" --mode review --strict --out "$TRIAL/review.json"
```

`edit` checks the original 360 linearly interpolated poses. On the public
tracks, cards intersect at F71 and F291–293. The dense G2 version has
no intersections but the gap is only 0.0909 mm at F184. Use saved states
to assess contact. For review, `review` selects the nearest whole-deck
state whenever an interpolated pose fails and tests the replacement.
`--strict` returns a nonzero status for any remaining deficit or crossing.
The original tracks, times and readouts stay intact. To reconstruct the
separate review sequence, copy `shot_position_m` from `trajectory.npz`.
For every entry `r` in `review.json` under `replacements`, set
`copy[r["frame"]] = archive[r["key"]][r["index"]]`. Use `time_offset_ms`
to identify where the physical sample time differs from the edit.

### Recover the deck side view

Run the [inset check](../../README.md#recover-the-six-scientific-insets)
with `--task shuffle`. Read `samples.npz` for the 54 middle rows of 15
nodes on each of the 76 saved states. `has_gap` marks where the local
search found another card among the 40 closest triangle centroids.
The 168 displayed gaps interpolate the sampled minima. Counts take
the nearer state, including pairs within 0.3 mm and cards with a
nearby node loaded above 0.02 N. Interpolating a scalar gap can miss
intersections in interpolated geometry. Use the full clearance check
above for that question.

### Recompute the contact dynamics

The [30 Hz FEM extension](../../../String_World/harness/realtime/README.md)
advances all 54 cards with 10 vertices per card and a 4 ms step. It retains
both grips and all four hand colliders. All 217 complete frames and the
partial tail met their deadlines. The independent checks found 54 layers
in the final stack, six changes of side and no clearance violations across
364 saved states. The [stock comparison](../../../String_World/solvers/realtime/README.md#stock-comparisons)
uses the same reduced input. The full simulation below uses 105 vertices
per card.

Run `--variant simulation` with the stock FEM executable for the [54-card scene](../../../String_World/solvers/FEM/app/config/hand_shuffle_phys.json).
Check `inputs.json`, `run/stats.csv`, `run/x_*.npy` and `timing.json` for 3,630 steps of 2 ms, recorded contact and a complete shape cache. The published field uses G2 nodal forces. The stock run writes positions and solver totals. The 900-frame recording has its own timing.

For nodal loads, use `--variant contact` for setup, check and run.
The [measurement build](../../../String_World/solvers/FEM/extensions/measurements/README.md)
saves 362 accepted states at steps 11 through 3,621 in increments of ten.
Read `run/observations/x_N.npy` and `fr_N.npy`. Compare the first 5,670
vertices of each array with the [G2 readings](observations.json).
At step 701, 1,741 nodes in the reference exceed 20 mN and its peak
is 2.53 N. Step 701 is a load checkpoint, separate from clip frame 288.
Both builds write `motion_comparison.json`. The contact build compares
digests of all card positions and nodal forces against the G2 data, checks
the 76 sampled gaps and strains and reports any panel discrepancies.
The stock build interpolates
between its neighbouring saves for position comparisons. Add
`--records-root DIR` to the full run for node-level errors against the
source files under `DIR/仿真记录/G2/delivered_20261128`.

```sh
python3 -B tasks/run.py shuffle --variant film --setup
python3 -B tasks/run.py shuffle --variant film --check
python3 -B tasks/run.py shuffle --variant film
```

The [clip reader](../../../Rendering/harness/film/check_clip.py) checks all
360 frames and writes `reference.json`. Use `--film-root DIR`
to read local clips or `--records-root DIR` to additionally check the original
production records. These checks generate no images or movies. They verify
reference material and do not stand in for a new physical run.
