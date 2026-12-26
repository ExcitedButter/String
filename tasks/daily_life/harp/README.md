# Harp

[Demo 12 · Film excerpt](video.mp4) · [Run review](../../README.md#task-directory)

Pluck a harp string and inspect sound, vibration and tactile signals. The task ID is `harp`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py harp --setup
python3 -B tasks/run.py harp --check
python3 -B tasks/run.py harp
```

The [stock FEM solver](../../BIMANUAL.md#building-the-solver) runs A4 pluck.
Add `--prepare` to all three commands for CPU-only input generation.
Inspect `harp/inputs/`, `fem/` and `harp/out/` under the run directory.
Read the pitch analysis log, `av_pluck_A4.wav` and `av_pluck_A4_sound.json`. Compare the measured and requested pitch.

Read `receipt.json` and `logs/` in the printed run directory.

## Inputs and interpretation

The [FEM workflow](../../AUDIO.md#task-index) uses `make_pluck.py` and the 47 note configurations in `configs/`.
The default direction comes from each note's `_pluck.direction`. B2 and D1
use a shallower angle and run for 1,637 steps. The other notes use 1,654.
To reproduce the older uniform-angle experiment, pass `--dir 0.8,0.6,0`
to `make_pluck.py` explicitly. It changes the contact and duration of both
exceptional notes. Use the [WAV comparison](../../AUDIO.md#check-recorded-or-newly-generated-sound)
to check sample counts, waveform differences and pitch separately.

The committed `out/` folders retain historical measurements.
The generated signal is synthetic. Human perception requires a listening experiment.

## Other runs

- Add `--variant all47` to each command to pluck the full instrument.
- Add `--variant probes` to prepare and solve all [seven fingertip probes](tactile/probes/README.md). Read `harp/tactile/out/task_<id>_tacmap.npz`.
- Use [harp sensing](tactile/README.md) to measure a previously saved performance.
- The [console](../../../Rendering/harness/audio/harp_console/) is an optional interface.

### Check string modes and support forces

Run the [inset check](../../README.md#recover-the-six-scientific-insets)
with `--task harp`. [inset.py](inset.py) projects the active string onto
its main transverse axis. The stored curve selects the sign once per
string. For F344–551, it checks all 41 samples of the drawn profile,
its peak, the first eight sine coefficients on the original arc-length
grid and the signed soundboard and pin forces. The latter are tension
times the one-sided end slopes with opposite sign conventions. They
are derived estimates, independent of a force transducer.

## Test a fixed numerical solver on all strings

The [transfer check](check_solver.py) measures whether the unchanged
velocity-first A4 solver from round six also works on the other 46 strings.
Use the numeric Python installed by `python3 -B tasks/run.py harp --variant trajectory --setup`.
There is no search or retuning.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/harp/check_solver.py \
  --out "$SW_OUT/a4-transfer.json" --strict
```

Optionally add `--solver "$SW_OUT/a4/solver.py"` to check a completed
[A4 run](../../../String_World/harness/self_evolution/GUIDE.md) byte for byte.
Only the pinned built-in source is executed. For each note the tool tests
the nominal pluck and a shifted, half-amplitude one against independent modal
solutions. Both RMS errors must be below 1 µm. A nonfinite trajectory or
an unstable highest mode also fails. For a mode with acceleration
`−kq − cv` the velocity-first update is strictly stable for positive
`k` and `c` when `h²k + 2hc < 4`. The report gives the ratio of the left
side to 4, evaluated at the highest mode. `--strict` returns 1 if any
note fails. This short displacement test omits fingers, the soundboard,
room acoustics and perceptual scoring.

### Check the harp in the full feature

The published individual clip is silent. The [feature](../../README.md#locate-a-physical-sample-in-the-feature)
uses an edited harp cue mixed with background music. Check that track
from the complete recorded `trajectory.npz`, the original mono performance
and an existing 1080p feature. This command needs FFmpeg and writes JSON.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/harp/check_mix.py "$TRIAL/trajectory.npz" \
  --records-root "$RECORDS" --feature "$FEATURE" --out "$SW_OUT/harp-cue.json"
```

Use a full harp trajectory run for `TRIAL`. The checker identifies pulls
at 2.5 mm, then maps the notes across four performance intervals. The
cue uses 55 attacks, including repeated passages. It crossfades audio
near the midpoints between attacks and preserves the pitch of each note.
The room view and the soundtrack have distinct source clocks.

Read `channels.mid` for the average of the two channels over 787,200 samples.
The lag search spans ±1 second. A positive `peak_lag_samples` places the
best match later in the film. The gain is a least-squares estimate. Background
music and compression contribute to the residual. Use the independent mono
WAV comparison below for the original performance.

## STRING World shot

The [shot record](shot.json) maps `harp` at 30 fps to the task.
The material frame is F205. The readout begins at F344.
Compare string displacement from the rest centreline in mm at F442.

```sh
python3 -B tasks/run.py harp --variant trajectory --setup
python3 -B tasks/run.py harp --variant trajectory --check
python3 -B tasks/run.py harp --variant trajectory
```

The CPU reader writes `trajectory.npz` and `trajectory.json`. It recovers
all 72 robot link transforms, per-string peak excursions at 50 Hz, and the
active string at 41 points for each of 208 instrument readouts. [motion.py](motion.py)
maps the room clock and the repeated 148-frame passage separately. The room
layer extends to F344. The sound view fades in from F330. Measured pitches
come from the original run's audio analysis. The reader computes the theory
from length, mass per unit length and tension. Add `--records-root DIR` for
all 8,348,328 node positions, a fixed-end check and a comparison of the
recovered profiles against the dominant transverse axis for each string.

Run `--variant performance` with the stock FEM executable for the [full arpeggio](../../../String_World/solvers/FEM/app/config/harp_play.json).
The 47 strings run over 11,270 steps of 2 ms. Check `run/stats.csv`, `timing.json`, `run/analysis.json`, `sound.json` and `performance.wav`. The shot samples string shape at 50 Hz and starts from source frame 36. The published clip itself has no audio. A single A4 pluck is a separate diagnostic.

The [score](arpeggio.json) specifies 28 plucks per hand and 15 distinct
pitches. Read `run/notes_analysis.json` for all 56 attacks. The analysis
uses channel 1 (out of the string plane) and a 0.3 s settling interval
after the end of each string's final pluck. Missing notes, silent
attacks and nonfinite pitch or decay estimates fail the run. Compare
`motion_comparison.json` with the [1,128 measured states](observations.json).
All 94 string ends must stay fixed. Add `--records-root DIR` to a full
performance to measure every node against the original positions in
`DIR/仿真记录/fields/harp/strings`. The reference positions use centimetres,
the solver uses metres and the differences are reported in millimetres.

The `sound` section of `motion_comparison.json` checks the newly computed
mono WAV at 48 kHz against the production waveform. It measures 15 distinct
audio windows across 21 passages using the [spectral peak reader](../../../String_World/harness/measurements/pitch.py).
Compare `matching_mHz` against 208, inspect the cent differences and check
`equal_to_production_wav` separately. Identical audio can coexist with
different node positions. The CPU trajectory reader can also measure the
archived WAV when supplied with `--records-root DIR`.

The [room preset](camera.json) supplies the first 345 [camera samples](../../../Rendering/harness/film/README.md#camera-tracks).
This covers the room layer including its fade. The sound insert starts
at F330 with a separate clock. Its original effects and camera are outside
the room reconstruction.

```sh
python3 -B tasks/run.py harp --variant film --setup
python3 -B tasks/run.py harp --variant film --check
python3 -B tasks/run.py harp --variant film
```

The [clip reader](../../../Rendering/harness/film/check_clip.py) checks all
552 frames and writes `reference.json`. Use `--film-root DIR`
to read local clips or `--records-root DIR` to additionally check the original
production records. These checks generate no images or movies. They verify
reference material and do not stand in for a new physical run.

### Check the sound insert

With the full numerical trajectory in `TRACK`, FFmpeg on `PATH`,
the original `harp.mp4` in `CLIPS` and `INSERT` pointing to the older
`07_harp_1203.mp4`, run the [insert check](check_insert.py).

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/daily_life/harp/check_insert.py \
    "$TRACK/trajectory.npz" --film-root "$CLIPS" --insert "$INSERT" \
    --out "$TRACK/insert.json"
```

The check verifies both clip digests, then compares frame-to-frame
brightness changes at offsets of −4 to +4 frames. F330–551 maps to
F379–600 of the insert. The first 15 frames blend two views and are
excluded from the brightness test. For each strong rise on the 47 bars
the report also estimates the time since the nearest motion of that
string across 2.5 mm. Compare `offset_frames` in 30 Hz frames and read
`panel_matches` where the note indicator is visible. This tests edit
timing and note selection. It does not calibrate the insert camera
or measure the vibrating frequency.
