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

[inset.py](inset.py) projects the active string onto
its main transverse axis. The stored curve selects the sign once per
string. For F344–551, it checks all 41 samples of the drawn profile,
its peak, the first eight sine coefficients on the original arc-length
grid and the signed soundboard and pin forces. The latter are tension
times the one-sided end slopes with opposite sign conventions. They
are derived estimates, independent of a force transducer.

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
