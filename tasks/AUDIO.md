# Audio tasks

The scenes here generate forces, displacements and labels. [String World
acoustics](../String_World/sensors/audio/README.md) contains the reusable
impact, plate, room and binaural models. The concert harp uses the soundboard
and cavity model in the pinned FEM snapshot. [Rendering](../Rendering/harness/audio/)
owns listening controls and the optional camera workflows.

## Run from the checkout root

Use Python 3.11 and `uv`. Choose an available CUDA device before a full solve.
The [reproduction guide](../REPRODUCIBILITY.md#reproduce-one-task) lists the FEM
compiler requirements. Use the same ID and variant for all three commands.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py harp --setup
python3 -B tasks/run.py harp --check
python3 -B tasks/run.py harp
```

Append `--prepare` to all three lines to inspect the input files on CPU.
Each invocation has its own directory. Check `receipt.json` for the selected
build, actual steps and file digests. The `logs/` directory holds command
output. Keep new measurements separate from the imported recordings.

To check the optional impact and room model without a GPU, use the
[acoustic checks and benchmark](../String_World/sensors/audio/README.md#check-physics-and-cost).
The [comparison commands](../Rendering/harness/audio/physaudio/README.md)
read existing task runs and use the separate acoustics environment.

For a single GPU, add `--reuse-device` to setup, check and full execution
for `selfdrop`, `tabledrop`, `clutter`, `harp --variant all47` or
`harp --variant probes`. This runs all generated scenes in order through
one [FEM worker](../String_World/harness/fem/segment_driver.py), loading a
fresh scene and writing a separate simulation log for each case. Leave
the flag off to use the standard per-device queue for the drop and pluck sets.

Use the [FEM timing check](BIMANUAL.md#check-step-times-and-solver-flags)
for solver cost and convergence flags. Acoustic synthesis, video rendering
and playback have distinct timing budgets.

## Check recorded or newly generated sound

Run these commands at the repository root in the FEM Python environment.
The first reads 80 baseline WAV files. The second checks 33 optional
impact and room recordings across the five non-harp tasks. For a new solve
point `--run` at its directory containing `receipt.json`. Use
`harp --variant all47` for the plucks and `basketball --variant audio`
for the dribble.

```sh
"$SW_OUT/envs/fem/bin/python" -B tasks/check_audio.py --out "$SW_OUT/audio-check.json"
"$SW_OUT/envs/fem/bin/python" -B tasks/check_audio.py --physical --out "$SW_OUT/room-check.json"
"$SW_OUT/envs/fem/bin/python" -B tasks/check_audio.py --task selfdrop --run "$RUN" --strict --require-identical --require-events
```

`--strict` fails if any signal criterion fails. `--require-identical` separately
requires exact WAV bytes. A fresh result can match the recording and still
fail a signal check. Add `--require-events` to compare the parsed clips of
the four directional tasks or both lists of shakebox impacts. For directional
tasks the report also compares the complete label file byte for byte.
Use a new path for each report.

Add `--physical` to the last command to compare fresh `out_phys` files with
the imported room recordings. The original room and modal random states were
not saved. To check repeatability, synthesize twice from the same simulation
in separate directories with empty caches and compare those outputs to each
other. Keep the archive as a separate reference. Reflections can raise the
error of a direct-path fit, so inspect the individual events in the report.

* **Drop, clutter and basketball** use the original impact times, including
  on new solves. A 25 ms window starts 5 ms before each event. Fit relative ear
  delay and shadow from the two channels using the sphere model. Require an
  unexplained power fraction at most 5% and delay error at most 0.05 ms.
  Basketball uses the mean delay across nine bounces per listener. For the
  lateral check, delays below 0.15 ms in magnitude count as central. Compare
  the last impact of each drop, the order of three fixed positions in clutter
  and the side of each listener in basketball. A central cue cannot distinguish
  front from back. A moving ball need not finish in its release sector.
* **Shakebox** checks that only the loose case registers impacts and that
  it has more mean square energy. Both sidecar reports must specify the same
  gain and noise floor.
* **Harp** measures a spectral peak near the nominal note in each isolated
  pluck. Flag deviations above 10 cents. The soundboard can change the
  strongest peak. For the performance, see [the separate score and timeline
  checks](daily_life/harp/README.md).

These are screening thresholds for the recorded scenes. They do not establish
perceptual accuracy, room transfer or absolute force calibration.

## Task index

| Task | Arguments after `tasks/run.py` | What to check |
| --- | --- | --- |
| [harp](daily_life/harp/README.md) | `harp`, `harp --variant all47`, `harp --variant performance` | A4, 47 individual plucks or a continuous arpeggio. Inspect contact, frequency, decay and endpoint motion. |
| [shakebox](daily_life/shakebox/README.md) | `shakebox` | Compare the loose and fixed trajectories and both impact lists. |
| [basketball](Olympics/basketball/audio/) | `basketball --variant audio` | Verify the prescribed dribble, seven listener bearings and the stereo labels. The simplified head model omits the pinna. |
| [tabledrop](daily_life/tabledrop/README.md) | `tabledrop` | Check the landing points and direction labels of nine trials. |
| [selfdrop](daily_life/selfdrop/README.md) | `selfdrop` | Check the impact time, position and stereo direction of nine trials. Robot motion is prescribed. |
| [clutter](daily_life/clutter/README.md) | `clutter` | Compare the labeled impact order and trajectories for all six permutations. |

## Evidence and scope

Use the WAV files and their neighboring JSON measurements for analysis. A
nonempty WAV by itself cannot establish pitch or direction accuracy. A
matching trajectory also leaves microphone placement, room response and
perceptual evaluation to be checked separately. The isolated harp-pluck
study and the two-hand [STRING World shot](daily_life/harp/shot.json) use different
motions. The latter has no audio stream in its published reference clip.

The imported audio scenes come from wx83’s `audio_signal_out` and
`audio_signal` branches. [Migration records](layout-migration.json) retain
source identities. Identical inputs within a task are shared. The two drop
tasks have separate motions and output directories.
