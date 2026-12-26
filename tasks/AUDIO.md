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

## Review recorded or newly generated sound

Use the run receipt to identify the solver, material, sample rate and audio track.
For a repeat run, compare duration, peak level and the timing of impacts against
the selected recording. Keep generated clips and any comparison outputs under
`SW_OUT`.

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
