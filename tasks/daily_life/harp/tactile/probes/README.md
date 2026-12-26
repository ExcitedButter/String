# FEM string probe tasks

Source: wx83's tactile branch. Each ID below has a named section, a
`configs/<id>.json` and `assets/<id>/`. The shared
[gen_string_task.py](gen_string_task.py) builds the scenario and
[make_task_clip.py](../../../../../Rendering/harness/tactile/probes.py) presents its saved results.
Reusable sensing is in [Solver/Tactile/fem](../../../../../String_World/sensors/tactile/README.md).

| ID | Goal | Config / assets |
| --- | --- | --- |
| [tension](#tension) | Distinguish string tension | [config](configs/tension.json), [assets](assets/tension/) |
| [thickness](#thickness) | Distinguish string diameter | [config](configs/thickness.json), [assets](assets/thickness/) |
| [count](#count) | Count strings crossed | [config](configs/count.json), [assets](assets/count/) |
| [two_strings](#two_strings) | Distinguish two contacts from one | [config](configs/two_strings.json), [assets](assets/two_strings/) |
| [vibration](#vibration) | Detect vibration and damp it | [config](configs/vibration.json), [assets](assets/vibration/) |
| [loudness](#loudness) | Compare release force with subsequent sound | [config](configs/loudness.json), [assets](assets/loudness/) |
| [slip_off](#slip_off) | Detect a string moving off the fingertip | [config](configs/slip_off.json), [assets](assets/slip_off/) |

## Shared run procedure

The setup command writes a configuration and probe meshes under
`$SW_OUT/harp/tactile/probes/inputs/`. Each task has a JSON file and a
folder of the same name. The clip tool uses this generated set when present,
otherwise it uses the archived inputs linked above. Ray casting requires
Warp. Preparing the input files only uses CPU libraries.

From the repository root, with a built FEM `cs_run`, the original harp assets,
sensor maps and compatible Python environment:

```sh
source String_World/env.sh
sw_probe_task=tension  # replace with one of the seven IDs above
"$SW_PY" tasks/daily_life/harp/tactile/probes/gen_string_task.py "$sw_probe_task"
(cd "$SW_FEM" && "$SW_CS_RUN" "$SW_OUT/harp/tactile/probes/inputs/$sw_probe_task.json" --output "$SW_FEM_OUTPUT/tactile_task_$sw_probe_task")
mkdir -p "$SW_OUT/harp/tactile/out"
"$SW_PY" String_World/sensors/tactile/backends/fem/tactile_from_run.py "$SW_FEM_OUTPUT/tactile_task_$sw_probe_task" --out "$SW_OUT/harp/tactile/out/task_${sw_probe_task}_tacmap.npz"
"$SW_PY" Rendering/harness/tactile/probes.py "$sw_probe_task"
```

The generator writes the configuration, probe meshes and `probe_kf.npy`
to the external inputs folder. For all seven numerical trials in one directory,
use `python3 -B tasks/run.py harp --variant probes` after setup and check.
The last, optional command above belongs to the rendering harness.
The probe frame has strings along z in the x=0 plane, a pad approaching from +x
and its tip toward +y; geometry is in metres and the timestep is 0.002 seconds.

Checks below describe what to inspect, not newly measured acceptance results.
See the [historical task table](../README.md#probe-tasks-what-touch-tells-and-a-camera-does-not),
[sensor checks](../README.md#tests) and [model limits](../README.md#limits).
The fingertip follows keyframes and sensing is reconstructed afterwards;
these tasks do not implement a tactile feedback controller.

## tension

Use `sw_probe_task=tension`. Press visually identical strings with tensions of
100, 200 and 400 N by 4 mm. Inspect normal force and peak depth across the three
holds; the intended comparison is their ordering. Source: `build()`'s `tension`
case; inputs are [configs/tension.json](configs/tension.json).

## thickness

Use `sw_probe_task=thickness`. Press strings approximately 0.5, 1.5 and 3.0 mm
across at the same 80 N tension. Compare contact stripe width in the Tacmap;
the measurement is geometry, not a calibrated real-pad diameter estimator.
Inputs: [configs/thickness.json](configs/thickness.json).

## count

Use `sw_probe_task=count`. Sweep the pad over five strings 12 mm apart and
inspect the number and timing of contact peaks against the five source strings.
Inputs: [configs/count.json](configs/count.json).

## two_strings

Use `sw_probe_task=two_strings`. Press two strings 7 mm apart, then a single
string. Inspect whether the pad image shows two spatial stripes versus one.
Inputs: [configs/two_strings.json](configs/two_strings.json).

## vibration

Use `sw_probe_task=vibration`. Compare light contact on silent and ringing bass
strings, then press the ringing string to damp it. Inspect contact intermittency
and the subsequent reduction in fluctuations. The historical mute clip selects
the final part of this same run; there is no eighth independent config or task ID.
Inputs: [configs/vibration.json](configs/vibration.json).

## loudness

Use `sw_probe_task=loudness`. Release one string from 2, 4 and 8 mm deflections.
Compare pre-release reconstructed force with the subsequent simulated bridge
signal. Acoustic amplitude here does not establish perceived real-world loudness.
Inputs: [configs/loudness.json](configs/loudness.json).

## slip_off

Use `sw_probe_task=slip_off`. Press and slide along a string until it leaves the
fingertip. Inspect stripe motion and contact loss, with the pad-coverage limit in
mind: losing the image does not prove all fingertip contact ended.
Inputs: [configs/slip_off.json](configs/slip_off.json).
