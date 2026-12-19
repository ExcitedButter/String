# Audio tasks

Imported from wx83's `audio_signal_out` (which includes `audio_signal`); source
commits are recorded in [layout-migration.json](layout-migration.json).

Within each of `selfdrop`, `tabledrop` and `shakebox`, the configurations
reference a single copy of each identical input. The two drop tasks use
different motions. The complete original filenames and unused tabledrop
inputs remain available in the [import revision](https://github.com/ExcitedButter/String/tree/6b974a8f9950e2943c38c2e4e6e8dc89d7964b47/tasks).

This directory owns the task definitions, configs, generators, labels, console,
ablations and curated outputs: harp plucks (`harp/make_pluck.py`, 47 configs),
`shakebox/`, `basketball/audio/`, `tabledrop/`, `selfdrop/` and `clutter/`.
Reusable physical acoustics and binaural filters are in
[String_World/Audio](../String_World/Audio/README.md).

From the repository root, activate a suitable solver environment and use:

```sh
source String_World/extensions_env.sh
python tasks/harp/make_pluck.py --help
bash tasks/harp/run_pluck.sh A4 0
```

The actual run needs a built FEM `cs_run`, the harp assets and the dependencies
of the original scripts. Set SW_PY/SW_SOLVER/STRING_WORLD_FEM as required. The
scripts resolve the checkout instead of requiring the contributor's old home
folder. Keep new raw outputs outside the checkout (SW_OUT); imported out/ and
out_phys/ directories are recorded evidence. See the root README's data rules.

[Task design](../Rendering/audio/Audio_for_Embodied_Manipulation.md), [prompts](../Rendering/audio/PROMPTS.md) and
[physical sound notes](../Rendering/audio/physaudio/README.md) retain the original assumptions,
controls and limitations. The low-cost modal-bank sound and the --phys model are
different models; do not describe both as calibrated ground truth. Directory
integration does not rerun or newly validate the archived experiments.

The [original batch runs](https://github.com/ExcitedButter/String/tree/6b974a8f9950e2943c38c2e4e6e8dc89d7964b47/tasks)
retain the raw simulation logs, three console sessions and temporary silent
videos. Each temporary video track also appears in a finished clip here.
Current runs write logs and console sessions under the external output root.

## Task index

Each row is one task, with its own folder or named section below. The 47 harp
notes, bearings, seeds, drop directions and accident orders are variants of these
six tasks. `harp/console/`, `Rendering/audio/robot/` and `Rendering/audio/physaudio/` support the suite and are not
additional tasks.

| Task | Source / configuration | Entry point |
| --- | --- | --- |
| [harp_pluck](#harp_pluck) | [make_pluck.py](harp/make_pluck.py), [configs](harp/configs/) | `harp/run_pluck.sh <note> <gpu>` |
| [shakebox](#shakebox) | [shakebox](shakebox/), `configs/shake_{loose,fixed}.json` | `shakebox/make_pair.sh <tag> <gpu>` |
| [basketball](#basketball) | [basketball](basketball/audio/), `configs/bb.json` | `basketball/audio/make_set.sh <name> <gpu>` |
| [tabledrop](#tabledrop) | [tabledrop](tabledrop/), `configs/drop_<direction>_s<seed>.json` | `tabledrop/run_set.sh [seeds...]` |
| [selfdrop](#selfdrop) | [selfdrop](selfdrop/), `configs/drop_<direction>_s<seed>.json` | `selfdrop/run_set.sh [seeds...]` |
| [clutter](#clutter) | [clutter](clutter/), `configs/acc_<order>.json` | `clutter/run_set.sh` |

Start from the repository root with the environment above. FEM runs use
a built `cs_run`. Choose devices with `CUDA_VISIBLE_DEVICES` for the drop and
clutter batches. Without an override the task launchers retain their previous
device assignments. Use separate `SW_FEM_OUTPUT` directories for the two
drop tasks because their left and right run names overlap.

To inspect generated inputs on CPU, add `--prepare`. This runs the same
generators and skips the solver and renderer.

```sh
export SW_FEM_OUTPUT="$SW_OUT/selfdrop/fem"
bash tasks/selfdrop/run_set.sh --prepare 0
export SW_FEM_OUTPUT="$SW_OUT/tabledrop/fem"
bash tasks/tabledrop/run_set.sh --prepare 0
export SW_FEM_OUTPUT="$SW_OUT/clutter/fem"
bash tasks/clutter/run_set.sh --prepare
```

New meshes and keyframes are in `$SW_OUT/<task>/inputs/<case>/` beside
`<case>.json`. The dribble uses `$SW_OUT/basketball/audio/inputs/`. For
a named case the sound and camera scripts read its generated configuration
if available, falling back to the bundled one. Without explicit case names,
batch tools list the generated set first and use the archive if the set is
empty. Use a fresh `SW_OUT` to isolate another experiment. The original
assets and recorded trials stay in the checkout.

The [paired camera renderer](../Rendering/audio/paired_views.py) uses a single
concealed front view across the cases in a listening test. Each verification
view shows its own run. Set `JOBS` to limit simultaneous renders.
For `selfdrop`, run these commands after simulation in the same environment.

```sh
"$SW_PY" tasks/selfdrop/drop_sound.py
"$SW_PY" tasks/selfdrop/drop_sound.py --phys
bash tasks/selfdrop/render_norobot.sh
bash tasks/selfdrop/render_set.sh
bash tasks/selfdrop/stage_page.sh
```

The two renders use the original mixes in `out`, the room model in `out_phys`
and the visual robot with the room model in `out_robot`. To check the audio
controls without a GPU, run only the last command with an empty `SW_OUT`.
It reads the shipped movies and writes new mute, mono and channel-swap
copies below `$SW_OUT/selfdrop/`. The video stream stays unchanged. An
optional output directory after `stage_page.sh` receives the seed-0 page clips.

Compare the simulated trajectories and generated labels with the check
views. These tests do not establish human audio recognition performance.

## harp_pluck

Goal: pluck a selected concert-harp string and inspect its motion and sound.
Implementation: [make_pluck.py](harp/make_pluck.py), [run_pluck.sh](harp/run_pluck.sh),
[render_pluck.sh](harp/render_pluck.sh); inputs are the harp assets and
`configs/av_pluck_<note>.json`. Run `bash tasks/harp/run_pluck.sh A4 0`.
The [47-note launcher](../tasks/harp/run_all47.sh) is a sweep of the same task.
Inspect the solver's string/contact outputs and the selected note's audio/render;
there is no separate learned-policy success gate. New simulations use
`SW_FEM_OUTPUT`; the committed `out/` contains historical examples.

## shakebox

Goal: distinguish loose parts from fixed contents inside an opaque shaken box.
[gen_shake.py](shakebox/gen_shake.py) creates matched `loose`/`fixed` scenes;
[impact_sound.py](shakebox/impact_sound.py) creates sound and impact labels.
Run `bash tasks/shakebox/make_pair.sh shake 0`.
Check the impact list and cutaway clips; the opaque pair deliberately shares
identical video frames. Outputs use `$SW_AUDIO_OUT/shakebox/`; the task folder's
`out*` directories retain archived audio, labels and video.

## basketball

Goal: infer the bearing of a dribbling ball behind a listener from binaural sound.
[gen_dribble.py](basketball/audio/gen_dribble.py) and [shoot.py](basketball/audio/shoot.py)
produce the motion; [dribble_sound.py](basketball/audio/dribble_sound.py) creates the
bearing variants. Run `bash tasks/basketball/audio/make_set.sh bb 0`.
The launcher runs [check_dribble.py](basketball/audio/check_dribble.py); inspect
`bb_labels.json` and verification views alongside the generated WAV files under
`$SW_AUDIO_OUT/basketball/audio/`. The head model does not include a pinna.

## tabledrop

Goal: localize a ball that drops beyond the far edge of a table into a blind spot.
[gen_drop.py](tabledrop/gen_drop.py) selects `left`, `right` or `back` and a seed.
Run `bash tasks/tabledrop/run_set.sh 0` for the three directions
with seed 0; then use [drop_sound.py](tabledrop/drop_sound.py) and
[render_drop.sh](tabledrop/render_drop.sh) for audio and views.
[check_drop.py](../Rendering/audio/check_drop.py), bounce labels and verification views
provide the trajectory checks. Outputs use `$SW_AUDIO_OUT/tabledrop/`.
The hidden ramp is an explicit scene construction, not a learned recovery policy.

## selfdrop

Goal: localize a ball slipping toward the robot and below its head-camera view.
[gen_drop.py](selfdrop/gen_drop.py) selects `left`, `right` or `under` and a seed.
Run `bash tasks/selfdrop/run_set.sh 0`; audio and rendering use
[drop_sound.py](selfdrop/drop_sound.py) and [render_set.sh](selfdrop/render_set.sh).
Check [check_drop.py](../Rendering/audio/check_drop.py), bounce labels and visibility flags
under `$SW_AUDIO_OUT/selfdrop/`. The robot visualization does not add a dynamically
coupled grasp. Use a distinct `SW_FEM_OUTPUT` for tabledrop and selfdrop runs:
their imported launchers reuse names such as `drop_left_s0`.

## clutter

Goal: identify the latest of three occluded falling-object events on a table.
[gen_clutter.py](clutter/gen_clutter.py) selects one of six orders of left, right
and far. Run `bash tasks/clutter/run_set.sh`; sound/labels and
views use [accident_sound.py](clutter/accident_sound.py) and
[render_set.sh](clutter/render_set.sh).
Check event times, bearings and `answer_latest` against the verification views
under `$SW_AUDIO_OUT/clutter/`. The final visible state is shared across orders;
the ordering labels describe scripted experiments, not policy success.
