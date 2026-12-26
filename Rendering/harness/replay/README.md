# Saved-state replay and Lab rendering

Run the commands below from the repository root. Available objects are `rope`,
`cloth`, `shuffle`, `bread`, `pipette`, `shoelace`, and `box`. Each owns its
`asset.json`, `experience/`, and `replay/` under `tasks/daily_life/<case>/`.

## Download the final assets

```sh
python tasks/fetch_assets.py --all
python tasks/fetch_assets.py --all --verify
```

The [object release](https://github.com/ExcitedButter/String/releases/tag/objects-20261116)
is public. For offline installation, use `--from-dir /path/to/release-parts`.
Every part and unpacked file is checked
against the committed SHA-256 manifest. Existing customized files are not replaced.

The payloads include meshes, exact saved rigid transforms, evaluated deformable
and fluid surfaces, native source-state archives, original Lab cameras, packed
texture images, Blender material graphs, world lighting and lights. Original Mac,
Maui and GreatLakes project directories are not runtime dependencies of these two
portable renderers.

## Quick MuJoCo preview

```sh
python -m pip install -r Rendering/harness/replay/requirements.txt
python Rendering/harness/replay/replay.py rope --output /tmp/rope.mp4
python Rendering/harness/replay/replay.py cell_culture --camera custom --azimuth 12 --output /tmp/pipette-new-view.mp4
```

On headless Linux use `MUJOCO_GL=egl PYOPENGL_PLATFORM=egl` with a permitted GPU,
or `MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa` if software OSMesa is installed.
The MuJoCo preview has simplified raster shading; it does not reproduce Cycles
refraction, procedural materials or all shadow details.

## Original Lab appearance or a new camera

```sh
python -m pip install -r Rendering/harness/replay/requirements-blender.txt
python Rendering/harness/replay/blender_replay.py cell_culture --output /tmp/pipette-lab --frames 0,450,899 --width 1920 --samples 96
python Rendering/harness/replay/blender_replay.py cell_culture --output /tmp/pipette-new-view --frames all --camera custom --azimuth 12 --width 1920 --samples 96
ffmpeg -framerate 30 -i /tmp/pipette-new-view/%04d.png -c:v libx264 -crf 18 -pix_fmt yuv420p /tmp/pipette-new-view.mp4
```

Blender 4.5/bpy restores the original material graphs, embedded images, world,
lights and color management. Default device is CPU. The native focal length,
principal point, pixel aspect and camera pose are preserved. These are estimated
alignments to the recordings, not certified hardware calibration. Hardware and
denoiser versions can change individual pixels. Historical Pretty production
scripts and their camera paths are listed in [../CURRENT_RENDERERS.json](../../CURRENT_RENDERERS.json).

## Reproduction scope

Each sequence has 900 display frames over 30 seconds and retains the accepted editorial
mapping. Native source states remain under `replay/native_sources/`. Replay reads
cached states; it does not integrate dynamics and has no stochastic physical step.
New physical simulation requires the task-specific solver, initial conditions and
controller setup. Pinning the upstream solver does not guarantee bitwise physical
resimulation of historical experiments.

The105Events and41candidate Schemas stay with their objects. Full-history review
coverage and exclusions are linked from `tasks/daily_life/<case>/experience/`. See
[../../Rendering/harness/replay/verification/](verification/) for prior validation scopes
and `tasks/downloads.json` for this release's exact payload identities. The current
layout's verification receipt is `Rendering/harness/replay/verification/full-repository-migration.json`.
Sampled appearance checks do not mean a human watched every frame.
