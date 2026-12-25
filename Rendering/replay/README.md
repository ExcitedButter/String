# Saved-state replay and Lab rendering

Run the commands below from the repository root. Available objects are `rope`,
`cloth`, `shuffle`, `bread`, `pipette`, `shoelace`, and `box`. Each owns its
`asset.json`, `experience/`, and `replay/` under `Objects/<case>/`.

## Download the final assets

```sh
python Objects/fetch_assets.py --all
python Objects/fetch_assets.py --all --verify
```

The private release requires an existing `GH_TOKEN` or `GITHUB_TOKEN` with read
access. Alternatively, obtain the release parts through an authenticated browser
and use `--from-dir /path/to/release-parts`. Every part and unpacked file is checked
against the committed SHA-256 manifest. Existing customized files are not replaced.

The payloads include meshes, exact saved rigid transforms, evaluated deformable
and fluid surfaces, native source-state archives, original Lab cameras, packed
texture images, Blender material graphs, world lighting and lights. Original Mac,
Maui and GreatLakes project directories are not runtime dependencies of these two
portable renderers.

## Quick MuJoCo preview

```sh
python -m pip install -r Rendering/replay/requirements.txt
python Rendering/replay/replay.py rope --output /tmp/rope.mp4
python Rendering/replay/replay.py pipette --camera custom --azimuth 12 --output /tmp/pipette-new-view.mp4
```

On headless Linux use `MUJOCO_GL=egl PYOPENGL_PLATFORM=egl` with a permitted GPU,
or `MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa` if software OSMesa is installed.
The MuJoCo preview has simplified raster shading; it does not reproduce Cycles
refraction, procedural materials or all shadow details.

## Original Lab appearance or a new camera

```sh
python -m pip install -r Rendering/replay/requirements-blender.txt
python Rendering/replay/blender_replay.py pipette --output /tmp/pipette-lab --frames 0,450,899 --width 1920 --samples 96
python Rendering/replay/blender_replay.py pipette --output /tmp/pipette-new-view --frames all --camera custom --azimuth 12 --width 1920 --samples 96
ffmpeg -framerate 30 -i /tmp/pipette-new-view/%04d.png -c:v libx264 -crf 18 -pix_fmt yuv420p /tmp/pipette-new-view.mp4
```

Blender4.5/bpy restores the original material graphs, embedded images, world,
lights and color management. Default device is CPU. The native focal length,
principal point, pixel aspect and camera pose are preserved. These are estimated
alignments to the recordings, not certified hardware calibration. Hardware and
denoiser versions can change individual pixels. Historical Pretty production
scripts and their camera paths are listed in [../CURRENT_RENDERERS.json](../CURRENT_RENDERERS.json).

## Reproduction scope

Each sequence has900display frames/30seconds and retains the accepted editorial
mapping. Native source states remain under `replay/native_sources/`. Replay reads
cached states; it does not integrate dynamics and has no stochastic physical step.
New physical simulation requires the task-specific solver, initial conditions and
controller setup. Pinning the upstream solver does not guarantee bitwise physical
resimulation of historical experiments.

The105Events and41candidate Schemas stay with their objects. Full-history review
coverage and exclusions are linked from `Objects/<case>/experience/`. See
[../../Objects/validation/](../../Objects/validation/) for prior validation scopes
and `Objects/payloads.json` for this release's exact payload identities. The current
layout's verification receipt is `Objects/validation/full-repository-migration.json`.
Sampled appearance checks do not mean a human watched every frame.
