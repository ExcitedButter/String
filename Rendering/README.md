# STRING Rendering

[Harnesses](harness/README.md) compose output from existing trajectories,
sensor data and evaluation records. [Viewers](viewers/) draw mesh and robot
geometry. [Source archives](source/) preserve the original production files.
Tasks own the subject, run parameters and camera presets.

[Wet lab rendering](harness/wet_lab/README.md) covers Blender lighting, CPU prop replacement and dual-camera color finishing.

[Studio rendering](harness/studio/README.md) covers WebGL, Cycles, browser capture and resumable frame jobs.

Start with the [film guide](harness/film/README.md) for recorded material and
field views or the [replay guide](harness/replay/README.md) for saved surfaces.
The [task launcher](../tasks/run.py) runs headlessly and leaves display choices
to this area.

Try the [Cycles still renderer](harness/film/shot.py) from the repository root with
Blender 4.3. The calibration strip needs no downloaded assets. Put outputs
outside the checkout in a new directory.

```sh
export SW_OUT="$HOME/string-results"
blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
  -P Rendering/harness/film/shot.py -- --swatch --profile preview
```

Open `$SW_OUT/Rendering/preview-00001.png`. Options include seven quality and
light path profiles, a frame selector and linear or logarithmic colouring of
an existing scalar attribute. The source scene stays unchanged.

## Choose a renderer

The [CAD harness](CAD/README.md) gives mechanical assemblies 42 material roles
and an optional nine-light studio. Use the materials alone to keep an outdoor
scene’s lighting and background. Run its small motor example to check the
result without importing a model.

Use the lightweight viewer for a quick inspection and the Lab renderer for
material, lighting and camera work. These modules run independently of the Harness.

- [mesh.js](viewers/mesh.js) renders indexed geometry, moving meshes and sampled tubes in WebGL 2. [Surgery](../tasks/daily_life/surgery/README.md) builds an offline viewer with the three grippers, two recorded cameras and measured loads.
- [tactile/](harness/tactile/README.md) draws fingertip contact maps and reports the underlying sensor readings.
- [audio/](harness/audio/Audio_for_Embodied_Manipulation.md) covers sound generation and spatial audio. The [paired views](harness/audio/paired_views.py) use identical front pictures for listening trials and a separate view per run for verification. Try the [listening controls](harness/film/README.md#comparing-sound-over-identical-pictures) on the included movies with FFmpeg.
- [robot.mjs](viewers/robot.mjs) renders live MuJoCo geometry, world transforms and the TCP frame in the [robot arm bench](../tasks/daily_life/robot_arm_lab/README.md). The viewer reads solved poses.
- [replay/](harness/replay/README.md): portable saved-state replay with MuJoCo and Blender.
- [pipette/](harness/pipette/README.md): close-up Cycles renderer of the re-simulated pipette pour.
- [source/maui/](source/maui/): original Lab/Pretty production scripts, unchanged.
- [source/mac/](source/mac/): original preparation, collection, editing and verification scripts.
- [CURRENT_RENDERERS.json](CURRENT_RENDERERS.json): production entry-point index.
- [SOURCE_SHA256SUMS](SOURCE_SHA256SUMS): identities of the preserved production sources.

The portable Blender entry point restores the final objects' original Lab material
node graphs, packed textures, lighting and camera. It also accepts a custom camera.
Historical Pretty scripts include cinematic camera paths and lighting; they retain
their original project paths and need manual adaptation before use on another machine.
They are source records, not a second automatic asset installer.

## Portable use from the repository root

```sh
export SW_OUT="$HOME/string-results"
python tasks/fetch_assets.py cell_culture box
python -m pip install -r Rendering/harness/replay/requirements-blender.txt
python Rendering/harness/replay/blender_replay.py cell_culture --frames 0,450,899 --output "$SW_OUT/pipette-lab" --width 1920 --samples 96
python Rendering/harness/replay/blender_replay.py box --frames all --camera custom --azimuth 12 --output "$SW_OUT/box-new-view"
```

Default rendering uses CPU. Use `--device GPU` only on a GPU you are authorized to
use. PNG indices follow the saved 900-frame/30-second sequence; geometry and poses
are replayed without advancing physics. See [replay/README.md](harness/replay/README.md) for
video encoding, quick previews and the limits of reproduction.

Verify the original production source snapshots:

```sh
cd Rendering
shasum -a 256 -c SOURCE_SHA256SUMS
```

`source/verify_package.py` is itself an archived helper from an older package; use
the checksum command above for this layout. The original source files were not
rewritten to hide historical paths.


## Integrated bimanual renderer

[bimanual/](harness/bimanual/README.md) contains the shared geometry capture, Lab/Cycles
rendering and encoding pipeline. Its task camera/material presets are in
[tasks/<group>/<id>/render_presets](../tasks/BIMANUAL.md).
