# Lab / Pretty rendering

The reusable renderers and the original production source snapshots live here.
They run independently of the Harness; importing the Harness does not start rendering.

- [robot_viewer/scene.mjs](robot_viewer/scene.mjs) renders live MuJoCo geometry, world transforms and the TCP frame in the [robot arm bench](../Objects/robot_arm_lab/README.md). The viewer reads solved poses.
- [replay/](replay/README.md): portable saved-state replay with MuJoCo and Blender.
- [pipette_pour/](pipette_pour/README.md): close-up Cycles renderer of the re-simulated pipette pour.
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
python Objects/fetch_assets.py --all
python -m pip install -r Rendering/replay/requirements-blender.txt
python Rendering/replay/blender_replay.py pipette --frames 0,450,899 --output /tmp/pipette-lab --width 1920 --samples 96
python Rendering/replay/blender_replay.py box --frames all --camera custom --azimuth 12 --output /tmp/box-new-view
```

Default rendering uses CPU. Use `--device GPU` only on a GPU you are authorized to
use. PNG indices follow the saved 900-frame/30-second sequence; geometry and poses
are replayed without advancing physics. See [replay/README.md](replay/README.md) for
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

[bimanual/](bimanual/README.md) contains the shared geometry capture, Lab/Cycles
rendering and encoding pipeline. Its task camera/material presets are in
[Objects/bimanual/render_presets](../Objects/bimanual/render_presets/).
