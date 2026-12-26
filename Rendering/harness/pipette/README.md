# Pipette pour close-up renderer

`render_pipette_closeup.py` renders close-up frames of the pipette pour in Blender
Cycles. It shows the tube, the BOMEX beaker, the left hand and the water on a curved
studio backdrop, at the replay's own timing. It reads a folder holding
`cell_culture/replay/`: `tasks` itself (the recorded water), or the folder
`tasks/daily_life/cell_culture/pour/mesh_pipette.py` builds (the same replay with its water
rebuilt from the re-simulated run). The meshes and poses are used as they are. Only
the scene around them differs from [replay/blender_replay.py](../replay/README.md): the
room, worktop and racks are left out, four area lights replace the Lab rig's, and the
water has its own dyed or clear material. The Lab glass, metal and plastic materials
are kept.

The task, its settings and the camera preset are in
[tasks/daily_life/cell_culture/pour](../../../tasks/daily_life/cell_culture/pour/README.md). From the repository root,
after `bash tasks/daily_life/cell_culture/pour/run.sh mesh` (or `simulate mesh`):

```sh
blender -b --factory-startup -P Rendering/harness/pipette/render_pipette_closeup.py -- \
    --root $SW_OUT/cell_culture/pour/root --frames 726:840 \
    --width 1920 --height 1080 --samples 256 --device GPU --water dyed \
    --water-color 0.10,0.55,0.90 --exposure -2 --backdrop 0.26,0.215,0.17 \
    --camera=-0.09,-0.257,0.328 --target=-0.09,0.77,0.11 \
    --round-heel 1.2 --ground-drop 0.1 --output $SW_OUT/cell_culture/pour/closeup
```

`--frames` takes display frames of `frames.json`: a comma list, `A:B` for a range. Each
frame is written as `NNNN.png` with a `NNNN.json` note of its setup (rig, camera, look,
source frame). To encode at the display's 30 fps:

```sh
ffmpeg -framerate 30 -start_number 726 -i $SW_OUT/cell_culture/pour/closeup/%04d.png \
    -c:v libx264 -crf 16 -pix_fmt yuv420p $SW_OUT/cell_culture/pour/closeup.mp4
```

Options that change the look, beyond the camera:

- `--water clear|dyed`, `--water-color`, `--water-density`: the water's absorption.
  Shadow rays pass through it, tinted, since Cycles without caustics would cast a black
  shadow.
- `--round-heel MM`: a render-time bevel on the beaker glass's edges sharper than 20
  degrees. The asset is unchanged.
- `--ground-drop MM`: the backdrop floor below z = 0. The beaker stands on z = 0
  within microns, and a shared plane flickers from frame to frame.

The default device is the GPU (CUDA). Use `--device CPU` where no GPU is available or
authorized. Cycles on a GPU is not bit-exact between runs.
