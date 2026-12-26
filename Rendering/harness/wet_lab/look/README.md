# Cool bench lighting and two-camera finishing

[lighting.py](lighting.py) changes the physical light transport of a Blender scene.
[movie.py](movie.py) works on two pictures inside a delivered video. Use the first
for a new render and the second when the original timing and overlays must carry
through unchanged. Neither path simulates objects or edits an animation.

## Cycles lighting

Use Blender 4.3 with a disposable copy of the scene in memory. Set the bench
origin in scene coordinates, with +Z up and the main camera on the negative Y
side. The six area lights include a large soft key, a rear strip, narrow side
reflections, camera fill and a separate room wash. The world adds cool ambient
light. Panel positions and dimensions scale with scene units and powers scale
with their square. Adjust `power` for the room and `exposure` in stops for the
display. The AgX view and a moderate glossy filter retain the bright edge of a
reflection. Camera focal lengths, transforms and depth of field stay as authored.

Assign a `bench_role` property to a mesh or one of its materials, or pass a
resolver taking the object, source material and slot index. Return `None` to
keep a slot as it is. Roles cover brushed and polished steel, alloy, graphite,
shell, enamel, cabinet, rubber, glass and clear polymer. See
[SURFACES](lighting.py) for the linear RGB values and Principled BSDF inputs.
Metal uses directional roughness. The brushed finish also varies roughness
and normals along local X. Apply object scale before authoring new assets
if the physical brush pitch matters. Use closed solids for transmission.
Preserve existing absorption, print and indicator shaders by leaving them unmapped.

```python
from Rendering.harness.wet_lab.look.lighting import apply

report = apply(scene, origin=(0, 0, 0), power=1., exposure=-.5)
```

Call once per scene load. Only existing material slots are eligible. The rig
hides direct scene lights by default and replaces the world. Emissive surfaces
and lights inside collection instances can still illuminate the room. Slot
overrides are per object. All instances of the same object see those overrides.
The proof runner leaves the source file on disk untouched.

### Render a still from each camera

Create a settings file outside the checkout. Supply actual camera names and map
the original material names to roles. The optional `source_sha256` pins the scene.
Use the native picture sizes before any overlay was added.

```json
{
  "materials": {"Counter": "brushed", "Housing": "shell", "Trim": "polished"},
  "views": [
    {"camera": "Main", "width": 1176, "height": 944},
    {"camera": "Detail", "width": 740, "height": 944}
  ],
  "rig": {"origin": [0, 0, 0], "power": 1.0, "exposure": -0.5}
}
```

Run from the repository root with an existing external `SW_OUT`. Choose an
unused result name. The proof uses the [CAD sampling defaults](../../../CAD/finish.py)
and [Studio device selector](../../studio/cycles_device.py).

```sh
LOOK="$PWD/Rendering/harness/wet_lab/look"
CUDA_VISIBLE_DEVICES='' nice -n 15 blender -b -t 4 --factory-startup --disable-autoexec \
  "$SCENE" --python-exit-code 1 -P "$LOOK/proof.py" -- \
  "$SW_OUT/settings.json" proof --frame 1 --percent 50 --samples 12 --device CPU
```

Inspect `proof/view-1.png`, `proof/view-2.png` and `proof/proof.json` under
`SW_OUT`. The runner compares non-light transforms and camera optics before
and after rendering the selected frame. This verifies that frame only.

## Streaming finish

Requires Python 3.11+, Pillow, a C++17 compiler and FFmpeg with libx264 and
FFprobe. The current layout accepts silent H.264 MP4 at 1920 × 1080, 24 fps,
time base 1/24000, limited-range BT.709 planar YUV 4:2:0. The release JSON
must contain the input `sha256` and a `cues` array of [milliseconds, label]
pairs. Use a fresh candidate name in an external directory.

```sh
export CUDA_VISIBLE_DEVICES='' PYTHONDONTWRITEBYTECODE=1
mkdir -p "$SW_OUT/work"
export TMPDIR="$SW_OUT/work"
nice -n 15 g++ -O3 -std=c++17 -fPIC -shared "$LOOK/finish.cpp" -o "$SW_OUT/work/finish.so"
nice -n 15 python3 -B "$LOOK/movie.py" "$INPUT" "$RELEASE" \
  "$SW_OUT/candidate.mp4" "$SW_OUT/work/finish.so"
nice -n 15 python3 -B -m unittest discover -s "$LOOK" -v
```

* The wide window starts at (0, 60) and measures 1176 × 944 pixels.
  The close window starts at (1180, 60) and measures 740 × 944 pixels.
  All boundaries align with the chroma grid. No pixels cross the central gutter.
* Each view has its own fixed illumination field. A nonlinear luma curve
  compresses diffuse whites. Local contrast at two radii separates small
  reflections from broad surfaces. Chroma weighting keeps colored details
  distinct and fades the cool bias at peak white. Add `--low-key` to lift
  midtones in a darker source. There is no temporal auto-exposure.
* This process can enhance recorded reflections only. It cannot recover
  clipped detail, reconstruct depth, cast new shadows or identify materials.
  It never inserts a rendered still into the moving views.
* The encoder keeps all original seek frames. It checks input digests again
  before exposing the candidate. `candidate.release.json` preserves every
  original field except the movie digest. `candidate.checks.json` reports
  the lowest overlay PSNR over all YUV samples and both camera PSNR values
  on quarter-size luma readbacks. The uncompressed overlay is byte-identical
  before encoding. Lossy H.264 can change individual samples on playback.
* Each decoded frame is processed in place. A copy of the HUD and reduced
  camera images is kept in memory per frame for readback, about 0.52 MB per
  frame. No frame sequence is written. The default folder budget is
  177,000,000 bytes with a 320,000,000-byte free-space guard. Check capacity
  before each run. The guard stops a short take on pressure. Re-run the
  interrupted take with a fresh name if an abrupt exit left partial files.

For the Blender integration tests use an empty factory session. These tests
exercise all shader sockets and check that an unselected object sharing a
mesh retains its material.

```sh
CUDA_VISIBLE_DEVICES='' nice -n 15 blender -b -t 2 --factory-startup --disable-autoexec \
  --python-exit-code 1 -P "$LOOK/check_blender.py"
```
