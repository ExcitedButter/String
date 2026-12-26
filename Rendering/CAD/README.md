# CAD assembly finish

Use this Blender 4.3 Cycles preset on an existing assembly. Its 42 material
roles cover coated housings, brushed steel, polished shafts, track pads,
fasteners and bronze details. The same palette works with the supplied studio
lights or the scene’s existing lights.

| Mode | What it changes | What you supply |
| --- | --- | --- |
| `studio` | Object materials, nine rectangular area lights, shadow floor, world, AgX look and exposure | A camera, geometry and a ground origin |
| `materials` | Object materials and three Cycles settings for indirect clamping, glossy blur and transparent bounces | The camera, geometry, ground, world, lights and colour management |

The preset leaves mesh coordinates, object motion and camera transforms in
place. It assigns materials at the object level so linked instances can have
different finishes. The task owns all geometry, role selection and animation.

## Try it

Run at the repository root. The [reference motor](example.py) needs no
external assets. Use a fresh output name for each run.

```sh
export SW_OUT="$HOME/string-results"
blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
  -P Rendering/CAD/render.py -- --demo --name motor --save-copy
```

Open `$SW_OUT/Rendering/CAD/motor/still.png`. Check the reflection along the
housing fins, the brushed face of the flange, the brass ring and the shadow
under the feet. The run directory also contains a receipt with the image
SHA-256, size, sample count, device class and object count. The optional
`scene.blend` copy keeps the finished scene editable. Copying preserves
external references and does not bundle third-party assets.

For an existing file, assign a string custom property named `cad_role` to each
mesh object you want to finish. Pick any key from [PAINT](preset.py). Leave
the property off the rest. To keep the file untouched, you can instead give
`--roles` a JSON object mapping exact Blender object names to role names.
A list assigns one role to each existing slot, in order. For example, the
following command reuses the motor copy and its existing lights.

```sh
printf '%s\n' '{"Housing":"shell","Rotor":"brass","Flange":"brushed"}' >"$SW_OUT/roles.json"
blender -b --factory-startup --disable-autoexec \
  "$SW_OUT/Rendering/CAD/motor/scene.blend" --python-exit-code 1 \
  -P Rendering/CAD/render.py -- --mode materials --roles "$SW_OUT/roles.json" \
  --opacity 0.5 --frame 1 --samples 20 --width 1280 --name inspection
```

The CLI uses the [Studio device selector](../harness/studio/README.md).
`--device CPU` requests a CPU run. In a managed Studio worker, the parent
selects the device. The still renderer uses the active camera, a full frame,
RGB PNG output and the source aspect ratio. It bypasses the compositor,
video sequencer and motion blur. It rejects occupied output directories and
writes only to a new folder below `$SW_OUT/Rendering/CAD` outside the checkout.

## Embed the finish in an animation

Add the repository root to Blender's Python path and call
[apply](finish.py) once on a fresh source scene. A resolver can use assembly
metadata to mark individual mesh objects.

```python
import bpy
from Rendering.CAD.finish import apply, sampling

scene = bpy.context.scene
roles = {"Wrist": "joint", "Cover": "shell", "Rack": "brushed"}
finish = apply(scene, lambda obj: roles.get(obj.name), mode="materials")
sampling(scene, samples=20)
for frame, opacity in ((1, 1.0), (25, 0.15), (55, 1.0)):
    finish.reveal.default_value = opacity
    finish.reveal.keyframe_insert(data_path="default_value", frame=frame)
```

- The resolver returns `None` to skip an object. A role string applies to all
  slots. A sequence must match the number of slots. For an empty mesh slot
  list, all instances of that mesh must opt in before a slot can be added.
- The `shell` material alone uses the shared opacity socket. An opacity of
  one is opaque. Zero reveals the interior.
- Studio units are metres. Set `origin=(x, y, z)` on the ground below the
  assembly. The optional positive `scale` multiplies light positions and sizes,
  floor dimensions and falloff distances. Power scales with its square.
  The reference lighting covers a machine several metres across. The studio
  hides previous scene lights. Use a fresh scene copy if those objects are
  shared by multiple scenes.
- The helper `sampling` sets the Cycles bounce limits, adaptive sampling and
  fixed seed. Omit it to retain the source sampling choices. The finish alone
  never starts a render or changes the selected device.
- This is a visual preset. Metal fractions, roughness and edge reflections
  have no bearing on contact friction or mechanical acceptance.

## Verify

```sh
python3 -B -m unittest discover -s Rendering/CAD/tests
blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
  -P Rendering/CAD/tests/blender_checks.py
```

The first check covers the palette, transfer curve and light data. The Blender
checks cover linked meshes, unchanged animation, slot errors, shell opacity,
camera and world preservation, scaled light power and the sampling defaults.
