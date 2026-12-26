# Wet lab rendering

[Lighting and finishing](look/README.md) describes the cool studio lighting,
brushed surfaces and independent color adjustments for two views. The
[scene bridge](stage.py) and [CPU renderer](optics.cpp) can replace a prop
in a recorded Blender shot. They read evaluated triangles and their transforms.
The [motion renderer](moving/README.md) traces shadows, occlusion and reflections
for rigid meshes moving through a fixed camera view.
The source animation, camera schedule and recorded motion stay with the task.

## Build and check

Use Python with NumPy, a C++17 compiler with OpenMP, and Embree 4 with ray
masks enabled. From the repository root, set `SW_OUT` to a writable directory
outside the checkout. For a nonstandard installation, specify the Embree
include and library paths through your compiler environment.

```sh
c++ -O3 -std=c++17 -fopenmp -shared -fPIC Rendering/harness/wet_lab/optics.cpp \
  -o "$SW_OUT/optics.so" -lembree4
OPTICS_LIB="$SW_OUT/optics.so" python -B Rendering/harness/wet_lab/test_stage.py
python -B Rendering/harness/wet_lab/look/test_look.py
```

## Use a replacement layer

In Blender, evaluate the dependency graph at the desired frame. Provide one
list of visible mesh objects per role. A shared foreground object can occlude
the replacement even when the original prop is removed.

```python
import os
from pathlib import Path
import bpy
from Rendering.harness.wet_lab import stage

graph = bpy.context.evaluated_depsgraph_get()
with stage.Layer(Path(os.environ["SW_OUT"]) / "optics.so", workers=2) as layer:
    for role, objects in ((1, original), (2, replacement), (3, shared)):
        for obj in objects:
            data = stage.extract(obj, graph)
            if data is not None:
                layer.add(data, obj.matrix_world, role, obj.name)
    layer.commit()
    height, width, _ = rgb.shape
    layer.draw(rgb, stage.lens(camera, width, height), samples=2, plate=background)
```

`rgb` is a writable uint8 RGB array. The optional clean background must match
its shape and camera. It supplies uncovered pixels. A full pass uses
`full=True` and shades every camera ray. The diagnostic pass `full=2`
marks old foreground pixels black. Render one scene per loaded library at a
time.

For rigid motion, update the relevant rows of `layer.coords` with the first
three rows of each 4 by 4 world matrix. Set `layer.mask[index]` to zero to
hide an instance. Call `layer.update(indices)` before drawing. Rebuild the
scene if topology or deformation changes.

## Limits

The camera bridge assumes a perspective lens, square pixels and horizontal
sensor fit for landscape shots. The CPU pass approximates materials using
constant Principled inputs, a studio reflection model and short occlusion
rays. Texture networks, physical refraction and indirect lighting require
a separate beauty pass. The compositor does not estimate contact forces,
solve motion or validate a physical grasp.
