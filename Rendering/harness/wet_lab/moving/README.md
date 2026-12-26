# Rigid motion over a fixed camera plate

This extension to the [scene bridge](../stage.py) renders moving meshes over
a clean RGB image of static geometry. It traces visibility, short contact
shadows, occlusion and a single reflection on horizontal metal receivers.
Static foreground surfaces can hide an actor. Each frame uses the supplied
world transforms. The renderer does not create motion or calculate forces.

## Build and test

Use a C++17 compiler with OpenMP, Embree 4 with ray masks, and Python with
NumPy. Set `SW_OUT` to a writable directory outside the checkout. From this
directory, build a single translation unit. The parent include path resolves
`#include "optics.cpp"` and provides the scene API in the same library.

```sh
c++ -std=c++17 -O3 -fPIC -shared -fopenmp -I.. moving.cpp \
  -o "$SW_OUT/moving.so" -lembree4
MOVING_LIB="$SW_OUT/moving.so" python -B test_moving.py -v
```

For a separate Embree installation, supply the compiler include path,
library path and runtime search path. The tests use synthetic triangles.
They check moving silhouettes, a shadow outside the silhouette, foreground
occlusion, clipping, determinism, hide and reset behavior, and invalid inputs.

## Render

1. Render the empty set once from a fixed perspective camera. Exclude all
   actors and their shadows. Retain a contiguous, display-referred RGB8 plate.
2. Use `stage.Layer` with the compiled library and an explicit worker count.
   Add static receivers and occluders with mask 3, rigid actors with mask 2,
   and hidden actors with mask 0. The replacement layer mask 1 is incompatible.
   Call `layer.commit()` before preparing the cache.
3. Supply the same pinhole camera as the plate. The contiguous float32 camera
   contains four world-space triples giving the eye, first pixel center ray,
   column increment and row increment. Rays have unit axial depth. Use the
   near clip in scene units and a positive number of scene units per metre.
   Pass two float32 triples defining the lower and upper bounds of the
   world-space region that should receive contact shadows and reflections.
4. For every frame, update the actor transforms and render into a fresh copy
   of the plate. The following example assumes a committed layer, a camera
   pair from `stage.lens`, and an iterable of index arrays and 3 by 4 poses.

```python
import ctypes as ct
import numpy as np

def render(layer, plate, lens, region, units_per_metre, frames, gain=1.0):
    api = layer.lib
    api.moving_reset.restype = None
    h, w, channels = plate.shape
    if channels != 3 or plate.dtype != np.uint8:
        raise ValueError("Expected RGB bytes")
    rays, clip = lens
    camera = np.ascontiguousarray(rays, dtype="f4").reshape(4, 3)
    bounds = np.ascontiguousarray(region, dtype="f4").reshape(2, 3)
    count = api.moving_prepare(w, h, ct.c_void_p(camera.ctypes.data),
                               ct.c_float(clip), ct.c_float(units_per_metre),
                               ct.c_void_p(bounds.ctypes.data))
    if count < 0:
        raise ValueError("Invalid camera, receiver region or scene")
    try:
        for indices, poses in frames:
            layer.coords[indices] = poses
            layer.update(indices)
            rgb = plate.copy(order="C")
            code = api.moving_paint(w, h, ct.c_void_p(rgb.ctypes.data),
                                    ct.c_size_t(rgb.nbytes), 4, ct.c_float(gain))
            if code:
                raise ValueError("Invalid paint arguments")
            yield rgb
    finally:
        api.moving_reset()
```

Preparation returns the number of cached receiver pixels, including zero
for an empty region. Painting returns zero on success. The sample count
can be 1, 2, 4 or 8. Gain must be finite and positive. Both functions
return a negative code for invalid arguments. The caller owns all buffers.

## Scope

Only one scene and one cache may be active per library. Reset the cache
before closing the layer. Prepare a new plate and cache after changing the
lens, static transforms, lighting, receiver geometry or resolution. Rebuild
the mesh layer for topology or deformation changes. Bounds projection limits
primary rays to conservative row spans. Shadow rays still run over the full
receiver region. Lighting uses analytical studio lobes and bounded ray lengths.
Transparency uses straight rays. This approximation omits caustics, full
indirect transport, motion blur and lens defocus on the moving layer.
