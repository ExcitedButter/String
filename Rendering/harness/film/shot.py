"""Render one still with the STRING film settings. Run inside Blender 4.3+."""
import argparse
import math
import os
from pathlib import Path
import sys

import bpy
from mathutils import Vector
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from Rendering.harness.studio import cycles_device, devices


# Dimensions, sample ceiling, adaptive threshold and total / diffuse /
# glossy / transmission / transparent path limits, in that order.
PROFILES = {
    "preview": (640, 360, 32, .08, 10, 3, 8, 10, 10),
    "tile": (1280, 720, 128, .03, 16, 3, 8, 16, 16),
    "still": (1920, 1080, 256, .02, 24, 3, 8, 24, 24),
    "film": (1920, 1200, 128, .03, 16, 3, 8, 16, 16),
    "focus": (1920, 1080, 28, .042, 10, 2, 3, 9, 9),
    "fabric": (1920, 1080, 10, None, 4, 1, 2, 4, 16),
    "glass": (1920, 1080, 14, None, 13, 2, 4, 12, 16),
}
# Linear RGB, before the scene view transform.
RAMP = [
    (0., (.015, .02, .22)), (.22, (.03, .22, .80)),
    (.45, (.05, .62, .55)), (.62, (.35, .75, .12)),
    (.80, (.95, .72, .05)), (1., (.80, .06, .03)),
]


def setup(scene, name, samples, width):
    w, h, limit, threshold, total, diff, gloss, glass, alpha = PROFILES[name]
    render = scene.render
    render.engine = "CYCLES"
    render.resolution_x = width or w
    render.resolution_y = round(render.resolution_x*h/w)
    render.resolution_percentage = 100
    render.use_border = False
    render.use_motion_blur = False
    render.use_persistent_data = False
    render.image_settings.file_format = "PNG"
    render.image_settings.color_mode = "RGB"
    render.image_settings.color_depth = "8"
    render.film_transparent = False
    c = scene.cycles
    c.samples = samples or limit
    c.use_denoising = True
    c.denoiser = "OPENIMAGEDENOISE"
    c.denoising_use_gpu = False
    c.use_animated_seed = False
    c.use_adaptive_sampling = threshold is not None
    if threshold is not None:
        c.adaptive_threshold = threshold
        minimum = 0 if name == "preview" else 5 if name == "focus" else 16
        c.adaptive_min_samples = min(c.samples, minimum)
    c.max_bounces, c.diffuse_bounces, c.glossy_bounces = total, diff, gloss
    c.transmission_bounces, c.transparent_max_bounces = glass, alpha
    if name in ("fabric", "glass"):
        c.seed = 139
        c.use_light_tree = True
        c.denoising_prefilter = "ACCURATE"
    elif name == "focus":
        c.seed = 74
        c.sample_clamp_indirect = 4.5
    else:
        c.volume_bounces = 1
        c.caustics_reflective = c.caustics_refractive = False
        c.blur_glossy = .5
        c.sample_clamp_indirect = 8
        scene.view_settings.view_transform = "AgX"
        scene.view_settings.look = "AgX - Medium High Contrast"
        scene.view_settings.exposure = 0


def normalise(values, lo, hi, log):
    if not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi or (log and lo <= 0):
        raise ValueError("Use a finite ascending range with positive log bounds")
    result = []
    for x in values:
        if not math.isfinite(x):
            raise ValueError("Non-finite field value")
        bounded = max(lo, min(hi, x))
        f = math.log(bounded/lo)/math.log(hi/lo) if log else (bounded-lo)/(hi-lo)
        result.append(f)
    return result


def paint(obj, source, lo, hi, log):
    """Use an existing scalar point attribute. Leave coordinates and other objects alone."""
    if obj is None or obj.type != "MESH":
        raise ValueError("Choose a mesh object for --field")
    obj.data = obj.data.copy()
    mesh = obj.data
    attr = mesh.attributes.get(source)
    if attr is None or attr.data_type != "FLOAT" or attr.domain != "POINT":
        raise ValueError("Expected a float point attribute on the source mesh")
    values = normalise((p.value for p in attr.data), lo, hi, log)
    signal = mesh.attributes.new("display_normalised", "FLOAT", "POINT")
    signal.data.foreach_set("value", values)
    material = bpy.data.materials.new("Scalar field")
    material.use_nodes = True
    tree = material.node_tree
    reader = tree.nodes.new("ShaderNodeAttribute")
    reader.attribute_name = signal.name
    node = tree.nodes.new("ShaderNodeValToRGB")
    node.color_ramp.interpolation = "LINEAR"
    for i, (position, rgb) in enumerate(RAMP):
        stops = node.color_ramp.elements
        stop = stops[0] if i == 0 else stops[-1] if i == len(RAMP)-1 else stops.new(position)
        stop.color = (*rgb, 1)
    bsdf = tree.nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = .48
    tree.links.new(reader.outputs["Fac"], node.inputs["Fac"])
    tree.links.new(node.outputs["Color"], bsdf.inputs["Base Color"])
    mesh.materials.clear()
    mesh.materials.append(material)
    for face in mesh.polygons:
        face.material_index = 0
    obj.material_slots[0].link = "DATA"
    print(f"Display field {source!r} on {obj.name!r}, {len(values)} nodes, "
          f"{lo:g} to {hi:g}, {'log' if log else 'linear'}")


def swatch():
    """A folded strip checks shading, colour and framing without loading a task."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.world = bpy.data.worlds.new("Studio")
    scene.world.color = (.095, .112, .14)
    verts, faces, values = [], [], []
    n, m = 144, 24
    for i in range(n+1):
        t = i/n
        x, z = (t-.5)*5.2, .46*math.sin(t*2*math.pi-.75)
        for j in range(m+1):
            u = j/m-.5
            verts.append((x, 2.5*u, z+.42*u*math.cos(2*math.pi*t)))
            values.append(t)
            if i and j:
                k = len(verts)-1
                faces.append((k-m-2, k-1, k, k-m-1))
    mesh = bpy.data.meshes.new("Linear ramp")
    mesh.from_pydata(verts, [], faces)
    for face in mesh.polygons:
        face.use_smooth = True
    signal = mesh.attributes.new("fraction", "FLOAT", "POINT")
    signal.data.foreach_set("value", values)
    strip = bpy.data.objects.new("Strip", mesh)
    scene.collection.objects.link(strip)
    strip.modifiers.new("Edge", "SOLIDIFY").thickness = .045
    for position, power, size in [((-2,-3,5), 375, 5), ((3,2,4), 260, 3)]:
        bpy.ops.object.light_add(type="AREA", location=position)
        light = bpy.context.object
        light.data.energy, light.data.size = power, size
        light.rotation_euler = (-light.location).to_track_quat("-Z","Y").to_euler()
    bpy.ops.object.camera_add(location=(.3,-7.65,5.9))
    scene.camera = cam = bpy.context.object
    cam.data.lens, cam.data.sensor_width = 54, 36
    cam.rotation_euler = (Vector((0,0,0))-cam.location).to_track_quat("-Z","Y").to_euler()
    paint(strip, "fraction", 0, 1, False)
    print("Calibration strip only. No simulation data.")


def main(argv):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--device", type=str.upper, choices=devices.POLICIES)
    p.add_argument("--profile", choices=PROFILES, default="preview")
    p.add_argument("--out", type=Path, help="New PNG outside the repository")
    p.add_argument("--frame", type=int, help="Blender scene frame, usually one-based")
    p.add_argument("--samples", type=int)
    p.add_argument("--width", type=int)
    modes = p.add_mutually_exclusive_group()
    modes.add_argument("--swatch", action="store_true", help="Render a synthetic colour calibration strip")
    modes.add_argument("--field", nargs=4, metavar=("OBJECT", "ATTRIBUTE", "LOW", "HIGH"))
    p.add_argument("--log", action="store_true", help="Logarithmic scale for --field")
    args = p.parse_args(argv)
    if args.log and not args.field:
        p.error("--log requires --field")
    if args.samples is not None and args.samples < 1:
        p.error("Sample count must be positive")
    if args.width is not None and not 32 <= args.width <= 16384:
        p.error("Use a width between 32 and 16384")
    if not bpy.app.background:
        p.error("Use Blender in background mode to preserve the working scene")
    if args.swatch:
        swatch()
    scene = bpy.context.scene
    if args.frame is not None:
        if not scene.frame_start <= args.frame <= scene.frame_end:
            p.error("Frame outside the active scene")
        scene.frame_set(args.frame)
    if scene.camera is None:
        p.error("Load a scene with a camera or use --swatch")
    out = args.out
    if out is None:
        if not os.environ.get("SW_OUT"):
            p.error("Set SW_OUT or provide --out")
        out = (Path(os.environ["SW_OUT"]) / "Rendering" /
               f"{args.profile}-{scene.frame_current:05}.png")
    out = out.expanduser().resolve()
    if out.suffix.lower() != ".png" or out.is_relative_to(Path(__file__).resolve().parents[3]):
        p.error("Choose a PNG outside the repository")
    if out.exists():
        p.error(f"Output exists. Choose another name with --out. {out}")
    if args.field:
        name, key, lo, hi = args.field
        paint(scene.objects.get(name), key, float(lo), float(hi), args.log)
    setup(scene, args.profile, args.samples, args.width)
    cycles_device.standalone(scene, args.device)
    out.parent.mkdir(parents=True, exist_ok=True)
    # An unrelated compositor file output must never be triggered by a preview.
    scene.render.use_compositing = False
    scene.render.use_sequencer = False
    scene.render.use_multiview = False
    scene.render.filepath = str(out)
    print(f"Rendering {scene.name!r}, frame {scene.frame_current}, {args.profile} to {out}")
    if "FINISHED" not in cycles_device.render_still(scene) or not out.is_file():
        raise RuntimeError("Still render failed")


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--")+1:] if "--" in sys.argv else [])
