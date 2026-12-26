"""Close-up frames of the pipette pour: the tube, the BOMEX beaker, the hand
and the water only, on a seamless studio backdrop, at the replay's own timing.

    blender -b --factory-startup -P Rendering/harness/pipette/render_pipette_closeup.py -- \\
        --root $SW_OUT/cell_culture/pour/root --frames 726:840 \\
        --output $SW_OUT/cell_culture/pour/closeup --width 1920 --height 1080 --samples 256

`--root` is a folder holding cell_culture/replay/: tasks itself (the recorded water),
or the folder tasks/daily_life/cell_culture/pour/mesh_pipette.py builds (the same replay, its water
rebuilt from a run_pipette.py run). Frames are display frames of frames.json (a comma
list; A:B for a range, inclusive); each is written as <output>/<frame>.png with a JSON
note of its setup. The meshes and poses are the replay's, untouched; only the scene
around them differs from Rendering/harness/replay/blender_replay.py: the room, worktop, racks
and every object outside the pour are left out, a curved backdrop replaces them, area
lights replace the Lab rig's, and the water gets its own material (the Lab glass, metal
and plastic materials are kept). Camera and look presets belong to the task:
tasks/daily_life/cell_culture/pour/render_presets/.

Water looks (--water):
  clear  refracting water with a light tint (absorption density D, colour C),
  dyed   the same with a strong tint, so thin streams and drops read as colour.
The water is see-through for shadow rays (tinted), as real water's shadow is
mostly light that it refracts; Cycles would otherwise render it black.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True, help="folder holding cell_culture/replay (tasks, or mesh_pipette.py --root)")
ap.add_argument("--frames", required=True, help="display frames: comma list, A:B for a range (inclusive)")
ap.add_argument("--output", required=True)
ap.add_argument("--width", type=int, default=780)
ap.add_argument("--height", type=int, default=800)
ap.add_argument("--samples", type=int, default=512)
ap.add_argument("--device", choices=["CPU", "GPU"], default="GPU")
ap.add_argument("--camera", default="-0.095,0.36,0.20", help="camera location (m, world)")
ap.add_argument("--target", default="-0.095,0.77,0.085", help="point the camera looks at")
ap.add_argument("--lens", type=float, default=85.0, help="focal length (mm, 36 mm sensor)")
ap.add_argument("--water", choices=["clear", "dyed"], default="dyed")
ap.add_argument("--water-color", default=None, help="absorption colour R,G,B")
ap.add_argument("--water-density", type=float, default=None)
ap.add_argument("--backdrop", default="0.78,0.76,0.73", help="backdrop colour R,G,B")
ap.add_argument("--exposure", type=float, default=0.0)
ap.add_argument("--no-hand", action="store_true", help="leave the hand and arm out")
ap.add_argument("--extra", default="", help="more object names to keep (comma list, prefix match)")
ap.add_argument("--round-heel", type=float, default=0.0,
                help="MM (0: off): round the beaker glass's edges sharper than 20 degrees by MM at render time (a "
                     "Bevel modifier; the asset is untouched). Its heel is two flat chamfer rings, which seen through "
                     "with water behind them read as two sharp bands; a real heel is one curve")
ap.add_argument("--ground-drop", type=float, default=0.0,
                help="MM: the backdrop's floor this far below z = 0. The beaker stands on z = 0 to within "
                     "microns, so its outer bottom and the floor are one plane, and which of the two a ray meets "
                     "first changes from frame to frame as the beaker's pose moves by microns: its bottom flickers")
a = ap.parse_args(argv)

LOOKS = {"clear": ((0.55, 0.80, 0.95), 25.0), "dyed": ((0.08, 0.42, 0.95), 140.0)}
color = tuple(float(c) for c in a.water_color.split(",")) if a.water_color else LOOKS[a.water][0]
density = a.water_density if a.water_density is not None else LOOKS[a.water][1]
vec = lambda s: Vector(tuple(float(c) for c in s.split(",")))

base = Path(a.root)
root = base / ("cell_culture" if (base / "cell_culture").is_dir() else "pipette") / "replay"
read = lambda n: json.loads((root / n).read_text())
frames, objects, materials = read("frames.json"), read("objects.json"), read("materials.json")
meta = {m["id"]: m for m in materials}
ids = []
for part in a.frames.split(","):
    lo_, _, hi_ = part.partition(":")
    ids += list(range(int(lo_), int(hi_ or lo_) + 1))
out = Path(a.output)
out.mkdir(parents=True, exist_ok=True)

keep = ["BOMEX250", "Saved MPM water surface", "Saved rigid body large_tube"]
if not a.no_hand:
    keep += ["Saved rigid body left_left_", "Saved rigid body left_yam_"]
keep += [k for k in a.extra.split(",") if k]
objects = [o for o in objects if o["name"].startswith(tuple(keep))]

# ---------------------------------------------------------------- scene
bpy.ops.wm.read_factory_settings(use_empty=True)
s = bpy.context.scene
s.render.engine = "CYCLES"
s.cycles.device = a.device
if a.device == "GPU":
    pr = bpy.context.preferences.addons["cycles"].preferences
    pr.compute_device_type = "CUDA"
    pr.get_devices()
    for dev in pr.devices:
        dev.use = dev.type == "CUDA"
s.cycles.samples = a.samples
s.cycles.use_denoising = True
for key, val in dict(max_bounces=32, diffuse_bounces=4, glossy_bounces=8, transmission_bounces=32,
                     transparent_max_bounces=32, volume_bounces=0, caustics_reflective=False,
                     caustics_refractive=False, blur_glossy=0.5).items():
    setattr(s.cycles, key, val)
s.render.resolution_x, s.render.resolution_y = a.width, a.height
s.render.resolution_percentage = 100
s.render.image_settings.file_format = "PNG"
s.render.image_settings.color_mode = "RGB"
s.view_settings.view_transform = "AgX"
s.view_settings.look = "AgX - Medium High Contrast"
s.view_settings.exposure = a.exposure

# Lab materials (glass, plastic, metal) from the rig nearest the pour
rigs = sorted((root / "rendering").glob("rig-*.blend"))
rig = min(rigs, key=lambda p: abs(int(p.stem.split("-")[-1]) - frames[ids[0]]["source_frame"]))
with bpy.data.libraries.load(str(rig), link=False) as (src, dst):
    dst.materials = src.materials
mat = {}
for mid, m in meta.items():
    ma = bpy.data.materials.get(m["name"])
    if ma is None:
        ma = bpy.data.materials.new(m["name"])
        ma.use_nodes = True
        n = ma.node_tree.nodes.get("Principled BSDF")
        n.inputs["Base Color"].default_value = m["rgba"]
        n.inputs["Roughness"].default_value = m["roughness"]
        n.inputs["Metallic"].default_value = m["metallic"]
    mat[mid] = ma


def water_material():
    ma = bpy.data.materials.new("Close-up water")
    ma.use_nodes = True
    nt = ma.node_tree
    nt.nodes.clear()
    o = nt.nodes.new("ShaderNodeOutputMaterial")
    b = nt.nodes.new("ShaderNodeBsdfPrincipled")
    b.inputs["Base Color"].default_value = (1, 1, 1, 1)
    b.inputs["Transmission Weight"].default_value = 1.0
    b.inputs["Roughness"].default_value = 0.01
    b.inputs["IOR"].default_value = 1.333
    # shadow rays pass, tinted by the colour, instead of stopping at the water
    lp = nt.nodes.new("ShaderNodeLightPath")
    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    tr.inputs["Color"].default_value = (*[0.35 + 0.65 * c for c in color], 1)
    mix = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(lp.outputs["Is Shadow Ray"], mix.inputs["Fac"])
    nt.links.new(b.outputs["BSDF"], mix.inputs[1])
    nt.links.new(tr.outputs["BSDF"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], o.inputs["Surface"])
    v = nt.nodes.new("ShaderNodeVolumeAbsorption")
    v.inputs["Color"].default_value = (*color, 1)
    v.inputs["Density"].default_value = density
    nt.links.new(v.outputs["Volume"], o.inputs["Volume"])
    return ma


def pass_shadows(ma, tint=(0.92, 0.95, 0.97)):
    """Let shadow rays through a refracting material (tinted), as for the water:
    without caustics Cycles would cast a black shadow under clear glass."""
    nt = ma.node_tree
    o = next(n for n in nt.nodes if n.bl_idname == "ShaderNodeOutputMaterial" and n.is_active_output)
    src = o.inputs["Surface"].links[0].from_socket
    lp = nt.nodes.new("ShaderNodeLightPath")
    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    tr.inputs["Color"].default_value = (*tint, 1)
    mix = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(lp.outputs["Is Shadow Ray"], mix.inputs["Fac"])
    nt.links.new(src, mix.inputs[1])
    nt.links.new(tr.outputs["BSDF"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], o.inputs["Surface"])


for ma in set(mat.values()):
    b = next((n for n in ma.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled"), None) if ma.node_tree else None
    if b is not None and b.inputs["Transmission Weight"].default_value >= 0.5:
        pass_shadows(ma)
        print(f"[closeup] shadows pass through {ma.name!r}", flush=True)

water = water_material()

def backdrop(z0=0.0, y_wall=1.02, radius=0.18, half=1.5, height=1.2, seg=32):
    """A floor at z0 bending up into a wall at y_wall (a photo cyclorama)."""
    prof = [(-0.6, z0), (y_wall - radius, z0)]
    for k in range(1, seg + 1):
        t = 0.5 * math.pi * k / seg
        prof.append((y_wall - radius + radius * math.sin(t), z0 + radius * (1 - math.cos(t))))
    prof.append((y_wall, z0 + height))
    v = [(x, y, z) for (y, z) in prof for x in (-half, half)]
    f = [(2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2) for k in range(len(prof) - 1)]
    me = bpy.data.meshes.new("Backdrop")
    me.from_pydata(v, [], f)
    for p in me.polygons:
        p.use_smooth = True
    ob = bpy.data.objects.new("Backdrop", me)
    s.collection.objects.link(ob)
    ma = bpy.data.materials.new("Backdrop")
    ma.use_nodes = True
    n = ma.node_tree.nodes["Principled BSDF"]
    n.inputs["Base Color"].default_value = (*vec(a.backdrop), 1)
    n.inputs["Roughness"].default_value = 0.85
    me.materials.append(ma)
    return ob


backdrop(z0=-1e-3 * a.ground_drop)
s.world = bpy.data.worlds.new("Studio")
s.world.use_nodes = True
bg = s.world.node_tree.nodes["Background"]
bg.inputs["Color"].default_value = (*vec(a.backdrop), 1)
bg.inputs["Strength"].default_value = 0.35

target = vec(a.target)


def area(name, loc, energy, size, aim=None):
    li = bpy.data.lights.new(name, "AREA")
    li.energy, li.shape, li.size = energy, "DISK", size
    ob = bpy.data.objects.new(name, li)
    s.collection.objects.link(ob)
    ob.location = loc
    ob.rotation_euler = ((aim or target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    return ob


area("Key", (-0.45, 0.40, 0.60), 70.0, 0.7)             # soft, from the upper left
area("Fill", (0.40, 0.35, 0.30), 18.0, 0.8)              # front right
area("Rim", (0.05, 1.10, 0.45), 45.0, 0.5)               # behind, for the water's edges
area("Top", (-0.09, 0.78, 0.75), 25.0, 0.6, aim=Vector((-0.09, 0.78, 0.0)))

cd = bpy.data.cameras.new("Close-up camera")
cam = bpy.data.objects.new("Close-up camera", cd)
s.collection.objects.link(cam)
s.camera = cam
cd.lens, cd.sensor_width, cd.sensor_fit = a.lens, 36.0, "HORIZONTAL"
cd.clip_start = 0.005
cam.location = vec(a.camera)
cam.rotation_euler = (target - cam.location).to_track_quat("-Z", "Y").to_euler()

# ---------------------------------------------------------------- meshes
poses = {o["id"]: np.load(root / o["pose_file"], mmap_mode="r") for o in objects}
obs = {}
for o in objects:
    ob = bpy.data.objects.new(o["name"], bpy.data.meshes.new(o["id"]))
    s.collection.objects.link(ob)
    obs[o["capture_key"]] = ob
    if a.round_heel > 0 and o["name"].startswith("BOMEX250 hollow glass"):
        bev = ob.modifiers.new("Rounded heel", "BEVEL")
        bev.width, bev.segments = a.round_heel * 1e-3, 6
        bev.limit_method, bev.angle_limit = "ANGLE", math.radians(20)
        bev.use_clamp_overlap = True
last = {}
for i in ids:
    fr = frames[i]
    for o in objects:
        key = o["capture_key"]
        ob = obs[key]
        row = fr["objects"].get(key)
        ob.hide_render = row is None
        if row is None:
            continue
        if last.get(key) != row["file"]:
            z = np.load(root / row["file"])
            me = ob.data
            me.clear_geometry()
            me.from_pydata(z["v"].tolist(), [], z["f"].tolist())
            me.materials.clear()
            me.materials.append(water if key.startswith("Saved MPM water") else mat[row["material"]])
            for p in me.polygons:
                p.use_smooth = True
            if "n" in z:
                try:
                    me.normals_split_custom_set_from_vertices(z["n"].tolist())
                except (RuntimeError, AttributeError):
                    pass
            me.update()
            last[key] = row["file"]
        ob.matrix_world = Matrix(poses[o["id"]][i].tolist())
    s.render.filepath = str(out / f"{i:04d}.png")
    bpy.ops.render.render(write_still=True)
    (out / f"{i:04d}.json").write_text(json.dumps(dict(
        frame=i, source_frame=fr["source_frame"], rig=rig.name, camera=list(cam.location), target=list(target),
        lens=a.lens, water=a.water, water_color=color, water_density=density, samples=a.samples,
        width=a.width, height=a.height, objects=sorted(o["name"] for o in objects)), indent=1))
    print(f"[closeup] frame {i} (source {fr['source_frame']}) "
          f"-> {s.render.filepath}", flush=True)
