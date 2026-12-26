"""Render the actual exported candidate surfaces using Blender's CPU backend."""
import argparse
import json
import math
from pathlib import Path

import bpy
from mathutils import Matrix, Vector
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter
from scipy.spatial.transform import Rotation
import trimesh

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tasks/daily_life/cell_culture/transfer"))
from catalog_library import export_scene_photos, photo_paths
from prepare import external_output, sha256


def steel_patch(inputs):
    manifest = json.loads((inputs/"inputs.json").read_text())
    dataset = next(d for d in manifest["datasets"] if d["id"]=="clip2")
    frame = next(f for f in dataset["frames"] if f["requested_s"]==5.)
    path = inputs/frame["file"]
    # Unobstructed steel between the marker, hand pipette and front lip.
    crop = [157,506,329,585]
    photo = np.asarray(Image.open(path).convert("L").crop(crop),float)/255
    detail = photo-gaussian_filter(photo,9)
    gray = .5+.32*np.clip(detail/max(np.percentile(abs(detail),98),1e-5),-1.,1.)
    tile = np.block([[gray,gray[:,::-1]],[gray[::-1,:],gray[::-1,::-1]]])
    image = bpy.data.images.new("Worktop surface detail from clip 2",width=tile.shape[1],height=tile.shape[0])
    image.colorspace_settings.name = "Non-Color"
    pixels = np.dstack([tile,tile,tile,np.ones_like(tile)]).astype(np.float32)
    image.pixels.foreach_set(pixels.ravel())
    image.pack()
    return image, {"video_frame_sha256":sha256(path),"native_pts_s":frame["native_pts_s"],"crop_xyxy":crop,
                   "use":"High-frequency image contrast modulates nominal material roughness; no measured roughness or reflectance."}


def material(name, rgba, steel=None):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    # Scene colors are sRGB values; Blender node inputs expect linear light.
    linear = [c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4 for c in rgba[:3]]
    bsdf.inputs["Base Color"].default_value = (*linear, 1)
    bsdf.inputs["Roughness"].default_value = .3
    if rgba[3] < 1:
        bsdf.inputs["Transmission Weight"].default_value = .85
        bsdf.inputs["IOR"].default_value = 1.46
        bsdf.inputs["Roughness"].default_value = .12
    optical_plastic = name.startswith("tipbox_") and ("_lid" in name or "_tip_" in name)
    if optical_plastic or name in {"sash_glass","door_upper_glass","door_lower_glass"} or name.startswith("side_wall_"):
        # Thin pane approximation. Split the reflected ray from the straight
        # transmitted ray once, so both faces do not produce ghost images.
        clear = m.node_tree.nodes.new("ShaderNodeBsdfTransparent")
        shine = m.node_tree.nodes.new("ShaderNodeBsdfGlossy")
        shine.inputs["Roughness"].default_value = .025
        fresnel = m.node_tree.nodes.new("ShaderNodeFresnel")
        fresnel.inputs["IOR"].default_value = 1.46
        geometry = m.node_tree.nodes.new("ShaderNodeNewGeometry")
        front = m.node_tree.nodes.new("ShaderNodeMath")
        front.operation = "LESS_THAN"
        front.inputs[1].default_value = .5
        m.node_tree.links.new(geometry.outputs["Backfacing"],front.inputs[0])
        amount = m.node_tree.nodes.new("ShaderNodeMath")
        amount.operation = "MULTIPLY"
        m.node_tree.links.new(fresnel.outputs[0],amount.inputs[0])
        m.node_tree.links.new(front.outputs[0],amount.inputs[1])
        mix = m.node_tree.nodes.new("ShaderNodeMixShader")
        m.node_tree.links.new(amount.outputs[0],mix.inputs[0])
        m.node_tree.links.new(clear.outputs[0],mix.inputs[1])
        m.node_tree.links.new(shine.outputs[0],mix.inputs[2])
        result = mix.outputs[0]
        if optical_plastic and "_lid" in name:
            # The moulded cover is visibly hazier than the flat cabinet glazing.
            haze = m.node_tree.nodes.new("ShaderNodeBsdfGlass")
            haze.inputs["Roughness"].default_value = .22
            haze.inputs["IOR"].default_value = 1.47
            coating = m.node_tree.nodes.new("ShaderNodeMixShader")
            coating.inputs[0].default_value = .33
            m.node_tree.links.new(result,coating.inputs[1])
            m.node_tree.links.new(haze.outputs[0],coating.inputs[2])
            result = coating.outputs[0]
        m.node_tree.links.new(result,m.node_tree.nodes.get("Material Output").inputs["Surface"])
    if name.startswith("sash_handle"):
        bsdf.inputs["Metallic"].default_value = .92
        bsdf.inputs["Roughness"].default_value = .22
    if name == "interior_lamp":
        bsdf.inputs["Emission Color"].default_value = (.80,.89,1.,1.)
        bsdf.inputs["Emission Strength"].default_value = 3.
    if name.endswith("_shell") and name.startswith("flask_"):
        bsdf.inputs["Transmission Weight"].default_value = 1.
        bsdf.inputs["Roughness"].default_value = .025
        bsdf.inputs["Base Color"].default_value = (.98,.985,.98,1)
    if name == "worktop":
        bsdf.inputs["Metallic"].default_value = .88
        noise = m.node_tree.nodes.new("ShaderNodeTexNoise")
        coords = m.node_tree.nodes.new("ShaderNodeTexCoord")
        noise.inputs["Scale"].default_value = 370
        noise.inputs["Detail"].default_value = 4.
        m.node_tree.links.new(coords.outputs["Object"],noise.inputs["Vector"])
        ramp = m.node_tree.nodes.new("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].color = (.31,.31,.31,1)
        ramp.color_ramp.elements[1].color = (.40,.40,.40,1)
        detail = noise.outputs["Fac"]
        if steel:
            scaled = m.node_tree.nodes.new("ShaderNodeVectorMath")
            scaled.operation = "MULTIPLY"
            scaled.inputs[1].default_value = (3.6,7.8,1.)
            m.node_tree.links.new(coords.outputs["Object"],scaled.inputs[0])
            tex = m.node_tree.nodes.new("ShaderNodeTexImage")
            tex.image = steel
            m.node_tree.links.new(scaled.outputs[0],tex.inputs["Vector"])
            detail = tex.outputs["Color"]
        m.node_tree.links.new(detail,ramp.inputs[0])
        m.node_tree.links.new(ramp.outputs["Color"],bsdf.inputs["Roughness"])
        bump = m.node_tree.nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = .07
        bump.inputs["Distance"].default_value = .00005
        m.node_tree.links.new(noise.outputs["Fac"], bump.inputs["Height"])
        m.node_tree.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    if name.startswith("rack_") and not name.startswith("rack_tube_"):
        bsdf.inputs["Base Color"].default_value = (.14,.0007,.047,1)
        bsdf.inputs["Roughness"].default_value = .40
    return m


def aim(obj, target):
    obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()


def photo_patch(parent, spec, paths):
    mesh = bpy.data.meshes.new(parent.name+"_marking")
    mesh.from_pydata(spec["vertices"],[],spec["faces"])
    mesh.update()
    obj = bpy.data.objects.new(mesh.name,mesh)
    bpy.context.scene.collection.objects.link(obj)
    obj.parent = parent
    uv = mesh.uv_layers.new(name="photograph")
    for loop in mesh.loops:
        uv.data[loop.index].uv = spec["uv"][loop.vertex_index]
    image = bpy.data.images.load(str(paths[spec["texture"]]),check_existing=True)
    if not image.packed_file:
        image.pack()
    mat = bpy.data.materials.new(mesh.name)
    mat.use_nodes = True
    mat.use_backface_culling = True
    tex = mat.node_tree.nodes.new("ShaderNodeTexImage")
    tex.image = image
    shader = mat.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Roughness"].default_value = .51
    mat.node_tree.links.new(tex.outputs["Color"],shader.inputs["Base Color"])
    mesh.materials.append(mat)
    return obj


def render(directory, samples, inputs=None, out=None, photo_assets=None):
    manifest = json.loads((directory / "geometry.json").read_text())
    out = out or directory
    if out != directory:
        for name in ["layout.json","hood.json","arm_frames.json","cameras.json","vessels.json"]:
            if (directory/name).is_file():
                (out/name).write_bytes((directory/name).read_bytes())
    bpy.ops.wm.read_factory_settings(use_empty=True)
    steel, patch_record = steel_patch(inputs) if inputs else (None,None)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    # Oblique rays cross several stems plus the two panes of the cabinet.
    # A short transparency ray budget leaves a black band across the rear rack.
    scene.cycles.transparent_max_bounces = 96
    scene.cycles.max_bounces = 18
    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.render.threads_mode = "FIXED"
    scene.render.threads = 12
    scene.render.image_settings.file_format = "PNG"
    scene.world = bpy.data.worlds.new("lab_ambient")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs[0].default_value = (.65, .68, .70, 1)
    scene.world.node_tree.nodes["Background"].inputs[1].default_value = .5
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = -1.4
    photos = photo_paths(photo_assets) if photo_assets else {}
    for item in manifest["parts"]:
        source = trimesh.load(directory / item["mesh"], force="mesh", process=False)
        mesh = bpy.data.meshes.new(item["name"])
        mesh.from_pydata(source.vertices.tolist(), [], source.faces.tolist())
        mesh.update()
        obj = bpy.data.objects.new(item["name"], mesh)
        scene.collection.objects.link(obj)
        obj["task_object_id"] = item["object_id"]
        obj["source_mesh_sha256"] = item["sha256"]
        obj.data.materials.append(material(item["name"], item["rgba"],steel))
        if photos and "decal" in item:
            photo_patch(obj,item["decal"],photos)
    if photos:
        export_scene_photos(directory,photos,manifest["parts"],out)
    hood_file = directory/"hood.json"
    hood = json.loads(hood_file.read_text()) if hood_file.is_file() else {}
    hood_light = (hood.get("center_x",0),hood.get("front_y",0)+.17,hood.get("height",.765)-.015)
    for name, position, power, size in [
        ("hood_light", hood_light, 36 if "door" in hood else 55, .44 if "door" in hood else .65),
        ("room_light", (.20, -.5, 1.1), 75, .85),
    ]:
        data = bpy.data.lights.new(name, "AREA")
        data.energy, data.shape, data.size = power, "DISK", size
        if name == "hood_light" and "door" in hood:
            data.shape = "RECTANGLE"
            data.size_y = .032
        obj = bpy.data.objects.new(name, data)
        scene.collection.objects.link(obj)
        obj.location = position
        aim(obj, (0, .3, 0))
    data = bpy.data.cameras.new("inspection_camera")
    cam = bpy.data.objects.new("inspection_camera", data)
    scene.collection.objects.link(cam)
    scene.camera = cam
    data.clip_start = .005
    data.clip_end = 20
    data.sensor_fit = "HORIZONTAL"
    data.sensor_width = 36
    frames = []
    cameras_path = directory / "cameras.json"
    if cameras_path.exists():
        for name, view in json.loads(cameras_path.read_text()).items():
            r = Rotation.from_rotvec(view["world_to_camera_rotvec"]).as_matrix()
            mat = np.eye(4)
            mat[:3, :3] = r.T @ np.diag([1, -1, -1])
            mat[:3, 3] = view["camera_center_world_m"]
            cam.matrix_world = Matrix(mat.tolist())
            data.type = "PERSP"
            data.lens = view["K"][0][0] * 36 / view["width"]
            scene.render.resolution_x, scene.render.resolution_y = view["width"], view["height"]
            scene.render.resolution_percentage = 100
            scene.render.filepath = str(out / f"{name}_render.png")
            bpy.ops.render.render(write_still=True)
            frames.append(scene.render.filepath)
    for name, eye, target in [("overview", (.85, -.95, 1.0), (0, .31, .19)),
                               ("worktop", (0., -.18, 1.12), (0, .34, 0.))]:
        cam.location = eye
        aim(cam, target)
        data.type = "PERSP"
        data.lens = 44 if name == "overview" else 42
        scene.render.resolution_x, scene.render.resolution_y = 960, 720
        scene.render.filepath = str(out / f"{name}.png")
        bpy.ops.render.render(write_still=True)
        frames.append(scene.render.filepath)
    scene["task_status"] = "CANDIDATE: nominal scale; geometry only; no validated interactions"
    bpy.ops.wm.save_as_mainfile(filepath=str(out / "scene.blend"))
    report = {"backend": f"Blender {bpy.app.version_string} Cycles CPU", "samples": samples,
              "dynamics_steps": 0, "collision_response": False, "rendered": frames,"worktop_patch":patch_record,
              "wall_model": "Flask thickness and surface materials are engineering priors."}
    if photos:
        report["texture_manifest_sha256"] = sha256(photo_assets/"textures.json")
        report["packed_surface_patches"] = sum("decal" in x for x in manifest["parts"])
    report["geometry_sha256"] = sha256(directory/"geometry.json")
    (out / "render_report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=24)
    parser.add_argument("--inputs",type=Path,help="Indexed video inputs for photographed worktop surface detail")
    parser.add_argument("--out",type=Path,help="Fresh output for a new appearance revision of the same meshes")
    parser.add_argument("--photo-assets", type=Path, help="Reviewed surface patches from catalog_photos.py")
    args = parser.parse_args()
    out = external_output(args.out) if args.out else None
    if out and (out/"scene.blend").exists():
        parser.error("Use a fresh appearance revision directory")
    render(args.scene.resolve(), args.samples, args.inputs, out,args.photo_assets)
