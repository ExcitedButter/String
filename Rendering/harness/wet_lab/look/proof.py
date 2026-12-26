"""Render relit stills from an opened scene without saving changes to it."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

import bpy

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))
sys.dont_write_bytecode = True
from Rendering.CAD.finish import sampling
from Rendering.harness.studio import cycles_device, devices
from Rendering.harness.wet_lab.look.lighting import SURFACES, apply


def digest(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def pose(scene):
    result = {}
    for obj in scene.objects:
        if obj.type == "LIGHT":
            continue
        extra = ()
        if obj.type == "CAMERA":
            d = obj.data
            extra = (d.lens, d.shift_x, d.shift_y, d.dof.focus_distance, d.dof.aperture_fstop)
        result[obj.name] = tuple(v for row in obj.matrix_world for v in row) + extra
    return result


def prove(args):
    scene = bpy.context.scene
    source = Path(bpy.data.filepath).resolve(strict=True)
    config = json.loads(args.settings.read_text())
    base = Path(os.environ["SW_OUT"]).resolve(strict=True)
    out = (base / args.name).resolve()
    if out.parent != base or ROOT in out.parents or out == ROOT or out.exists():
        raise ValueError("Choose a fresh proof folder directly under an external SW_OUT")
    roles = config["materials"]
    if not roles or set(roles.values()) - SURFACES.keys():
        raise ValueError("Expected a material name to surface role mapping")
    views = config["views"]
    if not views or any(scene.objects[v["camera"]].type != "CAMERA" for v in views):
        raise ValueError("Expected named cameras in the active scene")
    if not 1 <= args.percent <= 100 or not scene.frame_start <= args.frame <= scene.frame_end:
        raise ValueError("Check the frame and resolution percentage")
    source_hash = digest(source)
    if config.get("source_sha256", source_hash) != source_hash:
        raise ValueError("Different scene version")
    scene.frame_set(args.frame)
    bpy.context.view_layer.update()
    before = pose(scene)
    sampling(scene, args.samples)
    cycles_device.standalone(scene, args.device)
    rig = apply(scene, lambda obj, mat, i: roles.get(mat.name) if mat else None,
                **config.get("rig", {}))
    if not rig["replaced_slots"]:
        raise ValueError("No matching material slots")
    r = scene.render
    r.use_border = r.use_sequencer = r.use_compositing = r.use_multiview = False
    r.resolution_percentage = args.percent
    r.image_settings.file_format = "PNG"
    r.image_settings.color_mode = "RGB"
    r.image_settings.color_depth = "8"
    r.film_transparent = False
    out.mkdir()
    images = []
    for i, view in enumerate(views):
        scene.camera = scene.objects[view["camera"]]
        r.resolution_x, r.resolution_y = view["width"], view["height"]
        image = out / f"view-{i+1}.png"
        r.filepath = str(image)
        bpy.context.view_layer.update()
        if pose(scene) != before:
            raise RuntimeError("Scene transforms or optics changed")
        if "FINISHED" not in cycles_device.render_still(scene) or not image.is_file():
            raise RuntimeError("Still did not render")
        if scene.frame_current != args.frame or pose(scene) != before:
            raise RuntimeError("Scene changed during render")
        images.append(dict(file=image.name, camera=scene.camera.name, sha256=digest(image)))
    if source_hash != digest(source):
        raise RuntimeError("Source changed during proof")
    report = dict(rig=rig, views=images, frame=args.frame, samples=args.samples, percent=args.percent,
                  source_sha256=source_hash, settings_sha256=digest(args.settings),
                  blender=bpy.app.version_string, device=scene.cycles.device, poses_checked=len(before))
    (out/"proof.json").write_text(json.dumps(report, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("settings", type=Path)
    parser.add_argument("name")
    parser.add_argument("--frame", type=int, required=True)
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--percent", type=int, default=50)
    parser.add_argument("--device", choices=devices.POLICIES, required=True)
    prove(parser.parse_args(sys.argv[sys.argv.index("--")+1:]))
