"""Export the photographed products as standalone, textured glTF models."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
import trimesh
from catalog_models import manual_pipette, nunc_pipette, nunc_wrap, rainin_box, s1_filler
from prepare import HERE, external_output, sha256, write_json
from scene import SceneBuilder, build_scene


def photo_paths(directory):
    entries = json.loads((directory/"textures.json").read_text())
    paths = {}
    for name,entry in entries.items():
        path = directory/entry["file"]
        if sha256(path) != entry["sha256"]:
            raise ValueError(f"Changed photo patch: {name}")
        paths[name] = path
    return paths


def add_graphics(scene,parts,photos):
    for part in parts:
        if "decal" not in part:
            continue
        spec = part["decal"]
        with Image.open(photos[spec["texture"]]) as im:
            pixels = im.convert("RGB")
        material = trimesh.visual.material.PBRMaterial(baseColorTexture=pixels,
                            metallicFactor=0,roughnessFactor=.5,doubleSided=False)
        mesh = trimesh.Trimesh(spec["vertices"],spec["faces"],process=False)
        mesh.visual = trimesh.visual.TextureVisuals(uv=spec["uv"],material=material)
        scene.add_geometry(mesh,node_name=part["name"]+"_print",parent_node_name=part["name"])


def gltf_axes(scene):
    # Task geometry is Z-up. glTF viewers use Y-up.
    scene.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2,[1,0,0]))


def export_scene_photos(directory,photos,parts,out):
    scene = trimesh.load_scene(directory/"scene.glb")
    add_graphics(scene,parts, photos)
    gltf_axes(scene)
    scene.export(out/"textured.glb")


def build(out,photos):
    config = json.loads((HERE/"config.json").read_text())["objects"]
    out.mkdir(parents=True,exist_ok=True)
    manifest = {}
    def emit(key,parts,source):
        scene = trimesh.Scene()
        for p in parts:
            scene.add_geometry(p["mesh"],node_name=p["name"],geom_name=p["name"])
        add_graphics(scene,parts,photos)
        path = out/(key+".glb")
        gltf_axes(scene)
        scene.export(path)
        reopen = trimesh.load_scene(path)
        expected = len(parts)+sum("decal" in p for p in parts)
        if len(reopen.graph.nodes_geometry)!=expected:
            raise ValueError(f"Incomplete asset: {key}")
        manifest[key] = {"source":source,"mesh_parts":len(parts),"material_patches":expected-len(parts),
                         "gltf_y_up_extents_m":reopen.extents.tolist(),"sha256":sha256(path)}
    local = {k:{**v,"xy":[0,0]} for k,v in config.items()}
    emit("HS29022D",[p for p in build_scene(local) if p["object_id"]=="rack"],"Heathrow bag and catalog page 98")
    for sku,h in [("30389225",.061),("30389239",.067),("30389212",.103)]:
        s = SceneBuilder()
        rainin_box(s,"tipbox",{"catalog":sku,"xy":[0,0],"size":[.130,.090,h]},"library")
        emit(sku,s.parts,"Rainin box label and catalog item table")
    for volume in [20,200,1000]:
        s = SceneBuilder()
        manual_pipette(s,"pipette",{"range_ul":volume},[0,0,0],[0,0,1],.23)
        emit(f"SL-{volume}XLS",s.parts,"Plunger photograph, rear wordmark and Rainin 2010 exterior diagram")
    s = SceneBuilder()
    s1_filler(s,"controller",local["controller"])
    emit("9521",s.parts,"S1 side photograph, Thermo blue product image and manual")
    s = SceneBuilder()
    nunc_pipette(s,"serological_pipette",{"xy":[0,0],"size":[.014,.343,.014]})
    emit("170357N",s.parts,"Thermo 170357N product photograph and nominal length")
    s = SceneBuilder()
    nunc_wrap(s,"serological_wrapper",local["serological_wrapper"])
    emit("170357N-wrapper",s.parts,"Photograph of 25 mL wrapper")
    write_json(out/"index.json",manifest)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--photo-assets",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    args=p.parse_args()
    build(external_output(args.out),photo_paths(args.photo_assets))
