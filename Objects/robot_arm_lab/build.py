"""Bundle a local-first robot design bench with three model descriptions and the WASM runtime."""
import argparse
import base64
import gzip
import hashlib
import html
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from assets import HERE, LOCK, fetch

ROOT = HERE.parents[1]
VIEW = ROOT / "Rendering/robot_viewer"


def b64(data):
    return base64.b64encode(data).decode()


def data_script(name, data):
    return '<script type="application/octet-stream" id="'+name+'">'+b64(gzip.compress(data,compresslevel=5,mtime=0))+'</script>'


def model_inputs(key, assets):
    if key == "custom":
        return (HERE/"custom.xml").read_text(), {}
    entry = LOCK["models"][key]
    path = assets/entry["directory"]
    root = ET.parse(path / entry["xml"]).getroot()
    # Install a level contact surface for the design bench. Retain vendor robot data.
    root.find("compiler").set("usethread","false")
    world = root.find("worldbody")
    if not any(g.get("type") == "plane" for g in world.findall("geom")):
        ET.SubElement(world, "geom", name="bench_ground", type="plane", size="2 2 .05")
    files = {f: (path/f).read_bytes() for f in entry["blobs"] if f.startswith("assets/")}
    return ET.tostring(root,encoding="unicode"),files


def build(assets, target, robot=None):
    fetch(assets)
    catalog = json.loads((HERE/"models.json").read_text())
    if robot:
        external=json.loads((robot/"robot.json").read_bytes())
        catalog["imported"]={k:external[k] for k in ("label","kind","tcp","parameters")}
    blobs = []
    for key, meta in catalog.items():
        if key == "imported":
            root=ET.parse(robot/external["xml"]).getroot()
            compiler=root.find("compiler")
            if compiler is None:compiler=ET.SubElement(root,"compiler")
            compiler.set("usethread","false")
            xml=ET.tostring(root,encoding="unicode")
            files={p:(robot/p).read_bytes() for p in external["assets"]}
        else:
            xml, files = model_inputs(key, assets)
        package = json.dumps({"xml":xml,"files":{p:b64(v) for p,v in files.items()}},separators=(',',':')).encode()
        meta["digest"]=hashlib.sha256(package).hexdigest()
        blobs.append(data_script("pack-"+key,package))
    modules={"mujoco":assets/"browser/mujoco.js","three":assets/"browser/three.module.min.js",
             "robot-session":ROOT/"String_World/Robotics/session.mjs","robot-view":VIEW/"scene.mjs"}
    modules["webm-muxer"]=assets/"browser/webm-muxer.mjs"
    imports = {k:"data:text/javascript;base64,"+b64(f.read_bytes()) for k,f in modules.items()}
    blobs.append(data_script("physics-wasm",(assets/"browser/mujoco.wasm").read_bytes()))
    licenses=[]
    for key in LOCK["models"].values():
        f=assets/key['directory']
        licenses.append(key['directory']+'\n'+(f/'LICENSE').read_text())
    licenses += ['MuJoCo 3.7.0\n'+(assets/'browser/MuJoCo-LICENSE').read_text(),
                 'Three.js r160\n'+(assets/'browser/three-LICENSE').read_text(),
                 'webm-muxer 5.1.4\n'+(assets/'browser/webm-muxer-LICENSE').read_text()]
    page=(HERE/'index.html').read_text().replace('/* STYLE */',(HERE/'style.css').read_text())
    page=page.replace('<!-- IMPORTS -->','<script type="importmap">'+json.dumps({"imports":imports})+'</script>')
    page=page.replace('<!-- PAYLOAD -->','\n'.join(blobs))
    page=page.replace('/* CATALOG */',json.dumps(catalog,ensure_ascii=False).replace("<",r"\u003c")).replace('/* APP */',(HERE/'app.mjs').read_text())
    page=page.replace('<!-- LICENSES -->',html.escape('\n\n'.join(licenses)))
    target.parent.mkdir(parents=True,exist_ok=True)
    tmp=target.with_suffix('.html.tmp')
    tmp.write_text(page);tmp.replace(target)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--assets",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--robot",type=Path,help="Add an MJCF bundle with robot.json from the URDF importer")
    args=p.parse_args()
    build(args.assets,args.output,args.robot)
