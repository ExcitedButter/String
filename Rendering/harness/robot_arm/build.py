"""Bundle a local-first robot design bench with three model descriptions and the WASM runtime."""
import argparse
import base64
import gzip
import hashlib
import html
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
TASK = ROOT / "tasks/daily_life/robot_arm_lab"
sys.path.insert(0, str(TASK))
from assets import LOCK, fetch
from models import model_inputs

VIEW = ROOT / "Rendering/viewers"


def b64(data):
    return base64.b64encode(data).decode()


def data_script(name, data):
    return '<script type="application/octet-stream" id="'+name+'">'+b64(gzip.compress(data,compresslevel=5,mtime=0))+'</script>'


def build(assets, target, robot=None):
    fetch(assets)
    catalog = json.loads((TASK/"models.json").read_text())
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
             "robot-session":ROOT/"String_World/solvers/mujoco/session.mjs","robot-view":VIEW/"robot.mjs"}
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
