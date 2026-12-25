"""Optional offline viewer for a verified surgical replay."""
import base64
import gzip
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def write_viewer(out, meta, payload):
    renderer = (HERE.parents[1] / "viewers/mesh.js").read_text(encoding="utf8")
    html = (HERE / "surgery.html.in").read_text(encoding="utf8")
    for marker, body in (("/* MESH_VIEW */", renderer),
                         ("/* SCENE */", json.dumps(meta, separators=(",", ":")).replace("<", "\\u003c")),
                         ("/* DATA */", json.dumps(base64.b64encode(
                             gzip.compress(payload, compresslevel=4, mtime=0)).decode("ascii")))):
        if html.count(marker) != 1:
            raise ValueError(f"Missing template marker {marker}")
        html = html.replace(marker, body)
    path = out / "surgery.html"
    path.write_text(html, encoding="utf8")
    return path
