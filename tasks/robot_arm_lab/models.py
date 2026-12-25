"""Construct MJCF inputs shared by the arm experiment and its viewer."""
import xml.etree.ElementTree as ET

from assets import HERE, LOCK

ROOT = HERE.parents[1]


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
