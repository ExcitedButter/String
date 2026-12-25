"""Compile a fixed-base serial arm URDF and explicit drive/TCP specification to an MJCF bundle."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


def vector(values):
    return " ".join(str(float(v)) for v in values)


def positive(value, label):
    try:
        v = float(value)
    except (ValueError, TypeError) as e:
        raise ValueError(f"{label} must be supplied as a number") from e
    if not math.isfinite(v) or v <= 0:
        raise ValueError(f"{label} must be positive")
    return v


def resolve_mesh(filename, urdf, packages):
    if filename.startswith("package://"):
        package, relative = filename.removeprefix("package://").split("/", 1)
        return Path(packages[package]) / relative
    return urdf.parent / filename.removeprefix("file://")


def convert(urdf, config, packages, output):
    description = ET.parse(urdf).getroot()
    drives = config["drives"]
    joints = {j.get("name"): j for j in description.findall("joint") if j.get("type") != "fixed"}
    if not joints or set(joints) != set(drives) or any(j.get("type") != "revolute" or j.find("mimic") is not None for j in joints.values()):
        raise ValueError("Expected one drive for every finite-range revolute joint in this fixed-base arm")
    links = {b.get("name"): b for b in description.findall("link")}
    for j in joints.values():
        name = j.find("child").get("link")
        try:
            inertia = links[name].find("inertial")
            positive(inertia.find("mass").get("value"), name+" mass")
            t = inertia.find("inertia").attrib
            mat = np.array([[float(t["i"+a+b]) if "i"+a+b in t else float(t["i"+b+a]) for b in "xyz"] for a in "xyz"])
            eig = np.linalg.eigvalsh(mat)
            if not np.all(np.isfinite(eig)) or eig[0] <= 0 or eig[-1] > eig[0]+eig[1]+1e-10:
                raise ValueError("invalid inertia tensor")
        except (TypeError, AttributeError, KeyError, ValueError) as e:
            raise ValueError(f"{name}: provide measured or CAD mass and physically consistent inertia") from e
    # Expand mesh paths explicitly. Unique content-based names preserve visual/collision distinctions.
    if output.exists():
        raise FileExistsError(f"Choose a new output directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as work:
        bundle = Path(work)/"bundle"
        bundle.mkdir()
        mesh_files = {}
        for mesh in description.findall(".//mesh"):
            source = resolve_mesh(mesh.get("filename"), urdf, packages)
            if source.suffix.lower() not in (".obj", ".stl", ".msh"):
                raise ValueError(f"Convert {source.name} to OBJ/STL/MSH and retain its SI scale first")
            data = source.read_bytes()
            filename = hashlib.sha256(data).hexdigest()[:24]+source.suffix.lower()
            mesh.set("filename",filename)
            mesh_files[filename] = data
            (bundle/filename).write_bytes(data)
        settings = description.find("mujoco")
        if settings is None:
            settings = ET.SubElement(description, "mujoco")
        compiler = settings.find("compiler")
        if compiler is None:
            compiler = ET.SubElement(settings, "compiler")
        compiler.attrib.update(discardvisual="false", fusestatic="false", meshdir=".", strippath="true", balanceinertia="false")
        imported = mujoco.MjModel.from_xml_string(ET.tostring(description, encoding="unicode"), assets=mesh_files)
        scene = bundle/"scene.xml"
        mujoco.mj_saveLastXML(str(scene), imported)
        root = ET.parse(scene).getroot()
        world = root.find("worldbody")
        flange = next((b for b in world.iter("body") if b.get("name")==config["flange"]), None)
        if flange is None:
            raise ValueError("TCP flange missing after URDF compilation: "+config["flange"])
        tcp=config["tcp_xyz_m"];quat=config["tcp_wxyz"]
        if len(tcp)!=3 or len(quat)!=4 or not np.isfinite([*tcp,*quat]).all() or not np.isclose(np.linalg.norm(quat),1):
            raise ValueError("TCP requires finite xyz in metres and a unit quaternion (w,x,y,z)")
        ET.SubElement(flange,"site",name="lab_tool_point",pos=vector(tcp),quat=vector(quat),size=".005")
        ET.SubElement(world,"geom",type="plane",name="bench_ground",size="2 2 .05")
        actuator = ET.SubElement(root, "actuator")
        home = imported.qpos0.copy()
        ctrl = []
        for joint, d in drives.items():
            j = imported.joint(joint)
            limits = joints[joint].find("limit")
            lo,hi = float(limits.get("lower")), float(limits.get("upper"))
            effort = positive(d.get("effort_Nm",limits.get("effort")), joint+" maximum torque")
            target = float(d["home_rad"])
            if not math.isfinite(lo+hi) or not lo <= target <= hi or hi <= lo:
                raise ValueError(f"{joint}: invalid limits or home")
            kp=positive(d["kp_Nm_per_rad"],joint+" kp")
            kd=positive(d["kd_Nms_per_rad"],joint+" kd")
            ET.SubElement(actuator,"position",name="drive_"+joint,joint=joint,kp=str(kp),kv=str(kd),
                          ctrlrange=vector([lo,hi]),forcerange=vector([-effort,effort]))
            home[j.qposadr[0]]=target
            ctrl.append(target)
        ET.SubElement(ET.SubElement(root,"keyframe"),"key",name="home",qpos=vector(home),ctrl=vector(ctrl))
        ET.indent(root)
        scene.write_text(ET.tostring(root,encoding="unicode"))
        checked=mujoco.MjModel.from_xml_path(str(scene))
        data=mujoco.MjData(checked)
        mujoco.mj_resetDataKeyframe(checked,data,checked.key("home").id)
        mujoco.mj_forward(checked,data)
        manifest={"label":config["label"],"kind":"Imported robot","tcp":"lab_tool_point","parameters":{},
                  "xml":"scene.xml","assets":sorted(mesh_files),
                  "source_urdf_sha256":hashlib.sha256(urdf.read_bytes()).hexdigest(),
                  "drive_spec":config,"native_backend":mujoco.__version__,
                  "urdf_velocity_limits_rad_s":{k:float(j.find("limit").get("velocity")) for k,j in joints.items() if j.find("limit").get("velocity") is not None}}
        (bundle/"robot.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        bundle.rename(output)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("urdf",type=Path);p.add_argument("drive_spec",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--package",action="append",default=[],metavar="NAME=PATH")
    a=p.parse_args()
    convert(a.urdf,json.loads(a.drive_spec.read_bytes()),dict(item.split("=",1) for item in a.package),a.output)
