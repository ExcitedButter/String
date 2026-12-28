"""Offline review of one mounted tool, expressed in the flange frame.

Each part's center of mass must already refer to the same flange origin
and axes. TCP translation and fixed-axis XYZ roll/pitch/yaw describe the
work point, independently of the center of mass. Evidence hashes are
references for manual verification, never proof of their contents.
"""
import math
import re


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _vector(value, size=3):
    return isinstance(value, (list, tuple)) and len(value) == size and all(map(_finite, value))


def _digest(value):
    return isinstance(value, str) and bool(re.fullmatch(r"[a-fA-F0-9]{64}", value))


def _name(value):
    return isinstance(value, str) and bool(value.strip())


def _mass(value):
    return _finite(value) and value > 0


def review_tool(item, measured_controller):
    """Review physical evidence only. Controller settings cannot fill input gaps."""
    item = item if isinstance(item, dict) else {}
    missing = []

    def field(obj, key, valid, prefix=""):
        value = obj.get(key)
        if valid(value):
            return value
        missing.append(prefix + key)
        return None

    assembly = field(item, "assembly_id", _name)
    frame = field(item, "frame", lambda x: x == "flange")
    parts = field(item, "parts", lambda x: isinstance(x, list) and len(x) > 0)
    components = []
    sources = set()
    names = set()
    for i, part in enumerate(parts or []):
        part = part if isinstance(part, dict) else {}
        path = f"parts[{i}]."
        name = field(part, "name", lambda s: _name(s) and s.strip() not in names, path)
        if name:
            names.add(name.strip())
        mass = field(part, "mass_kg", _mass, path)
        center = field(part, "com_mm", _vector, path)
        source = field(part, "source_sha256", _digest, path)
        if source:
            sources.add(source.lower())
        if "frame" in part and part["frame"] != frame:
            missing.append(path + "frame")
        elif name and mass and center and source:
            components.append((mass, center))

    weight = field(item, "weighed_mass_kg", _mass)
    weighing = field(item, "weighing_sha256", _digest)
    if weighing and weighing.lower() in sources:
        missing.append("independent_weighing_evidence")
    xyz = field(item, "tcp_xyz_mm", _vector)
    rpy = field(item, "tcp_rpy_rad", _vector)
    tcp_source = field(item, "tcp_sha256", _digest)
    if rpy and any(abs(a) > 2 * math.pi for a in rpy):
        missing.append("verify_tcp_rpy_rad_units")
        rpy = None

    report = dict(status="incomplete" if missing else "needs_review", missing=missing,
                  hardware_commands=False, deployment_approved=False, assembly_id=assembly,
                  frame=frame, assembly_mass_kg=None, assembly_com_mm=None,
                  weighed_minus_assembly_kg=None, tcp=None, controller_comparison=None,
                  evidence_verified=False,
                  scope="Reported configuration is not a measurement. Verify documents, mounting, "
                        "component completeness, scale data and TCP independently.")
    if assembly and frame and parts and len(components) == len(parts):
        total = math.fsum(m for m, _ in components)
        report["assembly_mass_kg"] = total
        report["assembly_com_mm"] = [
            math.fsum((m / total) * c[j] for m, c in components) for j in range(3)]
        if weight and weighing and weighing.lower() not in sources:
            report["weighed_minus_assembly_kg"] = weight - total
    if assembly and frame and xyz and rpy and tcp_source:
        report["tcp"] = dict(xyz_mm=list(xyz), rpy_rad=list(rpy))

    if isinstance(measured_controller, dict):
        mass = measured_controller.get("tcp_payload_kg")
        center = measured_controller.get("tcp_center_of_mass_raw")
        offset = measured_controller.get("tcp_offset_mm_rad")
        comparison = {}
        if _finite(mass) and mass >= 0:
            comparison["configured_mass_kg"] = mass
            if report["assembly_mass_kg"] is not None:
                comparison["configured_minus_assembly_kg"] = mass - report["assembly_mass_kg"]
        if _vector(center):
            comparison["configured_com_raw"] = list(center)
            # Only the observed firmware's raw COM units were checked.
            if measured_controller.get("firmware") == "v2.7.1" and report["assembly_com_mm"] is not None:
                comparison["com_distance_mm"] = math.dist(center, report["assembly_com_mm"])
        if _vector(offset, 6):
            comparison["configured_offset_mm_rad"] = list(offset)
            if report["tcp"]:
                from scipy.spatial.transform import Rotation
                comparison["tcp_distance_mm"] = math.dist(offset[:3], xyz)
                delta = Rotation.from_euler("xyz", offset[3:]).inv() * Rotation.from_euler("xyz", rpy)
                comparison["tcp_angle_rad"] = float(delta.magnitude())
        report["controller_comparison"] = comparison
    return report
