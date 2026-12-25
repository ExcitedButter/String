#!/usr/bin/env python
"""build_g1_sharpa.py G1_DESCRIPTION_DIR : assemble the robot of the audio scenes, a Unitree G1 with Sharpa Wave hands.

  body   Unitree G1, 29 joints (g1_29dof_rev_1_0.urdf of https://github.com/unitreerobotics/unitree_ros, robots/g1_description,
         BSD 3-Clause): legs, waist, two 7-joint arms. Its rubber hands are removed.
  hands  the Sharpa Wave hands of this repository (String_World_Solver/FEM/asset/robot/yam_sharpa: the links from *_hand_flange
         outward, 22 joints each, with the repository's own meshes), fixed to the G1's wrist_yaw links.

The mount is measured, not assumed: the open hand's axes (wrist -> fingertips, out of the palm, pinky -> index) are found by
forward kinematics of the hand, and turned so that, in the G1's zero pose (upper arms down, forearms pointing forward), the fingers
continue the forearm, the palms face each other (as the G1's own hands do) and the thumbs point up.

Writes g1_sharpa/g1_sharpa.urdf and copies the G1 meshes it uses to g1_sharpa/meshes/g1/ (the Sharpa meshes are referenced where
they are in the repository)."""
import copy, os, shutil, sys
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = f"{HERE}/g1_sharpa"
SHARPA = os.path.normpath(f"{HERE}/../../String_World_Solver/FEM/asset/robot/yam_sharpa")
FLANGE_GAP = 0.004                                                             # flange face in front of the wrist_yaw link's end (m)


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def R_rpy(R):
    return float(np.arctan2(R[2, 1], R[2, 2])), float(np.arctan2(-R[2, 0], np.hypot(R[0, 0], R[1, 0]))), float(np.arctan2(R[1, 0], R[0, 0]))


def fk(root, q=None, base=None):
    """World pose (R, p) of every link of a URDF tree; q: joint name -> angle."""
    q = q or {}; kids = {}
    for j in root.findall("joint"): kids.setdefault(j.find("parent").get("link"), []).append(j)
    children = {j.find("child").get("link") for j in root.findall("joint")}
    base = base or [l.get("name") for l in root.findall("link") if l.get("name") not in children][0]
    T = {base: (np.eye(3), np.zeros(3))}; stack = [base]
    while stack:
        par = stack.pop(); Rp, pp = T[par]
        for j in kids.get(par, []):
            o = j.find("origin"); xyz = np.array([float(x) for x in (o.get("xyz") if o is not None and o.get("xyz") else "0 0 0").split()])
            rpy = [float(x) for x in (o.get("rpy") if o is not None and o.get("rpy") else "0 0 0").split()]; R = Rp @ rpy_R(*rpy); p = pp + Rp @ xyz
            th = q.get(j.get("name"), 0.0)
            if th and j.get("type") == "revolute":
                a = np.array([float(x) for x in j.find("axis").get("xyz").split()]); a /= np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                R = R @ (np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K)
            c = j.find("child").get("link"); T[c] = (R, p); stack.append(c)
    return T


def hand_subtree(side):
    """The Sharpa hand's links and joints (from SIDE_hand_flange outward) and its open-hand axes in the flange frame."""
    root = ET.parse(f"{SHARPA}/yam_sharpa_{side}.urdf").getroot(); first = f"{side}_hand_flange"; keep = {first}; grew = True
    while grew:
        grew = False
        for j in root.findall("joint"):
            if j.find("parent").get("link") in keep and j.find("child").get("link") not in keep: keep.add(j.find("child").get("link")); grew = True
    links = [copy.deepcopy(l) for l in root.findall("link") if l.get("name") in keep]
    joints = [copy.deepcopy(j) for j in root.findall("joint") if j.find("parent").get("link") in keep]
    for l in links:
        for m in l.iter("mesh"): m.set("filename", os.path.relpath(f"{SHARPA}/{m.get('filename')}", OUT))
    sub = ET.Element("robot"); [sub.append(copy.deepcopy(x)) for x in links + joints]
    T0 = fk(sub, base=first); T1 = fk(sub, {f"{side}_middle_MCP_FE": 0.4}, base=first)
    f = T0[f"{side}_middle_fingertip"][1] - T0[f"{side}_middle_PP"][1]; f /= np.linalg.norm(f)
    n = T1[f"{side}_middle_fingertip"][1] - T0[f"{side}_middle_fingertip"][1]; n -= f * (n @ f); n /= np.linalg.norm(n)
    lat = T0[f"{side}_index_PP"][1] - T0[f"{side}_pinky_PP"][1]; lat -= f * (lat @ f) + n * (lat @ n); lat /= np.linalg.norm(lat)
    return links, joints, dict(fingers=f, palm=n, thumb=lat)


def main():
    src = sys.argv[1]; os.makedirs(f"{OUT}/meshes/g1", exist_ok=True)
    root = ET.parse(f"{src}/g1_29dof_rev_1_0.urdf").getroot(); root.set("name", "g1_sharpa")
    for j in list(root.findall("joint")):                                      # fixed base, no rubber hands
        if j.get("type") == "floating" or j.find("child").get("link").endswith("_rubber_hand"): root.remove(j)
    for l in list(root.findall("link")):
        if l.get("name").endswith("_rubber_hand"): root.remove(l)
    for m in root.iter("mesh"):
        fn = os.path.basename(m.get("filename")); shutil.copyfile(f"{src}/meshes/{fn}", f"{OUT}/meshes/g1/{fn}"); m.set("filename", f"meshes/g1/{fn}")
    T = fk(root, base="pelvis")                                                # zero pose: x forward, y to the robot's left, z up; the forearms point along +x
    for side in ("left", "right"):
        links, joints, ax = hand_subtree(side); Rw = T[f"{side}_wrist_yaw_link"][0]
        want = dict(fingers=Rw.T @ [1.0, 0, 0], palm=Rw.T @ [0, 1.0 if side == "right" else -1.0, 0], thumb=Rw.T @ [0, 0, 1.0])   # in the wrist_yaw link's frame
        A = np.stack([ax["fingers"], ax["palm"], ax["thumb"]], 1); B = np.stack([want["fingers"], want["palm"], want["thumb"]], 1)
        U, _, Vt = np.linalg.svd(B @ A.T); M = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt                       # hand frame -> link frame
        err = float(np.abs(M @ A - B).max()); assert err < 0.05, f"{side} hand axes are not an orthonormal right-handed set: {err}"
        for x in links + joints: root.append(x)
        j = ET.SubElement(root, "joint", name=f"{side}_wrist_to_sharpa", type="fixed")
        ET.SubElement(j, "origin", xyz="%.6f %.6f %.6f" % tuple(np.array([0.0415 + FLANGE_GAP, 0.0, 0.0])), rpy="%.9f %.9f %.9f" % R_rpy(M))
        ET.SubElement(j, "parent", link=f"{side}_wrist_yaw_link"); ET.SubElement(j, "child", link=f"{side}_hand_flange")
        print(side, "hand axes in the flange frame:", {k: np.round(v, 3).tolist() for k, v in ax.items()}, "| mount fit error %.4f" % err)
    ET.indent(root); ET.ElementTree(root).write(f"{OUT}/g1_sharpa.urdf", encoding="utf-8", xml_declaration=True)
    n_rev = sum(1 for j in root.findall("joint") if j.get("type") == "revolute"); print(f"wrote {OUT}/g1_sharpa.urdf: {len(root.findall('link'))} links, {n_rev} revolute joints")


if __name__ == "__main__":
    main()
