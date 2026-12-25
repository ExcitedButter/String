"""Tests of the stage of the glide scene (S5 Task 1): the left arm holding the dryer (asset/aero/dryer_arm_pose.npz and
its bake, hand_left.obj and arm_left.obj), the table (table_top.obj and its legs) and the static colliders that
tool/plane/gen_teaser_scene.py adds, all on the committed files and recomputed here from the URDF's meshes and the
baked ones, not by the tools (tool/plane/pose_dryer_arm.py is not imported; bake_hand.Proximity, the exact mesh distance
that test_bake_hand.py checks against sampling, is). No GPU, no newton or warp.

    uv run --project tool/plane python -m pytest tool/plane/test_stage.py
"""
from __future__ import annotations

import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import trimesh
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import bake_hand  # noqa: E402
from test_throw_motion import origin_T  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
LEFT_URDF = os.path.join(ASSET, "robot", "yam_sharpa_left.urdf")
BASE_LEFT = np.array([0.45, 1.45, 0.4])            # the plan's: on the table near here; the right arm's is (1, 0.55, 0.4)
BASE_RIGHT = np.array([1.0, 0.55, 0.4])
JET_Y, JET_Z, OUTLET_X, JET_KEEP_OUT = 1.0, 1.0, 0.675, 0.15      # the dryer's axis and S4's rule
RIGHT_KEEP_OUT = 0.10                              # the left arm from the right arm's swept path
TABLE_X, TABLE_Y, TABLE_T, TABLE_TOP = (0.3, 1.7), (0.3, 1.7), 0.02, 0.4063   # the plan's; the top within 0.1 mm of it
FLOOR_Z = 0.0625
ARM = ("left_base", "left_link1", "left_link2", "left_link3", "left_link4", "left_link5")


# ----------------------------------------------------------------------------------------------- data
def read_obj(path):
    V, F = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64)


@pytest.fixture(scope="module")
def meta():
    with open(os.path.join(ASSET, "hand_meta.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def pose():
    with np.load(os.path.join(ASSET, "dryer_arm_pose.npz")) as z:
        p = {k: z[k] for k in z.files}
    p["link_names"] = [str(n) for n in p["link_names"]]
    p["joint_names"] = [str(n) for n in p["joint_names"]]
    return p


@pytest.fixture(scope="module")
def motion():
    with np.load(os.path.join(ASSET, "throw_motion.npz")) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def urdf():
    """The left URDF's joints and link visuals (the meshes in the link frames, with their origins and scales)."""
    root = ET.parse(LEFT_URDF).getroot()
    joints = []
    for j in root.iter("joint"):
        lim, ax = j.find("limit"), j.find("axis")
        joints.append(dict(name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                           child=j.find("child").get("link"), T=origin_T(j.find("origin")),
                           axis=np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else None,
                           lower=float(lim.get("lower")) if lim is not None else None,
                           upper=float(lim.get("upper")) if lim is not None else None))
    visuals = {}
    for link in root.iter("link"):
        parts, tris, n = [], [], 0
        for vis in link.findall("visual"):
            g = vis.find("geometry/mesh")
            mesh = trimesh.load(os.path.join(os.path.dirname(LEFT_URDF), g.get("filename")), force="mesh")
            To = origin_T(vis.find("origin"))
            s = np.array([float(v) for v in (g.get("scale") or "1 1 1").split()])
            parts.append((np.asarray(mesh.vertices) * s) @ To[:3, :3].T + To[:3, 3])
            tris.append(np.asarray(mesh.faces) + n)
            n += len(mesh.vertices)
        if parts:
            visuals[link.get("name")] = (np.vstack(parts), np.vstack(tris))
    return dict(joints=joints, visuals=visuals)


def urdf_joint_name(name):
    return f"left_dof_joint{name[3:]}" if name.startswith("arm") else f"left_{name}"


def surface_points(V, F, step):
    """Points on the triangles no farther than `step` from any of their points: a barycentric grid per triangle."""
    T = V[F]
    L = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(1)
    n = np.maximum(1, np.ceil(L / step).astype(int))
    out = []
    for k in np.unique(n):
        sel = np.flatnonzero(n == k)
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij")
        m = i + j <= k
        w = np.column_stack([i[m], j[m]]) / k
        A, B, C = T[sel, 0], T[sel, 1], T[sel, 2]
        out.append((A[:, None] + w[None, :, :1] * (B - A)[:, None] + w[None, :, 1:] * (C - A)[:, None]).reshape(-1, 3))
    return np.vstack(out)


def thin(P, cell):
    _, idx = np.unique(np.floor(P / cell).astype(np.int64), axis=0, return_index=True)
    return P[np.sort(idx)]


# ------------------------------------------------------------------------------------------ the left arm
def test_pose_file_is_the_left_arm(pose, meta):
    names = pose["link_names"]
    assert len(names) == 43 and names[0] == "world" and all(n.startswith("left_") for n in names[1:])
    assert len(pose["joint_names"]) == 28 and pose["joint_q"].shape == (1, 28) and str(pose["side"]) == "left"
    assert pose["link_R"].shape == (1, 43, 3, 3) and pose["link_p"].shape == (1, 43, 3)
    np.testing.assert_allclose(pose["base_p"], BASE_LEFT)                  # on the table near (0.45, 1.45, 0.4)
    k = names.index("left_base")
    np.testing.assert_allclose(pose["link_p"][0, k], pose["base_p"], atol=1e-9)
    assert meta["left"]["base"]["position_m"] == pytest.approx(BASE_LEFT.tolist())
    assert meta["left"]["base"]["yaw_deg"] == pytest.approx(float(pose["base_yaw_deg"]))


def test_yaw_is_chosen_so_that_the_first_joint_is_zero(pose):
    """The base's yaw and the first joint are interchangeable (a rotation about the vertical through the base): the IK
    turns the base until the first joint is 0, the arm facing the grip. The base's forward axis then points from the base
    toward the handle's side: about -70 deg (toward -y, a little toward +x)."""
    assert abs(float(np.degrees(pose["joint_q"][0, 0]))) < 0.05
    assert -90.0 < float(pose["base_yaw_deg"]) < -50.0
    toward = np.degrees(np.arctan2(1.0 - BASE_LEFT[1], 0.57 - BASE_LEFT[0]))      # base -> the handle, in the plane
    assert abs(float(pose["base_yaw_deg"]) - toward) < 10.0


def test_joint_limits(pose, urdf):
    lim = {j["name"]: (j["lower"], j["upper"]) for j in urdf["joints"] if j["type"] == "revolute"}
    q = pose["joint_q"][0]
    lo = np.array([lim[urdf_joint_name(n)][0] for n in pose["joint_names"]])
    hi = np.array([lim[urdf_joint_name(n)][1] for n in pose["joint_names"]])
    assert np.all(q >= lo) and np.all(q <= hi)
    np.testing.assert_allclose(pose["joint_lower"], lo, atol=1e-6)
    np.testing.assert_allclose(pose["joint_upper"], hi, atol=1e-6)
    margin = np.minimum(q - lo, hi - q)
    assert np.degrees(margin[:6].min()) > 30.0                              # the arm is nowhere near a limit
    fist = [i for i, n in enumerate(pose["joint_names"]) if n.startswith("thumb_") or n.endswith(("_MCP_FE", "_PIP", "_DIP"))]
    assert len(fist) == 17                                                   # the joints the grasp moves
    assert np.degrees(margin[fist].min()) > 1.0                              # the fist is inside the hand's limits


def test_link_transforms_follow_the_joints(pose, urdf):
    """The recorded link transforms are the URDF's forward kinematics of the recorded joints from the base."""
    col = {urdf_joint_name(n): i for i, n in enumerate(pose["joint_names"])}
    T = {"world": pose["base_T"]}
    pending = list(urdf["joints"])
    while pending:
        j = pending.pop(0)
        if j["parent"] not in T:
            pending.append(j)
            continue
        Tj = T[j["parent"]] @ j["T"]
        if j["type"] == "revolute":
            a, th = j["axis"] / np.linalg.norm(j["axis"]), pose["joint_q"][0, col[j["name"]]]
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            Rq = np.eye(4)
            Rq[:3, :3] = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
            Tj = Tj @ Rq
        T[j["child"]] = Tj
    assert set(T) == set(pose["link_names"])
    for k, name in enumerate(pose["link_names"]):
        np.testing.assert_allclose(pose["link_R"][0, k], T[name][:3, :3], atol=2e-6)
        np.testing.assert_allclose(pose["link_p"][0, k], T[name][:3, 3], atol=2e-6)


def world_meshes(pose, urdf):
    out = {}
    for name, (V, F) in urdf["visuals"].items():
        k = pose["link_names"].index(name)
        out[name] = (V @ pose["link_R"][0, k].T + pose["link_p"][0, k], F)
    return out


def test_left_arm_is_clear_of_the_jet_axis(pose, urdf, meta):
    """The plan's test: the left arm's links stay at least 0.15 m from the jet's axis (y = z = 1 m, along +x) over their part
    downstream of the outlet (x > 0.675 m). The arm and the hand hold the dryer by its handle, behind the nozzle: nothing
    of them reaches the outlet plane, so the rule is met with nothing to measure; the distance to the axis upstream of the
    outlet (where the hand is, 1-3 cm from it) is not what the rule limits."""
    n_down, r_min, x_max = 0, np.inf, -np.inf
    for name, (X, F) in world_meshes(pose, urdf).items():
        if name == "left_base":
            continue
        P = np.vstack([X, surface_points(X, F, 0.01)]) if len(F) < 20000 else X
        x_max = max(x_max, float(P[:, 0].max()))
        down = P[:, 0] > OUTLET_X
        n_down += int(down.sum())
        if down.any():
            r_min = min(r_min, float(np.hypot(P[down, 1] - JET_Y, P[down, 2] - JET_Z).min()))
    assert n_down == 0 or r_min >= JET_KEEP_OUT, f"{n_down} points downstream of the outlet, the nearest {r_min:.3f} m from the axis"
    assert x_max < OUTLET_X - 0.04                                           # the hand is behind the nozzle, 6 cm at least
    jet = meta["left"]["clearance"]["jet_axis"]
    assert jet["required_m"] == JET_KEEP_OUT and (jet["downstream_min_m"] is None or jet["downstream_min_m"] >= JET_KEEP_OUT)
    assert abs(jet["max_x_m"] - x_max) < 0.01                                # the baked meshes against the URDF's


def test_left_arm_is_clear_of_the_right_arms_path(meta):
    """The plan's test: at least 0.1 m from the right arm's swept path, from the baked keyframes the scene and the viewer play
    (the 50 Hz keys of hand_right_kf.npy and arm_right_kf.npy, linear between, sampled at 200 Hz over the throw's 71 frames)
    against the left hand collider and arm (static), by samples on the left faces (4 mm) and the right vertices: the
    vertices' spacing (the arm's 12 mm cells) is allowed for."""
    VL, FL = read_obj(os.path.join(ASSET, "hand_left.obj"))
    VA, FA = read_obj(os.path.join(ASSET, "arm_left.obj"))
    tree = cKDTree(np.vstack([surface_points(VL, FL, 0.004), surface_points(VA, FA, 0.004)]))
    hand, arm = np.load(os.path.join(ASSET, "hand_right_kf.npy")), np.load(os.path.join(ASSET, "arm_right_kf.npy"))
    n_motion = meta["hand"]["motion_frames"]
    assert n_motion == 71
    d_min = np.inf
    for t in np.arange((n_motion - 1) * 4 + 1) / 200.0:
        u = t / 0.02
        k = min(int(np.floor(u)), n_motion - 2)
        w = u - k
        Y = np.vstack([hand[k] * (1 - w) + hand[k + 1] * w, arm[k] * (1 - w) + arm[k + 1] * w]).astype(float)
        d_min = min(d_min, float(tree.query(Y)[0].min()))
    slack = 0.02                                                              # half the right arm's longest edge, rounded up
    assert d_min - slack >= RIGHT_KEEP_OUT, f"the nearest vertex of the right arm's path is {d_min:.3f} m from the left arm"
    rp = meta["left"]["clearance"]["right_arm_path"]
    assert rp["required_m"] == RIGHT_KEEP_OUT and rp["min_m"] >= RIGHT_KEEP_OUT and not rp["min_m"] > rp["vertex_pairs_m"]
    assert rp["vertex_pairs_m"] == pytest.approx(d_min, abs=1e-3)


def test_left_arm_is_clear_of_the_plane_and_above_the_table(pose, urdf, meta):
    cl = meta["left"]["clearance"]
    assert cl["plane_until_release"]["min_m"] >= 0.1 and cl["plane_until_release"]["vertex_pairs_m"] >= 0.1
    top = meta["table"]["top_z_m"]
    zmin = min(float(X[:, 2].min()) for name, (X, F) in world_meshes(pose, urdf).items()
               if name not in ("left_base", "left_link1"))
    assert zmin > top + 0.05 and cl["table"]["arm_min_z_above_top_m"] == pytest.approx(meta["left"]["clearance"]["table"]["arm_min_z_above_top_m"])
    assert abs(zmin - top - cl["table"]["arm_min_z_above_top_m"]) < 0.01


def test_hand_holds_the_dryers_handle(meta):
    """The hand collider and the dryer's mesh (the exact distance, an edge through a face counting as 0): they do not meet
    (the hand is a fist, clear of the handle by the polish's 1 mm less the collider's decimation) and they are close, the
    fingers and the thumb wrapped round the handle: the hand has points all round the handle's axis."""
    Vd, Fd = read_obj(os.path.join(ASSET, "dryer.obj"))
    VL, FL = read_obj(os.path.join(ASSET, "hand_left.obj"))
    d, kind, _, _ = bake_hand.Proximity(Vd, Fd).distance(VL, FL, cutoff=0.05)
    assert 0.0 < d < 0.003, f"the hand collider is {1e3 * d:.2f} mm from the dryer ({kind})"
    assert d == pytest.approx(meta["left"]["clearance"]["dryer"]["hand"]["min_m"], abs=1e-9)
    # wrapped: the hand's surface points within 25 mm of the handle's axis, in angular sectors about it
    h = json.load(open(os.path.join(ASSET, "dryer.json")))["handle"]
    mu, ax = np.array(h["axis_point_m"]), np.array(h["axis_dir"])
    e1 = np.cross(ax, [0.0, 1.0, 0.0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(ax, e1)
    P = surface_points(VL, FL, 0.004)
    t = (P - mu) @ ax
    perp = (P - mu) - np.outer(t, ax)
    r = np.linalg.norm(perp, axis=1)
    near = (r < 0.025) & (t > -0.01) & (t < h["t_max_m"])
    sector = np.floor((np.arctan2(perp[near] @ e2, perp[near] @ e1) + np.pi) / (2 * np.pi) * 12).astype(int) % 12
    assert len(np.unique(sector)) >= 8, f"the hand has points in {len(np.unique(sector))} of 12 sectors about the handle"
    # the number of the hand's links within 3 mm of the dryer: a grip, not a hand beside it
    assert np.count_nonzero(cKDTree(Vd).query(P, distance_upper_bound=0.004)[0] < 0.004) > 20


def test_arm_does_not_meet_the_dryer(meta):
    Vd, Fd = read_obj(os.path.join(ASSET, "dryer.obj"))
    VA, FA = read_obj(os.path.join(ASSET, "arm_left.obj"))
    d = bake_hand.Proximity(Vd, Fd).distance(VA, FA, cutoff=0.05)[0]
    assert d > 0.02                                                           # the forearm's nearest links, 3-5 cm


@pytest.mark.parametrize("name", ["hand_left", "arm_left", "table_top"])
def test_obj_is_one_consistent_mesh(meta, name):
    """The OBJ reads back as one triangle mesh, every vertex used, no degenerate face, the winding consistent (each edge
    two faces share runs opposite ways in them); the hand's open and non-manifold edges are those of any decimated hand."""
    m = trimesh.load(os.path.join(ASSET, name + ".obj"), process=False)
    assert isinstance(m, trimesh.Trimesh) and len(np.unique(m.faces)) == len(m.vertices) and (m.area_faces > 0).all()
    assert m.is_winding_consistent
    if name == "table_top":
        assert m.is_watertight and m.volume > 0


@pytest.mark.parametrize("name,key", [("hand_left", "hand"), ("arm_left", "arm")])
def test_viewer_key_is_the_obj(meta, name, key):
    """hand_left_kf.npy and arm_left_kf.npy (the viewer's --extra-mesh) are one float32 key: the OBJ's vertices."""
    V, F = read_obj(os.path.join(ASSET, name + ".obj"))
    K = np.load(os.path.join(ASSET, name + "_kf.npy"))
    assert K.dtype == np.float32 and K.shape == (1, len(V), 3) and np.array_equal(K[0].astype(np.float64), V)
    assert meta["left"][key]["n_vertices"] == len(V) and meta["left"][key]["n_triangles"] == len(F)
    assert meta["left"][key]["n_keys"] == 1 and meta["left"][key]["keyframes"] == name + "_kf.npy"


# ---------------------------------------------------------------------------------------------- the table
def test_table_keys(meta):
    """The table's definition (hand_meta.json `table`): x and y 0.3-1.7 m, 0.02 m thick, its top at z = 0.4063 m (the
    pedestal's top, the right arm's base mesh's underside, which S4's IK and bake assumed), four legs from the floor to its
    underside, drawn only; both arms' bases on it; not an air solid."""
    t = meta["table"]
    lo, hi = np.array(t["top_box_m"][0]), np.array(t["top_box_m"][1])
    np.testing.assert_allclose([lo[0], hi[0], lo[1], hi[1]], [*TABLE_X, *TABLE_Y])
    assert hi[2] == pytest.approx(TABLE_TOP, abs=1e-4) and hi[2] == pytest.approx(meta["pedestal"]["top_z_m"], abs=1e-12)
    assert hi[2] - lo[2] == pytest.approx(TABLE_T) and t["thickness_m"] == TABLE_T and t["top_z_m"] == hi[2]
    assert t["air_solid"] is False and t["floor_z_m"] == FLOOR_Z
    assert len(t["legs_m"]) == 4
    for leg in t["legs_m"]:
        a, b = np.array(leg[0]), np.array(leg[1])
        assert a[2] == FLOOR_Z and b[2] == pytest.approx(lo[2])              # the floor to the underside
        assert np.all(a[:2] > lo[:2]) and np.all(b[:2] < hi[:2]) and np.all(b > a)
    corners = {(round(leg[0][0], 3), round(leg[0][1], 3)) for leg in t["legs_m"]}
    assert len(corners) == 4                                                  # one under each corner
    assert t["bases_m"]["right"] == pytest.approx(BASE_RIGHT.tolist()) and t["bases_m"]["left"] == pytest.approx(BASE_LEFT.tolist())
    # both bases stand on the top: the underside of each base mesh is the table's top, the base inside its extent
    assert t["left_base_underside_z_m"] == pytest.approx(hi[2], abs=1e-6)
    assert meta["pedestal"]["top_z_m"] == pytest.approx(hi[2], abs=1e-12)
    for b in (meta["pedestal"]["base_xy_min_m"], t["left_base_xy_min_m"]):
        assert b[0] > lo[0] and b[1] > lo[1]
    for b in (meta["pedestal"]["base_xy_max_m"], t["left_base_xy_max_m"]):
        assert b[0] < hi[0] and b[1] < hi[1]


def test_table_collider_is_the_box(meta):
    """table_top.obj: the top as a closed box mesh of 8 vertices and 12 triangles, wound outward, exactly the record's box."""
    V, F = read_obj(os.path.join(ASSET, "table_top.obj"))
    assert V.shape == (8, 3) and F.shape == (12, 3)
    lo, hi = np.array(meta["table"]["top_box_m"][0]), np.array(meta["table"]["top_box_m"][1])
    np.testing.assert_allclose(V.min(0), lo, atol=1e-6)                       # float32 coordinates
    np.testing.assert_allclose(V.max(0), hi, atol=1e-6)
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    centre = 0.5 * (lo + hi)
    assert np.all(np.einsum("ij,ij->i", n, V[F].mean(1) - centre) > 0)        # outward
    assert meta["table"]["collider"]["n_vertices"] == 8 and meta["table"]["collider"]["n_triangles"] == 12


def test_right_arm_stays_above_the_table(meta):
    """The right hand and arm, over the whole throw, are above the table's top (the right base stands on it)."""
    top = meta["table"]["top_z_m"]
    hand = np.load(os.path.join(ASSET, "hand_right_kf.npy"))
    assert float(hand[:, :, 2].min()) > top + 0.1
    arm = np.load(os.path.join(ASSET, "arm_right_kf.npy"))
    assert float(arm[:, :, 2].min()) > top - 1e-5                             # the base mesh's underside is the top


def test_static_colliders(meta):
    """hand_meta.json scene.static_colliders: the three static colliders the scenes add, without a motion."""
    sc = meta["scene"]["static_colliders"]
    assert [c["name"] for c in sc] == ["hand_left", "dryer", "table"]
    for c in sc:
        assert c["type"] == "tri" and c["thickness"] == 0.0 and c["friction"] == 0.5 and "motion" not in c
        assert os.path.isfile(os.path.join(ASSET, c["file"])), c["file"]
    assert [c["file"] for c in sc] == ["hand_left.obj", "dryer.obj", "table_top.obj"]


# ------------------------------------------------------------------------- the pose tool's pure functions
def test_signed_distance_to_a_box():
    """pose_dryer_arm.SignedMesh on a box (bake_hand.box_mesh, wound outward): the distance outside, the negative of the
    nearest face's distance inside, within the sample spacing of the exact value."""
    import pose_dryer_arm as pda
    V, F = bake_hand.box_mesh([0.0, 0.0, 0.0], [0.04, 0.06, 0.1])
    sm = pda.SignedMesh(V, F)
    P = np.array([[0.02, 0.03, 0.05], [0.02, 0.03, 0.12], [0.06, 0.03, 0.05], [0.002, 0.03, 0.05], [0.02, 0.03, -0.01],
                  [0.05, 0.07, 0.11], [0.02, 0.058, 0.05]])
    want = np.array([-0.02, 0.02, 0.02, -0.002, 0.01, np.linalg.norm([0.01, 0.01, 0.01]), -0.002])
    got = sm.sdist(P, cutoff=0.05)
    np.testing.assert_allclose(got, want, atol=pda.SIGN_SPACING)
    assert sm.sdist(np.array([[1.0, 1.0, 1.0]]), cutoff=0.05)[0] == 0.05          # beyond the cutoff: the cutoff


def test_rod_frame_puts_the_rod_on_the_handle():
    """pose_dryer_arm.LeftArm.rod_frame: the wrist's y axis along the handle (ysign times its direction), a proper rotation,
    and the rod's point (x_a, 0, z_a) of the wrist frame on the handle's axis at `slide` from its centroid, whatever the
    roll; the roll turns the wrist about the handle's axis."""
    import pose_dryer_arm as pda
    h = json.load(open(os.path.join(ASSET, "dryer.json")))["handle"]
    mu, d = np.array(h["axis_point_m"]), np.array(h["axis_dir"])
    rod = (0.033, 0.108)
    for ysign in (+1, -1):
        for roll in (-40.0, 0.0, 25.0):
            for slide in (0.0, 0.035):
                R, p = pda.LeftArm.rod_frame(mu, d, rod, ysign, roll, slide)
                np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)
                assert np.linalg.det(R) == pytest.approx(1.0)
                np.testing.assert_allclose(R[:, 1], ysign * d, atol=1e-12)
                on_axis = p + R @ np.array([rod[0], 0.0, rod[1]])
                np.testing.assert_allclose(on_axis, mu + slide * d, atol=1e-12)
    R0, _ = pda.LeftArm.rod_frame(mu, d, rod, +1, 0.0, 0.0)
    R1, _ = pda.LeftArm.rod_frame(mu, d, rod, +1, 30.0, 0.0)
    rot = R1 @ R0.T                                                              # the roll: 30 deg about the handle's axis
    assert np.degrees(np.arccos((np.trace(rot) - 1) / 2)) == pytest.approx(30.0, abs=1e-9)
    np.testing.assert_allclose(rot @ d, d, atol=1e-12)
