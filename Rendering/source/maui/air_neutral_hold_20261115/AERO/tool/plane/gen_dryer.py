#!/usr/bin/env python
"""The dryer of the glide scene (S5 Task 1): a downloaded, licence-clear hair dryer mesh scaled and placed on the
air's dryer cylinder, written as the static collider the left hand holds, a viewer mesh and a sidecar record.

    uv run --project tool/plane python tool/plane/gen_dryer.py     # -> asset/aero/dryer.obj, dryer_kf.npy, dryer.json
    uv run --project tool/plane python tool/plane/gen_dryer.py --scale-factor 1.6 --mouth-at-outlet --tag rig
                                                                   # S8 Task 8a -> dryer_rig.obj, dryer_rig_kf.npy, dryer_rig.json

The model. "Hair Dryer" by CreativeTrio, Public Domain (CC0 1.0), <https://poly.pizza/m/B5nWfdzHzO> (low poly: 480
triangles), downloaded on 2026-10-08 as <https://static.poly.pizza/e406c510-e426-48d9-9e59-0f70f61445a1.glb> and kept
as asset/aero/dryer_polypizza.glb (the SHA-256 in dryer.json is checked). CC0 asks nothing of the user; the source,
author and licence are recorded anyway (dryer.json, asset/aero/README.md, the OBJ's header). The converter reads
the glTF with trimesh (the file's vertex data are stored 100 times small and its node scales them back by 100, which
makes a 0.167 x 0.058 x 0.177 m dryer: glTF's unit is the metre), welds the vertices the texture seams had split (980 -> 264, to 1e-7 m,
faces unchanged: the 38 edges left open are the nozzle's opening and the model's own seams) and drops the texture.

The placement. The model's barrel runs along its +z, the nozzle at +z, the handle toward +x and 17 degrees back from
the perpendicular (107 degrees from the nozzle direction; typical of a dryer). The scene's dryer is the air's cylinder
(gen_throw_motion.DRYER: centre (0.6, 1, 1), radius 0.02 m, length 0.15 m, axis +x, the outlet at x = 0.675 m, the
intake at 0.525 m). The mesh is rotated so that the nozzle points along +x and the handle hangs below (model z -> +x,
x -> -z, y -> +y, a rotation of 90 degrees about y), placed so that the barrel's axis is the cylinder's axis and the
barrel's axial middle is the cylinder's centre, and scaled UNIFORMLY (the handle keeps its proportions) by the scale
at which the largest error of the barrel's bounding box against the cylinder's, over its six faces, is the least:
the barrel is longer (0.177 m, nozzle included) and fatter (radius 0.029 m at its widest ring) than the cylinder
(0.15 m, radius 0.02 m), so the two errors are equalized, (L/2 + R) / (l/2 + r) = 0.8087 and 3.45 mm on every face
(the outlet 3.45 mm inside the cylinder's outlet plane, the nozzle's tip). The barrel is the part of the mesh within
BARREL_RADIAL_LIMIT_MODEL (0.0295 m, unscaled) of the barrel's axis: the handle's vertices beyond it do not count.
A test holds the faces to 5 mm.

The handle (dryer.json `handle`, for the left arm's IK: tool/plane/pose_dryer_arm.py). The vertices beyond
HANDLE_FROM_MODEL (0.035 m, unscaled, along the model's x) are the handle's: their principal axis is the handle's axis
(a line through their centroid), and the radius profile along it is the largest distance of the vertices in a
slab of 1 cm from the axis (the root, where the handle blends into the barrel's bulge, is the stout part: the grip is
the slim middle).

The scene reads dryer.obj as a static triangle collider (no `motion`), the viewer dryer_kf.npy as a mesh of one key.

The rig's dryer (S8 Task 8a; doc/aero-s8-jet-cross.md sec. 6, ruling R25 (b)): the owner asked for a larger dryer with the jet
unchanged. `--scale-factor 1.6 --mouth-at-outlet --tag rig` writes dryer_rig.obj, dryer_rig_kf.npy and dryer_rig.json: the same model
at 1.6 times the fit's scale (1.6 x 0.8087 = 1.294 of the model), the barrel's axis on the cylinder's axis as before, but placed by the
NOZZLE'S MOUTH (the tip ring, the barrel's farthest vertices along the nozzle direction) on the outlet plane x = 0.675 m, so that the
jet leaves the mouth; the barrel then reaches upstream to x = 0.675 - 1.294 x 0.177 = 0.446 m (the air's intake, x = 0.525, is inside
it) and is 7.5 cm across, the handle below as before, 1.6 times longer. The air's cylinder is not changed (the jet is the record's):
the mesh is a contact collider and the viewer's mesh, no solid of the air; the plan's 5 mm bound on the barrel's faces does not
apply to it (the barrel is meant to be larger: the sidecar records the face errors anyway), what is checked is the mouth on the
outlet plane, the axis on the cylinder's and the uniform scale. The sidecar records the rule, the scale (the fit's times the factor),
the placement and the handle's fit at the new size (the same rule, HANDLE_FROM_MODEL scaled). With no option every number and byte
of dryer.* is what it was.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import gen_throw_motion as gtm  # noqa: E402  (the air's dryer cylinder; numpy only at import)

ASSET = gtm.ASSET
SOURCE_GLB = os.path.join(ASSET, "dryer_polypizza.glb")
SOURCE = dict(
    title="Hair Dryer", author="CreativeTrio", author_url="https://poly.pizza/u/CreativeTrio",
    page_url="https://poly.pizza/m/B5nWfdzHzO",
    download_url="https://static.poly.pizza/e406c510-e426-48d9-9e59-0f70f61445a1.glb", retrieved="2026-10-08",
    licence="CC0 1.0 (Public Domain Dedication)", licence_url="https://creativecommons.org/publicdomain/zero/1.0/",
    file="dryer_polypizza.glb", sha256="f886eadb11ea5de74bc80931f9d8f4cc737b9a90fbf4577c9d10f8b87ff5ac9f",
    format="glTF 2.0 binary (FBX2glTF 0.9.7), one mesh 'hair_dryer', 480 triangles, 980 vertices (UV-split)",
    uploaded="2022-01-17 (poly.pizza)")

WELD = 1e-7                       # m: vertices closer than this are one (the texture seams' splits)
BARREL_AXIS_MODEL = (0.0, 0.029)  # the barrel's axis in the model: parallel to z through (x, y) = this (its y extent is
                                  # 0 .. 0.0579, its x extent -0.029 .. 0.029 at the widest ring)
BARREL_RADIAL_LIMIT_MODEL = 0.0295
HANDLE_FROM_MODEL = 0.035         # the vertices with model x beyond this are the handle's
# model -> rig directions: the nozzle (+z) along +x, the handle (+x) down, y kept: a rotation of 90 deg about y
R_MODEL_TO_RIG = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
FACE_TOLERANCE = 5e-3             # the plan's: the barrel's bounding box against the air cylinder's, per face


def load_model(path=SOURCE_GLB):
    """The glb's mesh in metres (the scene graph applied), the vertices welded, the degenerate and duplicate faces
    dropped: (V [n, 3], F [m, 3], the counts before)."""
    scene = trimesh.load(path, force="scene")
    mesh = scene.to_geometry() if hasattr(scene, "to_geometry") else scene.dump(concatenate=True)
    V, F = np.asarray(mesh.vertices, float), np.asarray(mesh.faces, np.int64)
    key = np.round(V / WELD).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = inv.reshape(-1)
    Fw = inv[F]
    ok = (Fw[:, 0] != Fw[:, 1]) & (Fw[:, 1] != Fw[:, 2]) & (Fw[:, 2] != Fw[:, 0])
    Fw = Fw[ok]
    _, keep = np.unique(np.sort(Fw, axis=1), axis=0, return_index=True)
    return V[first], Fw[np.sort(keep)], dict(vertices=len(V), faces=len(F))


def barrel_mask(V_model):
    """The model's vertices that belong to the barrel: within BARREL_RADIAL_LIMIT_MODEL of its axis."""
    r = np.hypot(V_model[:, 0] - BARREL_AXIS_MODEL[0], V_model[:, 1] - BARREL_AXIS_MODEL[1])
    return r <= BARREL_RADIAL_LIMIT_MODEL


def fit_scale(V_model, cyl=gtm.DRYER):
    """The uniform scale at which the barrel's bounding box matches the cylinder's with the same error on every
    face: the axial half length l/2 and the radius r of the barrel against L/2 and R of the cylinder, with
    L/2 - s l/2 = s r - R, i.e. s = (L/2 + R) / (l/2 + r). Returns (s, l, r, the barrel's axial middle in the model)."""
    B = V_model[barrel_mask(V_model)]
    z0, z1 = float(B[:, 2].min()), float(B[:, 2].max())
    r = max(float(np.abs(B[:, 0] - BARREL_AXIS_MODEL[0]).max()), float(np.abs(B[:, 1] - BARREL_AXIS_MODEL[1]).max()))
    L, R = float(cyl["length"]), float(cyl["radius"])
    return (0.5 * L + R) / (0.5 * (z1 - z0) + r), z1 - z0, r, 0.5 * (z0 + z1)


def place(V_model, scale, z_mid, cyl=gtm.DRYER, anchor=None):
    """The model's vertices in the rig: the barrel's axis on the cylinder's, its axial middle at the cylinder's centre. S8 Task 8a:
    `anchor` (a rig point) in place of the cylinder's centre puts the model's axis point (BARREL_AXIS_MODEL, z_mid) there instead (the
    rig's dryer: the nozzle's tip, z_mid = the barrel's farthest z, on the outlet plane)."""
    p = np.asarray(V_model, float) - np.array([BARREL_AXIS_MODEL[0], BARREL_AXIS_MODEL[1], z_mid])
    return scale * p @ R_MODEL_TO_RIG.T + (np.asarray(cyl["center"], float) if anchor is None else np.asarray(anchor, float))


def barrel_box(X, cyl=gtm.DRYER, limit_m=None):
    """The bounding box of the placed barrel: the vertices within `limit_m` of the cylinder's axis (default the model's
    limit scaled; pass the sidecar's `barrel.radial_limit_m`)."""
    c = np.asarray(cyl["center"], float)
    r = np.hypot(X[:, 1] - c[1], X[:, 2] - c[2])
    B = X[r <= limit_m]
    return B.min(0), B.max(0)


def box_errors(lo, hi, cyl=gtm.DRYER):
    """The six faces of the barrel's box against the cylinder's (x from c_x -+ L/2, y and z from c -+ R): the signed
    differences, positive when the barrel reaches beyond the cylinder, [x-, x+, y-, y+, z-, z+]."""
    c = np.asarray(cyl["center"], float)
    h, R = 0.5 * float(cyl["length"]), float(cyl["radius"])
    return np.array([c[0] - h - lo[0], hi[0] - (c[0] + h), c[1] - R - lo[1], hi[1] - (c[1] + R),
                     c[2] - R - lo[2], hi[2] - (c[2] + R)])


def fit_handle(X, scale):
    """The handle in the rig: its axis (a point and the unit direction away from the barrel), the span of the
    vertices along it, and the radius profile (the largest distance from the axis in slabs of 1 cm) from the vertices
    beyond HANDLE_FROM_MODEL (model x, before the placement: mapped through the placement's rotation, the handle's
    root is the vertices with rig z at least HANDLE_FROM_MODEL x scale below the barrel's axis)."""
    c = np.asarray(gtm.DRYER["center"], float)
    below = c[2] - X[:, 2]                       # the model's x, scaled: the depth under the barrel's axis
    H = X[below > HANDLE_FROM_MODEL * scale]
    mu = H.mean(0)
    _, sv, vt = np.linalg.svd(H - mu, full_matrices=False)
    d = vt[0] if vt[0][2] < 0 else -vt[0]        # downward
    t = (X - mu) @ d
    perp = np.linalg.norm((X - mu) - np.outer(t, d), axis=1)
    th = (H - mu) @ d
    stations = []
    lo = float(th.min())
    while lo < th.max():
        sel = (th >= lo) & (th < lo + 0.01)
        if sel.any():
            stations.append(dict(t_m=float(0.5 * (np.maximum(th[sel].min(), lo) + th[sel].max())),
                                 radius_m=float(np.linalg.norm((H[sel] - mu) - np.outer(th[sel], d), axis=1).max()),
                                 vertices=int(sel.sum())))
        lo += 0.01
    return dict(axis_point_m=[float(x) for x in mu], axis_dir=[float(x) for x in d],
                angle_from_nozzle_deg=float(np.degrees(np.arccos(np.clip(d @ np.array([1.0, 0.0, 0.0]), -1, 1)))),
                t_min_m=float(th.min()), t_max_m=float(th.max()), radius_profile=stations,
                rule="vertices more than %g m (unscaled model x: %.4f m scaled) below the barrel's axis; the axis is "
                     "their principal direction through their centroid; t is the distance along it from the "
                     "centroid; the radius is the largest distance from the axis of the vertices in each 1 cm slab"
                     % (HANDLE_FROM_MODEL, HANDLE_FROM_MODEL * scale))


def open_edges(F):
    _, cnt = np.unique(np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1), axis=0, return_counts=True)
    return int((cnt == 1).sum()), int((cnt > 2).sum())


def names_of(tag=None):
    """The three files' names: dryer.obj, dryer_kf.npy, dryer.json, or with a tag dryer_<tag>.obj, dryer_<tag>_kf.npy, dryer_<tag>.json."""
    stem = "dryer" if not tag else f"dryer_{tag}"
    return dict(obj=f"{stem}.obj", keyframes=f"{stem}_kf.npy", record=f"{stem}.json")


def build(source=SOURCE_GLB, scale_factor=1.0, mouth_at_outlet=False, tag=None, jet_shift=0.0):
    """Everything in memory: the placed mesh and the record. S8 Task 8a: `scale_factor` multiplies the fit's scale (1.0: the fit's,
    bit for bit); `mouth_at_outlet` places the nozzle's mouth on the outlet plane instead of the barrel's middle on the cylinder's
    centre; `tag` names the files (None: dryer.*); `jet_shift` (ruling R29 (a)) is the jet's cylinder translated along its axis, the
    mesh placed on the shifted cylinder. The default arguments build the committed dryer.* exactly."""
    with open(source, "rb") as f:
        sha = hashlib.sha256(f.read()).hexdigest()
    if sha != SOURCE["sha256"]:
        raise SystemExit(f"{source}: SHA-256 {sha} is not the download's {SOURCE['sha256']}")
    Vm, F, raw = load_model(source)
    scale_fit, l_model, r_model, z_mid = fit_scale(Vm)
    scale = scale_fit * scale_factor if scale_factor != 1.0 else scale_fit
    cyl = gtm.DRYER if not jet_shift else gtm.jet_cylinder(jet_shift)
    c = np.asarray(cyl["center"], float)
    outlet_x = float(c[0] + 0.5 * cyl["length"])
    if mouth_at_outlet:                           # the barrel's farthest model z (the nozzle's tip ring) lands on x = outlet_x
        z_tip = float(Vm[barrel_mask(Vm)][:, 2].max())
        X = place(Vm, scale, z_tip, cyl=cyl, anchor=(outlet_x, c[1], c[2]))
    else:
        X = place(Vm, scale, z_mid, cyl=cyl)
    limit = BARREL_RADIAL_LIMIT_MODEL * scale
    lo, hi = barrel_box(X, cyl=cyl, limit_m=limit)
    err = box_errors(lo, hi, cyl=cyl)
    Xf = X.astype(np.float32)                     # the OBJ's and the keys' values
    oe, nm = open_edges(F)
    files = names_of(tag)
    rec = dict(
        generator="tool/plane/gen_dryer.py", source=dict(SOURCE),
        conversion=dict(
            tool="trimesh %s (scene graph applied: metres), vertices welded to %g m, degenerate and duplicate faces "
                 "dropped, texture dropped" % (trimesh.__version__, WELD),
            vertices_before=raw["vertices"], vertices=int(len(X)), triangles=int(len(F)), open_edges=oe,
            nonmanifold_edges=nm, model_size_m=[float(x) for x in (np.ptp(Vm, axis=0))],
            model_frame="metres; the barrel's axis is parallel to z through (x, y) = (0, 0.029), the nozzle at +z, the "
                        "handle toward +x (107 degrees from the nozzle direction), the barrel's widest ring at z = "
                        "-0.0105 (radius 0.029)"),
        placement=dict(
            rule="rig = scale * R (model - (0, 0.029, z_mid)) + centre; the barrel's axis on the air cylinder's axis, "
                 "its axial middle at the cylinder's centre, the nozzle toward +x, the handle below",
            scale=float(scale), scale_rule="the uniform scale equalizing the barrel box's error on its six faces: "
                                           "(L/2 + R) / (l/2 + r), L, R the cylinder's length and radius, l, r the "
                                           "barrel's (unscaled)",
            rotation=R_MODEL_TO_RIG.tolist(), z_mid_model_m=float(z_mid), centre_m=[float(x) for x in c],
            barrel_axial_length_model_m=float(l_model), barrel_radius_model_m=float(r_model)),
        air_cylinder=dict(center_m=[float(x) for x in c], axis=[1.0, 0.0, 0.0], radius_m=float(cyl["radius"]),
                          length_m=float(cyl["length"]), outlet_x_m=float(c[0] + 0.5 * cyl["length"]),
                          intake_x_m=float(c[0] - 0.5 * cyl["length"])),
        barrel=dict(rule="the vertices within radial_limit_m of the cylinder's axis (the model's %g m, scaled)"
                         % BARREL_RADIAL_LIMIT_MODEL,
                    radial_limit_m=float(limit), bbox_min_m=[float(x) for x in lo], bbox_max_m=[float(x) for x in hi],
                    face_error_m=dict(zip(("x-", "x+", "y-", "y+", "z-", "z+"), [float(x) for x in err])),
                    face_error_note="the barrel's face minus the cylinder's, positive beyond it; the plan's bound is "
                                    "%g m per face" % FACE_TOLERANCE,
                    nozzle_tip_x_m=float(hi[0]), nozzle_tip_inside_outlet_m=float(c[0] + 0.5 * cyl["length"] - hi[0])),
        handle=fit_handle(X, scale),
        mesh=dict(obj=files["obj"], keyframes=files["keyframes"], dtype="float32", n_keys=1, n_vertices=int(len(X)),
                  n_triangles=int(len(F)), bbox_min_m=[float(x) for x in Xf.min(0)],
                  bbox_max_m=[float(x) for x in Xf.max(0)],
                  scene="a static triangle collider (no motion), thickness 0; the viewer's --extra-mesh "
                        "aero/%s:aero/%s:50 (one key, held)" % (files["obj"], files["keyframes"])))
    if jet_shift:                                 # R29 (a): the jet's cylinder translated along its axis; the mesh sits on it
        rec["air_cylinder"].update(
            jet_shift_m=float(jet_shift),
            note="the record's cylinder (gen_throw_motion.DRYER: the centre (0.6, 1, 1), the outlet x = 0.675) translated along its "
                 "axis by jet_shift_m (S8 Task 8a, ruling R29 (a): gen_throw_motion.jet_cylinder); the radius, the length, the axis, "
                 "the speed and the ramp unchanged; the mesh's mouth on this outlet")
    if scale_factor != 1.0 or mouth_at_outlet or tag:      # S8 Task 8a: the rig's dryer records its rule beside the fit's
        rec["placement"].update(
            scale_factor=float(scale_factor), fit_scale=float(scale_fit),
            scale_rule="the fit's scale (the uniform scale equalizing the barrel box's error on its six faces, (L/2 + R) / (l/2 + r): "
                       "fit_scale) times scale_factor (S8 Task 8a, ruling R25 (b): the dryer mesh at %g times its S5 scale, the jet "
                       "unchanged)" % scale_factor,
            anchor="mouth" if mouth_at_outlet else "centre",
            rule=("rig = scale * R (model - (0, 0.029, z_tip)) + (outlet_x, 1, 1): the barrel's axis on the air cylinder's axis, the "
                  "nozzle's mouth (the barrel's farthest vertices along the nozzle direction, z_tip in the model) on the outlet plane "
                  "x = outlet_x, so that the jet leaves the mouth and the barrel reaches upstream past the intake; the nozzle toward "
                  "+x, the handle below" if mouth_at_outlet else rec["placement"]["rule"]),
            z_tip_model_m=float(Vm[barrel_mask(Vm)][:, 2].max()), anchor_m=[outlet_x if mouth_at_outlet else float(c[0]), float(c[1]),
                                                                            float(c[2])],
            barrel_upstream_end_x_m=float(lo[0]), barrel_length_m=float(hi[0] - lo[0]),
            barrel_radius_m=float(0.5 * max(hi[1] - lo[1], hi[2] - lo[2])),
            axis_offset_m=[float(0.5 * (lo[1] + hi[1]) - c[1]), float(0.5 * (lo[2] + hi[2]) - c[2])],
            note="the air's cylinder (gen_throw_motion.DRYER: the jet) is not changed by this mesh: it is a contact collider and the "
                 "viewer's mesh, no solid of the air; the barrel's face errors against the cylinder are recorded, not bounded")
        rec["barrel"]["face_error_note"] = ("the barrel's face minus the cylinder's, positive beyond it; the plan's %g m bound is the "
                                            "fitted dryer's, not this one's (the barrel is meant to be larger than the cylinder)"
                                            % FACE_TOLERANCE)
        rec["tag"] = tag
    return Xf, F, rec


def write_obj(path, X, F, header):
    with open(path, "w", encoding="ascii", newline="\n") as o:
        for line in header:
            o.write(f"# {line}\n")
        for v in np.asarray(X, np.float32).tolist():
            o.write("v %r %r %r\n" % tuple(v))
        for f in np.asarray(F) + 1:
            o.write("f %d %d %d\n" % tuple(f))


def write(out_dir, X, F, rec):
    os.makedirs(out_dir, exist_ok=True)
    s = rec["source"]
    files = names_of(rec.get("tag"))
    which = ("the glide scene's dryer (S5 Task 1)" if not rec.get("tag") else
             "the rig scene's dryer at %g times the S5 scale, its mouth on the outlet plane (S8 Task 8a)"
             % rec["placement"]["scale_factor"])
    write_obj(os.path.join(out_dir, files["obj"]), X, F,
              ["%s, tool/plane/gen_dryer.py: '%s' by %s, %s (%s), scaled by %.4f and "
               "placed on the air's dryer cylinder" % (which, s["title"], s["author"], s["licence"], s["page_url"],
                                                       rec["placement"]["scale"]),
               "metres, the rig's frame, the nozzle toward +x; %d triangles; see %s" % (len(F), files["record"])])
    np.save(os.path.join(out_dir, files["keyframes"]), np.asarray(X, np.float32)[None])
    with open(os.path.join(out_dir, files["record"]), "w", encoding="ascii", newline="\n") as f:
        json.dump(rec, f, indent=1)
        f.write("\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default=SOURCE_GLB, help="the downloaded model (default asset/aero/dryer_polypizza.glb)")
    ap.add_argument("--out", default=ASSET, help="the output directory (default asset/aero)")
    ap.add_argument("--scale-factor", type=float, default=1.0,
                    help="S8 Task 8a: the mesh at this multiple of the fit's scale (default 1: the fit's, the committed dryer.*)")
    ap.add_argument("--mouth-at-outlet", action="store_true",
                    help="S8 Task 8a: place the nozzle's mouth on the outlet plane x = %g m instead of the barrel's middle on the "
                         "cylinder's centre" % (gtm.DRYER["center"][0] + 0.5 * gtm.DRYER["length"]))
    ap.add_argument("--tag", default=None, help="S8 Task 8a: the files' tag, dryer_TAG.obj, dryer_TAG_kf.npy, dryer_TAG.json (needed "
                                                 "with --scale-factor, --mouth-at-outlet or --jet-shift, so that dryer.* stays the fitted dryer)")
    ap.add_argument("--jet-shift", type=float, default=0.0,
                    help="S8 Task 8a (ruling R29 (a)): the jet's cylinder translated along its axis by this much, m (default 0: the "
                         "record's jet); the mesh sits on the shifted cylinder and the sidecar records the shift")
    a = ap.parse_args(argv)
    if (a.scale_factor != 1.0 or a.mouth_at_outlet or a.jet_shift) and not a.tag:
        ap.error("--scale-factor, --mouth-at-outlet and --jet-shift need --tag: dryer.obj, dryer_kf.npy and dryer.json are the fitted dryer's")
    if a.tag is not None and not re.fullmatch(r"[A-Za-z0-9_]+", a.tag):
        ap.error("--tag: letters, digits and underscores")
    if not (math.isfinite(a.scale_factor) and 0.1 <= a.scale_factor <= 10.0):
        ap.error("--scale-factor: a number between 0.1 and 10")
    if not (math.isfinite(a.jet_shift) and 0.0 <= a.jet_shift <= 2.0):
        ap.error("--jet-shift: metres, 0 to 2")
    X, F, rec = build(a.source, a.scale_factor, a.mouth_at_outlet, a.tag, a.jet_shift)
    files = names_of(a.tag)
    b, h = rec["barrel"], rec["handle"]
    worst = max(abs(v) for v in b["face_error_m"].values())
    if not a.tag:
        if worst > FACE_TOLERANCE:
            print(f"REFUSED (nothing written): the barrel's box is {1e3 * worst:.2f} mm off the air cylinder's on a face "
                  f"(the bound is {1e3 * FACE_TOLERANCE:.0f} mm)", file=sys.stderr)
            return 1
        fit = (f"the barrel's box is within {1e3 * worst:.2f} mm of the air cylinder's on every face (the nozzle's tip "
               f"{1e3 * b['nozzle_tip_inside_outlet_m']:.2f} mm inside the outlet plane)")
    else:                                          # the rig's dryer: the mouth on the outlet plane, the axis on the cylinder's
        p = rec["placement"]
        mouth_off = abs(float(b["nozzle_tip_x_m"]) - rec["air_cylinder"]["outlet_x_m"])
        axis_off = max(abs(v) for v in p["axis_offset_m"])
        if a.mouth_at_outlet and mouth_off > 1e-9:
            print(f"REFUSED (nothing written): the nozzle's mouth is {1e3 * mouth_off:.3f} mm off the outlet plane", file=sys.stderr)
            return 1
        if axis_off > 1e-3:
            print(f"REFUSED (nothing written): the barrel's axis is {1e3 * axis_off:.2f} mm off the cylinder's", file=sys.stderr)
            return 1
        fit = (f"the barrel {p['barrel_length_m']:.3f} m long (x {p['barrel_upstream_end_x_m']:.3f} to {b['nozzle_tip_x_m']:.3f} m), "
               f"radius {p['barrel_radius_m']:.4f} m, its axis {1e3 * axis_off:.2f} mm off the cylinder's, the mouth "
               f"{1e3 * mouth_off:.3f} mm off the outlet plane (the face errors against the cylinder up to {1e3 * worst:.1f} mm: "
               f"the mesh is larger than the jet by design)")
    write(a.out, X, F, rec)
    print(f"{len(X)} vertices, {len(F)} triangles (welded from {rec['conversion']['vertices_before']}); scale "
          f"{rec['placement']['scale']:.4f}; {fit}; the "
          f"handle's axis {h['angle_from_nozzle_deg']:.1f} deg from the nozzle direction, {h['t_max_m'] - h['t_min_m']:.3f} "
          f"m long; wrote {a.out}: {files['obj']}, {files['keyframes']}, {files['record']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
