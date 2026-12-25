#!/usr/bin/env python
"""The hand bake of the teaser (S4 §2): the throw motion (asset/aero/throw_motion.npz, tool/plane/gen_throw_motion.py)
baked into the keyframed files the scene and the viewer read.

    uv run --project tool/plane python tool/plane/bake_hand.py      # -> asset/aero/hand_right.obj, hand_right_kf.npy,
                                                                    #    plane_held_kf.npy, arm_right.obj,
                                                                    #    arm_right_kf.npy, hand_meta.json

numpy, scipy and trimesh only: the link transforms are the npz's, the link meshes the URDF's visuals (asset/aero/
robot), and the held strip's pose is gen_throw_motion's analytic pinch schedule (the IK is not solved again; the
bake refuses an npz whose pinch frame the schedule does not reproduce). Metres, seconds, the rig's frame (Z up; the
air's floor at z = 0.0625). The run is deterministic: a rerun writes the same bytes.

The collider. The hand's links (hand_flange, hand_wrist, the palm, the thumb and the four fingers: every link from
the flange out that has a mesh; not the arm) are decimated by vertex clustering per link (the hand demo's
bake_hand_shuffle.py: a link's vertices binned in cubic cells, each cell's vertices merged into their mean, the faces
that collapse dropped, coincident faces kept once with their sources' majority orientation) and merged into one
triangle mesh. The cell grows with the vertex's distance to the plane in the hold pose (BANDS): the grip is rigid in
the pinch frame while the plane is held, so that distance is the clearance the solver sees until t_r, and the pinch
region of the two elastomer pads keeps 0.75 mm cells. The winding is made consistent per connected piece (faces
flipped across the edges two faces share, a face that closes a non-orientable loop dropped; each piece turned to
agree with its source faces' outward normals).

Keyframes. The collider at the motion's 71 frames (50 Hz) and the last frame held to the end of the 2 s simulation:
101 keys, key j at t = j / 50, the scene's `substeps` 4 at simulation.dt 0.005 (ruling R9: the hand stays at 50 Hz).
The held strip (plane_a4.json's held_strip.vertices, which must be sorted and unique: the scene sorts and dedups a
dirichlet selection, src/geometry/mesh.cpp select_vertices, and plays the keys' columns in that order; the bake refuses
a record whose strip is not) at 200 Hz, key k at t = k / 200 (`substeps` 1; ruling R9): until t_r the strip's rest positions moved by the analytic pinch frame, x = R (x_plane - pinch_in_plane) +
p, so key 190 is the release state exactly; the keys past t_r continue it along release_v (ruling R10: the solver
interpolates linearly, so the strip leaves at t_r on the release position with the release velocity; the keys are
unused once the strip is free); 401 keys to 2 s, float64 (a rigid motion of the rest positions to 1e-15; float32
would round the coordinates by 6e-8 m). The arm (base .. link5) at ARM_CELL, 50 Hz, for the viewer only.

Clearances (S4 §2 and the controller's rulings), on what the solver sees: the collider interpolated linearly between
its 50 Hz keys, the strip between its 200 Hz keys; mesh distances exact below CUTOFF (vertex-triangle both ways,
edge-edge, edge-triangle crossings as 0). Refused, with nothing written and the time and the distance printed: the
collider within d_hat + 1 mm of the strip's faces (the keyed mid-surface less the paper's half thickness xi) at any
t <= t_r (sampled at CHECK_RATE), a collider vertex below the floor, an npz the schedule does not reproduce.
Reported: the collider to the whole plane (its rest mesh carried by the pinch frame) until t_r, and after t_r to the
plane falling freely from the release state (the shell-only throw: no air); the collider to the floor and to the
dryer's cylinder; the decimation's error at the fingertips.

The stage (S5 Task 1). The same run also bakes what the glide scene adds around the throw, when the left arm's pose
(asset/aero/dryer_arm_pose.npz, tool/plane/pose_dryer_arm.py) is there: the left hand as a STATIC collider (hand_left.obj
and its single key hand_left_kf.npy, vertex clustering at LEFT_HAND_CELL: nothing touches it and the paper is 14 cm away
at its nearest (S4's throw: 0.141 m, hand_meta.json left.clearance.plane_until_release), so no bands), the left arm for
the viewer (arm_left.obj, arm_left_kf.npy, one key), and the table
(table_top.obj: a 12-triangle box, x and y 0.3-1.7 m, 0.02 m thick, its top at the pedestal's top z, which is where the
right arm's base mesh ends and what the right arm's IK assumed; the four legs are drawn only, their boxes are
in the record). The record's `left` section carries the left arm's clearances, measured exactly on the baked meshes
(Proximity): from the dryer's mesh (asset/aero/dryer.obj), from the jet's axis downstream of the outlet (S4's 0.15 m,
gen_throw_motion.jet_axis_distance), from the right arm and hand over the whole throw (the 50 Hz keys interpolated, sampled
at 200 Hz, refused below RIGHT_KEEP_OUT = 0.1 m) and from the plane carried by the pinch frame until t_r; its `table`
section the table; `scene.static_colliders` the three static colliders (the left hand, the dryer, the table's top) that
gen_teaser_scene.py adds to the scenes. The right arm's files are the right bake's, unchanged by this.

The glide throw (S5 Task 3): `--throw glide` bakes throw_motion_glide.npz the same way into hand_right_glide.obj,
hand_right_glide_kf.npy, plane_held_glide_kf.npy, arm_right_glide.obj, arm_right_glide_kf.npy and hand_meta_glide.json
(OUT_GLIDE; its keys cover 2.4 s, the coupled glide scene's length, S4's 2.0 s). The throw is read from the motion
(gen_throw_motion.throw_of_motion) and must be the one asked for. The stage's files are S4's and are checked (check_left_files),
not rewritten; the left arm's clearances are measured again against the new right path (RIGHT_KEEP_OUT 0.1 m) and the record
gains a `glide` section (glide_record): the release speed from the strip's 200 Hz keys (within 10 % of the throw's) and the
thrust's peak acceleration from their second differences (at most the throw's bound, 25 m/s^2); the right hand and arm (the
baked collider and arm, their keys interpolated at RIGHT_PATH_RATE) at least RIGHT_DRYER_KEEP_OUT = 0.1 m from the dryer's mesh;
the carried plane at least PLANE_DRYER_MIN from it; the right arm and hand above the table's top; and the released plane's
ballistic flight (no air) at least FLIGHT_TABLE_MIN = 5 cm from the table's box. A refusal writes nothing.

The glide2 throw (S5 Task 4b): `--throw glide2` bakes throw_motion_glide2.npz (the release along the nose from 25 cm above the jet's
axis, the right arm's base on a block 0.15 m high) into the *_glide2 files and hand_meta_glide2.json (OUT_GLIDE2). The block stands
on the table under the right base: a closed box mesh (block_glide2.obj, BLOCK_SIDE = 0.2 m square, centred on the base, its top the
base mesh's underside, 0.15 m high), a STATIC collider like the table (`scene.static_colliders` gets it after the table) and a drawn
riser; the table's top is then the pedestal's top less the block's height (0.4063 m as before, which the left arm, the table file and
S4's bake assume), so the stage's files stay S4's and are checked. The record gains a `block` section and `glide` the right arm's and
hand's distances from the block's box and the released plane's from it (the table's, with the block under the base, are unchanged in
kind). A throw without a block (`Throw.block_h` 0) bakes as it did.

The glide3 throw (S5 Task 4c): `--throw glide3` bakes throw_motion_glide3.npz (the glide2 throw 0.5 m to the +y side of the jet's axis,
the right arm's base at (1.25, 1.12, 0.55) on the same kind of block) into the *_glide3 files, hand_meta_glide3.json and block_glide3.obj
(OUT_GLIDE3), by the same code: what changes are the measurements, because the right arm and hand now work on the left arm's side of the
stage (the left base stands at (0.45, 1.45, 0.4)), 0.5 m from the dryer: the record's `left.clearance.right_arm_path`, the `glide`
section's `right_arm_dryer`, `carried_plane_dryer`, the distances from the block and the table, and the flight over them.

The crossing throws (S8 Task 7a; doc/aero-s8-jet-cross.md sec. 5, ruling R18): `--throw cross_h100` .. `cross_h109` bake
throw_motion_cross_<tag>.npz (the glide3 throw's record at the crossing scan's hold H = (1, 0.65, z_H) turned by a heading of 20 deg about
H's vertical, the base at (1.506, 0.430, z_H - 0.60) with the yaw 110 on a block z_H - 1.00 high; none for h100) into the *_cross_<tag>
files (OUT_CROSS_*; the strip's keys are plane_held_cross_<tag>_STAGE_kf.npy, since plane_held_cross_<tag>_kf.npy is the hand-free scan's
file), hand_meta_cross_<tag>.json and block_cross_<tag>.obj, by the same code. What the heading changes: the pinch frame at home is turned
by it, so the record's plane_pose_from_pinch.t0_rotation_deg and scene.plane_body.rotation are [0, 0, 20] (the scene's Euler XYZ, R_z)
and the translation is home - R_z c; the strip's keys are the turned schedule's, and THE PROOF THAT THE STAGED THROW IS THE MEASURED ONE
is in the record (strip.hand_free): the first 231 keys equal the committed hand-free keys to 1e-12 m (OUT_CROSS_*['hand_free_kf'];
refused otherwise). The base turned by the yaw has a footprint of 0.206 x 0.129 m across the axes, more than the 0.2 m square block of
S5 Task 4b holds: the block is then the smallest whole-centimetre square that holds the footprint (0.21 m; block_side, the record's
block.side_m and block.side_note), still centred on the base and on the table (its -y edge 2 cm inside the table's). The glide bakes'
blocks are 0.2 m as they were.

Outputs (asset/aero/; hand_meta.json's `scene` holds the entries Task 4 writes):
  hand_right.obj      the collider at t = 0 (its vertices are key 0's float32 values exactly)
  hand_right_kf.npy   float32 [101, n, 3]
  plane_held_kf.npy   float64 [401, n_strip, 3]
  arm_right.obj, arm_right_kf.npy   the arm, float32 [101, n_arm, 3] (viewer only)
  hand_meta.json      rates, keys, phases, t_r, the base and the pedestal, the plane's pose from the pinch frame, the
                      per-link vertex ranges, the decimation, the clearances (metres; with their time and frame), and
                      the stage's `left`, `table` and `scene.static_colliders`
  hand_left.obj, hand_left_kf.npy, arm_left.obj, arm_left_kf.npy, table_top.obj   the stage (S5 Task 1; see above)
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import breadth_first_order, connected_components
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import gen_throw_motion as gtm  # noqa: E402  (the schedule, the plane, closest_on_triangles; numpy only at import)

ASSET = gtm.ASSET
MOTION = os.path.join(ASSET, "throw_motion.npz")
PLANE = os.path.join(ASSET, "plane_a4.json")
URDF = os.path.join(ASSET, "robot", "yam_sharpa_right.urdf")

# What a bake writes and where its inputs are, per throw (gen_throw_motion.THROWS): S4's, and S5 Task 3's glide throw, whose files
# carry a "_glide" so that S4's stay. `sim_end`: the keys cover the run (the glide's coupled scene runs 2.4 s).
OUT_S4 = dict(throw="s4", motion="throw_motion.npz", hand_obj="hand_right.obj", hand_kf="hand_right_kf.npy",
              strip_kf="plane_held_kf.npy", arm_obj="arm_right.obj", arm_kf="arm_right_kf.npy", meta="hand_meta.json",
              sim_end=2.0)
OUT_GLIDE = dict(throw="glide", motion="throw_motion_glide.npz", hand_obj="hand_right_glide.obj",
                 hand_kf="hand_right_glide_kf.npy", strip_kf="plane_held_glide_kf.npy", arm_obj="arm_right_glide.obj",
                 arm_kf="arm_right_glide_kf.npy", meta="hand_meta_glide.json", sim_end=2.4)
OUT_GLIDE2 = dict(throw="glide2", motion="throw_motion_glide2.npz", hand_obj="hand_right_glide2.obj",
                  hand_kf="hand_right_glide2_kf.npy", strip_kf="plane_held_glide2_kf.npy", arm_obj="arm_right_glide2.obj",
                  arm_kf="arm_right_glide2_kf.npy", meta="hand_meta_glide2.json", sim_end=2.4, block_obj="block_glide2.obj",
                  block_task="S5 Task 4b")
OUT_GLIDE3 = dict(throw="glide3", motion="throw_motion_glide3.npz", hand_obj="hand_right_glide3.obj",
                  hand_kf="hand_right_glide3_kf.npy", strip_kf="plane_held_glide3_kf.npy", arm_obj="arm_right_glide3.obj",
                  arm_kf="arm_right_glide3_kf.npy", meta="hand_meta_glide3.json", sim_end=2.4, block_obj="block_glide3.obj",
                  block_task="S5 Task 4c")


def _out_cross(tag, block):
    """S8 Task 7a: the files of the crossing throw cross_<tag>'s bake (OUT_GLIDE3's form; the strip's keys carry _stage_ because
    plane_held_cross_<tag>_kf.npy is the hand-free scan's file, which the record's strip.hand_free proves the staged keys equal)."""
    out = dict(throw=f"cross_{tag}", motion=f"throw_motion_cross_{tag}.npz", hand_obj=f"hand_right_cross_{tag}.obj",
               hand_kf=f"hand_right_cross_{tag}_kf.npy", strip_kf=f"plane_held_cross_{tag}_stage_kf.npy",
               arm_obj=f"arm_right_cross_{tag}.obj", arm_kf=f"arm_right_cross_{tag}_kf.npy", meta=f"hand_meta_cross_{tag}.json",
               sim_end=2.4, hand_free_kf=f"plane_held_cross_{tag}_kf.npy")
    if block:
        out.update(block_obj=f"block_cross_{tag}.obj", block_task="S8 Task 7a")
    return out


OUT_CROSS_H100 = _out_cross("h100", block=False)          # z_H 1.00: the base on the table, no block
OUT_CROSS_H103 = _out_cross("h103", block=True)
OUT_CROSS_H106 = _out_cross("h106", block=True)
OUT_CROSS_H109 = _out_cross("h109", block=True)

# S8 Task 8a (doc/aero-s8-jet-cross.md sec. 6, rulings R25-R27): the rig's bakes. The stage is new (STAGE_RIG: the left arm's pose
# holding the x1.6 dryer from the rig's base, dryer_arm_pose_rig.npz; the left hand and arm baked as hand_left_rig.* and arm_left_rig.*;
# the dryer dryer_rig.obj; the table's footprint the rig's, table_top_rig.obj; written by every rig bake, the same bytes), the right
# arm's files *_rig_<tag>, the strip's keys plane_held_rig_<tag>_stage_kf.npy, and THE PROOF of R27: the first 231 keys equal the
# committed hand-free plane_held_cross_h100_kf.npy shifted by hand_free_dz in z (0 for h100, -0.03 for h097, -0.07 for h093) to 1e-12 m.
STAGE_S4 = dict(pose="dryer_arm_pose.npz", dryer_obj="dryer.obj", dryer_kf="dryer_kf.npy", hand_obj="hand_left.obj",
                hand_kf="hand_left_kf.npy", arm_obj="arm_left.obj", arm_kf="arm_left_kf.npy", table_obj="table_top.obj",
                table_x=(0.3, 1.7), table_y=(0.3, 1.7), task="S5 Task 1", write_with_s4_only=True, plate_h=0.0, left_block_h=0.0)
RIG_TABLE_X, RIG_TABLE_Y = (0.3, 1.7), (0.2, 1.7)      # m: the rig's table footprint (R26, R29 (g): axis-aligned, both bases on it with
                                                       # 0.10 m to spare near its low-y edge, the top's height unchanged): the thrower's
                                                       # base at (1.50, 0.40) turned by the yaw 45 (R31) spans y 0.3087-0.4913 and x to
                                                       # 1.5913, the dryer's arm's at (1.1228, 0.7772) y to 0.8685 and x from 1.0315, so
                                                       # the low-y edge moves from the committed 0.3 to 0.2 (0.109 m spare) and the other
                                                       # edges stay (0.109 m spare at x = 1.7); the R30 rule's pick (1.48, 0.37) would
                                                       # have needed 0.17
STAGE_RIG = dict(pose="dryer_arm_pose_rig.npz", dryer_obj="dryer_rig.obj", dryer_kf="dryer_rig_kf.npy", hand_obj="hand_left_rig.obj",
                 hand_kf="hand_left_rig_kf.npy", arm_obj="arm_left_rig.obj", arm_kf="arm_left_rig_kf.npy", table_obj="table_top_rig.obj",
                 table_x=RIG_TABLE_X, table_y=RIG_TABLE_Y, task="S8 Task 8a", write_with_s4_only=False,
                 plate_h=gtm.RIG_PLATE_H, plate_obj="plate_rig.obj",                      # R30 family 2: a common plate under both bases
                 left_block_h=gtm.RIG_LEFT_BLOCK_H, left_block_obj="block_left_rig.obj",   # R30 family 3: a block under the dryer's arm's base
                 bench=True,                                                              # R32 (d): the bench's top turned to the base line, its edge at the base plates' back edges
                 plume_edge="plume_edge_rig.json")                                        # R32 (b): the left arm's keep-out, the plume's edge + 0.05
RIG_HAND_FREE = {"h093": ("plane_held_cross_h100_kf.npy", -0.07), "h097": ("plane_held_cross_h100_kf.npy", -0.03),
                 "h100": ("plane_held_cross_h100_kf.npy", 0.0), "h106": ("plane_held_cross_h106_kf.npy", 0.0)}
# the proof's reference per depth (R27; h106 R29 (e)): the scan's key file and the z shift of the rig hold against it


def _out_rig(tag, block):
    """S8 Task 8a: the files of the rig throw rig_<tag>'s bake (OUT_CROSS's form with the rig's stage)."""
    out = dict(throw=f"rig_{tag}", motion=f"throw_motion_rig_{tag}.npz", hand_obj=f"hand_right_rig_{tag}.obj",
               hand_kf=f"hand_right_rig_{tag}_kf.npy", strip_kf=f"plane_held_rig_{tag}_stage_kf.npy",
               arm_obj=f"arm_right_rig_{tag}.obj", arm_kf=f"arm_right_rig_{tag}_kf.npy", meta=f"hand_meta_rig_{tag}.json",
               sim_end=2.4, hand_free_kf=RIG_HAND_FREE[tag][0], hand_free_dz=RIG_HAND_FREE[tag][1], task="S8 Task 8a",
               stage=STAGE_RIG)
    if block:
        out.update(block_obj=f"block_rig_{tag}.obj", block_task="S8 Task 8a")
    return out


OUT_RIG_H093 = _out_rig("h093", block=bool(gtm.RIG_BLOCK_H_OF["h093"]))   # the block per depth from the constants (R31: h106's alone)
OUT_RIG_H097 = _out_rig("h097", block=bool(gtm.RIG_BLOCK_H_OF["h097"]))
OUT_RIG_H100 = _out_rig("h100", block=bool(gtm.RIG_BLOCK_H_OF["h100"]))
OUT_RIG_H106 = _out_rig("h106", block=bool(gtm.RIG_BLOCK_H_OF["h106"]))               # z_H 1.06: the thrower's base on a 0.06 m block (R29 (e); the cross throws' way)
OUTS = {"s4": OUT_S4, "glide": OUT_GLIDE, "glide2": OUT_GLIDE2, "glide3": OUT_GLIDE3,
        "cross_h100": OUT_CROSS_H100, "cross_h103": OUT_CROSS_H103, "cross_h106": OUT_CROSS_H106, "cross_h109": OUT_CROSS_H109,
        "rig_h093": OUT_RIG_H093, "rig_h097": OUT_RIG_H097, "rig_h100": OUT_RIG_H100, "rig_h106": OUT_RIG_H106}
HAND_FREE_TOL = 1e-12              # m: the staged strip keys against the hand-free scan's (R18's proof)

SIM_DT = 0.005                     # the teaser's simulation.dt (S4 §3)
SIM_END = 2.0                      # its 400 frames
HAND_SUBSTEPS = 4                  # the collider's keys: 50 Hz (the motion's rate, checked)
STRIP_SUBSTEPS = 1                 # the strip's keys: 200 Hz (ruling R9)
CHECK_RATE = 400.0                 # Hz: the strip clearance until t_r (the strip's keys and the midpoints between)
PLANE_RATE = 200.0                 # Hz: the plane clearance until t_r (and from t_r + FALL_FINE after it)
FALL_FINE = 0.05                   # s after t_r sampled at CHECK_RATE
CLEAR_MIN = gtm.CLEAR_FACE_MIN     # d_hat + 1 mm, from the strip's faces, until t_r
CUTOFF = 0.01                      # m: distances are exact below this, reported as >= CUTOFF above it
BANDS = ((0.003, 0.00075), (0.008, 0.002), (0.020, 0.005), (np.inf, 0.009))   # (distance to the plane <, cell)
ARM_CELL = 0.012
HAND_FROM = "right_hand_flange"
ARM = ("right_base", "right_link1", "right_link2", "right_link3", "right_link4", "right_link5")
TIPS = ("right_thumb_DP", "right_thumb_elastomer", "right_index_DP", "right_index_elastomer")
DRYER_SAMPLE = 0.001               # m: the collider's faces sampled this finely for the distance to the dryer

# ---- the stage (S5 Task 1)
LEFT_URDF = os.path.join(ASSET, "robot", "yam_sharpa_left.urdf")
LEFT_POSE = os.path.join(ASSET, "dryer_arm_pose.npz")
DRYER_OBJ = os.path.join(ASSET, "dryer.obj")
LEFT_HAND_FROM = "left_hand_flange"
LEFT_ARM = ("left_base", "left_link1", "left_link2", "left_link3", "left_link4", "left_link5")
LEFT_HAND_CELL = 0.006             # m: the left hand's clustering cell (a static collider that nothing touches: 7,000 triangles)
TABLE_X, TABLE_Y = (0.3, 1.7), (0.3, 1.7)       # m: the plan's Global Constraints
TABLE_THICKNESS = 0.02             # m
TABLE_LEG, TABLE_LEG_INSET = 0.04, 0.03         # m: the four legs' side and their inset from the top's corners (drawn only)
# S8 Task 8d (ruling R32 (d), as the owner amended it): the rig's table is the hand demo's bench top (tool/robot/robot_scene.py: 1.27 x
# 0.762 m) turned to the base line, the arms attached at its EDGE: the top 1.27 m along the line, centred on the pair, and 0.762 m across
# it in the arms' facing direction from its near edge, which is the line through the back edges of the two base plates (the 0.129 m
# plate under each arm - the ruling assumed a 0.129 m square; the base link's visual mesh is 0.200 m along the line by 0.070 m along the
# facing, so its back edge is 0.035 m behind the centre - its half-width taken from that mesh, both arms'); no rail plate: both bases
# stand on the top at the bases' level as before (the base mesh's underside, the pedestal's top), 0.02 m thick; the legs 0.04 m square,
# inset 0.03 m at the turned corners, from the floor to the top's underside (drawn only, axis-aligned); the back edges coincide with the
# table's edge within BENCH_EDGE_TOL, recorded
BENCH_TOP_ALONG, BENCH_TOP_ACROSS = 1.27, 0.762
BENCH_EDGE_TOL = 0.001
BENCH_BLOCK_ALONG, BENCH_BLOCK_ACROSS = 0.2, 0.2   # m: rig_h106's block on the bench, turned to the facing, its back face flush with the table's edge
PLUME_MARGIN = 0.05                # m: R32 (b): the left arm keeps the plume's measured edge plus this from the jet's axis
BLOCK_SIDE = 0.20                  # m: the block under the right arm's base (S5 Task 4b), square, centred on the base; the base mesh's
                                   # footprint (0.2 x 0.07 m) lies in its top, flush with it at the base's two x ends
BASE_ON_BLOCK_TOL = 1e-6           # m: the base mesh's footprint inside the block's top to this (the mesh is float32: 5e-8 m)
BLOCK_STEP = 0.01                  # m: a block wider than BLOCK_SIDE (a base turned by its yaw, S8 Task 7a) grows by whole centimetres
STATIC_FRICTION = 0.5              # the static colliders' friction (the hand's)
JET_KEEP_OUT = gtm.JET_KEEP_OUT    # 0.15 m: the left arm from the jet's axis downstream of the outlet (S4's rule)
RIGHT_KEEP_OUT = 0.10              # m: the left arm from the right arm's and hand's swept path
PLANE_LEFT_MIN_RIG = 0.05          # m: the carried plane from the left hand and arm before the release in the rig stage (S8 Task 8d, ruling R33:
                                   # the shell-only run's exact contact check is the proof that the plane never touches the left hand; S5's and
                                   # phase 2's 0.10 m was a plausibility margin the natural grasp's higher hand no longer leaves at h093 / h097)
RIGHT_PATH_RATE = 200.0            # Hz: the right arm's keys interpolated for the clearance
DRYER_CUTOFF = 0.05                # m: distances to the dryer are exact below this
LEFT_CUTOFF = 0.15                 # m: ... to the right arm and the plane (a clearance above it is only "at least this";
                                   # the nearest vertex pair, an upper bound, is recorded beside it)


# ------------------------------------------------------------------------------------------------ the robot
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def load_visuals(urdf=URDF):
    """Per link, its visual meshes in the link frame, metres: (V [n, 3], F [m, 3]), a link's visuals stacked."""
    out = {}
    for link in ET.parse(urdf).getroot().iter("link"):
        Vs, Fs, n = [], [], 0
        for vis in link.findall("visual"):
            g = vis.find("geometry/mesh")
            if g is None:
                continue
            mesh = trimesh.load(os.path.join(os.path.dirname(urdf), g.get("filename")), force="mesh")
            o = vis.find("origin")
            R = rpy_matrix(*[float(v) for v in ((o.get("rpy") if o is not None else None) or "0 0 0").split()])
            p = np.array([float(v) for v in ((o.get("xyz") if o is not None else None) or "0 0 0").split()])
            s = np.array([float(v) for v in (g.get("scale") or "1 1 1").split()])
            Vs.append((np.asarray(mesh.vertices, float) * s) @ R.T + p)
            Fs.append(np.asarray(mesh.faces, np.int64) + n)
            n += len(mesh.vertices)
        if Vs:
            out[link.get("name")] = (np.vstack(Vs), np.vstack(Fs))
    return out


def load_plane(path=PLANE):
    """The plane's rest mesh (metres, its own frame) and its record; the OBJ is relative to the JSON's directory."""
    with open(path) as f:
        rec = json.load(f)
    V, F = [], []
    with open(os.path.join(os.path.dirname(os.path.abspath(path)), rec["obj"])) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64), rec


def load_motion(path=MOTION):
    with np.load(path) as z:
        m = {k: z[k] for k in z.files}
    m["link_names"] = [str(n) for n in m["link_names"]]
    return m


def hand_links(motion, visuals):
    names = motion["link_names"]
    return [n for n in names[names.index(HAND_FROM):] if n in visuals]


# ------------------------------------------------------------------------------------------- decimation
def face_vectors(V, F):
    """The faces' area vectors (area x unit normal, by the corners' order)."""
    return 0.5 * np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])


def edges_of(F):
    return np.unique(np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1), axis=0)


def cluster(V, F, cell):
    """Vertex clustering with a cell size per vertex (vertices of different sizes never merge): each cell's vertices
    replaced by their mean, the faces with two corners in one cell dropped, coincident faces kept once, oriented as
    the area-weighted majority of their sources. Returns the vertices, the faces, each face's reference normal (the
    sum of its sources' area vectors: outward where the sources are) and each vertex's cell size."""
    cell = np.broadcast_to(np.asarray(cell, float), (len(V),))
    _, level = np.unique(cell, return_inverse=True)
    key = np.column_stack([level.reshape(-1), np.floor(V / cell[:, None]).astype(np.int64)])
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    W = np.zeros((len(cnt), 3))
    np.add.at(W, inv, V)
    W /= cnt[:, None]
    size = np.zeros(len(cnt))
    size[inv] = cell
    G = inv[F]
    n0 = face_vectors(V, F)
    ok = (G[:, 0] != G[:, 1]) & (G[:, 1] != G[:, 2]) & (G[:, 2] != G[:, 0])
    G, n0 = G[ok], n0[ok]
    r = np.argmin(G, axis=1)
    Gr = np.take_along_axis(G, (r[:, None] + np.arange(3)) % 3, axis=1)
    even = Gr[:, 1] < Gr[:, 2]                         # the face runs as its sorted corners do
    S = np.sort(G, axis=1)
    _, first, grp = np.unique(S, axis=0, return_index=True, return_inverse=True)
    grp = grp.reshape(-1)
    area = np.linalg.norm(n0, axis=1)
    vote = np.zeros(len(first))
    np.add.at(vote, grp, np.where(even, area, -area))
    ref = np.zeros((len(first), 3))
    np.add.at(ref, grp, n0)
    Fo = S[first]
    Fo[vote < 0] = Fo[vote < 0][:, ::-1]
    order = np.argsort(first)                          # the sources' order
    Fo, ref = Fo[order], ref[order]
    used = np.unique(Fo)
    remap = np.full(len(W), -1, np.int64)
    remap[used] = np.arange(len(used))
    return W[used], remap[Fo], ref, size[used]


def orient(V, F, ref):
    """A consistent winding: breadth first through the edges shared by exactly two faces, each face flipped so that
    such an edge runs opposite ways in its two faces; a face that closes a non-orientable loop (the smaller of a
    conflicting pair) is dropped and the pass repeats. Each connected piece is then turned to agree, area-weighted,
    with the reference normals. Returns (faces, number dropped)."""
    dropped = 0
    while True:
        nf = len(F)
        if nf == 0:
            return F, dropped
        e = F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
        fid = np.repeat(np.arange(nf), 3)
        _, inv, cnt = np.unique(np.sort(e, axis=1), axis=0, return_inverse=True, return_counts=True)
        inv = inv.reshape(-1)
        two = np.flatnonzero(cnt[inv] == 2)
        two = two[np.argsort(inv[two], kind="stable")]
        a, b = fid[two[0::2]], fid[two[1::2]]
        rel = np.where(np.all(e[two[0::2]] == e[two[1::2]], axis=1), -1, 1)   # the same way round: one flips
        A = coo_matrix((np.r_[rel, rel].astype(float), (np.r_[a, b], np.r_[b, a])), shape=(nf, nf)).tocsr()
        ncomp, lab = connected_components(A, directed=False)
        s = np.zeros(nf, np.int64)
        for c in range(ncomp):
            seed = int(np.argmax(lab == c))
            order, pred = breadth_first_order(A, seed, directed=False, return_predecessors=True)
            s[seed] = 1
            for f in order[1:]:
                s[f] = s[pred[f]] * int(A[pred[f], f])
        bad = s[a] * s[b] != rel
        if not bad.any():
            break
        area = np.linalg.norm(face_vectors(V, F), axis=1)
        kill = np.unique(np.where(area[a[bad]] <= area[b[bad]], a[bad], b[bad]))
        keep = np.ones(nf, bool)
        keep[kill] = False
        F, ref, dropped = F[keep], ref[keep], dropped + len(kill)
    F = np.where(s[:, None] < 0, F[:, ::-1], F)
    agree = np.einsum("ij,ij->i", face_vectors(V, F), ref)
    for c in range(ncomp):
        m = lab == c
        if agree[m].sum() < 0:
            F[m] = F[m][:, ::-1]
    return F, dropped


def decimate(V, F, cell):
    """cluster + orient; returns (vertices, faces, cell size per vertex, faces dropped by the orientation)."""
    W, G, ref, size = cluster(V, F, cell)
    G, dropped = orient(W, G, ref)
    used = np.unique(G)
    remap = np.full(len(W), -1, np.int64)
    remap[used] = np.arange(len(used))
    return W[used], remap[G], size[used], dropped


def open_edges(F):
    _, cnt = np.unique(np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1), axis=0, return_counts=True)
    return int((cnt == 1).sum()), int((cnt > 2).sum())


def to_plane(X, R, p, c):
    """World points into the plane's rest frame, the plane carried by the pinch frame (R, p); c = pinch_in_plane."""
    return (X - p) @ R + c


def band_cells(V, link, motion, f_hold, plane_md):
    """The cell size of each vertex of a hand link from its distance to the plane in the hold pose."""
    k = motion["link_names"].index(link)
    X = V @ motion["link_R"][f_hold, k].T + motion["link_p"][f_hold, k]
    d = plane_md.min_dist(to_plane(X, motion["pinch_R"][f_hold], motion["pinch_p"][f_hold], motion["pinch_in_plane_m"]),
                          BANDS[-2][0])
    cell = np.full(len(V), BANDS[-1][1])
    for lim, c in BANDS[-2::-1]:
        cell[d < lim] = c
    return cell


def build_mesh(motion, visuals, links, cell_of):
    """The links decimated and merged: local vertices, faces, the owner link (the npz's index) of each vertex, each
    vertex's cell, and per link its vertex and face ranges and counts."""
    Vs, Fs, own, cells, rec = [], [], [], [], {}
    nv = nf = 0
    for name in links:
        V, F = visuals[name]
        Vd, Fd, size, dropped = decimate(V, F, cell_of(name, V))
        Vs.append(Vd)
        Fs.append(Fd + nv)
        own.append(np.full(len(Vd), motion["link_names"].index(name)))
        cells.append(size)
        oe, nm = open_edges(Fd)
        rec[name] = dict(vertices=[nv, nv + len(Vd)], faces=[nf, nf + len(Fd)], source_vertices=int(len(V)),
                         source_faces=int(len(F)), cells_m=sorted(set(float(c) for c in size)),
                         dropped_by_orientation=int(dropped), open_edges=oe, nonmanifold_edges=nm)
        nv += len(Vd)
        nf += len(Fd)
    return np.vstack(Vs), np.vstack(Fs), np.concatenate(own), np.concatenate(cells), rec


# ------------------------------------------------------------------------------------------------ keys
def pose_keys(Vloc, owner, R, p, n_keys):
    """[n_keys, n, 3]: the vertices carried by their links at the motion's frames, the last frame held."""
    nf = len(R)
    K = np.empty((n_keys, len(Vloc), 3))
    for f in range(min(nf, n_keys)):
        K[f] = np.einsum("nij,nj->ni", R[f, owner], Vloc) + p[f, owner]
    K[nf:] = K[nf - 1]
    return K


def strip_keys(sched, X_rest, c, t_r, n_keys, dt_kf):
    """The held strip's keys: the rest positions moved by the analytic pinch frame until t_r, by the release state
    carried along release_v after it (ruling R10)."""
    R_r, p_r, v_r, _ = sched.carry(t_r)
    K = np.empty((n_keys, len(X_rest), 3))
    for k in range(n_keys):
        t = k * dt_kf
        R, p = sched.carry(t)[:2] if t <= t_r else (R_r, p_r + v_r * (t - t_r))
        K[k] = (X_rest - c) @ R.T + p
    return K


def at(K, dt_kf, t):
    """The keys at time t as the scene plays them: the fractional key t / dt_kf, linear between keys, the last held."""
    u = t / dt_kf
    if u >= len(K) - 1:
        return K[-1]
    if not u > 0.0:
        return K[0]
    k = int(np.floor(u))
    w = u - k
    return K[k] if w == 0.0 else K[k] + (K[k + 1] - K[k]) * w


# ------------------------------------------------------------------------------------------- distances
def segment_distance(P1, Q1, P2, Q2):
    """Distances between the segments P1Q1 and P2Q2, row by row (Ericson, Real-Time Collision Detection 5.1.9; the
    segments have non-zero length)."""
    d1, d2, r = Q1 - P1, Q2 - P2, P1 - P2
    a, e = np.einsum("ij,ij->i", d1, d1), np.einsum("ij,ij->i", d2, d2)
    b, c, f = np.einsum("ij,ij->i", d1, d2), np.einsum("ij,ij->i", d1, r), np.einsum("ij,ij->i", d2, r)
    den = a * e - b * b
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(den > 1e-12 * a * e, np.clip((b * f - c * e) / den, 0.0, 1.0), 0.0)
        t = (b * s + f) / e
        s = np.where(t < 0.0, np.clip(-c / a, 0.0, 1.0), np.where(t > 1.0, np.clip((b - c) / a, 0.0, 1.0), s))
    t = np.clip(t, 0.0, 1.0)
    return np.linalg.norm(P1 + s[:, None] * d1 - P2 - t[:, None] * d2, axis=1)


def segment_crosses_triangle(P, Q, A, B, C):
    """Whether each segment PQ meets the triangle ABC (Moller-Trumbore; a segment in the triangle's plane does not
    count: its distance is measured edge to edge and vertex to triangle)."""
    d, e1, e2 = Q - P, B - A, C - A
    h = np.cross(d, e2)
    a = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(a) > 1e-14 * np.linalg.norm(d, axis=1) * np.linalg.norm(e1, axis=1) * np.linalg.norm(e2, axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        g = 1.0 / a
        s = P - A
        u = g * np.einsum("ij,ij->i", s, h)
        q = np.cross(s, e1)
        v = g * np.einsum("ij,ij->i", d, q)
        t = g * np.einsum("ij,ij->i", e2, q)
        return ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)     # NaN (a degenerate pair): False


def _pairs(tree, X, r):
    """(i, j): the points X[i] and the tree's points j within r[i] of each other."""
    if len(X) == 0:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    lists = tree.query_ball_point(X, r)
    n = np.fromiter(map(len, lists), np.int64, len(lists))
    return np.repeat(np.arange(len(X)), n), np.fromiter(itertools.chain.from_iterable(lists), np.int64, int(n.sum()))


class Proximity:
    """Exact distances from moving triangle meshes to a fixed one (X [n, 3], F [m, 3]; its vertices, triangle
    centroids and edge midpoints in k-d trees), below a cutoff: vertices to triangles both ways, edges to edges, and
    an edge through a triangle either way as 0 - the closest pair of two triangle meshes is one of these. Each moving
    primitive is looked up with its own size; the cutoff drops to the nearest vertex pair (an upper bound)."""

    def __init__(self, X, F):
        self.X, self.F = np.asarray(X, float), np.asarray(F)
        self.E = edges_of(self.F)
        self.T, self.S = self.X[self.F], self.X[self.E]
        tc, sm = self.T.mean(1), self.S.mean(1)
        self.tr = float(np.linalg.norm(self.T - tc[:, None], axis=2).max())       # the largest triangle radius
        self.sh = float(0.5 * np.linalg.norm(self.S[:, 1] - self.S[:, 0], axis=1).max())   # the longest half edge
        self.vtree, self.ttree, self.stree = cKDTree(self.X), cKDTree(tc), cKDTree(sm)

    def distance(self, Y, G, E=None, cutoff=CUTOFF):
        """The distance from the mesh (Y, G; its edges E) when below cutoff, else cutoff. Returns (d, kind, i, j):
        'vf' vertex i of the moving mesh to face j of this one, 'fv' face i to vertex j, 'ee' edge i to edge j,
        'ef' edge i through face j, 'fe' face i pierced by edge j (d = 0); ('', -1, -1) beyond the cutoff."""
        Y = np.asarray(Y, float)
        E = edges_of(G) if E is None else E
        T, S = Y[G], Y[E]
        tc, sm = T.mean(1), S.mean(1)
        tr = np.linalg.norm(T - tc[:, None], axis=2).max(1)                       # per moving triangle
        sh = 0.5 * np.linalg.norm(S[:, 1] - S[:, 0], axis=1)                      # per moving edge
        # a moving primitive within d of a fixed triangle has its centre within d + its size + tr of the triangle's
        # centroid, a point of this mesh: the nearest centroid also bounds the distance from above
        dv = self.ttree.query(Y, distance_upper_bound=cutoff + self.tr)[0]
        if np.isfinite(dv).any():
            cutoff = min(cutoff, float(dv.min()) * (1.0 + 1e-9) + 1e-12)
        dt = self.ttree.query(tc, distance_upper_bound=cutoff + tr.max() + self.tr)[0]
        ds = self.ttree.query(sm, distance_upper_bound=cutoff + sh.max() + self.tr)[0]
        iv = np.flatnonzero(dv <= cutoff + self.tr)
        it = np.flatnonzero(dt <= cutoff + tr + self.tr)
        ie = np.flatnonzero(ds <= cutoff + sh + self.tr)
        best = [float(cutoff), "", -1, -1]

        def take(d, kind, i, j):
            if len(d):
                k = int(np.argmin(d))
                if d[k] < best[0]:
                    best[:] = [float(d[k]), kind, int(i[k]), int(j[k])]

        ii, jj = _pairs(self.ttree, sm[ie], sh[ie] + self.tr)                     # moving edges through fixed faces
        ii = ie[ii]
        hit = segment_crosses_triangle(S[ii, 0], S[ii, 1], self.T[jj, 0], self.T[jj, 1], self.T[jj, 2])
        if hit.any():
            k = int(np.argmax(hit))
            return 0.0, "ef", int(ii[k]), int(jj[k])
        ii, jj = _pairs(self.stree, tc[it], tr[it] + self.sh)                     # fixed edges through moving faces
        ii = it[ii]
        hit = segment_crosses_triangle(self.S[jj, 0], self.S[jj, 1], T[ii, 0], T[ii, 1], T[ii, 2])
        if hit.any():
            k = int(np.argmax(hit))
            return 0.0, "fe", int(ii[k]), int(jj[k])
        ii, jj = _pairs(self.ttree, Y[iv], np.full(len(iv), cutoff + self.tr))   # moving vertices to fixed faces
        ii = iv[ii]
        Tf = self.T[jj]
        take(np.linalg.norm(Y[ii] - gtm.closest_on_triangles(Y[ii], Tf[:, 0], Tf[:, 1], Tf[:, 2]), axis=1),
             "vf", ii, jj)
        ii, jj = _pairs(self.vtree, tc[it], cutoff + tr[it])                      # fixed vertices to moving faces
        ii = it[ii]
        Tm, P = T[ii], self.X[jj]
        take(np.linalg.norm(P - gtm.closest_on_triangles(P, Tm[:, 0], Tm[:, 1], Tm[:, 2]), axis=1), "fv", ii, jj)
        ii, jj = _pairs(self.stree, sm[ie], cutoff + sh[ie] + self.sh)             # edges to edges
        ii = ie[ii]
        take(segment_distance(S[ii, 0], S[ii, 1], self.S[jj, 0], self.S[jj, 1]), "ee", ii, jj)
        return tuple(best)


def dryer_distance(X, cyl=gtm.DRYER):
    """Distance from points to the dryer's solid cylinder (axis +x), 0 inside; `cyl` the record's or a throw's jet() (R29)."""
    return np.maximum(gtm.dist_to_dryer(X, cyl), 0.0)


def sample_faces(T, step):
    """Points on the triangles T [m, 3, 3] no farther than step from any point of them (a barycentric grid of
    ceil(longest edge / step) intervals per triangle), and the triangle of each point."""
    L = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(1)
    n = np.maximum(1, np.ceil(L / step).astype(int))
    pts, own = [], []
    for k in np.unique(n):
        sel = np.flatnonzero(n == k)
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij")
        m = i + j <= k
        w = np.column_stack([i[m], j[m]]) / k                                    # barycentric (u, v)
        A, B, C = T[sel, 0], T[sel, 1], T[sel, 2]
        P = A[:, None] + w[None, :, :1] * (B - A)[:, None] + w[None, :, 1:] * (C - A)[:, None]
        pts.append(P.reshape(-1, 3))
        own.append(np.repeat(sel, len(w)))
    return np.vstack(pts), np.concatenate(own)


# ------------------------------------------------------------------------------------------------ the bake
def check_schedule(motion, sched):
    """The npz's pinch frame is the analytic schedule's at every frame (to 1e-12): the strip's keys are its."""
    err = 0.0
    for f, t in enumerate(motion["t"]):
        R, p = sched.hand(float(t))
        err = max(err, float(np.abs(R - motion["pinch_R"][f]).max()), float(np.abs(p - motion["pinch_p"][f]).max()))
    R_r, p_r, v_r, w_r = sched.carry(float(motion["t_release"]))
    err = max(err, float(np.abs(R_r - motion["release_R"]).max()), float(np.abs(p_r - motion["release_p"]).max()),
              float(np.abs(v_r - motion["release_v"]).max()), float(np.abs(w_r - motion["release_omega"]).max()))
    return err


KIND = {"vf": "{a} vertex - {b} face", "fv": "{a} face - {b} vertex", "ee": "{a} edge - {b} edge",
        "ef": "{a} edge through {b} face", "fe": "{a} face pierced by {b} edge", "": "nothing within the cutoff"}


def owner_vertex(kind, i, F, E):
    """A vertex of the moving mesh's primitive i of a Proximity pair."""
    return {"vf": lambda: i, "fv": lambda: F[i][0], "ee": lambda: E[i][0], "ef": lambda: E[i][0],
            "fe": lambda: F[i][0]}.get(kind, lambda: -1)()


def clearance(hand_kf, hand_F, hand_E, hand_owner, times, fixed, names, xi, a="collider", b="strip"):
    """The collider against a fixed mesh at the given times: fixed(t) -> (Proximity, map) where map takes the
    collider's interpolated vertices into the fixed mesh's frame. Per sample the distance to the fixed mesh's faces
    (its mid-surface less xi) and the closest pair."""
    dt_h = SIM_DT * HAND_SUBSTEPS
    times = np.asarray(times, float)
    d = np.empty(len(times))
    worst = None
    for m, t in enumerate(times):
        prox, to_fixed = fixed(t)
        r = prox.distance(to_fixed(at(hand_kf, dt_h, t)), hand_F, hand_E)
        d[m] = r[0] - xi
        if worst is None or d[m] < worst[1]:
            worst = (float(t), float(d[m]), r)
    t, dmin, (_, kind, i, j) = worst
    v = owner_vertex(kind, i, hand_F, hand_E)
    return dict(t=times, d=d, min_m=dmin, min_t_s=t, min_frame=t / dt_h, kind=KIND[kind].format(a=a, b=b),
                link=names[hand_owner[v]] if v >= 0 else "", capped=bool(dmin >= CUTOFF - xi - 1e-15))


def per_frame(t, d, n_frames, dt_h):
    """The minimum over the samples in each keyframe interval [j dt_h, (j + 1) dt_h), j < n_frames."""
    j = np.minimum(np.floor(t / dt_h + 1e-9).astype(int), n_frames - 1)
    out = np.full(n_frames, np.nan)
    np.fmin.at(out, j, d)
    return out


def release_record(t_r, th=gtm.S4):
    """The release as built and why (ruling R14 as amended: Task 4 fix round 2 accepts the follow-through as built); `th`: the
    throw (gen_throw_motion.Throw)."""
    rec = dict(
        t_r=t_r, follow_through_s=th.follow_time, open_m=th.open_m, open_time_s=th.open_time,
        retract_m=[float(x) for x in th.retract], drop_time_s=th.drop_time, retract_end_s=th.t_end,
        schedule="for follow_through_s after t_r the hand moves on the released plane's own path, p_r + v_r tau + "
                 "g tau^2 / 2 (the release velocity under gravity), while the thumb and index open by open_m (minimum "
                 "jerk over open_time_s); then from that state x by the quintic to rest retract_m[0] further at "
                 "retract_end_s, and z by the quintic to rest retract_m[2] further in drop_time_s",
        ruling="R14 as amended: the follow-through as built is accepted (Task 4 fix round 2)",
        reason="the hand pinches the keel from below, palm up, its middle, ring and pinky curled under the keel. On the "
               "release velocity alone (R14's letter: the hand going on at v_r for 0.05 s, then back and down by 20 cm "
               "over 1.0-1.4 s) the freely falling plane drops onto those fingers within 0.04 s (7.8 mm below the hand "
               "by then), and a 20 cm drop over 0.4 s from rest is slower than gravity, so the plane would land on the "
               "palm after the follow-through too: gen_throw_motion.py's own check refuses that schedule (the hand "
               "within -0.05 mm of the free-falling plane, index_MP at t = 1.05 s), and a 0.1 s follow-through drops "
               "the plane 4.9 cm onto the hand. Following gravity for the 0.05 s, then dropping 20 cm in 0.15 s "
               "(faster than the plane falls), keeps the free-falling plane clear of the hand after t_r "
               "(clearance.plane_free_fall)")
    if th.name != "s4":
        rec["ruling"] = (f"R14 as amended (S4); S5 Task 3 keeps the follow-through's and the retract's shape with the "
                         f"{th.name} throw's numbers (release at {th.end_speed:g} m/s)")
        rec["reason"] += (f". (S4's argument, at 1.5 m/s; the {th.name} throw keeps the follow-through and the drop and "
                          f"measures the free-falling plane's clearance again: clearance.plane_free_fall)")
    return rec


def bake(motion, plane, visuals, log=print, out=OUT_S4):
    """Everything in memory: the collider, the keys, the arm, the clearances, the record. result['problems'] lists the
    refusals (empty when the bake may be written); a refusal returns as soon as it is found, with what was measured. `out`:
    what the bake is of (OUT_S4, OUT_GLIDE, ...: the names it records and the run length its keys cover)."""
    V_plane, F_plane, rec = plane
    names = motion["link_names"]
    problems = []
    th = gtm.throw_of_motion(motion)
    if th.name != out["throw"]:
        problems.append(f"the motion is of the {th.name} throw, not the {out['throw']} the bake was asked for")
    t_r = float(motion["t_release"])
    fps = float(motion["fps"])
    dt_h, dt_s = SIM_DT * HAND_SUBSTEPS, SIM_DT * STRIP_SUBSTEPS
    if abs(fps * dt_h - 1.0) > 1e-12:
        problems.append(f"the motion is at {fps:g} Hz, not the collider's 1 / (dt x substeps) = {1 / dt_h:g} Hz")
    sched = gtm.Schedule(motion["home_p"], motion["hold_p"], throw=th)
    sched_err = check_schedule(motion, sched)
    if sched_err > 1e-12:
        problems.append(f"the npz's pinch frame is not gen_throw_motion's schedule (off by {sched_err:.2e}): "
                        f"regenerate the motion")
    S = np.asarray(rec["held_strip"]["vertices"], np.int64)
    if not (S.ndim == 1 and len(S) > 0 and np.all(np.diff(S) > 0)):
        problems.append("plane_a4.json's held_strip.vertices are not sorted and unique: the scene sorts and dedups a "
                        "dirichlet selection (select_vertices) and plays the keys' columns in that order, so the "
                        "keys would drive the wrong vertices")
    if problems:
        return dict(problems=problems)
    c = np.asarray(motion["pinch_in_plane_m"], float)
    xi = 0.5 * float(rec["contact"]["thickness"])
    f_hold = int(motion["phase_first_frame"][list(motion["phase_names"]).index("hold")])
    att = np.flatnonzero(motion["attached"])

    # the grip is rigid in the pinch frame while attached (the bands' premise): the hand links' largest drift
    hl = hand_links(motion, visuals)
    ks = [names.index(n) for n in hl]
    drift_m = drift_deg = 0.0
    for f in att:
        for k in ks:
            q = to_plane(motion["link_p"][f, k], motion["pinch_R"][f], motion["pinch_p"][f], c)
            q0 = to_plane(motion["link_p"][f_hold, k], motion["pinch_R"][f_hold], motion["pinch_p"][f_hold], c)
            drift_m = max(drift_m, float(np.linalg.norm(q - q0)))
            drift_deg = max(drift_deg, gtm.rot_err_deg(motion["pinch_R"][f_hold].T @ motion["link_R"][f_hold, k],
                                                       motion["pinch_R"][f].T @ motion["link_R"][f, k]))

    # the collider
    plane_md = gtm.MeshDistance(V_plane, F_plane)
    Vloc, F, owner, cell, links = build_mesh(motion, visuals, hl,
                                             lambda n, V: band_cells(V, n, motion, f_hold, plane_md))
    E = edges_of(F)
    n_keys_h = int(round(out["sim_end"] / dt_h)) + 1
    hand_kf = pose_keys(Vloc, owner, motion["link_R"], motion["link_p"], n_keys_h).astype(np.float32)
    log(f"collider: {len(hl)} links, {len(Vloc)} vertices, {len(F)} triangles; {n_keys_h} keys at {1 / dt_h:g} Hz")

    # the arm, for the viewer
    Va, Fa, owner_a, _, links_a = build_mesh(motion, visuals, list(ARM), lambda n, V: np.full(len(V), ARM_CELL))
    arm_kf = pose_keys(Va, owner_a, motion["link_R"], motion["link_p"], n_keys_h).astype(np.float32)
    kb = names.index("right_base")
    base_w = visuals["right_base"][0] @ motion["link_R"][0, kb].T + motion["link_p"][0, kb]

    # the strip (S sorted and unique, checked above: the scene's order)
    X_rest = V_plane[S]
    sidx = np.full(len(V_plane), -1, np.int64)
    sidx[S] = np.arange(len(S))
    SF = sidx[F_plane[np.all(sidx[F_plane] >= 0, axis=1)]]                    # the strip's own triangles
    n_keys_s = int(round(out["sim_end"] / dt_s)) + 1
    strip_kf = strip_keys(sched, X_rest, c, t_r, n_keys_s, dt_s)
    k_r = t_r / dt_s
    log(f"strip: {len(S)} vertices, {len(SF)} triangles; {n_keys_s} keys at {1 / dt_s:g} Hz (t_r at key {k_r:g})")

    # clearances
    t0 = time.time()
    st = clearance(hand_kf, F, E, owner, np.arange(int(np.floor(t_r * CHECK_RATE + 1e-9)) + 1) / CHECK_RATE,
                   lambda t: (Proximity(at(strip_kf, dt_s, t), SF), lambda Y: Y), names, xi)
    if st["min_m"] < CLEAR_MIN:
        problems.append(f"the hand collider ({st['link']}) comes within {1e3 * st['min_m']:.3f} mm of the held strip's "
                        f"faces at t = {st['min_t_s']:.3f} s (frame {st['min_frame']:.2f}); d_hat + 1 mm = "
                        f"{1e3 * CLEAR_MIN:.1f} mm is required until t_r")
    zmin = hand_kf[:, :, 2].min(1).astype(float)
    j_floor = int(np.argmin(zmin))
    floor = dict(min_m=float(zmin[j_floor] - gtm.FLOOR_Z), frame=j_floor, t_s=j_floor * dt_h,
                 link=names[owner[int(np.argmin(hand_kf[j_floor, :, 2]))]])
    if floor["min_m"] < 0.0:
        problems.append(f"the hand collider is {-1e3 * floor['min_m']:.1f} mm below the floor at frame {j_floor}")
    if problems:
        return dict(problems=problems, strip=st, floor=floor)
    prox_plane = Proximity(V_plane, F_plane)

    def carried_plane(t):
        R, p = sched.carry(t)[:2]
        return prox_plane, lambda Y: to_plane(Y, R, p, c)

    carried = clearance(hand_kf, F, E, owner, np.arange(int(np.floor(t_r * PLANE_RATE + 1e-9)) + 1) / PLANE_RATE,
                        carried_plane, names, xi, b="plane")
    R_r, p_r, v_r, _ = sched.carry(t_r)
    t_end = float(motion["t"][-1])
    fall_t = np.r_[t_r + np.arange(1, int(round(FALL_FINE * CHECK_RATE)) + 1) / CHECK_RATE,
                   np.arange(np.ceil((t_r + FALL_FINE) * PLANE_RATE - 1e-9) + 1, np.floor(t_end * PLANE_RATE) + 1)
                   / PLANE_RATE]
    def falling_plane(t):
        p = p_r + v_r * (t - t_r) + 0.5 * gtm.G * (t - t_r) ** 2
        return prox_plane, lambda Y: to_plane(Y, R_r, p, c)

    fall = clearance(hand_kf, F, E, owner, fall_t, falling_plane, names, xi, b="plane")
    best = (np.inf, -1, -1)
    jet = th.jet()                                                             # the record's cylinder, or the rig's shifted one (R29)
    for j in range(n_keys_h):
        X = hand_kf[j].astype(float)
        dv = dryer_distance(X, jet)
        T = X[F]
        L = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(1)
        cand = np.flatnonzero(dv[F].min(1) - L <= dv.min())                  # the distance is 1-Lipschitz
        P, own = sample_faces(T[cand], DRYER_SAMPLE)
        dp = dryer_distance(P, jet)
        i = int(np.argmin(dp))
        if dp[i] < best[0]:
            best = (float(dp[i]), j, int(F[cand[own[i]], 0]))
    dryer = dict(min_m=best[0], frame=best[1], t_s=best[1] * dt_h, link=names[owner[best[2]]],
                 sampling_m=DRYER_SAMPLE)
    log(f"clearances in {time.time() - t0:.1f} s")

    # the decimation at the fingertips: the collider against the source meshes
    err = {}
    for name in TIPS:
        V, Fs = visuals[name]
        r = links[name]
        Vd = Vloc[r["vertices"][0]:r["vertices"][1]]
        Fd = F[r["faces"][0]:r["faces"][1]] - r["vertices"][0]
        cd = cell[r["vertices"][0]:r["vertices"][1]]
        cs = band_cells(V, name, motion, f_hold, plane_md)
        to_dec = gtm.MeshDistance(Vd, Fd).min_dist(V, CUTOFF)
        to_src = gtm.MeshDistance(V, Fs).min_dist(Vd, CUTOFF)
        fine_s, fine_d = cs <= BANDS[0][1], cd <= BANDS[0][1]
        err[name] = dict(source_to_collider_max_m=float(to_dec.max()), collider_to_source_max_m=float(to_src.max()),
                         pinch_source_to_collider_max_m=float(to_dec[fine_s].max()) if fine_s.any() else None,
                         pinch_collider_to_source_max_m=float(to_src[fine_d].max()) if fine_d.any() else None,
                         pinch_vertices=[int(fine_s.sum()), int(fine_d.sum())])
    # the strip clearance in the hold pose, the source meshes against the collider
    t_hold = f_hold * dt_h
    prox_s = Proximity(at(strip_kf, dt_s, t_hold), SF)
    full = np.inf
    for name in TIPS:
        V, Fs = visuals[name]
        k = names.index(name)
        full = min(full, prox_s.distance(V @ motion["link_R"][f_hold, k].T + motion["link_p"][f_hold, k], Fs)[0])
    coll = prox_s.distance(at(hand_kf, dt_h, t_hold), F, E)[0]

    # how far the collider's 50 Hz interpolation strays from the rigid grip while attached (it moves along the keel)
    X_hold = to_plane(hand_kf[f_hold].astype(float), motion["pinch_R"][f_hold], motion["pinch_p"][f_hold], c)
    near = np.flatnonzero(cell <= BANDS[1][1])
    stray = (0.0, 0.0)
    for t in st["t"]:
        R, p = sched.carry(t)[:2]
        dev = np.linalg.norm(to_plane(at(hand_kf, dt_h, t)[near].astype(float), R, p, c) - X_hold[near], axis=1).max()
        if dev > stray[0]:
            stray = (float(dev), float(t))

    oe, nm = open_edges(F)
    ph = [dict(name=str(n), t0=float(a), t1=float(b), first_frame=int(f0), last_frame=int(f1))
          for n, a, b, f0, f1 in zip(motion["phase_names"], motion["phase_start_s"], motion["phase_end_s"],
                                     motion["phase_first_frame"], motion["phase_last_frame"])]
    plane_p0 = motion["pinch_p"][0] - motion["pinch_R"][0] @ c
    # the plane's rotation at t = 0: none for a throw along +x; a throw with a heading (S8 Task 7a) carries the plane turned by it from
    # the start (the pinch frame at home is R_z(heading)), so the body's Euler XYZ rotation is [0, 0, heading] and its strip is key 0
    plane_R0_deg = [0.0, 0.0, float(th.heading_deg)]
    if np.abs(motion["pinch_R"][0] - gtm.rot_z(np.radians(th.heading_deg))).max() > 1e-12:
        problems.append(f"the pinch frame at t = 0 is not the heading's R_z({th.heading_deg:g} deg): the body's rotation would be wrong")
    pose_note = ("the plane at t = 0 (the pinch frame at home is unrotated): its strip then equals key 0 of " + out["strip_kf"]
                 if not th.heading_deg else
                 "the plane at t = 0 (the pinch frame at home is turned by the throw's heading, R_z(%g deg), about the hold's vertical, "
                 "S8 Task 7a): the body's Euler XYZ rotation [0, 0, %g] and the translation home - R_z c put its strip at key 0 of %s"
                 % (th.heading_deg, th.heading_deg, out["strip_kf"]))
    hand_free = None
    if out.get("hand_free_kf"):      # S8 Task 7a, R18's proof: the staged keys are the hand-free scan's, key for key, until its last
        path = os.path.join(ASSET, out["hand_free_kf"])
        if not os.path.isfile(path):
            problems.append(f"{path} does not exist: the hand-free scan's keys are the proof's reference (gen_teaser_scene.py --cross-set)")
        else:
            free = np.load(path)
            n_free = int(len(free))
            dz = float(out.get("hand_free_dz", 0.0))
            if free.shape != (n_free, len(S), 3) or free.dtype != np.float64 or n_free > n_keys_s:
                problems.append(f"{path}: keys of shape {free.shape} ({free.dtype}), not float64 [K <= {n_keys_s}, {len(S)}, 3]")
            else:
                if dz:                       # S8 Task 8a (R27): the rig hold z_H against the scan's h100, the keys shifted in z
                    free = free + np.array([0.0, 0.0, dz])
                diff = float(np.abs(strip_kf[:n_free] - free).max())
                hand_free = dict(file=out["hand_free_kf"], n_keys=n_free, max_abs_diff_m=diff, tolerance_m=HAND_FREE_TOL,
                                 note="ruling R18's proof that the staged throw is the measured one: the first n_keys of %s (the "
                                      "turned schedule's strip keys) against the hand-free crossing scene's keys, which the generator "
                                      "built as this bake builds them and then turned about the hold's vertical; refused above "
                                      "tolerance_m" % out["strip_kf"])
                if dz:
                    hand_free.update(dz_m=dz, note=hand_free["note"] + ("; S8 Task 8a (R27): the scan's keys shifted by dz_m in z, the "
                                                                      "rig hold's height against the scan's h100"))
                if diff > HAND_FREE_TOL:
                    problems.append(f"the staged strip keys differ from the hand-free scan's {out['hand_free_kf']}"
                                    f"{' shifted by %g m in z' % dz if dz else ''} by {diff:.3e} m over its {n_free} keys "
                                    f"({'R27' if dz else 'R18'} requires {HAND_FREE_TOL:g})")
    if problems:
        return dict(problems=problems, strip=st, floor=floor)
    meta = dict(
        generator="tool/plane/bake_hand.py", motion="throw_motion.npz", plane="plane_a4.json",
        robot="robot/yam_sharpa_right.urdf",
        paths_relative_to="asset/aero for the inputs (motion, plane, robot), this JSON's directory for the outputs",
        units="m, s; the rig's frame (Z up; the air's floor at z = %g)" % gtm.FLOOR_Z,
        fps=1.0 / dt_h, n_frames=n_keys_h, t_r=t_r, release_frame_fraction=t_r / dt_h,
        phases=ph,
        release=release_record(t_r, th),
        hand=dict(obj=out["hand_obj"], keyframes=out["hand_kf"], dtype="float32", fps=1.0 / dt_h,
                  n_frames=n_keys_h, keyframe_dt_s=dt_h, substeps=HAND_SUBSTEPS, simulation_dt_s=SIM_DT,
                  motion_frames=int(len(motion["t"])),
                  held_after_s=float(motion["t"][-1]),
                  n_vertices=int(len(Vloc)), n_triangles=int(len(F)), open_edges=oe, nonmanifold_edges=nm,
                  links=links),
        strip=dict(keyframes=out["strip_kf"], dtype="float64", fps=1.0 / dt_s, n_frames=n_keys_s,
                   keyframe_dt_s=dt_s, substeps=STRIP_SUBSTEPS, simulation_dt_s=SIM_DT,
                   vertices=[int(v) for v in S],
                   vertex_order="sorted and unique (checked by the bake): the order of the keys' columns, which is the "
                                "scene's, since it sorts and dedups a dirichlet selection (src/geometry/mesh.cpp "
                                "select_vertices)",
                   n_triangles=int(len(SF)),
                   release_key=k_r, release_frame=int(round(k_r)),
                   construction="keys k <= t_r / dt: the rest positions x moved by the analytic pinch frame "
                                "(gen_throw_motion.Schedule.carry), R (x - pinch_in_plane_m) + p; after t_r: "
                                "R_r (x - pinch_in_plane_m) + release_p + release_v (t - t_r) (ruling R10)",
                   release_p=[float(x) for x in p_r], release_v=[float(x) for x in v_r],
                   **({"hand_free": hand_free} if hand_free is not None else {})),
        arm=dict(obj=out["arm_obj"], keyframes=out["arm_kf"], dtype="float32", fps=1.0 / dt_h,
                 n_frames=n_keys_h, cell_m=ARM_CELL, n_vertices=int(len(Va)), n_triangles=int(len(Fa)),
                 links=links_a, note="viewer only (no collider)"),
        base=dict(position_m=[float(x) for x in motion["base_p"]], yaw_deg=float(motion["base_yaw_deg"]),
                  base_T=np.asarray(motion["base_T"], float).tolist()),
        pedestal=dict(top_z_m=float(base_w[:, 2].min()), floor_z_m=gtm.FLOOR_Z,
                      base_xy_min_m=[float(x) for x in base_w[:, :2].min(0)],
                      base_xy_max_m=[float(x) for x in base_w[:, :2].max(0)],
                      note="the base mesh's underside (ruling R11): a pedestal from the floor to top_z_m"),
        plane_pose_from_pinch=dict(
            pinch_in_plane_m=[float(x) for x in c],
            rule="while t <= t_r: x_world = R_pinch (x_plane - pinch_in_plane_m) + p_pinch, i.e. plane_R = R_pinch, "
                 "plane_p = p_pinch - R_pinch pinch_in_plane_m (the npz's pinch_R / pinch_p; after t_r they are the "
                 "hand's retract frame, not the plane's)",
            t0_translation_m=[float(x) for x in plane_p0], t0_rotation_deg=plane_R0_deg),
        decimation=dict(
            method="vertex clustering per link (cells by the vertex's distance to the plane in the hold pose), "
                   "coincident faces merged, the winding made consistent per piece",
            bands=[dict(distance_below_m=None if not np.isfinite(lim) else float(lim), cell_m=float(cs))
                   for lim, cs in BANDS],
            hold_frame=f_hold, grip_drift_while_attached=dict(link_origin_m=drift_m, rotation_deg=drift_deg),
            source_triangles=int(sum(r["source_faces"] for r in links.values())),
            triangles=int(len(F)), vertices=int(len(Vloc)), fingertips=err,
            strip_clearance_in_hold_m=dict(source_meshes=float(full - xi), collider=float(coll - xi))),
        clearance=dict(
            d_hat_m=gtm.D_HAT, xi_m=xi, refuse_below_m=CLEAR_MIN, cutoff_m=CUTOFF,
            measure="exact mesh distances (vertex-triangle both ways, edge-edge, edge-triangle crossings) to the "
                    "paper's faces (the keyed mid-surface less xi), with the collider and the strip interpolated "
                    "as the scene plays their keys",
            strip=dict(min_m=st["min_m"], t_s=st["min_t_s"], frame=st["min_frame"], link=st["link"], kind=st["kind"],
                       sample_hz=CHECK_RATE, per_frame_min_m=[float(x) for x in
                                                             per_frame(st["t"], st["d"], int(np.floor(t_r / dt_h)) + 1,
                                                                       dt_h)],
                       per_frame_note="per collider keyframe interval [j, j + 1) / fps up to t_r"),
            plane_until_release=dict(min_m=carried["min_m"], t_s=carried["min_t_s"], frame=carried["min_frame"],
                                     link=carried["link"], kind=carried["kind"], sample_hz=PLANE_RATE,
                                     below_refusal_threshold=bool(carried["min_m"] < CLEAR_MIN),
                                     per_frame_min_m=[float(x) for x in per_frame(
                                         carried["t"], carried["d"], int(np.floor(t_r / dt_h)) + 1, dt_h)],
                                     note="the plane's rest mesh carried by the pinch frame; reported, not refused"),
            plane_free_fall=dict(min_m=fall["min_m"], t_s=fall["min_t_s"], frame=fall["min_frame"], link=fall["link"],
                                 kind=fall["kind"], is_lower_bound=fall["capped"],
                                 sampling=f"{CHECK_RATE:g} Hz for {FALL_FINE:g} s after t_r, then {PLANE_RATE:g} Hz to "
                                          f"{t_end:g} s",
                                 note="after t_r the plane falls freely from the release state (the shell-only throw, "
                                      "no air); reported"),
            floor=dict(floor_z_m=gtm.FLOOR_Z, **floor),
            dryer=dict(center_m=list(jet["center"]), axis=[1.0, 0.0, 0.0], radius_m=jet["radius"],
                       length_m=jet["length"], **dryer, **({"jet_shift_m": jet["shift"]} if jet["shift"] else {})),
            collider_strays_from_grip=dict(max_m=stray[0], t_s=stray[1],
                                           note="the collider's 50 Hz interpolation against the rigid grip, in the "
                                                "plane's frame (the pinch region's vertices); mostly along the keel")),
        scene=dict(
            simulation_dt_s=SIM_DT,
            hand_collider=dict(name="hand_right", type="tri", file=out["hand_obj"],
                               motion=dict(type="keyframes", file=out["hand_kf"], substeps=HAND_SUBSTEPS)),
            held_strip=dict(select="plane_a4.json held_strip.vertices (sorted and unique: the keys' column order, "
                                   "which the scene's sorted selection keeps)",
                            motion=dict(type="keyframes", file=out["strip_kf"], substeps=STRIP_SUBSTEPS),
                            release_time=t_r,
                            dev_parser_alternative=dict(
                                release_frame=int(round(t_r / SIM_DT)),
                                note="for a scene parser without release_time (dev before the S3 merge): "
                                     "release_frame in its place; never both, the s3-shell parser refuses the two "
                                     "on one dirichlet entry")),
            plane_body=dict(file="plane_a4.obj", translation=[float(x) for x in plane_p0], rotation=plane_R0_deg,
                            note=pose_note)),
    )
    return dict(problems=problems, meta=meta, hand=(hand_kf, F), arm=(arm_kf, Fa), strip_kf=strip_kf, vloc=Vloc,
                owner=owner, owner_a=owner_a, names=names, cell=cell, strip=st, floor=floor, plane_until_release=carried,
                plane_free_fall=fall)


# ------------------------------------------------------------------------------------------------- the stage
def read_obj(path):
    """(V [n, 3], F [m, 3]) of an OBJ's `v` and `f` lines (triangles)."""
    V, F = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64)


def box_mesh(lo, hi):
    """A closed axis-aligned box: 8 vertices (index = ix + 2 iy + 4 iz, i = 1 on the high side) and 12 triangles, wound
    outward."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    V = np.array([[(hi if (i >> a) & 1 else lo)[a] for a in range(3)] for i in range(8)])
    quads = ((0, 2, 6, 4), (1, 5, 7, 3), (0, 4, 5, 1), (2, 3, 7, 6), (0, 1, 3, 2), (4, 6, 7, 5))
    centre, F = 0.5 * (lo + hi), []
    for q in quads:
        for tri in ((q[0], q[1], q[2]), (q[0], q[2], q[3])):
            a, b, c = V[list(tri)]
            if np.cross(b - a, c - a) @ ((a + b + c) / 3.0 - centre) < 0:
                tri = tri[::-1]
            F.append(tri)
    return V, np.array(F, dtype=np.int64)


def table_stage(top_z, table_x=TABLE_X, table_y=TABLE_Y):
    """The table (the plan's Global Constraints): the top as a box with its upper face at top_z, and the four legs'
    boxes (drawn only) from the floor to its underside. Returns (the top's box, the legs' boxes), as [lo, hi] pairs. S8 Task 8a:
    `table_x`, `table_y` the footprint (the rig's table may move or grow, R26; the default the plan's)."""
    top = [[table_x[0], table_y[0], top_z - TABLE_THICKNESS], [table_x[1], table_y[1], top_z]]
    legs = []
    for x0 in (table_x[0] + TABLE_LEG_INSET, table_x[1] - TABLE_LEG_INSET - TABLE_LEG):
        for y0 in (table_y[0] + TABLE_LEG_INSET, table_y[1] - TABLE_LEG_INSET - TABLE_LEG):
            legs.append([[x0, y0, gtm.FLOOR_Z], [x0 + TABLE_LEG, y0 + TABLE_LEG, top[0][2]]])
    return top, legs


def bench_frame(right_xy, left_xy, yaw_deg):
    """The bench's frame on the base line (R32 (d)): the origin at the pair's midpoint, u along the line from the thrower to the
    dryer's arm, n the arms' facing (the yaw from +x); local coordinates (a along u, b along n, z)."""
    r, l = np.asarray(right_xy, float)[:2], np.asarray(left_xy, float)[:2]
    u = l - r
    u = u / np.linalg.norm(u)
    n = np.array([np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))])
    return dict(origin_m=[float(v) for v in 0.5 * (l + r)], u=[float(v) for v in u], n=[float(v) for v in n], yaw_deg=float(yaw_deg))


def bench_local(X, frame):
    """World points [n, 3] -> the bench frame's (a, b, z)."""
    X = np.asarray(X, float)
    o, u, n = (np.asarray(frame[k], float) for k in ("origin_m", "u", "n"))
    d = X[:, :2] - o
    return np.column_stack([d @ u, d @ n, X[:, 2]])


def bench_world(L, frame):
    """The bench frame's (a, b, z) [n, 3] -> world."""
    L = np.asarray(L, float)
    o, u, n = (np.asarray(frame[k], float) for k in ("origin_m", "u", "n"))
    return np.column_stack([o[0] + L[:, 0] * u[0] + L[:, 1] * n[0], o[1] + L[:, 0] * u[1] + L[:, 1] * n[1], L[:, 2]])


def turned_box_mesh(frame, lo, hi):
    """box_mesh's closed box given in the bench frame, in the world (a rotation about z keeps the outward winding)."""
    V, F = box_mesh(lo, hi)
    return bench_world(V, frame), F


def turned_box_distance(X, frame, lo, hi):
    """The exact distance of the world points X to the box [lo, hi] given in the bench frame (0 inside)."""
    return box_distance(bench_local(X, frame), lo, hi)


def box_corners_xy(lo, hi):
    return np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]], float)


def inside_local(frame, Pxy, lo, hi, tol=BASE_ON_BLOCK_TOL):
    """Whether every world xy point lies within the bench-frame box's footprint [lo, hi] (to tol)."""
    L = bench_local(np.column_stack([np.asarray(Pxy, float), np.zeros(len(Pxy))]), frame)[:, :2]
    return bool((L >= np.asarray(lo[:2]) - tol).all() and (L <= np.asarray(hi[:2]) + tol).all())


def bench_stage(frame, top_z, back_half):
    """The bench's top in its frame (R32 (d) amended): [lo, hi] with its upper face at top_z (the bases' level), TABLE_THICKNESS thick,
    BENCH_TOP_ALONG along the line centred on the pair, from the near edge b = -back_half (the base plates' back edges) to
    BENCH_TOP_ACROSS - back_half in the facing direction; the four legs as world axis-aligned boxes at the turned corners (inset
    TABLE_LEG_INSET, drawn only) from the floor to the top's underside; the top's corners in the world."""
    top = [[-0.5 * BENCH_TOP_ALONG, -back_half, top_z - TABLE_THICKNESS], [0.5 * BENCH_TOP_ALONG, BENCH_TOP_ACROSS - back_half, top_z]]
    legs = []
    for a in (top[0][0] + TABLE_LEG_INSET + 0.5 * TABLE_LEG, top[1][0] - TABLE_LEG_INSET - 0.5 * TABLE_LEG):
        for b in (top[0][1] + TABLE_LEG_INSET + 0.5 * TABLE_LEG, top[1][1] - TABLE_LEG_INSET - 0.5 * TABLE_LEG):
            c = bench_world(np.array([[a, b, 0.0]]), frame)[0]
            legs.append([[float(c[0] - 0.5 * TABLE_LEG), float(c[1] - 0.5 * TABLE_LEG), gtm.FLOOR_Z],
                         [float(c[0] + 0.5 * TABLE_LEG), float(c[1] + 0.5 * TABLE_LEG), top[0][2]]])
    corners = lambda box: [[float(v) for v in p] for p in bench_world(np.column_stack([box_corners_xy(*box), np.zeros(4)]), frame)[:, :2]]
    return dict(frame=frame, top=top, legs=legs, top_corners_m=corners(top), top_z_m=top_z, back_half_m=float(back_half))


def plume_keep_out(rec, x, margin=PLUME_MARGIN):
    """R32 (b): the keep-out at x from the plume edge record's rig curve (held beyond its ends)."""
    xs = np.asarray(rec["rig"]["x_m"], float)
    rs = np.asarray([np.nan if v is None else v for v in rec["rig"]["edge_radius_m"]], float)
    ok = np.isfinite(rs)
    return np.interp(x, xs[ok], rs[ok]) + margin


def block_side(base_xy, bxy0, bxy1):
    """The block's side (m) for a base whose mesh's footprint spans [bxy0, bxy1] in x and y: BLOCK_SIDE when the footprint lies in that
    square centred on the base (to BASE_ON_BLOCK_TOL: the glide throws' bases, 0.2 x 0.07 m along the axes), else the smallest whole
    BLOCK_STEP above twice the footprint's largest reach from the base's origin (S8 Task 7a: the base turned by its yaw of 110 deg
    spans 0.206 x 0.129 m across the axes, so its block is 0.21 m). Returns (side, a note or None)."""
    reach = float(np.maximum(bxy1 - base_xy, base_xy - bxy0).max())
    if 2.0 * reach <= BLOCK_SIDE + BASE_ON_BLOCK_TOL:
        return BLOCK_SIDE, None
    side = math.ceil(round(2.0 * reach / BLOCK_STEP, 6) - 1e-9) * BLOCK_STEP
    side = round(side, 12)
    return side, ("S8 Task 7a: the base's footprint, turned by its yaw, spans %.4f x %.4f m across the axes, more than the %g m square "
                  "holds; the block is the smallest whole-centimetre square that holds it, %g m, centred on the base as before"
                  % (bxy1[0] - bxy0[0], bxy1[1] - bxy0[1], BLOCK_SIDE, side))


def bake_left(pose, visuals, right, motion, plane, log=print, block_obj=None, stage=STAGE_S4):
    """The stage around the throw (module docstring): the left hand as a static collider, the left arm for the viewer,
    the table, the clearances. `pose` is dryer_arm_pose.npz's arrays, `visuals` the left URDF's, `right` the right bake's
    result (its collider and arm keys), `motion` the throw, `plane` (V, F, record). Returns the dict of
    problems, the meshes and the records; a refusal returns what was measured and nothing to write.
    S5 Task 4b: a throw with a block (`Throw.block_h` > 0; `block_obj` is the OBJ's name in the record) has the right base standing on
    a block on the table: the table's top is the pedestal's top less the block's height, and the result also carries the block's mesh
    (`block`) and record (`meta_block`) and its static collider after the table's. S8 Task 8a: `stage` names the stage's files and the
    table's footprint (STAGE_S4, the committed stage; STAGE_RIG the rig's)."""
    names = [str(n) for n in pose["link_names"]]
    problems = []
    th = gtm.throw_of_motion(motion)
    dryer_obj = os.path.join(ASSET, stage["dryer_obj"])
    if th.block_h > 0.0 and not block_obj:
        problems.append(f"the {th.name} throw stands on a block: the bake needs the name of its OBJ (OUTS[...]['block_obj'])")
    if str(pose["side"]) != "left":
        problems.append(f"{os.path.join(ASSET, stage['pose'])}: the pose is for the {pose['side']} arm")
    if not os.path.isfile(dryer_obj):
        problems.append(f"{dryer_obj} does not exist: run tool/plane/gen_dryer.py")
    # the jet the stage was built around (R29): the dryer record's shift must be the throw's (the keep-outs are measured against it)
    jet_shift = 0.0
    dryer_json = os.path.splitext(dryer_obj)[0] + ".json"
    if os.path.isfile(dryer_json):
        with open(dryer_json) as f:
            jet_shift = float(json.load(f).get("air_cylinder", {}).get("jet_shift_m", 0.0))
    if abs(jet_shift - th.jet_x_shift) > 1e-12:
        problems.append(f"the dryer {stage['dryer_obj']} sits on the jet shifted by {jet_shift:g} m, the {th.name} throw was measured "
                        f"against {th.jet_x_shift:g} m (R29: one jet for the rig)")
    if problems:
        return dict(problems=problems)
    jet = th.jet()
    outlet_x = jet["outlet_x"]
    pm = dict(link_names=names)
    hl = [n for n in names[names.index(LEFT_HAND_FROM):] if n in visuals]
    Vh, Fh, own_h, _, links_h = build_mesh(pm, visuals, hl, lambda n, V: np.full(len(V), LEFT_HAND_CELL))
    Va, Fa, own_a, _, links_a = build_mesh(pm, visuals, list(LEFT_ARM), lambda n, V: np.full(len(V), ARM_CELL))
    hand_kf = pose_keys(Vh, own_h, pose["link_R"], pose["link_p"], 1).astype(np.float32)
    arm_kf = pose_keys(Va, own_a, pose["link_R"], pose["link_p"], 1).astype(np.float32)
    Xh, Xa = hand_kf[0].astype(float), arm_kf[0].astype(float)
    Eh, Ea = edges_of(Fh), edges_of(Fa)
    XL, FL = np.vstack([Xh, Xa]), np.vstack([Fh, Fa + len(Xh)])
    EL, owner_L = edges_of(FL), np.concatenate([own_h, own_a])
    oe, nm = open_edges(Fh)
    log(f"left hand: {len(hl)} links, {len(Vh)} vertices, {len(Fh)} triangles (cell {1e3 * LEFT_HAND_CELL:g} mm); "
        f"arm: {len(Va)} vertices, {len(Fa)} triangles")

    # the table: its top rests on the base mesh's underside (the pedestal's top of the right arm's bake), less the block under the
    # right base, if it stands on one (S5 Task 4b)
    kb = names.index("left_base")
    base_w = visuals["left_base"][0] @ pose["link_R"][0, kb].T + pose["link_p"][0, kb]
    pedestal = right["meta"]["pedestal"]
    bench = None
    if stage.get("bench"):                                      # R32 (d) amended: the bench's top turned to the base line, the arms at its edge
        top_z = float(pedestal["top_z_m"]) - th.block_h           # the bases' level as before: the base mesh's underside (the IK's height)
        frame = bench_frame(motion["base_p"], pose["base_p"], float(motion["base_yaw_deg"]))
        back_half = float(-bench_local(base_w, frame)[:, 1].min())   # the left base plate's back edge behind its centre: the visual mesh, exact
        bench = bench_stage(frame, top_z, back_half)
        top, legs = bench["top"], bench["legs"]
        Vt, Ft = turned_box_mesh(frame, *top)
        stand_z = top_z
        # the right base plate's back edge: the right URDF's base visual at the motion's base pose (exact, as the left's)
        m_names = [str(n) for n in motion["link_names"]]
        kr = m_names.index("right_base")
        rb_v = load_visuals(URDF)["right_base"][0] @ np.asarray(motion["link_R"][0, kr], float).T + np.asarray(motion["link_p"][0, kr], float)
        rb_loc, lb_loc = bench_local(rb_v, frame), bench_local(base_w, frame)
        right_back = float(-rb_loc[:, 1].min())
        edge_rec = dict(left_m=0.0, right_m=right_back - back_half, tolerance_m=BENCH_EDGE_TOL, left_back_half_width_m=back_half,
                        right_back_half_width_m=right_back,
                        footprints_m=dict(left=dict(along_line=[float(lb_loc[:, 0].min()), float(lb_loc[:, 0].max())], along_facing=[float(lb_loc[:, 1].min()), float(lb_loc[:, 1].max())]),
                                          right=dict(along_line=[float(rb_loc[:, 0].min()), float(rb_loc[:, 0].max())], along_facing=[float(rb_loc[:, 1].min()), float(rb_loc[:, 1].max())])),
                        note="the base plates' back edges against the table's near edge (positive: behind it), both from the base links' visual meshes at "
                             "their poses: the left's defines the edge; the footprints in the bench frame (a along the line, b along the facing, "
                             "about the pair's midpoint)")
        if abs(right_back - back_half) > BENCH_EDGE_TOL:
            problems.append(f"the right base plate's back edge is {1e3 * (right_back - back_half):.1f} mm off the table's edge (R32 (d): within 1 mm)")
    else:
        top_z = float(pedestal["top_z_m"]) - th.block_h
        top, legs = table_stage(top_z, stage["table_x"], stage["table_y"])
        Vt, Ft = box_mesh(*top)
        stand_z = top_z
    block = None
    if th.block_h > 0.0 and bench is not None:          # R32 (d): the block turned to the facing, its back face flush with the table's edge
        a_c = float(bench_local(np.asarray([motion["base_p"]], float), frame)[0, 0])
        b_lo = [a_c - 0.5 * BENCH_BLOCK_ALONG, top[0][1], stand_z]
        b_hi = [a_c + 0.5 * BENCH_BLOCK_ALONG, top[0][1] + BENCH_BLOCK_ACROSS, stand_z + th.block_h]
        Vb, Fb = turned_box_mesh(frame, b_lo, b_hi)
        over = float(max((np.asarray(b_lo[:2]) - rb_loc[:, :2].min(0)).max(), (rb_loc[:, :2].max(0) - np.asarray(b_hi[:2])).max()))
        if over > BASE_ON_BLOCK_TOL:
            problems.append(f"the right base's footprint overhangs the block's top by {over:.6f} m")
        if not inside_local(frame, bench_world(np.column_stack([box_corners_xy(b_lo, b_hi), np.zeros(4)]), frame)[:, :2], *top, tol=1e-9):
            problems.append("the block is not on the table's top (R32 (d): the turned top)")
        block = dict(
            box_local_m=[b_lo, b_hi], frame=frame, corners_m=[[float(v) for v in p] for p in bench_world(np.column_stack([box_corners_xy(b_lo, b_hi), np.zeros(4)]), frame)[:, :2]],
            along_m=BENCH_BLOCK_ALONG, across_m=BENCH_BLOCK_ACROSS, height_m=th.block_h, top_z_m=b_hi[2], table_top_z_m=top_z, turned=True,
            base_footprint_overhang_m=over,
            collider=dict(obj=block_obj, n_vertices=int(len(Vb)), n_triangles=int(len(Fb)),
                          note="a closed box mesh turned to the facing: a static collider after the table's (no motion); also drawn"),
            air_solid=False,
            rule="S5 Task 4b's block under the right arm's base (the depth knob of the cross and rig throws), on the bench (R32 (d) as amended): "
                 "along_m along the base line centred on the base, across_m in the facing direction from the table's near edge (its back face "
                 "flush with the edge: the axis-aligned 0.2 m square would overhang it), height_m high, its top the base mesh's underside; not "
                 "an air solid; nothing but the base and link1 touches it")
    elif th.block_h > 0.0:
        bx, by = float(motion["base_p"][0]), float(motion["base_p"][1])
        bxy0, bxy1 = np.asarray(pedestal["base_xy_min_m"], float), np.asarray(pedestal["base_xy_max_m"], float)
        side, side_note = block_side(np.array([bx, by]), bxy0, bxy1)
        b_lo = [bx - 0.5 * side, by - 0.5 * side, stand_z]
        b_hi = [bx + 0.5 * side, by + 0.5 * side, stand_z + th.block_h]
        Vb, Fb = box_mesh(b_lo, b_hi)
        over = float(max((np.asarray(b_lo[:2]) - bxy0).max(), (bxy1 - np.asarray(b_hi[:2])).max()))
        if over > BASE_ON_BLOCK_TOL:
            problems.append(f"the right base's footprint overhangs the block's top by {over:.6f} m")
        if not (np.asarray(top[0][:2]) <= b_lo[:2]).all() or not (np.asarray(b_hi[:2]) <= top[1][:2]).all():
            problems.append("the block is not on the table's top")
        block = dict(
            box_m=[b_lo, b_hi], side_m=side, height_m=th.block_h, top_z_m=b_hi[2], table_top_z_m=top_z,
            base_footprint_overhang_m=over, base_xy_min_m=[float(x) for x in bxy0], base_xy_max_m=[float(x) for x in bxy1],
            **({"side_note": side_note} if side_note else {}),
            collider=dict(obj=block_obj, n_vertices=int(len(Vb)), n_triangles=int(len(Fb)),
                          note="a closed box mesh: a static collider after the table's (no motion); also drawn"),
            air_solid=False,
            rule="S5 Task 4b: the right arm's base stands on this block on the table (the IK study of the glide round: from the table's "
                 "height the arm falls 27-34 mm short for the stroke up to the release at z 1.15-1.25 and 109 mm short over the whole "
                 "throw, the retract binding), 0.2 m square, centred on the base, "
                 "its top the base mesh's underside, 0.15 m high; not an air solid; nothing but the base and link1 touches it")
    base_xy = (base_w[:, :2].min(0), base_w[:, :2].max(0))
    plate_h, left_block_h = float(stage.get("plate_h", 0.0)), float(stage.get("left_block_h", 0.0))
    left_level = plate_h + left_block_h                 # R30: the dryer's arm's base on the plate and/or its block
    if abs(float(base_w[:, 2].min()) - (stand_z + left_level)) > 1e-6:
        problems.append(f"the left base's underside is at z = {base_w[:, 2].min():.6f} m, not the table's top {stand_z:.6f} m"
                        + (f" plus its level {left_level:g} m" if left_level else ""))
    if plate_h > 0.0 and abs(float(th.block_h) - plate_h) > 1e-9 and th.block_h < plate_h:
        problems.append(f"the plate is {plate_h:g} m but the {th.name} throw's base stands {th.block_h:g} m up: the thrower is not on the plate")
    plate = block_left = None
    if bench is not None:                               # R32 (d) amended: both bases on the top, their back edges on its near edge
        if not inside_local(frame, base_w[:, :2], *top, tol=BENCH_EDGE_TOL):
            problems.append("the left base's footprint is not on the table's top (R32 (d))")
        if not inside_local(frame, rb_v[:, :2], *top, tol=BENCH_EDGE_TOL):
            problems.append("the right base's footprint is not on the table's top (R32 (d))")
    if plate_h > 0.0 and bench is None:                 # one box under both bases, 0.10 m beyond each footprint (R30 (a) family 2)
        rxy0 = np.asarray(pedestal["base_xy_min_m"], float)
        rxy1 = np.asarray(pedestal["base_xy_max_m"], float)
        p_lo = [float(min(rxy0[0], base_xy[0][0]) - 0.10), float(min(rxy0[1], base_xy[0][1]) - 0.10), top_z]
        p_hi = [float(max(rxy1[0], base_xy[1][0]) + 0.10), float(max(rxy1[1], base_xy[1][1]) + 0.10), top_z + plate_h]
        Vp, Fp = box_mesh(p_lo, p_hi)
        if not (np.asarray(top[0][:2]) <= p_lo[:2]).all() or not (np.asarray(p_hi[:2]) <= top[1][:2]).all():
            problems.append("the plate is not on the table's top")
        plate = dict(box_m=[p_lo, p_hi], height_m=plate_h, top_z_m=p_hi[2], table_top_z_m=top_z,
                     collider=dict(obj=stage["plate_obj"], n_vertices=int(len(Vp)), n_triangles=int(len(Fp)),
                                   note="a closed box mesh: a static collider after the table's (no motion); also drawn"),
                     air_solid=False,
                     rule="S8 Task 8a (ruling R30 family 2): the bench's plate under both bases, axis-aligned, 0.10 m beyond each base's "
                          "footprint, height_m high on the table; the thrower's block (if any) stands on it; not an air solid")
    if left_block_h > 0.0:                              # a block under the dryer's arm's base alone (R30 (a) family 3), as the right's
        lx, ly = float(pose["base_p"][0]), float(pose["base_p"][1])
        side_l, note_l = block_side(np.array([lx, ly]), base_xy[0], base_xy[1])
        l_lo = [lx - 0.5 * side_l, ly - 0.5 * side_l, top_z + plate_h]
        l_hi = [lx + 0.5 * side_l, ly + 0.5 * side_l, top_z + plate_h + left_block_h]
        Vl, Fl = box_mesh(l_lo, l_hi)
        over_l = float(max((np.asarray(l_lo[:2]) - base_xy[0]).max(), (base_xy[1] - np.asarray(l_hi[:2])).max()))
        if over_l > BASE_ON_BLOCK_TOL:
            problems.append(f"the left base's footprint overhangs its block's top by {over_l:.6f} m")
        if not (np.asarray(top[0][:2]) <= l_lo[:2]).all() or not (np.asarray(l_hi[:2]) <= top[1][:2]).all():
            problems.append("the left block is not on the table's top")
        block_left = dict(box_m=[l_lo, l_hi], side_m=side_l, height_m=left_block_h, top_z_m=l_hi[2], table_top_z_m=top_z,
                          base_footprint_overhang_m=over_l, base_xy_min_m=[float(x) for x in base_xy[0]], base_xy_max_m=[float(x) for x in base_xy[1]],
                          **({"side_note": note_l} if note_l else {}),
                          collider=dict(obj=stage["left_block_obj"], n_vertices=int(len(Vl)), n_triangles=int(len(Fl)),
                                        note="a closed box mesh: a static collider after the table's (no motion); also drawn"),
                          air_solid=False,
                          rule="S8 Task 8a (ruling R30 family 3): the dryer's arm's base stands on this block on the table, a square centred on "
                               "the base (block_side's rule), height_m high; not an air solid; nothing but the base and link1 touches it")
    if bench is None and (not (base_xy[0] >= [top[0][0], top[0][1]]).all() or not (base_xy[1] <= [top[1][0], top[1][1]]).all()):
        problems.append("the left base is not on the table's top")

    # the dryer: exact distances (a crossing counts as 0)
    Vd, Fd = read_obj(dryer_obj)
    prox_d = Proximity(Vd, Fd)

    def named(res, F, E, owner):
        d, kind, i, j = res
        v = owner_vertex(kind, i, F, E)
        return dict(min_m=float(d), capped=bool(d >= DRYER_CUTOFF - 1e-15), kind=KIND[kind].format(a="left", b="dryer"),
                    link=names[owner[v]] if v >= 0 else "")

    dryer = dict(hand=named(prox_d.distance(Xh, Fh, Eh, cutoff=DRYER_CUTOFF), Fh, Eh, own_h),
                 arm=named(prox_d.distance(Xa, Fa, Ea, cutoff=DRYER_CUTOFF), Fa, Ea, own_a),
                 cutoff_m=DRYER_CUTOFF)
    if dryer["hand"]["min_m"] <= 0.0:
        problems.append("the left hand collider meets the dryer's mesh")

    # the jet's axis downstream of the outlet (S4's rule), exact on the baked faces
    max_x = float(XL[:, 0].max())
    jet_d, jet_f = gtm.jet_axis_distance(XL, FL, x0=outlet_x)
    jet_rec = dict(required_m=JET_KEEP_OUT, outlet_x_m=outlet_x, max_x_m=max_x,
                   downstream_min_m=float(jet_d) if np.isfinite(jet_d) else None,
                   link=names[owner_L[FL[jet_f][0]]] if jet_f >= 0 else "",
                   note="the distance from the jet's axis (y = z = 1 m, along +x) to the faces of the left hand collider and arm "
                        "over their part downstream of x = outlet_x_m; null: nothing of them reaches the outlet plane")
    if stage.get("plume_edge"):                         # R32 (b): the measured edge plus PLUME_MARGIN at each vertex's x, not the fixed radius
        with open(os.path.join(ASSET, stage["plume_edge"])) as f:
            plume = json.load(f)
        down = XL[:, 0] >= outlet_x
        r_ax = np.hypot(XL[:, 1] - gtm.JET_Y, XL[:, 2] - gtm.JET_Z)
        ko = plume_keep_out(plume, XL[:, 0])
        marg = np.where(down, r_ax - ko, np.inf)
        i = int(np.argmin(marg))
        jet_rec.update(rule="R32 (b): every vertex of the left hand collider and arm downstream of the outlet keeps the plume's measured "
                            "edge (%s, the rig's curve) plus %g m from the axis; required_m is S4's fixed radius, no longer this arm's rule"
                            % (stage["plume_edge"], PLUME_MARGIN),
                       plume_edge=stage["plume_edge"], margin_m=PLUME_MARGIN,
                       edge_margin_min_m=(None if not down.any() else float(marg[i])),
                       edge_at=(None if not down.any() else dict(link=names[owner_L[i]], x_m=float(XL[i, 0]), axis_m=float(r_ax[i]),
                                                                  edge_m=float(ko[i] - PLUME_MARGIN), keep_out_m=float(ko[i]))))
        if down.any() and marg[i] < 0.0:
            problems.append(f"the left arm comes within {r_ax[i]:.3f} m of the jet's axis at x = {XL[i, 0]:.3f} m, inside the plume's "
                            f"edge {ko[i] - PLUME_MARGIN:.3f} m plus {PLUME_MARGIN:g} m (R32 (b))")
    elif np.isfinite(jet_d) and jet_d < JET_KEEP_OUT:
        problems.append(f"the left arm comes within {jet_d:.3f} m of the jet's axis downstream of the outlet")

    # the right arm's swept path: its baked collider and arm, keys interpolated, against the left meshes
    dt_h = SIM_DT * HAND_SUBSTEPS
    hand_r, Fr_h = right["hand"]
    arm_r, Fr_a = right["arm"]
    FR = np.vstack([Fr_h, Fr_a + hand_r.shape[1]])
    ER = edges_of(FR)
    prox_L = Proximity(XL, FL)
    tree_L = cKDTree(XL)
    t_end = (len(motion["t"]) - 1) * dt_h
    ts = np.arange(int(round(t_end * RIGHT_PATH_RATE)) + 1) / RIGHT_PATH_RATE
    worst, vv = None, (np.inf, 0.0, -1, -1)
    t1 = time.time()
    for t in ts:
        Y = np.vstack([at(hand_r, dt_h, t), at(arm_r, dt_h, t)]).astype(float)
        dd, ii = tree_L.query(Y)
        k = int(np.argmin(dd))
        if dd[k] < vv[0]:
            vv = (float(dd[k]), float(t), int(ii[k]), k)
        r = prox_L.distance(Y, FR, ER, cutoff=LEFT_CUTOFF)
        if worst is None or r[0] < worst[1][0]:
            worst = (float(t), r, Y)
    t_w, (d_w, kind_w, i_w, j_w), Y_w = worst
    # the links named are the nearest vertex pair's (over all the samples)
    left_link = names[owner_L[vv[2]]]
    right_link = (right["names"][right["owner"][vv[3]]] if vv[3] < hand_r.shape[1]
                  else right["names"][right["owner_a"][vv[3] - hand_r.shape[1]]])
    right_path = dict(min_m=float(d_w), capped=bool(d_w >= LEFT_CUTOFF - 1e-15), t_s=t_w, required_m=RIGHT_KEEP_OUT,
                      vertex_pairs_m=vv[0], vertex_pairs_t_s=vv[1], left_link=left_link, right_link=right_link,
                      sample_hz=RIGHT_PATH_RATE, cutoff_m=LEFT_CUTOFF,
                      note="min_m: the exact mesh distance between the left hand collider and arm (static) and the right "
                           "collider and arm as the scene and the viewer play them (their 50 Hz keys, linear between) over "
                           "the throw's 71 frames, exact below cutoff_m and cutoff_m when capped (then: at least that); "
                           "vertex_pairs_m: the nearest vertex pair over the samples, an upper bound of the distance, and "
                           "the links of that pair")
    log(f"the right arm's path: {len(ts)} samples in {time.time() - t1:.1f} s")
    if d_w < RIGHT_KEEP_OUT:
        problems.append(f"the left arm comes within {d_w:.3f} m of the right arm's path (t = {t_w:.3f} s)")

    # the plane carried by the pinch frame until t_r
    V_plane, F_plane, rec = plane
    sched = gtm.Schedule(motion["home_p"], motion["hold_p"], throw=gtm.throw_of_motion(motion))
    c = np.asarray(motion["pinch_in_plane_m"], float)
    prox_plane = Proximity(V_plane, F_plane)
    tree_plane = cKDTree(V_plane)
    t_r = float(motion["t_release"])
    ts_p = np.arange(int(np.floor(t_r * PLANE_RATE + 1e-9)) + 1) / PLANE_RATE
    wp_, vv_p = None, (np.inf, 0.0)
    t1 = time.time()
    for t in ts_p:
        R, p = sched.carry(float(t))[:2]
        Yp = to_plane(XL, R, p, c)
        dd = tree_plane.query(Yp)[0].min()
        if dd < vv_p[0]:
            vv_p = (float(dd), float(t))
        r = prox_plane.distance(Yp, FL, EL, cutoff=LEFT_CUTOFF)
        if wp_ is None or r[0] < wp_[1]:
            wp_ = (float(t), float(r[0]))
    plane_d = dict(min_m=wp_[1], capped=bool(wp_[1] >= LEFT_CUTOFF - 1e-15), t_s=wp_[0], vertex_pairs_m=vv_p[0],
                   vertex_pairs_t_s=vv_p[1], sample_hz=PLANE_RATE, cutoff_m=LEFT_CUTOFF,
                   note="the plane's rest mesh carried by the pinch frame until t_r, against the left hand collider and arm: "
                        "min_m exact below cutoff_m (at least that when capped), vertex_pairs_m the nearest vertex pair, "
                        "an upper bound")
    log(f"the plane's path: {len(ts_p)} samples in {time.time() - t1:.1f} s")
    plane_min = 0.02
    if stage is not STAGE_S4:                           # R33: the rig stage's rule, recorded
        plane_min = PLANE_LEFT_MIN_RIG
        plane_d.update(required_m=PLANE_LEFT_MIN_RIG,
                       rule="S8 Task 8d, ruling R33: the carried plane >= required_m from the left hand and arm before the release (the shell-only "
                            "run's exact contact check is the proof; S5's and phase 2's 0.10 m was a plausibility margin)")
    if wp_[1] < plane_min:
        problems.append(f"the left arm comes within {wp_[1]:.3f} m of the plane before t_r (required {plane_min:g} m)")

    # the table: the arm and hand above its top (the base stands on it)
    above = ~np.isin(owner_L, [names.index(n) for n in ("left_base", "left_link1")])
    z_min = float(XL[above, 2].min())
    rig = stage is not STAGE_S4
    table_rec = dict(
        top_box_m=top, top_z_m=top_z, thickness_m=TABLE_THICKNESS, legs_m=legs, leg_m=TABLE_LEG, leg_inset_m=TABLE_LEG_INSET,
        collider=dict(obj=stage["table_obj"], n_vertices=int(len(Vt)), n_triangles=int(len(Ft)),
                      note="a closed box mesh: the scene schema has no box primitive; static (no motion)"),
        floor_z_m=gtm.FLOOR_Z, air_solid=False,
        bases_m=dict(right=[float(x) for x in motion["base_p"]], left=[float(x) for x in pose["base_p"]]),
        left_base_underside_z_m=float(base_w[:, 2].min()), left_base_xy_min_m=[float(x) for x in base_xy[0]],
        left_base_xy_max_m=[float(x) for x in base_xy[1]],
        left_arm_min_z_above_top_m=z_min - top_z,
        rule=("the plan's Global Constraints: x and y 0.3-1.7 m, 0.02 m thick, the top at the pedestal's top z (the right "
              "arm's base mesh's underside, hand_meta.json pedestal.top_z_m, which S4's IK and bake assumed), four legs "
              "drawn only (not collided), the two arm bases on it, not an air solid; the pedestal box of S4 is gone" if not rig else
              "S8 Task 8a (ruling R26): the rig's table, x %g-%g and y %g-%g m, 0.02 m thick, the top at the pedestal's top z (the "
              "right arm's base mesh's underside, the height the IK is built on, unchanged), four legs drawn only (not collided), the "
              "two arm bases on it near one edge, not an air solid" % (*stage["table_x"], *stage["table_y"]))
             + ("" if block is None else "; here the right base stands on a block (the record's `block`) and the table's top is "
                                          "the pedestal's top less its height"))
    if rig:
        table_rec["footprint_note"] = ("the committed table's footprint is x 0.3-1.7, y 0.3-1.7 m (bake_hand.TABLE_X, TABLE_Y); the rig's "
                                       "is bake_hand.RIG_TABLE_X, RIG_TABLE_Y, from the placement study (asset/aero/rig_placement_study.json)")
    if bench is not None:                               # R32 (d) amended: the bench's top turned to the base line replaces the axis-aligned footprint
        table_rec.pop("top_box_m")
        table_rec.pop("footprint_note", None)
        half_pair = 0.5 * float(np.linalg.norm(np.asarray(pose["base_p"][:2]) - np.asarray(motion["base_p"][:2])))
        table_rec.update(
            bench=dict(frame=frame, top_along_m=BENCH_TOP_ALONG, top_across_m=BENCH_TOP_ACROSS, back_half_width_m=bench["back_half_m"],
                       top_local_box_m=top, top_corners_m=bench["top_corners_m"], edge_coincidence=edge_rec,
                       spare_m=dict(base_centres_to_near_edge=bench["back_half_m"], base_plates_to_near_edge=0.0,
                                    base_centres_to_end_along_line=round(0.5 * BENCH_TOP_ALONG - half_pair, 6),
                                    base_plates_to_end_along_line=round(0.5 * BENCH_TOP_ALONG - half_pair - bench["back_half_m"], 6)),
                       note="the bench frame: a along u (the base line, from the thrower to the dryer's arm), b along n (the facing); the top "
                            "from b = -back_half_width_m (the near edge: the base plates' back edges) to top_across_m - back_half_width_m; "
                            "the legs axis-aligned 0.04 m boxes at the turned corners (drawn only)"),
            rule="S8 Task 8d (ruling R32 (d), as the owner amended it): the hand demo's bench top (tool/robot/robot_scene.py) turned to the base "
                 "line with the arms at its EDGE: %g m along the line centred on the pair, %g m across it in the facing direction from its near "
                 "edge, the line through the back edges of the two base plates (%.4f m behind the base centres, the base link's mesh footprint), "
                 "%g m thick with its top at the bases' level (the pedestal's top, the base mesh's underside, as before); no rail plate; four "
                 "legs drawn only; not an air solid" % (BENCH_TOP_ALONG, BENCH_TOP_ACROSS, bench["back_half_m"], TABLE_THICKNESS))
    if z_min < top_z:
        problems.append(f"the left arm's links beyond link1 go {1e3 * (top_z - z_min):.1f} mm below the table's top")

    ph = dict(
        robot="robot/yam_sharpa_left.urdf", pose=stage["pose"],
        hand=dict(obj=stage["hand_obj"], keyframes=stage["hand_kf"], dtype="float32", n_keys=1, fps=1.0 / dt_h,
                  n_vertices=int(len(Vh)), n_triangles=int(len(Fh)), open_edges=oe, nonmanifold_edges=nm,
                  cell_m=LEFT_HAND_CELL, links=links_h,
                  note="a static collider (the scene gives it no motion); the one key is the OBJ's vertices, for the viewer"),
        arm=dict(obj=stage["arm_obj"], keyframes=stage["arm_kf"], dtype="float32", n_keys=1, fps=1.0 / dt_h,
                 cell_m=ARM_CELL, n_vertices=int(len(Va)), n_triangles=int(len(Fa)), links=links_a,
                 note="viewer only (no collider)"),
        base=dict(position_m=[float(x) for x in pose["base_p"]], yaw_deg=float(pose["base_yaw_deg"]),
                  base_T=np.asarray(pose["base_T"], float).tolist()),
        clearance=dict(dryer=dryer, jet_axis=jet_rec, right_arm_path=right_path, plane_until_release=plane_d,
                       table=dict(arm_min_z_above_top_m=z_min - top_z)),
        scene=dict(hand_collider=dict(name="hand_left", type="tri", file=stage["hand_obj"], static=True)))
    meta_rig = None
    if rig:                                        # S8 Task 8a: the stage's dryer is the x1.6 one; the viewer draws it from here
        ph["dryer"] = dict(obj=stage["dryer_obj"], keyframes=stage["dryer_kf"], task=stage["task"],
                           note="the dryer mesh the left hand holds and the scenes collide (gen_dryer.py --scale-factor 1.6 "
                                "--mouth-at-outlet --tag rig --jet-shift ...); the air's dryer is the jet's cylinder of the record's "
                                "`jet` (R25: the jet itself unchanged; R29: translated along its axis)")
        # the rig's arrangement (R25 (a), R29 (b)): the two bases on one line, the dryer's arm's upstream and toward the jet
        rb, lb = np.asarray(motion["base_p"], float), np.asarray(pose["base_p"], float)
        d = lb[:2] - rb[:2]
        meta_rig = dict(
            spacing_m=float(np.linalg.norm(d)), line_angle_from_x_edge_deg=float(np.degrees(np.arctan2(d[1], -d[0]))),
            facing_yaw_deg=float(motion["base_yaw_deg"]), left_facing_yaw_deg=float(pose["base_yaw_deg"]),
            right_base_m=[float(x) for x in rb], left_base_m=[float(x) for x in lb], right_block_h_m=float(th.block_h),
            plate_h_m=plate_h, left_block_h_m=left_block_h, left_level_m=left_level,
            jet=dict(shift_m=jet["shift"], center_m=list(jet["center"]), outlet_x_m=outlet_x, radius_m=jet["radius"],
                     length_m=jet["length"]),
            note="R25 (a) and R29 (b): both bases on the table on one line (the dryer's arm's base spacing_m from the thrower's, "
                 "upstream and toward the jet, the line line_angle_from_x_edge_deg from the x edge), both facing the line's normal "
                 "toward the jet's axis (facing_yaw_deg); the thrower's base is right_base_m less its block (right_block_h_m); the "
                 "jet's cylinder translated along its axis by jet.shift_m (R29 (a)): the dryer mesh's mouth on its outlet, the "
                 "scenes' air source there")
    static = [dict(name="hand_left", type="tri", file=stage["hand_obj"], thickness=0.0, friction=STATIC_FRICTION),
              dict(name="dryer", type="tri", file=stage["dryer_obj"], thickness=0.0, friction=STATIC_FRICTION),
              dict(name="table", type="tri", file=stage["table_obj"], thickness=0.0, friction=STATIC_FRICTION)]
    out = dict(problems=problems, meta_left=ph, meta_table=table_rec, static_colliders=static, hand=(hand_kf, Fh),
               arm=(arm_kf, Fa), table=(Vt, Ft), meta_rig=meta_rig)
    if block is not None:
        static.append(dict(name="block", type="tri", file=block_obj, thickness=0.0, friction=STATIC_FRICTION))
        out.update(meta_block=block, block=(Vb, Fb))
    if plate is not None:                           # R30 family 2
        static.append(dict(name="plate", type="tri", file=stage["plate_obj"], thickness=0.0, friction=STATIC_FRICTION))
        out.update(meta_plate=plate, plate=(Vp, Fp))
    if block_left is not None:                      # R30 family 3
        static.append(dict(name="block_left", type="tri", file=stage["left_block_obj"], thickness=0.0, friction=STATIC_FRICTION))
        out.update(meta_block_left=block_left, block_left=(Vl, Fl))
    return out


def write_left(out_dir, left, stage=STAGE_S4, meta_name="hand_meta.json"):
    """hand_left.obj and its key, arm_left.obj and its key, table_top.obj (the stage's names: S8 Task 8a's rig stage writes
    hand_left_rig.*, arm_left_rig.* and table_top_rig.obj, the record named in the headers its first bake's)."""
    hand_kf, Fh = left["hand"]
    arm_kf, Fa = left["arm"]
    Vt, Ft = left["table"]
    which = "the glide scene's" if stage is STAGE_S4 else "the rig scene's"
    np.save(os.path.join(out_dir, stage["hand_kf"]), hand_kf)
    np.save(os.path.join(out_dir, stage["arm_kf"]), arm_kf)
    write_obj(os.path.join(out_dir, stage["hand_obj"]), hand_kf[0], Fh,
              [f"{which} left hand collider, static ({stage['task']}), tool/plane/bake_hand.py: the hand holding the dryer, "
               "its links decimated and merged", f"metres, the rig's frame; {len(Fh)} triangles; see {meta_name} left"])
    write_obj(os.path.join(out_dir, stage["arm_obj"]), arm_kf[0], Fa,
              [f"{which} left arm for the viewer ({stage['task']}), tool/plane/bake_hand.py: base .. link5, low resolution",
               f"metres, the rig's frame; {len(Fa)} triangles; the key in {stage['arm_kf']}, see {meta_name} left"])
    write_obj(os.path.join(out_dir, stage["table_obj"]), Vt, Ft,
              [f"{which} table top, a static collider ({stage['task']}), tool/plane/bake_hand.py: a closed box mesh",
               f"metres, the rig's frame; {len(Ft)} triangles; see {meta_name} table"])
    if "plate" in left:                             # R30 family 2
        Vp, Fp = left["plate"]
        write_obj(os.path.join(out_dir, stage["plate_obj"]), Vp, Fp,
                  [f"{which} plate under both arms' bases, a static collider (S8 Task 8a, ruling R30; S8 Task 8d, R32 (d): the bench's rail plate "
                   "turned to the base line), tool/plane/bake_hand.py: a closed box mesh",
                   f"metres, the rig's frame; {len(Fp)} triangles; see {meta_name} plate"])
    if "block_left" in left:                        # R30 family 3
        Vl, Fl = left["block_left"]
        write_obj(os.path.join(out_dir, stage["left_block_obj"]), Vl, Fl,
                  [f"{which} block under the dryer's arm's base, a static collider (S8 Task 8a, ruling R30), tool/plane/bake_hand.py: a closed box mesh",
                   f"metres, the rig's frame; {len(Fl)} triangles; see {meta_name} block_left"])


# ------------------------------------------------------------------------------------------------- the glide throw
RIGHT_DRYER_KEEP_OUT = 0.10        # m: the right hand and arm from the dryer's mesh over the whole throw (S5 Task 3's ruling)
PLANE_DRYER_MIN = 0.01             # m: the carried plane from the dryer's mesh (the paper is no robot link: it only must not meet it)
FLIGHT_TABLE_MIN = 0.05            # m: the released plane's ballistic flight from the table (S5 Task 3's ruling: 5 cm)
RIGHT_TABLE_MIN = 0.02             # m: the right arm beyond link1 and the hand above the table's top
RELEASE_SPEED_TOL = 0.10           # the release speed within 10 % of the throw's
FLIGHT_RATE = 400.0                # Hz: the ballistic flight's samples
FLIGHT_TIME = 0.8                  # s after t_r
DRYER_PATH_CUTOFF = 0.25           # m: the right path's distances to the dryer are exact below this


def box_distance(X, lo, hi):
    """The exact distance of the points X [n, 3] to the axis-aligned box [lo, hi] (0 inside)."""
    d = np.maximum(np.maximum(np.asarray(lo, float) - X, X - np.asarray(hi, float)), 0.0)
    return np.linalg.norm(d, axis=1)


def glide_record(res, left, motion, plane, th, log=print, stage=STAGE_S4):
    """What the glide throw adds to the record (`meta["glide"]`; S5 Task 3) and the refusals that go with it, from the bake `res`
    (the collider's and the arm's keys, the strip's keys), the stage `left` (bake_left's result: the table), the `motion`, the
    plane and the throw `th`: the release speed and the thrust's peak acceleration from the strip's 200 Hz keys (the pinch
    frame's 50 Hz keys beside them), the right hand and arm (the baked collider and arm meshes, their keys interpolated at
    RIGHT_PATH_RATE) from the dryer's mesh (RIGHT_DRYER_KEEP_OUT; the stage's dryer, S8 Task 8a), the carried plane from the dryer,
    the right arm and hand above the table, and the released plane's ballistic flight (no air) against the table's box
    (FLIGHT_TABLE_MIN). Returns {"meta": ..., "problems": [...]}."""
    V_plane, F_plane, rec = plane
    problems = []
    dryer_obj = os.path.join(ASSET, stage["dryer_obj"])
    dt_h, dt_s = SIM_DT * HAND_SUBSTEPS, SIM_DT * STRIP_SUBSTEPS
    t_r = float(motion["t_release"])
    sched = gtm.Schedule(motion["home_p"], motion["hold_p"], throw=th)
    c = np.asarray(motion["pinch_in_plane_m"], float)
    t_thrust = [p for p in th.phases if p[0] == "thrust"][0][1]

    # the release from the keys the scene plays
    cen = res["strip_kf"].mean(axis=1)                       # the strip's centroid at each 200 Hz key
    k_r = int(round(t_r / dt_s))
    k0 = int(round(t_thrust / dt_s))
    v_back = (cen[k_r] - cen[k_r - 1]) / dt_s                 # over the last key interval before t_r
    v_after = (cen[k_r + 1] - cen[k_r]) / dt_s                # the keys after t_r continue along release_v
    acc = (cen[k0 + 1:k_r + 2] - 2.0 * cen[k0:k_r + 1] + cen[k0 - 1:k_r]) / dt_s ** 2      # the keys k0 .. k_r
    k_pk = int(np.argmax(np.linalg.norm(acc, axis=1)))
    pinch_dt = 1.0 / float(motion["fps"])
    f0 = int(round(t_thrust / pinch_dt))
    f_r = int(np.flatnonzero(motion["attached"])[-1])
    acc50 = (motion["pinch_p"][f0 + 1:f_r + 1] - 2.0 * motion["pinch_p"][f0:f_r] + motion["pinch_p"][f0 - 1:f_r - 1]) / pinch_dt ** 2
    speed = float(np.linalg.norm(v_back))
    release = dict(
        strip_key=k_r, t_s=t_r, target_speed_m_s=th.end_speed, tolerance=RELEASE_SPEED_TOL,
        speed_m_s=speed, velocity_m_s=[float(x) for x in v_back], velocity_after_m_s=[float(x) for x in v_after],
        analytic_velocity_m_s=[float(x) for x in motion["release_v"]],
        peak_acceleration_m_s2=float(np.linalg.norm(acc[k_pk])), peak_acceleration_at_s=float((k0 + k_pk) * dt_s),
        peak_acceleration_limit_m_s2=th.peak_acc_max,
        pinch_50hz_peak_acceleration_m_s2=float(np.linalg.norm(acc50, axis=1).max()) if len(acc50) else None,
        position_m=[float(x) for x in motion["release_p"]],
        pitch_deg=float(np.degrees(np.arctan2(motion["release_R"][2, 0], np.hypot(motion["release_R"][0, 0], motion["release_R"][1, 0])))),
        note="from the strip's keys (the 200 Hz strip file, the scene's linear interpolation): the centroid's velocity over "
             "the last key interval before t_r, and the second differences of the centroid over the thrust; beside them the "
             "pinch frame's 50 Hz keys")
    if abs(speed - th.end_speed) > RELEASE_SPEED_TOL * th.end_speed:
        problems.append(f"the release speed from the strip's keys is {speed:.3f} m/s, not {th.end_speed:g} +- "
                        f"{100 * RELEASE_SPEED_TOL:g} %")
    if th.peak_acc_max is not None and release["peak_acceleration_m_s2"] > th.peak_acc_max:
        problems.append(f"the thrust's peak acceleration from the strip's keys is {release['peak_acceleration_m_s2']:.2f} m/s^2, "
                        f"above {th.peak_acc_max:g}")

    # the right hand and arm against the dryer's mesh over the throw
    Vd, Fd = read_obj(dryer_obj)
    prox_d = Proximity(Vd, Fd)
    tree_d = cKDTree(Vd)
    hand_r, Fr_h = res["hand"]
    arm_r, Fr_a = res["arm"]
    FR = np.vstack([Fr_h, Fr_a + hand_r.shape[1]])
    ER = edges_of(FR)
    t_end = (len(motion["t"]) - 1) * dt_h
    ts = np.arange(int(round(t_end * RIGHT_PATH_RATE)) + 1) / RIGHT_PATH_RATE
    worst, vv = None, (np.inf, 0.0, -1)
    t1 = time.time()
    for t in ts:
        Y = np.vstack([at(hand_r, dt_h, t), at(arm_r, dt_h, t)]).astype(float)
        dd, _ = tree_d.query(Y)
        k = int(np.argmin(dd))
        if dd[k] < vv[0]:
            vv = (float(dd[k]), float(t), k)
        r = prox_d.distance(Y, FR, ER, cutoff=DRYER_PATH_CUTOFF)
        if worst is None or r[0] < worst[1]:
            worst = (float(t), float(r[0]))
    link_v = (res["names"][res["owner"][vv[2]]] if vv[2] < hand_r.shape[1]
              else res["names"][res["owner_a"][vv[2] - hand_r.shape[1]]])
    right_dryer = dict(min_m=worst[1], t_s=worst[0], capped=bool(worst[1] >= DRYER_PATH_CUTOFF - 1e-15),
                       required_m=RIGHT_DRYER_KEEP_OUT, vertex_pairs_m=vv[0], vertex_pairs_t_s=vv[1],
                       vertex_pairs_link=link_v, sample_hz=RIGHT_PATH_RATE, cutoff_m=DRYER_PATH_CUTOFF,
                       note="the exact mesh distance between the baked right collider and arm (their keys interpolated "
                            "linearly, as the scene and the viewer play them) and the dryer's mesh, over the throw; the arm "
                            "mesh is clustered at ARM_CELL, which rounds its surface by up to half a cell; vertex_pairs: "
                            "the nearest vertex pair (an upper bound) and its link")
    log(f"the right arm and hand from the dryer's mesh: {len(ts)} samples in {time.time() - t1:.1f} s")
    if worst[1] < RIGHT_DRYER_KEEP_OUT:
        problems.append(f"the right hand or arm comes within {worst[1]:.3f} m of the dryer (t = {worst[0]:.3f} s)")

    # the plane carried by the pinch frame against the dryer's mesh
    ts_p = np.arange(int(np.floor(t_r * PLANE_RATE + 1e-9)) + 1) / PLANE_RATE
    best = (np.inf, 0.0)
    for t in ts_p:
        R, p = sched.carry(float(t))[:2]
        Xw = (V_plane - c) @ R.T + p
        d = prox_d.distance(Xw, F_plane, cutoff=DRYER_PATH_CUTOFF)[0]
        if d < best[0]:
            best = (float(d), float(t))
    plane_dryer = dict(min_m=best[0], t_s=best[1], required_m=PLANE_DRYER_MIN, sample_hz=PLANE_RATE,
                       note="the plane's rest mesh carried by the pinch frame until t_r against the dryer's mesh (mid-surface "
                            "distance: the contact offsets xi + d_hat are 0.15 mm)")
    if best[0] < PLANE_DRYER_MIN:
        problems.append(f"the carried plane comes within {best[0]:.4f} m of the dryer (t = {best[1]:.3f} s)")

    # the right arm and hand above the table
    top_z = float(left["meta_table"]["top_z_m"])
    names = res["names"]
    skip = [names.index(n) for n in ("right_base", "right_link1")]
    above = ~np.isin(res["owner_a"], skip)
    z_arm, z_hand = float(arm_r[:, above, 2].min()), float(hand_r[:, :, 2].min())
    right_table = dict(arm_min_above_top_m=z_arm - top_z, hand_min_above_top_m=z_hand - top_z, required_m=RIGHT_TABLE_MIN,
                       note="the right arm's links beyond link1 (the baked arm mesh) and the hand collider, over their keys, "
                            "against the table's top (the base and link1 stand on it)")
    if min(z_arm, z_hand) - top_z < RIGHT_TABLE_MIN:
        problems.append(f"the right arm or hand comes within {min(z_arm, z_hand) - top_z:.3f} m of the table's top")
    # S5 Task 4b: the block under the right base: the arm beyond link1 and the hand from its box (the base and link1 stand on it)
    block_rec = left.get("meta_block")
    right_block = None
    if block_rec is not None:
        if block_rec.get("turned"):                                       # R32 (d): the block turned to the facing on the bench
            dist_block = lambda X: turned_box_distance(X, block_rec["frame"], *block_rec["box_local_m"])
        else:
            dist_block = lambda X: box_distance(X, *block_rec["box_m"])
        d_arm = float(dist_block(arm_r[:, above].reshape(-1, 3).astype(float)).min())
        d_hand = float(dist_block(hand_r.reshape(-1, 3).astype(float)).min())
        right_block = dict(arm_min_m=d_arm, hand_min_m=d_hand, required_m=RIGHT_TABLE_MIN,
                           note="the exact distance of the baked arm's vertices beyond link1 and of the hand collider's, over their "
                                "keys, to the block's box (the base and link1 stand on it)")
        if min(d_arm, d_hand) < RIGHT_TABLE_MIN:
            problems.append(f"the right arm or hand comes within {min(d_arm, d_hand):.3f} m of the block")

    # R32 (d): the bench's plate under the bases: the right arm beyond link1 and the hand from its turned box
    bench_t = left["meta_table"].get("bench")
    plate_rec = left.get("meta_plate") if bench_t else None
    right_plate = None
    if plate_rec is not None:
        fr, p_lo, p_hi = bench_t["frame"], *plate_rec["box_local_m"]
        d_arm_p = float(turned_box_distance(arm_r[:, above].reshape(-1, 3).astype(float), fr, p_lo, p_hi).min())
        d_hand_p = float(turned_box_distance(hand_r.reshape(-1, 3).astype(float), fr, p_lo, p_hi).min())
        right_plate = dict(arm_min_m=d_arm_p, hand_min_m=d_hand_p, required_m=RIGHT_TABLE_MIN,
                           note="the exact distance of the baked arm's vertices beyond link1 and of the hand collider's, over their keys, to "
                                "the bench's rail plate (the base and link1 stand on it; R32 (d))")
        if min(d_arm_p, d_hand_p) < RIGHT_TABLE_MIN:
            problems.append(f"the right arm or hand comes within {min(d_arm_p, d_hand_p):.3f} m of the plate")

    # the released plane, ballistic (no air), against the table's box (turned to the base line on the bench, R32 (d)), the plate and the floor
    R_r, p_r, v_r, _ = sched.carry(t_r)
    if bench_t:
        lo, hi = bench_t["top_local_box_m"]
        fr = bench_t["frame"]
        dist_top = lambda Xw: turned_box_distance(Xw, fr, lo, hi)
        over_top = lambda Xw: (lambda L: ((L[:, 0] >= lo[0]) & (L[:, 0] <= hi[0]) & (L[:, 1] >= lo[1]) & (L[:, 1] <= hi[1])).any())(bench_local(Xw, fr))
    else:
        (lo, hi), _legs = table_stage(top_z, stage["table_x"], stage["table_y"])
        dist_top = lambda Xw: box_distance(Xw, lo, hi)
        over_top = lambda Xw: ((Xw[:, 0] >= lo[0]) & (Xw[:, 0] <= hi[0]) & (Xw[:, 1] >= lo[1]) & (Xw[:, 1] <= hi[1])).any()
    taus = np.arange(int(FLIGHT_TIME * FLIGHT_RATE) + 1) / FLIGHT_RATE
    gap, gap_b, gap_p, xmin, zmin, xc = (np.zeros(len(taus)) for _ in range(6))
    over = np.zeros(len(taus), bool)
    for i, tau in enumerate(taus):
        Xw = (V_plane - c) @ R_r.T + p_r + v_r * tau + 0.5 * gtm.G * tau * tau
        gap[i], xmin[i], zmin[i], xc[i] = dist_top(Xw).min(), Xw[:, 0].min(), Xw[:, 2].min(), Xw[:, 0].mean()
        over[i] = over_top(Xw)
        if block_rec is not None:
            gap_b[i] = dist_block(Xw).min()
        if plate_rec is not None:
            gap_p[i] = turned_box_distance(Xw, bench_t["frame"], *plate_rec["box_local_m"]).min()
    i_land = int(np.argmax(zmin <= gtm.FLOOR_Z)) if (zmin <= gtm.FLOOR_Z).any() else len(taus) - 1
    gap, gap_b, gap_p, xmin, zmin, xc, over = (v[:i_land + 1] for v in (gap, gap_b, gap_p, xmin, zmin, xc, over))
    i_gap = int(np.argmin(gap))
    if bench_t:
        i_tail = int(np.argmax(~over)) if (~over).any() else None
        far = dict(footprint_left_at_s=None if i_tail is None else float(taus[i_tail]),
                   lowest_vertex_above_top_when_footprint_left_m=None if i_tail is None else float(zmin[i_tail] - hi[2]))
    else:
        i_tail = int(np.argmax(xmin >= hi[0])) if (xmin >= hi[0]).any() else None
        far = dict(far_edge_x_m=float(hi[0]), tail_passes_far_edge_at_s=None if i_tail is None else float(taus[i_tail]),
                   lowest_vertex_above_top_when_tail_passes_m=None if i_tail is None else float(zmin[i_tail] - hi[2]))
    flight = dict(
        min_gap_m=float(gap[i_gap]), min_gap_at_s=float(taus[i_gap]), required_m=FLIGHT_TABLE_MIN, **far,
        centre_x_at_landing_m=float(xc[-1]), landing_at_s=float(taus[i_land]), lowest_vertex_at_end_m=float(zmin[-1]),
        note="the plane's rest mesh carried by the release state (R_r, p_r, v_r) and falling under gravity, no air: the closest "
             "any vertex comes to the table's box from t_r until the lowest vertex reaches the floor plane, and the lowest "
             "vertex's height above the table's top when the whole plane has passed the table's far edge"
             + (" (R32 (d): the bench's top turned to the base line; the edge is left when no vertex is over its footprint)" if bench_t else ""))
    if gap[i_gap] < FLIGHT_TABLE_MIN:
        problems.append(f"the plane's ballistic flight comes within {gap[i_gap]:.3f} m of the table")
    flight_plate = None
    if plate_rec is not None:
        i_gp = int(np.argmin(gap_p))
        flight_plate = dict(min_gap_m=float(gap_p[i_gp]), min_gap_at_s=float(taus[i_gp]), required_m=FLIGHT_TABLE_MIN,
                            note="the same ballistic flight (no air) against the bench's rail plate (R32 (d))")
        if gap_p[i_gp] < FLIGHT_TABLE_MIN:
            problems.append(f"the plane's ballistic flight comes within {gap_p[i_gp]:.3f} m of the plate")
    flight_block = None
    if block_rec is not None:
        i_gb = int(np.argmin(gap_b))
        flight_block = dict(min_gap_m=float(gap_b[i_gb]), min_gap_at_s=float(taus[i_gb]), required_m=FLIGHT_TABLE_MIN,
                            note="the same ballistic flight (no air) against the block's box")
        if gap_b[i_gb] < FLIGHT_TABLE_MIN:
            problems.append(f"the plane's ballistic flight comes within {gap_b[i_gb]:.3f} m of the block")
    glide = dict(
        throw=th.to_dict(), release=release, right_arm_dryer=right_dryer, carried_plane_dryer=plane_dryer,
        right_arm_table=right_table, flight_over_table=flight,
        jet_axis=dict(required_m=th.jet_keep_out, s4_required_m=gtm.JET_KEEP_OUT,
                      note="the arm links' keep-out from the jet's axis: this throw's and S4's; the measurement is in "
                           "%s (arm_to_jet_axis)" % th.report_file))
    if right_block is not None:
        glide.update(right_arm_block=right_block, flight_over_block=flight_block)
    if right_plate is not None:
        glide.update(right_arm_plate=right_plate, flight_over_plate=flight_plate)
    return dict(meta=glide, problems=problems)


def check_left_files(left, out_dir, stage=STAGE_S4):
    """The left hand, left arm and table files the glide bake does not write (the S4 bake did): they must be what bake_left
    produces, since the record refers to them. Returns the problems."""
    problems = []
    for name, arr in ((stage["hand_kf"], left["hand"][0]), (stage["arm_kf"], left["arm"][0])):
        path = os.path.join(out_dir, name)
        if not os.path.isfile(path):
            problems.append(f"{path} does not exist: run tool/plane/bake_hand.py (the S4 bake) first")
        elif np.load(path).shape != arr.shape or np.abs(np.load(path).astype(float) - arr.astype(float)).max() > 1e-6:
            problems.append(f"{path} is not what the stage bake produces")        # (to a few float32 ulps: BLAS)
    path = os.path.join(out_dir, stage["table_obj"])
    if not os.path.isfile(path):
        problems.append(f"{path} does not exist: run tool/plane/bake_hand.py (the S4 bake) first")
    else:
        V, F = read_obj(path)
        Vt, Ft = left["table"]
        if V.shape != Vt.shape or not np.allclose(V, Vt, rtol=0, atol=1e-6) or not np.array_equal(F, Ft):
            problems.append(f"{path} is not the table the stage bake produces")
    return problems


# ------------------------------------------------------------------------------------------------- output
def write_obj(path, X, F, header):
    with open(path, "w", encoding="ascii", newline="\n") as o:      # plain ASCII: OBJ readers differ on encodings
        for line in header:
            o.write(f"# {line}\n")
        for v in np.asarray(X, np.float32).tolist():            # the float32 key 0, exactly
            o.write("v %r %r %r\n" % tuple(v))
        for f in np.asarray(F) + 1:
            o.write("f %d %d %d\n" % tuple(f))


def write_block(out_dir, left, out):
    """The block under the right base (introduced in S5 Task 4b): out["block_obj"], a closed box mesh, the static collider after the
    table's; its header names the task of the throw's bake, out["block_task"] ("S5" if the throw gives none)."""
    Vb, Fb = left["block"]
    write_obj(os.path.join(out_dir, out["block_obj"]), Vb, Fb,
              [f"the {out['throw']} scene's block under the right arm's base, a static collider ({out.get('block_task', 'S5')}), tool/plane/bake_hand.py: a "
               "closed box mesh",
               f"metres, the rig's frame; {len(Fb)} triangles; see {out['meta']} block"])


def write(out_dir, res, out=OUT_S4):
    """The right arm's files of `out` (OUT_S4, OUT_GLIDE, OUT_GLIDE2, OUT_GLIDE3) into out_dir."""
    os.makedirs(out_dir, exist_ok=True)
    hand_kf, F = res["hand"]
    arm_kf, Fa = res["arm"]
    m = res["meta"]
    np.save(os.path.join(out_dir, out["hand_kf"]), hand_kf)
    np.save(os.path.join(out_dir, out["arm_kf"]), arm_kf)
    np.save(os.path.join(out_dir, out["strip_kf"]), res["strip_kf"])
    which = {"s4": "the teaser's", "glide": "the glide throw's (S5 Task 3)",
             "glide2": "the glide2 throw's (S5 Task 4b)", "glide3": "the glide3 throw's (S5 Task 4c)"}.get(
        out["throw"], f"the {out['throw']} throw's ({out.get('task', 'S8 Task 7a')})")
    write_obj(os.path.join(out_dir, out["hand_obj"]), hand_kf[0], F,
              [f"{which} hand collider (S4 sec. 2), tool/plane/bake_hand.py: the hand's links decimated and merged",
               f"metres, the rig's frame, t = 0; {len(F)} triangles; keys in {out['hand_kf']}, see {out['meta']}"])
    write_obj(os.path.join(out_dir, out["arm_obj"]), arm_kf[0], Fa,
              [f"{which} arm for the viewer (S4 sec. 2), tool/plane/bake_hand.py: base .. link5, low resolution",
               f"metres, the rig's frame, t = 0; {len(Fa)} triangles; keys in {out['arm_kf']}, see {out['meta']}"])
    with open(os.path.join(out_dir, out["meta"]), "w", encoding="ascii", newline="\n") as f:
        json.dump(m, f, indent=1)
        f.write("\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--throw", choices=sorted(OUTS), default="s4",
                    help="which throw to bake: s4 (the default: throw_motion.npz -> hand_right*.*, plane_held_kf.npy, "
                         "hand_meta.json) or glide (S5 Task 3: throw_motion_glide.npz -> the *_glide files, "
                         "hand_meta_glide.json; the stage's files are S4's and are checked, not written) or glide2 (S5 Task 4b: "
                         "throw_motion_glide2.npz -> the *_glide2 files, hand_meta_glide2.json and block_glide2.obj) or glide3 "
                         "(S5 Task 4c: throw_motion_glide3.npz -> the *_glide3 files, hand_meta_glide3.json and block_glide3.obj) or "
                         "cross_h100 .. cross_h109 (S8 Task 7a: throw_motion_cross_<tag>.npz -> the *_cross_<tag> files, "
                         "plane_held_cross_<tag>_stage_kf.npy, hand_meta_cross_<tag>.json and block_cross_<tag>.obj for the three on a block) "
                         "or rig_h093, rig_h097, rig_h100, rig_h106 (S8 Task 8a: throw_motion_rig_<tag>.npz -> the *_rig_<tag> files, "
                         "plane_held_rig_<tag>_stage_kf.npy, hand_meta_rig_<tag>.json, and the rig's stage hand_left_rig.*, arm_left_rig.*, "
                         "table_top_rig.obj from dryer_arm_pose_rig.npz and dryer_rig.obj)")
    ap.add_argument("--motion", default=None, help="the throw's motion (default asset/aero/ the throw's file)")
    ap.add_argument("--plane", default=PLANE, help="the plane's record (default asset/aero/plane_a4.json)")
    ap.add_argument("--urdf", default=URDF, help="the robot (default asset/aero/robot/yam_sharpa_right.urdf)")
    ap.add_argument("--out", default=ASSET, help="the output directory (default asset/aero); nothing is written when "
                                                 "a check refuses")
    ap.add_argument("--left-pose", default=None, help="the left arm's pose holding the dryer (default "
                                                      "asset/aero/dryer_arm_pose.npz, the rig throws' dryer_arm_pose_rig.npz; the stage "
                                                      "is baked only when it exists)")
    ap.add_argument("--left-urdf", default=LEFT_URDF, help="the left robot (default asset/aero/robot/yam_sharpa_left.urdf)")
    ap.add_argument("--no-left", action="store_true", help="bake the right arm's throw alone (no stage; S4's only)")
    a = ap.parse_args(argv)
    out = OUTS[a.throw]
    stage = out.get("stage", STAGE_S4)
    if a.motion is None:
        a.motion = os.path.join(ASSET, out["motion"])
    if a.left_pose is None:
        a.left_pose = os.path.join(ASSET, stage["pose"])
    if a.throw != "s4" and (a.no_left or not os.path.isfile(a.left_pose)):
        ap.error(f"the {a.throw} throw is baked with the stage (the left arm, the dryer, the table): drop --no-left and give "
                 f"a --left-pose that exists")
    t0 = time.time()

    def log(msg):
        print(msg, flush=True)

    V, Fp, rec = load_plane(a.plane)
    motion = load_motion(a.motion)
    res = bake(motion, (V, Fp, rec), load_visuals(a.urdf), log, out)
    if res["problems"]:
        log("REFUSED (nothing written):\n  " + "\n  ".join(res["problems"]))
        return 1
    left = glide = None
    writes_stage = a.throw == "s4" or not stage["write_with_s4_only"]        # S4's bake writes S5's stage; a rig bake the rig's
    if not a.no_left and os.path.isfile(a.left_pose):
        with np.load(a.left_pose) as z:
            pose = {k: z[k] for k in z.files}
        left = bake_left(pose, load_visuals(a.left_urdf), res, motion, (V, Fp, rec), log, block_obj=out.get("block_obj"), stage=stage)
        problems = list(left["problems"])
        if a.throw != "s4":
            if not writes_stage:
                problems += check_left_files(left, ASSET, stage)
            if not problems:
                glide = glide_record(res, left, motion, (V, Fp, rec), gtm.throw_of_motion(motion), log, stage=stage)
                problems += glide["problems"]
        if problems:
            log("REFUSED (nothing written):\n  " + "\n  ".join(problems))
            return 1
        res["meta"]["left"] = left["meta_left"]
        res["meta"]["table"] = left["meta_table"]
        if "meta_block" in left:
            res["meta"]["block"] = left["meta_block"]
        if left.get("meta_rig"):                    # S8 Task 8a: the rig's arrangement and its jet (R25 (a), R29)
            res["meta"]["rig"] = left["meta_rig"]
            res["meta"]["jet"] = left["meta_rig"]["jet"]
        if left.get("meta_plate"):
            res["meta"]["plate"] = left["meta_plate"]
        if left.get("meta_block_left"):
            res["meta"]["block_left"] = left["meta_block_left"]
        res["meta"]["scene"]["static_colliders"] = left["static_colliders"]
        if glide is not None:
            res["meta"]["glide"] = glide["meta"]
    c = res["meta"]["clearance"]
    d = res["meta"]["decimation"]
    log(f"the strip until t_r: >= {1e3 * c['strip']['min_m']:.3f} mm from its faces (t = {c['strip']['t_s']:.3f} s, "
        f"{c['strip']['link']}); required {1e3 * CLEAR_MIN:.1f} mm")
    log(f"the plane until t_r: >= {1e3 * c['plane_until_release']['min_m']:.3f} mm "
        f"(t = {c['plane_until_release']['t_s']:.3f} s, {c['plane_until_release']['link']}); falling freely after t_r: "
        f">= {1e3 * c['plane_free_fall']['min_m']:.3f} mm (t = {c['plane_free_fall']['t_s']:.3f} s, "
        f"{c['plane_free_fall']['link']})")
    log(f"the floor >= {c['floor']['min_m']:.4f} m (frame {c['floor']['frame']}), the dryer >= "
        f"{c['dryer']['min_m']:.4f} m (frame {c['dryer']['frame']}); the strip in the hold: "
        f"{1e3 * d['strip_clearance_in_hold_m']['source_meshes']:.3f} mm on the source meshes, "
        f"{1e3 * d['strip_clearance_in_hold_m']['collider']:.3f} mm on the collider")

    def relative(path):
        path = os.path.abspath(path)
        try:
            rel = os.path.relpath(path, ASSET)
        except ValueError:                             # another drive
            rel = ".."
        return rel.replace(os.sep, "/") if not rel.startswith("..") else path

    for key, path in (("motion", a.motion), ("plane", a.plane), ("robot", a.urdf)):    # the inputs actually read
        res["meta"][key] = relative(path)
    if left is not None:
        res["meta"]["left"]["robot"], res["meta"]["left"]["pose"] = relative(a.left_urdf), relative(a.left_pose)
    write(a.out, res, out)
    names = [out["hand_obj"], out["hand_kf"], out["strip_kf"], out["arm_obj"], out["arm_kf"], out["meta"]]
    if left is not None and "block" in left:
        write_block(a.out, left, out)
        names.append(out["block_obj"])
    if left is not None:
        if writes_stage:
            write_left(a.out, left, stage, "hand_meta.json" if a.throw == "s4" else out["meta"])
            names += [stage["hand_obj"], stage["hand_kf"], stage["arm_obj"], stage["arm_kf"], stage["table_obj"]]
            names += ([stage["plate_obj"]] if "plate" in left else []) + ([stage["left_block_obj"]] if "block_left" in left else [])
        cl = left["meta_left"]["clearance"]
        jet = cl["jet_axis"]
        log(f"the left hand holds the dryer: collider {1e3 * cl['dryer']['hand']['min_m']:.2f} mm from its mesh "
            f"({cl['dryer']['hand']['link']}), the arm {1e3 * cl['dryer']['arm']['min_m']:.1f} mm; the jet's axis: "
            + (f">= {jet['downstream_min_m']:.3f} m" if jet["downstream_min_m"] is not None else "nothing of it reaches the "
               f"outlet plane (x <= {jet['max_x_m']:.3f} m)")
            + f"; the right arm's path >= {cl['right_arm_path']['min_m']:.3f} m (nearest vertex pair "
              f"{cl['right_arm_path']['vertex_pairs_m']:.3f} m at t = {cl['right_arm_path']['vertex_pairs_t_s']:.2f} s); "
              f"the plane until t_r >= {cl['plane_until_release']['min_m']:.3f} m (vertex pair "
              f"{cl['plane_until_release']['vertex_pairs_m']:.3f} m); the table: the arm "
              f"{1e3 * cl['table']['arm_min_z_above_top_m']:.1f} mm above its top")
    if glide is not None:
        g = glide["meta"]
        r = g["release"]
        log(f"the release from the strip's keys: {r['speed_m_s']:.4f} m/s (target {r['target_speed_m_s']:g} +- "
            f"{100 * r['tolerance']:g} %), the thrust's peak acceleration {r['peak_acceleration_m_s2']:.2f} m/s^2 at "
            f"t = {r['peak_acceleration_at_s']:.3f} s (limit {r['peak_acceleration_limit_m_s2']}); the right hand and arm "
            f"{g['right_arm_dryer']['min_m']:.3f} m from the dryer (t = {g['right_arm_dryer']['t_s']:.2f} s), the carried "
            f"plane {g['carried_plane_dryer']['min_m']:.3f} m; the right arm {1e3 * g['right_arm_table']['arm_min_above_top_m']:.0f} mm "
            f"and hand {1e3 * g['right_arm_table']['hand_min_above_top_m']:.0f} mm above the table; the ballistic flight "
            f"{g['flight_over_table']['min_gap_m']:.3f} m from the table at the closest "
            f"(t_r + {g['flight_over_table']['min_gap_at_s']:.2f} s)")
        if "right_arm_block" in g:
            rb = g["right_arm_block"]
            log(f"the block under the right base: the arm beyond link1 {rb['arm_min_m']:.3f} m and the hand {rb['hand_min_m']:.3f} m "
                f"from its box, the ballistic flight {g['flight_over_block']['min_gap_m']:.3f} m from it")
    log(f"wrote {a.out}: {', '.join(names)} in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
