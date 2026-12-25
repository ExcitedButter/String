#!/usr/bin/env python
"""The teaser's scenes (S4 §3): the coupled teaser, the shell-only throw and the plane's free fall, written from the
plane's record (asset/aero/plane_a4.json), the bake's record (asset/aero/hand_meta.json) and the numbers of the plan's
Global Constraints (doc/aero-s4-implementation-plan.md).

    uv run --project tool/plane python tool/plane/gen_teaser_scene.py              # -> app/config/aero/teaser.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --no-air     # -> .../teaser_shell_only.json (dt 2.5 ms)
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --freefall   # -> .../plane_freefall.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --all        # the three
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --air-panels all   # the teaser, the air on every triangle
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --launch-set       # S5 Task 2: launch_e1.json .. launch_e3.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --launch --launch-tag e4 --launch-point 1,1,1.25 --domain-tiles 7,2,2 --clip-mass 1.94   # S5 E4: launch_e4.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --jet-set       # S8 phase 0: jet_launch_p0, _p10, _p20, _p10z.json (doc/aero-s8-jet-launch.md)
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --jet-launch 10 --jet-tag p10 [--launch-point X,Y,Z] [--hold-until T]   # one of them
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --cross-set     # S8 phase 1: cross_h100, _h103, _h106, _h109, _h100_u6.json and their key files (doc/aero-s8-jet-cross.md)
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --cross-launch --cross-tag h100 [--cross-hold X,Y,Z] [--cross-heading DEG] [--cross-dryer-speed U] [--cross-hold-extra S]   # one of them
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --glide --all     # S5 Task 3: teaser_glide.json, teaser_glide_shell_only.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --glide --domain-tiles 7,2,2   # S5 Task 4: the same teaser_glide.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --glide2 --all    # S5 Task 4b: teaser_glide2.json, teaser_glide2_shell_only.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --glide3 --all    # S5 Task 4c: teaser_glide3.json (7 x 3 x 2 m), teaser_glide3_shell_only.json
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --cross-stage-set  # S8 phase 2: teaser_cross_h100 .. _h109.json and their shell-only twins (doc/aero-s8-jet-cross.md sec. 5)
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --cross-stage --cross-tag h103   # one hold's two scenes
    uv run --project tool/plane python tool/plane/gen_teaser_scene.py --freefall --clip-mass 1.94   # plane_freefall_clip.json

The scenes (contact_solver's scene schema, doc/al-ipc-implementation-spec.md §5.3, §5.7-§5.9, and S2's box scene,
src/air/README.md). Metres, seconds, Z up, the rig's frame; the asset files are named relative to the asset directory
(`aero/...`, resolved by the parser through CS_ASSET_PATH).

- teaser.json: the plane (a cloth body: paper, plane_a4.json's material and contact friction, the contact thickness
  5e-5 m: half the paper's, see plane_contact_offset) at its t = 0 pose, the
  bake's (the pinch frame at home, unrotated: its held strip is key 0 of plane_held_kf.npy), with the held strip as a
  dirichlet entry riding plane_held_kf.npy (200 Hz keys, `substeps` 1) until `release_time` t_r = 0.95 s; the hand as a
  keyframed triangle collider (hand_right.obj, hand_right_kf.npy: 50 Hz keys, `substeps` 4); the floor plane at
  z = floor_z; contact as the card shuffle's (app/config/card_shuffle.json) with d_hat 1e-4 (ruling R13) and K_min = --k-min
  (default 2: the user's ruling of 2026-10-07, K_min 1-2 found fine; the other scenes keep 6), and the inner tolerances
  newton.increment_velocity_tol 3e-6 and linear_solver.rel_tol = --rel-tol (default 1e-4, a visualization-quality linear
  solve: the user's ruling of 2026-10-07; the other scenes keep 1e-8); the air (S2's box scene: the teaser's 4 x 2 x 2 m
  domain of app/config/air/dryer_alone.json, the floor `neumann` and the five other sides `open`, still air, the dryer at
  (0.6, 1, 1) with its dye, rho 1.2, `fine_level` (default 4, dx_b 7.8125 mm: the user's ruling of 2026-10-07; L_b 5
  before) and `flowmap_stride` from the arguments, `band_cells` 2, 4 particles per cell seeded in the band and the
  nozzle, `particle_life` 0.05 s, a dump every 4 frames, the air's ledger) and the coupling (S3 §5's defaults but h0 =
  --h0, by default S3 §3.4's step cap at the fine level, the CFL bound at the band's cell for v_max = 20 m/s,
  0.5 dx_b / 20 m/s, rounded down to three significant digits: 1.95e-4 s at L_b 4, 9.76e-5 at 5, 4.88e-5 at 6; S3 §5's
  4.9e-5 s is that rule at L_b 6, rounded up; Task 5 review M7). dt 5 ms, 400 frames (2 s). The air
  couples to part of the plane (S4 Task 7, Task 5 round 3): the plane body's `air_triangles` are the [first_triangle,
  n_triangles] ranges of the panels of --air-panels (plane_a4.json's `panels`, contiguous runs of the OBJ's faces; default
  one keel layer, keel_right, and the wings, so that the six flap panels and keel_left ride in the shell uncoupled: the
  flaps' wedge-shaped gaps to the wings sealed the air into pockets in round 1, doc/aero-s4-teaser.md sec. 3.2.4, and the
  slot between the keel's two layers, 6 mm at most, in round 2, sec. 3.3; both under two cells at L_b 5), sorted,
  adjacent ranges merged; `--air-panels all`, or every panel named, writes no key (the air on every triangle). The
  comment names the coupled panels and gives round 1's reason when the panels left out are exactly the six flaps, rounds
  1 and 2's when they are the six flaps and one keel layer, a neutral sentence otherwise.
- teaser_shell_only.json (--no-air): the same scene without `air`, `coupling` and the body's `air_triangles` (the
  shell-only throw, S4 §4 item 3),
  stepped at `simulation.dt` = --dt, default 2.5 ms, 800 frames: cs_run's step is simulation.dt, and at 5 ms the held
  strip moves 5.5 mm (1.1 mesh edges) per step in the thrust and a near-flat keel crease collapses in one step (Task 4
  fix round 5; S3 follow-up F2). The keys stay the bake's (the strip's at 200 Hz, the hand's at 50 Hz): their `substeps`
  are the key intervals over dt (2 and 8 at 2.5 ms), which must be whole. The coupled teaser keeps dt 5 ms as its output
  frame, its step being the air's CFL step (h0 1.95e-4 s), and the free fall keeps 5 ms.
- plane_freefall.json (--freefall): the plane alone (no hand, no strip, no floor plane) in its rest attitude (its own
  frame unrotated: the keel's bottom edge down along x, the wings up, as it sits in the hand at t = 0), its lowest
  point 0.3 m above the floor level, falling freely for 0.5 s (100 frames; it passes the floor level after 0.25 s, so
  the run has no floor to land on: S4 §4 item 2 is a free fall).

- S5 Task 2 (doc/aero-s5-glide-plan.md, Rulings 1 and 4; doc/aero-s4-teaser.md sec. 6.1): the nose clip and the hand-free launch.
  --clip-mass GRAMS gives the plane body a `mass_scale` (contact_solver's per-face-range key, src/scene/scene_desc.h: the mass of
  the ranges' faces times a factor, in the shell's lumped masses and in the coupling's areal density): GRAMS of extra mass spread
  by area over the plane's nose zone, every triangle (of any panel) whose centroid is within --clip-zone (default 40 mm) of the
  nose, as one factor 1 + GRAMS / (the zone's own mass); --clip-flaps adds the six flap panels whole, so that --clip-zone 60
  --clip-flaps is the plan's recipe (the flaps and the front 60 mm of the keel and wings, which put the extra mass 62 mm behind the
  nose on average and need 3.15 g, not 1-2 g, to reach 40 %). The generator prints the centre of mass before and after, from the
  mesh and the factors, and the grams that reach 42 % and 40 % of the length from the nose. A clipped S4 scene is written as
  <name>_clip.json (the committed scenes never carry a clip). The launch scene (--launch; --launch-set writes the three of the
  experiments E1 no clip, E2 the clip, E3 the clip and the dryer): the plane alone (no hand, no strip) with its centre (the
  uniform-density centroid of its sheet) at (1, 1, 1) m in its throw attitude (its own frame unrotated) pitched 5 deg nose up,
  initial_velocity 2.8 m/s along its pitched nose, (2.789, 0, 0.244) m/s (the brief said "along +x", horizontal, which starts the plane
  at an angle of attack of 5 deg as the staged throw does; here it starts at zero angle of attack on a path climbing at 5 deg: a
  declared deviation, doc/aero-s4-teaser.md sec. 6.1.4), the floor plane, the teaser's air box at fine_level 5 with the dryer (or, --no-dryer,
  without the solid and the nozzle seed: still air), coupling.h0 9.8e-5 s, K_min 2, rel_tol 1e-4, flowmap_stride 1, the skin
  mask, 300 frames of 5 ms (1.5 s), dump_stride 4, written to s5/launch/<tag>.
  E4 (S5 after Task 4; doc/aero-s4-teaser.md sec. 6.1.12) is E3 with two changes, both options of --launch: --launch-point X,Y,Z puts the
  sheet's centre at another point than (1, 1, 1) m (25 cm higher, (1, 1, 1.25) m: above the plume) and --domain-tiles NX,NY,NZ gives the
  air a longer box (7 x 2 x 2 m, so that the open layer does not end the flight at 0.935 s): launch_e4.json is
  `--launch --launch-tag e4 --launch-point 1,1,1.25 --domain-tiles 7,2,2 --clip-mass 1.94` (the velocity, the pitch and every other
  number are E3's; the launch set keeps its point and its 4 m box).

All three turn on the shell's penetration sweep (logging.debug_check_penetration; the S4 validations' "no
penetration").

The glide throw's scenes (S5 Task 3; --glide): the stage's teaser with the glide throw (hand_meta_glide.json: the keys of the
*_glide files, release_time 1.05 s) and the nose clip of CLIP_GRAMS (the clip plane; --clip-mass 0 takes it off):
teaser_glide.json, the staged coupled scene (2.4 s: 480 frames of 5 ms; L_b 5, coupling.h0 9.8e-5 s, K_min 2, rel_tol 1e-4,
flowmap_stride 1, the skin mask, dump_stride 4: the glide round's settings; the air box is 7 x 2 x 2 m, GLIDE_DOMAIN_TILES, which
S5 Task 4 widened from S4's 4 x 2 x 2 m so that the flight and the landing fit: a glide ratio of 3.85-4.3 from the release at
(1.35, 1, 1.10) m lands near x 5.3-5.8 m, and the air refuses a sheet whose band reaches the open x+ side's layer, 0.0625 m + 8 mm
inside the box's end; `--domain-tiles NX,NY,NZ` sets another box for the teaser, `--domain-tiles 7,2,2` writes the same bytes with
--glide), and teaser_glide_shell_only.json, its validation without air (2 s of 1 ms steps: at 2.8 m/s the held strip
moves 2.8 mm per step, 0.56 of the mesh's 5 mm edge; S3's F2 snapped the keel crease at 1.1 edges per step and plane-only thrust
tests of S5 Task 3 at 2.5 ms, 1.4 edges at the release speed, did so at 1.8 to 2.1 m/s while 1 ms held). Their output is
s5/teaser_glide and s5/teaser_glide_shell_only; S4's scenes are not touched.

The glide2 throw's scenes (S5 Task 4b; --glide2): the glide round's second staged run, the same scenes with the glide2 throw
(hand_meta_glide2.json: the keys of the *_glide2 files, release_time 1.05 s; the release ALONG THE NOSE at 2.8 m/s from (1.35, 1, 1.25)
m, 25 cm above the jet's axis, the right arm's base on a block 0.15 m high) and the same clip plane, settings and 7 x 2 x 2 m box:
teaser_glide2.json (output s5/teaser_glide2) and teaser_glide2_shell_only.json (s5/teaser_glide2_shell_only). The block is a fourth
static collider, `block` (hand_meta_glide2.json scene.static_colliders, block_glide2.obj), after the table's; --check prints its
`--box` among the arguments a run without the colliders needs, and names it among the colliders the viewer draws from the run.

The glide3 throw's scenes (S5 Task 4c; --glide3): the glide round's third staged run, the same scenes with the glide3 throw
(hand_meta_glide3.json: the keys of the *_glide3 files, release_time 1.05 s; the glide2 throw 0.5 m to the +y side of the jet's axis: the
release ALONG THE NOSE at 2.8 m/s from (1.35, 1.5, 1.25) m, 25 cm above the axis and 0.5 m beside it, the right arm's base at (1.25, 1.12, 0.55)
on its block) and the same clip plane and settings, in a 7 x 3 x 2 m air box, GLIDE3_DOMAIN_TILES (a vertex of the plane must stay below y = 2.930 m, the open y+ side's layer and
the band's margin inside the 3 m: 1.43 m from the release's y; the staged run took the plane to y 2.452 m, 0.48 m inside that limit, while a
2 m box's limit, y = 1.930 m, is 0.43 m from the release and was crossed 1.0 s into the flight): teaser_glide3.json (output s5/teaser_glide3) and teaser_glide3_shell_only.json
(s5/teaser_glide3_shell_only). The block is the fourth static collider, as for glide2 (block_glide3.obj). --domain-tiles still sets another box;
the other glide throws keep their 7 x 2 x 2 m.

The staged crossing scenes (S8 phase 2, Task 7a; --cross-stage --cross-tag <tag> for one hold, --cross-stage-set for the four;
doc/aero-s8-jet-cross.md sec. 5, rulings R16-R19): the glide3 scenes' form with the crossing throw cross_<tag> of gen_throw_motion.py
(the glide3 throw's record at the crossing scan's hold H = (1, 0.65, z_H), turned by a heading of 20 deg about H's vertical, the arm's
base at (1.506, 0.430, z_H - 0.60) with the yaw 110 on a block z_H - 1.00 high, none for h100), from hand_meta_cross_<tag>.json (the
keys of the *_cross_<tag> files; the strip's plane_held_cross_<tag>_stage_kf.npy, whose first 231 keys are the hand-free scan's
plane_held_cross_<tag>_kf.npy to 1e-12 m, the bake's record strip.hand_free, checked again here: the staged throw is the measured one;
release_time 1.05 s; the plane's body rotated [0, 0, 20] with its strip at key 0; the right hand collider at 50 Hz; the left hand, the
dryer, the table and, for h103-h109, the block as the static colliders), in the crossing scenes' 7 x 4 x 2 m box (CROSS_DOMAIN_TILES)
with the dryer at 12 m/s (ramp 0.1 s), at the crossing scenes' settings (the glide family's: L_b 5, coupling.h0 9.8e-5 s, K_min 2,
rel_tol 1e-4, flowmap_stride 1, the skin mask, the clip of 1.94 g, dump_stride 4), so that the hand-free and the staged runs differ in
the set alone: teaser_cross_<tag>.json (480 frames of 5 ms, the output s8/stage/<tag>) and teaser_cross_<tag>_shell_only.json (2000
frames of 1 ms, s8/stage/<tag>_shell_only). Both are written at once (no --all needed). --check over a directory that holds them
compares them with the generator's bytes (check_cross_stage_files; none is committed since S8's cleanup, COMMITTED_S8_SCENES);
--cross-stage(-set) --check builds and checks them and prints the
viewer's arguments per hold, writing nothing. The settings are rulings: --fine-level, --k-min, --h0, --rel-tol, --dt, --air-panels,
--clip-* and --domain-tiles are refused with them (check_cross_stage refuses a scene that strays anyway).

The rig scenes (S8 phase 3, Task 8a; --rig-stage --cross-tag <tag> for one hold, --rig-stage-set for the four; doc/aero-s8-jet-cross.md
sec. 6, rulings R25-R27): the staged crossing scenes' form with the rig's set - the two arms' bases side by side on one line 0.5334 m
apart facing the same way (the hand demo's bench), the thrower's base where the placement study put it (gen_throw_motion.rig_throw,
asset/aero/rig_placement_study.json), the dryer mesh at 1.6 times its S5 scale with its mouth on the outlet plane (dryer_rig.obj; the
jet's cylinder translated along its axis by the record's shift, R29, the radius, length, speed and ramp unchanged), the left arm's new pose and hand (hand_left_rig.obj), the rig's table (table_top_rig.obj) - at the depths z_H 0.93, 0.97
, 1.00 and 1.06 (RIG_Z_H), from hand_meta_rig_<tag>.json (the keys of the *_rig_<tag> files; the strip's plane_held_rig_<tag>_stage_kf.npy, whose
first 231 keys are the scan's plane_held_cross_h100_kf.npy shifted by RIG_DZ in z to 1e-12 m, the bake's record strip.hand_free, checked
again here: the staged throw is the measured one, R27), in the crossing scenes' box and settings: teaser_rig_<tag>.json (480 frames of
5 ms, the output s8/rig/<tag>) and teaser_rig_<tag>_shell_only.json (2000 frames of 1 ms, s8/rig/<tag>_shell_only). --check alone also
reads the committed pair (check_rig_stage_files); the settings are rulings, as for the staged crossing scenes.

S8's cleanup (Task 9, the owner's choice of the demo, 2026-11-04): of S8's scenes only rig_h100's pair is committed
(COMMITTED_S8_SCENES: teaser_rig_h100.json and teaser_rig_h100_shell_only.json); the jet-launch set, the crossing scan, the staged
crossing scenes and the rig's other holds were removed with their assets and media, and their modes stay as code (they write their
scenes into --out-dir). --check alone requires the committed S8 scenes in app/config/aero and checks every scene of the families
present there, as before.

The stage (S5 Task 1; the teaser and the shell-only throw, not the free fall). The throwing arm stands on a table and the
other arm holds the dryer: after the right hand's keyframed collider the scenes carry three STATIC triangle colliders
(no `motion`: the scene schema has no box primitive, doc/al-ipc-implementation-spec.md section 5.3, so the table's top is
a 12-triangle box mesh), the entries of hand_meta.json `scene.static_colliders` that tool/plane/bake_hand.py writes:
`hand_left` (the left hand, tool/plane/pose_dryer_arm.py's grasp of the dryer's handle), `dryer` (tool/plane/gen_dryer.py's
mesh on the air's dryer cylinder) and `table` (x and y 0.3-1.7 m, 0.02 m thick, its top at the pedestal's top z =
0.4063 m, which is what the right arm's IK and bake assumed). The arms are not colliders (nothing touches them) and the
table's legs are not collided: they are only drawn. The air does not see any of them (the air's dryer is the cylinder).
`--check` builds and checks the scenes (all three unless one is chosen), writes nothing, and prints the arguments that
draw the stage in aero_view: the arms' keyframed meshes, the legs, the floor; the colliders come from the run's bgeo.

The floor. One constant, floor_z (--floor-z, default 0.0625 m), is the shell's floor plane and the free fall's
reference, and it must be the air's floor: the top of the `z-` NEUMANN layer, one cell of `coarse_level` thick
(0.125 m / 2^coarse_level; src/air/README.md, The floor), which the air section fixes. A scene in which they disagree
is refused (exit 2, nothing written; Review Focus 5), whichever of the three is written.

The checks before anything is written (SceneError otherwise): the floor; every key known to the parser that reads it (a
mirror of src/scene/scene_desc.cpp's strict key sets, and of the box scene's keys in src/air/README.md), with the
parsers' cross-key rules (a release in seconds or in frames, never both; coupling.min_sweeps <= k_max); the files the
scene names exist below the asset directory, the keyframes' vertex counts match their selection or collider and
cover the run (ceil(frames / substeps) + 1 keys), the strip's selection is plane_a4.json's (sorted and unique, the
keys' column order) and its key 0 is the placed rest strip (1e-9 m); the plane's contact offset and the contact's d_hat
are the ones the bake's clearances assumed (hand_meta.json clearance.xi_m and d_hat_m). The binaries' own parsers are the
final word:
`cs_run <scene> --frames 1` for the shell-only scenes, `aero_run teaser.json --check` for the coupled one. The output is
deterministic (the same arguments write the same bytes).
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import gen_throw_motion as gtm  # noqa: E402  (the floor and the dryer the motion and the bake used; numpy at import)

ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
ASSET_ROOT = os.path.join(ROOT, "asset")             # CS_ASSET_PATH: the scene names its files relative to it
ASSET = os.path.join(ASSET_ROOT, "aero")
CONFIG = os.path.join(ROOT, "app", "config", "aero")
OUTPUTS = {"teaser": "teaser.json", "shell_only": "teaser_shell_only.json", "freefall": "plane_freefall.json"}
# S5 Task 3: the glide throw's scenes (the staged coupled scene and its shell-only validation), from hand_meta_glide.json
GLIDE_OUTPUTS = {"teaser": "teaser_glide.json", "shell_only": "teaser_glide_shell_only.json"}
GLIDE_META = "hand_meta_glide.json"
# S5 Task 4b: the glide2 throw's scenes, from hand_meta_glide2.json
GLIDE2_OUTPUTS = {"teaser": "teaser_glide2.json", "shell_only": "teaser_glide2_shell_only.json"}
GLIDE2_META = "hand_meta_glide2.json"
# S5 Task 4c: the glide3 throw's scenes, from hand_meta_glide3.json
GLIDE3_OUTPUTS = {"teaser": "teaser_glide3.json", "shell_only": "teaser_glide3_shell_only.json"}
GLIDE3_META = "hand_meta_glide3.json"
GLIDES = {"glide": (GLIDE_OUTPUTS, GLIDE_META), "glide2": (GLIDE2_OUTPUTS, GLIDE2_META),
          "glide3": (GLIDE3_OUTPUTS, GLIDE3_META)}    # by the throw's name
GLIDE_DURATION = {"teaser": 2.4, "shell_only": 2.0}     # s: the coupled run is 480 frames of 5 ms (the release is at 1.05 s and the
                                                       # flight needs the time after it), the shell-only validation 2 s of 1 ms

# ---- the Global Constraints' numbers (doc/aero-s4-implementation-plan.md) ----
FLOOR_Z = gtm.FLOOR_Z                                 # 0.0625 m: the air's floor at coarse_level 1, the shell's plane
DT = 0.005                                           # simulation.dt: the output frame (the coupled step is the CFL's)
DURATION = 2.0                                       # s: the teaser and the shell-only throw
FRAMES = int(round(DURATION / DT))                   # 400
SHELL_ONLY_DT = 0.0025                               # the shell-only throw's step (Task 4 fix round 5: S3 follow-up F2)
GLIDE_SHELL_ONLY_DT = 0.001                          # the glide throw's: the held strip moves up to 2.8 m/s x 1 ms = 2.8 mm per step
                                                     # (0.56 of the mesh's 5 mm edge); at 2.5 ms the keel snapped through at 1.8-2.1 m/s
                                                     # (4.6-5.3 mm per step) in S5 Task 3's plane-only thrust tests, and held at 1 ms
GRAVITY = [0.0, 0.0, -9.81]
FREEFALL_FRAMES = 100                                # 0.5 s (S4 §4 item 2)
FREEFALL_DROP = 0.3                                  # m: the plane's lowest point above the floor level at t = 0
FINE_LEVEL = 4                                       # L_b 4, dx_b 7.8125 mm (the user's ruling of 2026-10-07; L_b 5
                                                     # before: S2's benchmark, doc/aero-s2-measurements.md §6.7)
TEASER_K_MIN = 2                                     # the teaser's contact.K_min (the user's ruling of 2026-10-07: K_min
                                                     # 1-2 found fine); the other scenes keep CONTACT's 6
TEASER_H0 = 1.95e-4                                  # the teaser's coupling.h0 at FINE_LEVEL, h0_rule(4): S3 §3.4's
                                                     # cap 0.5 dx_b / 20 m/s at L_b 4 (1.953e-4 s), rounded down (the
                                                     # user's ruling of 2026-10-07; COUPLING's 4.9e-5 is the rule at L_b 6)
TEASER_REL_TOL = 1e-4                                # the teaser's linear_solver.rel_tol (the user's ruling of
                                                     # 2026-10-07: visualization quality); the others keep 1e-8
FLOWMAP_STRIDE = 1                                   # decided 2026-10-06 (S4 Task 5): S2 §6.7 (the step 28-34 % cheaper,
                                                     # the impulse without a phase pattern, the jet's momentum flux not
                                                     # inflated by 19-45 %) and S3's V4 (half the sweeps per step)
COARSE_LEVEL = 1                                     # S2's scenes; the z- layer (the floor) is one such cell thick
DOMAIN_TILES = (4, 2, 2)                             # the air box in level-0 tiles of 1 m (the domain is nx x ny x nz m): S4's teaser and the
                                                     # launch scenes' 4 x 2 x 2 m (app/config/air/dryer_alone.json's)
GLIDE_DOMAIN_TILES = (7, 2, 2)                       # the staged glide round's (S5 Task 4, the controller's ruling after Task 3): a glide
                                                     # ratio of 3.85-4.3 from the release at (1.35, 1.0, 1.10) m lands near x 5.3-5.8 m, too
                                                     # close to a 6 m box's nose limit of 5.93 m (the open layer 0.0625 m and the band's
                                                     # 2 cells of L_b 5 inside the end); the 7 m box's is 6.93 m
GLIDE3_DOMAIN_TILES = (7, 3, 2)                      # the glide3 throw's (S5 Task 4c, the controller's ruling): the plane flies at y 1.5, beside the
                                                     # jet (y = 1), and drifts +y; the open y+ side's limit for a vertex is y 2.930 m in a 3 m box
                                                     # (the 0.0625 m layer and the band's 2 cells of L_b 5 inside): 1.43 m from the release's y, and 0.48 m
                                                     # beyond the largest y of the run of Task 4c (2.452 m); a 2 m box's limit, y 1.930 m, is 0.43 m from the
                                                     # release and the plane crosses it at 2.055 s
GLIDE_TILES = {"glide": GLIDE_DOMAIN_TILES, "glide2": GLIDE_DOMAIN_TILES, "glide3": GLIDE3_DOMAIN_TILES}    # the glide family's boxes
DUMP_STRIDE = 4                                      # 100 air dumps over 400 frames (and frame 0)
RHO = 1.2
BAND_CELLS = 2
PARTICLES_PER_CELL = 4
PARTICLE_LIFE = 0.05
SEED = ["band", "nozzle"]
DRYER = {"shape": "cylinder", "center": [0.6, 1.0, 1.0], "axis": [1.0, 0.0, 0.0], "radius": 0.02, "length": 0.15,
         "outlet": {"speed": 12.0, "ramp": 0.1}, "intake": True, "dye": True}
AIR_PANELS = ("keel_right", "wing_right", "wing_left")   # S4 Task 5 round 3: the air couples to one keel layer and the
                                                     # wings; the six flaps (their gaps sealed pockets in round 1) and
                                                     # keel_left (the keel's slot sealed pockets in round 2) ride uncoupled
FLOOR_FRICTION = 0.5                                 # the card shuffle's floor (the paper's 0.3: a pair coefficient 0.39)
CONTACT = {                                          # the card shuffle's (app/config/card_shuffle.json), K_min 6, and
    # d_hat 1e-4 (ruling R13: at the card's 2e-4 the rest pairs near the creases popped them open; Task 4)
    "enable": True, "d_hat": 1e-4, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9,
    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
    "inversion_free": "off", "self_collision_default": False,
    "friction": {"enable": True, "eps_v": 3.162e-05, "normal_force": "paper"},
    "drop_parallel_edge_pairs": False}
NEWTON = {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12, "batched": True},
          "early_accept_velocity_tol": 0.0, "increment_velocity_tol": 3e-6}
LINEAR_SOLVER = {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-8, "max_iters": 10000,
                 "check_interval": 8, "graph": True, "fused": True, "fused_max_rows": 65536}
COUPLING = {"h0": 4.9e-5, "beta": {"rule": "sheet_mass", "alpha": 1.0}, "tau_min": 1e-3, "eps_r": 1e-2, "eps_a": 1e-6,
            "k_max": 8, "min_sweeps": 1, "snapshot": "when_needed", "n_redo": 3, "c_s": 2.0, "probe_stride": 20,
            "resolve_warm": True, "resolve_from_iterate": False, "ledger_csv": "ledger.csv"}

# ---- S5 Task 2 (doc/aero-s5-glide-plan.md, Rulings 1 and 4): the nose clip and the hand-free launch scenes ----
CLIP_ZONE_M = 0.040                                  # the clip's nose zone: every triangle (of any panel) whose centroid is
                                                     # within this of the nose, in the plane's frame
CLIP_GRAMS = 1.94                                    # the launch set's clip: the grams that put the centre of mass at 40 %
                                                     # of the length from the nose with the zone above (clip_grams_for)
CLIP_TARGET_FRACTION = 0.40                          # the centre of mass at this fraction of the length from the nose
CLIP_BOUND_FRACTION = 0.42                           # Ruling 1: at most 42 %
RECIPE_ZONE_M = 0.060                                # the plan's recipe zone: the flap panels whole and the front 60 mm of
                                                     # the keel and wings (clip_flaps=True with this zone)
LAUNCH_FINE_LEVEL = 5                                # the glide runs' L_b (the plan's Global Constraints): dx_b 3.906 mm
LAUNCH_H0 = 9.8e-5                                   # coupling.h0 at L_b 5 (0.5 dx_b / 20 m/s is 9.766e-5 s)
LAUNCH_DURATION = 1.5                                # s: 300 frames of 5 ms
LAUNCH_POSITION = (1.0, 1.0, 1.0)                    # m: the plane's centre (the uniform-density centroid of its sheet)
LAUNCH_SPEED = 2.8                                   # m/s along the pitched nose (the brief said along +x: see launch_pose)
LAUNCH_PITCH_DEG = 5.0                               # nose up
LAUNCH_SET = (("E1", 0.0, False), ("E2", None, False), ("E3", None, True))   # tag, clip grams (None: --clip-mass), dryer
LAUNCH_OUTPUT = "launch.json"                        # --launch's file (the set's are launch_e1.json .. launch_e3.json)
# ---- S8 phase 0 (doc/aero-s8-jet-launch.md): the plane held at rest by its keel strip in the dryer's jet, released with no velocity
JET_HOLD_S = 0.5                                     # s: the strip's release_time (the jet is developed at the plane by then)
JET_DOMAIN_TILES = (7, 2, 2)                         # the jet scenes' air box (E4's): the plane may travel several metres after the release
JET_POINT = (0.95, 1.0, 1.0)                         # m: the sheet's centre, on the dryer's axis (tail about 0.13 m ahead of the outlet)
JET_SET = (("p0", JET_POINT, 0.0), ("p10", JET_POINT, 10.0), ("p20", JET_POINT, 20.0),
           ("p10z", (0.95, 1.0, 1.05), 10.0))        # tag, the sheet's centre, pitch (deg, nose up): the plan's section 1 table
JET_OUTPUT = "jet_launch_%s.json"                    # --jet-launch's file for a tag
# ---- S8 phase 1 (doc/aero-s8-jet-cross.md): the plane thrown through the jet, the glide throw's schedule turned by a heading
CROSS_DOMAIN_TILES = (7, 4, 2)                       # R9: the heading and the plane's own left turn put the landing near y 2.9-3.0 m
CROSS_HOLD = (1.00, 0.65, 1.00)                      # m: the pinch frame's hold point H (the -y side of the jet's axis; z_H the depth knob)
CROSS_HEADING = 20.0                                 # deg: the throw turned about the vertical through H, from +x toward +y (R6)
CROSS_DRYER_SPEED = 12.0                             # m/s: the outlet's speed (DRYER's)
CROSS_DURATION = 2.4                                 # s: 480 frames of DT (the extended hold adds its seconds)
CROSS_THROW = gtm.GLIDE2                             # the demo's throw (S5's glide2 numbers: the reach 0-0.5 s, hold 0.5-0.7, thrust 0.7-1.05)
CROSS_PINCH_NPZ = "throw_motion_glide3.npz"          # pinch_in_plane_m (the strip's grip point in the plane's frame) is read from it
CROSS_KEY_HZ = 200                                   # the keys' rate: 1 / DT
CROSS_KEY_TAIL = 0.1                                 # s: keys run this far past the release (the stepper holds the last key)
CROSS_OUTPUT = "cross_%s.json"                       # a scene's file for a tag
CROSS_KEYS = "plane_held_cross_%s_kf.npy"            # and its key file (asset/aero)
CROSS_DEPTH = {      # the plan's section 1 table (the depth column and where the plane is in the plume at the crossing)
    "h100": "no block (the table), z_c about 1.05 m: the whole plane in 2.5-3.5 m/s, the core's upper half",
    "h103": "a 0.03 m block, z_c about 1.08 m: the keel in 1.5-2.6 m/s, the wings in 0.6-1.4",
    "h106": "a 0.06 m block, z_c about 1.11 m: the keel in 0.6-1.4 m/s, the wings in 0.2-0.6, the plume's edge",
    "h109": "a 0.09 m block, z_c about 1.14 m: the keel in 0.2-0.5 m/s, the wings above the plume, a graze",
    "h100_u6": "no block, z_c about 1.05 m: the core's upper half of a jet at half speed (about 1.2-1.7 m/s)"}
CROSS_SET = (("h100", (1.00, 0.65, 1.00), 20.0, 12.0, 0.0), ("h103", (1.00, 0.65, 1.03), 20.0, 12.0, 0.0),
             ("h106", (1.00, 0.65, 1.06), 20.0, 12.0, 0.0), ("h109", (1.00, 0.65, 1.09), 20.0, 12.0, 0.0),
             ("h100_u6", (1.00, 0.65, 1.00), 20.0, 6.0, 0.6))     # tag, hold point H, heading (deg), dryer speed (m/s), hold extra (s)
# ---- S8 phase 2 (doc/aero-s8-jet-cross.md sec. 5, R16-R19): the staged crossing scenes, the glide3 scenes' form at the four holds
CROSS_STAGE_TAGS = ("h100", "h103", "h106", "h109")           # R16: the four 12 m/s holds of CROSS_SET (not the 6 m/s run)
CROSS_STAGE_OUTPUT = {"teaser": "teaser_cross_%s.json", "shell_only": "teaser_cross_%s_shell_only.json"}
CROSS_STAGE_META = "hand_meta_cross_%s.json"                  # the bake's record (tool/plane/bake_hand.py --throw cross_<tag>)
CROSS_STAGE_KEYS = "plane_held_cross_%s_stage_kf.npy"         # the staged strip's keys: their first keys are CROSS_KEYS's (R18's proof)
CROSS_STAGE_OUT_DIR = "s8/stage/%s"                           # the coupled run's output directory; the shell-only's gets _shell_only
CROSS_STAGE_TOL = 1e-12                                       # m: the staged keys against the hand-free scan's (R18)
for _tag in CROSS_STAGE_TAGS:        # the family of build_scene (glide_family): the throw's name, its scene files by kind, its record
    GLIDES["cross_" + _tag] = ({k: v % _tag for k, v in CROSS_STAGE_OUTPUT.items()}, CROSS_STAGE_META % _tag)
    GLIDE_TILES["cross_" + _tag] = CROSS_DOMAIN_TILES
# S8 phase 3 (Task 8a; doc/aero-s8-jet-cross.md sec. 6, rulings R25-R27): the rig's staged scenes, R19's form with the new set (the x1.6
# dryer, the left arm's new pose and hand, the rig's table, the right hand and arm of the rig's base) at the depths z_H 0.93, 0.97 and
# 1.00; the proof (R27): the strip's first keys equal the scan's h100 keys shifted by RIG_DZ in z
RIG_STAGE_TAGS = ("h093", "h097", "h100", "h106")
RIG_Z_H = {"h093": 0.93, "h097": 0.97, "h100": 1.00, "h106": 1.06}       # m: the hold heights (R25 (c); h106 R29 (e))
RIG_PROOF = {"h093": (CROSS_KEYS % "h100", -0.07), "h097": (CROSS_KEYS % "h100", -0.03), "h100": (CROSS_KEYS % "h100", 0.0),
             "h106": (CROSS_KEYS % "h106", 0.0)}             # the proof's reference per depth: the scan's key file and the z shift (R27)
RIG_DZ = {t: v[1] for t, v in RIG_PROOF.items()}
RIG_HAND_FREE = CROSS_KEYS % "h100"                          # the proof's reference of the scan's depths: plane_held_cross_h100_kf.npy
RIG_STAGE_OUTPUT = {"teaser": "teaser_rig_%s.json", "shell_only": "teaser_rig_%s_shell_only.json"}
RIG_STAGE_META = "hand_meta_rig_%s.json"                     # the bake's record (tool/plane/bake_hand.py --throw rig_<tag>)
RIG_STAGE_KEYS = "plane_held_rig_%s_stage_kf.npy"
RIG_STAGE_OUT_DIR = "s8/rig/%s"                              # the coupled run's output directory; the shell-only's gets _shell_only
RIG_LEFT_FILES = dict(hand_left="hand_left_rig.obj", dryer="dryer_rig.obj", table="table_top_rig.obj")   # the rig stage's static colliders
COMMITTED_S8_SCENES = ("teaser_rig_h100.json", "teaser_rig_h100_shell_only.json")   # S8's committed scenes after its cleanup (Task 9:
                                                                                        # the owner's demo, rig_h100); --check requires them
RIG_PAIR_SPACING = 0.5334                                    # m: the two bases' distance along the base line (R25 (a): the hand demo's
                                                             # bench, tool/robot/robot_scene.py); the controller's ruling may set another
for _tag in RIG_STAGE_TAGS:
    GLIDES["rig_" + _tag] = ({k: v % _tag for k, v in RIG_STAGE_OUTPUT.items()}, RIG_STAGE_META % _tag)
    GLIDE_TILES["rig_" + _tag] = CROSS_DOMAIN_TILES
del _tag


def h0_rule(fine_level):
    """The teaser's default coupling.h0 at fine_level: S3 §3.4's step cap, the CFL bound at the band's cells for v_max
    about 20 m/s (1.7 times the dryer's 12 m/s), 0.5 dx_b / 20 m/s with dx_b = 0.125 m / 2^fine_level, rounded down to
    three significant digits: 1.95e-4 s at L_b 4, 9.76e-5 at 5, 4.88e-5 at 6 (Task 5 review M7)."""
    x = 0.5 * (0.125 / 2 ** fine_level) / 20.0
    e = math.floor(math.log10(x)) - 2
    return float(f"{math.floor(x / 10.0 ** e)}e{e}")


def plane_contact_offset(plane):
    """The plane body's contact `thickness` in the scenes: half the paper's thickness (plane_a4.json's
    contact.thickness, 1e-4 m), 5e-5 m (the ruling of Task 4 fix round 2). contact_solver reads a body's `thickness`
    as each of its vertices' offset (src/scene/scene.cpp; a cloth body's default is half its material's thickness)
    and a pair's offset xi as the sum of its two primitives' (src/contact/contact_system.cu: vthick + tthick, the
    two edges' for an edge-edge pair). So two layers' mid-surfaces stay xi = 1e-4 m apart (the paper's thickness),
    an active pair is driven to xi + d_hat = 0.2 mm, and the hand (a collider of thickness 0) meets the paper's face,
    xi = 5e-5 m: the offset the bake's clearances assume (hand_meta.json clearance.xi_m, checked)."""
    return 0.5 * float(plane["contact"]["thickness"])


def paper_material(plane):
    """The scenes' material entry for the paper, from plane_a4.json's material block (relax_plane.py uses it too)."""
    mat = plane["material"]
    return {"model": mat["model"], "mu_mem": float(mat["mu_mem"]), "nu": float(mat["nu"]),
            "density": float(mat["density"]), "thickness": float(mat["thickness"]), "k_bend": float(mat["k_bend"])}


# ---- the parsers' keys: src/scene/scene_desc.cpp (strict; "_" keys are comments) and the box scene (src/air/README.md)
MOTION_KEYS = {"type", "axis", "center", "deg_per_second", "velocity", "rate", "start_frame", "end_frame",
               "start_time", "end_time", "substeps", "file"}
PLACEMENT_KEYS = {"move_to_origin", "scale", "rotation", "translation"}
SHELL_KEYS = {
    "": {"simulation", "contact", "newton", "linear_solver", "materials", "bodies", "colliders", "planes", "spheres",
         "contact_table", "logging", "coupling", "air"},
    "simulation": {"dt", "frames", "gravity", "output_dir", "save_bgeo", "save_every"},
    "contact": {"enable", "d_hat", "epsilon", "K_min", "max_outer_iters", "decay_factor", "decay_remove_threshold",
                "mu_mode", "mu_scale", "mu_fixed", "alpha_lower_bound", "toi_tie_tolerance", "stall", "ccd",
                "inversion_free", "self_collision_default", "exclude_one_ring_pairs", "drop_parallel_edge_pairs",
                "toi_filter_domain", "friction"},
    "contact.stall": {"iters", "alpha", "mu_factor", "d_hat_factor", "max_adaptations"},
    "contact.ccd": {"s", "max_iter", "float_screen", "rebuild_quality_ratio"},
    "contact.friction": {"enable", "eps_v", "normal_force"},
    "newton": {"inner_max_iters", "line_search", "early_accept_velocity_tol", "increment_velocity_tol"},
    "newton.line_search": {"max_halvings", "energy_tolerance", "batched"},
    "linear_solver": {"type", "preconditioner", "rel_tol", "max_iters", "check_interval", "graph", "fused",
                      "fused_max_rows"},
    "material": {"model", "E", "nu", "density", "snh_lambda_reparam", "mu_mem", "thickness", "k_bend",
                 "bending_hessian"},
    "body": {"name", "type", "file", "material", "initial_velocity", "thickness", "friction", "self_collision",
             "dirichlet", "collision_group", "air_triangles", "mass_scale"} | PLACEMENT_KEYS,
    "dirichlet": {"select", "motion", "release_frame", "release_time"},
    "motion": MOTION_KEYS,
    "collider": {"name", "type", "file", "thickness", "friction", "motion"} | PLACEMENT_KEYS,
    "plane": {"point", "normal", "friction"},
    "logging": {"level", "stats_csv", "timing", "debug_check_penetration"},
    "coupling": {"h0", "beta", "tau_min", "eps_r", "eps_a", "k_max", "min_sweeps", "snapshot", "n_redo", "c_s",
                 "probe_stride", "resolve_warm", "resolve_from_iterate", "ledger_csv"},
    "coupling.beta": {"rule", "alpha"},
}
AIR_KEYS = {
    "": {"simulator", "driver", "scene"},
    "driver": {"cfl", "first_frame", "fps", "last_frame", "min_step_frame_fraction", "output_base_dir", "queue_size",
               "snapshot_stride"},
    "scene": {"test", "coarse_level", "fine_level", "flowmap_stride", "refine_threshold", "gravity", "particle_life",
              "sdf_isovalue", "reserve_particles_m", "dump_stride", "box"},
    "box": {"domain_tiles", "boundary", "inflow_velocity", "spheres", "refine", "rho", "band_cells", "solids",
            "particles_per_cell", "seed", "probe_stride", "dump_format", "ledger"},
    "boundary": {"x-", "x+", "y-", "y+", "z-", "z+"},
    "solid": {"shape", "center", "radius", "size", "axis", "length", "velocity", "outlet", "intake", "dye"},
    "outlet": {"speed", "ramp"},
}


class SceneError(ValueError):
    """A scene the generator refuses to write."""


# ------------------------------------------------------------------------------------------------ inputs
def load_records(plane_path=os.path.join(ASSET, "plane_a4.json"), meta_path=os.path.join(ASSET, "hand_meta.json")):
    """plane_a4.json and the bake's record (hand_meta.json: S4's throw; GLIDE_META for the glide throw's)."""
    with open(plane_path) as f:
        plane = json.load(f)
    with open(meta_path) as f:
        meta = json.load(f)
    return plane, meta


def asset_ref(name):
    """A file of asset/aero as the scene names it: relative to the asset directory (CS_ASSET_PATH)."""
    return "aero/" + name


def asset_path(ref):
    return os.path.join(ASSET_ROOT, *ref.split("/"))


def read_obj_vertices(path):
    with open(path) as f:
        return np.array([[float(x) for x in line.split()[1:4]] for line in f if line.startswith("v ")])


# ------------------------------------------------------------------------------------------------ the scenes
def check_domain_tiles(tiles):
    """The air box's `domain_tiles` ([nx, ny, nz], level-0 tiles of 1 m; --domain-tiles) as a tuple of three ints, or a
    SceneError: each an integer of at least 2 (the stage spans x and y 0.3-1.7 m and the dryer's axis is at y = z = 1 m, so
    the box needs two metres each way). The air's own parser refuses what it cannot build (src/air/README.md)."""
    ok = (isinstance(tiles, (list, tuple)) and len(tiles) == 3
          and all(isinstance(n, (int, np.integer)) and not isinstance(n, bool) and n >= 2 for n in tiles))
    if not ok:
        raise SceneError(f"domain_tiles {tiles!r}: three integers, each at least 2 (level-0 tiles of 1 m; the stage and "
                         f"the dryer's axis at y = z = 1 m need two metres each way)")
    return tuple(int(n) for n in tiles)


def air_section(fine_level, flowmap_stride, out_dir, frames=FRAMES, dryer=True, domain_tiles=DOMAIN_TILES, jet=None):
    """S2's box scene for the teaser (src/air/README.md): app/config/air/dryer_alone.json's domain and sides with the
    dryer at the teaser's place and the S4 numbers. No comment keys: the box scene's parser is strict. `frames` is the
    driver's last_frame (the teaser's 400; the launch's 300). `dryer` False (S5 Task 2's launch in still air) leaves the
    dryer out: no solid, and no nozzle to seed. `domain_tiles` (S5 Task 4: --domain-tiles) is the box in level-0 tiles of
    1 m, DOMAIN_TILES (4 x 2 x 2 m) unless the caller widens it (the staged glide round's 7 x 2 x 2 m). `jet` (S8 Task 8a, R29: the
    rig's record `jet`) moves the dryer's cylinder to its centre; None keeps DRYER's (every scene before the rig's)."""
    box = {
        "domain_tiles": list(check_domain_tiles(domain_tiles)),
        "boundary": {"x-": "open", "x+": "open", "y-": "open", "y+": "open", "z-": "neumann", "z+": "open"},
        "inflow_velocity": [0.0, 0.0, 0.0],
        "rho": RHO, "band_cells": BAND_CELLS, "particles_per_cell": PARTICLES_PER_CELL,
        "seed": [s for s in SEED if dryer or s != "nozzle"]}
    if dryer:
        box["solids"] = [json.loads(json.dumps(DRYER))]
        if jet:
            box["solids"][0]["center"] = [float(x) for x in jet["center_m"]]
    box.update(dump_format=2, ledger=True)
    return {
        "simulator": "euler",
        "driver": {"cfl": 0.5, "first_frame": 0, "fps": round(1.0 / DT), "last_frame": frames,
                   "min_step_frame_fraction": 0.0, "output_base_dir": "output/" + out_dir, "queue_size": 10,
                   "snapshot_stride": 0},
        "scene": {
            "test": "box", "coarse_level": COARSE_LEVEL, "fine_level": fine_level, "flowmap_stride": flowmap_stride,
            "refine_threshold": 0.1, "gravity": 0.0, "particle_life": PARTICLE_LIFE, "sdf_isovalue": 0.025,
            "reserve_particles_m": 4, "dump_stride": DUMP_STRIDE, "box": box}}


def air_triangle_ranges(plane, panels):
    """The plane body's `air_triangles` (S4 Task 7; contact_solver's scene key, S3 §5): the [first_triangle, n_triangles]
    ranges of the named panels of plane_a4.json (each a contiguous run of the OBJ's faces), sorted by first, adjacent
    ranges merged. `panels` is --air-panels' text: comma-separated panel names, or "all" for None (no key: the air
    couples to every triangle); every panel named is "all" too. An unknown or repeated name is a SceneError naming the
    known ones."""
    if panels.strip() == "all":
        return None
    known = {p["name"]: p for p in plane["panels"]}
    names = [n.strip() for n in panels.split(",")]
    for n in names:
        if n not in known:
            raise SceneError(f"--air-panels: unknown panel {n!r}; plane_a4.json's panels are {', '.join(known)} "
                             f"(or 'all')")
    if len(set(names)) != len(names):
        raise SceneError(f"--air-panels: a panel named twice in {panels!r}")
    if set(names) == set(known):
        return None
    ranges = sorted([int(known[n]["first_triangle"]), int(known[n]["n_triangles"])] for n in names)
    merged = [ranges[0]]
    for first, count in ranges[1:]:
        end = merged[-1][0] + merged[-1][1]
        if first < end:
            raise SceneError(f"plane_a4.json: the panels' triangle ranges overlap at triangle {first}")
        if first == end:
            merged[-1][1] += count
        else:
            merged.append([first, count])
    if merged[-1][0] + merged[-1][1] > int(plane["n_triangles"]):
        raise SceneError(f"plane_a4.json: a panel's triangles run past the mesh's {plane['n_triangles']}")
    return merged


def glide_family(glide):
    """The glide throw's family for the `glide` switch of build_scene and main: None for False (S4's scenes); for True or "glide" the
    glide throw's (S5 Task 3), for "glide2" the second staged run's (S5 Task 4b), for "glide3" the third's (S5 Task 4c), for
    "cross_<tag>" the staged crossing scene's at that hold (S8 Task 7a): (the throw's name, its scene file names by kind, the bake's
    record). Anything else is a SceneError."""
    if glide is False or glide is None:
        return None
    name = "glide" if glide is True else glide
    if name not in GLIDES:
        raise SceneError(f"glide {glide!r}: the glide throws are {', '.join(GLIDES)}")
    return (name,) + GLIDES[name]


def default_tiles(fam):
    """The air box of a family's staged scene when --domain-tiles is not given: S4's DOMAIN_TILES for no family, the glide family's
    own box otherwise (GLIDE_TILES: 7 x 2 x 2 m for glide and glide2, 7 x 3 x 2 m for glide3, the crossing scenes' 7 x 4 x 2 m for
    the staged crossing scenes)."""
    return GLIDE_TILES[fam[0]] if fam else DOMAIN_TILES


def cross_stage_tag(fam):
    """The hold's tag of a staged crossing family ("cross_h103" -> "h103"), None for any other family or none."""
    return fam[0][len("cross_"):] if fam and fam[0].startswith("cross_") else None


def rig_stage_tag(fam):
    """The hold's tag of a rig family ("rig_h093" -> "h093"; S8 Task 8a), None for any other family or none."""
    return fam[0][len("rig_"):] if fam and fam[0].startswith("rig_") else None


def static_colliders(meta):
    """The static colliders of the stage (S5 Task 1) as scene entries, from hand_meta.json `scene.static_colliders`
    (tool/plane/bake_hand.py): the left hand, the dryer, the table's top (and, S5 Task 4b, the block under the right base). No
    `motion`: a static collider."""
    entries = meta.get("scene", {}).get("static_colliders")
    if not entries:
        raise SceneError("hand_meta.json has no scene.static_colliders: run tool/plane/gen_dryer.py, "
                         "tool/plane/pose_dryer_arm.py and tool/plane/bake_hand.py (S5 Task 1)")
    out = []
    for e in entries:
        out.append({"name": e["name"], "type": e["type"], "file": asset_ref(e["file"]), "thickness": float(e["thickness"]),
                    "friction": float(e["friction"])})
    return out


def viewer_arguments(meta, floor_z=FLOOR_Z):
    """The arguments that draw the stage in aero_view (app/aero_view/README.md), from hand_meta.json: (what the viewer must
    be given, what the run's colliders already draw, and what a run without those colliders needs in addition), each a
    list of argument strings in the viewer's own spelling (boxes as xmin,ymin,zmin,xmax,ymax,zmax in metres)."""
    def box(b):
        return "%s,%s,%s,%s,%s,%s" % tuple(f"{float(v):.6g}" for v in (list(b[0]) + list(b[1])))

    def extra(entry, fps):
        return "%s:%s:%g" % (asset_ref(entry["obj"]), asset_ref(entry["keyframes"]), fps)

    left, table = meta["left"], meta["table"]
    give = ["--extra-mesh", extra(meta["arm"], meta["arm"]["fps"]), "--extra-mesh", extra(left["arm"], left["arm"]["fps"])]
    for leg in table["legs_m"]:
        give += ["--box", box(leg)]
    give += ["--plane", "z=%g" % floor_z]
    drawn = [c["name"] for c in [meta["scene"]["hand_collider"]] + meta["scene"]["static_colliders"]]
    dryer = left.get("dryer") or {"obj": "dryer.obj", "keyframes": "dryer_kf.npy"}       # S8 Task 8a: the rig's record names its dryer
    extra_args = ["--extra-mesh", extra(left["hand"], left["hand"]["fps"]),
                  "--extra-mesh", "%s:%s:%g" % (asset_ref(dryer["obj"]), asset_ref(dryer["keyframes"]), left["hand"]["fps"])]
    if "top_box_m" in table:                                # an axis-aligned top; the bench's turned top (R32 (d)) is its collider mesh
        extra_args += ["--box", box(table["top_box_m"])]
    if meta.get("block") and "box_m" in meta["block"]:      # S5 Task 4b: the riser under the right base (the bench's turned block is its mesh)
        extra_args += ["--box", box(meta["block"]["box_m"])]
    for key in ("plate", "block_left"):                     # S8 Task 8a (R30): the plate under both bases, the block under the left
        if meta.get(key) and "box_m" in meta[key]:         # (the bench's turned plate, R32 (d), is its collider mesh)
            extra_args += ["--box", box(meta[key]["box_m"])]
    return give, drawn, extra_args


def key_substeps(key_dt, dt, what):
    """The steps of `dt` per key of a keyframe motion whose keys are `key_dt` apart: a whole number, or SceneError."""
    n = key_dt / dt
    if not (abs(n - round(n)) <= 1e-9 * max(1.0, n) and round(n) >= 1):
        raise SceneError(f"simulation.dt {dt:g} s does not divide {what}'s key interval {key_dt:g} s: the keys would "
                         f"fall between steps")
    return int(round(n))


def box_note(tiles, fine_level):
    """The comment sentence of a scene whose air box is not S4's DOMAIN_TILES (S5 Task 4's 7 m box, E4's): its size and the nose limit
    the air imposes at the open x+ side, one coarse cell (COARSE_LEVEL) inside x = tiles[0] m with the band's BAND_CELLS cells of
    `fine_level` more (the air refuses a sheet whose band reaches the layer)."""
    return (" The air box is %d x %d x %d m, not S4's %d x %d x %d m (gen_teaser_scene.py --domain-tiles): the air refuses a "
            "sheet whose band reaches the open x+ side's layer, one coarse cell (%g m) inside x = %d m with the band's %d "
            "cells of L_b %d (%g m) more, so the plane's nose must stay below x = %.4f m."
            % (*tiles, *DOMAIN_TILES, 0.125 / 2 ** COARSE_LEVEL, tiles[0], BAND_CELLS, fine_level,
               BAND_CELLS * 0.125 / 2 ** fine_level,
               tiles[0] - 0.125 / 2 ** COARSE_LEVEL - BAND_CELLS * 0.125 / 2 ** fine_level))


def build_scene(kind, plane, meta, floor_z=FLOOR_Z, fine_level=FINE_LEVEL, flowmap_stride=FLOWMAP_STRIDE, dt=None,
                air_panels=",".join(AIR_PANELS), k_min=None, h0=None, rel_tol=None, clip_grams=0.0,
                clip_zone_m=CLIP_ZONE_M, clip_flaps=False, glide=False, domain_tiles=None):
    """The scene `kind` ("teaser", "shell_only", "freefall") as a dict; checked (SceneError) before it is returned. `dt`
    is the shell-only throw's simulation.dt (default SHELL_ONLY_DT); the teaser and the free fall step at DT.
    `air_panels` (--air-panels' text) gives the teaser's plane body its air_triangles; the scenes without air have none.
    `k_min`, `h0` and `rel_tol` are the teaser's contact.K_min, coupling.h0 and linear_solver.rel_tol (None: TEASER_K_MIN,
    h0_rule(fine_level), TEASER_REL_TOL); the other scenes keep CONTACT's and LINEAR_SOLVER's and refuse them.
    S5 Task 2: `clip_grams` > 0 gives the plane body the nose clip (nose_clip: its mass_scale over the nose zone `clip_zone_m`,
    with the flap panels whole if `clip_flaps`) in any of the scenes; the output directory of a clipped scene gets `_clip`.
    S5 Task 3: `glide` writes the glide throw's scenes ("teaser", the staged coupled scene, 2.4 s, and "shell_only", its validation,
    2 s) from `meta` = hand_meta_glide.json: the keys of the *_glide files, the output in s5/ (a `_clip` is not added: the glide
    scenes carry the clip the caller asks for, main's default is CLIP_GRAMS); `fine_level` LAUNCH_FINE_LEVEL gets LAUNCH_H0.
    S5 Task 4: `domain_tiles` is the teaser's air box in level-0 tiles of 1 m (--domain-tiles; the shell-only scenes and the
    free fall have no air and refuse it): None is DOMAIN_TILES, S4's 4 x 2 x 2 m, and GLIDE_DOMAIN_TILES, 7 x 2 x 2 m, for the
    glide and glide2 throws' staged scene, GLIDE3_DOMAIN_TILES, 7 x 3 x 2 m, for the glide3 throw's (default_tiles); a box other than
    S4's teaser's says so in the scene's comment."""
    fam = glide_family(glide)
    if kind not in (fam[1] if fam else OUTPUTS):
        raise SceneError(f"unknown scene kind {kind!r}" + (" for the glide throw (the coupled scene and the shell-only one)"
                                                           if fam else ""))
    if kind != "teaser" and (k_min, h0, rel_tol) != (None, None, None):
        raise SceneError(f"--k-min, --h0 and --rel-tol set the teaser's; the {kind} scene keeps its validated values")
    if kind != "teaser" and domain_tiles is not None:
        raise SceneError(f"--domain-tiles sets the teaser's air box; the {kind} scene has no air")
    tiles = default_tiles(fam) if domain_tiles is None else check_domain_tiles(domain_tiles)
    k_min = TEASER_K_MIN if k_min is None else k_min
    if h0 is None:
        h0 = LAUNCH_H0 if (fam and fine_level == LAUNCH_FINE_LEVEL) else h0_rule(fine_level)
    rel_tol = TEASER_REL_TOL if rel_tol is None else rel_tol
    if not (isinstance(k_min, int) and k_min >= 1):
        raise SceneError(f"contact.K_min {k_min!r}: an integer >= 1")
    if not (math.isfinite(h0) and h0 > 0.0):
        raise SceneError(f"coupling.h0 {h0!r}: a step > 0 s")
    if not (math.isfinite(rel_tol) and 0.0 < rel_tol < 1.0):
        raise SceneError(f"linear_solver.rel_tol {rel_tol!r}: between 0 and 1")
    if not clip_grams and (clip_flaps or clip_zone_m != CLIP_ZONE_M):
        raise SceneError("the clip's zone and flaps (--clip-zone, --clip-flaps) need --clip-mass")
    clip = nose_clip(plane, float(clip_grams), clip_zone_m, clip_flaps) if clip_grams else None   # S5 Task 2
    if dt is None:
        dt = (GLIDE_SHELL_ONLY_DT if fam else SHELL_ONLY_DT) if kind == "shell_only" else DT
    elif kind != "shell_only" and dt != DT:
        raise SceneError(f"--dt sets the shell-only throw's step; the {kind} scene steps at {DT:g} s")
    sc_meta = meta["scene"]
    strip = sc_meta["held_strip"]
    t_r = float(strip["release_time"])
    stage_tag = cross_stage_tag(fam)
    rig_tag = rig_stage_tag(fam)
    out_dir = ((CROSS_STAGE_OUT_DIR % stage_tag + ("" if kind == "teaser" else "_shell_only")) if stage_tag
               else (RIG_STAGE_OUT_DIR % rig_tag + ("" if kind == "teaser" else "_shell_only")) if rig_tag
               else ("s5/" + os.path.splitext(fam[1][kind])[0]) if fam
               else "s4/" + os.path.splitext(OUTPUTS[kind])[0] + ("_clip" if clip else ""))
    meta_name = fam[2] if fam else "hand_meta.json"
    duration = GLIDE_DURATION[kind] if fam else DURATION
    con = plane["contact"]
    body = {
        "name": "plane", "type": "cloth", "file": asset_ref(plane["obj"]), "material": "paper",
        "move_to_origin": False, "rotation": [float(x) for x in sc_meta["plane_body"]["rotation"]],
        "translation": [float(x) for x in sc_meta["plane_body"]["translation"]],
        "initial_velocity": [0.0, 0.0, 0.0],
        "thickness": plane_contact_offset(plane), "friction": float(con["friction"]),
        "self_collision": bool(con["self_collision"])}
    frames = int(round(duration / dt))
    if abs(frames * dt - duration) > 1e-9:
        raise SceneError(f"simulation.dt {dt:g} s does not divide the {duration:g} s run")
    if kind == "freefall":
        frames = FREEFALL_FRAMES
        x0, y0 = body["translation"][:2]
        body["translation"] = [x0, y0, floor_z + FREEFALL_DROP - float(plane["bbox_m"][0][2])]
    else:
        body["dirichlet"] = [{
            "select": [int(v) for v in plane["held_strip"]["vertices"]],
            "motion": {"type": "keyframes", "file": asset_ref(strip["motion"]["file"]),
                       "substeps": key_substeps(float(meta["strip"]["keyframe_dt_s"]), dt, "the strip")},
            "release_time": t_r}]
    air_skin = coupled_skin(plane, body, air_panels) if kind == "teaser" else ""
    if kind == "teaser" and tiles != DOMAIN_TILES:       # S5 Task 4: a box other than S4's says so (S4's comment is what it was)
        air_skin += box_note(tiles, fine_level)
    hand = sc_meta["hand_collider"]
    stage, statics = "", []
    if kind != "freefall":
        statics = static_colliders(meta)
        stage = (" The stage (S5 Task 1): static colliders after the right hand, %s (%s scene.static_colliders; "
                 "no motion), the table a box mesh with its top at z = %.4f m; the arms are only drawn."
                 % (", ".join(c["name"] for c in statics), meta_name, float(meta["table"]["top_z_m"])))
        if meta.get("block") and meta["block"].get("turned"):   # S8 Task 8d (R32 (d)): the block turned to the facing on the bench
            bk = meta["block"]
            stage += (" The right arm's base stands on a block on the table (S5 Task 4b), the collider \"block\": a box mesh under the base "
                      "turned to the facing, %g m along the base line by %g m from the table's near edge (its back face flush with the edge, "
                      "R32 (d)), %g m high, z %.4f to %.4f m, its corners %s."
                      % (bk["along_m"], bk["across_m"], bk["height_m"], bk["table_top_z_m"], bk["top_z_m"], corners_text(bk["corners_m"])))
        elif meta.get("block"):                             # S5 Task 4b: the right base stands on a block on the table
            lo, hi = meta["block"]["box_m"]
            stage += (" The right arm's base stands on a block on the table (S5 Task 4b), the collider \"block\": a box mesh under "
                      "the base, %g x %g x %g m, z %.4f to %.4f m." % (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], lo[2], hi[2]))
            if meta["block"].get("side_note"):              # S8 Task 7a: the block of a base turned by its yaw
                stage += " (%s.)" % meta["block"]["side_note"]
        if meta["table"].get("bench"):                      # S8 Task 8d (R32 (d) as amended): the bench's top turned to the base line, the arms at its edge
            bt = meta["table"]["bench"]
            stage += (" The table is the hand demo's bench top turned to the base line with the arms at its edge (ruling R32 (d) as the owner "
                      "amended it): %g m along the line centred on the pair and %g m across it in the arms' facing direction from its near edge, "
                      "the line through the back edges of the two base plates (%.4f m behind the base centres; the right plate's back edge "
                      "%+.1f mm off that edge), its corners %s, its top at z %.4f m (the bases' level, as before), no rail plate; the legs are "
                      "drawn only."
                      % (bt["top_along_m"], bt["top_across_m"], bt["back_half_width_m"], 1e3 * bt["edge_coincidence"]["right_m"],
                         corners_text(bt["top_corners_m"]), float(meta["table"]["top_z_m"])))
        if meta.get("plate"):                               # S8 Task 8a (R30 family 2): a plate under both bases
            lo, hi = meta["plate"]["box_m"]
            stage += (" Both arms' bases stand on a plate on the table (ruling R30), the collider \"plate\": a box mesh %g x %g x %g m, "
                      "z %.4f to %.4f m." % (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], lo[2], hi[2]))
        if meta.get("block_left"):                          # S8 Task 8a (R30 family 3): the block under the dryer's arm's base
            lo, hi = meta["block_left"]["box_m"]
            stage += (" The dryer's arm's base stands on a block on the table (ruling R30), the collider \"block_left\": a box mesh under "
                      "the base, %g x %g x %g m, z %.4f to %.4f m." % (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], lo[2], hi[2]))
    comment = {
        "teaser": "S4's teaser (doc/aero-s4-spec.md sec. 3): the paper plane held by its keel strip rides the hand's "
                  "throw (plane_held_kf.npy, 200 Hz) until release_time %g s, the hand a keyframed collider (50 Hz), "
                  "the floor plane at z = %g m (the air's floor), the air of S2's box scene with the dryer at "
                  "(0.6, 1, 1), coupled by S3 sec. 5's defaults; %d frames of %g s." % (t_r, floor_z, frames, dt)
                  + " The air at fine_level %d, coupling.h0 %g s, contact.K_min %d, linear_solver.rel_tol %g." % (
                      fine_level, h0, k_min, rel_tol)
                  + air_skin + stage,
        "shell_only": "S4 sec. 4 item 3: the teaser without its air and coupling sections, the shell-only throw "
                      "(release_time %g s; the floor plane at z = %g m); %d frames of %g s, cs_run's step (at 5 ms the "
                      "held strip, 1.1 mesh edges per step in the thrust, collapses a near-flat crease in one step: S3 "
                      "follow-up F2)." % (t_r, floor_z, frames, dt) + stage,
        "freefall": "S4 sec. 4 item 2: the paper plane alone (no hand, no strip, no floor plane) in its rest attitude "
                    "(its own frame unrotated: keel down, wings up), its lowest point %g m above the floor level "
                    "z = %g m, falling freely; %d frames of %g s." % (FREEFALL_DROP, floor_z, frames, dt),
    }[kind]
    if fam:
        th = meta["glide"]["throw"]
        if fam[0] == "glide":
            thrown = ("the glide throw (S5 Task 3; doc/aero-s5-glide-plan.md Ruling 2): the pinch frame held at (%g, %g, %g) m from "
                      "0.5 s, a %g m thrust of %g s that also rises %g m, released at release_time %g s at %.4g m/s horizontally, "
                      "%g deg nose-up, from (%g, %g, %g) m"
                      % (*th["hold_p"], th["thrust_dx"], th["phases"][2][2] - th["phases"][2][1], th["thrust_dz"], t_r,
                         th["end_speed"], th["pitch_deg"],
                         *[float(x) for x in meta["glide"]["release"]["position_m"]]))
            head = ("S5's staged glide scene (doc/aero-s5-glide-plan.md Task 4; written by Task 3)",
                    "S5 Task 3's shell-only validation of the glide throw (S4 sec. 4 item 3 with the clip plane on the stage)")
        elif stage_tag:                                     # S8 Task 7a: the staged crossing scene at one hold
            rel_p = [float(x) for x in meta["glide"]["release"]["position_m"]]
            rel_v = [float(x) for x in meta["glide"]["release"]["analytic_velocity_m_s"]]
            hf = meta["strip"].get("hand_free") or {}
            row = {r[0]: r for r in CROSS_SET}[stage_tag]
            thrown = ("the crossing throw cross_%s (S8 Task 7a, ruling R17: the glide3 throw's record carried to the scan's geometry): "
                      "the pinch frame held at H = (%g, %g, %g) m from 0.5 s (the home %g m straight below it), the whole throw turned by "
                      "the heading %g deg about the vertical through H (from +x toward +y, gen_throw_motion.Schedule), a %g m thrust of "
                      "%g s that also rises %g m, released at release_time %g s at %.4g m/s ALONG THE NOSE, (%.3f, %.3f, %.3f) m/s, %g deg "
                      "above the horizon with the plane pitched %g deg nose-up, from (%.3f, %.3f, %.3f) m; the right arm's base at "
                      "(%.3f, %.3f, %.2f) m with the yaw %g deg%s; the plane's body carries the rotation [0, 0, %g] and the translation "
                      "home - R_z c, so that its strip is key 0 of %s, whose first %d keys equal the hand-free scan's %s below %.0e m (the "
                      "bake's record strip.hand_free holds the measured residual; checked again by this generator): the staged throw is "
                      "the measured one (R18); the "
                      "depth (the plan's table row): z_H = %g m, %s"
                      % (stage_tag, *[float(x) for x in th["hold_p"]], -float(th["home_offset"][2]), float(th["heading_deg"]),
                         th["thrust_dx"], th["phases"][2][2] - th["phases"][2][1], th["thrust_dz"], t_r, th["end_speed"], *rel_v,
                         th["end_elevation_deg"], th["pitch_deg"], *rel_p, *[float(x) for x in th["base"]], float(th["yaw_deg"]),
                         (" on a block %g m high (z_H - 1.00, the scan's depth knob)" % th["block_h"]) if th.get("block_h") else
                         " on the table (z_H 1.00: no block)",
                         float(th["heading_deg"]), strip["motion"]["file"], int(hf.get("n_keys", 0)), hf.get("file", CROSS_KEYS % stage_tag),
                         CROSS_STAGE_TOL, row[1][2], CROSS_DEPTH[stage_tag]))      # the bound, not the measured residual (the review)
            head = ("S8 phase 2's staged crossing scene at the hold %s (doc/aero-s8-jet-cross.md sec. 5, rulings R16-R19; the hand-free "
                    "scan's cross_%s.json with the set: both arms at the table, the left holding the dryer, the right throwing the plane "
                    "across the jet exactly as the scan threw it, in the glide3 scenes' form and the crossing scenes' box and settings)"
                    % (stage_tag, stage_tag),
                    "S8 Task 7a's shell-only validation of S8 phase 2's staged crossing scene at the hold %s (S4 sec. 4 item 3 with the clip "
                    "plane on the stage; doc/aero-s8-jet-cross.md sec. 5, rulings R16-R19; the validation itself R20's)" % stage_tag)
        elif rig_tag:                                       # S8 Task 8a: the rig's staged scene at one depth
            rel_p = [float(x) for x in meta["glide"]["release"]["position_m"]]
            rel_v = [float(x) for x in meta["glide"]["release"]["analytic_velocity_m_s"]]
            hf = meta["strip"].get("hand_free") or {}
            left_b = meta["left"]["base"]
            rig = meta.get("rig", {})
            jet = meta.get("jet", {})
            shift = float(jet.get("shift_m", 0.0))
            _, _, x_c, _ = cross_release(cross_strip_keys(plane, th["hold_p"], float(th["heading_deg"]))[1], float(th["heading_deg"]))
            thrown = ("the rig throw rig_%s (S8 Task 8a, rulings R25-R27 and R29: the crossing scan's throw, untouched, from the rig's base): "
                      "the pinch frame held at H = (%g, %g, %g) m from 0.5 s (the home %g m straight below it), the whole throw turned by "
                      "the heading %g deg about the vertical through H (from +x toward +y, gen_throw_motion.Schedule), a %g m thrust of "
                      "%g s that also rises %g m, released at release_time %g s at %.4g m/s ALONG THE NOSE, (%.3f, %.3f, %.3f) m/s, %g deg "
                      "above the horizon with the plane pitched %g deg nose-up, from (%.3f, %.3f, %.3f) m, the plane's centre crossing "
                      "the jet's axis plane at x about %.2f m, the hold %s; the set is the rig's (R25, R26, R29): the two arms' "
                      "bases on the table on one line %.4f m apart, %.1f deg from the x edge, the dryer's arm's upstream and toward the "
                      "jet, both facing the line's normal toward the jet's axis (the yaw %g deg), the thrower's (the right arm) at "
                      "(%.4f, %.4f, %.2f) m%s, the dryer's arm's (the left) at (%.4f, %.4f, %.2f) m holding the dryer mesh at 1.6 times "
                      "its S5 scale (%s, its mouth on the outlet plane); THE JET'S CYLINDER TRANSLATED ALONG ITS AXIS BY %g m (R29 (a): "
                      "the centre (%.3f, %g, %g), the outlet at x = %.3f m, the radius, the length, the speed and the ramp unchanged), so "
                      "that the plane crosses the plume about %.2f m from the outlet (the scan's 1.29 m); %s "
                      "with its top at z %.4f m; the plane's body carries the rotation [0, 0, %g] and the translation home - R_z c, so "
                      "that its strip is key 0 of %s, whose first %d keys equal the scan's %s shifted by %g m in z below %.0e m (the "
                      "bake's record strip.hand_free holds the measured residual; checked again by this generator): the staged throw "
                      "is the measured one (R27); the depth: z_H = %g m"
                      % (rig_tag, *[float(x) for x in th["hold_p"]], -float(th["home_offset"][2]), float(th["heading_deg"]),
                         th["thrust_dx"], th["phases"][2][2] - th["phases"][2][1], th["thrust_dz"], t_r, th["end_speed"], *rel_v,
                         th["end_elevation_deg"], th["pitch_deg"], *rel_p, x_c, hold_depth_text(float(th["hold_p"][2])),
                         float(rig.get("spacing_m", RIG_PAIR_SPACING)), float(rig.get("line_angle_from_x_edge_deg", 0.0)), float(th["yaw_deg"]),
                         *[float(x) for x in th["base"]],
                         (" on a block %g m high" % th["block_h"]) if th.get("block_h") else " on the table",
                         *[float(x) for x in left_b["position_m"]], RIG_LEFT_FILES["dryer"],
                         shift, float(DRYER["center"][0]) + shift, float(DRYER["center"][1]), float(DRYER["center"][2]),
                         float(DRYER["center"][0]) + 0.5 * float(DRYER["length"]) + shift,
                         x_c - (float(DRYER["center"][0]) + 0.5 * float(DRYER["length"]) + shift),
                         table_text(meta), float(meta["table"]["top_z_m"]),
                         float(th["heading_deg"]), strip["motion"]["file"], int(hf.get("n_keys", 0)), hf.get("file", RIG_PROOF[rig_tag][0]),
                         float(hf.get("dz_m", RIG_DZ[rig_tag])), CROSS_STAGE_TOL, RIG_Z_H[rig_tag]))
            head = ("S8 phase 3's rig scene at the hold %s (doc/aero-s8-jet-cross.md sec. 6, rulings R25-R27: the staged crossing scene "
                    "with the rig's set - both arms side by side at one side of the table as the hand demo's bench, the dryer mesh at 1.6 "
                    "times its size, the plane deeper in the jet - in the glide3 scenes' form and the crossing scenes' box and settings)"
                    % rig_tag,
                    "S8 Task 8a's shell-only validation of S8 phase 3's rig scene at the hold %s (S4 sec. 4 item 3 with the clip plane on "
                    "the stage; doc/aero-s8-jet-cross.md sec. 6, rulings R25-R27; the validation itself R28's)" % rig_tag)
        else:
            rel_p = [float(x) for x in meta["glide"]["release"]["position_m"]]
            el = math.radians(float(th["end_elevation_deg"]))
            beside = rel_p[1] - float(DRYER["center"][1])           # 0 for the glide2 throw; the glide3 throw's 0.5 m (S5 Task 4c)
            lead = {"glide2": "the glide2 throw (S5 Task 4b; the release of the launch E4, doc/aero-s4-teaser.md sec. 6.1)",
                    "glide3": "the glide3 throw (S5 Task 4c; the glide2 throw %g m to the +y side of the jet's axis, "
                              "doc/aero-s4-teaser.md sec. 6.6)" % beside}[fam[0]]
            thrown = (lead + ": the pinch frame "
                      "held at (%g, %g, %g) m from 0.5 s, a %g m thrust of %g s that also rises %g m, released at release_time %g s "
                      "at %.4g m/s ALONG THE NOSE, (%.4f, 0, %.4f) m/s, %g deg above the horizon with the plane pitched %g deg "
                      "nose-up, from (%g, %g, %g) m, %g m above the jet's axis"
                      % (*th["hold_p"], th["thrust_dx"], th["phases"][2][2] - th["phases"][2][1], th["thrust_dz"], t_r,
                         th["end_speed"], th["end_speed"] * math.cos(el), th["end_speed"] * math.sin(el),
                         th["end_elevation_deg"], th["pitch_deg"], *rel_p, rel_p[2] - float(DRYER["center"][2]))
                      + (" and %g m beside it, on the +y side (the jet's axis is y = %g m)" % (beside, float(DRYER["center"][1]))
                         if abs(beside) > 1e-9 else ""))
            head = {"glide2": ("S5's second staged glide scene (doc/aero-s5-glide-plan.md Task 4b)",
                               "S5 Task 4b's shell-only validation of the glide2 throw (S4 sec. 4 item 3 with the clip plane on the stage)"),
                    "glide3": ("S5's third staged glide scene (the glide beside the jet; doc/aero-s5-glide-plan.md Task 4c)",
                               "S5 Task 4c's shell-only validation of the glide3 throw (S4 sec. 4 item 3 with the clip plane on the stage)")
                    }[fam[0]]
        comment = {
            "teaser": head[0] + ": the paper plane held by its "
                      "keel strip rides the right hand's throw (%s, 200 Hz): %s; the hand a keyframed collider (50 Hz); the floor "
                      "plane at z = %g m (the air's floor), the air of S2's box scene with the dryer at (%s), coupled by "
                      "S3 sec. 5's defaults; %d frames of %g s. The air at fine_level %d, coupling.h0 %g s, contact.K_min %d, "
                      "linear_solver.rel_tol %g." % (strip["motion"]["file"], thrown, floor_z, jet_centre_text(meta if rig_tag else None),
                                                     frames, dt, fine_level, h0, k_min, rel_tol) + air_skin + stage,
            "shell_only": head[1] + ": the staged scene without its air and coupling sections; %s; the floor plane at z = %g m; "
                          "%d frames of %g s, cs_run's step: at the release speed the held strip moves %.1f mm per step "
                          "(%.2f of the mesh's 5 mm edge); 2.5 ms steps (1.4 edges at 2.8 m/s) snapped the keel crease ahead "
                          "of the strip through at 1.8 to 2.1 m/s in two plane-only thrust tests, S4's F2 over again (at 5 ms, "
                          "1.1 edges at 1.5 m/s)."
                          % (thrown, floor_z, frames, dt, 1e3 * th["end_speed"] * dt, th["end_speed"] * dt / 0.005) + stage,
        }[kind]
    scene = {
        "_comment": comment + clip_note(clip) + " Written by tool/plane/gen_teaser_scene.py from asset/aero/plane_a4.json and "
                              + meta_name + "; regenerate rather than edit.",
        "simulation": {"dt": dt, "frames": frames, "gravity": list(GRAVITY), "output_dir": out_dir,
                       "save_bgeo": True, "save_every": 1},
        "contact": json.loads(json.dumps(CONTACT)),
        "newton": json.loads(json.dumps(NEWTON)),
        "linear_solver": dict(LINEAR_SOLVER),
        "materials": {"paper": paper_material(plane)},
        "bodies": [body],
    }
    if clip:
        body["mass_scale"] = clip["ranges"]
    if kind != "freefall":
        scene["colliders"] = [{
            "name": hand["name"], "type": hand["type"], "file": asset_ref(hand["file"]), "thickness": 0.0,
            "friction": 0.5,
            "motion": {"type": "keyframes", "file": asset_ref(hand["motion"]["file"]),
                       "substeps": key_substeps(float(meta["hand"]["keyframe_dt_s"]), dt, "the hand")}}]
        scene["colliders"] += statics
        scene["planes"] = [{"point": [0.0, 0.0, floor_z], "normal": [0.0, 0.0, 1.0], "friction": FLOOR_FRICTION}]
    scene["logging"] = {"level": "info", "stats_csv": "stats.csv", "timing": False, "debug_check_penetration": True}
    # the floor is checked against the teaser's air whatever is written: the shell-only throw and the free fall live on
    # the same floor
    air = air_section(fine_level, flowmap_stride, out_dir, frames=int(round(duration / DT)) if fam else FRAMES,
                      domain_tiles=tiles, jet=meta.get("jet") if rig_tag else None)
    check_floor(dict(scene, air=air), floor_z)
    if kind == "teaser":
        scene["contact"]["K_min"] = k_min
        scene["linear_solver"]["rel_tol"] = rel_tol
        scene["coupling"] = dict(COUPLING, h0=h0)
        scene["air"] = air
    check_scene(scene, plane, meta)
    return scene


def coupled_skin(plane, body, air_panels):
    """The plane body of a coupled scene (the teaser, the launch) takes its `air_triangles` from --air-panels' text (the panels
    the air couples to, air_triangle_ranges) and the scene's comment a sentence naming them, the panels left out and why; '' and
    no key when the air couples to every triangle."""
    ranges = air_triangle_ranges(plane, air_panels)
    if ranges is None:
        return ""
    body["air_triangles"] = ranges
    names = [n.strip() for n in air_panels.split(",")]
    others = [p["name"] for p in plane["panels"] if p["name"] not in names]   # not empty: every panel is "all"
    air_skin = (" The air couples to the plane's panels %s only (the body's air_triangles, %d of %d triangles); "
                "%s ride in the shell but are no walls for the air"
                % (", ".join(names), sum(c for _, c in ranges), int(plane["n_triangles"]), ", ".join(others)))
    flaps = {p["name"] for p in plane["panels"] if p["name"].startswith("flap_")}
    if set(others) == flaps:     # round 1's reason holds for the six flaps left out, and only for them
        air_skin += (": the wedge-shaped gaps between the flaps and the wings, under two cells at L_b 5, sealed "
                     "the air between the layers into pockets in round 1 (S4 Task 7; doc/aero-s4-teaser.md sec. "
                     "3.2.4).")
    elif set(others) in (flaps | {"keel_left"}, flaps | {"keel_right"}):   # and round 2's for one keel layer
        air_skin += (": the wedge-shaped gaps between the flaps and the wings (round 1) and the slot between the "
                     "keel's two layers (round 2), 6 mm at most, under two cells at L_b 5, sealed the air into "
                     "pockets; the air sees one keel layer (S4 Task 5; doc/aero-s4-teaser.md sec. 3.2.4 and 3.3).")
    else:
        air_skin += " (gen_teaser_scene.py --air-panels; S4 Task 7)."
    return air_skin


def clip_note(clip):
    """The sentence of a clipped scene's comment (nose_clip's report), '' without a clip."""
    if clip is None:
        return ""
    zone = "within %g mm of the nose%s" % (clip["zone_m"] * 1e3, " and the flap panels" if clip["whole_flaps"] else "")
    return (" The plane carries a nose clip of %g g (S5 Task 2): the body's mass_scale puts the factor %.6g on its %d triangles "
            "%s in %d ranges, so that its centre of mass is at %.1f %% of the length from the nose instead of %.1f %% "
            "(tool/plane/gen_teaser_scene.py --clip-mass)."
            % (clip["grams"], clip["factor"], clip["n_selected"], zone, clip["n_ranges"], 100 * clip["from_nose_after"],
               100 * clip["from_nose_before"]))


# ------------------------------------------------------------------------------------------------ the nose clip (S5 Task 2)
def read_obj_faces(path):
    """The OBJ's triangles, 0-based [k, 3] (an entry may carry /vt/vn indices)."""
    with open(path) as f:
        return np.array([[int(t.split("/")[0]) - 1 for t in line.split()[1:4]] for line in f if line.startswith("f ")])


def plane_mesh(plane):
    """(V, F) of plane_a4.json's OBJ in the plane's frame (x from the tail, 0, to the nose; y the symmetry plane; z up)."""
    path = asset_path(asset_ref(plane["obj"]))
    return read_obj_vertices(path), read_obj_faces(path)


def triangle_areas_centroids(V, F):
    P = V[F]
    return 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1), P.mean(axis=1)


def lumped_center_of_mass(V, F, tri_mass):
    """The centre of mass from the vertices' lumped masses, a third of each triangle's mass on its three vertices: what the
    shell's mass assembly gives (src/geometry/mesh.cpp shell_lumped_masses), and so what the solver integrates."""
    mv = np.zeros(len(V))
    for k in range(3):
        np.add.at(mv, F[:, k], tri_mass / 3.0)
    return (mv[:, None] * V).sum(0) / mv.sum(), float(mv.sum())


def clip_selection(plane, V, F, zone_m=CLIP_ZONE_M, whole_flaps=False):
    """The clip's nose zone as a mask over the triangles: every triangle, of any panel, whose centroid is within zone_m of
    the nose (the largest x of the plane's frame); with whole_flaps also every triangle of the six flap panels. The plan's
    recipe (Ruling 1: the flap panels and the front 60 mm of the keel and wings) is RECIPE_ZONE_M with the flaps whole."""
    if not (math.isfinite(zone_m) and zone_m > 0.0):
        raise SceneError(f"the clip's nose zone {zone_m!r} m: a length > 0")
    _, C = triangle_areas_centroids(V, F)
    sel = C[:, 0] >= float(V[:, 0].max()) - zone_m
    if whole_flaps:
        for p in plane["panels"]:
            if p["name"].startswith("flap_"):
                sel[int(p["first_triangle"]):int(p["first_triangle"]) + int(p["n_triangles"])] = True
    return sel


def clip_grams_for(plane, fraction, zone_m=CLIP_ZONE_M, whole_flaps=False):
    """The grams of extra mass, spread over the nose zone with one factor, that put the plane's centre of mass at `fraction`
    of its length from the nose: with M the sheet's mass, c the centre of mass and s the zone's mean (area-weighted) distance
    from the nose, the new centre of mass (M c + g s) / (M + g) is fraction x length at g = M (c - fraction x length) /
    (fraction x length - s). 0 if the centre of mass is there already; None if the zone lies beyond that distance (no mass
    on it gets the centre of mass that far forward)."""
    V, F = plane_mesh(plane)
    A, C = triangle_areas_centroids(V, F)
    sel = clip_selection(plane, V, F, zone_m, whole_flaps)
    nose = float(V[:, 0].max())
    t = fraction * (nose - float(V[:, 0].min()))
    c = nose - (A * C[:, 0]).sum() / A.sum()
    s = (A[sel] * (nose - C[sel, 0])).sum() / A[sel].sum()
    if c <= t:
        return 0.0
    if not t > s:
        return None
    return 1e3 * float(plane["sigma_s_kg_m2"]) * A.sum() * (c - t) / (t - s)


def nose_clip(plane, grams, zone_m=CLIP_ZONE_M, whole_flaps=False):
    """The paper clip (S5 Task 2): `grams` of extra mass on the plane's nose as a `mass_scale` (contact_solver's per-face-
    range key, src/scene/scene_desc.h), the same factor on every triangle of the nose zone (clip_selection) so that the
    extra mass is spread over the zone by area: factor = 1 + grams / (the zone's own mass). Returns the key's ranges
    ([first, count, factor] over the OBJ's face order, runs of consecutive selected triangles) and the report: the centre of
    mass before and after from the mesh and the factors, through the vertices' lumped masses as the shell assembles them."""
    if not (math.isfinite(grams) and grams > 0.0):
        raise SceneError(f"--clip-mass {grams!r} g: a mass > 0 (0 writes no clip)")
    V, F = plane_mesh(plane)
    A, C = triangle_areas_centroids(V, F)
    sel = clip_selection(plane, V, F, zone_m, whole_flaps)
    if not sel.any():
        raise SceneError(f"the clip's nose zone ({zone_m * 1e3:g} mm) holds no triangle")
    sigma = float(plane["sigma_s_kg_m2"])
    nose, tail = float(V[:, 0].max()), float(V[:, 0].min())
    length = nose - tail
    zone_mass = sigma * float(A[sel].sum())
    factor = 1.0 + 1e-3 * grams / zone_mass
    m0 = sigma * A
    m1 = m0 * np.where(sel, factor, 1.0)
    com0, mass0 = lumped_center_of_mass(V, F, m0)
    com1, mass1 = lumped_center_of_mass(V, F, m1)
    idx = np.flatnonzero(sel)
    runs = np.split(idx, np.flatnonzero(np.diff(idx) != 1) + 1)
    ranges = [[int(r[0]), int(len(r)), factor] for r in runs]
    per_panel = {p["name"]: int(sel[int(p["first_triangle"]):int(p["first_triangle"]) + int(p["n_triangles"])].sum())
                 for p in plane["panels"]}
    return dict(
        grams=float(grams), zone_m=float(zone_m), whole_flaps=bool(whole_flaps), factor=float(factor), ranges=ranges,
        n_selected=int(sel.sum()), n_triangles=int(len(F)), n_ranges=len(ranges), per_panel=per_panel,
        zone_area_m2=float(A[sel].sum()), zone_mass_g=1e3 * zone_mass,
        zone_mean_from_nose_m=float((A[sel] * (nose - C[sel, 0])).sum() / A[sel].sum()),
        length_m=float(length), nose_x_m=nose, mass_before_g=1e3 * mass0, mass_after_g=1e3 * mass1,
        com_before_m=[float(x) for x in com0], com_after_m=[float(x) for x in com1],
        from_nose_before=float((nose - com0[0]) / length), from_nose_after=float((nose - com1[0]) / length),
        grams_for_bound=clip_grams_for(plane, CLIP_BOUND_FRACTION, zone_m, whole_flaps),
        grams_for_target=clip_grams_for(plane, CLIP_TARGET_FRACTION, zone_m, whole_flaps),
        recipe_grams_for_bound=clip_grams_for(plane, CLIP_BOUND_FRACTION, RECIPE_ZONE_M, True),
        recipe_grams_for_target=clip_grams_for(plane, CLIP_TARGET_FRACTION, RECIPE_ZONE_M, True))


def clip_report(c):
    """The clip's report as lines of text (printed by the generator, quoted in doc/aero-s4-teaser.md sec. 6.1)."""
    def g(x):
        return "unreachable" if x is None else f"{x:.3f} g"
    zone = (f"the triangles within {c['zone_m'] * 1e3:g} mm of the nose" if not c["whole_flaps"] else
            f"the flap panels whole and the triangles within {c['zone_m'] * 1e3:g} mm of the nose")
    return [
        f"nose clip: {c['grams']:g} g on {c['n_selected']} of {c['n_triangles']} triangles ({zone}; "
        f"{c['n_ranges']} ranges), the sheet's mass x {c['factor']:.6g} there",
        f"  the zone: {c['zone_area_m2'] * 1e4:.2f} cm^2, {c['zone_mass_g']:.4f} g of paper, its mean distance from the nose "
        f"{c['zone_mean_from_nose_m'] * 1e3:.2f} mm; per panel: "
        + ", ".join(f"{k} {v}" for k, v in c["per_panel"].items() if v),
        f"  mass {c['mass_before_g']:.4f} g -> {c['mass_after_g']:.4f} g",
        f"  centre of mass (x from the tail, y, z; mm): ({c['com_before_m'][0] * 1e3:.3f}, {c['com_before_m'][1] * 1e3:.3f}, "
        f"{c['com_before_m'][2] * 1e3:.3f}) -> ({c['com_after_m'][0] * 1e3:.3f}, {c['com_after_m'][1] * 1e3:.3f}, "
        f"{c['com_after_m'][2] * 1e3:.3f})",
        f"  centre of mass from the nose: {100 * c['from_nose_before']:.2f} % -> {100 * c['from_nose_after']:.2f} % of the "
        f"{c['length_m'] * 1e3:.1f} mm length (Ruling 1: at most {100 * CLIP_BOUND_FRACTION:g} %)",
        f"  grams that reach {100 * CLIP_BOUND_FRACTION:g} % / {100 * CLIP_TARGET_FRACTION:g} % with this zone: "
        f"{g(c['grams_for_bound'])} / {g(c['grams_for_target'])}; with the plan's recipe zone (the flap panels whole and "
        f"the front {RECIPE_ZONE_M * 1e3:g} mm of the keel and wings): {g(c['recipe_grams_for_bound'])} / "
        f"{g(c['recipe_grams_for_target'])}"]


def euler_xyz_matrix(deg):
    """The rotation of a body's `rotation` key (src/geometry/mesh.cpp apply_placement: Euler XYZ in degrees, about X, then Y,
    then Z about the fixed axes: R = Rz Ry Rx)."""
    rx, ry, rz = np.radians(np.asarray(deg, float))
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    Rz = np.array([[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def placed_vertices(V, body):
    """The OBJ's vertices as the body's placement puts them (rotation, then translation; no scale, no move_to_origin)."""
    R = euler_xyz_matrix(body.get("rotation", [0.0, 0.0, 0.0]))
    return V @ R.T + np.asarray(body.get("translation", [0.0, 0.0, 0.0]), float)


def launch_pose(plane, position=LAUNCH_POSITION, speed=LAUNCH_SPEED, pitch_deg=LAUNCH_PITCH_DEG):
    """The launched plane's placement: the plane in its throw attitude (its own frame unrotated: the nose toward +x, the
    keel's bottom edge down, the wings up) pitched `pitch_deg` nose up about its centre (the uniform-density centroid of
    its sheet, which is put at `position`), with `speed` along its nose. About +y a positive angle takes +x toward -z, so
    the nose-up pitch is a negative rotation about y. Returns the body's rotation, translation and initial_velocity.
    The velocity is along the PITCHED nose, (speed cos p, 0, speed sin p): the plane starts at zero angle of attack on a path
    climbing at p degrees. The task's brief said "along +x", horizontal, which starts it at an angle of attack of p degrees, as the
    staged throw does (S4's gen_throw_motion releases the plane along the hand's motion with the plane pitched 5 degrees to it).
    The launches were run as written here (S5 Task 2, fix round 1, review I-1: a declared deviation, doc/aero-s4-teaser.md sec.
    6.1.4); a horizontal velocity would be `[speed, 0, 0]` in place of `R @ [speed, 0, 0]` on the last line."""
    V, F = plane_mesh(plane)
    A, C = triangle_areas_centroids(V, F)
    c0 = (A[:, None] * C).sum(0) / A.sum()
    rotation = [0.0, -float(pitch_deg), 0.0]
    R = euler_xyz_matrix(rotation)
    translation = np.asarray(position, float) - R @ c0
    velocity = R @ np.array([float(speed), 0.0, 0.0])
    return dict(rotation=rotation, translation=[float(x) + 0.0 for x in translation],
                initial_velocity=[float(x) + 0.0 for x in velocity])


# ------------------------------------------------------------------------------------------------ the launch scenes (S5 Task 2)
def check_launch_point(point):
    """The launch point (--launch-point X,Y,Z: the placed sheet's centre, m) as a tuple of three finite floats, or a SceneError."""
    ok = (isinstance(point, (list, tuple, np.ndarray)) and len(point) == 3
          and all(isinstance(x, (int, float, np.floating, np.integer)) and not isinstance(x, bool) and math.isfinite(x) for x in point))
    if not ok:
        raise SceneError(f"launch point {point!r}: three finite numbers X, Y, Z (m)")
    return tuple(float(x) for x in point)


# ------------------------------------------------------------------------------------------------ the crossing scenes (S8 phase 1)
def cross_pinch():
    """pinch_in_plane_m of the glide3 throw's motion (asset/aero/throw_motion_glide3.npz): the strip's grip point in the plane's frame."""
    with np.load(os.path.join(ASSET, CROSS_PINCH_NPZ), allow_pickle=True) as m:
        return np.asarray(m["pinch_in_plane_m"], float)


def cross_throw(hold, extra=0.0, base=CROSS_THROW):
    """The crossing throw: `base` (the glide2 throw) with its hold point replaced by `hold`, and the hold phase extended by `extra` s:
    every phase boundary from the hold's end on, t_release and t_end move by `extra` (the reach stays 0-0.5 s)."""
    hold_end = dict((n, (a, b)) for n, a, b in base.phases)["hold"][1]
    shift = lambda t: t + extra if t >= hold_end - 1e-12 else t
    phases = tuple((n, shift(a) if n != "hold" else a, shift(b)) for n, a, b in base.phases)
    return dataclasses.replace(base, hold_p=tuple(float(x) for x in hold), phases=phases,
                               t_release=base.t_release + extra, t_end=base.t_end + extra)


def cross_strip_keys(plane, hold, heading, extra=0.0, base=CROSS_THROW, c=None):
    """The crossing scene's strip keys: float64 [K, 37, 3] at CROSS_KEY_HZ, key k at t = k / 200 s, K = round((t_r + 0.1) 200) + 1.
    Built as bake_hand.strip_keys builds the staged scenes' (the rest positions of the strip moved by the analytic pinch frame,
    `(X_rest - c) R^T + p` with Schedule.carry until t_r, after it the release state carried along release_v), for the throw
    `cross_throw(hold, extra)`, then rotated about the vertical through `hold` by `heading` degrees: (K - H) Rz^T + H.
    Returns (K, info) with the throw, the schedule, t_r, the rest strip and the pinch point."""
    H = np.asarray(hold, float)
    th = cross_throw(hold, extra, base)
    sched = gtm.Schedule(H + np.asarray(th.home_offset, float), hold_p=H, throw=th)
    c = cross_pinch() if c is None else np.asarray(c, float)
    X_rest = read_obj_vertices(asset_path(asset_ref(plane["obj"])))[np.asarray(plane["held_strip"]["vertices"], np.int64)]
    t_r = float(th.t_release)
    n_keys = int(round((t_r + CROSS_KEY_TAIL) * CROSS_KEY_HZ)) + 1
    dt_kf = 1.0 / CROSS_KEY_HZ
    R_r, p_r, v_r, _ = sched.carry(t_r)                     # bake_hand.strip_keys's four lines
    K = np.empty((n_keys, len(X_rest), 3))
    for k in range(n_keys):
        t = k * dt_kf
        R, p = sched.carry(t)[:2] if t <= t_r else (R_r, p_r + v_r * (t - t_r))
        K[k] = (X_rest - c) @ R.T + p
    Rz = gtm.rot_z(math.radians(float(heading)))
    K = (K - H) @ Rz.T + H
    return K, dict(throw=th, sched=sched, t_r=t_r, X_rest=X_rest, c=c, Rz=Rz, hold=H)


def corners_text(corners):
    return ", ".join("(%.3f, %.3f)" % (float(c[0]), float(c[1])) for c in corners)


def table_text(meta):
    """The rig comment's table: the axis-aligned footprint, or the bench turned to the base line (R32 (d))."""
    t = meta["table"]
    if t.get("bench"):
        b = t["bench"]
        return ("the table the hand demo's bench top turned to the base line with the arms at its edge (R32 (d) as amended: %g x %g m, its near "
                "edge the line through the two base plates' back edges %.4f m behind the base centres, its corners %s)" % (
                    b["top_along_m"], b["top_across_m"], b["back_half_width_m"], corners_text(b["top_corners_m"])))
    tb = t["top_box_m"]
    return "the table x %g-%g, y %g-%g m" % (tb[0][0], tb[1][0], tb[0][1], tb[1][1])


def jet_centre_text(meta=None):
    """The air's dryer centre named in a scene's comment: "0.6, 1, 1" (every scene before the rig's), or the rig record's jet
    (R29: shifted along the axis), as "%.2f, %g, %g"."""
    if not meta or not meta.get("jet"):
        return "0.6, 1, 1"
    c = meta["jet"]["center_m"]
    return "%.2f, %g, %g" % (float(c[0]), float(c[1]), float(c[2]))


def hold_depth_text(z_h):
    """The rig comment's hold depth (the review of 517b692): 100 x (1.00 - z_H) cm below the jet's axis, or above it, or on it, with
    the crossing's height relative to the hold as the scan measured it (5-7 cm higher), no single crossing number."""
    d = 100.0 * (float(DRYER["center"][2]) - float(z_h))
    tail = ("z_H %g m; the plane's centre crosses the axis plane 5-7 cm higher than the hold, the scan's measure - R25 (c)'s depths "
            "are estimates" % z_h)
    if abs(d) < 0.5:
        return "on the jet's axis (%s)" % tail
    return "%.0f cm %s the jet's axis (%s)" % (abs(d), "below" if d > 0 else "above", tail)


def cross_body_placement(info, heading):
    """The plane body's rotation [0, 0, psi] and translation (the home, rotated about H's vertical, less Rz c): key 0 is the placed strip."""
    H, Rz, c = info["hold"], info["Rz"], info["c"]
    home = Rz @ (info["sched"].home - H) + H
    return [0.0, 0.0, float(heading)], [float(x) + 0.0 for x in (home - Rz @ c)]


def cross_release(info, heading):
    """The release state of a crossing scene, from the schedule: the pinch point (m) and its velocity (m/s) at t_r, turned by the heading
    about H's vertical, and where the straight path of that velocity meets the jet's axis plane y = 1 m (x, and the path length)."""
    H, Rz = info["hold"], info["Rz"]
    _, p_r, v_r, _ = info["sched"].carry(info["t_r"])
    R, v = Rz @ (p_r - H) + H, Rz @ v_r
    vh = math.hypot(v[0], v[1])
    s = (float(DRYER["center"][1]) - R[1]) / (v[1] / vh) if v[1] > 1e-9 else float("nan")
    return R, v, R[0] + s * v[0] / vh, s


def cross_comment(plane, tag, cross, info, K, frames, floor_z):
    """The crossing scene's _comment (without the air/skin/clip sentences build_launch_scene adds)."""
    H, psi, extra = info["hold"], float(cross["heading"]), float(cross.get("extra", 0.0))
    speed = float(cross.get("speed", CROSS_DRYER_SPEED))
    R, v, x_c, s_c = cross_release(info, psi)
    th, t_r = info["throw"], info["t_r"]
    ph = ", ".join("%s %g-%g s" % (n, a, b) for n, a, b in th.phases[:3])
    depth = CROSS_DEPTH.get(tag, "not a row of the plan's table")
    return ("S8 phase 1's crossing scan (doc/aero-s8-jet-cross.md sec. 1 and rulings R6-R14, scene %s): the paper plane alone (no hand, "
            "no stage) thrown through the dryer's jet by the glide throw's schedule (the glide2 numbers of gen_throw_motion.py: x the "
            "quintic from rest to (%g m, %.4f m/s, zero acceleration), z the quintic to (%g m, %.4f m/s), the pitch rest to rest to %g deg "
            "nose up) with the hold point H = (%g, %g, %g) m (the home %g m below it) and the phases %s, turned by the heading "
            "%g deg about the vertical through H (from +x toward +y). The plane's body has the rotation [0, 0, %g] and the "
            "translation home - Rz c (c = pinch_in_plane_m of throw_motion_glide3.npz), initial_velocity [0, 0, 0]; its keel strip "
            "(the %d vertices the staged scenes hold, plane_a4.json's held_strip) is carried by the keyframes %s (%d keys of "
            "float64 [37, 3] at %d Hz, key k at t = k / %d s; built as bake_hand.py's strip_keys builds the staged scenes' - the rest "
            "positions moved by the analytic pinch frame, (x - c) R^T + p with Schedule.carry until t_r, then the release state carried "
            "along the release velocity - for this hold point and hold phase, then rotated about H's vertical by the heading; "
            "the stepper holds the last key, and the region is released at release_time %g s, %.2f s before the last key). "
            "At t_r = %g s the pinch point is R = (%.3f, %.3f, %.3f) m with the velocity (%.3f, %.3f, %.3f) m/s. The straight "
            "path of that velocity meets the jet's axis plane y = %g m at x = %.2f m (%.2f m of path; %.2f m from the outlet), the "
            "plane's centre at about z_H + 0.05 m there (the demo's glide loses 0.045 m of height by 0.185 s). The depth (the plan's "
            "table row): z_H = %g m, %s. The dryer's outlet speed is %g m/s (ramp 0.1 s)%s. "
            "The floor plane at z = %g m, the air box %d x %d x %d m with the dryer on, coupled by S3 sec. 5's defaults; "
            "%d frames of %g s (the air dumps every %d frames). Outputs: s8/cross/%s and output/s8/cross/%s."
            % (tag, th.thrust_dx, th.end_speed * math.cos(math.radians(th.end_elevation_deg)), th.thrust_dz,
               th.end_speed * math.sin(math.radians(th.end_elevation_deg)), th.pitch_deg, *H, -th.home_offset[2], ph, psi, psi,
               len(plane["held_strip"]["vertices"]), asset_ref(CROSS_KEYS % tag), len(K), CROSS_KEY_HZ, CROSS_KEY_HZ, t_r,
               (len(K) - 1) / CROSS_KEY_HZ - t_r, t_r, *R, *v, float(DRYER["center"][1]), x_c, s_c,
               x_c - (float(DRYER["center"][0]) + 0.5 * float(DRYER["length"])), H[2], depth, speed,
               (", the hold phase extended by %g s (the thrust %g-%g s) so that the jet is developed at the crossing" % (
                   extra, th.phases[2][1], th.phases[2][2])) if extra else "", floor_z, *CROSS_DOMAIN_TILES,
               frames, DT, DUMP_STRIDE, tag, tag))


def build_launch_scene(plane, meta, floor_z=FLOOR_Z, fine_level=None, flowmap_stride=FLOWMAP_STRIDE,
                       air_panels=",".join(AIR_PANELS), k_min=None, h0=None, rel_tol=None, clip_grams=0.0,
                       clip_zone_m=CLIP_ZONE_M, clip_flaps=False, dryer=True, tag=None, position=None, domain_tiles=None,
                       jet=None, cross=None):
    """The hand-free launch scene (S5 Task 2; doc/aero-s5-glide-plan.md Ruling 4) as a dict; checked (SceneError) before it
    is returned. The plane alone (no hand, no strip) in its throw attitude (its own frame unrotated) pitched LAUNCH_PITCH_DEG
    nose up, its centre at `position` (default LAUNCH_POSITION) and released with LAUNCH_SPEED along its nose (launch_pose); the
    floor plane; the teaser's air box (`domain_tiles`, default DOMAIN_TILES) with the dryer (`dryer`) or without it (the box
    without the solid and the nozzle seed: still air), at `fine_level` (default LAUNCH_FINE_LEVEL, with coupling.h0 LAUNCH_H0
    there, else h0_rule), contact.K_min `k_min` and linear_solver.rel_tol `rel_tol` (the teaser's), the plane's air_triangles from
    `air_panels`, LAUNCH_DURATION in frames of DT, dump_stride DUMP_STRIDE. `clip_grams` > 0 gives the plane the nose clip
    (nose_clip: `clip_zone_m`, `clip_flaps`). `tag` names it: its output directory is s5/launch/<tag>.
    S5 E4: `position` and `domain_tiles` are --launch-point and --domain-tiles; the launch set's E1-E3 take neither (their
    scenes are what they were, byte for byte); a point or a box other than theirs says so in the comment.
    S8 phase 0: `jet` = dict(pitch=deg, hold_until=s) makes the jet-launch scene: the pose of launch_pose with speed 0 at that
    pitch (initial_velocity [0, 0, 0]), the keel strip held at rest by a dirichlet entry (select, release_time: no motion key)
    until `hold_until`, the outputs in s8/jet/<tag>; every other number is the launch scene's.
    S8 phase 1: `cross` = dict(hold=(X, Y, Z), heading=deg, speed=m/s, extra=s) (with `tag`) makes the crossing scene
    (doc/aero-s8-jet-cross.md sec. 1): the plane in the rest attitude rotated [0, 0, heading] with the strip's keys (cross_strip_keys:
    the glide2 throw's schedule with the hold point `hold`, its hold phase `extra` s longer, turned by the heading about H's vertical)
    as the dirichlet entry's keyframes, the dryer's outlet at `speed`, CROSS_DURATION + extra s, the outputs in s8/cross/<tag>; the
    key file is written by write_launch (the scene names it; the check reads the keys in memory)."""
    position = LAUNCH_POSITION if position is None else check_launch_point(position)
    tiles = DOMAIN_TILES if domain_tiles is None else check_domain_tiles(domain_tiles)
    fine_level = LAUNCH_FINE_LEVEL if fine_level is None else fine_level
    k_min = TEASER_K_MIN if k_min is None else k_min
    if h0 is None:
        h0 = LAUNCH_H0 if fine_level == LAUNCH_FINE_LEVEL else h0_rule(fine_level)
    rel_tol = TEASER_REL_TOL if rel_tol is None else rel_tol
    if not (isinstance(k_min, int) and k_min >= 1):
        raise SceneError(f"contact.K_min {k_min!r}: an integer >= 1")
    if not (math.isfinite(h0) and h0 > 0.0):
        raise SceneError(f"coupling.h0 {h0!r}: a step > 0 s")
    if not (math.isfinite(rel_tol) and 0.0 < rel_tol < 1.0):
        raise SceneError(f"linear_solver.rel_tol {rel_tol!r}: between 0 and 1")
    if not clip_grams and (clip_flaps or clip_zone_m != CLIP_ZONE_M):
        raise SceneError("the clip's zone and flaps (--clip-zone, --clip-flaps) need --clip-mass")
    clip = nose_clip(plane, float(clip_grams), clip_zone_m, clip_flaps) if clip_grams else None
    duration = LAUNCH_DURATION if not cross else CROSS_DURATION + float(cross.get("extra", 0.0))
    frames = int(round(duration / DT))
    if abs(frames * DT - duration) > 1e-9:
        raise SceneError(f"simulation.dt {DT:g} s does not divide the {duration:g} s run")
    sc_meta = meta["scene"]
    out_dir = ("s8/cross/" + tag) if cross else ("s8/jet/" + tag) if jet else "s5/launch/" + (tag or "launch")
    con = plane["contact"]
    body = {
        "name": "plane", "type": "cloth", "file": asset_ref(plane["obj"]), "material": "paper",
        "move_to_origin": False, "rotation": [float(x) for x in sc_meta["plane_body"]["rotation"]],
        "translation": [float(x) for x in sc_meta["plane_body"]["translation"]],
        "initial_velocity": [0.0, 0.0, 0.0],
        "thickness": plane_contact_offset(plane), "friction": float(con["friction"]),
        "self_collision": bool(con["self_collision"])}
    if cross:
        K, info = cross_strip_keys(plane, cross["hold"], cross["heading"], cross.get("extra", 0.0))
        rotation, translation = cross_body_placement(info, cross["heading"])
        body.update(rotation=rotation, translation=translation, initial_velocity=[0.0, 0.0, 0.0])
        body["dirichlet"] = [{"select": [int(v) for v in plane["held_strip"]["vertices"]],
                              "motion": {"type": "keyframes", "file": asset_ref(CROSS_KEYS % tag), "substeps": 1},
                              "release_time": info["t_r"]}]
    elif jet:
        body.update(launch_pose(plane, position=position, speed=0.0, pitch_deg=jet["pitch"]))
        body["rotation"] = [x + 0.0 for x in body["rotation"]]          # [0, -0.0, 0] at pitch 0 would print as -0.0
        body["dirichlet"] = [{"select": [int(v) for v in plane["held_strip"]["vertices"]],
                              "release_time": float(jet["hold_until"])}]
    else:
        body.update(launch_pose(plane, position=position))
    air_skin = coupled_skin(plane, body, air_panels)
    if tiles != DOMAIN_TILES:                                      # S5 E4: a box other than S4's says so, as the teaser's does
        air_skin += box_note(tiles, fine_level)
    if position != LAUNCH_POSITION and not jet:                    # and a launch point other than the set's
        dz = position[2] - float(DRYER["center"][2])
        air_skin += (" The launch point (%g, %g, %g) m is not the launch set's (%g, %g, %g) m (gen_teaser_scene.py --launch-point): the "
                     "sheet's centre is %g m %s the dryer's axis (the line y = z = %g m)."
                     % (*position, *LAUNCH_POSITION, abs(dz), "above" if dz > 0 else "below" if dz < 0 else "on",
                        float(DRYER["center"][2])))
    dryer_text = ("with the dryer on (the outlet at x = 0.675 m, 12 m/s)" if dryer else "without the dryer (still air)")
    if cross:
        comment = cross_comment(plane, tag, cross, info, K, frames, floor_z) + (
            " The air at fine_level %d, coupling.h0 %g s, contact.K_min %d, linear_solver.rel_tol %g." % (
                fine_level, h0, k_min, rel_tol)) + air_skin + clip_note(clip)
    elif jet:
        dz = position[2] - float(DRYER["center"][2])
        comment = ("S8 phase 0's jet-launch experiment (doc/aero-s8-jet-launch.md sec. 1, scene %s): the paper plane alone (no hand, "
                   "no stage) with its centre (the uniform-density centroid of its sheet) at (%g, %g, %g) m, %s the dryer's axis "
                   "(the line y = z = %g m), in its throw attitude (its own frame unrotated: the nose toward +x, keel down, wings up) "
                   "pitched %g deg nose up (the rotation [0, %g, 0], launch_pose with speed 0), with initial_velocity [0, 0, 0]. The "
                   "plane is held at rest by its keel strip (the %d vertices the staged scenes hold, plane_a4.json's held_strip): the "
                   "body's dirichlet entry has the strip's select and release_time %g s and no motion key (Form A of the plan's ruling "
                   "R3: scene_desc.cpp's parse_dirichlet takes a region without a motion, scene.cpp's make_region holds it at its "
                   "captured initial positions, region_target_at returns them for a region without a motion, and held_mask_at holds "
                   "the free vertices while the step's end is <= release_time), so the dryer's jet, on from t = 0 (ramp 0.1 s), acts "
                   "on the plane for %g s before the strip is released with no velocity; the floor plane at z = %g m, in the teaser's "
                   "air box with the dryer on (the outlet at x = 0.675 m, 12 m/s), coupled by S3 sec. 5's defaults; %d frames of %g s "
                   "(the air dumps every %d frames). Outputs: s8/jet/%s and output/s8/jet/%s."
                   % (tag, *position, ("%g m above" % abs(dz)) if dz > 0 else ("%g m below" % abs(dz)) if dz < 0 else "on",
                      float(DRYER["center"][2]),
                      jet["pitch"], -jet["pitch"] + 0.0, len(plane["held_strip"]["vertices"]), jet["hold_until"], jet["hold_until"],
                      floor_z, frames, DT, DUMP_STRIDE, tag, tag)
                   + " The air at fine_level %d, coupling.h0 %g s, contact.K_min %d, linear_solver.rel_tol %g." % (
                       fine_level, h0, k_min, rel_tol)
                   + air_skin + clip_note(clip))
    else:
        comment = ("S5 Task 2's hand-free launch (doc/aero-s4-teaser.md sec. 6.1; doc/aero-s5-glide-plan.md Ruling 4): the "
                   "paper plane alone (no hand, no strip) with its centre at (%g, %g, %g) m in its throw attitude (its "
                   "own frame unrotated: the nose toward +x, keel down, wings up) pitched %g deg nose up and released "
                   "with %g m/s along its nose, the floor plane at z = %g m, in the teaser's air box %s, coupled by S3 "
                   "sec. 5's defaults; %d frames of %g s." % (*position, LAUNCH_PITCH_DEG, LAUNCH_SPEED, floor_z,
                                                            dryer_text, frames, DT)
                   + " The initial velocity is (%.3f, 0, %.3f) m/s: %g m/s along the pitched nose, so the plane starts at zero angle "
                     "of attack on a path climbing at %g deg. The brief of S5 Task 2 said 'along +x' (horizontal: an angle of attack "
                     "of %g deg at the start, which is how the staged throw releases the plane along the hand's motion); a declared "
                     "deviation (doc/aero-s4-teaser.md sec. 6.1.4)." % (body["initial_velocity"][0], body["initial_velocity"][2],
                                                                        LAUNCH_SPEED, LAUNCH_PITCH_DEG, LAUNCH_PITCH_DEG)
                   + " The air at fine_level %d, coupling.h0 %g s, contact.K_min %d, linear_solver.rel_tol %g." % (
                       fine_level, h0, k_min, rel_tol)
                   + air_skin + clip_note(clip))
    scene = {
        "_comment": comment + " Written by tool/plane/gen_teaser_scene.py from asset/aero/plane_a4.json and "
                              "hand_meta.json; regenerate rather than edit.",
        "simulation": {"dt": DT, "frames": frames, "gravity": list(GRAVITY), "output_dir": out_dir,
                       "save_bgeo": True, "save_every": 1},
        "contact": json.loads(json.dumps(CONTACT)),
        "newton": json.loads(json.dumps(NEWTON)),
        "linear_solver": dict(LINEAR_SOLVER),
        "materials": {"paper": paper_material(plane)},
        "bodies": [body],
    }
    if clip:
        body["mass_scale"] = clip["ranges"]
    scene["planes"] = [{"point": [0.0, 0.0, floor_z], "normal": [0.0, 0.0, 1.0], "friction": FLOOR_FRICTION}]
    scene["logging"] = {"level": "info", "stats_csv": "stats.csv", "timing": False, "debug_check_penetration": True}
    air = air_section(fine_level, flowmap_stride, out_dir, frames=frames, dryer=dryer, domain_tiles=tiles)
    if cross:
        speed = float(cross.get("speed", CROSS_DRYER_SPEED))
        if not (math.isfinite(speed) and speed > 0.0):
            raise SceneError(f"the dryer's outlet speed {speed!r}: a speed > 0 m/s")
        air["scene"]["box"]["solids"][0]["outlet"]["speed"] = speed
    check_floor(dict(scene, air=air), floor_z)
    scene["contact"]["K_min"] = k_min
    scene["linear_solver"]["rel_tol"] = rel_tol
    scene["coupling"] = dict(COUPLING, h0=h0)
    scene["air"] = air
    check_scene(scene, plane, meta, launch_point=position, keys=K if cross else None)
    return scene


def write_launch(a, position=None, domain_tiles=None):
    """main's --launch (one scene: launch.json, or launch_<tag>.json with --launch-tag; `position` is --launch-point and
    `domain_tiles` --domain-tiles, None: the launch set's point and 4 m box) and --launch-set (the experiments E1, E2, E3 of
    LAUNCH_SET: launch_e1.json .. launch_e3.json, which take neither); `a` is main's parsed arguments. Prints the clip's report,
    writes nothing when a scene is refused (exit 2). S8 phase 1: --cross-launch (with --cross-tag, --cross-hold, --cross-heading,
    --cross-dryer-speed, --cross-hold-extra) and --cross-set (CROSS_SET's five) write cross_<tag>.json and its key file
    (plane_held_cross_<tag>_kf.npy, in --cross-key-dir, default asset/aero). S8: --jet-launch PITCH (with --jet-tag, --launch-point, --hold-until) and --jet-set
    (JET_SET's four scenes) write jet_launch_<tag>.json (build_launch_scene's `jet`)."""
    plane, meta = load_records()
    clip = (CLIP_GRAMS if a.launch_set or a.jet_set or a.jet_launch is not None else 0.0) if a.clip_mass is None else a.clip_mass
    zone = CLIP_ZONE_M if a.clip_zone is None else 1e-3 * a.clip_zone
    common = dict(floor_z=a.floor_z, fine_level=a.fine_level, flowmap_stride=a.flowmap_stride, k_min=a.k_min, h0=a.h0,
                  rel_tol=a.rel_tol, air_panels=a.air_panels if a.air_panels is not None else ",".join(AIR_PANELS),
                  clip_zone_m=zone, clip_flaps=a.clip_flaps)
    if a.cross_set or a.cross_launch:
        clip = CLIP_GRAMS if a.clip_mass is None else a.clip_mass
        common = dict(common, clip_grams=clip, dryer=True, domain_tiles=CROSS_DOMAIN_TILES)
        rows = CROSS_SET if a.cross_set else ((a.cross_tag, a.cross_hold, a.cross_heading, a.cross_dryer_speed, a.cross_hold_extra),)
        jobs = [(CROSS_OUTPUT % tag, dict(common, tag=tag, cross=dict(hold=hold, heading=psi, speed=u, extra=ex)))
                for tag, hold, psi, u, ex in rows]
    elif a.jet_set or a.jet_launch is not None:
        clip = CLIP_GRAMS if a.clip_mass is None else a.clip_mass
        common = dict(common, clip_grams=clip, dryer=True, domain_tiles=JET_DOMAIN_TILES if domain_tiles is None else domain_tiles)
        hold = JET_HOLD_S if a.hold_until is None else a.hold_until
        if a.jet_set:
            jobs = [(JET_OUTPUT % tag, dict(common, tag=tag, position=point, jet=dict(pitch=pitch, hold_until=hold)))
                    for tag, point, pitch in JET_SET]
        else:
            jobs = [(JET_OUTPUT % a.jet_tag, dict(common, tag=a.jet_tag, jet=dict(pitch=a.jet_launch, hold_until=hold),
                                                  position=JET_POINT if position is None else position))]
    elif a.launch_set:
        jobs = [(f"launch_{tag.lower()}.json", dict(common, clip_grams=clip if grams is None else grams, dryer=dryer, tag=tag))
                for tag, grams, dryer in LAUNCH_SET]
    else:
        name = LAUNCH_OUTPUT if a.launch_tag is None else f"launch_{a.launch_tag}.json"
        jobs = [(name, dict(common, clip_grams=clip, dryer=not a.no_dryer, tag=a.launch_tag, position=position,
                            domain_tiles=domain_tiles))]
    try:
        scenes = [(name, build_launch_scene(plane, meta, **kw)) for name, kw in jobs]
        report = clip_report(nose_clip(plane, clip, zone, a.clip_flaps)) if clip else []
    except SceneError as e:
        print(f"REFUSED (nothing written): {e}", file=sys.stderr)
        return 2
    if report:
        print("\n".join(report))
    os.makedirs(a.out_dir, exist_ok=True)
    key_dir = a.cross_key_dir or ASSET
    for (name, scene), (_, kw) in zip(scenes, jobs):
        path = os.path.join(a.out_dir, name)
        with open(path, "w", encoding="ascii", newline="\n") as f:
            f.write(dumps(scene))
        print(f"wrote {path}")
        if kw.get("cross"):
            os.makedirs(key_dir, exist_ok=True)
            K, _ = cross_strip_keys(plane, kw["cross"]["hold"], kw["cross"]["heading"], kw["cross"]["extra"])
            kpath = os.path.join(key_dir, CROSS_KEYS % kw["tag"])
            np.save(kpath, K)
            print(f"wrote {kpath} ({K.shape[0]} keys)")
    return 0


# ------------------------------------------------------------------------------------------------ the checks
def air_floor_z(air):
    """The air's floor (src/air/README.md, The floor): the top of the z- NEUMANN layer, one coarse_level cell
    (0.125 m / 2^coarse_level) above the domain's bottom (z = 0); None when z- is open (no floor)."""
    sc = air["scene"]
    if sc["box"]["boundary"].get("z-") != "neumann":
        return None
    return 0.125 / 2 ** int(sc["coarse_level"])


def shell_floor_z(scene):
    """The z of the scene's floor planes (normal along +z); planes of other normals are not floors."""
    zs = []
    for p in scene.get("planes", []):
        n = np.asarray(p["normal"], float)
        n = n / np.linalg.norm(n)
        if n[2] > 1.0 - 1e-12:
            zs.append(float(p["point"][2]))
    return zs


def check_floor(scene, floor_z):
    """One floor: the shell's floor plane, the air's floor (when the scene has air) and floor_z agree (Review Focus 5)."""
    zs = shell_floor_z(scene)
    if len(zs) > 1:
        raise SceneError(f"{len(zs)} floor planes (at z = {zs}); the scene has one floor")
    for z in zs:
        if abs(z - floor_z) > 1e-12:
            raise SceneError(f"the shell's floor plane is at z = {z!r} m, not floor_z = {floor_z!r} m")
    if "air" in scene:
        za = air_floor_z(scene["air"])
        if za is None:
            raise SceneError("the air has no floor (its z- side is open) while the shell's floor is at "
                             f"z = {floor_z!r} m")
        if abs(za - floor_z) > 1e-12:
            raise SceneError(f"the air's floor (the top of its z- NEUMANN layer at coarse_level "
                             f"{scene['air']['scene']['coarse_level']}) is at z = {za!r} m and the shell's floor at "
                             f"z = {floor_z!r} m: they must be one floor_z")


def _keys(obj, allowed, where):
    if not isinstance(obj, dict):
        raise SceneError(f"{where or 'the scene'}: expected an object")
    for k in obj:
        if k.startswith("_"):
            continue
        if k not in allowed:
            raise SceneError(f"{where + '.' if where else ''}{k}: unknown key (the parser refuses it)")


def _motion(m, where):
    _keys(m, SHELL_KEYS["motion"], where)
    frame = [k for k in ("start_frame", "end_frame") if k in m]
    time = [k for k in ("start_time", "end_time") if k in m]
    if frame and time:
        raise SceneError(f"{where}: '{frame[0]}' and '{time[0]}' cannot both be given")
    if (m.get("type") == "keyframes") != ("file" in m):
        raise SceneError(f"{where}: a keyframe motion needs a file, and only it takes one")


def _mass_scale(ms, where):
    """A body's mass_scale against the parser's rules (src/scene/scene_desc.cpp parse_mass_scale): a non-empty list of
    [first, count, factor], first >= 0 and count > 0 integers, a finite factor > 0, the ranges disjoint. Returns the end of
    the last range (the faces the key reaches)."""
    if not isinstance(ms, list) or not ms:
        raise SceneError(f"{where}: a non-empty list of [first, count, factor] (omit the key for no scaling)")
    spans = []
    for k, r in enumerate(ms):
        ints = isinstance(r, list) and len(r) == 3 and all(isinstance(x, int) and not isinstance(x, bool) for x in r[:2])
        if not (ints and isinstance(r[2], (int, float)) and not isinstance(r[2], bool)):
            raise SceneError(f"{where}[{k}]: expected [first, count, factor], two integers and a number")
        if r[0] < 0 or r[1] <= 0:
            raise SceneError(f"{where}[{k}]: first must be >= 0 and count > 0")
        if not (math.isfinite(r[2]) and r[2] > 0.0):
            raise SceneError(f"{where}[{k}]: the factor must be a finite number > 0")
        spans.append((r[0], r[0] + r[1], k))
    spans.sort()
    for (_, a1, ka), (b0, _, kb) in zip(spans, spans[1:]):
        if a1 > b0:
            raise SceneError(f"{where}[{ka}] overlaps {where}[{kb}]: the ranges must be disjoint")
    return max(s[1] for s in spans)


def is_launch(scene):
    """A launched plane (S5 Task 2): one body without a held region, no collider, coupled."""
    bodies = scene.get("bodies", [])
    return len(bodies) == 1 and "dirichlet" not in bodies[0] and "colliders" not in scene and "coupling" in scene \
        and "air" in scene


def is_jet_launch(scene):
    """A jet-launch scene (S8 phase 0): one body WITH a dirichlet (the held keel strip), no collider, coupled."""
    bodies = scene.get("bodies", [])
    return len(bodies) == 1 and "dirichlet" in bodies[0] and "motion" not in bodies[0]["dirichlet"][0] \
        and "colliders" not in scene and "coupling" in scene and "air" in scene


def is_cross(scene):
    """A crossing scene (S8 phase 1): one body with a dirichlet (the keel strip) whose motion is keyframes, no collider, coupled."""
    bodies = scene.get("bodies", [])
    return len(bodies) == 1 and len(bodies[0].get("dirichlet", [])) == 1 and "motion" in bodies[0]["dirichlet"][0] \
        and "colliders" not in scene and "coupling" in scene and "air" in scene


def check_launch(scene, plane, position=LAUNCH_POSITION):
    """A launched plane against the numbers of S5 Task 2: its placed sheet's centre (the uniform-density centroid) at
    `position` (1e-9 m; LAUNCH_POSITION unless --launch-point says otherwise) and its nose LAUNCH_PITCH_DEG above the horizon,
    flying LAUNCH_SPEED along its nose (1e-12 m/s), the sheet inside the air box with 5 cm to spare and clear of the dryer, and
    above the floor."""
    b = scene["bodies"][0]
    V0, F = plane_mesh(plane)
    V = placed_vertices(V0, b)
    A, C = triangle_areas_centroids(V, F)
    centre = (A[:, None] * C).sum(0) / A.sum()
    if np.abs(centre - np.asarray(position)).max() > 1e-9:
        raise SceneError(f"the launched plane's centre is at {centre.tolist()}, not {list(position)}")
    nose = euler_xyz_matrix(b["rotation"])[:, 0]
    pitch = math.degrees(math.asin(nose[2]))
    if abs(pitch - LAUNCH_PITCH_DEG) > 1e-9:
        raise SceneError(f"the launched plane's nose is {pitch!r} deg above the horizon, not {LAUNCH_PITCH_DEG!r}")
    if np.abs(np.asarray(b["initial_velocity"]) - LAUNCH_SPEED * nose).max() > 1e-12:
        raise SceneError(f"initial_velocity {b['initial_velocity']} is not {LAUNCH_SPEED} m/s along the nose {nose.tolist()}")
    launch_clearances(scene, V)


def launch_clearances(scene, V):
    """The placed sheet V inside the air box with 5 cm to spare, clear of the dryer's outlet and above the floor (SceneError)."""
    box = scene["air"]["scene"]["box"]
    lo, hi = V.min(0), V.max(0)
    margin = 0.05
    if np.any(lo < margin) or np.any(hi > np.asarray(box["domain_tiles"], float) - margin):
        raise SceneError(f"the launched plane ({lo.tolist()} .. {hi.tolist()}) is not {margin} m inside the air box")
    for s in box.get("solids", []):
        if "outlet" in s and lo[0] < s["center"][0] + 0.5 * s["length"] + margin:
            raise SceneError(f"the launched plane starts at x = {lo[0]:.4f} m, within {margin} m of the dryer's outlet")
    floor = shell_floor_z(scene)
    if floor and lo[2] < floor[0] + margin:
        raise SceneError(f"the launched plane's lowest point {lo[2]:.4f} m is within {margin} m of the floor {floor[0]} m")


def check_jet_launch(scene, plane, position=JET_POINT):
    """A jet-launch scene (S8 phase 0) against the plan's numbers: the pose of launch_pose with speed 0 at the pitch the rotation
    [0, -pitch, 0] says (the placed sheet's centre at `position` to 1e-9 m, the translation to 1e-12, initial_velocity zero), the one
    dirichlet entry holding plane_a4.json's strip with a release_time inside the run and no motion, the dryer on, the 7 x 2 x 2 m box,
    the clip's mass_scale, the skin mask, the frames and dumps, and the output directories s8/jet/<tag> (SceneError)."""
    b = scene["bodies"][0]
    rot = [float(x) for x in b["rotation"]]
    pitch = -rot[1]
    if not (rot[0] == 0.0 and rot[2] == 0.0 and math.isfinite(pitch) and 0.0 <= pitch < 90.0):
        raise SceneError(f"the jet-launch plane's rotation {rot} is not [0, -pitch, 0] with a pitch in [0, 90) deg")
    V0, F = plane_mesh(plane)
    V = placed_vertices(V0, b)
    A, C = triangle_areas_centroids(V, F)
    centre = (A[:, None] * C).sum(0) / A.sum()
    if np.abs(centre - np.asarray(position)).max() > 1e-9:
        raise SceneError(f"the jet-launch plane's centre is at {centre.tolist()}, not {list(position)}")
    pose = launch_pose(plane, position=position, speed=0.0, pitch_deg=pitch)
    if np.abs(np.asarray(b["translation"]) - np.asarray(pose["translation"])).max() > 1e-12:
        raise SceneError(f"the jet-launch plane's translation {b['translation']} is not launch_pose's {pose['translation']}")
    if any(float(x) != 0.0 for x in b["initial_velocity"]):
        raise SceneError(f"initial_velocity {b['initial_velocity']} is not zero: the jet-launch plane is released with no velocity")
    d = b["dirichlet"]
    if len(d) != 1 or set(d[0]) != {"select", "release_time"}:
        raise SceneError("bodies[0].dirichlet: exactly one entry with 'select' and 'release_time' and no motion (Form A)")
    if d[0]["select"] != [int(v) for v in plane["held_strip"]["vertices"]]:
        raise SceneError("bodies[0].dirichlet[0].select: not plane_a4.json's held strip")
    duration = scene["simulation"]["frames"] * scene["simulation"]["dt"]
    t_r = d[0]["release_time"]
    if not (isinstance(t_r, (int, float)) and not isinstance(t_r, bool) and 0.0 < t_r < duration):
        raise SceneError(f"bodies[0].dirichlet[0].release_time {t_r!r}: a time in (0, {duration:g}) s")
    launch_clearances(scene, V)
    box = scene["air"]["scene"]["box"]
    outlets = [x for x in box.get("solids", []) if "outlet" in x]
    if len(outlets) != 1 or not outlets[0]["outlet"]["speed"] > 0.0:
        raise SceneError("the jet-launch scene needs the dryer on (one solid with an outlet of speed > 0)")
    if tuple(box["domain_tiles"]) != JET_DOMAIN_TILES:
        raise SceneError(f"the air box {box['domain_tiles']} is not {list(JET_DOMAIN_TILES)} tiles")
    if "mass_scale" not in b or b["mass_scale"] != nose_clip(plane, CLIP_GRAMS)["ranges"]:
        raise SceneError(f"bodies[0].mass_scale is not the {CLIP_GRAMS:g} g clip's")
    if b.get("air_triangles") != air_triangle_ranges(plane, ",".join(AIR_PANELS)):
        raise SceneError("bodies[0].air_triangles: not the skin mask of the launch set")
    if scene["simulation"]["frames"] != int(round(LAUNCH_DURATION / DT)):
        raise SceneError(f"simulation.frames {scene['simulation']['frames']}: not {int(round(LAUNCH_DURATION / DT))}")
    out = scene["simulation"]["output_dir"]
    if not (out.startswith("s8/jet/") and "/" not in out[len("s8/jet/"):] and len(out) > len("s8/jet/")):
        raise SceneError(f"simulation.output_dir {out!r}: not s8/jet/<tag>")
    if scene["air"]["driver"]["output_base_dir"] != "output/" + out:
        raise SceneError(f"air.driver.output_base_dir {scene['air']['driver']['output_base_dir']!r}: not output/{out}")
    if scene["air"]["scene"]["dump_stride"] != DUMP_STRIDE or scene["air"]["driver"]["last_frame"] != scene["simulation"]["frames"]:
        raise SceneError("air.scene.dump_stride or air.driver.last_frame: not the launch scenes'")


def check_jet_files(directory, plane, meta, tags=None):
    """--check's S8 part: each of JET_SET's scenes (those of `tags`, default all) that exists in `directory` is read, checked as a
    scene (check_scene: keys, assets, check_jet_launch against the table's centre) with the table's pitch, and compared with the
    bytes the generator writes now (build_launch_scene; determinism). Returns the lines to print, one per scene present; a
    SceneError names the file."""
    lines = []
    for tag, point, pitch in JET_SET:
        if tags is not None and tag not in tags:
            continue
        path = os.path.join(directory, JET_OUTPUT % tag)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="ascii", newline="") as f:
            text = f.read().replace("\r\n", "\n")      # a CRLF checkout (core.autocrlf) is the same scene
        try:
            scene = json.loads(text)
            check_scene(scene, plane, meta, launch_point=point)
            if abs(-scene["bodies"][0]["rotation"][1] - pitch) > 1e-12 or scene["simulation"]["output_dir"] != "s8/jet/" + tag:
                raise SceneError(f"not the plan's {tag}: pitch {pitch:g}, output s8/jet/{tag}")
            hold = scene["bodies"][0]["dirichlet"][0]["release_time"]
            fresh = dumps(build_launch_scene(plane, meta, clip_grams=CLIP_GRAMS, tag=tag, position=point,
                                             domain_tiles=JET_DOMAIN_TILES, jet=dict(pitch=pitch, hold_until=hold)))
            if text != fresh:
                raise SceneError("differs from what the generator writes now (regenerate rather than edit)")
        except SceneError as e:
            raise SceneError(f"{path}: {e}")
        b = scene["bodies"][0]
        lines.append(f"jet scene {JET_OUTPUT % tag} is as the plan says (the generator's own bytes): pitch {pitch:g} deg, centre ({point[0]:g}, {point[1]:g}, {point[2]:g}) m, "
                     f"{len(b['dirichlet'][0]['select'])}-vertex strip held until {b['dirichlet'][0]['release_time']:g} s, "
                     f"dryer on, box {'x'.join(str(n) for n in scene['air']['scene']['box']['domain_tiles'])} m, "
                     f"{scene['simulation']['frames']} frames of {scene['simulation']['dt']:g} s, output {scene['simulation']['output_dir']}")
    return lines


def cross_key_array(scene, keys=None, key_dir=None):
    """The crossing scene's key array: `keys` if given (in memory), else the file the scene names, in `key_dir` (default asset/aero)."""
    motion = scene["bodies"][0]["dirichlet"][0]["motion"]
    if keys is not None:
        return np.asarray(keys)
    path = os.path.join(key_dir, motion["file"].split("/")[-1]) if key_dir else asset_path(motion["file"])
    if not os.path.isfile(path):
        raise SceneError(f"bodies[0].dirichlet[0].motion.file: {path} does not exist")
    return np.load(path)


def check_cross(scene, plane, keys=None, key_dir=None):
    """A crossing scene (S8 phase 1) against the plan: the plane's rotation [0, 0, psi] and zero velocity; the one dirichlet entry
    holding plane_a4.json's strip with a keyframes motion of the file plane_held_cross_<tag>_kf.npy (substeps 1) and a release_time
    t_r; the key file float64 [round((t_r + 0.1) 200) + 1, 37, 3], key 0 the placed strip (1e-9 m), the keys a rigid motion of the
    strip (pairwise distances constant to 1e-9 m); the strip's centroid velocity over the last key interval before t_r
    2.7893 (cos psi, sin psi, 0) + (0, 0, 0.2440) m/s within 1 %, and the pinch point at t_r (the centroid less the rest strip's
    centroid-to-pinch offset, carried by the pitch and the heading) at H + 0.5 (cos psi, sin psi, 0) + (0, 0, 0.10) m within 1e-6 m,
    H being the pinch point at key 0 plus (0, 0, 0.10); the dryer on with an outlet speed > 0; the 7 x 4 x 2 m box; the clip's
    mass_scale and the skin mask; the frames (2.4 s + t_r - 1.05 s); the output directories s8/cross/<tag> (SceneError)."""
    b = scene["bodies"][0]
    rot = [float(x) for x in b["rotation"]]
    psi = rot[2]
    if not (rot[0] == 0.0 and rot[1] == 0.0 and math.isfinite(psi)):
        raise SceneError(f"the crossing plane's rotation {rot} is not [0, 0, heading]")
    if any(float(x) != 0.0 for x in b["initial_velocity"]):
        raise SceneError(f"initial_velocity {b['initial_velocity']} is not zero: the crossing plane is carried by its strip's keys")
    d = b["dirichlet"][0]
    if set(d) != {"select", "motion", "release_time"}:
        raise SceneError("bodies[0].dirichlet[0]: exactly 'select', 'motion' and 'release_time'")
    out = scene["simulation"]["output_dir"]
    if not (out.startswith("s8/cross/") and "/" not in out[len("s8/cross/"):] and len(out) > len("s8/cross/")):
        raise SceneError(f"simulation.output_dir {out!r}: not s8/cross/<tag>")
    tag = out[len("s8/cross/"):]
    if d["motion"] != {"type": "keyframes", "file": asset_ref(CROSS_KEYS % tag), "substeps": 1}:
        raise SceneError(f"bodies[0].dirichlet[0].motion {d['motion']}: not the keyframes of {CROSS_KEYS % tag} at one step per key")
    t_r = d["release_time"]
    if not (isinstance(t_r, (int, float)) and not isinstance(t_r, bool) and 1.0 <= t_r < 2.0):
        raise SceneError(f"bodies[0].dirichlet[0].release_time {t_r!r}: a time in [1, 2) s")
    K = cross_key_array(scene, keys, key_dir)
    n_keys = int(round((t_r + CROSS_KEY_TAIL) * CROSS_KEY_HZ)) + 1
    if K.ndim != 3 or K.shape != (n_keys, len(d["select"]), 3) or K.dtype != np.float64:
        raise SceneError(f"the keys are of shape {K.shape} ({K.dtype}), not float64 [{n_keys}, {len(d['select'])}, 3] "
                         f"(round((t_r + {CROSS_KEY_TAIL:g}) {CROSS_KEY_HZ}) + 1 keys at {CROSS_KEY_HZ} Hz)")
    sel = np.asarray(d["select"])
    V0 = read_obj_vertices(asset_path(b["file"]))
    V = placed_vertices(V0, b)
    err = float(np.abs(K[0] - V[sel]).max())
    if err > 1e-9:
        raise SceneError(f"key 0 is {err:.3e} m from the placed strip")
    iu = np.triu_indices(len(sel), 1)
    D0 = np.linalg.norm(K[0][iu[0]] - K[0][iu[1]], axis=1)
    drift = float(max(np.abs(np.linalg.norm(Kk[iu[0]] - Kk[iu[1]], axis=1) - D0).max() for Kk in K))
    if drift > 1e-9:
        raise SceneError(f"the keys are not a rigid motion of the strip: a pairwise distance changes by {drift:.3e} m")
    cen = K.mean(axis=1)
    k_r = int(round(t_r * CROSS_KEY_HZ))
    c, X_rest = cross_pinch(), V0[sel]
    off = X_rest.mean(0) - c                                      # the strip's centroid less the pinch point, in the plane's frame
    th = CROSS_THROW
    Rz = gtm.rot_z(math.radians(psi))
    pitch = math.radians(th.pitch_deg)
    pinch0 = cen[0] - Rz @ off                                    # at rest, the pitch is 0
    H = pinch0 + np.array([0.0, 0.0, -th.home_offset[2]])
    pinch_r = cen[k_r] - Rz @ gtm.rot_y(-pitch) @ off
    want_R = H + th.thrust_dx * np.array([math.cos(math.radians(psi)), math.sin(math.radians(psi)), 0.0]) + np.array([0.0, 0.0, th.thrust_dz])
    if np.abs(pinch_r - want_R).max() > 1e-6:
        raise SceneError(f"the pinch point at t_r = {t_r:g} s is {pinch_r.tolist()}, not H + (0.5 cos psi, 0.5 sin psi, 0.10) = {want_R.tolist()}")
    v = (cen[k_r] - cen[k_r - 1]) * CROSS_KEY_HZ
    sp, el = th.end_speed, math.radians(th.end_elevation_deg)
    want_v = np.array([sp * math.cos(el) * math.cos(math.radians(psi)), sp * math.cos(el) * math.sin(math.radians(psi)), sp * math.sin(el)])
    if np.linalg.norm(v - want_v) > 0.01 * np.linalg.norm(want_v):
        raise SceneError(f"the strip's velocity over the last key before t_r is {v.tolist()}, not {want_v.tolist()} m/s within 1 %")
    extra = t_r - th.t_release
    frames = scene["simulation"]["frames"]
    if frames != int(round((CROSS_DURATION + extra) / DT)):
        raise SceneError(f"simulation.frames {frames}: not {int(round((CROSS_DURATION + extra) / DT))} (2.4 s plus the extended hold)")
    launch_clearances(scene, V)
    box = scene["air"]["scene"]["box"]
    outlets = [x for x in box.get("solids", []) if "outlet" in x]
    if len(outlets) != 1 or not outlets[0]["outlet"]["speed"] > 0.0:
        raise SceneError("the crossing scene needs the dryer on (one solid with an outlet of speed > 0)")
    if tuple(box["domain_tiles"]) != CROSS_DOMAIN_TILES:
        raise SceneError(f"the air box {box['domain_tiles']} is not {list(CROSS_DOMAIN_TILES)} tiles")
    if "mass_scale" not in b or b["mass_scale"] != nose_clip(plane, CLIP_GRAMS)["ranges"]:
        raise SceneError(f"bodies[0].mass_scale is not the {CLIP_GRAMS:g} g clip's")
    if b.get("air_triangles") != air_triangle_ranges(plane, ",".join(AIR_PANELS)):
        raise SceneError("bodies[0].air_triangles: not the skin mask of the launch set")
    if scene["air"]["driver"]["output_base_dir"] != "output/" + out:
        raise SceneError(f"air.driver.output_base_dir {scene['air']['driver']['output_base_dir']!r}: not output/{out}")
    if scene["air"]["scene"]["dump_stride"] != DUMP_STRIDE or scene["air"]["driver"]["last_frame"] != frames:
        raise SceneError("air.scene.dump_stride or air.driver.last_frame: not the launch scenes'")


def is_cross_stage(scene):
    """A staged crossing scene (S8 phase 2): its output directory is s8/stage/<tag> or s8/stage/<tag>_shell_only."""
    return str(scene.get("simulation", {}).get("output_dir", "")).startswith("s8/stage/")


def check_cross_stage(scene, plane, meta):
    """A staged crossing scene (S8 Task 7a) against rulings R16-R19: the output directory names one of CROSS_STAGE_TAGS; the plane's
    rotation [0, 0, CROSS_HEADING] with zero velocity and the translation of cross_body_placement for the hold (1e-9 m); the strip's
    keys CROSS_STAGE_KEYS float64 [481, 37, 3], their first keys equal to the committed hand-free CROSS_KEYS to CROSS_STAGE_TOL (the proof
    of R18) and key 0 the placed strip; release_time CROSS_THROW's; the colliders hand_right (the *_cross_<tag> files), hand_left,
    dryer, table and, when the record has a block, block (block_cross_<tag>.obj); the coupled scene in the CROSS_DOMAIN_TILES box with
    the dryer at CROSS_DRYER_SPEED (ramp 0.1), at the crossing scenes' settings (L_b LAUNCH_FINE_LEVEL, h0 LAUNCH_H0, K_min TEASER_K_MIN,
    rel_tol TEASER_REL_TOL, the clip, the skin mask, DUMP_STRIDE), 480 frames of DT; the shell-only one 2000 frames of GLIDE_SHELL_ONLY_DT
    without air (SceneError)."""
    out = scene["simulation"]["output_dir"]
    rest = out[len("s8/stage/"):]
    shell = rest.endswith("_shell_only")
    tag = rest[:-len("_shell_only")] if shell else rest
    if tag not in CROSS_STAGE_TAGS:
        raise SceneError(f"simulation.output_dir {out!r}: not s8/stage/<tag>[_shell_only] with the tag one of {', '.join(CROSS_STAGE_TAGS)}")
    hold = {r[0]: r[1] for r in CROSS_SET}[tag]
    b = scene["bodies"][0]
    if [float(x) for x in b["rotation"]] != [0.0, 0.0, CROSS_HEADING]:
        raise SceneError(f"the staged crossing plane's rotation {b['rotation']} is not [0, 0, {CROSS_HEADING:g}]")
    if any(float(x) != 0.0 for x in b["initial_velocity"]):
        raise SceneError(f"initial_velocity {b['initial_velocity']} is not zero: the plane is carried by its strip's keys")
    K_free, info = cross_strip_keys(plane, hold, CROSS_HEADING)
    _, translation = cross_body_placement(info, CROSS_HEADING)
    if np.abs(np.asarray(b["translation"], float) - np.asarray(translation)).max() > 1e-9:
        raise SceneError(f"the plane's translation {b['translation']} is not the crossing scene's home - R_z c = {translation}")
    d = b["dirichlet"][0]
    if d["motion"] != {"type": "keyframes", "file": asset_ref(CROSS_STAGE_KEYS % tag),
                       "substeps": key_substeps(1.0 / CROSS_KEY_HZ, scene["simulation"]["dt"], "the strip")}:
        raise SceneError(f"bodies[0].dirichlet[0].motion {d['motion']}: not the keyframes of {CROSS_STAGE_KEYS % tag} at {CROSS_KEY_HZ} Hz")
    if abs(float(d["release_time"]) - CROSS_THROW.t_release) > 1e-12:
        raise SceneError(f"bodies[0].dirichlet[0].release_time {d['release_time']!r}: not the throw's {CROSS_THROW.t_release:g} s")
    K = np.load(asset_path(d["motion"]["file"]))
    n_stage = int(round(GLIDE_DURATION["teaser"] * CROSS_KEY_HZ)) + 1
    if K.ndim != 3 or K.shape != (n_stage, len(d["select"]), 3) or K.dtype != np.float64:
        raise SceneError(f"{d['motion']['file']}: keys of shape {K.shape} ({K.dtype}), not float64 [{n_stage}, {len(d['select'])}, 3]")
    path_free = os.path.join(ASSET, CROSS_KEYS % tag)
    if not os.path.isfile(path_free):
        raise SceneError(f"{path_free} does not exist: the hand-free scan's keys are the proof's reference")
    free = np.load(path_free)
    if not np.array_equal(free, K_free):
        raise SceneError(f"{CROSS_KEYS % tag} is not what the hand-free generator writes (regenerate rather than edit)")
    diff = float(np.abs(K[:len(free)] - free).max())
    if diff > CROSS_STAGE_TOL:
        raise SceneError(f"the staged keys {CROSS_STAGE_KEYS % tag} differ from the hand-free scan's over its {len(free)} keys by {diff:.3e} m "
                         f"(R18 requires {CROSS_STAGE_TOL:g}): the staged throw is not the measured one")
    hf = meta.get("strip", {}).get("hand_free")
    if not hf or hf.get("file") != CROSS_KEYS % tag or int(hf.get("n_keys", 0)) != len(free) or float(hf["max_abs_diff_m"]) > CROSS_STAGE_TOL:
        raise SceneError(f"{GLIDES['cross_' + tag][1]}: strip.hand_free does not record the proof against {CROSS_KEYS % tag}")
    names = [c["name"] for c in scene["colliders"]]
    want = ["hand_right", "hand_left", "dryer", "table"] + (["block"] if meta.get("block") else [])
    if names != want:
        raise SceneError(f"colliders {names}: not {want}")
    files = {c["name"]: c["file"] for c in scene["colliders"]}
    if (files["hand_right"] != asset_ref(f"hand_right_cross_{tag}.obj")
            or scene["colliders"][0]["motion"]["file"] != asset_ref(f"hand_right_cross_{tag}_kf.npy")):
        raise SceneError(f"colliders[0]: not the cross_{tag} throw's hand collider and keys")
    if meta.get("block") and files["block"] != asset_ref(f"block_cross_{tag}.obj"):
        raise SceneError(f"the block collider is {files['block']}, not block_cross_{tag}.obj")
    if (tag == "h100") == bool(meta.get("block")):
        raise SceneError("the block: h100's base stands on the table, the other holds' on a block (the plan's table)")
    sim = scene["simulation"]
    if shell:
        if "air" in scene or "coupling" in scene:
            raise SceneError("the shell-only scene has air or coupling")
        if sim["dt"] != GLIDE_SHELL_ONLY_DT or sim["frames"] != int(round(GLIDE_DURATION["shell_only"] / GLIDE_SHELL_ONLY_DT)):
            raise SceneError(f"the shell-only scene steps {sim['frames']} x {sim['dt']} s, not 2000 x {GLIDE_SHELL_ONLY_DT} s")
        return
    if sim["dt"] != DT or sim["frames"] != int(round(GLIDE_DURATION["teaser"] / DT)):
        raise SceneError(f"the coupled scene steps {sim['frames']} x {sim['dt']} s, not 480 x {DT} s")
    box = scene["air"]["scene"]["box"]
    if tuple(box["domain_tiles"]) != CROSS_DOMAIN_TILES:
        raise SceneError(f"the air box {box['domain_tiles']} is not {list(CROSS_DOMAIN_TILES)} tiles (R9, R19)")
    outlets = [x for x in box.get("solids", []) if "outlet" in x]
    if len(outlets) != 1 or outlets[0]["outlet"] != {"speed": CROSS_DRYER_SPEED, "ramp": 0.1}:
        raise SceneError(f"the dryer: one solid with the outlet at {CROSS_DRYER_SPEED:g} m/s and the 0.1 s ramp (R19)")
    air = scene["air"]["scene"]
    if (air["fine_level"], scene["coupling"]["h0"], scene["contact"]["K_min"], scene["linear_solver"]["rel_tol"], air["flowmap_stride"],
            air["dump_stride"]) != (LAUNCH_FINE_LEVEL, LAUNCH_H0, TEASER_K_MIN, TEASER_REL_TOL, FLOWMAP_STRIDE, DUMP_STRIDE):
        raise SceneError("the air's level, coupling.h0, contact.K_min, linear_solver.rel_tol, flowmap_stride or dump_stride is not the "
                         "crossing scenes' (R19)")
    if "mass_scale" not in b or b["mass_scale"] != nose_clip(plane, CLIP_GRAMS)["ranges"]:
        raise SceneError(f"bodies[0].mass_scale is not the {CLIP_GRAMS:g} g clip's")
    if b.get("air_triangles") != air_triangle_ranges(plane, ",".join(AIR_PANELS)):
        raise SceneError("bodies[0].air_triangles: not the skin mask of the crossing scenes")
    if scene["air"]["driver"]["output_base_dir"] != "output/" + out or scene["air"]["driver"]["last_frame"] != sim["frames"]:
        raise SceneError(f"air.driver.output_base_dir or last_frame: not output/{out} over {sim['frames']} frames")


def is_rig_stage(scene):
    """A rig scene (S8 phase 3): its output directory is s8/rig/<tag> or s8/rig/<tag>_shell_only."""
    return str(scene.get("simulation", {}).get("output_dir", "")).startswith("s8/rig/")


def check_rig_stage(scene, plane, meta):
    """A rig scene (S8 Task 8a) against rulings R25-R27: the output directory names one of RIG_STAGE_TAGS; the plane's rotation
    [0, 0, CROSS_HEADING] with zero velocity and the translation of cross_body_placement for the rig's hold (1, 0.65, z_H) (1e-9 m); the
    strip's keys RIG_STAGE_KEYS float64 [481, 37, 3], their first 231 keys equal to the committed hand-free RIG_HAND_FREE (the scan's
    h100) shifted by RIG_DZ[tag] in z to CROSS_STAGE_TOL (the proof of R27) and key 0 the placed strip; release_time CROSS_THROW's; the
    colliders hand_right (the *_rig_<tag> files), hand_left (hand_left_rig.obj), dryer (dryer_rig.obj), table (table_top_rig.obj) and,
    when the record has a block, block (block_rig_<tag>.obj); the two bases 0.5334 m apart with the same facing (the record's); the
    coupled scene in the CROSS_DOMAIN_TILES box with the dryer at CROSS_DRYER_SPEED (ramp 0.1), at the crossing scenes' settings, 480
    frames of DT; the shell-only one 2000 frames of GLIDE_SHELL_ONLY_DT without air (SceneError)."""
    out = scene["simulation"]["output_dir"]
    rest = out[len("s8/rig/"):]
    shell = rest.endswith("_shell_only")
    tag = rest[:-len("_shell_only")] if shell else rest
    if tag not in RIG_STAGE_TAGS:
        raise SceneError(f"simulation.output_dir {out!r}: not s8/rig/<tag>[_shell_only] with the tag one of {', '.join(RIG_STAGE_TAGS)}")
    hold = (CROSS_HOLD[0], CROSS_HOLD[1], RIG_Z_H[tag])
    b = scene["bodies"][0]
    if [float(x) for x in b["rotation"]] != [0.0, 0.0, CROSS_HEADING]:
        raise SceneError(f"the rig plane's rotation {b['rotation']} is not [0, 0, {CROSS_HEADING:g}]")
    if any(float(x) != 0.0 for x in b["initial_velocity"]):
        raise SceneError(f"initial_velocity {b['initial_velocity']} is not zero: the plane is carried by its strip's keys")
    K_free, info = cross_strip_keys(plane, hold, CROSS_HEADING)
    _, translation = cross_body_placement(info, CROSS_HEADING)
    if np.abs(np.asarray(b["translation"], float) - np.asarray(translation)).max() > 1e-9:
        raise SceneError(f"the plane's translation {b['translation']} is not the rig hold's home - R_z c = {translation}")
    d = b["dirichlet"][0]
    if d["motion"] != {"type": "keyframes", "file": asset_ref(RIG_STAGE_KEYS % tag),
                       "substeps": key_substeps(1.0 / CROSS_KEY_HZ, scene["simulation"]["dt"], "the strip")}:
        raise SceneError(f"bodies[0].dirichlet[0].motion {d['motion']}: not the keyframes of {RIG_STAGE_KEYS % tag} at {CROSS_KEY_HZ} Hz")
    if abs(float(d["release_time"]) - CROSS_THROW.t_release) > 1e-12:
        raise SceneError(f"bodies[0].dirichlet[0].release_time {d['release_time']!r}: not the throw's {CROSS_THROW.t_release:g} s")
    K = np.load(asset_path(d["motion"]["file"]))
    n_stage = int(round(GLIDE_DURATION["teaser"] * CROSS_KEY_HZ)) + 1
    if K.ndim != 3 or K.shape != (n_stage, len(d["select"]), 3) or K.dtype != np.float64:
        raise SceneError(f"{d['motion']['file']}: keys of shape {K.shape} ({K.dtype}), not float64 [{n_stage}, {len(d['select'])}, 3]")
    ref_name, dz = RIG_PROOF[tag]
    path_free = os.path.join(ASSET, ref_name)
    if not os.path.isfile(path_free):
        raise SceneError(f"{path_free} does not exist: the scan's keys are the proof's reference (R27)")
    free = np.load(path_free) + np.array([0.0, 0.0, dz])
    if float(np.abs(K_free - free).max()) > CROSS_STAGE_TOL:
        raise SceneError(f"{ref_name} shifted by {dz:g} m in z is not the generator's keys for the hold {hold} (regenerate rather than edit)")
    diff = float(np.abs(K[:len(free)] - free).max())
    if diff > CROSS_STAGE_TOL:
        raise SceneError(f"the rig keys {RIG_STAGE_KEYS % tag} differ from the scan's {ref_name} shifted by {dz:g} m in z over "
                         f"its {len(free)} keys by {diff:.3e} m (R27 requires {CROSS_STAGE_TOL:g}): the staged throw is not the measured one")
    hf = meta.get("strip", {}).get("hand_free")
    if (not hf or hf.get("file") != ref_name or int(hf.get("n_keys", 0)) != len(free) or float(hf["max_abs_diff_m"]) > CROSS_STAGE_TOL
            or float(hf.get("dz_m", 0.0)) != dz):
        raise SceneError(f"{GLIDES['rig_' + tag][1]}: strip.hand_free does not record the proof against {ref_name} shifted by {dz:g} m")
    names = [c["name"] for c in scene["colliders"]]
    want = (["hand_right", "hand_left", "dryer", "table"] + (["block"] if meta.get("block") else []) + (["plate"] if meta.get("plate") else [])
            + (["block_left"] if meta.get("block_left") else []))
    if names != want:
        raise SceneError(f"colliders {names}: not {want}")
    files = {c["name"]: c["file"] for c in scene["colliders"]}
    if meta.get("plate") and files["plate"] != asset_ref("plate_rig.obj"):
        raise SceneError(f"the plate collider is {files['plate']}, not plate_rig.obj")
    bt = meta.get("table", {}).get("bench")                                      # R32 (d) as amended: the bench's top, the arms at its edge
    if not bt or meta.get("plate"):
        raise SceneError("the record's table is not the hand demo's bench top turned to the base line without a rail plate (R32 (d) amended)")
    ec = bt["edge_coincidence"]
    if abs(float(ec["right_m"])) > float(ec["tolerance_m"]) or abs(float(ec["left_m"])) > float(ec["tolerance_m"]):
        raise SceneError("a base plate's back edge is off the table's edge by more than %g m (R32 (d) amended)" % ec["tolerance_m"])
    if meta.get("block_left") and files["block_left"] != asset_ref("block_left_rig.obj"):
        raise SceneError(f"the left block collider is {files['block_left']}, not block_left_rig.obj")
    if (files["hand_right"] != asset_ref(f"hand_right_rig_{tag}.obj")
            or scene["colliders"][0]["motion"]["file"] != asset_ref(f"hand_right_rig_{tag}_kf.npy")):
        raise SceneError(f"colliders[0]: not the rig_{tag} throw's hand collider and keys")
    for name in ("hand_left", "dryer", "table"):
        if files[name] != asset_ref(RIG_LEFT_FILES[name]):
            raise SceneError(f"the {name} collider is {files[name]}, not the rig stage's {RIG_LEFT_FILES[name]}")
    if meta.get("block") and files["block"] != asset_ref(f"block_rig_{tag}.obj"):
        raise SceneError(f"the block collider is {files['block']}, not block_rig_{tag}.obj")
    th = meta["glide"]["throw"]
    if [float(x) for x in th["hold_p"]] != list(hold) or float(th.get("heading_deg", 0.0)) != CROSS_HEADING:
        raise SceneError(f"{GLIDES['rig_' + tag][1]}: the throw's hold {th['hold_p']} and heading are not the rig's {hold}, {CROSS_HEADING:g}")
    rb, lb = np.asarray(meta["base"]["position_m"], float), np.asarray(meta["left"]["base"]["position_m"], float)
    block_h = float(th.get("block_h", 0.0))
    left_level = float(meta.get("rig", {}).get("left_level_m", 0.0))              # R30: the plate and/or the left block
    if abs(float(np.linalg.norm(rb[:2] - lb[:2])) - RIG_PAIR_SPACING) > 1e-9 or abs((rb[2] - block_h) - (lb[2] - left_level)) > 1e-9:
        raise SceneError(f"the two bases {rb.tolist()} and {lb.tolist()} are not {RIG_PAIR_SPACING:g} m apart on the table's level "
                         f"(R25 (a); the thrower's less its block {block_h:g} m, the dryer's arm's less its level {left_level:g} m)")
    if abs((float(meta["base"]["yaw_deg"]) - float(meta["left"]["base"]["yaw_deg"]) + 180.0) % 360.0 - 180.0) > 1e-9:
        raise SceneError("the two bases do not face the same way (R25 (a))")
    # the jet (R29): one shift in the throw's record, the bake's record and the air source
    shift = float(th.get("jet_x_shift", 0.0))
    jet = meta.get("jet") or {}
    if abs(float(jet.get("shift_m", 0.0)) - shift) > 1e-12:
        raise SceneError(f"the record's jet shift {jet.get('shift_m')} is not the throw's {shift:g} m (R29: one jet for the rig)")
    if "rig" not in meta or abs(float(meta["rig"]["spacing_m"]) - RIG_PAIR_SPACING) > 1e-9:
        raise SceneError("the record's rig section does not carry the pair's spacing (R25 (a))")
    sim = scene["simulation"]
    if shell:
        if "air" in scene or "coupling" in scene:
            raise SceneError("the shell-only scene has air or coupling")
        if sim["dt"] != GLIDE_SHELL_ONLY_DT or sim["frames"] != int(round(GLIDE_DURATION["shell_only"] / GLIDE_SHELL_ONLY_DT)):
            raise SceneError(f"the shell-only scene steps {sim['frames']} x {sim['dt']} s, not 2000 x {GLIDE_SHELL_ONLY_DT} s")
        return
    if sim["dt"] != DT or sim["frames"] != int(round(GLIDE_DURATION["teaser"] / DT)):
        raise SceneError(f"the coupled scene steps {sim['frames']} x {sim['dt']} s, not 480 x {DT} s")
    box = scene["air"]["scene"]["box"]
    if tuple(box["domain_tiles"]) != CROSS_DOMAIN_TILES:
        raise SceneError(f"the air box {box['domain_tiles']} is not {list(CROSS_DOMAIN_TILES)} tiles (R9, R27)")
    outlets = [x for x in box.get("solids", []) if "outlet" in x]
    if len(outlets) != 1 or outlets[0]["outlet"] != {"speed": CROSS_DRYER_SPEED, "ramp": 0.1}:
        raise SceneError(f"the dryer: one solid with the outlet at {CROSS_DRYER_SPEED:g} m/s and the 0.1 s ramp (R25)")
    want_c = [float(DRYER["center"][0]) + shift, float(DRYER["center"][1]), float(DRYER["center"][2])]
    if np.abs(np.asarray(outlets[0]["center"], float) - want_c).max() > 1e-12:
        raise SceneError(f"the air's dryer centre {outlets[0]['center']} is not the record's jet shifted by {shift:g} m, {want_c} (R29)")
    air = scene["air"]["scene"]
    if (air["fine_level"], scene["coupling"]["h0"], scene["contact"]["K_min"], scene["linear_solver"]["rel_tol"], air["flowmap_stride"],
            air["dump_stride"]) != (LAUNCH_FINE_LEVEL, LAUNCH_H0, TEASER_K_MIN, TEASER_REL_TOL, FLOWMAP_STRIDE, DUMP_STRIDE):
        raise SceneError("the air's level, coupling.h0, contact.K_min, linear_solver.rel_tol, flowmap_stride or dump_stride is not the "
                         "crossing scenes' (R25, R27)")
    if "mass_scale" not in b or b["mass_scale"] != nose_clip(plane, CLIP_GRAMS)["ranges"]:
        raise SceneError(f"bodies[0].mass_scale is not the {CLIP_GRAMS:g} g clip's")
    if b.get("air_triangles") != air_triangle_ranges(plane, ",".join(AIR_PANELS)):
        raise SceneError("bodies[0].air_triangles: not the skin mask of the crossing scenes")
    if scene["air"]["driver"]["output_base_dir"] != "output/" + out or scene["air"]["driver"]["last_frame"] != sim["frames"]:
        raise SceneError(f"air.driver.output_base_dir or last_frame: not output/{out} over {sim['frames']} frames")


def check_rig_stage_files(directory, plane):
    """--check's S8 phase 3 part: each committed rig scene (RIG_STAGE_TAGS x the two kinds) that exists in `directory` is read with
    its hold's record, checked as a scene (check_scene: keys, assets, check_rig_stage) and compared with the bytes the generator
    writes now (build_scene with the family rig_<tag>). Returns one line per scene present; a SceneError names the file."""
    lines = []
    for tag in RIG_STAGE_TAGS:
        fam_name = "rig_" + tag
        for kind in ("teaser", "shell_only"):
            path = os.path.join(directory, RIG_STAGE_OUTPUT[kind] % tag)
            if not os.path.isfile(path):
                continue
            with open(path, encoding="ascii", newline="") as f:
                text = f.read().replace("\r\n", "\n")
            try:
                meta_path = os.path.join(ASSET, RIG_STAGE_META % tag)
                if not os.path.isfile(meta_path):
                    raise SceneError(f"{meta_path} does not exist: run tool/plane/bake_hand.py --throw {fam_name}")
                _, meta = load_records(meta_path=meta_path)
                scene = json.loads(text)
                check_scene(scene, plane, meta)
                if not is_rig_stage(scene):
                    raise SceneError("not a rig scene (its output is not under s8/rig/)")
                fresh = dumps(build_scene(kind, plane, meta, fine_level=LAUNCH_FINE_LEVEL, clip_grams=CLIP_GRAMS, glide=fam_name))
                if text != fresh:
                    raise SceneError("differs from what the generator writes now (regenerate rather than edit)")
            except SceneError as e:
                raise SceneError(f"{path}: {e}")
            hf = meta["strip"]["hand_free"]
            th = meta["glide"]["throw"]
            lines.append(f"rig scene {RIG_STAGE_OUTPUT[kind] % tag} is as the plan says (the generator's own bytes): hold "
                         f"({th['hold_p'][0]:g}, {th['hold_p'][1]:g}, {th['hold_p'][2]:g}) m, heading {th['heading_deg']:g} deg, the thrower's "
                         f"base ({th['base'][0]:.4f}, {th['base'][1]:.4f}, {th['base'][2]:.2f}) yaw {th['yaw_deg']:g}, the dryer's arm's "
                         f"({meta['left']['base']['position_m'][0]:.4f}, {meta['left']['base']['position_m'][1]:.4f}, "
                         f"{meta['left']['base']['position_m'][2]:.2f}) yaw {meta['left']['base']['yaw_deg']:g}, "
                         f"block {th.get('block_h', 0.0):g} m, {len(scene['colliders'])} colliders ({', '.join(c['name'] for c in scene['colliders'])}), "
                         f"{scene['simulation']['frames']} frames of {scene['simulation']['dt']:g} s, "
                         + (f"box {'x'.join(str(n) for n in scene['air']['scene']['box']['domain_tiles'])} m, dryer "
                            f"{scene['air']['scene']['box']['solids'][0]['outlet']['speed']:g} m/s, " if "air" in scene else "no air, ")
                         + f"output {scene['simulation']['output_dir']}; the strip's keys {meta['strip']['keyframes']} equal the scan's "
                           f"{hf['file']} shifted by {hf.get('dz_m', 0.0):g} m in z over its {hf['n_keys']} keys to {hf['max_abs_diff_m']:.1e} m")
    return lines


def check_cross_stage_files(directory, plane):
    """--check's S8 phase 2 part: each committed staged crossing scene (CROSS_STAGE_TAGS x the two kinds) that exists in `directory` is read
    with its hold's record, checked as a scene (check_scene: keys, assets, check_cross_stage) and compared with the bytes the generator
    writes now (build_scene with the family cross_<tag>). Returns one line per scene present; a SceneError names the file."""
    lines = []
    for tag in CROSS_STAGE_TAGS:
        fam_name = "cross_" + tag
        for kind in ("teaser", "shell_only"):
            path = os.path.join(directory, CROSS_STAGE_OUTPUT[kind] % tag)
            if not os.path.isfile(path):
                continue
            with open(path, encoding="ascii", newline="") as f:
                text = f.read().replace("\r\n", "\n")
            try:
                meta_path = os.path.join(ASSET, CROSS_STAGE_META % tag)
                if not os.path.isfile(meta_path):
                    raise SceneError(f"{meta_path} does not exist: run tool/plane/bake_hand.py --throw {fam_name}")
                _, meta = load_records(meta_path=meta_path)
                scene = json.loads(text)
                check_scene(scene, plane, meta)
                if not is_cross_stage(scene):
                    raise SceneError("not a staged crossing scene (its output is not under s8/stage/)")
                fresh = dumps(build_scene(kind, plane, meta, fine_level=LAUNCH_FINE_LEVEL, clip_grams=CLIP_GRAMS, glide=fam_name))
                if text != fresh:
                    raise SceneError("differs from what the generator writes now (regenerate rather than edit)")
            except SceneError as e:
                raise SceneError(f"{path}: {e}")
            hf = meta["strip"]["hand_free"]
            th = meta["glide"]["throw"]
            lines.append(f"staged crossing scene {CROSS_STAGE_OUTPUT[kind] % tag} is as the plan says (the generator's own bytes): hold "
                         f"({th['hold_p'][0]:g}, {th['hold_p'][1]:g}, {th['hold_p'][2]:g}) m, heading {th['heading_deg']:g} deg, "
                         f"block {th.get('block_h', 0.0):g} m, {len(scene['colliders'])} colliders ({', '.join(c['name'] for c in scene['colliders'])}), "
                         f"{scene['simulation']['frames']} frames of {scene['simulation']['dt']:g} s, "
                         + (f"box {'x'.join(str(n) for n in scene['air']['scene']['box']['domain_tiles'])} m, dryer "
                            f"{scene['air']['scene']['box']['solids'][0]['outlet']['speed']:g} m/s, " if "air" in scene else "no air, ")
                         + f"output {scene['simulation']['output_dir']}; the strip's keys {meta['strip']['keyframes']} equal the scan's "
                           f"{hf['file']} over its {hf['n_keys']} keys to {hf['max_abs_diff_m']:.1e} m")
    return lines


def check_cross_files(directory, plane, meta, key_dir=None):
    """--check's S8 phase 1 part: each of CROSS_SET's scenes that exists in `directory` is read, checked as a scene (check_scene: keys,
    assets, check_cross, with the key file in `key_dir`, default asset/aero), matched to the plan's row (hold point, heading, dryer speed,
    extended hold) and compared with the bytes the generator writes now (the scene and the key file). Returns one line per scene present;
    a SceneError names the file."""
    lines = []
    for tag, hold, psi, speed, extra in CROSS_SET:
        path = os.path.join(directory, CROSS_OUTPUT % tag)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="ascii", newline="") as f:
            text = f.read().replace("\r\n", "\n")
        try:
            scene = json.loads(text)
            check_scene(scene, plane, meta, key_dir=key_dir)
            b = scene["bodies"][0]
            outlet = scene["air"]["scene"]["box"]["solids"][0]["outlet"]["speed"]
            if (scene["simulation"]["output_dir"] != "s8/cross/" + tag or b["rotation"] != [0.0, 0.0, psi] or outlet != speed
                    or abs(b["dirichlet"][0]["release_time"] - (CROSS_THROW.t_release + extra)) > 1e-12):
                raise SceneError(f"not the plan's {tag}: heading {psi:g}, dryer {speed:g} m/s, hold extra {extra:g} s, output s8/cross/{tag}")
            fresh = dumps(build_launch_scene(plane, meta, clip_grams=CLIP_GRAMS, tag=tag, domain_tiles=CROSS_DOMAIN_TILES,
                                             cross=dict(hold=hold, heading=psi, speed=speed, extra=extra)))
            if text != fresh:
                raise SceneError("differs from what the generator writes now (regenerate rather than edit)")
            K, _ = cross_strip_keys(plane, hold, psi, extra)
            if not np.array_equal(cross_key_array(scene, None, key_dir), K):
                raise SceneError("the key file differs from what the generator writes now (regenerate rather than edit)")
        except SceneError as e:
            raise SceneError(f"{path}: {e}")
        d = b["dirichlet"][0]
        lines.append(f"cross scene {CROSS_OUTPUT % tag} is as the plan says (the generator's own bytes, and its key file's): hold ({hold[0]:g}, {hold[1]:g}, {hold[2]:g}) m, "
                     f"heading {psi:g} deg, {len(d['select'])}-vertex strip on keys until {d['release_time']:g} s, "
                     f"dryer {outlet:g} m/s, box {'x'.join(str(n) for n in scene['air']['scene']['box']['domain_tiles'])} m, "
                     f"{scene['simulation']['frames']} frames of {scene['simulation']['dt']:g} s, output {scene['simulation']['output_dir']}")
    return lines


def check_keys(scene):
    """The scene's keys against the parsers' (a mirror of scene_desc.cpp's strict sets and the box scene's keys),
    with their cross-key rules."""
    S = SHELL_KEYS
    _keys(scene, S[""], "")
    for sec in ("simulation", "contact", "newton", "linear_solver", "logging", "coupling"):
        if sec in scene:
            _keys(scene[sec], S[sec], sec)
    for sub in ("stall", "ccd", "friction"):
        if sub in scene.get("contact", {}):
            _keys(scene["contact"][sub], S["contact." + sub], "contact." + sub)
    if "line_search" in scene.get("newton", {}):
        _keys(scene["newton"]["line_search"], S["newton.line_search"], "newton.line_search")
    if "coupling" in scene:
        c = scene["coupling"]
        if "beta" in c:
            _keys(c["beta"], S["coupling.beta"], "coupling.beta")
        if c.get("min_sweeps", 1) > c.get("k_max", 8):
            raise SceneError("coupling.min_sweeps: must be <= coupling.k_max")
    for name, m in scene.get("materials", {}).items():
        _keys(m, S["material"], f"materials.{name}")
    for i, b in enumerate(scene.get("bodies", [])):
        w = f"bodies[{i}]"
        _keys(b, S["body"], w)
        if "mass_scale" in b:
            _mass_scale(b["mass_scale"], w + ".mass_scale")
        if b.get("material") not in scene.get("materials", {}):
            raise SceneError(f"{w}.material: unknown material {b.get('material')!r}")
        for j, d in enumerate(b.get("dirichlet", [])):
            wd = f"{w}.dirichlet[{j}]"
            _keys(d, S["dirichlet"], wd)
            if "release_frame" in d and "release_time" in d:
                raise SceneError(f"{wd}: 'release_frame' and 'release_time' cannot both be given")
            if "motion" in d:
                _motion(d["motion"], wd + ".motion")
    for i, c in enumerate(scene.get("colliders", [])):
        _keys(c, S["collider"], f"colliders[{i}]")
        if "motion" in c:
            _motion(c["motion"], f"colliders[{i}].motion")
    for i, p in enumerate(scene.get("planes", [])):
        _keys(p, S["plane"], f"planes[{i}]")
    names = [o["name"] for o in scene.get("bodies", []) + scene.get("colliders", [])]
    if len(set(names)) != len(names):
        raise SceneError(f"duplicate body/collider names {names}")
    if "air" in scene:
        a = scene["air"]
        A = AIR_KEYS
        _keys(a, A[""], "air")
        _keys(a.get("driver", {}), A["driver"], "air.driver")
        sc = a.get("scene", {})
        _keys(sc, A["scene"], "air.scene")
        box = sc.get("box", {})
        _keys(box, A["box"], "air.scene.box")
        if any(k.startswith("_") for k in box):
            raise SceneError("air.scene.box: the box scene's parser takes no comment keys")
        _keys(box.get("boundary", {}), A["boundary"], "air.scene.box.boundary")
        if set(box.get("boundary", {})) != A["boundary"] or \
                not set(box["boundary"].values()) <= {"neumann", "open"}:
            raise SceneError("air.scene.box.boundary: the six sides, each 'neumann' or 'open'")
        for i, s in enumerate(box.get("solids", [])):
            _keys(s, A["solid"], f"air.scene.box.solids[{i}]")
            if "outlet" in s:
                _keys(s["outlet"], A["outlet"], f"air.scene.box.solids[{i}].outlet")
        if "seed" in box and "refine" in box:
            raise SceneError("air.scene.box: 'seed' and 'refine' cannot both be given")


def check_assets(scene, plane, meta, keys=None, key_dir=None):
    """The files the scene names (below the asset directory), the keyframes' shapes and coverage, the strip's selection
    and its key 0 against the placed rest strip, the plane's contact offset and the contact's d_hat against the
    bake's (the clearances it measured assume both)."""
    frames = scene["simulation"]["frames"]
    d_hat = float(meta["clearance"]["d_hat_m"])
    if abs(float(scene["contact"]["d_hat"]) - d_hat) > 1e-15:
        raise SceneError(f"contact.d_hat: {scene['contact']['d_hat']!r} m, but the bake's clearances assumed d_hat = "
                         f"{d_hat!r} m (hand_meta.json clearance.d_hat_m)")
    for i, b in enumerate(scene["bodies"]):
        path = asset_path(b["file"])
        if not os.path.isfile(path):
            raise SceneError(f"bodies[{i}].file: {path} does not exist")
        xi = float(meta["clearance"]["xi_m"])
        if abs(float(b["thickness"]) - xi) > 1e-15:
            raise SceneError(f"bodies[{i}].thickness: {b['thickness']!r} m, but the bake's clearances assumed the "
                             f"plane's contact offset xi = {xi!r} m (hand_meta.json clearance.xi_m)")
        if b.get("move_to_origin") or "scale" in b:
            raise SceneError(f"bodies[{i}]: the generator places the plane by a rotation and a translation only")
        V = placed_vertices(read_obj_vertices(path), b)
        if "mass_scale" in b:
            end, n_faces = _mass_scale(b["mass_scale"], f"bodies[{i}].mass_scale"), len(read_obj_faces(path))
            if end > n_faces:
                raise SceneError(f"bodies[{i}].mass_scale: the ranges reach face {end - 1}, past the mesh's {n_faces} faces")
        for j, d in enumerate(b.get("dirichlet", [])):
            sel = np.asarray(d["select"])
            if not (len(sel) and np.all(np.diff(sel) > 0)):
                raise SceneError(f"bodies[{i}].dirichlet[{j}].select: not sorted and unique (the scene sorts and "
                                 f"dedups a selection; the keys' columns would not follow it)")
            if sel.tolist() != list(plane["held_strip"]["vertices"]):
                raise SceneError(f"bodies[{i}].dirichlet[{j}].select: not plane_a4.json's held strip")
            if "motion" not in d:      # S8's held strip (Form A): at rest at its captured positions, released at release_time
                continue
            if is_cross(scene):      # S8 phase 1: the keys end 0.1 s after the release and the stepper holds the last (check_cross measures them)
                K = cross_key_array(scene, keys, key_dir)
                if K.ndim != 3 or K.shape[1:] != (len(sel), 3) or K.dtype != np.float64:
                    raise SceneError(f"bodies[{i}].dirichlet[{j}].motion.file: keys of shape {K.shape} ({K.dtype}), "
                                     f"the region has {len(sel)} vertices")
            else:
                K = _keys_of(d["motion"], len(sel), frames, f"bodies[{i}].dirichlet[{j}].motion")
            err = float(np.abs(K[0] - V[sel]).max())
            if err > 1e-9:
                raise SceneError(f"bodies[{i}].dirichlet[{j}]: key 0 is {err:.3e} m from the placed rest strip")
    for i, c in enumerate(scene.get("colliders", [])):
        path = asset_path(c["file"])
        if not os.path.isfile(path):
            raise SceneError(f"colliders[{i}].file: {path} does not exist")
        n = len(read_obj_vertices(path))
        if "motion" in c:
            K = _keys_of(c["motion"], n, frames, f"colliders[{i}].motion")
            if float(np.abs(K[0] - read_obj_vertices(path)).max()) > 1e-6:
                raise SceneError(f"colliders[{i}]: key 0 is not the collider's OBJ")


def _keys_of(motion, n, frames, where):
    path = asset_path(motion["file"])
    if not os.path.isfile(path):
        raise SceneError(f"{where}.file: {path} does not exist")
    K = np.load(path, mmap_mode="r")
    if K.ndim != 3 or K.shape[1:] != (n, 3) or K.dtype not in (np.float32, np.float64):
        raise SceneError(f"{where}.file: keys of shape {K.shape} ({K.dtype}), the region has {n} vertices")
    s = int(motion.get("substeps", 1))
    need = math.ceil(frames / s) + 1
    if len(K) < need:
        raise SceneError(f"{where}.file: {len(K)} keys, {frames} frames at {s} steps per key read {need}")
    return np.asarray(K[:1], float)


def check_scene(scene, plane, meta, launch_point=LAUNCH_POSITION, keys=None, key_dir=None):
    """The scene against the parsers' keys, the assets and the scene kind's numbers; `launch_point` is where a launched plane's
    centre must be (S5 E4: --launch-point; the launch set's (1, 1, 1) m by default). S8 phase 1: a crossing scene's keys are `keys`
    (in memory) or the file in `key_dir` (default asset/aero)."""
    check_keys(scene)
    check_assets(scene, plane, meta, keys, key_dir)
    if is_cross(scene):
        check_cross(scene, plane, keys, key_dir)
    elif is_launch(scene):
        check_launch(scene, plane, launch_point)
    elif is_jet_launch(scene):
        check_jet_launch(scene, plane, launch_point)
    elif is_cross_stage(scene):
        check_cross_stage(scene, plane, meta)
    elif is_rig_stage(scene):
        check_rig_stage(scene, plane, meta)
    dryer = [s for s in scene.get("air", {}).get("scene", {}).get("box", {}).get("solids", []) if "outlet" in s]
    want = gtm.jet_cylinder(float(meta["jet"]["shift_m"])) if (is_rig_stage(scene) and meta.get("jet")) else gtm.DRYER
    for s in dryer:            # the air's dryer is the one the throw was planned around and the bake cleared (the rig's: its record's jet)
        if (tuple(s["center"]) != tuple(want["center"]) or s["radius"] != want["radius"]
                or s["length"] != want["length"]):
            raise SceneError(f"the air's dryer {s} is not gen_throw_motion's {want}")


# ------------------------------------------------------------------------------------------------ output
def dumps(obj, indent=2):
    """Deterministic JSON: objects one key per line, arrays of numbers or strings on one line."""
    def fmt(o, level):
        pad, step = " " * (indent * level), " " * indent
        if isinstance(o, dict):
            if not o:
                return "{}"
            return "{\n" + ",\n".join(f"{pad}{step}{json.dumps(k)}: {fmt(v, level + 1)}" for k, v in o.items()) \
                + "\n" + pad + "}"
        if isinstance(o, list):
            if all(not isinstance(x, (dict, list)) for x in o):
                return "[" + ", ".join(json.dumps(x) for x in o) + "]"
            return "[\n" + ",\n".join(f"{pad}{step}{fmt(v, level + 1)}" for v in o) + "\n" + pad + "]"
        return json.dumps(o)
    return fmt(obj, 0) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--no-air", action="store_true", help="write teaser_shell_only.json (no air, no coupling)")
    g.add_argument("--freefall", action="store_true", help="write plane_freefall.json (the plane alone, 0.5 s)")
    g.add_argument("--all", action="store_true", help="write the three scenes")
    gl = ap.add_mutually_exclusive_group()
    gl.add_argument("--glide3", action="store_true",
                    help="S5 Task 4c: --glide with the glide3 throw (hand_meta_glide3.json: the glide2 throw 0.5 m to the +y side of the "
                         "jet's axis, release (1.35, 1.5, 1.25) m along the nose): teaser_glide3.json and teaser_glide3_shell_only.json, "
                         "the same settings and clip, in a 7 x 3 x 2 m box; the block is the fourth static collider")
    gl.add_argument("--glide2", action="store_true",
                    help="S5 Task 4b: --glide with the glide2 throw (hand_meta_glide2.json: the release along the nose from 25 cm "
                         "above the jet's axis, the arm on a block): teaser_glide2.json and teaser_glide2_shell_only.json, the same "
                         "settings, clip and 7 m box; the block is the fourth static collider")
    gl.add_argument("--glide", action="store_true",
                    help="S5 Task 3: the glide throw's scenes from hand_meta_glide.json instead of S4's: teaser_glide.json (the "
                         "staged coupled scene, 2.4 s, L_b %d, coupling.h0 %g s, the nose clip of %g g) and "
                         "teaser_glide_shell_only.json (its validation, 2 s); with --no-air only the shell-only one, with --all "
                         "both; --clip-mass sets the clip (0: none)" % (LAUNCH_FINE_LEVEL, LAUNCH_H0, CLIP_GRAMS))
    ap.add_argument("--check", action="store_true",
                    help="build and check the scenes (all three unless --no-air or --freefall), write nothing, and print "
                         "the arguments that draw the stage in aero_view (the arms, the table's legs, the floor; the "
                         "colliders come from the run)")
    ap.add_argument("--fine-level", type=int, default=None,
                    help="the air's fine_level, L_b (default %d; the launch scenes' %d)" % (FINE_LEVEL, LAUNCH_FINE_LEVEL))
    ap.add_argument("--k-min", type=int, default=None,
                    help="the teaser's contact.K_min (default %d; the other scenes keep 6)" % TEASER_K_MIN)
    ap.add_argument("--h0", type=float, default=None,
                    help="the teaser's coupling.h0, s (default S3 sec. 3.4's cap 0.5 dx_b / 20 m/s at --fine-level, "
                         "rounded down to three significant digits: %g at L_b 4)" % TEASER_H0)
    ap.add_argument("--rel-tol", type=float, default=None,
                    help="the teaser's linear_solver.rel_tol (default %g; the other scenes keep 1e-8)" % TEASER_REL_TOL)
    ap.add_argument("--flowmap-stride", type=int, default=FLOWMAP_STRIDE,
                    help="the air's flowmap_stride (default 1)")
    ap.add_argument("--domain-tiles", default=None, metavar="NX,NY,NZ",
                    help="S5 Task 4: the teaser's air box in level-0 tiles of 1 m (the domain is NX x NY x NZ m), each at least 2 "
                         "(default %s, S4's; %s for the --glide and --glide2 staged scenes, the glide round's box, so --domain-tiles %s "
                         "writes the same bytes with --glide; %s for --glide3, the throw beside the jet). The air refuses a sheet whose "
                         "band reaches the open x+ side's "
                         "layer, so the plane's nose must stay 0.0625 m and the band's margin inside x = NX. Not with "
                         "--no-air, --freefall or --launch-set (no air, or the launch set's 4 m box); --launch takes it (S5 E4)"
                         % (",".join(map(str, DOMAIN_TILES)), ",".join(map(str, GLIDE_DOMAIN_TILES)),
                            ",".join(map(str, GLIDE_DOMAIN_TILES)), ",".join(map(str, GLIDE3_DOMAIN_TILES))))
    ap.add_argument("--floor-z", type=float, default=FLOOR_Z,
                    help="the floor (m): the shell's plane; must be the air's floor (default 0.0625)")
    ap.add_argument("--out-dir", default=CONFIG, help="where the scenes go (default app/config/aero)")
    ap.add_argument("--dt", type=float, default=None,
                    help="the shell-only throw's simulation.dt, s (default %g; its keys' substeps follow from their "
                         "rates; only with --no-air or --all; the glide throw's default is %g)" % (SHELL_ONLY_DT, GLIDE_SHELL_ONLY_DT))
    ap.add_argument("--air-panels", default=None,
                    help="the teaser's panels the air couples to: comma-separated names of plane_a4.json's panels "
                         "(default %s), or 'all' for every triangle (no air_triangles key; every panel named is the "
                         "same); the scenes without air have none" % ",".join(AIR_PANELS))
    ap.add_argument("--clip-mass", type=float, default=None, metavar="GRAMS",
                    help="S5 Task 2: the paper clip, GRAMS of extra mass on the plane's nose as the body's mass_scale, "
                         "added to the scene written (default 0: none, the committed scenes; a clipped S4 scene is written "
                         "as <name>_clip.json); the report of the centre of mass before and after is printed")
    ap.add_argument("--clip-zone", type=float, default=None, metavar="MM",
                    help="the clip's nose zone, mm: the triangles whose centroid is within it of the nose (default %g)"
                         % (CLIP_ZONE_M * 1e3))
    ap.add_argument("--clip-flaps", action="store_true",
                    help="the clip's zone also takes the six flap panels whole (the plan's recipe: --clip-zone %g "
                         "--clip-flaps)" % (RECIPE_ZONE_M * 1e3))
    ap.add_argument("--launch", action="store_true",
                    help="write the hand-free launch scene launch.json (S5 Task 2; launch_TAG.json with --launch-tag): the "
                         "plane alone, pitched %g deg nose up at %g m/s along its nose from (%g, %g, %g), L_b %d, 1.5 s; --clip-mass and "
                         "--no-dryer set its clip and its air" % (LAUNCH_PITCH_DEG, LAUNCH_SPEED, *LAUNCH_POSITION,
                                                                 LAUNCH_FINE_LEVEL))
    ap.add_argument("--launch-set", action="store_true",
                    help="write the launch experiments E1 (no clip, still air), E2 (the clip, still air) and E3 (the clip, "
                         "the dryer on) as launch_e1.json .. launch_e3.json; the clip is --clip-mass (default %g g)"
                         % CLIP_GRAMS)
    ap.add_argument("--jet-launch", type=float, default=None, metavar="PITCH_DEG",
                    help="S8 phase 0: write the jet-launch scene jet_launch_TAG.json (needs --jet-tag): the plane pitched PITCH_DEG nose up, "
                         "at rest, its keel strip held until --hold-until (0 to 90)")
    ap.add_argument("--jet-tag", default=None, help="with --jet-launch: the scene's name, for jet_launch_TAG.json and s8/jet/TAG")
    ap.add_argument("--jet-set", action="store_true",
                    help="S8 phase 0: write the plan's four jet-launch scenes jet_launch_p0, _p10, _p20 and _p10z.json")
    ap.add_argument("--cross-launch", action="store_true",
                    help="S8 phase 1: write the crossing scene cross_TAG.json and its key file (needs --cross-tag): the plane thrown by the "
                         "glide2 throw's schedule from the hold point --cross-hold, turned by --cross-heading about its vertical, through "
                         "the dryer's jet (doc/aero-s8-jet-cross.md)")
    ap.add_argument("--cross-set", action="store_true",
                    help="S8 phase 1: write the plan's five crossing scenes cross_h100, _h103, _h106, _h109, _h100_u6.json and their key files")
    ap.add_argument("--cross-tag", default=None, help="with --cross-launch: the scene's name, for cross_TAG.json, s8/cross/TAG and the key file; "
                                                      "with --cross-stage: the hold, one of %s" % ", ".join(CROSS_STAGE_TAGS))
    ap.add_argument("--cross-stage", action="store_true",
                    help="S8 phase 2: write the staged crossing scenes of one hold (needs --cross-tag h100 .. h109), teaser_cross_TAG.json and "
                         "teaser_cross_TAG_shell_only.json, from hand_meta_cross_TAG.json (doc/aero-s8-jet-cross.md sec. 5, R19); with --check "
                         "they are built and checked and the viewer's arguments printed, nothing written")
    ap.add_argument("--cross-stage-set", action="store_true",
                    help="S8 phase 2: write the staged crossing scenes of the four holds (eight files); with --check as --cross-stage")
    ap.add_argument("--rig-stage", action="store_true",
                    help="S8 phase 3: write the rig scenes of one hold (needs --cross-tag h093, h097, h100 or h106), teaser_rig_TAG.json and "
                         "teaser_rig_TAG_shell_only.json, from hand_meta_rig_TAG.json (doc/aero-s8-jet-cross.md sec. 6, R27); with --check "
                         "they are built and checked and the viewer's arguments printed, nothing written")
    ap.add_argument("--rig-stage-set", action="store_true",
                    help="S8 phase 3: write the rig scenes of the four holds (eight files); with --check as --rig-stage")
    ap.add_argument("--cross-hold", default=None, metavar="X,Y,Z",
                    help="with --cross-launch: the pinch frame's hold point H, m (default %g,%g,%g); use --cross-hold=X,Y,Z for a negative one"
                         % CROSS_HOLD)
    ap.add_argument("--cross-heading", type=float, default=None, metavar="DEG",
                    help="with --cross-launch: the throw's heading, deg from +x toward +y (default %g)" % CROSS_HEADING)
    ap.add_argument("--cross-dryer-speed", type=float, default=None, metavar="U",
                    help="with --cross-launch: the dryer's outlet speed, m/s (default %g)" % CROSS_DRYER_SPEED)
    ap.add_argument("--cross-hold-extra", type=float, default=None, metavar="S",
                    help="with --cross-launch: the hold phase extended by S seconds (default 0; 0.6 for the fifth scene)")
    ap.add_argument("--cross-key-dir", default=None, metavar="DIR",
                    help="where the crossing scenes' key files are written and read (default asset/aero)")
    ap.add_argument("--hold-until", type=float, default=None, metavar="T",
                    help="with --jet-launch or --jet-set: the strip's release time, s (default %g)" % JET_HOLD_S)
    ap.add_argument("--no-dryer", action="store_true",
                    help="with --launch: the air box without the dryer (no solid, no nozzle seed: still air)")
    ap.add_argument("--launch-tag", default=None,
                    help="with --launch: the scene's name, for its file launch_TAG.json and its output directory "
                         "s5/launch/TAG")
    ap.add_argument("--launch-point", default=None, metavar="X,Y,Z",
                    help="with --launch (S5 E4): the placed sheet's centre (the uniform-density centroid), m (default %g,%g,%g, the "
                         "launch set's); use --launch-point=X,Y,Z for a negative coordinate. The jet's axis is the line y = z = 1 m, "
                         "so 1,1,1.25 launches 25 cm above it" % LAUNCH_POSITION)
    a = ap.parse_args(argv)
    if a.dt is not None and not (a.no_air or a.all):
        ap.error("--dt sets the shell-only throw's step: give it with --no-air or --all")
    if a.air_panels is not None and (a.no_air or a.freefall):
        ap.error("--air-panels sets the teaser's coupled panels: give it for the teaser (the default) or with --all")
    teaser_opts = dict(k_min=a.k_min, h0=a.h0, rel_tol=a.rel_tol)
    if any(v is not None for v in teaser_opts.values()) and (a.no_air or a.freefall):
        ap.error("--k-min, --h0 and --rel-tol set the teaser's: give them for the teaser (the default) or with --all")
    launching = a.launch or a.launch_set
    glide = "glide3" if a.glide3 else "glide2" if a.glide2 else a.glide     # False, True (the glide throw), "glide2" or "glide3"
    jetting = a.jet_set or a.jet_launch is not None
    crossing = a.cross_set or a.cross_launch
    rigging = a.rig_stage or a.rig_stage_set                       # S8 phase 3: the rig scenes
    staging = a.cross_stage or a.cross_stage_set or rigging        # S8 phase 2: the staged crossing scenes (phase 3: the rig's)
    if a.cross_set and a.cross_launch:
        ap.error("--cross-launch and --cross-set stand alone: not with each other")
    if sum(bool(x) for x in (a.cross_stage, a.cross_stage_set, a.rig_stage, a.rig_stage_set)) > 1:
        ap.error("--cross-stage, --cross-stage-set, --rig-stage and --rig-stage-set stand alone: not with each other")
    if a.cross_stage and a.cross_tag not in CROSS_STAGE_TAGS:
        ap.error("--cross-stage needs --cross-tag, one of %s" % ", ".join(CROSS_STAGE_TAGS))
    if a.rig_stage and a.cross_tag not in RIG_STAGE_TAGS:
        ap.error("--rig-stage needs --cross-tag, one of %s" % ", ".join(RIG_STAGE_TAGS))
    if staging and (crossing or jetting or a.launch or a.launch_set or a.no_air or a.freefall or a.all or a.no_dryer or a.glide
                    or a.glide2 or a.glide3 or a.hold_until is not None or a.launch_point is not None or a.domain_tiles is not None
                    or a.cross_hold is not None or a.cross_heading is not None or a.cross_dryer_speed is not None
                    or a.cross_hold_extra is not None or a.cross_key_dir is not None
                    or ((a.cross_stage_set or a.rig_stage_set) and a.cross_tag is not None)):
        ap.error("--cross-stage, --cross-stage-set, --rig-stage and --rig-stage-set stand alone (with --check and --out-dir): not with "
                 "--cross-launch, --cross-set, --jet-*, --launch*, --no-air, --freefall, --all, --no-dryer, --glide*, --hold-until, "
                 "--launch-point, --domain-tiles or the other --cross-* options")
    if staging and (a.fine_level is not None or a.k_min is not None or a.h0 is not None or a.rel_tol is not None or a.dt is not None
                    or a.air_panels is not None or a.clip_mass is not None or a.clip_zone is not None or a.clip_flaps
                    or a.flowmap_stride != FLOWMAP_STRIDE or a.floor_z != FLOOR_Z):
        ap.error("the staged crossing scenes take the crossing scenes' settings (doc/aero-s8-jet-cross.md R19, R27): --fine-level, --k-min, "
                 "--h0, --rel-tol, --dt, --air-panels, --clip-*, --flowmap-stride and --floor-z are not for --cross-stage, --cross-stage-set, "
                 "--rig-stage or --rig-stage-set")
    if a.cross_launch:
        if not (a.cross_tag and re.fullmatch(r"[A-Za-z0-9_]+", a.cross_tag)):
            ap.error("--cross-launch needs --cross-tag TAG (letters, digits and underscores)")
        try:
            a.cross_hold = CROSS_HOLD if a.cross_hold is None else tuple(float(x) for x in a.cross_hold.split(","))
        except ValueError:
            a.cross_hold = ()
        if len(a.cross_hold) != 3 or not all(math.isfinite(x) for x in a.cross_hold):
            ap.error("--cross-hold: three numbers, X,Y,Z in metres (for example 1,0.65,1.03)")
        a.cross_heading = CROSS_HEADING if a.cross_heading is None else a.cross_heading
        a.cross_dryer_speed = CROSS_DRYER_SPEED if a.cross_dryer_speed is None else a.cross_dryer_speed
        a.cross_hold_extra = 0.0 if a.cross_hold_extra is None else a.cross_hold_extra
        if not (math.isfinite(a.cross_heading) and -90.0 < a.cross_heading < 90.0):
            ap.error("--cross-heading: degrees, between -90 and 90")
        if not (math.isfinite(a.cross_dryer_speed) and a.cross_dryer_speed > 0.0):
            ap.error("--cross-dryer-speed: m/s, above 0")
        if not (math.isfinite(a.cross_hold_extra) and 0.0 <= a.cross_hold_extra < 10.0):
            ap.error("--cross-hold-extra: seconds, 0 to 10")
    elif any(v is not None for v in (a.cross_hold, a.cross_heading, a.cross_dryer_speed, a.cross_hold_extra)) or (
            a.cross_tag is not None and not (a.cross_stage or a.rig_stage)):
        ap.error("--cross-tag, --cross-hold, --cross-heading, --cross-dryer-speed and --cross-hold-extra belong to --cross-launch "
                 "(--cross-tag also to --cross-stage and --rig-stage)")
    if crossing and (jetting or a.launch or a.launch_set or a.no_air or a.freefall or a.all or a.no_dryer or a.glide or a.glide2
                     or a.glide3 or a.hold_until is not None or a.launch_point is not None or a.domain_tiles is not None):
        ap.error("--cross-launch and --cross-set stand alone: not with --jet-*, --launch*, --no-air, --freefall, --all, --no-dryer, "
                 "--glide*, --hold-until or --domain-tiles")
    if crossing and a.check:
        ap.error("--check checks the committed scenes; it is not combined with --cross-launch or --cross-set (which write)")
    if a.jet_launch is not None and a.jet_set:
        ap.error("--jet-launch and --jet-set stand alone: not with each other")
    if a.jet_launch is not None:
        if not (a.jet_tag and re.fullmatch(r"[A-Za-z0-9_]+", a.jet_tag)):
            ap.error("--jet-launch needs --jet-tag TAG (letters, digits and underscores)")
        if not (math.isfinite(a.jet_launch) and 0.0 <= a.jet_launch < 90.0):
            ap.error("--jet-launch: the pitch in degrees, 0 to 90 (nose up)")
    elif a.jet_tag is not None:
        ap.error("--jet-tag belongs to --jet-launch")
    if a.hold_until is not None:
        if not jetting:
            ap.error("--hold-until belongs to --jet-launch and --jet-set")
        if not (math.isfinite(a.hold_until) and 0.0 < a.hold_until < LAUNCH_DURATION):
            ap.error("--hold-until: a time in (0, %g) s" % LAUNCH_DURATION)
    if jetting and (a.launch or a.launch_set or a.no_air or a.freefall or a.all or a.no_dryer or glide):
        ap.error("--jet-launch and --jet-set stand alone: not with --launch, --launch-set, --no-air, --freefall, --all, --no-dryer or --glide*")
    domain_tiles = None
    if a.domain_tiles is not None:
        if a.no_air or a.freefall or a.launch_set or a.jet_set:
            ap.error("--domain-tiles sets the air box of the teaser (the default), of --all or of one --launch (the shell-only "
                     "scene and the free fall have no air; the launch set keeps the 4 m box)")
        try:
            domain_tiles = tuple(int(s) for s in a.domain_tiles.split(","))
        except ValueError:
            domain_tiles = ()
        if len(domain_tiles) != 3:
            ap.error("--domain-tiles: three integers, NX,NY,NZ (for example 7,2,2)")
    launch_point = None
    if a.launch_point is not None:
        if not (a.launch or a.jet_launch is not None):
            ap.error("--launch-point belongs to --launch and --jet-launch (the launch set and --jet-set keep their points)")
        try:
            launch_point = tuple(float(s) for s in a.launch_point.split(","))
        except ValueError:
            launch_point = ()
        if len(launch_point) != 3 or not all(math.isfinite(x) for x in launch_point):
            ap.error("--launch-point: three numbers, X,Y,Z in metres (for example 1,1,1.25)")
    if launching and (a.no_air or a.freefall or a.all or (a.launch and a.launch_set)):
        ap.error("--launch and --launch-set stand alone: not with --no-air, --freefall, --all or each other")
    if glide and (launching or a.freefall):
        ap.error("--glide, --glide2 and --glide3 write the glide throws' coupled and shell-only scenes: not with --launch, --launch-set or "
                 "--freefall")
    if (a.no_dryer or a.launch_tag is not None) and not a.launch:
        ap.error("--no-dryer and --launch-tag belong to --launch")
    if (a.clip_zone is not None or a.clip_flaps) and a.clip_mass is None and not a.launch_set:
        ap.error("--clip-zone and --clip-flaps shape the clip: give --clip-mass")
    if a.launch_set and a.clip_mass is not None and not a.clip_mass > 0.0:
        ap.error("--launch-set needs a clip (E2 and E3): --clip-mass must be > 0")
    if a.fine_level is None:
        a.fine_level = LAUNCH_FINE_LEVEL if (launching or jetting or crossing or glide or staging) else FINE_LEVEL
    if jetting and a.check:
        ap.error("--check checks the committed scenes; it is not combined with --jet-launch or --jet-set (which write)")
    if launching or jetting or crossing:
        return write_launch(a, position=launch_point, domain_tiles=domain_tiles)
    air_panels = a.air_panels if a.air_panels is not None else ",".join(AIR_PANELS)
    # the families written in one run: S4's scenes or one glide throw's, or (S8 phase 2) the staged crossing scenes of one hold or
    # of the four, each from its own record; the staged crossing scenes are always both kinds (the coupled scene and its validation)
    families = ([f"cross_{a.cross_tag}"] if a.cross_stage else [f"cross_{t}" for t in CROSS_STAGE_TAGS] if a.cross_stage_set
                else [f"rig_{a.cross_tag}"] if a.rig_stage else [f"rig_{t}" for t in RIG_STAGE_TAGS] if a.rig_stage_set
                else [glide])
    built = []
    for fam_name in families:
        clip_kw = dict(clip_grams=(CLIP_GRAMS if fam_name else 0.0) if a.clip_mass is None else a.clip_mass,
                       clip_zone_m=CLIP_ZONE_M if a.clip_zone is None else 1e-3 * a.clip_zone, clip_flaps=a.clip_flaps)
        kinds = ["teaser", "shell_only", "freefall"] if (a.all or (a.check and not (a.no_air or a.freefall))) else (
            ["shell_only"] if a.no_air else ["freefall"] if a.freefall else ["teaser"])
        fam = glide_family(fam_name)
        if fam:
            kinds = [k for k in kinds if k != "freefall"]
        if staging:
            kinds = ["teaser", "shell_only"]
        names = fam[1] if fam else OUTPUTS
        meta_path = os.path.join(ASSET, fam[2]) if fam else None
        if fam and not os.path.isfile(meta_path):
            print(f"REFUSED (nothing written): {meta_path} does not exist: run tool/plane/bake_hand.py --throw {fam[0]}", file=sys.stderr)
            return 2
        plane, meta = load_records(meta_path=meta_path) if fam else load_records()
        try:
            scenes = {k: build_scene(k, plane, meta, a.floor_z, a.fine_level, a.flowmap_stride,
                                     a.dt if k == "shell_only" else None, air_panels,
                                     **clip_kw, **(teaser_opts if k == "teaser" else {}), glide=fam_name,
                                     domain_tiles=domain_tiles if k == "teaser" else None) for k in kinds}
            report = (clip_report(nose_clip(plane, clip_kw["clip_grams"], clip_kw["clip_zone_m"], a.clip_flaps))
                      if clip_kw["clip_grams"] else [])
        except SceneError as e:
            print(f"REFUSED (nothing written): {e}", file=sys.stderr)
            return 2
        built.append((fam, names, plane, meta, scenes, report, clip_kw))
    printed = None
    for fam, names, plane, meta, scenes, report, clip_kw in built:
        if report and report != printed:                   # the clip's report once (the set's four families share the clip)
            print("\n".join(report))
            printed = report
        if not a.check:
            continue
        for k, scene in scenes.items():
            print(f"checked {names[k]}: {len(scene.get('colliders', []))} colliders "
                  f"({', '.join(c['name'] for c in scene.get('colliders', [])) or 'none'}), {len(scene['bodies'])} body, "
                  f"{scene['simulation']['frames']} frames of {scene['simulation']['dt']:g} s")
        give, drawn, extra_args = viewer_arguments(meta, a.floor_z)
        print("aero_view <run_dir> " + " ".join(give))
        print("  (drawn from the run's colliders, nothing to pass: " + ", ".join(drawn) + ")")
        print("  (S4's --cylinder for the air's dryer is not passed: the dryer's mesh, a collider, is drawn in its place)")
        print("  (a run without those colliders needs also: " + " ".join(extra_args) + ")")
    if a.check:
        plane, meta = built[0][2], built[0][3]
        committed = not (a.no_air or a.freefall or glide or staging)      # --check alone: the committed scenes of S8 too
        if committed and os.path.normcase(os.path.abspath(a.out_dir)) == os.path.normcase(os.path.abspath(CONFIG)):
            missing = [n for n in COMMITTED_S8_SCENES if not os.path.isfile(os.path.join(CONFIG, n))]
            if missing:                                                 # S8's cleanup: the demo's pair must be there
                print(f"REFUSED: the committed S8 scenes {', '.join(missing)} are missing from {CONFIG}", file=sys.stderr)
                return 2
        try:
            jet_lines = check_jet_files(a.out_dir, plane, meta) if committed else []
            cross_lines = check_cross_files(a.out_dir, plane, meta, a.cross_key_dir) if committed else []
            stage_lines = check_cross_stage_files(a.out_dir, plane) if committed else []
            rig_lines = check_rig_stage_files(a.out_dir, plane) if committed else []
        except SceneError as e:
            print(f"REFUSED: {e}", file=sys.stderr)
            return 2
        for lines in (jet_lines, cross_lines, stage_lines, rig_lines):
            if lines:
                print("\n".join(lines))
        return 0
    os.makedirs(a.out_dir, exist_ok=True)
    for fam, names, plane, meta, scenes, report, clip_kw in built:
        for k, scene in scenes.items():
            path = os.path.join(a.out_dir, names[k].replace(".json", "_clip.json") if (clip_kw["clip_grams"] and not fam)
                                else names[k])
            with open(path, "w", encoding="ascii", newline="\n") as f:
                f.write(dumps(scene))
            print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
