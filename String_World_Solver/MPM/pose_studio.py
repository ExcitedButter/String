#!/usr/bin/env python
"""Pose studio: interactively pose the dual Sharpa hands and record keyframes.

A live ViewerGL window with an imgui panel (left side, under "Example
Options"). Author the grasp the way YOU see it:

  - DRAG THE HANDS: each hand carries a 3D translate gizmo — left-drag its
    arrows/planes and the whole arm follows via live IK (right-drag still
    orbits the camera). Releasing snaps the gizmo back onto the hand.
  - IK mode sliders fine-tune the same target numerically
  - Jog mode: 6 joint sliders per arm for direct posing (orientation!)
  - fingers / thumb curl sliders per hand; "mirror R from L" for symmetry
  - seed buttons (home / piano basin) to start from a known pose
  - "grip" checkbox per hand: marks keyframes where the hand should hold
    the bread (drives sticky pads + grip bridge on replay)
  - Add keyframe / update / delete; duration slider per keyframe;
    Play previews the interpolated trajectory in the window
  - Save writes outputs/keyframes.npz — replay it in the tear sim with:
        uv run python run_tear.py --traj-file outputs/keyframes.npz

The orange loaf is drawn as a static reference; the panel shows live
table-clearance and loaf-overlap warnings while you pose.

    uv run python pose_studio.py [--load outputs/keyframes.npz]
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import pyglet
# the default shadow-window creation intermittently fails with
# "No standard config is available" when the GPU is busy; a single-window
# app does not need it
pyglet.options["shadow_window"] = False

import numpy as np
import warp as wp

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from robot_scene import (EETracker, YamSharpaBench, build_second_hand,
                         set_hand_groups, sphere_state_for)
from check_ik_clearance import (LOAF_C, LOAF_HL, LOAF_R, LOAF_SQ, PIANO_SEED,
                                arm_tip)

MIRROR = np.array([-1.0, 1.0, 1.0, 1.0, -1.0, -1.0])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--out", default="outputs/keyframes.npz")
    ap.add_argument("--load", default=None)
    args = ap.parse_args()
    wp.init()

    bench = YamSharpaBench(device=args.device, hand_side="left", with_table=True)
    specs = {"l": bench.sphere_specs, "r": build_second_hand(bench, bench.right)}
    arms = {"l": bench.left, "r": bench.right}
    iks = {"l": EETracker(bench, iters=15, arm=bench.left),
           "r": EETracker(bench, iters=15, arm=bench.right)}
    sl = {k: slice(a.dof_start, a.dof_start + 6) for k, a in arms.items()}
    repo = os.path.dirname(os.path.abspath(__file__))
    qcal = np.load(os.path.join(repo, "calib", "home_joint_q.npz"))
    seeds = {"home": {"l": qcal["left_q"], "r": qcal["right_q"]}}
    if os.path.exists(PIANO_SEED):
        p = np.load(PIANO_SEED)
        seeds["piano"] = {"l": p["left_q"], "r": p["right_q"]}
    bench.joint_q[sl["l"]] = seeds["home"]["l"]
    bench.joint_q[sl["r"]] = seeds["home"]["r"]

    # any link along the arm can be the IK terminal: drag it and only the
    # joints upstream of it move
    TERMINALS = ["hand", "wrist", "link5", "link4", "link3", "link2"]

    def apply_terminal(name):
        for k, side in (("l", "left"), ("r", "right")):
            if name == "hand":
                iks[k].set_terminal(None)
                continue
            lbl = f"{side}_wrist_mount" if name == "wrist" else f"{side}_{name}"
            body = [i for i, l in enumerate(bench.body_labels)
                    if l.endswith(lbl)][0]
            n = 6 if name == "wrist" else int(name[-1])
            iks[k].set_terminal(body, None, n)

    st = {
        "hand": "l", "mode": "ik", "mirror": False, "terminal": 0,
        "target": {"l": None, "r": None},          # filled after first FK
        "fingers": {"l": 0.0, "r": 0.0},
        "thumb": {"l": 0.0, "r": 0.0},
        "grip": {"l": False, "r": False},
        "dur": 1.0,
        "frames": [],        # list of keyframe dicts
        "sel": -1,
        "playing": False, "play_t": 0.0,
        "msg": "",
    }

    body_q = bench._fk()
    for k in ("l", "r"):
        st["target"][k] = arm_tip(bench, arms[k], body_q)

    def snapshot():
        return dict(
            left_q=bench.joint_q[sl["l"]].copy(),
            right_q=bench.joint_q[sl["r"]].copy(),
            fingers=np.array([st["fingers"]["l"], st["fingers"]["r"]]),
            thumb=np.array([st["thumb"]["l"], st["thumb"]["r"]]),
            grip=np.array([st["grip"]["l"], st["grip"]["r"]]),
            dur=float(st["dur"]),
        )

    def restore(kf):
        bench.joint_q[sl["l"]] = kf["left_q"]
        bench.joint_q[sl["r"]] = kf["right_q"]
        st["fingers"]["l"], st["fingers"]["r"] = kf["fingers"]
        st["thumb"]["l"], st["thumb"]["r"] = kf["thumb"]
        st["grip"]["l"], st["grip"]["r"] = bool(kf["grip"][0]), bool(kf["grip"][1])
        st["dur"] = float(kf["dur"])
        bq = bench._fk()
        for k in ("l", "r"):
            st["target"][k] = arm_tip(bench, arms[k], bq)

    def save(path):
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        F = st["frames"]
        np.savez(path,
                 left_q=np.array([f["left_q"] for f in F]),
                 right_q=np.array([f["right_q"] for f in F]),
                 fingers=np.array([f["fingers"] for f in F]),
                 thumb=np.array([f["thumb"] for f in F]),
                 grip=np.array([f["grip"] for f in F]),
                 dur=np.array([f["dur"] for f in F]))
        st["msg"] = f"saved {len(F)} keyframes -> {path}"

    def load(path):
        d = np.load(path)
        st["frames"] = [dict(left_q=d["left_q"][i], right_q=d["right_q"][i],
                             fingers=d["fingers"][i], thumb=d["thumb"][i],
                             grip=d["grip"][i], dur=float(d["dur"][i]))
                        for i in range(len(d["dur"]))]
        st["sel"] = len(st["frames"]) - 1
        if st["frames"]:
            restore(st["frames"][st["sel"]])
        st["msg"] = f"loaded {len(st['frames'])} keyframes"

    if args.load and os.path.exists(args.load):
        load(args.load)

    # ------------------------------------------------------------------ UI
    # NOTE: do not import render_mesh here — importing it switches pyglet
    # into headless EGL mode and windowed creation then fails
    import math

    import pyglet  # noqa: F401
    from newton.viewer import ViewerGL

    def look_at(pos, target):
        d = np.asarray(target, float) - np.asarray(pos, float)
        yaw = math.degrees(math.atan2(d[1], d[0]))
        pitch = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
        return wp.vec3(*pos), pitch, yaw

    viewer = None
    for attempt in range(4):
        try:
            viewer = ViewerGL(width=1600, height=1000)
            break
        except Exception as e:  # transient GLX config failures under GPU load
            print(f"[pose_studio] viewer init failed ({e}); retrying...")
            time.sleep(2.0)
    if viewer is None:
        sys.exit("could not create the GL window after 4 attempts — "
                 "try again when the GPU is less busy")
    viewer.set_model(bench.model)
    viewer.set_camera(*look_at([0.0, 120.0, 45.0], [0.0, 30.0, 5.0]))

    limits = {k: (iks[k].lo.copy(), iks[k].hi.copy()) for k in ("l", "r")}

    def _ui(imgui):
        k = st["hand"]
        if imgui.radio_button("left hand", k == "l"):
            st["hand"] = "l"
        imgui.same_line()
        if imgui.radio_button("right hand", k == "r"):
            st["hand"] = "r"
        _, st["mirror"] = imgui.checkbox("mirror", st["mirror"])
        ch, st["terminal"] = imgui.combo("terminal", st["terminal"], TERMINALS)
        if ch:
            apply_terminal(TERMINALS[st["terminal"]])
        if imgui.radio_button("IK mode", st["mode"] == "ik"):
            st["mode"] = "ik"
        imgui.same_line()
        if imgui.radio_button("joint jog", st["mode"] == "jog"):
            st["mode"] = "jog"
        k = st["hand"]
        if st["mode"] == "ik":
            t = st["target"][k]
            _, t[0] = imgui.slider_float("x [m]", float(t[0]), -0.45, 0.45)
            _, t[1] = imgui.slider_float("y [m]", float(t[1]), 0.05, 0.55)
            _, t[2] = imgui.slider_float("z [m]", float(t[2]), 0.005, 0.45)
        else:
            q = bench.joint_q[sl[k]]
            lo, hi = limits[k]
            for j in range(6):
                ch, v = imgui.slider_float(f"j{j+1}", float(q[j]),
                                           float(lo[j]), float(hi[j]))
                if ch:
                    q[j] = v
        _, st["fingers"][k] = imgui.slider_float(
            "fingers", float(st["fingers"][k]), 0.0, 1.0)
        _, st["thumb"][k] = imgui.slider_float(
            "thumb", float(st["thumb"][k]), 0.0, 1.0)
        _, st["grip"][k] = imgui.checkbox(f"grip ({k})", st["grip"][k])
        if "piano" in seeds and imgui.button("seed: piano"):
            bench.joint_q[sl["l"]] = seeds["piano"]["l"]
            bench.joint_q[sl["r"]] = seeds["piano"]["r"]
            bq = bench._fk()
            for kk in ("l", "r"):
                st["target"][kk] = arm_tip(bench, arms[kk], bq)
        imgui.same_line()
        if imgui.button("seed: home"):
            bench.joint_q[sl["l"]] = seeds["home"]["l"]
            bench.joint_q[sl["r"]] = seeds["home"]["r"]
            bq = bench._fk()
            for kk in ("l", "r"):
                st["target"][kk] = arm_tip(bench, arms[kk], bq)
        imgui.separator()
        _, st["dur"] = imgui.slider_float("transition [s]", st["dur"], 0.2, 4.0)
        if imgui.button("add keyframe"):
            st["frames"].append(snapshot())
            st["sel"] = len(st["frames"]) - 1
            st["msg"] = f"added #{st['sel']}"
        imgui.same_line()
        if imgui.button("update sel") and 0 <= st["sel"] < len(st["frames"]):
            st["frames"][st["sel"]] = snapshot()
            st["msg"] = f"updated #{st['sel']}"
        imgui.same_line()
        if imgui.button("delete sel") and 0 <= st["sel"] < len(st["frames"]):
            st["frames"].pop(st["sel"])
            st["sel"] = min(st["sel"], len(st["frames"]) - 1)
        n = len(st["frames"])
        if n:
            ch, v = imgui.slider_int("keyframe", max(st["sel"], 0), 0, n - 1)
            if ch:
                st["sel"] = v
                restore(st["frames"][v])
        if imgui.button("play" if not st["playing"] else "stop"):
            st["playing"] = not st["playing"]
            st["play_t"] = 0.0
        imgui.same_line()
        if imgui.button("save"):
            save(args.out)
        imgui.same_line()
        if imgui.button("load") and os.path.exists(args.out):
            load(args.out)
        imgui.text(f"{n} keyframes  sel={st['sel']}")
        if st["msg"]:
            imgui.text_wrapped(st["msg"])
        # live warnings
        cl, rl = sphere_state_for(specs["l"], _ui.body_q)
        cr, rr = sphere_state_for(specs["r"], _ui.body_q)
        clear = min((cl[:, 2] - rl).min(), (cr[:, 2] - rr).min())
        col = (0.9, 0.3, 0.2, 1) if clear < 0 else (0.4, 0.85, 0.4, 1)
        imgui.text_colored(col, f"table clearance {clear*1000:+.0f} mm")

    viewer.register_ui_callback(_ui, position="side")

    # loaf reference points
    npts = 3500
    rng = np.random.default_rng(0)
    t = rng.uniform(-LOAF_HL, LOAF_HL, npts)
    ang = rng.uniform(0, 2 * np.pi, npts)
    rad = LOAF_R * np.sqrt(rng.uniform(0, 1, npts))
    pts = np.stack([t + LOAF_C[0], LOAF_C[1] + rad * np.cos(ang),
                    LOAF_R * LOAF_SQ + rad * np.sin(ang) * LOAF_SQ], 1) * 100.0
    pts_wp = wp.array(pts.astype(np.float32), dtype=wp.vec3)
    cols = wp.array(np.tile([[0.95, 0.6, 0.15]], (npts, 1)).astype(np.float32),
                    dtype=wp.vec3)

    # draggable per-hand gizmos (world units = cm); ImGuizmo mutates these
    # transforms in place while the user drags
    giz_tf = {}
    for k in ("l", "r"):
        t = st["target"][k]
        giz_tf[k] = wp.transform(wp.vec3(*(np.asarray(t) * 100.0)),
                                 wp.quat_identity())

    frame_dt = 1.0 / 30.0
    print("[pose_studio] window open — panel under 'Example Options' (press H "
          "if hidden). Save writes", args.out)
    while viewer.is_running():
        if st["playing"] and len(st["frames"]) >= 2:
            # advance through the interpolated trajectory
            st["play_t"] += frame_dt
            tt = st["play_t"]
            for i in range(1, len(st["frames"])):
                d = st["frames"][i]["dur"]
                if tt <= d or i == len(st["frames"]) - 1:
                    a = np.clip(tt / d, 0.0, 1.0)
                    a = a * a * (3.0 - 2.0 * a)
                    f0, f1 = st["frames"][i - 1], st["frames"][i]
                    bench.joint_q[sl["l"]] = f0["left_q"] + a * (f1["left_q"] - f0["left_q"])
                    bench.joint_q[sl["r"]] = f0["right_q"] + a * (f1["right_q"] - f0["right_q"])
                    fi = f0["fingers"] + a * (f1["fingers"] - f0["fingers"])
                    th = f0["thumb"] + a * (f1["thumb"] - f0["thumb"])
                    set_hand_groups(bench, bench.left, fi[0], th[0])
                    set_hand_groups(bench, bench.right, fi[1], th[1])
                    if a >= 1.0 and i == len(st["frames"]) - 1:
                        st["playing"] = False
                    break
                tt -= d
        else:
            dragging = bool(getattr(viewer, "gizmo_is_using", False))
            if dragging:
                # gizmo positions (mutated by the drag) become the IK targets
                for k in ("l", "r"):
                    p = wp.transform_get_translation(giz_tf[k])
                    st["target"][k] = np.array([p[0], p[1], p[2]]) / 100.0
            if st["mode"] == "ik" or dragging:
                for k in ("l", "r"):
                    iks[k].track(np.asarray(st["target"][k]) * 100.0,
                                 np.eye(3), rot_weight=0.0)
            if st["mirror"]:
                bench.joint_q[sl["r"]] = bench.joint_q[sl["l"]] * MIRROR
                st["fingers"]["r"] = st["fingers"]["l"]
                st["thumb"]["r"] = st["thumb"]["l"]
            set_hand_groups(bench, bench.left, st["fingers"]["l"], st["thumb"]["l"])
            set_hand_groups(bench, bench.right, st["fingers"]["r"], st["thumb"]["r"])
        body_q = bench._fk()
        _ui.body_q = body_q
        if not st["playing"] and not bool(getattr(viewer, "gizmo_is_using", False)):
            # not being dragged: keep the handles glued to the terminals
            for k in ("l", "r"):
                p, _ = iks[k]._ee_pose(body_q)  # cm, honors the terminal
                giz_tf[k] = wp.transform(wp.vec3(*p), wp.quat_identity())
                st["target"][k] = np.asarray(p) / 100.0
        viewer.begin_frame(0.0)
        viewer.log_state(bench.state)
        viewer.log_points("/loaf", pts_wp, radii=0.45, colors=cols)
        if not st["playing"]:
            for k in ("l", "r"):
                viewer.log_gizmo(f"hand_{k}", giz_tf[k], rotate=())
        viewer.end_frame()

    viewer.close()
    if st["frames"]:
        save(args.out)


if __name__ == "__main__":
    main()
