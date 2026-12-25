#!/usr/bin/env python
"""Harp playing: a joint trajectory for the two YAM arms with Sharpa hands that plucks the strings of the concert harp of
tool/gen_harp.py (asset/harp/harp_layout.json: 47 strings, their pluck points at the layout's playing height), by IK. The
harp stands with its string plane at x = 0; the LEFT hand plays from x < 0 and the RIGHT hand from x > 0, as a harpist's
two hands do, with the index, middle and ring fingers under a fingering rule.

The hand's posture: the fingers point straight into the string plane with the palm toward the harpist (the only orientation
the Sharpa wrist holds with room to spare: every other palm direction pins a wrist joint at its limit), so the fingers sit one
above the other along the string, 2 cm apart. A group of up to three adjacent strings is taken by the index (its highest,
treble-most string), the middle and the ring finger, each playing 2 cm lower on its string than the finger above, as a
harpist's fingers stagger; a note outside the current group places the hand over a new group chosen from the notes ahead
(the harpist's thumb is held clear: with the palm toward the harpist it points up, away from the strings).

A pluck, per note (a strum with one fingertip: the Sharpa fingertip bulb is 14.7 mm across, more than the gap between
strings, so it cannot be placed between two strings as a harpist places a finger pad; it pushes the string from its hand's
side instead):
  move    the hand travels beside the string plane (--hover-x cm from it) until the finger is --strum-from cm beside the
          string along its in-plane normal; the finger half-extends (--curl-ready)
  place   the fingertip comes to --x-clear cm before the plane, the finger extending further (--curl-extended)
  pluck   the strum: the fingertip sweeps across the string along the in-plane normal toward the pad side, from --strum-from
          to --strum-to, dipping --hook-x cm past the plane at the string on a parabola, while the finger closes toward the
          palm (--curl-closed): the finger does the closing, the arm the rest of the path; the string rides over the bulb
          and slides off its side: whether and when it leaves is decided by the solver's contact and friction, not here
  back    the fingertip returns to the hover line; the finger relaxes to --curl-ready, and to --curl-rest when another finger
          plays next
The melody (--tune) is a list of (beat, hand, note); --tempo seconds per beat. Diagnostics include the clearance of every
arm and hand to the harp's frame and the two hands to each other.

    uv run python tool/ik/gen_harp_motion.py [options] --out output/ik/harp      # -> motion.npz, report.json, notes.json
    uv run python tool/bake_hand_motion.py --motion output/ik/harp/motion.npz --out asset/harp

Output npz (lengths cm, rig frame): joint_q [F, 56], fps, phase_names/start/end (the LEFT hand's phases; the right hand's in
scene["right_phases"]), body_q [F, 86, 7], body_names, joint_names, target_left/target_right [F, 7] (fingertip target
xyz, NaN x 3, mode 0), table_exact_cm, arm_gap_cm, arm_gap_exact_cm, thumb_finger_gap_cm, scene."""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), "robot"), os.path.dirname(HERE)]
from robot_scene import YamSharpaBench  # noqa: E402
from yam_kin import Above, ArmKin, Axis, Point, Posture, Proxies, exact_gap, hand_mirror_signs  # noqa: E402
from hand_points import FINGER_TIP, TIP_DIR, PAD_N, DIP_TIES, FINGERS, CAP, BACK, TCAP, PALM, minjerk, cruise  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
M = np.array([-1.0, 1.0, 1.0])     # the right hand: the left hand's task-frame targets mirrored about the string plane
NOTES = []                         # the layout's string names, bass first (C1..G7 for the concert harp)
# (beat, hand, note): "twinkle" = Twinkle Twinkle Little Star, first phrase, melody right, bass left on beats 1 and 3
def arpeggio_tune(chords, left, right):
    """Alternating-hand arpeggios: per chord the left hand plays its four notes on the beats and the right hand its four on
    the half-beats, so the two hands weave one stream of notes across the strings."""
    out = []
    for c, name in enumerate(chords):
        for k, n in enumerate(left[name]): out.append((4 * c + k, "L", n))
        for k, n in enumerate(right[name]): out.append((4 * c + k + 0.5, "R", n))
    return out


ARP_L = {"C": ["C3", "G3", "E3", "G3"], "F": ["F3", "C4", "A3", "C4"], "G": ["G3", "D4", "B3", "D4"], "Am": ["A3", "E4", "C4", "E4"]}
ARP_R = {"C": ["E4", "G4", "C5", "G4"], "F": ["F4", "A4", "C5", "A4"], "G": ["G4", "B4", "D5", "B4"], "Am": ["E4", "A4", "C5", "A4"]}
TUNES = {
    # (beat, hand, note): "arpeggio": a 28-beat chord sequence C F G C Am G C rolled as alternating-hand arpeggios (56 notes); at
    # 0.65 s per beat with the lead and the ring it lasts 22 s
    "arpeggio": arpeggio_tune(["C", "F", "G", "C", "Am", "G", "C"], ARP_L, ARP_R),
    # "twinkle" = Twinkle Twinkle Little Star, first phrase, melody right, bass left on beats 1 and 3
    "twinkle": [(0, "R", "C4"), (1, "R", "C4"), (2, "R", "G4"), (3, "R", "G4"), (4, "R", "A4"), (5, "R", "A4"), (6, "R", "G4"),
                (8, "R", "F4"), (9, "R", "F4"), (10, "R", "E4"), (11, "R", "E4"), (12, "R", "D4"), (13, "R", "D4"), (14, "R", "C4"),
                (0, "L", "C3"), (2, "L", "G3"), (4, "L", "F3"), (6, "L", "C3"), (8, "L", "F3"), (10, "L", "C3"), (12, "L", "G3"), (14, "L", "C3")],
    "scale": [(i, "R" if i % 2 == 0 else "L", n) for i, n in enumerate(["C4", "D4", "E4", "F4", "G4", "A4", "B4", "C5"])],
    "one": [(0, "R", "A4")],
}


def fingering(strings_idx, fingers, max_span=5):
    """Harp fingering: consecutive notes are grouped while the group uses at most as many distinct strings as there are fingers
    and spans at most `max_span` strings (a sixth: the hand's reach); within a group the highest (treble-most) string is the
    first finger's (the index), the next the middle's, the next the ring's, as a harpist places the fingers of a chord or an
    arpeggio; a note that does not fit starts a new group. String indices count up toward the treble."""
    n = len(fingers); out = [None] * len(strings_idx); i = 0
    while i < len(strings_idx):
        grp = [i]; j = i + 1
        while j < len(strings_idx):
            cand = [strings_idx[k] for k in grp] + [strings_idx[j]]
            if len(set(cand)) <= n and max(cand) - min(cand) <= max_span: grp.append(j); j += 1
            else: break
        distinct = sorted(set(strings_idx[k] for k in grp), reverse=True)
        for k in grp: out[k] = fingers[distinct.index(strings_idx[k])]
        i = j
    return out


class FrameClearance:
    """Clearance of an arm (its link meshes' vertices, from the upper arm outward) to the harp's frame mesh: the distance to the
    nearest frame triangle, and how many vertices lie inside one of the frame's convex parts (soundbox, column, capital, base),
    which the unsigned distance cannot tell. The frame is the layout directory's harp_frame_simple.obj (the convex-part frame
    of tool/gen_harp.py, which contains the Blender body), in metres."""

    def __init__(self, layout, args):
        import trimesh
        d = os.path.dirname(args.layout if os.path.isabs(args.layout) else os.path.join(ROOT, args.layout))
        path = os.path.join(d, "harp_frame_simple.obj")
        if not os.path.exists(path): path = os.path.join(d, "harp_frame.obj")
        V, Fc = [], []
        for l in open(path):
            if l.startswith("v "): V.append([float(x) for x in l.split()[1:4]])
            elif l.startswith("f "): Fc.append([int(x.split("/")[0]) - 1 for x in l.split()[1:4]])
        V = np.array(V) * 100.0; Fc = np.array(Fc)                                   # cm, rig frame
        self.mesh = trimesh.Trimesh(V, Fc, process=False)
        self.query = trimesh.proximity.ProximityQuery(self.mesh)
        self.hulls = []       # (name, face normals, offsets): a point is inside a convex part when it is behind every face plane
        for name, (o, e) in layout["frame"].get("groups", {}).items():
            if name in ("soundbox", "column", "capital", "base", "column_foot"):
                h = trimesh.Trimesh(V[o:e]).convex_hull
                N = np.asarray(h.face_normals); D = -np.einsum("ij,ij->i", N, h.vertices[h.faces[:, 0]])
                self.hulls.append((name, N, D, np.asarray(h.bounds)))
        self.stride = args.frame_stride

    def __call__(self, px, fk):
        pts = px.mesh_points(fk, "link2", stride=self.stride)
        _, d, _ = self.query.on_surface(pts)
        i = int(np.argmin(d)); inside = 0
        for name, N, D, bb in self.hulls:
            sel = (pts > bb[0] - 0.1).all(1) & (pts < bb[1] + 0.1).all(1)
            if sel.any(): inside += int(((pts[sel] @ N.T + D) <= 1e-6).all(1).sum())
        b0 = px.kin.b("link2"); n = 0; who = "?"
        for b, v in px.verts.items():
            if b < b0: continue
            m = len(v[::self.stride])
            if n <= i < n + m: who = px.kin.names[b]; break
            n += m
        return float(d[i]), inside, who


class HarpHand:
    def __init__(self, bench, side, args, layout, mirror_signs=None, finger="index"):
        self.side, self.args = side, args
        self.kin = k = ArmKin(bench, side)
        self.px = Proxies(bench, k)
        self.right = side == "right"
        self.mirror_signs = mirror_signs
        self.set_finger(finger)
        self.tip_dir = np.array(args.tip_dir) / np.linalg.norm(args.tip_dir)
        self.pad_dir = np.array(args.pad_dir_vec) / np.linalg.norm(args.pad_dir_vec)
        self.phases = []; self.palm_axes = None; self.last_hinge = 0.0
        # the soundboard's plane (normal toward the strings, through the board's bottom edge): the hand stays --board-gap in front
        # of it; the plane has no x component, so it is the same for the mirrored hand
        self.board = None
        if layout is not None and getattr(args, "board_gap", 0.0) > 0:
            n = np.array(layout["board_normal"], float); foot = np.array(layout["frame"]["foot"], float)
            self.board = (tuple(n), float(n @ foot) + args.board_gap)

    def sign(self, joint):
        """The joint's sign for this hand (the right hand's finger joints mirror the left's)."""
        j = self.kin.jidx[joint]
        return float(self.mirror_signs[j - 6]) if (self.right and self.mirror_signs is not None and j >= 6) else 1.0

    def set_curl(self, q, finger, c):
        k = self.kin
        for jn, v in ((finger + "_MCP_FE", c), (finger + "_PIP", c), (finger + "_DIP", 0.6 * c)):
            q[k.jidx[jn]] = self.sign(jn) * v
        return q

    def set_finger(self, finger, curl=None):
        """The finger that plays: the IK's variables are the six arm joints only (every finger follows its schedule exactly,
        so the finger's closing is what was asked and the arm carries the fingertip path); the hand shape has the playing
        finger at --curl-ready (or `curl`) and the other fingers curled out of the way."""
        k = self.kin; args = self.args
        self.finger = finger
        self.vars = list(k.ARM)
        q = np.zeros(k.n_q)
        for n, v in zip(("thumb_CMC_FE", "thumb_MCP_FE", "thumb_IP"), args.thumb): q[k.jidx[n]] = self.sign(n) * v
        for f in FINGERS: self.set_curl(q, f, (args.curl_ready if curl is None else curl) if f == finger else args.curl_rest)
        self.q_shape = q

    def world(self, v):
        return np.asarray(v, float) * (M if self.right else 1.0)

    def terms(self, T_task, q_prev=None, w_anchor=0.1, still=False):
        """The tracking terms; with still=True (a hold) there is no fingertip target: the arm keeps its pose and orientation
        terms while the fingers follow their schedules."""
        a = self.args; sgn = 1.0 if self.right else -1.0; fd = self.finger + "_DP"
        if self.palm_axes is None:   # the key pose: orient the playing finger's distal link
            t = [Axis(fd, TIP_DIR, tuple(self.world(self.tip_dir)), w=a.w_tip), Axis(fd, PAD_N, tuple(self.world(self.pad_dir)), w=a.w_pad)]
        else:                        # tracking: hold the PALM's orientation (measured at the key pose), so that a finger flexing or
            lt, lp = self.palm_axes  # relaxing does not drag the arm after it
            t = [Axis("hand_C_MC", tuple(lt), tuple(self.world(self.tip_dir)), w=a.w_tip), Axis("hand_C_MC", tuple(lp), tuple(self.world(self.pad_dir)), w=a.w_pad)]
        w_shape = np.full(self.kin.n_q, a.w_shape); w_shape[:6] = 0.0       # the hand's shape, not the arm's (the arm is anchored to the previous frame)
        t += [Posture(self.q_shape, w_shape),
             # the arm stays on its own side of the harp: elbow, forearm and wrist outboard of the soundbox
             Above("link4", (0, 0, 0), (sgn, 0, 0), a.elbow_x, w=1.0), Above("link5", (0, 0, 0), (sgn, 0, 0), a.wrist_x, w=1.0),
             Above("hand_wrist", (0, 0, 0), (sgn, 0, 0), a.wrist_x, w=1.0)]
        if not still: t.insert(0, Point(fd, FINGER_TIP, tuple(self.world(T_task)), w=1.0))
        if a.thumb_clear > 0:   # the raised thumb stays this far on its hand's side of the string plane
            t += [Above("thumb_DP", c, (-sgn, 0, 0), a.thumb_clear, w=5.0) for c in TCAP]
        for f in FINGERS: t += [Above(f + "_DP", c, (0, 0, 1), a.table_gap, w=5.0) for c in CAP + BACK]
        t += [Above("thumb_DP", c, (0, 0, 1), a.table_gap, w=5.0) for c in TCAP]
        t += [Above("hand_C_MC", c, (0, 0, 1), a.table_gap, w=5.0) for c in PALM]
        if self.board is not None:   # the whole hand in front of the soundboard: fingertips, finger backs, the curled phalanges, thumb, palm
            n, off = self.board
            for f in FINGERS:
                t += [Above(f + "_DP", c, n, off, w=5.0) for c in CAP + BACK]
                t += [Above(f + "_PP", c, n, off, w=5.0) for c in ((0, 0, 0), (3.5, 0, 0), (2.0, -0.9, 0))]
                t += [Above(f + "_MP", c, n, off, w=5.0) for c in ((0, 0, 0), (2.2, 0, 0), (1.2, -0.9, 0))]
            t += [Above("thumb_DP", c, n, off, w=5.0) for c in TCAP]
            t += [Above("hand_C_MC", c, n, off, w=5.0) for c in PALM]
        if q_prev is not None: t.append(Posture(q_prev, w_anchor))
        return t

    def key_pose(self, T_task, label):
        k = self.kin; a = self.args
        sols = k.solve_multi(self.q_shape, self.vars, self.terms(T_task), ties=DIP_TIES, n_starts=a.starts, seed=1 if self.right else 0)
        good = [s for s in sols if s.pos_err < 0.3 and s.hinge < 0.1 and self.px.exact_table(k.fk(s.q)) > a.table_gap - 0.2]
        roomy = [s for s in good if s.limit_margin > np.radians(a.margin_deg)]
        if roomy: good = roomy
        if not good:
            b = min(sols, key=lambda s: s.pos_err + 0.1 * s.hinge)
            raise SystemExit("%s: no feasible key pose (best: pos %.2f cm, axis %.0f deg, hinge %.2f)" % (label, b.pos_err, b.axis_err, b.hinge))
        q = min(good, key=lambda s: s.cost).q
        for _ in range(40):   # settle: the pose that is its own optimum under the continuity anchor
            q_new = k.solve(q, self.vars, self.terms(T_task, q), ties=DIP_TIES).q
            if np.abs(q_new - q).max() < 1e-6: break
            q = q_new
        s = k.report(q, self.terms(T_task), self.vars)
        print("%s: %d/%d feasible starts (%d roomy); pos %.2f cm axis %.1f deg margin %.0f deg table %.1f cm arm %s" % (
            label, len(good), len(sols), len(roomy), s.pos_err, s.axis_err, np.degrees(s.limit_margin), self.px.exact_table(k.fk(q)), np.round(np.degrees(q[:6]), 0)))
        # the palm's local axes that point the way the finger does here: what the tracking keeps oriented (a hand given the
        # other hand's axes beforehand keeps them, so that the two hands are mirror images)
        if self.palm_axes is None:
            R = k.fk(q).R[k.b("hand_C_MC")]
            self.palm_axes = (R.T @ self.world(self.tip_dir), R.T @ self.world(self.pad_dir))
        return q

    def track(self, T_task, q_prev):
        s = self.kin.solve(q_prev, self.vars, self.terms(T_task, q_prev, self.args.w_anchor), ties=DIP_TIES)
        self.last_hinge = s.hinge
        return s.q

    def track_still(self, q_prev):
        """A hold: the arm stays where it is (strongly anchored) unless a clearance term asks otherwise."""
        s = self.kin.solve(q_prev, self.vars, self.terms(None, q_prev, self.args.w_hold, still=True), ties=DIP_TIES)
        self.last_hinge = s.hinge
        return s.q


class Schedule:
    """A piecewise-linear value of time from (t, value) keys; sampling before the first key gives its value."""
    def __init__(self, v0): self.keys = [(0.0, v0)]
    def at(self, t):
        ks = self.keys
        if t <= ks[0][0]: return ks[0][1]
        for (t0, v0), (t1, v1) in zip(ks[:-1], ks[1:]):
            if t0 <= t <= t1: return v0 + (v1 - v0) * (t - t0) / (t1 - t0) if t1 > t0 else v1
        return ks[-1][1]
    def add(self, t, v):
        self.keys = [k for k in self.keys if k[0] < t - 1e-9] + [(t, v)]


def build_timeline(notes, strings, U, W, args, fps, fingers):
    """notes: [(t_pluck, string index, finger)] of one hand; U, W [n, 3] every string's direction and in-plane normal. Returns
    per-frame targets T [F, 3] (task frame, cm) for the active finger, the active finger per frame, every finger's curl schedule
    per frame, the phases and the per-note records. Segments: hold, move (min-jerk), place (cruise), dwell, pluck (cruise), back."""
    hx = np.array([-args.hover_x, 0.0, 0.0])
    def P(i, g): return strings[i] - fingers.index(g) * args.finger_du * U[i]      # the finger's point on the string: lower fingers play lower
    def pw(i): return args.pad_offset_w * W[i]      # the pad point sits this far from the finger's axis: the axis is what sweeps the string
    def hover(i, g): return P(i, g) + hx + args.strum_from * W[i] + pw(i)
    def start(i, g): return P(i, g) + np.array([-args.x_clear, 0.0, 0.0]) + args.strum_from * W[i] + pw(i)
    def arc(i, g, s):
        """The strum: the fingertip sweeps across the string along its in-plane normal, from strum_from to strum_to, dipping into the
        string plane on a parabola that peaks hook_x past the plane at the string itself."""
        wv = args.strum_from + s * (args.strum_to - args.strum_from)
        xv = max(args.hook_x - (args.hook_x + args.x_clear) * (wv / args.w_dip) ** 2, -args.x_clear)
        return P(i, g) + np.array([xv, 0.0, 0.0]) + wv * W[i] + pw(i)
    def pulled(i, g): return arc(i, g, 1.0)
    segs = []     # (name, t0, t1, P0, P1, profile, finger)
    sched = {g: Schedule(args.curl_rest) for g in FINGERS}
    t_prev_end = 0.0; g_prev = notes[0][2] if notes else fingers[0]; P_prev = hover(notes[0][1], g_prev) if notes else None
    recs = []
    for n_k, (t_k, i, g) in enumerate(notes):
        t_place0 = t_k - args.t_dwell - args.t_place
        avail = t_place0 - t_prev_end
        if avail < args.t_move_min - 1e-9:
            raise SystemExit("note %s at %.2f s: only %.2f s to move from the previous note (need %.2f); slow the tempo" % (NOTES[i], t_k, avail, args.t_move_min))
        t_move = min(avail, max(args.t_move_min, args.move_frac * avail)); t_m0 = t_place0 - t_move
        if avail - t_move > 1e-6: segs.append(("hold", t_prev_end, t_m0, P_prev, P_prev, None, g_prev))
        segs.append(("move_" + NOTES[i], t_m0, t_place0, P_prev, hover(i, g), minjerk, g))
        segs.append(("place_" + NOTES[i], t_place0, t_place0 + args.t_place, hover(i, g), start(i, g), cruise, g))
        segs.append(("dwell_" + NOTES[i], t_place0 + args.t_place, t_k, start(i, g), start(i, g), None, g))
        segs.append(("pluck_" + NOTES[i], t_k, t_k + args.t_pluck, (i, g), None, "arc", g))
        t_end = t_k + args.t_pluck + args.t_back
        segs.append(("back_" + NOTES[i], t_k + args.t_pluck, t_end, pulled(i, g), hover(i, g), minjerk, g))
        # the finger's closing: ready before its move (it extends while the previous note ends), extended at the string, closed by
        # the end of the strum, back to ready
        s = sched[g]
        if n_k == 0: s.keys = [(0.0, args.curl_ready)]
        else:
            t_ext0 = max(notes[n_k - 1][0] + args.t_pluck, t_m0 - args.t_extend); s.add(t_ext0, s.at(t_ext0)); s.add(t_m0, args.curl_ready)
        s.add(t_place0, args.curl_ready); s.add(t_place0 + args.t_place, args.curl_extended)
        s.add(t_k, args.curl_extended); s.add(t_k + args.t_pluck, args.curl_closed); s.add(t_end, args.curl_ready)
        g_next = notes[n_k + 1][2] if n_k + 1 < len(notes) else None
        if g_next != g: s.add(t_end + args.t_relax, args.curl_rest)
        recs.append(dict(note=NOTES[i], string=int(i), finger=g, t_place=t_place0, t_pluck=t_k, t_end=t_end,
                         hover_cm=hover(i, g).tolist(), start_cm=start(i, g).tolist(), pulled_cm=pulled(i, g).tolist(), point_cm=P(i, g).tolist()))
        t_prev_end = t_end; P_prev = hover(i, g); g_prev = g
    t_end = t_prev_end + args.ring
    segs.append(("ring", t_prev_end, t_end, P_prev, P_prev, None, g_prev))
    F = int(round(t_end * fps)) + 1
    T = np.zeros((F, 3)); phases = []; finger_at = [fingers[0]] * F
    for name, t0, t1, P0, P1, prof, g in segs:
        f0, f1 = int(round(t0 * fps)), int(round(t1 * fps))
        for f in range(f0, min(f1, F - 1) + 1):
            finger_at[f] = g
            if prof == "arc":
                T[f] = arc(P0[0], P0[1], cruise((f - f0) / (f1 - f0)) if f1 > f0 else 1.0)
                continue
            s = 0.0 if f1 == f0 or prof is None else prof((f - f0) / (f1 - f0))
            T[f] = P0 + s * (np.asarray(P1) - np.asarray(P0))
        if f1 > f0: phases.append(dict(name=name, start=f0, end=min(f1, F - 1)))
    curls = {g: np.array([sched[g].at(f / fps) for f in range(F)]) for g in FINGERS}
    return T, finger_at, curls, phases, recs, F


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="output/ik/harp"); ap.add_argument("--fps", type=float, default=50.0)
    ap.add_argument("--layout", default="asset/harp/harp_layout.json", help="the harp layout (relative to the repository root)")
    ap.add_argument("--tune", default="arpeggio", help="one of %s, or a json file of [[beat, 'L'|'R', note], ...]" % ", ".join(TUNES))
    ap.add_argument("--tempo", type=float, default=0.7, help="seconds per beat"); ap.add_argument("--lead", type=float, default=1.0, help="seconds before the first beat")
    ap.add_argument("--ring", type=float, default=2.0, help="seconds the hands hold still after the last note")
    ap.add_argument("--fingers", default="index,middle,ring", help="the fingers that play, treble-most first (the fingering rule's order)"); ap.add_argument("--max-span", type=int, default=5, help="strings a hand covers at one placement (a sixth)")
    ap.add_argument("--t-extend", type=float, default=0.2, help="s before its move the next finger extends to ready, so the move itself only carries the arm")
    ap.add_argument("--finger-du", type=float, default=1.95, help="cm each lower finger plays further down its string (the fingers' spacing along the hand)")
    ap.add_argument("--pluck-frac", type=float, default=None, help="pluck point along the string from the soundboard (default: the layout's)")
    ap.add_argument("--hover-x", type=float, default=2.5, help="cm the fingertip hovers from the string plane between notes, on its hand's side")
    ap.add_argument("--x-clear", type=float, default=0.6, help="cm before the plane the strum starts and ends")
    ap.add_argument("--hook-x", type=float, default=0.1, help="cm past the plane the fingertip's pad point dips at the string; the apex is 4.6 mm further along the finger, so the tip crosses 5.6 mm (the chord of the bulb in the plane is then 13 mm, under the 13-14 mm gaps of the played strings)")
    ap.add_argument("--w-dip", type=float, default=0.4, help="cm: half-width (along the in-plane normal) of the parabolic dip around the string; outside it the fingertip stays --x-clear before the plane, so the bulb is in the plane only within +-0.4 cm of the string and clears the neighbours 13-14 mm away")
    ap.add_argument("--strum-from", type=float, default=-0.9, help="cm beside the string (along its in-plane normal, negative = the bass side) the strum starts")
    ap.add_argument("--strum-to", type=float, default=0.8, help="cm beside the string the strum ends (toward the pad: the finger closes that way)")
    ap.add_argument("--t-place", type=float, default=0.12); ap.add_argument("--t-dwell", type=float, default=0.0); ap.add_argument("--t-pluck", type=float, default=0.15)
    ap.add_argument("--t-back", type=float, default=0.15, help="s the fingertip takes to return to the hover line after the strum (at 0.08 the retreat was a 7 rad/s flick of the wrist)"); ap.add_argument("--t-move-min", type=float, default=0.14); ap.add_argument("--move-frac", type=float, default=0.9, help="the move takes this fraction of the time between a note's end and the next placing (the rest is a hold)"); ap.add_argument("--t-relax", type=float, default=0.25, help="s a finger takes to curl away after its last note")
    ap.add_argument("--tip-dir", type=float, nargs=3, default=[1.0, 0.0, 0.0], help="the fingertips' direction (task frame, left hand): straight into the string plane, so only the rounded tip crosses the plane (pointing in at 45 deg, the finger's back crossed 11 mm deep a centimetre above the pad point, on the next string)")
    ap.add_argument("--pad-dir", default="+w", help="the finger pads' normal: '+w' (along the string's in-plane normal, toward the harpist: the roomiest wrist), '-w', or three numbers")
    ap.add_argument("--pad-offset-w", type=float, default=0.55, help="cm the strum is centred below the pad point along the pad normal, so that the part of the fingertip that crosses the plane (measured on the baked collider) is centred on the string and clears both neighbours")
    ap.add_argument("--curl-rest", type=float, default=1.3, help="flexion (rad) of a finger that is not playing, curled out of the way")
    ap.add_argument("--curl-ready", type=float, default=0.5, help="flexion of the playing finger between notes"); ap.add_argument("--curl-extended", type=float, default=0.35, help="flexion at the string, before the strum")
    ap.add_argument("--curl-closed", type=float, default=0.6, help="flexion at the end of the strum: the finger closes toward the palm across the string (0.3 -> 0.65 rad at the MCP and PIP moves the fingertip about as far as the strum, so the finger sweeps and the arm only dips and withdraws; at 0.9 the arm had to counter the finger and the wrist joints raced)")
    ap.add_argument("--w-tip", type=float, default=0.6); ap.add_argument("--w-pad", type=float, default=0.6); ap.add_argument("--w-shape", type=float, default=0.02)
    ap.add_argument("--w-anchor", type=float, default=0.2, help="continuity weight on the previous frame's joints while tracking")
    ap.add_argument("--w-hold", type=float, default=0.2, help="anchor weight in the holds (no fingertip target: the arm keeps its pose and orientation while the fingers curl or extend, moving only when a clearance term asks); the same as --w-anchor, so that nothing jumps when a hold turns into a move")
    ap.add_argument("--thumb", type=float, nargs=3, default=[0.2, 0.2, 0.3]); ap.add_argument("--thumb-clear", type=float, default=0.0, help="cm the thumb's tip stays on its hand's side of the string plane (0: no term)")
    ap.add_argument("--elbow-x", type=float, default=15.0, help="cm the elbow stays outboard of the string plane: the soundbox is 11 cm wide at the elbow's height (at 6 the forearm cut into it)")
    ap.add_argument("--wrist-x", type=float, default=12.0, help="cm the wrist stays outboard of the string plane: the soundbox is 10-11 cm wide at the wrist's height and the wrist sat in its front corner at 9 (a wrist term against the soundboard plane instead tilted the hand 13-26 deg off its finger direction at the treble strings and the arm raced)")
    ap.add_argument("--table-gap", type=float, default=1.0); ap.add_argument("--starts", type=int, default=24); ap.add_argument("--margin-deg", type=float, default=8.0)
    ap.add_argument("--board-gap", type=float, default=1.5, help="cm the hand (fingertips, curled phalanges, thumb, palm) stays in front of the soundboard's plane; 0 disables (without it, the palm facing the robot put the curled fingers 2 cm into the soundbox at the 4th-octave strings, which are 14 cm in front of the board at the playing height)")
    ap.add_argument("--check-every", type=int, default=2); ap.add_argument("--frame-stride", type=int, default=4, help="every n-th link mesh vertex in the harp-frame clearance check")
    args = ap.parse_args()

    layout = json.load(open(args.layout if os.path.isabs(args.layout) else os.path.join(ROOT, args.layout)))
    NOTES[:] = [s["name"] for s in layout["strings"]]
    fingers = args.fingers.split(",")
    U = np.array([s.get("dir", layout["string_dir"]) for s in layout["strings"]])            # every string's own direction
    W = np.cross([1.0, 0, 0], U); W /= np.linalg.norm(W, axis=1, keepdims=True)              # its in-plane normal, toward the harpist
    u = U.mean(0); u /= np.linalg.norm(u); w = np.cross([1.0, 0, 0], u); w /= np.linalg.norm(w)
    args.pad_dir_vec = (w if args.pad_dir == "+w" else -w if args.pad_dir == "-w" else np.array([float(v) for v in args.pad_dir.split(",")])).tolist()
    args.pad_offset_w = args.pad_offset_w if args.pad_dir in ("+w", "-w") else 0.0
    if args.pad_dir == "-w": args.pad_offset_w = -args.pad_offset_w
    strings = []
    for s in layout["strings"]:
        if args.pluck_frac is None: strings.append(np.array(s["pluck_cm"]))
        else:
            a0, a1 = np.array(s["anchor_cm"]), np.array(s["pin_cm"]); strings.append(a0 + args.pluck_frac * (a1 - a0))
    tune = TUNES[args.tune] if args.tune in TUNES else json.load(open(args.tune))
    notes = {"L": [], "R": []}
    for beat, hand, note in tune: notes[hand].append((args.lead + float(beat) * args.tempo, NOTES.index(note)))
    for h in notes:
        notes[h].sort()
        fg = fingering([i for _, i in notes[h]], fingers, args.max_span)
        notes[h] = [(t, i, g) for (t, i), g in zip(notes[h], fg)]
    fps = args.fps
    bench = YamSharpaBench(device="cpu", with_table=False)
    kL0 = ArmKin(bench, "left"); kR0 = ArmKin(bench, "right"); signs = hand_mirror_signs(kL0, kR0)
    hands = {"L": HarpHand(bench, "left", args, layout), "R": HarpHand(bench, "right", args, layout, signs)}
    frame_check = FrameClearance(layout, args)
    tl = {}; F = 0; recs = {}; finger_at = {}; curls = {}
    for h in ("L", "R"):
        if notes[h]:
            T, fa, cu, ph, rc, Fh = build_timeline(notes[h], strings, U, W, args, fps, fingers)
        else:   # an idle hand hovers beside the middle C string (or the middle string)
            i_idle = NOTES.index("C4") if "C4" in NOTES else len(strings) // 2
            Fh = 1; T = np.repeat((strings[i_idle] + np.array([-args.hover_x, 0, 0]))[None], 1, 0); ph = []; rc = []; fa = [fingers[0]]
            cu = {g: np.array([args.curl_ready if g == fingers[0] else args.curl_rest]) for g in FINGERS}
        tl[h] = (T, ph); recs[h] = rc; finger_at[h] = fa; curls[h] = cu; F = max(F, Fh)
    for h in ("L", "R"):
        T, ph = tl[h]
        if len(T) < F:
            T = np.vstack([T, np.repeat(T[-1:], F - len(T), 0)])
            finger_at[h] = list(finger_at[h]) + [finger_at[h][-1]] * (F - len(finger_at[h]))
            curls[h] = {g: np.concatenate([c, np.repeat(c[-1:], F - len(c))]) for g, c in curls[h].items()}
            if ph and ph[-1]["name"] == "ring": ph[-1]["end"] = F - 1
            elif not ph: ph = [dict(name="idle", start=0, end=F - 1)]
            tl[h] = (T, ph)
    print("%d frames @ %g fps = %.1f s; notes: L %s, R %s" % (F, fps, F / fps, [(NOTES[i], g) for _, i, g in notes["L"]], [(NOTES[i], g) for _, i, g in notes["R"]]))

    # ---- key poses at the first hover, then frame-by-frame tracking ---------------------------------------------
    q_now = {}
    for h in ("L", "R"):
        hands[h].set_finger(finger_at[h][0])
        if h == "R": hands["R"].palm_axes = hands["L"].palm_axes      # the right hand's palm is the left's mirror image (its frame is mirrored, so the same local axes)
        q_now[h] = hands[h].key_pose(tl[h][0][0], "%s hand, first hover (%s)" % (hands[h].side, finger_at[h][0]))
    joint_q = np.zeros((F, 56)); targets = {"L": np.full((F, 7), np.nan), "R": np.full((F, 7), np.nan)}; hinge = {"L": np.zeros(F), "R": np.zeros(F)}
    blend = {"L": None, "R": None}      # (f0, f1, delta): every move starts where the playing finger's tip actually is (a finger may
    phase_at = {}                       # have curled or changed) and fades onto the path over the move, so that nothing jumps
    for h in ("L", "R"):
        phase_at[h] = [None] * F
        for p in tl[h][1]:
            for f in range(p["start"], min(p["end"], F - 1) + 1): phase_at[h][f] = p
    for f in range(F):
        for h in ("L", "R"):
            hd = hands[h]; g = finger_at[h][f]; p = phase_at[h][f]; kind = p["name"].split("_")[0] if p else "hold"
            if g != hd.finger: hd.set_finger(g)
            q = q_now[h].copy()
            for g2 in FINGERS: hd.set_curl(q, g2, float(curls[h][g2][f]))      # every finger follows its schedule exactly
            if kind in ("hold", "ring", "idle"):
                q_now[h] = hd.track_still(q)
                targets[h][f, :3] = hd.world(hd.kin.fk(q_now[h]).point(hd.kin.b(g + "_DP"), FINGER_TIP) * (M if hd.right else 1.0)); targets[h][f, 6] = 0.0
                continue
            if kind == "move" and p["start"] == f:
                tip = hd.kin.fk(q).point(hd.kin.b(g + "_DP"), FINGER_TIP) * (M if hd.right else 1.0)
                blend[h] = (f, max(p["end"], f + 1), tip - tl[h][0][f])
            T = tl[h][0][f].copy()
            if blend[h] is not None and f <= blend[h][1]:
                f0, f1, delta = blend[h]; T += delta * (1.0 - minjerk((f - f0) / (f1 - f0)))
            q_now[h] = hd.track(T, q)
            targets[h][f, :3] = hd.world(T); targets[h][f, 6] = 0.0
        for h in ("L", "R"): hinge[h][f] = hands[h].last_hinge
        joint_q[f, :28] = q_now["L"]; joint_q[f, 28:] = q_now["R"]
        if f % 50 == 0: print("  frame %d / %d" % (f, F), flush=True)

    # ---- diagnostics ---------------------------------------------------------------------------------------------
    kL, kR = hands["L"].kin, hands["R"].kin; pl, pr = hands["L"].px, hands["R"].px
    err = np.zeros(F); table = np.full(F, np.nan); gap = np.full(F, np.nan); gap_x = np.full(F, np.nan); tf_gap = np.full(F, np.nan); who = [""] * F
    frame_d = np.full(F, np.nan); frame_in = np.zeros(F, int); frame_who = [""] * F
    for f in range(0, F, args.check_every):
        fl, fr = kL.fk(joint_q[f, :28]), kR.fk(joint_q[f, 28:])
        e = 0.0
        for h, fk_ in (("L", fl), ("R", fr)):
            tg = targets[h][f]
            if np.isfinite(tg[0]): e = max(e, np.linalg.norm(fk_.point(hands[h].kin.b(finger_at[h][f] + "_DP"), FINGER_TIP) - tg[:3]))
        err[f] = e
        table[f] = min(pl.exact_table(fl), pr.exact_table(fr))
        dl, il, wl = frame_check(pl, fl); dr, ir, wr = frame_check(pr, fr)
        frame_d[f] = min(dl, dr); frame_in[f] = il + ir; frame_who[f] = ("L " + wl) if dl <= dr else ("R " + wr)
        ca, cb = pl.world(fl), pr.world(fr)
        D = np.linalg.norm(ca[:, None] - cb[None], axis=2) - pl.radius[:, None] - pr.radius[None]
        i, j = divmod(int(np.argmin(D)), D.shape[1]); gap[f] = D[i, j]; who[f] = "%s|%s" % (kL.names[pl.body[i]], kR.names[pr.body[j]])
        if f % (3 * args.check_every) == 0: gap_x[f] = exact_gap(pl, fl, pr, fr)
    vel = np.abs(np.diff(joint_q, axis=0)) * fps
    lo = np.concatenate([kL.lo, kR.lo]); hi = np.concatenate([kL.hi, kR.hi]); lim = np.minimum(joint_q - lo, hi - joint_q)
    names = ["left_" + n for n in kL.joint_names] + ["right_" + n for n in kR.joint_names]
    report = []
    print("%-16s %-11s %6s %6s %6s %6s %7s %6s %6s" % ("phase", "frames", "ik cm", "table", "gap~", "gap=", "rad/s", "limit", "harp"))
    for h in ("L", "R"):
        cols = np.r_[0:28] if h == "L" else np.r_[28:56]
        for p in tl[h][1]:
            a_, b_ = p["start"], p["end"]; sl = slice(a_, b_ + 1)
            row = dict(side=hands[h].side, phase=p["name"], start=a_, end=b_, finger=finger_at[h][a_], ik_err_cm=float(np.nanmax(err[sl])), table_exact_cm=float(np.nanmin(table[sl])),
                       arm_gap_cm=float(np.nanmin(gap[sl])), arm_gap_exact_cm=float(np.nanmin(gap_x[sl])) if np.isfinite(gap_x[sl]).any() else float("nan"),
                       max_rad_s=float(vel[max(a_ - 1, 0):b_, cols].max()) if b_ > 0 else 0.0,
                       limit_deg=float(np.degrees(lim[sl][:, cols].min())), harp_clearance_cm=float(np.nanmin(frame_d[sl])), harp_inside_points=int(frame_in[sl].max()))
            report.append(row)
            if p["name"].startswith(("hold", "dwell", "back")): continue
            print("%-16s %4d-%-6d %6.3f %6.2f %6.2f %6.2f %7.2f %6.1f %6.2f" % (h + " " + p["name"][:13], a_, b_, row["ik_err_cm"], row["table_exact_cm"], row["arm_gap_cm"],
                                                                             row["arm_gap_exact_cm"], row["max_rad_s"], row["limit_deg"], row["harp_clearance_cm"]))
    f_min = int(np.nanargmin(frame_d))
    print("worst IK error %.3f cm, lowest table clearance %.2f cm, smallest hand gap %.2f cm (by meshes %.2f); lowest clearance to the harp frame %.2f cm "
          "(%s, frame %d), mesh points inside a frame part: %d at most; worst clearance-term violation %.2f cm (L) %.2f cm (R)" % (
              np.nanmax(err), np.nanmin(table), np.nanmin(gap), np.nanmin(gap_x), frame_d[f_min], frame_who[f_min], f_min, frame_in.max(), hinge["L"].max(), hinge["R"].max()))
    # how much of each pluck the finger did: the playing finger's MCP+PIP travel over the strum, and the arm joints' travel
    for h in ("L", "R"):
        cols = 0 if h == "L" else 28; k = hands[h].kin
        for r in recs[h]:
            f0, f1 = int(round(r["t_pluck"] * fps)), int(round((r["t_pluck"] + args.t_pluck) * fps))
            g = r["finger"]; jm, jp = k.jidx[g + "_MCP_FE"] + cols, k.jidx[g + "_PIP"] + cols
            r["finger_close_rad"] = float(abs(joint_q[f1, jm] - joint_q[f0, jm]) + abs(joint_q[f1, jp] - joint_q[f0, jp]))
            r["arm_travel_rad"] = float(np.abs(joint_q[f1, cols:cols + 6] - joint_q[f0, cols:cols + 6]).sum())
    fc = [r["finger_close_rad"] for h in recs for r in recs[h]]; at = [r["arm_travel_rad"] for h in recs for r in recs[h]]
    if fc: print("per strum: the finger's MCP+PIP close by %.2f-%.2f rad, the six arm joints move %.2f-%.2f rad in all" % (min(fc), max(fc), min(at), max(at)))

    body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
    for f in range(F):
        bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
    scene = dict(units="cm", harp=dict(layout=args.layout, string_dir=u.tolist(), string_normal_in_plane=w.tolist(),
                                      string_dirs=U.tolist(), pluck_cm=[s.tolist() for s in strings], frame_clearance_cm=float(np.nanmin(frame_d)), fingers=fingers),
                 notes={"left": recs["L"], "right": recs["R"]}, left_phases=tl["L"][1], right_phases=tl["R"][1], options=vars(args),
                 note="rig frame, cm; the left hand's phases are the npz's phase_* arrays; the right hand's are right_phases; each note's "
                      "t_pluck is the second the strum starts (recording frame = t * fps); each note names its finger")
    os.makedirs(args.out, exist_ok=True)
    ph = tl["L"][1]
    np.savez_compressed(os.path.join(args.out, "motion.npz"), joint_q=joint_q, fps=float(fps),
                        phase_names=np.array([p["name"] for p in ph]), phase_start=np.array([p["start"] for p in ph]), phase_end=np.array([p["end"] for p in ph]),
                        joint_names=np.array(names), body_q=body_q, body_names=np.array(bench.body_labels),
                        target_left=targets["L"], target_right=targets["R"], table_exact_cm=table, arm_gap_cm=gap, arm_gap_exact_cm=gap_x,
                        thumb_finger_gap_cm=tf_gap, scene=json.dumps(scene))
    json.dump(report, open(os.path.join(args.out, "report.json"), "w"), indent=1)
    json.dump(dict(fps=fps, tempo=args.tempo, lead=args.lead, fingers=fingers, notes={"left": recs["L"], "right": recs["R"]}), open(os.path.join(args.out, "notes.json"), "w"), indent=1)
    print("wrote", os.path.join(args.out, "motion.npz"))


if __name__ == "__main__":
    main()
