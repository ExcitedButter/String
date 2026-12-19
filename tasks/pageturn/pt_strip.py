"""The tactile strip under the page-turn video (PIL only, CPU): what the policy feels and decides.

Three time rows, one quantity and one unit each (no shared axes):
  RIGHT INDEX TIP   N (normal force on the leaf) and T (shear, the leaf resisting the rub), 0..2 N linear
  T/N               the rub verdict: >= threshold = the fingertip slides on the paper
  LEFT FINGERS      load on the middle (lifting) and index (catching) finger, mN on a LOG axis 0.3..1000 mN: the catch threshold (1.5 mN)
                    and the arch on the probing finger (100..450 mN) are both readable
and an inset: each PROBE as load on the left middle finger vs lift after it touched the arch (mN vs mm), with the two-leaf threshold
slope; the points appear as they are measured.     python pt_strip.py <run> <t,t,...>   writes frames/<run>_strip_<t>.png (test)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

BG = (17, 19, 22); PANEL = (25, 27, 31); GRID = (52, 56, 62); TXT = (236, 238, 240); DIM = (150, 156, 162); THR = (235, 98, 99)
C_N, C_T, C_M, C_I, C_R = (51, 140, 237), (231, 102, 36), (0, 168, 136), (210, 142, 5), (236, 238, 240)     # dark-mode categorical slots 1-4; ratio in text ink


def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()


F_S, F_B, F_M, F_T = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12), font("DejaVuSans.ttf", 11)


def signals(sg, t_max=None):
    """Tare-removed contact forces from a signals.npz-like dict: t, N, T (N), left middle / index load norms (mN)."""
    g = lambda L: -(np.asarray(sg[L + "__force"]) - np.asarray(sg["tare_" + L]))
    t = np.asarray(sg["right_index_tip__t"]); Fr = g("right_index_tip"); Fm = (g("left_middle_tip") + g("left_middle_MP")) * 1e3; Fi = (g("left_index_tip") + g("left_index_MP")) * 1e3
    out = dict(t=t, N=Fr[:, 2], T=Fr[:, 0], M=np.linalg.norm(Fm, axis=1), I=np.linalg.norm(Fi, axis=1))
    if t_max is not None: out = {k: v[t <= t_max + 1e-9] for k, v in out.items()}
    return out


class Strip:
    def __init__(self, sig, events, phases, fps, args, t_end, W=1920, H=330):
        self.s, self.ev, self.W, self.H, self.t_end, self.args = sig, events, W, H, t_end, args
        self.x0, self.x1 = 150, 1268; self.rows = dict(A=(44, 124), B=(140, 190), C=(206, 292))
        self.ix0, self.ix1, self.iy0, self.iy1 = 1336, 1556, 50, 268
        # probe curves with the time of each 1 mm step (from the phase list: consecutive 'probe' segments)
        groups, cur = [], None
        for nm, f0, f1 in phases:
            if nm == "probe": cur = (cur or []) + [f1 / fps]
            elif cur: groups.append(cur); cur = None
        if cur: groups.append(cur)
        self.probes = []
        for e, ts in zip([e for e in events if e["kind"] == "probe" and "curve" in e], groups):
            h = np.array([c["h_mm"] for c in e["curve"]]); L = np.array([-c["middle_mN"][2] for c in e["curve"]]); c0 = e.get("contact_mm")
            self.probes.append(dict(t=np.array(ts[:len(h)]), lift=h - (c0 if c0 is not None else 0), L=L - (L[int(round(c0)) - 1] if c0 is not None else 0.0), slope=e.get("slope_mN_mm"), verdict=e.get("verdict"), t_ev=e["t"], s_two=e.get("s_two", 70.0), attempt=e.get("attempt", 0)))
        self.base = self._base()

    # ---- coordinates
    def X(self, t): return self.x0 + (self.x1 - self.x0) * np.asarray(t) / self.t_end
    def Y(self, row, v, lo, hi, log=False):
        y0, y1 = self.rows[row]
        if log: v, lo, hi = np.log10(np.maximum(v, lo)), np.log10(lo), np.log10(hi)
        return y1 - (y1 - y0) * (np.clip(v, lo, hi) - lo) / (hi - lo)

    def _line(self, d, xs, ys, col, w=2, mask=None):
        pts = []
        for k, (x, y) in enumerate(zip(xs, ys)):
            if (mask is None or mask[k]) and np.isfinite(y): pts.append((float(x), float(y)))
            else:
                if len(pts) > 1: d.line(pts, fill=col, width=w)
                pts = []
        if len(pts) > 1: d.line(pts, fill=col, width=w)

    def _base(self):
        im = Image.new("RGB", (self.W, self.H), BG); d = ImageDraw.Draw(im); a = self.args; s = self.s
        closed = a.get("mode") == "closed"
        d.text((16, 10), ("TACTILE SIGNALS  -  tie forces of the force-controlled finger links (free-motion tare removed), and the policy's decisions" if closed else
                          "TACTILE SIGNALS  -  recorded only: OPEN LOOP, the motion does not use them"), font=F_B, fill=TXT)
        for r, (y0, y1) in self.rows.items(): d.rectangle([self.x0, y0, self.x1, y1], fill=PANEL)
        # row A: N and T, 0..2 N
        for v in (0, 1, 2):
            y = self.Y("A", v, 0, 2); d.line([self.x0, y, self.x1, y], fill=GRID); d.text((self.x0 - 6, y), "%d N" % v, font=F_S, fill=DIM, anchor="rm")
        # row B: T/N
        for v in (0, 0.5, 1.0):
            y = self.Y("B", v, 0, 1.2); d.line([self.x0, y, self.x1, y], fill=GRID); d.text((self.x0 - 6, y), "%.1f" % v, font=F_S, fill=DIM, anchor="rm")
        y = self.Y("B", a.get("r_slide", 0.9), 0, 1.2); self._dash(d, self.x0, self.x1, y, THR); d.text((self.x1 - 4, y - 2), "slides >= %.1f" % a.get("r_slide", 0.9), font=F_T, fill=THR, anchor="rb")
        # row C: log mN
        for v in (1, 10, 100, 1000):
            y = self.Y("C", v, 0.3, 1000, True); d.line([self.x0, y, self.x1, y], fill=GRID); d.text((self.x0 - 6, y), "%g mN" % v, font=F_S, fill=DIM, anchor="rm")
        y = self.Y("C", a.get("f_catch", 1.5), 0.3, 1000, True); self._dash(d, self.x0, self.x1, y, THR); d.text((self.x1 - 4, y - 2), "caught > %.1f mN (index)" % a.get("f_catch", 1.5), font=F_T, fill=THR, anchor="rb")
        for t in np.arange(0, self.t_end + 1e-9, 2.0):
            x = self.X(t); d.text((x, self.rows["C"][1] + 5), "%d s" % t, font=F_S, fill=DIM, anchor="mt")
            for r, (y0, y1) in self.rows.items(): d.line([x, y0, x, y1], fill=GRID)
        # probe windows shaded, decision ticks on top of row A
        for p in self.probes:
            xa, xb = self.X(p["t"][0] - 0.08), self.X(p["t"][-1])
            for r, (y0, y1) in self.rows.items(): d.rectangle([xa, y0, xb, y1], fill=(30, 44, 44))
            d.text((xb + 3, self.rows["A"][1] - 14), "probe: " + ("TWO" if p["verdict"] == "TWO leaves" else "one"), font=F_T, fill=TXT)
        # curves
        t = s["t"]; on = s["N"] > 0.1; ok = t >= 0.06         # the first samples carry the start-up transient of the links
        self._line(d, self.X(t), self.Y("A", s["T"], 0, 2), C_T, 2); self._line(d, self.X(t), self.Y("A", s["N"], 0, 2), C_N, 2)
        self._line(d, self.X(t), self.Y("B", s["T"] / np.maximum(s["N"], 1e-6), 0, 1.2), C_R, 1, mask=on)
        self._line(d, self.X(t), self.Y("C", s["M"], 0.3, 1000, True), C_M, 2, mask=ok); self._line(d, self.X(t), self.Y("C", s["I"], 0.3, 1000, True), C_I, 2, mask=ok)
        # row labels + legends (text ink; colour only on the swatch)
        def leg(x, y, items):
            for txt, col in items:
                d.line([x, y, x + 16, y], fill=col, width=3); d.text((x + 21, y), txt, font=F_S, fill=TXT, anchor="lm"); x += 30 + d.textlength(txt, font=F_S)
        y0 = self.rows["A"][0]; d.text((16, y0 + 2), "RIGHT", font=F_B, fill=TXT); d.text((16, y0 + 18), "index tip", font=F_S, fill=DIM)
        leg(self.x0 + 8, y0 - 8, (("N  normal force on the leaf", C_N), ("T  shear: the leaf resisting the rub toward the spine", C_T)))
        y0 = self.rows["B"][0]; d.text((16, y0 + 2), "T / N", font=F_B, fill=TXT); d.text((16, y0 + 18), "rub verdict", font=F_S, fill=DIM)
        y0 = self.rows["C"][0]; d.text((16, y0 + 2), "LEFT", font=F_B, fill=TXT); d.text((16, y0 + 18), "fingers", font=F_S, fill=DIM); d.text((16, y0 + 34), "(log axis)", font=F_S, fill=DIM)
        leg(self.x0 + 8, y0 - 8, (("middle finger (lifts the arch, carries)", C_M), ("index finger (catches)", C_I)))
        # inset frame
        d.rectangle([self.ix0, self.iy0, self.ix1, self.iy1], fill=PANEL)
        d.text((self.ix0 - 40, 10), "PROBE: one leaf or two?", font=F_B, fill=TXT); d.text((self.ix0 - 40, 27), "load gained vs lift since it touched the arch", font=F_T, fill=DIM)
        for v in (0, 100, 200, 300, 400):
            y = self.iY(v); d.line([self.ix0, y, self.ix1, y], fill=GRID); d.text((self.ix0 - 5, y), "%d" % v, font=F_T, fill=DIM, anchor="rm")
        for v in range(0, 4):
            x = self.iX(v); d.line([x, self.iy0, x, self.iy1], fill=GRID); d.text((x, self.iy1 + 4), "%d" % v, font=F_T, fill=DIM, anchor="mt")
        d.text((self.ix1, self.iy1 + 16), "lift since contact (mm)", font=F_T, fill=DIM, anchor="rt"); d.text((self.ix0 - 5, self.iy1 + 16), "mN", font=F_T, fill=DIM, anchor="rt")
        st = self.probes[0]["s_two"] if self.probes else a.get("s_two", 70.0)
        self._dash_seg(d, (self.iX(0.0), self.iY(0)), (self.iX(3.5), self.iY(3.5 * st)), THR); d.text((self.iX(2.2) + 4, self.iY(2.2 * st) + 6), "%d mN/mm" % st, font=F_T, fill=THR, anchor="lt")
        d.text((self.ix0 + 8, self.iy0 + 6), "steeper than the red line", font=F_T, fill=DIM); d.text((self.ix0 + 8, self.iy0 + 20), "= TWO leaves on the finger", font=F_T, fill=DIM)
        return im

    def iX(self, v): return self.ix0 + (self.ix1 - self.ix0) * np.clip(v, 0, 3.5) / 3.5
    def iY(self, v): return self.iy1 - (self.iy1 - self.iy0) * np.clip(v, 0, 400) / 400.0

    def _dash(self, d, xa, xb, y, col, on=6, off=5):
        x = xa
        while x < xb: d.line([x, y, min(x + on, xb), y], fill=col, width=1); x += on + off

    def _dash_seg(self, d, p, q, col, n=22):
        for k in range(n):
            if k % 2: continue
            u0, u1 = k / n, (k + 1) / n; d.line([p[0] + u0 * (q[0] - p[0]), p[1] + u0 * (q[1] - p[1]), p[0] + u1 * (q[0] - p[0]), p[1] + u1 * (q[1] - p[1])], fill=col, width=1)

    def ev_text(self, e):
        k = e["kind"]
        if k == "press": return "touch %+.1f mm, press %.2f N" % (e["surface_offset_mm"], e["N"])
        if k in ("rub", "drag"): return "%s T/N %.2f: %s" % (k, e["r_end"], "SLIDES" if e["verdict"].startswith("SLID") else "leaf follows")
        if k == "probe": return "PROBE %.0f mN/mm: %s" % (e["slope_mN_mm"], "TWO -> let down" if e["verdict"] == "TWO leaves" else e["verdict"])
        if k == "yield": return ("release: yield %+.0f mm, free" if e["free"] else "release: yield %+.0f mm") % e["rise_mm"]
        if k == "carry": return "carry: %s" % ("index feels it -> lower" if e["caught"] else "not caught -> back out")
        if k == "released": return "slipped out"
        if k == "end": return "end: %s" % e["result"].replace(" (by feel)", "").replace(" (did not turn)", "")
        return k

    def frame(self, t):
        im = self.base.copy(); d = ImageDraw.Draw(im); s = self.s
        i = int(np.clip(np.searchsorted(s["t"], t), 0, len(s["t"]) - 1))
        x = self.X(min(t, self.t_end))
        for r, (y0, y1) in self.rows.items(): d.line([x, y0 - 2, x, y1 + 2], fill=(255, 255, 255), width=1)
        d.text((self.x1, self.rows["A"][0] - 8), "N %.2f   T %+.2f N" % (s["N"][i], s["T"][i]), font=F_M, fill=TXT, anchor="rm")
        rr = s["T"][i] / s["N"][i] if s["N"][i] > 0.1 else None
        d.text((self.x1, self.rows["B"][0] - 8), "T/N %s" % ("%.2f" % rr if rr is not None else "--"), font=F_M, fill=TXT, anchor="rm")
        d.text((self.x1, self.rows["C"][0] - 8), "middle %.1f   index %.1f mN" % (s["M"][i], s["I"][i]), font=F_M, fill=TXT, anchor="rm")
        # inset: probes up to now
        for k, p in enumerate(self.probes):
            m = p["t"] <= t + 1e-9
            if not m.any(): continue
            two = p["verdict"] == "TWO leaves"; pts = [(self.iX(a_), self.iY(b_)) for a_, b_ in zip(p["lift"][m], p["L"][m]) if a_ >= -0.01]
            col = C_M if (t <= p["t_ev"] + 1.0 or k == len(self.probes) - 1 or not any(q["t"][0] <= t for q in self.probes[k + 1:])) else (70, 110, 100)
            if len(pts) > 1: d.line(pts, fill=col, width=2)
            for (px, py) in pts:
                if two: d.rectangle([px - 4, py - 4, px + 4, py + 4], outline=col, width=2)
                else: d.ellipse([px - 4, py - 4, px + 4, py + 4], fill=col)
            if t >= p["t_ev"] - 1e-9 and pts:
                lab = "try %d: %.0f mN/mm  %s" % (p["attempt"], p["slope"], "TWO" if two else "one")
                d.text((pts[-1][0] + 6, pts[-1][1]), lab, font=F_T, fill=TXT, anchor="lm") if pts[-1][0] < self.ix1 - 120 else d.text((pts[-1][0] - 8, pts[-1][1]), lab, font=F_T, fill=TXT, anchor="rm")
        # decisions so far
        lx = self.ix1 + 26; past = [e for e in self.ev if e["kind"] in ("press", "rub", "drag", "probe", "yield", "carry", "released", "end") and e["t"] <= t + 1e-9][-14:]
        d.text((lx, 10), "DECISIONS", font=F_B, fill=TXT)
        for j, e in enumerate(past):
            d.text((lx, 34 + 18 * j), "%5.2f  %s" % (e["t"], self.ev_text(e)), font=F_M, fill=(255, 220, 120) if e is past[-1] else DIM, anchor="lm")
        return im


if __name__ == "__main__":
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
    HERE = SP.out(os.environ.get("SW_PAGETURN_DIR", "pageturn")); name = sys.argv[1]; RUN = os.path.join(HERE, "runs", name); ep = _sw.load_json(os.path.join(RUN, "episode.json"))
    sg = signals(np.load(os.path.join(RUN, "signals.npz"))); te = float(sg["t"][-1])
    S = Strip(sg, ep["events"], ep["phases"], ep["fps"], ep["args"], te)
    for t in [float(v) for v in sys.argv[2].split(",")]:
        p = os.path.join(HERE, "frames", "%s_strip_%05.2f.png" % (name, t)); S.frame(t).save(p); print("wrote", p)
