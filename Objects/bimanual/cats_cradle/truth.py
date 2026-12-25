"""GROUND TRUTH for the cat's cradle 'Opening A' from the simulated string state alone (no script belief).

Success definition (written 2026-12-01 before the new runs; checked on the old g3c end state as the reference):
 OA1 anchors: walking once round the closed string centre line, the cyclic sequence of fingers the ribbon lies on (ribbon
     within 1.5 mm of the simulated link surface, rigid or force-controlled) is exactly
         Lthumb, Rthumb, Lindex, Rpinky, Lpinky, Rindex      (or its reverse)
     i.e. near thumb string, left index loop to the right thumb and the right little finger, far little-finger string,
     right index loop to the left little finger and the left thumb. No other finger / palm holds the string.
 OA2 six strands cross between the hands (sign changes of x - x_mid along the centre line = 6, x_mid midway between the
     two hands' middle fingertips).
 OA3 the left index loop went THROUGH the right index loop (picked up the right palmar string between the strings of the
     right index loop): seen from the front (projection on x-z) the two index loops cross at an upper X (Rthumb-Lindex vs
     Rindex-Lthumb) and a lower X (Lindex-Rpinky vs Lpinky-Rindex), and at BOTH the left-index strand lies on the same side
     in depth (y) of the right-index strand (palm side, -y, for the standard figure). A pick made outside the right index
     loop gives the left-index strand on opposite sides at the two X (one over, one under). Derivation: the picked strand
     can never cross the right index loop's strings, so only the 'through' pick yields the same-side crossing pattern.
 OA4 held: OA1-OA3 true at every saved frame of the final hold window (default the last 1.0 s, hands still), and every
     anchor finger keeps the string (no strand slack: largest sag of a cross strand below its chord < 1 cm).
   python truth.py <root> <run> [--hold 1.0] [--every 10]"""
import sys, os, argparse, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ccio import Run
from anchors import summary

TARGET = ["Lthumb", "Rthumb", "Lindex", "Rpinky", "Lpinky", "Rindex"]


def cyc_eq(seq, tgt):
    if len(seq) != len(tgt): return False
    for s in (seq, seq[::-1]):
        for k in range(len(s)):
            if s[k:] + s[:k] == tgt: return True
    return False


def spans(run, x, lab):
    """free spans between consecutive anchors: dict 'A-B' (sorted) -> centre-line points (ordered)."""
    c = run.centre(x); n = run.n; out = {}
    k0 = next((i for i in range(n) if lab[i] != "" and lab[i - 1] == ""), None)
    if k0 is None: return out
    # walk from the end of an anchor run
    i = k0; seen = 0; cur_anchor = None; pts = []
    order = [(k0 + j) % n for j in range(n)]
    # find anchor runs
    runs = []; j = 0
    while j < n:
        i = order[j]
        if lab[i] != "":
            l = lab[i]; s = j
            while j < n and lab[order[j]] == l: j += 1
            runs.append((l, s, j - 1))
        else: j += 1
    for a in range(len(runs)):
        l1, s1, e1 = runs[a]; l2, s2, e2 = runs[(a + 1) % len(runs)]
        idx = [order[t % n] for t in range(e1, (s2 if a + 1 < len(runs) else s2 + n) + 1)]
        out.setdefault("-".join(sorted([l1, l2])), []).append(c[idx])
    return out


def seg_cross(P, Q):
    """projected (x-z) crossing of polylines P, Q: list of (dy = y_P - y_Q at the crossing, x, z)."""
    res = []
    for i in range(len(P) - 1):
        a, b = P[i][[0, 2]], P[i + 1][[0, 2]]
        for j in range(len(Q) - 1):
            c_, d = Q[j][[0, 2]], Q[j + 1][[0, 2]]
            M = np.array([b - a, c_ - d]).T
            if abs(np.linalg.det(M)) < 1e-14: continue
            s, t = np.linalg.solve(M, c_ - a)
            if 0 <= s <= 1 and 0 <= t <= 1:
                yP = P[i][1] + s * (P[i + 1][1] - P[i][1]); yQ = Q[j][1] + t * (Q[j + 1][1] - Q[j][1])
                res.append((yP - yQ, a[0] + s * (b - a)[0], a[1] + s * (b - a)[1]))
    return res


def check(run, x, xmid=0.0):
    lab, best, runs, seq, _ = summary(run, x)
    c = run.centre(x); sx = np.sign(c[:, 0] - xmid); cross = int((sx != np.roll(sx, -1)).sum())
    r = dict(seq=" ".join(seq), crossings=cross)
    r["OA1"] = cyc_eq(seq, TARGET); r["OA2"] = cross == 6
    sp = spans(run, x, lab); r["OA3"] = False; r["X"] = None; sag = 0.0
    for k, L in sp.items():
        for P in L:
            if len(P) > 2:
                ch = P[-1] - P[0]; ch /= max(np.linalg.norm(ch), 1e-9); dev = (P - P[0]) - np.outer((P - P[0]) @ ch, ch); sag = max(sag, np.linalg.norm(dev, axis=1).max())
    r["sag_cm"] = round(sag * 100, 2)
    if r["OA1"]:
        g = lambda a, b: sp.get("-".join(sorted([a, b])), [None])[0]
        up = seg_cross(g("Rthumb", "Lindex"), g("Rindex", "Lthumb")); lo = seg_cross(g("Lindex", "Rpinky"), g("Lpinky", "Rindex"))
        r["X"] = dict(upper=[(round(d * 1e3, 2), round(xx * 100, 1), round(zz * 100, 1)) for d, xx, zz in up], lower=[(round(d * 1e3, 2), round(xx * 100, 1), round(zz * 100, 1)) for d, xx, zz in lo])
        if len(up) == 1 and len(lo) == 1: r["OA3"] = bool(np.sign(up[0][0]) == np.sign(lo[0][0])); r["OA3_side"] = "palm side (-y)" if up[0][0] < 0 else "+y"
    r["ok"] = bool(r["OA1"] and r["OA2"] and r["OA3"] and sag < 0.01)
    return r


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("run"); ap.add_argument("--hold", type=float, default=1.0); ap.add_argument("--every", type=int, default=10)
    ap.add_argument("--json", default=None)
    a = ap.parse_args(); run = Run(a.root, a.run)
    last = run.steps[-1]; first = last - int(round(a.hold / run.dt)); todo = [s for s in run.steps if s >= first][::a.every]
    if todo[-1] != last: todo.append(last)
    allok = True; rows = []
    for s in todo:
        r = check(run, run.x(s)); r["step"] = s; r["t"] = round(s * run.dt, 2); rows.append(r); allok &= r["ok"]
        print("%s step %5d t %6.2f  OA1 %d OA2 %d (%d) OA3 %d  sag %.2f cm  X %s  | %s" % (a.run, s, s * run.dt, r["OA1"], r["OA2"], r["crossings"], r["OA3"], r["sag_cm"], r["X"], r["seq"]))
    print("GROUND TRUTH %s: %s over the last %.1f s (%d frames checked)" % (a.run, "OPENING A FORMED AND HELD" if allok else "NOT SATISFIED", a.hold, len(todo)))
    if a.json: json.dump(dict(run=a.run, ok=allok, rows=rows), open(a.json, "w"), indent=1)
