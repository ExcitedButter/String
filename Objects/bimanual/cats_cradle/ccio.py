"""I/O helpers for cat's cradle runs (read-only on inputs). A run is (root, name) with root/assets/<name>/meta.json,
root/runs/<name>/{resolved_config.json, x_<step>.npy}. Gives per step: string centre line, every hand link's vertices as the
solver had them (rigid links from the keyframed collider vertices in x, force-controlled links from their simulated tet
surface), and link meshes (faces) for distance / inside tests."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, re
import numpy as np


def load_obj(p):
    V, F = [], []
    for l in open(p):
        if l.startswith("v "): V.append(l.split()[1:4])
        elif l.startswith("f "): F.append([int(t.split("/")[0]) - 1 for t in l.split()[1:4]])
    return np.array(V, float), np.array(F, int)


def nverts(b):
    f = b["file"]
    if f.endswith(".obj"): return sum(1 for l in open(f) if l.startswith("v "))
    L = open(f).read().split("\n"); i = L.index("$Nodes"); h = L[i + 1].split(); return int(h[1]) if len(h) == 4 else int(h[0])


class Run:
    def __init__(self, root, name, cfg_path=None):
        self.root, self.name = root, name
        self.meta = _sw.load_json(os.path.join(root, "assets", name, "meta.json"))
        A = self.meta["args"]; self.args = eval(A) if isinstance(A, str) else A
        self.n = self.meta["n"]; self.M = self.meta["motion"]
        self.rdir = os.path.join(root, "runs", name)
        cp = cfg_path or os.path.join(self.rdir, "resolved_config.json")
        if not os.path.exists(cp): cp = os.path.join(root, "configs", name + ".json")
        self.cfg = _sw.load_json(cp); self.off = {}; o = 0
        for b in self.cfg["bodies"] + self.cfg["colliders"]: self.off[b["name"]] = (o, nverts(b)); o += self.off[b["name"]][1]
        self.hm = _sw.load_json(os.path.join(self.M, "hand_meta.json"))
        self.fm = _sw.load_json(os.path.join(self.M, "fc", "compliant_meta.json"))
        self.sub = int(self.args["sub"]); self.dt = float(self.args["dt"])
        # per link: (index array into x, faces local)
        self.links = {}
        for side in ("left", "right"):
            V, F = load_obj(os.path.join(self.M, "hand_%s.obj" % side)); links = self.hm["links"][side]; drop = np.zeros(len(V), bool)
            for g in self.fm["links"].values():
                if g["side"] == side:
                    for p_ in g["parts"]: drop[links[p_][0]:links[p_][1]] = True
            keep = ~drop; rm = -np.ones(len(V), np.int64); rm[keep] = np.arange(keep.sum()); Fr = rm[F[np.all(keep[F], axis=1)]]
            used = np.unique(Fr); kidx = np.where(keep)[0][used]; lab = np.empty(len(V), object)
            for ln, (p_, q_) in links.items(): lab[p_:q_] = ln
            lab = lab[kidx]
            col = [c for c in self.cfg["colliders"] if c["name"] == "hand_" + side][0]
            Vr, Frest = load_obj(col["file"]); s0, nn = self.off["hand_" + side]; assert nn == len(Vr) == len(kidx), (nn, len(Vr), len(kidx))
            for ln in dict.fromkeys(lab.tolist()):
                mk = lab == ln; fl = Frest[np.all(mk[Frest], axis=1)]
                if len(fl):
                    vi = np.unique(fl); re_ = -np.ones(nn, np.int64); re_[vi] = np.arange(len(vi))
                    self.links[ln] = dict(idx=s0 + vi, F=re_[fl], side=side, fc=False)
        for nm, g in self.fm["links"].items():
            P0, S = load_obj(g["surface"]); s0, nn = self.off[g["body"]]; assert nn == len(P0)
            vi = np.unique(S); re_ = -np.ones(nn, np.int64); re_[vi] = np.arange(len(vi))
            self.links["fc:" + nm] = dict(idx=s0 + vi, F=re_[S], side=g["side"], fc=True, parts=g["parts"])
        self.steps = sorted(int(g.group(1)) for g in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(self.rdir)) if g) if os.path.isdir(self.rdir) else []

    def x(self, s):
        return np.load(os.path.join(self.rdir, "x_%d.npy" % s)).astype(np.float64)

    def centre(self, x):
        return 0.5 * (x[:self.n] + x[self.n:2 * self.n])

    def ribbon(self, x):
        return x[:2 * self.n]

    def link_V(self, x, ln):
        return x[self.links[ln]["idx"]]
