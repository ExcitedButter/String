"""Force-controlled finger links for the cat's cradle scenes (compliant_hand.py of String_World_runs/fem_spring), and the
restart file of a scene that has them (all vertices in global order: bodies, then colliders)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import sys, numpy as np
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))   # common/ (compliant_hand)
LINKS = ("thumb", "thumb_PP", "pinky", "pinky_MP", "index", "index_MP")          # "<finger>" = distal link + its cover


def read_msh_nodes(path):
    L = open(path).read().split("\n"); i = L.index("$Nodes"); n = int(L[i + 1]); return np.array([[float(v) for v in l.split()[1:4]] for l in L[i + 2:i + 2 + n]])


def install(cfg, motion_dir, sub, f_max, mu, density=400.0, links=LINKS):
    from String_World_Solver.FEM.extensions.bimanual import compliant_hand
    specs = ["%s_%s" % (s, l) for s in ("left", "right") for l in links]
    ch = compliant_hand.build(str(motion_dir), str(motion_dir / "fc"), specs, K=f_max / 0.0015, F_max=f_max, zeta=1.0, friction=mu, mu_hand=mu, density=density, substeps=sub, report_error=False)
    pins = joint_pins(ch); ch.springs += pins
    ch.install(cfg, objects=["string"], mu=mu)
    for c in cfg["colliders"]:
        if c["name"].startswith("hand_"): cfg["contact_table"]["friction"].append(["string", c["name"], mu])
    names = [b["name"] for b in ch.bodies]
    cfg["contact_table"]["exclude"] += [[names[i], names[j]] for i in range(len(names)) for j in range(i + 1, len(names)) if [names[i], names[j]] not in cfg["contact_table"]["exclude"]]   # links only meet the string
    return ch


def start_state(cfg, string_x, override=None):
    """[all vertices, 3]: the string at string_x, every other body at its mesh (or override[name]), every collider at its first keyframe."""
    out = []; override = override or {}
    for b in cfg["bodies"]: out.append(np.asarray(string_x, float) if b["name"] == "string" else np.asarray(override.get(b["name"], read_msh_nodes(b["file"])), float))
    for c in cfg["colliders"]: out.append(np.load(c["motion"]["file"], mmap_mode="r")[0].astype(np.float64))
    return np.ascontiguousarray(np.vstack(out))


def joint_pins(ch, k_pin=2.0e4, half=0.005):
    """Hinge pins between the two compliant links of a finger: springs between points on their joint's axis, so the links
    cannot be wedged apart there (a string slipping between two free link bodies has no physical counterpart)."""
    L = ch.meta["links"]; out = []
    for side in ("left", "right"):
        for a_, b_ in (("thumb_PP", "thumb_tip"), ("pinky_MP", "pinky_tip"), ("index_MP", "index_tip")):
            ga, gb = L.get("%s_%s" % (side, a_)), L.get("%s_%s" % (side, b_))
            if ga is None or gb is None: continue
            A = np.load(ga["pose"]); B = np.load(gb["pose"]); Ra, pa, Rb, pb = (np.asarray(v, float) for v in (A["R"], A["p"], B["R"], B["p"]))
            Q = np.einsum("kji,kjl->kil", Ra, Rb); ang = np.arccos(np.clip((np.trace(Q, axis1=1, axis2=2) - 1) / 2, -1, 1)); k = int(ang.argmax())
            Xa = read_msh_nodes(ga["mesh"]); Xb = read_msh_nodes(gb["mesh"]); ca, cb = Xa.mean(0), Xb.mean(0)
            from scipy.spatial import cKDTree
            d, j = cKDTree(Xb).query(Xa); mid = 0.5 * (Xa[d.argmin()] + Xb[j[d.argmin()]])                    # where the two bodies meet
            if ang[k] > 0.05:
                w, V = np.linalg.eig(Q[k]); n = np.real(V[:, np.argmin(np.abs(w - 1))]); n /= np.linalg.norm(n)
                dvec = Ra[k].T @ (pb[k] - pa[k]) - (pa[0] * 0); M = np.eye(3) - Q[k]
                c = np.linalg.lstsq(M, dvec - Ra[k].T @ (pb[0] * 0), rcond=None)[0]                               # (I - Q) c = d: a point of the axis (first-frame coordinates)
                c = c + ((mid - c) @ n) * n
                if np.linalg.norm(c - mid) > 0.012: c = mid                                                      # badly conditioned: fall back to where they meet
            else:
                u = cb - ca; u /= np.linalg.norm(u); n = np.cross(u, [0.0, 0.0, 1.0]); n /= np.linalg.norm(n); c = mid
            mass = min(ga["mass"], gb["mass"]); cdamp = 2.0 * np.sqrt(k_pin * mass)
            for sgn in (-1.0, 1.0):
                q = c + sgn * half * n
                out.append({"a": {"body": ga["body"], "nearest": [float(v) for v in q]}, "b": {"body": gb["body"], "nearest": [float(v) for v in q]}, "stiffness": k_pin, "rest_length": -1.0, "damping": float(cdamp)})
            print("joint pin %s %s-%s: largest relative turn %.2f rad, axis %s, %.1f mm from where the bodies meet" % (side, a_, b_, ang[k], np.round(n, 2), np.linalg.norm(c - mid) * 1000), flush=True)
    return out


def carried_links(prev_cfg, prev_meta_file, x_prev, cfg):
    """Start positions of the new scene's link bodies that continue a previous run: each link keeps the offset from its
    commanded pose that it had at the end of that run (so the string, taken from that run, still touches it and does not cut it)."""
    import json
    pm = _sw.load_json(prev_meta_file)["links"]; off = 0; rng = {}
    for b in prev_cfg["bodies"]:
        nv = len(x_prev) if False else (None if b["name"] == "string" else len(read_msh_nodes(b["file"])))
        if b["name"] == "string":
            import numpy as _np
            nv = sum(1 for l in open(b["file"]) if l.startswith("v "))
        rng[b["name"]] = (off, off + nv); off += nv
    out = {}; worst = 0.0
    for b in cfg["bodies"]:
        g = next((g for g in pm.values() if g["body"] == b["name"]), None)
        if g is None or b["name"] not in rng: continue
        X0 = read_msh_nodes(g["mesh"]); X1 = np.asarray(x_prev[rng[b["name"]][0]:rng[b["name"]][1]], float); pose = np.load(g["pose"]); Re, pe = np.asarray(pose["R"][-1], float), np.asarray(pose["p"][-1], float)
        C = X0 @ Re.T + pe                                                        # commanded at the end of the previous run
        ca, cb = C.mean(0), X1.mean(0); U, _, Vt = np.linalg.svd((C - ca).T @ (X1 - cb)); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T; t = cb - R @ ca
        Xn = read_msh_nodes(b["file"]); out[b["name"]] = Xn @ R.T + t; worst = max(worst, float(np.linalg.norm(out[b["name"]] - Xn, axis=1).max()))
    print("carried %d link bodies from the previous run; largest offset from the commanded pose %.2f mm" % (len(out), worst * 1000), flush=True)
    return out
