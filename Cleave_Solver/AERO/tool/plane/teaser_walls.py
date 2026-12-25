#!/usr/bin/env python
"""The coupled teaser's walls, pockets and per-wall impulses at a kept frame, rebuilt from the run's outputs without a run:
the air's dump of the frame (AIRDUMP2: per leaf cell the type byte, whose bits 4-6 mark its lower x, y, z face a wall, and
the commit's pressure impulse P, channel pc) and the frame's surface (the plane's positions).

    uv run --project tool/plane python tool/plane/teaser_walls.py output/s4/teaser_r1 --frame 172 [--json F] [--scene S]

What it does (src/air/README.md, Walls and Components; the S4 Task 5 diagnosis of round 1):

- The coupled triangles: the plane body's `air_triangles` (S3 §5, S4 Task 7: [first, count] ranges of the body's own faces
  in its mesh file's order, plane_a4.obj's = plane_a4.json's panels'), from the run's resolved_config.json, or from the
  scene --scene names (round 1's frames against round 2's mask); without the key, every triangle. The air's sheet is these
  triangles only (`AeroSimulator` drops the others before `set_sheet`), so every wall's triangle, the face rule's walls and
  the shared faces below are taken among them; the contact spots stay the whole plane's (the shell's contact).
- The walls are the dump's wall bits on the leaf cells of fine_level (the band's level; walls exist there only): a wall is
  the lower face of its owner cell c+ along an axis, between c+ and its lower neighbour c-. Their count against the ledger's
  n_walls of the frame's last step (the dump's grid: its walls were built from x^n of that step); before t_r the held
  strip's triangles are known and their crossings are solid faces, wall bits that are not in n_walls.
- The pockets: the INTERIOR fine_level cells connected through open faces (no wall bit, neither side NEUMANN), the
  components labelled here as the solver's labelling does (src/air/README.md, Components); a component is open when one of
  its cells has a face to a DIRICHLET cell or to a cell that is not a leaf of fine_level (the band's edge: the coarser
  leaves beyond it hold no wall, so they reach the open sides), else a pocket. Their count against the ledger's n_pockets,
  their cells and volumes, and the pocket-sided walls (either side in a pocket: the facade's Wall.pocket_side). The
  number of components is the fine level's only and is NOT comparable with the ledger's n_components, which counts the
  solver's components (on round 2's frame 220 the fine level holds 2, a block of band tiles away from the plane among
  them, where the ledger counts 1); the pockets are comparable (a pocket is a fine-level component without an open face).
- Each wall's triangle: the frame's coupled triangle that wins the face by the face rule (the crossing of the segment
  between the two cell centres nearest the face centre); the frame's positions are the step's end and the walls its start,
  one step earlier (at h0 4.9e-5 s, rounds 1-2, about 0.1 mm or less; at round 3's 1.95e-4 s about 0.3 mm at the release's
  1.5 m/s and 0.76 mm at the touchdown's 3.9 m/s), so a wall whose segment no coupled triangle crosses at the frame takes
  the nearest coupled triangle (counted: `nearest_fallback`; on round 3's frames 192-216, 20-42 of about 930 walls, 2-5 %,
  and 2 at frames 188 and 288; on round 2's frames 212-228, 29-50 of 4,300-4,900, about 1 %). Its panel (plane_a4.json)
  and layer.
- The face rule at the frame's positions: every face a coupled triangle crosses and its winner (the crossing nearest the
  face centre, a tie to the lower triangle), a solid face when the winner's three vertices are held, else an interface
  wall. At frame 0, whose dump has no wall bits (it is written before the first step), its interface walls are the dry
  run's (`aero_run --check`: "walls at t = 0"); at a later frame they are compared with the dump's wall bits.
- The per-wall impulse of the step that wrote the dump: J_f = rho tau_f A_f (P(c+) - P(c-)) (the README's J0 formula for
  the commit's P; tau_f = e_axis . n_t, n_t the triangle's unit normal in the OBJ's winding, A_f = dx^2), validated by its
  sum of |J_f| against the ledger's J_norm and by mom_tan; the sheet's force sum_f J_f n_t / h and the air's
  sum_f (J_f / tau_f) e_axis / h (their difference the staircase mismatch, mom_tan's vector) on all walls, on the pocket-sided
  walls and on the open ones, per panel; |J_f| / h on pocket-sided against open walls (quantiles).
- The shared faces: every face that two or more coupled triangles cross at the frame (one of them wins it, the others'
  crossings are lost), counted by the panels of the crossing triangles: faces of two different layers (the layers sub-cell
  there).
- The contact spots: the plane's non-incident vertex-triangle and edge-edge pairs within --reach (default xi + d_hat of the
  scene, 0.2 mm) at the frame, by panel.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.join(HERE, "..")):
    if p not in sys.path:
        sys.path.insert(0, p)
import check_creases as cc  # noqa: E402
import panel_mesh as pm  # noqa: E402
from air_dump import read_dump  # noqa: E402  (tool/air_dump.py)
from bgeo import read_frame  # noqa: E402

DIRICHLET, INTERIOR, NEUMANN = 0b001, 0b010, 0b100
WALL_BIT = (0x10, 0x20, 0x40)          # the lower x, y, z face of the cell is a wall
E = np.eye(3)


# ------------------------------------------------------------------------------------------------ the dump's cells
def level_cells(dump, level):
    """The leaf cells of `level`: global indices [N, 3] (8 x tile + the local index, the cell offset i*64 + j*8 + k),
    type bytes [N], and the channels {tag: [N]}."""
    keys = [k for k in dump["tiles"] if k[0] == level]
    off = np.arange(512)
    loc = np.stack([off // 64, (off // 8) % 8, off % 8], 1)
    idx = np.concatenate([8 * np.asarray(k[1:])[None, :] + loc for k in keys]) if keys else np.zeros((0, 3), int)
    typ = np.concatenate([dump["tiles"][k]["type"] for k in keys]) if keys else np.zeros(0, np.uint8)
    tags = dump["channels"]
    data = {t: np.concatenate([dump["tiles"][k]["data"][c] for k in keys]) for c, t in enumerate(tags)} if keys else {}
    return idx.astype(np.int64), typ, data


def key3(I):
    """One int64 key per cell index (the indices are below 2^20 per axis at the teaser's levels)."""
    I = np.asarray(I, np.int64)
    return (I[..., 0] << 40) | (I[..., 1] << 20) | I[..., 2]


def label(idx, typ):
    """The components of the INTERIOR cells of one level through their open faces, and which are pockets: a component
    with a cell next to a DIRICHLET cell or to a cell that is not of this level (not in idx) is open."""
    n = len(idx)
    keys = key3(idx)
    order = np.argsort(keys)
    skeys = keys[order]
    interior = (typ & 0x0F) == INTERIOR
    rows, cols = [], []
    open_cell = np.zeros(n, bool)
    for a in range(3):
        nb = idx - E[a].astype(np.int64)          # the lower neighbour along a; the face is the cell's (the owner's)
        pos = np.searchsorted(skeys, key3(nb))
        pos = np.minimum(pos, n - 1)
        found = skeys[pos] == key3(nb)
        j = np.where(found, order[pos], -1)
        wall = (typ & WALL_BIT[a]) != 0
        tj = np.where(found, typ[np.maximum(j, 0)], 0)
        neumann = ((typ & 0x0F) == NEUMANN) | (found & ((tj & 0x0F) == NEUMANN))
        # an open face between two INTERIOR cells of this level
        ok = found & ~wall & ~neumann & interior & ((tj & 0x0F) == INTERIOR)
        rows.append(np.flatnonzero(ok))
        cols.append(j[ok])
        # an open face to outside the level, or to a DIRICHLET cell: the cell's component is open
        out = ~found & ~neumann & ~wall & interior
        dirich = found & ~wall & ((tj & 0x0F) == DIRICHLET) & interior
        open_cell |= out | dirich
        # the cell's upper face along a, owned by its upper neighbour
        up = idx + E[a].astype(np.int64)
        pos = np.minimum(np.searchsorted(skeys, key3(up)), n - 1)
        fu = skeys[pos] == key3(up)
        ju = np.where(fu, order[pos], -1)
        tu = np.where(fu, typ[np.maximum(ju, 0)], 0)
        wall_u = fu & ((tu & WALL_BIT[a]) != 0)
        open_cell |= interior & ~fu
        open_cell |= interior & fu & ~wall_u & ((tu & 0x0F) == DIRICHLET)
    r = np.concatenate(rows)
    c = np.concatenate(cols)
    G = coo_matrix((np.ones(len(r)), (r, c)), shape=(n, n))
    ncomp, lab = connected_components(G, directed=False)
    comp_open = np.zeros(ncomp, bool)
    np.logical_or.at(comp_open, lab[interior & open_cell], True)
    has_interior = np.zeros(ncomp, bool)
    has_interior[lab[interior]] = True
    comp_open |= ~has_interior          # a non-INTERIOR cell's own node (a NEUMANN cell of the dryer) is no component
    lab = np.where(interior, lab, -1)
    return lab, comp_open


def coupled_triangles(cfg, n_tri):
    """The triangles the air couples to: a mask [n_tri] from the plane body's air_triangles, [first, count] ranges of its
    own faces (every triangle without the key). A range outside the plane's triangles is a ValueError."""
    ranges = cfg["bodies"][0].get("air_triangles")
    if not ranges:
        return np.ones(n_tri, bool)
    mask = np.zeros(n_tri, bool)
    for first, count in ranges:
        if first < 0 or count <= 0 or first + count > n_tri:
            raise ValueError(f"air_triangles [{first}, {count}] outside the plane's {n_tri} triangles")
        mask[first:first + count] = True
    return mask


# ------------------------------------------------------------------------------------------------ the face rule
def orient(a, b, c, d):
    """det[b - a, c - a, d - a] (rows), vectorised."""
    return np.einsum("ij,ij->i", np.cross(b - a, c - a), d - a)


def crossings(X, F, P, Q, tri):
    """For segments P -> Q [m, 3] and candidate triangles tri [m]: crossing (the face rule's test), and the crossing's
    parameter t along the segment."""
    A, B, C = X[F[tri, 0]], X[F[tri, 1]], X[F[tri, 2]]
    sP, sQ = orient(A, B, C, P), orient(A, B, C, Q)
    cross_plane = ((sP > 0) & (sQ < 0)) | ((sP < 0) & (sQ > 0)) | ((sQ == 0) & (sP != 0))
    e1, e2, e3 = orient(P, Q, A, B), orient(P, Q, B, C), orient(P, Q, C, A)
    inside = ((e1 > 0) & (e2 > 0) & (e3 > 0)) | ((e1 < 0) & (e2 < 0) & (e3 < 0))
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(cross_plane, sP / (sP - sQ), np.nan)
    return cross_plane & inside, t


def wall_triangles(X, F, owner, axis, dx, tris=None):
    """The winning triangle of each wall (owner cell index [n, 3], axis [n]) at positions X among the triangles `tris`
    (indices into F; default all, the air's sheet otherwise): the crossing nearest the face centre, else (no crossing at
    these positions) the triangle nearest the face centre; and the count of the latter."""
    tris = np.arange(len(F)) if tris is None else np.asarray(tris, np.int64)
    cen = X[F[tris]].mean(1)
    rad = np.linalg.norm(X[F[tris]] - cen[:, None], axis=2).max()
    tree = cKDTree(cen)
    Qc = (owner + 0.5) * dx
    Pc = Qc - E[axis] * dx
    M = 0.5 * (Pc + Qc)
    cand = tree.query_ball_point(M, r=dx + rad)
    win = np.full(len(owner), -1)
    for w in range(len(owner)):
        tri = tris[np.asarray(cand[w], int)]
        if len(tri) == 0:
            continue
        ok, t = crossings(X, F, np.repeat(Pc[w:w + 1], len(tri), 0), np.repeat(Qc[w:w + 1], len(tri), 0), tri)
        if ok.any():
            win[w] = tri[ok][np.argmin(np.abs(t[ok] - 0.5))]
    miss = np.flatnonzero(win < 0)
    for w in miss:
        tri = tris[np.asarray(cand[w], int)] if len(cand[w]) else tris
        d = pm.point_triangle_distance(np.repeat(M[w:w + 1], len(tri), 0), X[F[tri, 0]], X[F[tri, 1]], X[F[tri, 2]])
        win[w] = tri[np.argmin(d)]
    return win, len(miss)


def all_crossings(X, F, dx, tris=None):
    """Every (face, triangle) crossing at positions X by the face rule's test, of the triangles `tris` (default all): the
    faces (owner index, axis) of the cells in each triangle's box dilated by one cell. Returns owner [m, 3], axis [m],
    triangle [m], t [m]."""
    tris = np.arange(len(F)) if tris is None else np.asarray(tris, np.int64)
    lo = np.floor(X[F].min(1) / dx - 0.5).astype(np.int64) - 1
    hi = np.floor(X[F].max(1) / dx - 0.5).astype(np.int64) + 2
    span = (hi - lo + 1)[tris].max(0)
    grid = np.stack(np.meshgrid(*[np.arange(s) for s in span], indexing="ij"), -1).reshape(-1, 3)
    out = []
    for c0 in range(0, len(tris), 400):
        tri = tris[c0:c0 + 400]
        cells = lo[tri][:, None, :] + grid[None, :, :]                       # [t, g, 3]
        inbox = (cells <= hi[tri][:, None, :]).all(2)
        tt, gg = np.nonzero(inbox)
        own = cells[tt, gg]
        for a in range(3):
            Qc = (own + 0.5) * dx
            Pc = Qc - E[a] * dx
            ok, t = crossings(X, F, Pc, Qc, tri[tt])
            out.append((own[ok], np.full(ok.sum(), a), tri[tt][ok], t[ok]))
    own = np.concatenate([o[0] for o in out])
    return own, np.concatenate([o[1] for o in out]), np.concatenate([o[2] for o in out]), np.concatenate([o[3] for o in out])


def face_rule(own, ax, tri, tt, known_tri):
    """The walls by the face rule from all_crossings' crossings: per face (one row each, by the face key) its winner, the
    crossing nearest the face centre (|t - 1/2| dx; a tie to the lower triangle, as the build's atomicMin on (distance,
    triangle)), and whether it is a solid face (the winner's three vertices known). Returns the face keys, owner [k, 3],
    axis [k], winner [k] and solid [k]."""
    fk = key3(own) * 3 + ax
    o = np.lexsort((tri, np.abs(tt - 0.5), fk))
    first = np.r_[True, fk[o][1:] != fk[o][:-1]] if len(o) else np.zeros(0, bool)
    s = o[first]
    return dict(keys=fk[s], owner=own[s], axis=ax[s], winner=tri[s], solid=known_tri[tri[s]])


# ------------------------------------------------------------------------------------------------ the analysis
def ledger_row_at(run_dir, t_end):
    """The coupled ledger's row of the step that ends at t_end (the frame's last step: the dump's grid)."""
    with open(os.path.join(run_dir, "ledger.csv")) as f:
        for r in csv.DictReader(f):
            if abs(float(r["t"]) + float(r["h"]) - t_end) <= 1e-9:
                return {k: float(v) for k, v in r.items()}
    return None


def adjacent_panels(rec):
    """The pairs of panels that share a crease (a fold joins them)."""
    return {tuple(sorted(fo["panels"])) for fo in rec["folds"]}


def analyse(run_dir, frame, reach=None, log=print, scene=None):
    with open(os.path.join(run_dir, "resolved_config.json")) as f:
        cfg = json.load(f)
    air_cfg = cfg
    if scene:
        with open(scene) as f:
            air_cfg = json.load(f)
    dt = float(cfg["simulation"]["dt"])
    t = frame * dt
    rho = float(cfg["air"]["scene"]["box"]["rho"])
    level = int(cfg["air"]["scene"]["fine_level"])
    dump = read_dump(os.path.join(run_dir, f"fluid{frame:04d}.airdump"))
    dx = float(dump["h0"]) / 2 ** level
    V, F, rec = cc.load_plane()
    n = len(V)
    X = read_frame(run_dir, frame)[0][:n]
    tp = cc.triangle_panels(rec, len(F))
    names = [p["name"] for p in rec["panels"]]
    held = np.zeros(n, bool)
    t_r = float(cfg["bodies"][0]["dirichlet"][0]["release_time"])
    if t <= t_r + 1e-12:
        held[cfg["bodies"][0]["dirichlet"][0]["select"]] = True
    known_tri = held[F].all(1)
    coupled = coupled_triangles(air_cfg, len(F))
    tris = np.flatnonzero(coupled)
    row = ledger_row_at(run_dir, t)
    out = dict(run=run_dir, frame=frame, t=t, dx=dx, layer_gap_m=float(rec.get("layer_gap_m", np.nan)),
               xi_plane_plane_m=2.0 * float(cfg["bodies"][0]["thickness"]), d_hat_m=float(cfg["contact"]["d_hat"]))
    out["air_sheet"] = dict(source=scene or os.path.join(run_dir, "resolved_config.json"),
                            air_triangles=air_cfg["bodies"][0].get("air_triangles"), coupled=int(coupled.sum()),
                            triangles=int(len(F)),
                            uncoupled_panels=[nm for k, nm in enumerate(names) if not coupled[tp == k].any()],
                            partly_coupled_panels=[nm for k, nm in enumerate(names)
                                                   if coupled[tp == k].any() and not coupled[tp == k].all()])
    out["ledger"] = {k: row[k] for k in ("step", "t", "h", "n_walls", "n_components", "n_pockets", "J_norm", "mom_tan",
                                         "sweeps", "capped", "r_p", "dv", "leak_sum_m3")} if row else None

    # the walls and the components
    idx, typ, data = level_cells(dump, level)
    lab, comp_open = label(idx, typ)
    pockets = np.flatnonzero(~comp_open)
    sizes = np.bincount(lab[lab >= 0], minlength=len(comp_open))
    owner, axis, j_lower = [], [], []
    keys = key3(idx)
    order = np.argsort(keys)
    skeys = keys[order]
    for a in range(3):
        w = np.flatnonzero((typ & WALL_BIT[a]) != 0)
        nb = idx[w] - E[a].astype(np.int64)
        pos = np.minimum(np.searchsorted(skeys, key3(nb)), len(idx) - 1)
        found = skeys[pos] == key3(nb)
        owner.append(w)
        axis.append(np.full(len(w), a))
        j_lower.append(np.where(found, order[pos], -1))
    owner, axis, j_lower = np.concatenate(owner), np.concatenate(axis), np.concatenate(j_lower)
    win, n_miss = wall_triangles(X, F, idx[owner], axis, dx, tris)
    solid = known_tri[win]
    lab_up = lab[owner]
    lab_lo = np.where(j_lower >= 0, lab[np.maximum(j_lower, 0)], -1)
    pocket_side = (((lab_up >= 0) & ~comp_open[np.maximum(lab_up, 0)]) |
                   ((lab_lo >= 0) & ~comp_open[np.maximum(lab_lo, 0)])) & ~solid
    out["walls"] = dict(bits=int(len(owner)), solid=int(solid.sum()), interface=int((~solid).sum()),
                        ledger_n_walls=out["ledger"]["n_walls"] if row else None, nearest_fallback=int(n_miss),
                        pocket_sided=int(pocket_side.sum()))
    n_comp = int(len(np.unique(lab[lab >= 0])))
    out["components"] = dict(scope="the fine level only: n is not comparable with the ledger's n_components",
                             n=n_comp, open=n_comp - int(len(pockets)), pockets=int(len(pockets)),
                             ledger_n_pockets=out["ledger"]["n_pockets"] if row else None,
                             pocket_cells=sorted((int(sizes[p]) for p in pockets), reverse=True),
                             pocket_volume_m3=float(sizes[pockets].sum() * dx ** 3))

    # the per-wall impulse
    pc = data["pc"].astype(np.float64)
    nt = np.cross(X[F[:, 1]] - X[F[:, 0]], X[F[:, 2]] - X[F[:, 0]])
    nt /= np.linalg.norm(nt, axis=1)[:, None]
    n_w = nt[win]
    tau = n_w[np.arange(len(win)), axis]
    P_up = pc[owner]
    P_lo = np.where(j_lower >= 0, pc[np.maximum(j_lower, 0)], np.nan)
    J = rho * tau * dx ** 2 * (P_up - P_lo)
    h = out["ledger"]["h"] if row else dt
    ok = np.isfinite(J) & ~solid
    Fs = J[:, None] * n_w                                       # the sheet's impulse per wall
    with np.errstate(divide="ignore", invalid="ignore"):
        Fa = (J / tau)[:, None] * E[axis]                       # the air's (its momentum change, negated)
    groups = dict(all=ok, pocket_sided=ok & pocket_side, open=ok & ~pocket_side)
    out["impulse"] = dict(h=h, J_norm=float(np.abs(J[ok]).sum()), ledger_J_norm=out["ledger"]["J_norm"] if row else None,
                          mom_tan=float(np.linalg.norm(Fs[ok].sum(0) - Fa[ok].sum(0))),
                          ledger_mom_tan=out["ledger"]["mom_tan"] if row else None, groups={})
    for g, s in groups.items():
        aJ = np.abs(J[s]) / h
        out["impulse"]["groups"][g] = dict(
            walls=int(s.sum()), sheet_force_N=(Fs[s].sum(0) / h).tolist(), air_force_N=(Fa[s].sum(0) / h).tolist(),
            mismatch_N=((Fs[s].sum(0) - Fa[s].sum(0)) / h).tolist(), abs_J_over_h_sum_N=float(aJ.sum()),
            abs_J_over_h_quantiles_N=[float(x) for x in np.quantile(aJ, [0.5, 0.9, 0.99, 1.0])] if s.any() else None)
    per_panel = {}
    for k, nm in enumerate(names):
        s = ok & (tp[win] == k)
        per_panel[nm] = dict(coupled=bool(coupled[tp == k].any()), walls=int(s.sum()),
                             pocket_sided=int((s & pocket_side).sum()),
                             sheet_force_N=(Fs[s].sum(0) / h).round(5).tolist(),
                             pocket_sheet_force_N=(Fs[s & pocket_side].sum(0) / h).round(5).tolist(),
                             abs_J_over_h_sum_N=float((np.abs(J[s]) / h).sum()))
    out["per_panel"] = per_panel

    # the face rule at the frame's positions (the coupled triangles' crossings), against the dump's wall bits
    own, ax, tri, tt = all_crossings(X, F, dx, tris)
    fr = face_rule(own, ax, tri, tt, known_tri)
    dump_keys = key3(idx[owner]) * 3 + axis
    out["face_rule"] = dict(faces=int(len(fr["keys"])), interface=int((~fr["solid"]).sum()), solid=int(fr["solid"].sum()),
                            dump_wall_bits=int(len(dump_keys)),
                            dump_bits_on_these_faces=int(np.isin(dump_keys, fr["keys"]).sum()),
                            faces_without_a_dump_bit=int((~np.isin(fr["keys"], dump_keys)).sum()))
    # the shared faces: faces two or more coupled triangles cross at the frame
    fk = key3(own) * 3 + ax
    uk, inv, cnt = np.unique(fk, return_inverse=True, return_counts=True)
    multi = np.flatnonzero(cnt >= 2)
    adj = adjacent_panels(rec)
    pairs = {}
    two_layers = 0
    for m in multi:
        pan = sorted({names[tp[x]] for x in tri[inv == m]})
        if len(pan) < 2:
            continue
        key = " | ".join(pan)
        pairs[key] = pairs.get(key, 0) + 1
        if any(tuple(sorted((p, q))) not in adj for i, p in enumerate(pan) for q in pan[i + 1:]):
            two_layers += 1
    out["shared_faces"] = dict(faces_crossed=int(len(uk)), crossed_twice_or_more=int(len(multi)),
                               different_panels=int(sum(pairs.values())), of_non_adjacent_panels=int(two_layers),
                               by_panels=dict(sorted(pairs.items(), key=lambda kv: -kv[1])))
    # the contact spots
    reach = out["xi_plane_plane_m"] + out["d_hat_m"] if reach is None else reach
    P = cc.rest_pairs(X, F, reach)
    spots = {}
    for v, t_ in zip(P["v"], P["t"]):
        pv = sorted({names[tp[x]] for x in np.flatnonzero((F == v).any(1))})[0]
        key = f"VT {pv} - {names[tp[t_]]}"
        spots[key] = spots.get(key, 0) + 1
    for ea, eb in zip(P["ea"], P["eb"]):
        pa = names[tp[np.flatnonzero((F == ea[0]).any(1) & (F == ea[1]).any(1))[0]]]
        pb = names[tp[np.flatnonzero((F == eb[0]).any(1) & (F == eb[1]).any(1))[0]]]
        key = f"EE {pa} - {pb}"
        spots[key] = spots.get(key, 0) + 1
    out["contacts"] = dict(reach_m=reach, vertex_triangle=int(len(P["v"])), edge_edge=int(len(P["ea"])),
                           min_vt_m=float(P["d_vt"].min()) if len(P["v"]) else None,
                           min_ee_m=float(P["d_ee"].min()) if len(P["ea"]) else None, by_panels=spots)
    report(out, log)
    return out


def report(o, log=print):
    log(f"{o['run']} frame {o['frame']} (t = {o['t']:.3f} s): dx {o['dx'] * 1e3:.4f} mm, layer_gap "
        f"{o['layer_gap_m'] * 1e3:g} mm ({o['layer_gap_m'] / o['dx']:.2f} dx), the plane-plane offset xi "
        f"{o['xi_plane_plane_m'] * 1e3:g} mm and d_hat {o['d_hat_m'] * 1e3:g} mm")
    a = o["air_sheet"]
    log(f"the air's sheet: {a['coupled']} of {a['triangles']} triangles coupled (air_triangles {a['air_triangles']}, from "
        f"{a['source']}); uncoupled panels {a['uncoupled_panels']}; partly coupled {a['partly_coupled_panels']}")
    log(f"ledger (the frame's last step): {o['ledger']}")
    w, c = o["walls"], o["components"]
    log(f"walls: {w['bits']} wall bits = {w['interface']} interface walls (the ledger's n_walls {w['ledger_n_walls']}) + "
        f"{w['solid']} solid faces of the held strip; {w['nearest_fallback']} walls without a crossing at the frame's "
        f"positions (the nearest triangle taken); {w['pocket_sided']} pocket-sided")
    fr = o["face_rule"]
    log(f"the face rule at the frame's positions: {fr['faces']} faces crossed by the coupled triangles = {fr['interface']} "
        f"interface walls + {fr['solid']} solid faces (held triangles); the dump's {fr['dump_wall_bits']} wall bits, "
        f"{fr['dump_bits_on_these_faces']} of them on these faces; {fr['faces_without_a_dump_bit']} of these faces without one")
    log(f"fine-level components (the fine level only, not comparable with the ledger's n_components): {c['n']} "
        f"({c['open']} open, {c['pockets']} pockets; the ledger's n_pockets {c['ledger_n_pockets']}); "
        f"pocket cells {c['pocket_cells'][:30]}{' ...' if len(c['pocket_cells']) > 30 else ''}; volume "
        f"{c['pocket_volume_m3']:.3e} m^3")
    im = o["impulse"]
    log(f"impulse (h = {im['h']:.4g} s): sum |J| {im['J_norm']:.6e} kg m/s (the ledger's {im['ledger_J_norm']}), "
        f"mom_tan {im['mom_tan']:.6e} (the ledger's {im['ledger_mom_tan']})")
    for g, d in im["groups"].items():
        log(f"  {g:13s} {d['walls']:5d} walls: the sheet's force {np.round(d['sheet_force_N'], 4).tolist()} N, the air's "
            f"{np.round(d['air_force_N'], 4).tolist()} N, mismatch {np.round(d['mismatch_N'], 4).tolist()} N; sum |J|/h "
            f"{d['abs_J_over_h_sum_N']:.3f} N; |J|/h quantiles (50, 90, 99, 100 %) "
            f"{None if d['abs_J_over_h_quantiles_N'] is None else np.round(d['abs_J_over_h_quantiles_N'], 6).tolist()} N")
    for nm, d in o["per_panel"].items():
        if not d["coupled"]:
            log(f"  panel {nm:16s} not coupled (no walls: {d['walls']})")
            continue
        log(f"  panel {nm:16s} walls {d['walls']:4d} (pocket-sided {d['pocket_sided']:4d}); sheet force {d['sheet_force_N']} N, "
            f"of it the pocket-sided walls' {d['pocket_sheet_force_N']} N; sum |J|/h {d['abs_J_over_h_sum_N']:.3f} N")
    s = o["shared_faces"]
    log(f"shared faces: {s['faces_crossed']} faces crossed by the coupled triangles, {s['crossed_twice_or_more']} by two or more, "
        f"{s['different_panels']} of them by different panels, {s['of_non_adjacent_panels']} by panels sharing no crease "
        f"(two layers on one face); by panels {s['by_panels']}")
    ct_ = o["contacts"]
    log(f"contact spots within {ct_['reach_m'] * 1e3:g} mm: {ct_['vertex_triangle']} vertex-triangle (min "
        f"{ct_['min_vt_m']}), {ct_['edge_edge']} edge-edge (min {ct_['min_ee_m']}); by panels {ct_['by_panels']}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--frame", type=int, required=True, help="a frame with an air dump (fluid<frame>.airdump)")
    ap.add_argument("--reach", type=float, default=None, help="the contact spots' reach (m; default xi + d_hat)")
    ap.add_argument("--json", default=None)
    ap.add_argument("--scene", default=None,
                    help="take the plane body's air_triangles from this scene instead of the run's resolved_config.json")
    a = ap.parse_args(argv)
    out = analyse(a.run, a.frame, a.reach, scene=a.scene)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
