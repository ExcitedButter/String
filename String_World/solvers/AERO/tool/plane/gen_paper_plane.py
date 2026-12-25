"""The paper plane generator (S4 sec. 1): a creased A4 dart, meshed per panel in its folded rest shape.

From the repository root:
  uv run --project tool/plane python tool/plane/gen_paper_plane.py
writes asset/aero/plane_a4.obj (metres) and asset/aero/plane_a4.json (the held strip, the material, the
folds and the report of S4 sec. 1; its paths are relative to its own directory). Options: --h-mesh,
--layer-gap, --strip-height (millimetres), --mu-mem (N/m), --k-bend (N m) or --k-bend-factor (a multiple of
the card's D/2), --out-obj, --out-json. The defaults are the teaser's committed recipe (the plan's Global Constraints,
amended 2026-10-06): --layer-gap 6 and --k-bend-factor 10 (S4 sec. 1 began at 4 mm and D/2, which `--layer-gap 4
--k-bend-factor 1` still give; at 4 mm the solver stalls, Task 4), so a bare run writes the committed plane's
generator output. The committed OBJ is that output relaxed once by the contact solver (Task 4 fix round 4;
plane_a4.json then carries a `relaxation` block):
  uv run --project tool/plane python tool/plane/gen_paper_plane.py
  uv run --project tool/plane python tool/plane/relax_plane.py
A refusal exits with status 2 and says why.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crease_pattern as cp  # noqa: E402
import panel_mesh as pm  # noqa: E402

ASSET = Path(__file__).resolve().parents[2] / "asset"
SHEET_AREA = cp.SHEET_L * cp.SHEET_W
STRIP_X_FRAC = (0.4, 0.6)
CYL_KAPPA = 1.0  # 1/m: the uniform curvature of the cylindrical match (kappa h = 0.005 at h = 5 mm)
CYL_DIRECTIONS_DEG = tuple(range(0, 180, 15))

# the committed recipe's defaults (the plan's Global Constraints): the layer gap and the bending multiplier
LAYER_GAP_MM = 6.0
K_BEND_FACTOR = 10.0
# paper 80 g/m^2 (S4 §1)
E_PAPER, NU, THICKNESS, DENSITY = 2e9, 0.3, 1e-4, 800.0
CONTACT = {"thickness": 1e-4, "friction": 0.3, "self_collision": True}
# the hand demo's card (E:/Github/sharpa_hand_demo/app/config/hand_shuffle_mb.json, materials.card)
CARD = {"source": "sharpa_hand_demo app/config/hand_shuffle_mb.json, materials.card", "model": "cloth_stvk",
        "mu_mem": 346153.84615384607, "k_bend": 0.003708791208791208, "nu": 0.3, "density": 800.0,
        "thickness": 3e-4, "E_Pa": 3e9}


def segment_distance(P, a, b):
    e = b - a
    t = np.clip(((P - a) @ e) / (e @ e), 0.0, 1.0)
    return np.linalg.norm(P - (a + t[:, None] * e), axis=1)


def cylinder(uv, phi, kappa):
    """The flat sheet bent isometrically to a cylinder of curvature kappa along direction phi."""
    d = np.array([np.cos(phi), np.sin(phi)])
    n = np.array([-d[1], d[0]])
    s, w = uv @ d, uv @ n
    return (np.sin(kappa * s) / kappa)[:, None] * np.r_[d, 0.0] + w[:, None] * np.r_[n, 0.0] \
        + ((1 - np.cos(kappa * s)) / kappa)[:, None] * np.array([0.0, 0.0, 1.0])


def material_block(uv, F, mu_mem, k_bend, say, k_bend_factor=None):
    D = E_PAPER * THICKNESS ** 3 / (12 * (1 - NU ** 2))
    mu_default = E_PAPER / (2 * (1 + NU)) * THICKNESS
    k_card = D / 2
    H = pm.hinges(F)
    flat = np.c_[uv, np.zeros(len(uv))]
    elen, hbar = pm.hinge_lengths_heights(flat, H)
    area_h = float((elen * hbar).sum())
    c_by = {}
    for deg in CYL_DIRECTIONS_DEG:
        th = pm.hinge_angles(cylinder(uv, np.radians(deg), CYL_KAPPA), H)
        c_by[deg] = float((elen / hbar * th ** 2).sum() / (CYL_KAPPA ** 2 * area_h))
    c_vals = np.array(list(c_by.values()))
    c_mean = float(c_vals.mean())
    k_cyl = D / (2 * c_mean)
    mu = mu_default if mu_mem is None else mu_mem
    if k_bend is not None and k_bend_factor is not None:
        raise ValueError("give k_bend or k_bend_factor, not both")
    kb = k_card if k_bend is None else k_bend
    if k_bend_factor is not None:
        kb = k_bend_factor * k_card
    card_mu = CARD["E_Pa"] / (2 * (1 + CARD["nu"])) * CARD["thickness"]
    card_D = CARD["E_Pa"] * CARD["thickness"] ** 3 / (12 * (1 - CARD["nu"] ** 2))
    formulas = {
        "sigma_s": f"density x thickness = {DENSITY * THICKNESS:.3f} kg/m^2",
        "mu_mem": f"E/(2(1+nu)) x thickness = {E_PAPER:g}/(2 x {1 + NU:g}) x {THICKNESS:g} = {mu_default:.6g} N/m "
                  "(the card's convention: mu_mem is an areal shear stiffness, MS sec. 3.5)",
        "D": f"E t^3/(12(1-nu^2)) = {E_PAPER:g} x {THICKNESS:g}^3 / (12 x {1 - NU ** 2:g}) = {D:.6g} N m",
        "hinge_energy": "contact_solver per hinge (MS sec. 3.7, src/fem/bending.cu): k_bend |e|/hbar (theta - theta_rest)^2, "
                        "hbar = (A1 + A2)/(3|e|), i.e. c_h/2 (theta - theta_rest)^2 with c_h = 2 k_bend |e|/hbar",
        "k_bend_card_convention": f"D/2 = E t^3/(24(1-nu^2)) = {k_card:.6g} N m (the card's and Codim-IPC's constant; "
                                  "it matches a sphere's mean-curvature energy: sum |e|/hbar theta^2 = 4 kappa^2 A on a lattice)",
        "k_bend_cylindrical_match": f"D/(2c) = {k_cyl:.6g} N m with c = sum(|e|/hbar theta^2) / (kappa^2 sum(|e| hbar)) "
                                    f"= {c_mean:.4f} for a uniform cylindrical curvature kappa = {CYL_KAPPA:g}/m on this mesh "
                                    f"(flat), averaged over bend directions {CYL_DIRECTIONS_DEG[0]}..{CYL_DIRECTIONS_DEG[-1]} deg "
                                    f"(c = 3 exactly on an equilateral lattice, so k_bend = D/6)",
        "k_bend": ("the card convention D/2 (the S4 sec. 1 default)" if k_bend is None and k_bend_factor is None else
                   f"{kb / k_card:.6g} x D/2 = {kb:.6g} N m: the EFFECTIVE bending stiffness of the folded structure, a "
                   "modelling choice (S4 as amended 2026-10-06, ruling R13: the three-fold dart lacks the real dart's "
                   "stiffening layers, and at D/2 the plane held by its strip sags like a flat 80 g/m^2 cantilever; "
                   "--k-bend-factor)" if k_bend_factor is not None else
                   f"--k-bend override ({kb / k_card:.6g} x D/2)"),
    }
    say(f"material: cloth_stvk, density {DENSITY:g} kg/m^3, thickness {THICKNESS:g} m (sigma_s {DENSITY * THICKNESS:.3f} kg/m^2), "
        f"nu {NU:g}, E {E_PAPER:g} Pa")
    say(f"  mu_mem = {formulas['mu_mem']}" + ("" if mu_mem is None else f"; overridden: {mu:g} N/m"))
    say(f"  card check: the same formula with the card's E {CARD['E_Pa']:g} Pa, t {CARD['thickness']:g} m gives "
        f"{card_mu:.6f} N/m (card mu_mem {CARD['mu_mem']:.6f}); D_card/2 = {card_D / 2:.9g} (card k_bend {CARD['k_bend']:.9g})")
    say(f"  D = {formulas['D']}")
    say(f"  hinge energy: {formulas['hinge_energy']}")
    say(f"  mean hinge length {elen.mean() * 1e3:.3f} mm, mean hbar {hbar.mean() * 1e3:.3f} mm over {len(H)} hinges")
    say(f"  cylindrical match: c(phi) over the bend direction phi (0 = curvature along x, the keel; 90 = along y, the span): "
        + ", ".join(f"{k}: {v:.3f}" for k, v in c_by.items()))
    say(f"    mean {c_mean:.4f}, min {c_vals.min():.4f}, max {c_vals.max():.4f} (spread {c_vals.max() / c_vals.min() - 1:.1%}: "
        "the lattice is nearly isotropic; the panel boundaries and their Delaunay seams add the anisotropy)")
    say(f"  k_bend_card_convention = {formulas['k_bend_card_convention']}")
    say(f"  k_bend_cylindrical_match = D/(2c) = {k_cyl:.6g} N m (= D/{2 * c_mean:.2f})")
    say(f"  k_bend used = {kb:.6g} N m ({formulas['k_bend']})")
    return {
        "model": "cloth_stvk", "density": DENSITY, "thickness": THICKNESS, "nu": NU, "E_Pa": E_PAPER,
        "mu_mem": mu, "k_bend": kb, "k_bend_over_card_convention": kb / k_card, "D_Nm": D,
        "k_bend_card_convention": k_card, "k_bend_cylindrical_match": k_cyl,
        "mean_hinge_length_m": float(elen.mean()), "mean_hinge_height_m": float(hbar.mean()),
        "cylindrical_match": {"kappa_per_m": CYL_KAPPA, "c_mean": c_mean, "c_min": float(c_vals.min()),
                              "c_max": float(c_vals.max()), "c_by_bend_direction_deg": {str(k): v for k, v in c_by.items()}},
        "formulas": formulas,
        "card_reference": dict(CARD, mu_mem_from_formula=card_mu, k_bend_from_D_over_2=card_D / 2),
    }


def generate(h_mesh=0.005, layer_gap=0.004, strip_height=0.008, mu_mem=None, k_bend=None, k_bend_factor=None):
    """Build the plane; returns the vertices, triangles, the JSON content (without "obj") and the report."""
    lines = []
    say = lines.append
    if not h_mesh > 0 or not strip_height > 0:
        raise cp.Refusal("h_mesh and strip_height must be positive")

    # --- crease pattern and folded embedding (S4 §1) ---
    dart = cp.build_dart(layer_gap)
    say(f"dart: {len(dart.panels)} panels, keel opening {dart.keel_opening_deg:.4f} deg, layer gap {layer_gap * 1e3:g} mm, "
        f"wing dihedral {dart.wing_dihedral_deg:g} deg, closure {dart.closure_residual:.1e} m")
    threshold, pairs, failing = cp.gap_report(dart, layer_gap)
    if failing:
        dist, a, b = failing[0]
        raise cp.Refusal(f"layer gap: panels {a} and {b} are {dist * 1e3:.3f} mm apart, below max(layer_gap - 0.5 mm, "
                         f"0.2 mm) = {threshold * 1e3:.2f} mm ({len(failing)} non-adjacent pairs below it)")
    say(f"gap check: {len(pairs)} non-adjacent pairs, closest {pairs[0][1]} / {pairs[0][2]} at {pairs[0][0] * 1e3:.3f} mm "
        f">= {threshold * 1e3:.2f} mm")

    # --- meshing: the right panels meshed, the left ones their mirrors, merged by the crease points ---
    meshes = {}
    for p in dart.panels:
        if p.name.endswith("_right"):
            pts, tris = pm.mesh_polygon(p.poly, h_mesh)
            meshes[p.name] = (pts, tris)
            meshes[p.name.replace("_right", "_left")] = (pts * np.array([1.0, -1.0]), tris[:, [0, 2, 1]])
    order = [(p.name, *meshes[p.name]) for p in dart.panels]
    uv, F, members = pm.merge(order)
    counts = [len(m[2]) for m in order]
    tri_panel = np.repeat(np.arange(len(dart.panels)), counts)
    X = np.full((len(uv), 3), np.nan)
    shared_gap = 0.0
    for p, idx in zip(dart.panels, members):
        Y = p.to_3d(uv[idx])
        known = ~np.isnan(X[idx, 0])
        if known.any():
            shared_gap = max(shared_gap, float(np.abs(X[idx][known] - Y[known]).max()))
        X[idx] = Y
    if shared_gap > 1e-12:
        raise cp.Refusal(f"a crease point is placed differently by its two panels ({shared_gap:.2e} m)")

    # --- the held strip, counted before the mesh-quality checks ---
    x = X[:, 0]
    x0, length = float(x.min()), float(x.max() - x.min())
    lo, hi = x0 + STRIP_X_FRAC[0] * length, x0 + STRIP_X_FRAC[1] * length
    keel_vertices = np.zeros(len(uv), dtype=bool)
    for p, idx in zip(dart.panels, members):
        if p.name in ("keel_right", "keel_left"):
            keel_vertices[idx] = True
    v = uv[:, 1]
    sel = keel_vertices & (np.abs(v) <= strip_height + 1e-12) & (x >= lo - 1e-9) & (x <= hi + 1e-9)
    n_crease = int((sel & (np.abs(v) <= 1e-15)).sum())
    n_right = int((sel & (v > 1e-15)).sum())  # flat v > 0 is the right keel layer (y < 0)
    n_left = int((sel & (v < -1e-15)).sum())
    if n_crease < 2 or n_right < 3 or n_left < 3:
        raise cp.Refusal(f"held strip: x in [{lo * 1e3:.1f}, {hi * 1e3:.1f}] mm within {strip_height * 1e3:g} mm of the "
                         f"keel's bottom edge holds {n_crease} crease vertices (needs 2) and {n_right} / {n_left} vertices "
                         f"off the crease on keel_right / keel_left (needs 3 each): h_mesh {h_mesh * 1e3:g} mm is too "
                         f"coarse for the strip")
    strip = np.flatnonzero(sel)
    say(f"held strip: {len(strip)} vertices, {n_crease} on the keel's bottom edge, {n_right} on keel_right and {n_left} on "
        f"keel_left, x in [{lo * 1e3:.1f}, {hi * 1e3:.1f}] mm, within {strip_height * 1e3:g} mm of the bottom edge")

    # --- mesh checks (S4 §1) ---
    chk = pm.mesh_checks(X, F, SHEET_AREA)
    hits = pm.self_intersections(X, F, tri_panel)
    problems = []
    if chk["components"] != 1:
        problems.append(f"{chk['components']} connected components")
    if chk["duplicate_vertices"]:
        problems.append(f"{chk['duplicate_vertices']} duplicate vertex pairs")
    if chk["min_angle_deg"] < 15.0:
        problems.append(f"min angle {chk['min_angle_deg']:.2f} deg < 15")
    if chk["euler_characteristic"] != 1:
        problems.append(f"Euler characteristic {chk['euler_characteristic']} (a disk has 1)")
    if abs(chk["area_rel_error"]) > 1e-3:
        problems.append(f"area off by {chk['area_rel_error']:.3%}")
    if not (chk["manifold"] and chk["consistent_orientation"]):
        problems.append("not a consistently oriented manifold")
    if hits:
        i, j = hits[0]
        problems.append(f"panels {dart.panels[tri_panel[i]].name} and {dart.panels[tri_panel[j]].name} intersect "
                        f"({len(hits)} triangle pairs)")
    if problems:
        raise cp.Refusal("mesh: " + "; ".join(problems))
    say(f"mesh: {len(uv)} vertices, {len(F)} triangles, 1 component, Euler characteristic 1, no duplicates, "
        f"min angle {chk['min_angle_deg']:.2f} deg, area {chk['area_m2'] * 1e6:.3f} mm^2 ({chk['area_rel_error']:+.2e}), "
        f"no self-intersection")
    clearance = pm.rest_clearance(X, F, tri_panel, [p.name for p in dart.panels])
    loc = clearance["min_location"]
    mm = lambda d: "none within 1 mm" if d is None else f"{d * 1e3:.4f} mm"  # noqa: E731
    where = ("" if loc is None else
             f", at a vertex of {'/'.join(loc['vertex_panels'])} over {loc['triangle_panel']}" if loc["kind"] == "vertex_triangle"
             else f", at edges of {'/'.join(loc['edge_a_panels'])} and {'/'.join(loc['edge_b_panels'])}")
    say(f"rest clearance (non-incident vertex-triangle and edge-edge pairs, what contact_solver tests): min vertex-triangle "
        f"{mm(clearance['min_vertex_triangle'])}, min edge-edge {mm(clearance['min_edge_edge'])}{where}; "
        "pairs below 0.25 / 0.5 / 1 mm: vertex-triangle "
        + " / ".join(str(clearance[k]["vertex_triangle"]) for k in pm.REST_THRESHOLDS)
        + ", edge-edge " + " / ".join(str(clearance[k]["edge_edge"]) for k in pm.REST_THRESHOLDS))

    # --- the folds as the mesh realises them ---
    pidx = {p.name: i for i, p in enumerate(dart.panels)}
    dirs = pm.directed_edge_triangles(F)
    fold_records, max_err = [], 0.0
    say("folds (signed: valley of the front face +, the front face being the keel's outer face):")
    for f in dart.folds:
        a, b = f.seg
        on = np.flatnonzero(segment_distance(uv, a, b) < 1e-12)
        on = on[np.argsort((uv[on] - a) @ (b - a))]
        vals = []
        for s, t in zip(on[:-1], on[1:]):
            i, j = dirs.get((int(s), int(t))), dirs.get((int(t), int(s)))
            if i is None or j is None or tri_panel[i] != pidx[f.parent] or tri_panel[j] != pidx[f.child]:
                raise cp.Refusal(f"crease {f.name} is not a chain of mesh edges between {f.parent} and {f.child}")
            vals.append(pm.signed_fold_deg(X, F, i, j, int(s), int(t)))
        vals = np.array(vals)
        err = float(np.abs(vals - f.rho_deg).max())
        max_err = max(max_err, err)
        fold_records.append({
            "name": f.name, "panels": [f.parent, f.child], "angle_deg": abs(f.rho_deg),
            "assignment": "valley" if f.rho_deg > 0 else "mountain", "signed_angle_deg": f.rho_deg,
            "rigid": True, "source": f.source, "crease_flat_m": f.seg.tolist(),
            "vertices": sorted(int(k) for k in on), "measured_signed_deg": [float(vals.min()), float(vals.max())],
        })
        say(f"  {f.name:18s} {f.parent:17s} | {f.child:17s} {f.rho_deg:+10.4f} deg ({abs(f.rho_deg):8.4f}, "
            f"{fold_records[-1]['assignment']:8s}) mesh max error {err:.1e}  [{f.source}]")
    interior = np.zeros(len(dart.panels))
    for (a, b), i in dirs.items():
        j = dirs.get((b, a))
        if a < b and j is not None and tri_panel[i] == tri_panel[j]:
            interior[tri_panel[i]] = max(interior[tri_panel[i]], abs(pm.signed_fold_deg(X, F, i, j, a, b)))
    say(f"  crease angles realised to {max_err:.1e} deg; panels flat to {interior.max():.1e} deg")

    # --- layer gaps of the stacked adjacent pairs, the flaps (report) ---
    k = cp.key_points()
    P = dart.panel
    keel_chord = float(np.linalg.norm(P("keel_right").to_3d([0.1, dart.keel_depth]) - P("keel_left").to_3d([0.1, -dart.keel_depth])))
    flap_corner = float(cp.point_polygon_distance(P("flap_keel_right").to_3d(k["C"]), P("keel_right"))[0])
    wing = P("wing_right")
    crease_end = float(cp.point_polygon_distance(P("flap_keel_right").to_3d(k["T"]), wing)[0])
    below = np.concatenate([(P(n).to_3d(P(n).poly) - wing.t) @ wing.front_normal for n in ("flap_wing_a_right", "flap_wing_b_right")])
    bend = dart.fold("flap_bend_right").rho_deg
    say(f"layer gaps: keel layers' top edges {keel_chord * 1e3:.3f} mm apart; the flap's corner {flap_corner * 1e3:.3f} mm off the "
        f"keel; the flap's wing crease end {crease_end * 1e3:.3f} mm under the wing; the flap's tip {below.max() * 1e3:.2f} mm "
        f"under the wing (bend crease {bend:+.3f} deg, the S4 sec. 1 fallback); flap wing parts never above the wing "
        f"(min signed distance {below.min() * 1e3:+.4f} mm)")

    # --- mass properties ---
    w = pm.triangle_areas(X, F)
    com = (w[:, None] * X[F].mean(axis=1)).sum(0) / w.sum()
    say(f"centre of mass (uniform sigma_s): ({com[0] * 1e3:.3f}, {com[1] * 1e3:.3f}, {com[2] * 1e3:.3f}) mm; "
        f"mass {w.sum() * DENSITY * THICKNESS * 1e3:.3f} g; length {length * 1e3:.3f} mm; "
        f"bbox {np.round(X.min(0) * 1e3, 2).tolist()} .. {np.round(X.max(0) * 1e3, 2).tolist()} mm")
    say(f"triangles per panel: " + ", ".join(f"{p.name} {c}" for p, c in zip(dart.panels, counts)))

    material = material_block(uv, F, mu_mem, k_bend, say, k_bend_factor)
    keel = sorted(next(r["vertices"] for r in fold_records if r["name"] == "keel"))
    first = np.r_[0, np.cumsum(counts)[:-1]]
    meta = {
        "units": "m",
        "frame": "x along the keel from the tail (x = 0) to the nose, y = 0 the symmetry plane, z up; the keel's "
                 "bottom edge on the x axis, the wings above; the triangles face the sheet's front face",
        "sheet_mm": [cp.SHEET_L * 1e3, cp.SHEET_W * 1e3],
        "h_mesh_m": h_mesh, "layer_gap_m": layer_gap, "strip_height_m": strip_height,
        "keel_depth_m": dart.keel_depth, "wing_dihedral_deg": dart.wing_dihedral_deg,
        "n_vertices": int(len(uv)), "n_triangles": int(len(F)),
        "area_m2": float(w.sum()), "sigma_s_kg_m2": DENSITY * THICKNESS, "mass_kg": float(w.sum() * DENSITY * THICKNESS),
        "length_m": length, "bbox_m": [X.min(0).tolist(), X.max(0).tolist()], "center_of_mass_m": com.tolist(),
        "keel": {"bottom_edge_vertices": keel, "symmetry_plane_normal": [0.0, 1.0, 0.0]},
        "held_strip": {"vertices": strip.tolist(), "x_range_frac": list(STRIP_X_FRAC), "x_range_m": [lo, hi],
                       "centre_m": X[strip].mean(axis=0).tolist(), "n_crease": n_crease, "n_right": n_right,
                       "n_left": n_left},
        "material": material,
        "contact": dict(CONTACT),
        "folds": fold_records,
        "panels": [{"name": p.name, "n_triangles": int(c), "first_triangle": int(s), "flat_polygon_m": p.poly.tolist(),
                    "interior_dihedral_max_deg": float(d)} for p, c, s, d in zip(dart.panels, counts, first, interior)],
        "report": {
            "min_angle_deg": chk["min_angle_deg"], "min_nonadjacent_gap_m": pairs[0][0],
            "min_nonadjacent_gap_pair": [pairs[0][1], pairs[0][2]], "gap_threshold_m": threshold,
            "dihedral_max_error_deg": max_err, "interior_dihedral_max_deg": float(interior.max()),
            "euler_characteristic": chk["euler_characteristic"], "components": chk["components"],
            "duplicate_vertices": chk["duplicate_vertices"], "area_rel_error": chk["area_rel_error"],
            "self_intersections": 0, "closure_residual_m": dart.closure_residual,
            "rest_clearance_m": clearance,
            "layer_gaps_m": {"keel_top_edges": keel_chord, "flap_corner_to_keel": flap_corner,
                             "flap_wing_crease_end_to_wing": crease_end, "flap_tip_below_wing": float(below.max())},
            "flap_model": "bend crease from V to the flap's top-edge midpoint (the S4 sec. 1 fallback: the blend of two rigid "
                          "placements bends the flap's creases 2.4 deg and shrinks the sheet 0.55 %, measured by "
                          "tool/plane/measure_flap_blend.py)",
        },
    }
    return {"X": X, "F": F, "meta": meta, "lines": lines}


def write_outputs(result, out_obj, out_json):
    out_obj, out_json = Path(out_obj), Path(out_json)
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    out_json.parent.mkdir(parents=True, exist_ok=True)
    X, F, meta = result["X"], result["F"], dict(result["meta"])
    with out_obj.open("w", encoding="ascii", newline="\n") as fh:
        fh.write(f"# A4 paper dart, folded rest shape (S4 sec. 1), metres; tool/plane/gen_paper_plane.py\n"
                 f"# {len(X)} vertices, {len(F)} triangles; see {out_json.name}\n")
        fh.writelines(f"v {p[0]:.17g} {p[1]:.17g} {p[2]:.17g}\n" for p in X)
        fh.writelines(f"f {t[0] + 1} {t[1] + 1} {t[2] + 1}\n" for t in F)
    try:
        obj_ref = Path(os.path.relpath(out_obj.resolve(), out_json.resolve().parent)).as_posix()
    except ValueError:  # another drive: no relative path exists
        obj_ref = out_obj.resolve().as_posix()
    head = {"obj": obj_ref, "paths_relative_to": "the directory of this JSON file"}
    out_json.write_text(json.dumps({**head, **meta}, indent=1) + "\n", encoding="ascii", newline="\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--h-mesh", type=float, default=5.0, help="target edge length in mm (default 5)")
    ap.add_argument("--layer-gap", type=float, default=LAYER_GAP_MM,
                    help="the gap between stacked layers in mm (default %g, the committed plane's)" % LAYER_GAP_MM)
    ap.add_argument("--strip-height", type=float, default=8.0, help="the held strip's band above the keel's bottom edge in mm (default 8)")
    ap.add_argument("--mu-mem", type=float, default=None, help="membrane stiffness in N/m (default E t / (2(1+nu)))")
    kb = ap.add_mutually_exclusive_group()
    kb.add_argument("--k-bend", type=float, default=None,
                    help="bending stiffness in N m (default: --k-bend-factor %g)" % K_BEND_FACTOR)
    kb.add_argument("--k-bend-factor", type=float, default=None,
                    help="bending stiffness as a multiple of the card's D/2, recorded as the folded structure's effective "
                         "stiffness (default %g, the committed plane's; 1 gives the card's D/2)" % K_BEND_FACTOR)
    ap.add_argument("--out-obj", default=str(ASSET / "aero" / "plane_a4.obj"))
    ap.add_argument("--out-json", default=str(ASSET / "aero" / "plane_a4.json"))
    args = ap.parse_args(argv)
    if args.k_bend is None and args.k_bend_factor is None:
        args.k_bend_factor = K_BEND_FACTOR
    try:
        result = generate(args.h_mesh * 1e-3, args.layer_gap * 1e-3, args.strip_height * 1e-3, args.mu_mem, args.k_bend,
                          args.k_bend_factor)
    except cp.Refusal as e:
        print(f"gen_paper_plane: refused: {e}", file=sys.stderr)
        return 2
    print("\n".join(result["lines"]))
    write_outputs(result, args.out_obj, args.out_json)
    print(f"wrote {args.out_obj} and {args.out_json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
