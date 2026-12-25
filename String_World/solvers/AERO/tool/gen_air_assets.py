"""Generate the sheet meshes of the air scenes (asset/air/, S2 section 4.12; src/air/README.md, "Sheets").

usage: python tool/gen_air_assets.py                       write every committed asset (the list below)
       python tool/gen_air_assets.py --diagonal alt --out F write one 10 x 10 cm plate to F
       python tool/gen_air_assets.py --diagonal std --size 0.9 --quads 18 --out F
                                                           write one plate of that side (m) and quads per side to F
       python tool/gen_air_assets.py --diagonal std --size 0.2 --normal x --out F
                                                           write one plate normal to x (default z) to F
       python tool/gen_air_assets.py --diagonal std --size 0.1 --span 1.0 --span-quads 200 --out F
                                                           write one rectangular plate, --size by --span (m), to F
       python tool/gen_air_assets.py --disk 0.05 [--segments 64] --out F
                                                           write one disk of that radius (m) to F
       python tool/gen_air_assets.py --diagonal std --size 0.2 --rotate 10 [--rotate-axis y] [--pivot 0.5 0.5 0.5]
                                     [--offset 0 0 0] --out F
                                                           write one plate (or disk) turned by that angle (degrees, right-handed)
                                                           about the axis through the pivot (m), then moved by the offset (m)
       python tool/gen_air_assets.py --benchmark [--bench-dir output/s2/bench] [--last-frame N]
                                                           write the scenes of S2's cost benchmark (section 6, section 7 test 16):
                                                           app/config/air/teaser_sheet.json at fine_level 5 and 6, particles_per_cell
                                                           8, 4 and 2 and flowmap_stride 5, 3 and 1, 18 files (see Benchmark below)

Committed assets, rewritten by the first form:
  asset/air/plate_10x10.obj      a 10 x 10 cm square plate, 20 x 20 quads, each split into two triangles along the
                                 diagonal from its (i, j) corner to its (i + 1, j + 1) corner: 441 vertices, 800
                                 triangles, area 0.01 m^2
  asset/air/plate_10x10_alt.obj  the same vertices, each quad split along the other diagonal, (i + 1, j) to (i, j + 1)
                                 (--diagonal alt): the second triangulation of test_air_walls (b)
  asset/air/plate_90x90.obj      a 90 x 90 cm plate, 18 x 18 quads of 5 cm split as plate_10x10.obj's (--size 0.9
                                 --quads 18): 361 vertices, 648 triangles, area 0.81 m^2. In a closed 1 m box scene with
                                 coarse_level 1, whose NEUMANN layers are 6.25 cm thick, it reaches into the layers on all
                                 four sides: it cuts the box (test_air_components (b), (c), (e))
  asset/air/plate_20x20_x.obj    a 20 x 20 cm plate normal to +x, 20 x 20 quads of 1 cm split as plate_10x10.obj's (--size
                                 0.2 --normal x): 441 vertices, 800 triangles, area 0.04 m^2, in the plane x = 0.5 m, a
                                 cell face at every level from 1 on (test_air_advection_walls)
  asset/air/disk_r5.obj          a disk of radius 5 cm, the regular 64-gon inscribed in the circle as a fan of 64 triangles
                                 around its centre (--disk 0.05 --segments 64): 65 vertices, 64 triangles, area 32 r^2
                                 sin(2 pi / 64) = 7.8414e-3 m^2 (pi r^2 = 7.8540e-3); V2's disk (S2 section 7 test 11)
  asset/air/strip_10x100.obj     a 10 x 100 cm strip, its 10 cm chord along x and its 1 m span along y, 20 x 200 quads of
                                 5 mm split as plate_10x10.obj's (--size 0.1 --span 1.0 --span-quads 200): 4221 vertices,
                                 8000 triangles, area 0.1 m^2; it spans a 1 m box from y = 0 to 1 m, through the y-
                                 and y+ NEUMANN layers: V2's 2D strip (S2 section 7 test 11)
  asset/air/plate_20x20.obj      a 20 x 20 cm plate normal to +z, 20 x 20 quads of 1 cm split as plate_10x10.obj's (--size 0.2):
                                 441 vertices, 800 triangles, area 0.04 m^2 (plate_20x20_x.obj's vertices with the coordinates
                                 cycled)
  asset/air/plate_20x20_aoa5.obj, plate_20x20_aoa10.obj, plate_20x20_aoa15.obj
                                 plate_20x20.obj turned by 5, 10 and 15 degrees about the y axis through its centre (--rotate
                                 A): normal (sin A, 0, cos A), its x- edge (the leading edge in a stream along +x) up; V3's
                                 plates at an angle of attack (S2 section 7 test 12)
  asset/air/plate_20x20_floor10.obj
                                 plate_20x20.obj moved down to z = 0.1015625 m (--offset 0 0 -0.3984375): 10 cells of level 5
                                 (1/256 m) above the floor of a closed 1 m box at coarse_level 1 (z = 0.0625 m); the landing
                                 sheet of the pocket scene (S2 section 7 test 14)
  asset/air/plate_10x10_dz1.obj, plate_10x10_dz2.obj, plate_10x10_dz4.obj
                                 plate_10x10.obj moved up by 1, 2 and 4 cells of level 6 (1/512 m; --offset 0 0 D): the second
                                 layer of the parallel folded layers (S2 section 7 test 3)
  asset/air/plate_10x10_fold60.obj, plate_10x10_fold20.obj
                                 plate_10x10.obj turned by 60 and 20 degrees about the y axis through its x+ edge, (0.55, y,
                                 0.5) (--rotate A --pivot 0.55 0.5 0.5): folded back over plate_10x10.obj, the two a V of that
                                 opening along their common edge (S2 section 7 test 3)
  asset/air/a4_folded_60.obj     an A4 sheet folded once and opened to 60 degrees: two 21 x 15 cm halves of 42 x 30 quads of 5 mm
                                 (split as plate_10x10.obj's) sharing their 21 cm fold, one connected mesh (see A folded sheet
                                 below): 2623 vertices, 5040 triangles, area 0.063 m^2. Its fold lies along y through (1.375, 1.0,
                                 1.0) m and its halves open toward +x at 30 degrees above and below the x axis: in the teaser's 4 x 2
                                 x 2 m domain it stands 30 cm downstream of the outlet of app/config/air/teaser_sheet.json's dryer
                                 (x = 1.075 m), on the dryer's axis, its fold facing the jet; S2 section 6's cost benchmark
A plate is centred at (0.5, 0.5, 0.5) m, the centre of a 1 m box scene, in the plane z = 0.5 m, its triangles
counterclockwise seen from +z (normal +z). Vertex i * (Q + 1) + j (0-based; OBJ indices are 1-based) of a plate of side S
and Q quads per side is at x = 0.5 + (i * S / Q - S / 2), y = 0.5 + (j * S / Q - S / 2) in double, written in
Python's shortest round-trip form. A plate normal to x (--normal x) has the coordinates cycled: its vertex is at
y = 0.5 + (i * S / Q - S / 2), z = 0.5 + (j * S / Q - S / 2), x = 0.5, counterclockwise seen from +x (normal +x); normal to
y, at z, x and y = 0.5 (normal +y). A rectangular plate (--span S2 --span-quads Q2) has S and Q along the first of those
directions (i) and S2 and Q2 along the second (j): vertex i * (Q2 + 1) + j at 0.5 + (j * S2 / Q2 - S2 / 2) along the second.
A disk of radius R and N segments (--disk R --segments N), normal +z (cycled as a plate's with --normal): vertex 0 at the
centre (0.5, 0.5, 0.5), vertex 1 + k at x = 0.5 + R cos(2 pi k / N), y = 0.5 + R sin(2 pi k / N), triangle k (0, 1 + k,
1 + (k + 1) mod N), counterclockwise seen from +z.
A turned or moved plate or disk (--rotate A --rotate-axis a --pivot P --offset D) has each vertex x at P + R_a(A) (x - P) + D in
double, R_a(A) the right-handed rotation by A degrees about the axis a (about y: x' = x cos A + z sin A, z' = -x sin A + z cos A),
so that a normal +z turns to (sin A, 0, cos A); its triangles are the unturned mesh's.
A folded sheet (an entry with the key fold, the opening angle A in degrees; size S, the half's depth from the fold, in quads Q;
span S2, the fold's length, in span_quads Q2; apex (X, Y, Z)) is the flat plate of side 2 S in 2 Q quads by S2 in Q2 quads normal
+z, centred at the origin (vertex i * (Q2 + 1) + j at s = -S + i S / Q, v = -S2 / 2 + j S2 / Q2, its triangles a plate's), folded
along s = 0: x = X + |s| cos(A / 2), y = Y + v, z = Z + s sin(A / 2) in double. The half s > 0 rises toward +x, normal (-sin(A / 2),
0, cos(A / 2)); the half s < 0 descends toward +x, normal (-sin(A / 2), 0, -cos(A / 2)): the counterclockwise side of every triangle
is the outside of the V, the side its fold faces (-x). No triangle crosses the fold (a row of vertices at s = 0, shared by both
halves).

Benchmark (--benchmark): S2's cost benchmark (doc/aero-s2-spec.md section 6, section 7 test 16; doc/aero-s2-measurements.md section
6) is app/config/air/teaser_sheet.json, the L_b 6, 8 particles per cell, flowmap_stride 5 case, run at fine_level 5 and 6 (L_b),
particles_per_cell 8, 4 and 2 and flowmap_stride 5, 3 and 1. --benchmark reads that file and writes, for each of the 18
combinations, DIR/teaser_sheet_L<L>_p<n>_s<k>.json: the file with scene.fine_level L, scene.box.particles_per_cell n,
scene.flowmap_stride k, scene.reserve_particles_m (the particle vector's initial capacity, Mi particles) the budget's particle count
at L_b scaled by n / 8 (10 at L_b 6, 2 at L_b 5, S2 section 6, so that the vector need not grow: S2 section 4.6), driver.output_base_dir
DIR/teaser_sheet_L<L>_p<n>_s<k> and, with --last-frame N, driver.last_frame N; everything else as committed. The paths inside a scene
are relative to the working directory: run this and air_run from the repository root. The files are not committed (DIR is under
output/ by default).
"""
import argparse
import copy
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
ASSET_DIR = ROOT / "asset" / "air"
BENCH_SCENE = ROOT / "app" / "config" / "air" / "teaser_sheet.json"   # the cost benchmark's committed case (L_b 6, 8 particles, stride 5)
BENCH_LEVELS, BENCH_PARTICLES, BENCH_STRIDES = (5, 6), (8, 4, 2), (5, 3, 1)
BENCH_RESERVE_M = {5: 2.0, 6: 10.0}   # the budget's particles (millions) at L_b, S2 section 6: reserve_particles_m at 8 per cell


AXES = {"x": 0, "y": 1, "z": 2}


def plate(size, quads, center, diagonal, normal="z", span=None, span_quads=None):
    """A plate through center normal to the axis `normal`: (vertices (n, 3), triangles (m, 3), 0-based), normal +axis, `size` m
    in `quads` quads along its first in-plane direction (the axis after `normal`, cyclically) and `span` m in `span_quads` quads
    along its second (the one after that); square (span = size, span_quads = quads) by default."""
    span = size if span is None else span
    span_quads = quads if span_quads is None else span_quads
    n, m = quads + 1, span_quads + 1
    offsets_u = np.arange(n) * (size / quads) - size / 2
    offsets_v = np.arange(m) * (span / span_quads) - span / 2
    a = AXES[normal]
    u, v = (a + 1) % 3, (a + 2) % 3
    verts = np.zeros((n * m, 3))
    for i in range(n):
        for j in range(m):
            p = [0.0, 0.0, 0.0]
            p[u], p[v], p[a] = center[u] + offsets_u[i], center[v] + offsets_v[j], center[a]
            verts[i * m + j] = p
    tris = []
    for i in range(quads):
        for j in range(span_quads):
            a, b, c, d = i * m + j, (i + 1) * m + j, (i + 1) * m + j + 1, i * m + j + 1   # counterclockwise from +z
            if diagonal == "std":   # along a-c: from (i, j) to (i + 1, j + 1)
                tris += [(a, b, c), (a, c, d)]
            else:                   # along b-d: from (i + 1, j) to (i, j + 1)
                tris += [(a, b, d), (b, c, d)]
    return verts, np.array(tris, dtype=np.int64)


def area(verts, tris):
    e1 = verts[tris[:, 1]] - verts[tris[:, 0]]
    e2 = verts[tris[:, 2]] - verts[tris[:, 0]]
    return 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1).sum()


def rotation(axis, degrees):
    """the right-handed rotation matrix by `degrees` about the coordinate axis `axis` ("x", "y" or "z")"""
    c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    a = AXES[axis]
    u, v = (a + 1) % 3, (a + 2) % 3   # (y, z) about x, (z, x) about y, (x, y) about z: u' = u c - v s, v' = u s + v c
    R = np.eye(3)
    R[u, u], R[u, v], R[v, u], R[v, v] = c, -s, s, c
    return R


def transform(verts, rotate=0.0, rotate_axis="y", pivot=(0.5, 0.5, 0.5), offset=(0.0, 0.0, 0.0)):
    """each vertex x -> pivot + R (x - pivot) + offset, R the rotation by `rotate` degrees about `rotate_axis` (none at 0)"""
    out = np.array(verts, dtype=float)
    if rotate != 0:
        P = np.array(pivot, dtype=float)
        out = P + (out - P) @ rotation(rotate_axis, rotate).T
    return out + np.array(offset, dtype=float)


def transform_comment(rotate=0.0, rotate_axis="y", pivot=(0.5, 0.5, 0.5), offset=(0.0, 0.0, 0.0)):
    """the transform's words for the OBJ's comment line ("" for none)"""
    parts = []
    if rotate != 0:
        parts.append(f"turned by {rotate:g} degrees about the {rotate_axis} axis through ({', '.join(f'{p:g}' for p in pivot)}) m")
    if any(d != 0 for d in offset):
        parts.append(f"moved by ({', '.join(f'{d:.10g}' for d in offset)}) m")
    return ("; " + ", then ".join(parts)) if parts else ""


def write_obj(path, verts, tris, comment):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="\n") as f:
        f.write(f"# {comment}\n# written by tool/gen_air_assets.py\n")
        for v in verts:
            f.write("v " + " ".join(repr(float(c)) for c in v) + "\n")
        for t in tris:
            f.write("f " + " ".join(str(int(k) + 1) for k in t) + "\n")


def square_plate(diagonal, size=0.1, quads=20, normal="z", span=None, span_quads=None):
    """A plate centred at (0.5, 0.5, 0.5) m (rectangular with span and span_quads, see plate): (vertices, triangles, comment)."""
    span = size if span is None else span
    span_quads = quads if span_quads is None else span_quads
    verts, tris = plate(size, quads, (0.5, 0.5, 0.5), diagonal, normal, span, span_quads)
    assert len(verts) == (quads + 1) * (span_quads + 1) and len(tris) == 2 * quads * span_quads
    assert abs(area(verts, tris) - size * span) < 1e-12
    e1 = verts[tris[:, 1]] - verts[tris[:, 0]]
    e2 = verts[tris[:, 2]] - verts[tris[:, 0]]
    assert (np.cross(e1, e2)[:, AXES[normal]] > 0).all()   # counterclockwise seen from +normal
    split = "(i, j)-(i+1, j+1)" if diagonal == "std" else "(i+1, j)-(i, j+1)"
    return verts, tris, (f"plate {size * 100:g} x {span * 100:g} cm, {quads} x {span_quads} quads split along {split}, centred at (0.5, 0.5, 0.5) m, "
                         f"normal +{normal}")


def disk(radius, segments=64, normal="z"):
    """A disk centred at (0.5, 0.5, 0.5) m normal to the axis `normal`: the regular polygon of `segments` sides inscribed in the
    circle of `radius` m, as a fan of `segments` triangles around the centre (vertex 0), counterclockwise seen from +normal:
    (vertices, triangles, comment). Its in-plane directions are a plate's (the axis after `normal`, then the one after that)."""
    a = AXES[normal]
    u, v = (a + 1) % 3, (a + 2) % 3
    verts = np.full((segments + 1, 3), 0.5)
    for k in range(segments):
        angle = 2 * np.pi * k / segments
        verts[1 + k, u] = 0.5 + radius * np.cos(angle)
        verts[1 + k, v] = 0.5 + radius * np.sin(angle)
    tris = np.array([(0, 1 + k, 1 + (k + 1) % segments) for k in range(segments)], dtype=np.int64)
    polygon = segments / 2 * radius * radius * np.sin(2 * np.pi / segments)   # the inscribed polygon's area
    assert abs(area(verts, tris) - polygon) < 1e-12
    e1 = verts[tris[:, 1]] - verts[tris[:, 0]]
    e2 = verts[tris[:, 2]] - verts[tris[:, 0]]
    assert (np.cross(e1, e2)[:, a] > 0).all()   # counterclockwise seen from +normal
    return verts, tris, (f"disk of radius {radius * 100:g} cm, the regular {segments}-gon inscribed in the circle as a fan of {segments} triangles "
                         f"around its centre, centred at (0.5, 0.5, 0.5) m, normal +{normal}")


def folded_sheet(opening, size, quads, span, span_quads, apex):
    """A sheet folded once along y through apex, its two halves (size m from the fold in quads quads, span m along the fold in
    span_quads quads) opening toward +x at opening degrees, symmetric about the plane z = apex z (see the docstring, A folded sheet):
    (vertices, triangles, comment). The flat sheet is plate(2 size, 2 quads) normal +z, so no triangle crosses the fold at s = 0."""
    flat, tris = plate(2 * size, 2 * quads, (0.0, 0.0, 0.0), "std", "z", span, span_quads)
    half = np.radians(opening / 2)
    s, v = flat[:, 0], flat[:, 1]
    verts = np.stack([apex[0] + np.abs(s) * np.cos(half), apex[1] + v, apex[2] + s * np.sin(half)], axis=1)
    assert len(verts) == (2 * quads + 1) * (span_quads + 1) and len(tris) == 2 * 2 * quads * span_quads
    assert abs(area(verts, tris) - 2 * size * span) < 1e-12   # folding keeps every triangle's area
    e1 = verts[tris[:, 1]] - verts[tris[:, 0]]
    e2 = verts[tris[:, 2]] - verts[tris[:, 0]]
    n = np.cross(e1, e2)
    n /= np.linalg.norm(n, axis=1)[:, None]
    upper = flat[tris, 0].mean(axis=1) > 0   # the triangle's half: s > 0 rises, s < 0 descends
    want = np.where(upper[:, None], [-np.sin(half), 0.0, np.cos(half)], [-np.sin(half), 0.0, -np.cos(half)])
    assert np.abs(n - want).max() < 1e-9   # the outside of the V, facing -x, is every triangle's counterclockwise side
    return verts, tris, (f"sheet of two {span * 100:g} x {size * 100:g} cm halves folded along y and opened to {opening:g} degrees, "
                         f"{span_quads} x {quads} quads per half split along (i, j)-(i+1, j+1), the fold through "
                         f"({', '.join(f'{c:g}' for c in apex)}) m, the halves opening toward +x")


def make(spec):
    """(vertices, triangles, comment) of an entry of ASSETS: a disk when it has the key disk, a folded sheet when it has the key fold,
    else a plate; turned and moved when it has the keys rotate (with rotate_axis and pivot) or offset"""
    if "fold" in spec:
        verts, tris, comment = folded_sheet(spec["fold"], spec["size"], spec["quads"], spec["span"], spec["span_quads"], spec["apex"])
    elif "disk" in spec:
        verts, tris, comment = disk(spec["disk"], spec.get("segments", 64), spec.get("normal", "z"))
    else:
        verts, tris, comment = square_plate(spec["diagonal"], spec["size"], spec["quads"], spec.get("normal", "z"), spec.get("span"),
                                            spec.get("span_quads"))
    moves = {k: spec[k] for k in ("rotate", "rotate_axis", "pivot", "offset") if k in spec}
    if not moves:
        return verts, tris, comment
    moved = transform(verts, **moves)
    assert abs(area(moved, tris) - area(verts, tris)) < 1e-12   # a rigid motion keeps the area
    return moved, tris, comment + transform_comment(**moves)


# the committed assets: (file name, the mesh's parameters)
ASSETS = [("plate_10x10.obj", dict(diagonal="std", size=0.1, quads=20, normal="z")),
          ("plate_10x10_alt.obj", dict(diagonal="alt", size=0.1, quads=20, normal="z")),
          ("plate_90x90.obj", dict(diagonal="std", size=0.9, quads=18, normal="z")),
          ("plate_20x20_x.obj", dict(diagonal="std", size=0.2, quads=20, normal="x")),
          ("disk_r5.obj", dict(disk=0.05, segments=64, normal="z")),
          ("strip_10x100.obj", dict(diagonal="std", size=0.1, quads=20, normal="z", span=1.0, span_quads=200)),
          ("plate_20x20.obj", dict(diagonal="std", size=0.2, quads=20, normal="z")),
          ("plate_20x20_aoa5.obj", dict(diagonal="std", size=0.2, quads=20, normal="z", rotate=5.0)),
          ("plate_20x20_aoa10.obj", dict(diagonal="std", size=0.2, quads=20, normal="z", rotate=10.0)),
          ("plate_20x20_aoa15.obj", dict(diagonal="std", size=0.2, quads=20, normal="z", rotate=15.0)),
          ("plate_20x20_floor10.obj", dict(diagonal="std", size=0.2, quads=20, normal="z", offset=(0.0, 0.0, -0.3984375))),
          ("plate_10x10_dz1.obj", dict(diagonal="std", size=0.1, quads=20, normal="z", offset=(0.0, 0.0, 1 / 512))),
          ("plate_10x10_dz2.obj", dict(diagonal="std", size=0.1, quads=20, normal="z", offset=(0.0, 0.0, 2 / 512))),
          ("plate_10x10_dz4.obj", dict(diagonal="std", size=0.1, quads=20, normal="z", offset=(0.0, 0.0, 4 / 512))),
          ("plate_10x10_fold60.obj", dict(diagonal="std", size=0.1, quads=20, normal="z", rotate=60.0, pivot=(0.55, 0.5, 0.5))),
          ("plate_10x10_fold20.obj", dict(diagonal="std", size=0.1, quads=20, normal="z", rotate=20.0, pivot=(0.55, 0.5, 0.5))),
          ("a4_folded_60.obj", dict(fold=60.0, size=0.15, quads=30, span=0.21, span_quads=42, apex=(1.375, 1.0, 1.0)))]


def benchmark(bench_dir, last_frame=None):
    """--benchmark: the 18 scenes of the cost benchmark from BENCH_SCENE into bench_dir (see the docstring, Benchmark); returns their
    paths"""
    base = json.loads(BENCH_SCENE.read_text())
    bench_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for level in BENCH_LEVELS:
        for ppc in BENCH_PARTICLES:
            for stride in BENCH_STRIDES:
                name = f"teaser_sheet_L{level}_p{ppc}_s{stride}"
                scene = copy.deepcopy(base)
                scene["scene"]["fine_level"] = level
                scene["scene"]["flowmap_stride"] = stride
                scene["scene"]["reserve_particles_m"] = BENCH_RESERVE_M[level] * ppc / 8
                scene["scene"]["box"]["particles_per_cell"] = ppc
                scene["driver"]["output_base_dir"] = (bench_dir / name).as_posix()
                if last_frame is not None:
                    scene["driver"]["last_frame"] = last_frame
                path = bench_dir / f"{name}.json"
                path.write_text(json.dumps(scene, indent=4) + "\n")
                paths.append(path)
    return paths


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--diagonal", choices=["std", "alt"], default=None, help="one plate with this split (needs --out)")
    p.add_argument("--size", type=float, default=0.1, help="the one plate's side in m (default 0.1)")
    p.add_argument("--quads", type=int, default=20, help="the one plate's quads per side (default 20)")
    p.add_argument("--span", type=float, default=None, help="the one plate's second side in m (default --size: a square)")
    p.add_argument("--span-quads", type=int, default=None, help="the one plate's quads along its second side (default --quads)")
    p.add_argument("--disk", type=float, default=None, help="one disk of this radius in m instead of a plate (needs --out)")
    p.add_argument("--segments", type=int, default=64, help="the one disk's segments (default 64)")
    p.add_argument("--normal", choices=["x", "y", "z"], default="z", help="the one plate's or disk's normal axis (default z)")
    p.add_argument("--rotate", type=float, default=0.0, help="turn the one plate or disk by this angle in degrees (default 0)")
    p.add_argument("--rotate-axis", choices=["x", "y", "z"], default="y", help="the axis of --rotate (default y)")
    p.add_argument("--pivot", type=float, nargs=3, default=[0.5, 0.5, 0.5], metavar=("X", "Y", "Z"),
                   help="a point of the axis of --rotate in m (default the centre, 0.5 0.5 0.5)")
    p.add_argument("--offset", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("DX", "DY", "DZ"),
                   help="move the one plate or disk by this vector in m, after --rotate (default 0 0 0)")
    p.add_argument("--out", type=Path, default=None, help="where to write the one plate or disk")
    p.add_argument("--benchmark", action="store_true", help="write the cost benchmark's 18 scenes (see Benchmark)")
    p.add_argument("--bench-dir", type=Path, default=Path("output/s2/bench"),
                   help="where --benchmark writes them, relative to the working directory (default output/s2/bench)")
    p.add_argument("--last-frame", type=int, default=None, help="--benchmark's scenes run to this frame (default the committed 5)")
    args = p.parse_args()
    if args.benchmark:
        if args.diagonal is not None or args.disk is not None or args.out is not None:
            sys.exit("gen_air_assets: --benchmark writes scenes only: no --diagonal, --disk or --out with it")
        if args.last_frame is not None and args.last_frame < 1:
            sys.exit("gen_air_assets: --last-frame must be at least 1")
        for path in benchmark(args.bench_dir, args.last_frame):
            print(path.as_posix())
        return
    if args.last_frame is not None or args.bench_dir != Path("output/s2/bench"):
        sys.exit("gen_air_assets: --bench-dir and --last-frame go with --benchmark")
    if args.diagonal is not None and args.disk is not None:
        sys.exit("gen_air_assets: --diagonal (a plate) and --disk (a disk) exclude each other")
    if (args.diagonal is None and args.disk is None) != (args.out is None):
        sys.exit("gen_air_assets: --out goes with --diagonal or --disk")
    if args.size <= 0 or args.quads < 1 or (args.span is not None and args.span <= 0) or (args.span_quads is not None and args.span_quads < 1):
        sys.exit("gen_air_assets: --size and --span must be above 0, --quads and --span-quads at least 1")
    if args.disk is not None and (args.disk <= 0 or args.segments < 3):
        sys.exit("gen_air_assets: --disk must be above 0 and --segments at least 3")
    if args.out is None and (args.rotate != 0 or any(d != 0 for d in args.offset)):
        sys.exit("gen_air_assets: --rotate and --offset go with --out")
    if args.out is not None:
        if args.disk is not None:
            verts, tris, comment = disk(args.disk, args.segments, args.normal)
        else:
            verts, tris, comment = square_plate(args.diagonal, args.size, args.quads, args.normal, args.span, args.span_quads)
        moves = dict(rotate=args.rotate, rotate_axis=args.rotate_axis, pivot=tuple(args.pivot), offset=tuple(args.offset))
        verts, comment = transform(verts, **moves), comment + transform_comment(**moves)
        write_obj(args.out, verts, tris, comment)
        print(f"{args.out}: {len(verts)} vertices, {len(tris)} triangles, area {area(verts, tris):.12g} m^2")
        return
    for name, spec in ASSETS:
        verts, tris, comment = make(spec)
        write_obj(ASSET_DIR / name, verts, tris, comment)
        print(f"{ASSET_DIR / name}: {len(verts)} vertices, {len(tris)} triangles, area {area(verts, tris):.12g} m^2")


if __name__ == "__main__":
    main()
