#!/usr/bin/env python
"""The concert harp's frame as a smooth, connected body, built in Blender from the layout of tool/gen_harp.py:

  blender -b --python tool/blender_harp.py -- --layout asset/harp/harp_layout.json --out asset/harp/harp_frame.obj [--blend FILE]

Geometry (rig frame, metres, z up, the string plane x = 0; the layout is in cm):
  soundbox   a loft of cross-sections along the soundboard: a flat front (the soundboard, holding the anchor line) and a rounded
             back (half-ellipse), 50 cm wide and 40 deep at the base tapering to 10 x 9 at the shoulder, under a subdivision
             surface with the soundboard's edges creased (the board stays flat, the back is smooth), cut flat where it stands on
             the base
  neck       a rounded-rectangle profile (--neck-width x --neck-height) swept along a smooth curve through the strings' upper
             ends (the harmonic curve the measured lengths and angles give), plunging into the soundbox at the shoulder and into
             the column at the top, with the brass action plates (thin strips along both sides) and the discs and tuning pins
  column     a turned, slightly swelling column from the base to a capital under the neck's end, with a foot ring and a crown
  base       the pedal box with rounded edges, standing on the floor, and seven pedals toward the harpist
The soundbox, neck, column, capital and base are joined by boolean union into one shell ("wood_body"); the plates, discs,
pins, foot and crown are separate objects in the same OBJ (prefixes wood_, board_, brass_, dark_ tell the renderer the
colour). harp_body.obj holds the union alone (watertight when the union succeeds: the IK's inside test) and
harp_frame_parts.json the vertex range of every object of harp_frame.obj."""
import json, math, os, sys
import numpy as np
import bpy, bmesh
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
import argparse
ap = argparse.ArgumentParser()
ap.add_argument("--layout", required=True); ap.add_argument("--out", required=True); ap.add_argument("--blend", default=None)
ap.add_argument("--sections", type=int, default=28); ap.add_argument("--subdiv", type=int, default=1)
ap.add_argument("--no-union", action="store_true", help="keep the body parts separate (if the boolean union misbehaves)")
a = ap.parse_args(argv)

L = json.load(open(a.layout)); opt = L["options"]; fr = L["frame"]
cm = 0.01
foot = np.array(fr["foot"]) * cm; top = np.array(fr["top"]) * cm; column_top = np.array(fr["column_top"]) * cm
floor = fr["floor"] * cm; base_h = opt["base_height"]; zb = floor + base_h
b = np.array(L["board_dir"]); nrm = np.array(L["board_normal"]); X = np.array([1.0, 0, 0]); Z = np.array([0.0, 0, 1.0])
board_len = opt["board_len"]
w0, w1 = opt["box_width_bottom"], opt["box_width_top"]; d0, d1 = opt["box_depth_bottom"], opt["box_depth_top"]
neck_w, neck_h = opt["neck_width"], opt["neck_height"]; col_r = opt["column_radius"]
pins = np.array([s["pin_cm"] for s in L["strings"]]) * cm; U = np.array([s["dir"] for s in L["strings"]])

# ------------------------------------------------------------------------------------------------------------ helpers
def new_object(name, verts, faces, smooth=True):
    me = bpy.data.meshes.new(name); me.from_pydata([tuple(map(float, v)) for v in verts], [], [tuple(int(i) for i in f) for f in faces])
    me.update()
    if smooth: me.shade_smooth()
    ob = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(ob)
    return ob


def loft_faces(n_rings, m):
    F = []
    for r in range(n_rings - 1):
        for k in range(m):
            a_, b_ = r * m + k, r * m + (k + 1) % m
            F.append((a_, b_, b_ + m, a_ + m))
    return F


def cylinder(p0, p1, r0, r1, sides=32, rings=None, profile=None):
    """A tube from p0 to p1 with radius r(t) (profile(t) in [0,1] -> scale), capped."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); ax = p1 - p0; h = np.linalg.norm(ax); ax /= h
    e1 = np.cross(ax, X if abs(ax @ X) < 0.9 else Z); e1 /= np.linalg.norm(e1); e2 = np.cross(ax, e1)
    rings = rings or 2; V = []
    for i in range(rings):
        t = i / (rings - 1); c = p0 + t * h * ax; r = (r0 + (r1 - r0) * t) * (profile(t) if profile else 1.0)
        V += [c + r * (math.cos(th) * e1 + math.sin(th) * e2) for th in np.linspace(0, 2 * math.pi, sides, endpoint=False)]
    F = loft_faces(rings, sides)
    F.append(tuple(range(sides))[::-1]); F.append(tuple(range((rings - 1) * sides, rings * sides)))
    return np.array(V), F


def torus(center, axis, R, r, sides=32, seg=12):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis)
    e1 = np.cross(axis, X if abs(axis @ X) < 0.9 else Z); e1 /= np.linalg.norm(e1); e2 = np.cross(axis, e1)
    V = []
    for i in range(sides):
        th = 2 * math.pi * i / sides; cdir = math.cos(th) * e1 + math.sin(th) * e2
        for j in range(seg):
            ph = 2 * math.pi * j / seg
            V.append(np.asarray(center) + (R + r * math.cos(ph)) * cdir + r * math.sin(ph) * axis)
    F = []
    for i in range(sides):
        for j in range(seg):
            a_ = i * seg + j; b_ = i * seg + (j + 1) % seg; c_ = ((i + 1) % sides) * seg + (j + 1) % seg; d_ = ((i + 1) % sides) * seg + j
            F.append((a_, b_, c_, d_))
    return np.array(V), F


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    F = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    return V, F


def bevel(ob, width, segments=4):
    m = ob.modifiers.new("bevel", 'BEVEL'); m.width = width; m.segments = segments; m.limit_method = 'ANGLE'; m.angle_limit = math.radians(40)
    return m


def smooth_curve_object(name, points, profile_ob, resolution=12):
    cu = bpy.data.curves.new(name, 'CURVE'); cu.dimensions = '3D'; cu.resolution_u = resolution
    cu.bevel_mode = 'OBJECT'; cu.bevel_object = profile_ob; cu.use_fill_caps = True; cu.twist_mode = 'Z_UP'
    sp = cu.splines.new('BEZIER'); sp.bezier_points.add(len(points) - 1)
    for bp, p in zip(sp.bezier_points, points):
        bp.co = Vector(tuple(map(float, p))); bp.handle_left_type = bp.handle_right_type = 'AUTO'
    ob = bpy.data.objects.new(name, cu); bpy.context.scene.collection.objects.link(ob)
    return ob


def rounded_rect_profile(name, w, h, r, offset_x=0.0, n_corner=6):
    """A closed polyline in the XY plane: a rounded rectangle w x h (corner radius r), centred at (offset_x, 0)."""
    pts = []
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0.0), (-w / 2 + r, h / 2 - r, math.pi / 2), (-w / 2 + r, -h / 2 + r, math.pi), (w / 2 - r, -h / 2 + r, 3 * math.pi / 2)):
        for k in range(n_corner + 1):
            th = a0 + (math.pi / 2) * k / n_corner
            pts.append((offset_x + cx + r * math.cos(th), cy + r * math.sin(th), 0.0))
    cu = bpy.data.curves.new(name, 'CURVE'); cu.dimensions = '2D'
    sp = cu.splines.new('POLY'); sp.points.add(len(pts) - 1)
    for p, v in zip(sp.points, pts): p.co = (v[0], v[1], v[2], 1.0)
    sp.use_cyclic_u = True
    ob = bpy.data.objects.new(name, cu); bpy.context.scene.collection.objects.link(ob)
    return ob


def curve_to_mesh_object(ob, name):
    dg = bpy.context.evaluated_depsgraph_get(); me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg), depsgraph=dg)
    me.shade_smooth(); new = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(new)
    bpy.data.objects.remove(ob, do_unlink=True)
    return new


# ------------------------------------------------------------------------------------------------------------ scene
for ob in list(bpy.data.objects): bpy.data.objects.remove(ob, do_unlink=True)

# soundbox: lofted sections perpendicular to the board, from below the base to the shoulder; front flat, back a half-ellipse
M = 2 + 15
V = []; N = a.sections; s_lo = -0.45; dome = 0.07
s_list = [s_lo + (board_len - s_lo) * i / (N - 1) for i in range(N)] + [board_len + dome * math.sin(math.pi / 2 * k / 4) for k in range(1, 5)]
for s in s_list:
    t = min(max(s / board_len, 0.0), 1.0)
    w = w0 + (w1 - w0) * t; d = d0 + (d1 - d0) * t; c = foot + s * b
    if s > board_len:                                                           # the shoulder: a domed top the neck plunges into
        q = math.sqrt(max(0.0, 1.0 - ((s - board_len) / dome) ** 2)); w *= q; d *= q; w = max(w, 0.012); d = max(d, 0.012)
    ring = [c - 0.5 * w * X, c + 0.5 * w * X]
    for k in range(1, 16):
        th = math.pi * k / 16
        ring.append(c + 0.5 * w * math.cos(th) * X - d * math.sin(th) * nrm)
    V += ring
N = len(s_list)
F = loft_faces(N, M) + [tuple(range(M))[::-1], tuple(range((N - 1) * M, N * M))]
bm = bmesh.new()
vs = [bm.verts.new(tuple(map(float, v))) for v in V]; bm.verts.ensure_lookup_table()
for f in F: bm.faces.new([vs[i] for i in f])
bm.faces.ensure_lookup_table(); bm.edges.ensure_lookup_table()
# crease the soundboard's two long edges (front corners) so the subdivision keeps the board flat and its edge crisp
crease = bm.edges.layers.float.get("crease_edge") or bm.edges.layers.float.new("crease_edge")
for e in bm.edges:
    i0, i1 = e.verts[0].index % M, e.verts[1].index % M
    if {i0, i1} <= {0, 1} or (i0 == i1 and i0 in (0, 1)): e[crease] = 1.0
# cut flat just above the floor (the lower part stands inside the base) and fill the cut
geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
res = bmesh.ops.bisect_plane(bm, geom=geom, plane_co=(0.0, 0.0, floor + 0.3 * base_h), plane_no=(0.0, 0.0, -1.0), clear_outer=True, clear_inner=False)
bmesh.ops.holes_fill(bm, edges=bm.edges[:])
me = bpy.data.meshes.new("wood_soundbox"); bm.to_mesh(me); bm.free(); me.update(); me.shade_smooth()
soundbox = bpy.data.objects.new("wood_soundbox", me); bpy.context.scene.collection.objects.link(soundbox)
sub = soundbox.modifiers.new("subd", 'SUBSURF'); sub.levels = a.subdiv; sub.render_levels = a.subdiv; sub.use_creases = True

# the soundboard's centre strip (hardwood), slightly proud of the board
rib_w, rib_t = opt.get("rib_width", 0.05), 0.006
p0 = foot + 0.02 * b + 0.0 * nrm; p1 = foot + (board_len - 0.04) * b
Vr = [p0 - 0.5 * rib_w * X, p0 + 0.5 * rib_w * X, p0 + 0.5 * rib_w * X + rib_t * nrm, p0 - 0.5 * rib_w * X + rib_t * nrm,
      p1 - 0.5 * rib_w * X, p1 + 0.5 * rib_w * X, p1 + 0.5 * rib_w * X + rib_t * nrm, p1 - 0.5 * rib_w * X + rib_t * nrm]
Fr = [(0, 1, 2, 3)[::-1], (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
strip = new_object("board_strip", Vr, Fr, smooth=False); bevel(strip, 0.002, 2)

# neck: a smooth curve through the strings' upper ends (treble -> bass), into the soundbox at the shoulder, into the column at the top
off = neck_h / 2 + 0.004
C = pins + off * U
Cs = C[::-1].copy()                                   # treble (shoulder) first
for _ in range(2): Cs[1:-1] = 0.25 * Cs[:-2] + 0.5 * Cs[1:-1] + 0.25 * Cs[2:]
knee = top + 0.03 * Z                                 # the neck's centreline over the domed shoulder
ctrl = [top - 0.16 * b, top - 0.06 * b, knee] + [Cs[i] for i in range(2, len(Cs), 4)] + [Cs[-1], column_top, column_top - 0.30 * Z]
profile = rounded_rect_profile("neck_profile", neck_w, neck_h, 0.018)
neck = curve_to_mesh_object(smooth_curve_object("neck_curve", ctrl, profile, 10), "wood_neck")
# the action plates: brass strips along the lower half of both sides of the neck, from the shoulder to the column
plates = []
for side, sgn in (("l", -1.0), ("r", 1.0)):
    prof = rounded_rect_profile("plate_profile_" + side, 0.004, neck_h * 0.46, 0.0015, offset_x=sgn * (neck_w / 2 + 0.001))
    for p in prof.data.splines[0].points: p.co[1] -= neck_h * 0.17
    plates.append(curve_to_mesh_object(smooth_curve_object("plate_curve_" + side, ctrl[2:-1], prof, 10), "brass_plate_" + side))

# discs and tuning pins at every string
Vd, Fd = [], []
def add_part(Vp, Fp):
    o = len(Vd); Vd.extend(Vp); Fd.extend([tuple(i + o for i in f) for f in Fp])
for p, u in zip(pins, U):
    side = np.cross(u, X)
    for k, du in enumerate((0.0, -0.035)):                                         # the two discs of the pedal action, on the near plate
        c = p + du * u
        Vp, Fp = cylinder(c + (neck_w / 2 + 0.002) * X, c + (neck_w / 2 + 0.007) * X, 0.011, 0.011, 20); add_part(Vp, Fp)
        Vp, Fp = cylinder(c + (neck_w / 2 + 0.007) * X, c + (neck_w / 2 + 0.013) * X, 0.004, 0.004, 12); add_part(Vp, Fp)   # the disc's prongs' hub
    cpin = p + (off + neck_h / 2 + 0.006) * u
    Vp, Fp = cylinder(cpin - 0.045 * X, cpin + 0.045 * X, 0.0035, 0.0035, 12); add_part(Vp, Fp)
discs = new_object("brass_discs_pins", Vd, Fd, smooth=True)

# column: a swelling turned column, a foot ring and plinth, a capital under the neck's end, a crown above it
pb = np.array([0.0, column_top[1], zb]); pt = column_top - (neck_h / 2 + 0.09) * Z
Vc, Fc = cylinder(pb, pt, col_r, col_r * 0.82, 32, 24, profile=lambda t: 1.0 + 0.06 * math.sin(math.pi * min(1.0, t * 1.4)))
column = new_object("wood_column", Vc, Fc)
Vp, Fp = cylinder(pb, pb + 0.05 * Z, col_r * 1.7, col_r * 1.7, 32); plinth = new_object("wood_column_plinth", Vp, Fp, smooth=False); bevel(plinth, 0.01, 3)
Vt, Ft = torus(pb + 0.06 * Z, Z, col_r * 1.15, 0.016, 32, 12); ring1 = new_object("wood_column_ring", Vt, Ft)
Vt, Ft = torus(pt - 0.005 * Z, Z, col_r * 0.95, 0.016, 32, 12); ring2 = new_object("wood_capital_ring", Vt, Ft)
cap_lo = pt + 0.0 * Z; cap_r = col_r * 1.6
Vk, Fk = box([-cap_r, column_top[1] - cap_r, cap_lo[2]], [cap_r, column_top[1] + cap_r, column_top[2] + neck_h / 2 + 0.01]); capital = new_object("wood_capital", Vk, Fk, smooth=False); bevel(capital, 0.02, 4)
Vs, Fs = torus(column_top + (neck_h / 2 + 0.03) * Z, X, 0.045, 0.022, 32, 14); crown = new_object("wood_crown", Vs, Fs)

# base (the pedal box) on the floor, with rounded edges, and the pedals
y0 = float(min(v[1] for v in V[:M])) - 0.03; y1 = column_top[1] + cap_r + 0.02
Vb, Fb = box([-opt["base_width"] / 2, y0, floor], [opt["base_width"] / 2, y1, zb]); base = new_object("wood_base", Vb, Fb, smooth=False); bevel(base, 0.025, 4)
Vpd, Fpd = [], []
def add_pedal(Vp, Fp):
    o = len(Vpd); Vpd.extend(Vp); Fpd.extend([tuple(i + o for i in f) for f in Fp])
for x in (-0.17, -0.11, -0.05, 0.05, 0.11, 0.17, 0.23):
    Vp, Fp = box([x - 0.012, y0 - opt["pedal_length"], floor + 0.03], [x + 0.012, y0 + 0.01, floor + 0.05]); add_pedal(Vp, Fp)
pedals = new_object("dark_pedals", Vpd, Fpd, smooth=False); bevel(pedals, 0.004, 2)

# the body: soundbox + neck + column + capital + base joined into one shell
body_parts = [neck, column, capital, base, plinth]
if not a.no_union:
    for k, part in enumerate(body_parts):
        m = soundbox.modifiers.new("union_%d" % k, 'BOOLEAN'); m.operation = 'UNION'; m.solver = 'EXACT'; m.object = part
dg = bpy.context.evaluated_depsgraph_get(); body_me = bpy.data.meshes.new_from_object(soundbox.evaluated_get(dg), depsgraph=dg)
body_me.shade_smooth(); body = bpy.data.objects.new("wood_body", body_me); bpy.context.scene.collection.objects.link(body)
bpy.data.objects.remove(soundbox, do_unlink=True)
if not a.no_union:
    for part in body_parts: bpy.data.objects.remove(part, do_unlink=True)
for ob in list(bpy.data.objects):
    if ob.type == 'CURVE': bpy.data.objects.remove(ob, do_unlink=True)

# export: the frame (every object), the body alone, and the parts' vertex ranges
out_dir = os.path.dirname(os.path.abspath(a.out)); os.makedirs(out_dir, exist_ok=True)
def export(path, objects):
    for ob in bpy.data.objects: ob.select_set(ob in objects)
    bpy.ops.wm.obj_export(filepath=path, export_selected_objects=True, apply_modifiers=True, export_triangulated_mesh=True, forward_axis='Y', up_axis='Z',
                          export_materials=False, export_normals=False, export_uv=False, export_object_groups=False, global_scale=1.0)
order = [body] + [ob for ob in bpy.data.objects if ob.type == 'MESH' and ob is not body]
export(a.out, order)
export(os.path.join(out_dir, "harp_body.obj"), [body])
# vertex ranges per object in the exported order (the exporter writes objects in selection order? it writes them in data order:
# recover the ranges by parsing the file)
ranges = {}; cur = None; n = 0; start = 0
for line in open(a.out):
    if line.startswith("o "):
        if cur is not None: ranges[cur] = [start, n]
        cur = line[2:].strip(); start = n
    elif line.startswith("v "): n += 1
if cur is not None: ranges[cur] = [start, n]
bm = bmesh.new(); bm.from_mesh(body_me); watertight = all(len(e.link_faces) == 2 for e in bm.edges); bm.free()
json.dump({"objects": ranges, "body_watertight": bool(watertight), "n_vertices": n, "union": not a.no_union}, open(os.path.join(out_dir, "harp_frame_parts.json"), "w"), indent=1)
tri = sum(len(f.vertices) - 2 for ob in order for f in ob.data.polygons)
print("blender harp: %d objects, %d vertices, about %d triangles; body watertight: %s; wrote %s" % (len(order), n, tri, watertight, a.out))
if a.blend: bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(a.blend))
