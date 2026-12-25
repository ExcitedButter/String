"""Render a capture (capture.py) in the String World Lab look with Blender/Cycles.

    venv-blender/bin/python lab_render.py --cap CAPDIR --out PNGDIR --task task.json [--frames all|0,10,20|a:b:s] [--samples N] [--width W] [--device GPU] [--lab DIR]

Lab look = the bread case's original Lab rig (two area lights, 'Lab ambient' world, exposure, Cycles settings), its worktop
(projected clean-plate photo), black curtains and dark floor, plus the Lab robot materials (Black robot housing for the YAM
base/links, Silver Sharpa hands for the hand). The capture is in rig centimetres; it is moved into the Lab frame so the two
robot bases coincide with the Lab ones: p_lab = 0.01 * p_cm + SHIFT.
task.json: {"camera": {...}, "hide": [regex...], "materials": [[regex, spec], ...], "lines": {...}, "points": {...}}
"""
import argparse, json, math, os, re, sys, time
from pathlib import Path
import numpy as np
import bpy
from mathutils import Matrix, Vector
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Objects", "bimanual", "common")); import swpaths as SP  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--cap", required=True); p.add_argument("--out", required=True); p.add_argument("--task", required=True)
p.add_argument("--frames", default="0"); p.add_argument("--samples", type=int, default=64); p.add_argument("--width", type=int, default=1280)
p.add_argument("--device", choices=["CPU", "GPU"], default="CPU"); p.add_argument("--skip-existing", action="store_true")
p.add_argument("--lab", default=os.path.join(SP.REPO, "Objects", "bread", "replay"), help="the bread Lab replay package (python Objects/fetch_assets.py bread)")
a = p.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:])
CAP = Path(a.cap); OUT = Path(a.out); OUT.mkdir(parents=True, exist_ok=True); LAB = Path(a.lab)
TASK = json.loads(Path(a.task).read_text())
SHIFT = np.array(TASK.get("shift", [0.033, -0.124, 0.0]))
frames_all = sorted(int(f.stem[1:]) for f in (CAP / "frames").glob("f*.json"))

# ------------------------------------------------------------------ scene, rig, world
bpy.ops.wm.read_factory_settings(use_empty=True)
s = bpy.context.scene; s.render.engine = "CYCLES"; s.cycles.device = a.device
if a.device == "GPU":
    pr = bpy.context.preferences.addons["cycles"].preferences; pr.compute_device_type = "CUDA"; pr.get_devices()
    for dev in pr.devices: dev.use = dev.type == "CUDA"
rig = LAB / "rendering" / "rig-0000.blend"; settings = json.loads((LAB / "rendering" / "settings-0000.json").read_text())
with bpy.data.libraries.load(str(rig), link=False) as (src, dst):
    dst.materials = src.materials; dst.worlds = src.worlds; dst.objects = src.objects
for ob in dst.objects:
    if ob and ob.type in ("LIGHT", "EMPTY"): s.collection.objects.link(ob)
s.world = bpy.data.worlds.get(settings["world_name"])
s.view_settings.view_transform = settings["view_transform"]; s.view_settings.look = settings["look"]
s.view_settings.exposure = settings["exposure"] + TASK.get("exposure_add", 0.0); s.view_settings.gamma = settings["gamma"]
for k, v in settings["cycles"].items():
    try: setattr(s.cycles, k, v)
    except Exception: pass
if a.samples: s.cycles.samples = a.samples
s.cycles.use_denoising = True
# 8 renders share one 64-CPU node: fixed thread count per process, denoise on the GPU
s.render.threads_mode = "FIXED"; s.render.threads = int(os.environ.get("SLURM_CPUS_PER_TASK", "8") or 8)
if a.device == "GPU":
    try: s.cycles.denoising_use_gpu = True
    except Exception: pass
s.render.resolution_x = a.width; s.render.resolution_y = a.width * 9 // 16; s.render.resolution_percentage = 100
s.render.image_settings.file_format = "PNG"; s.render.film_transparent = False
for L in TASK.get("light_scale", {}).items():
    ob = bpy.data.objects.get(L[0])
    if ob: ob.data.energy *= L[1]

M = {m.name: m for m in bpy.data.materials}
HOUSING, SILVER = M["Black robot housing"], M["Silver Sharpa hands"]


def principled(name, rgba, rough=0.5, metal=0.0, transmission=0.0, ior=1.45, coat=0.0, sheen=0.0, subsurface=0.0, alpha=1.0):
    if name in M: return M[name]
    m = bpy.data.materials.new(name); m.use_nodes = True; n = m.node_tree.nodes["Principled BSDF"]
    n.inputs["Base Color"].default_value = list(rgba[:3]) + [1.0]; n.inputs["Roughness"].default_value = rough; n.inputs["Metallic"].default_value = metal
    for key, val in (("Transmission Weight", transmission), ("Coat Weight", coat), ("Sheen Weight", sheen), ("Subsurface Weight", subsurface), ("IOR", ior), ("Alpha", alpha)):
        if key in n.inputs: n.inputs[key].default_value = val
    M[name] = m; return m


def mat_from_spec(spec, fallback_color=None, name="obj"):
    if spec is None: spec = {}
    if isinstance(spec, str): return M[spec]
    rgba = spec.get("rgba", (fallback_color or [0.7, 0.7, 0.7]))
    return principled(spec.get("name", name + "_" + "_".join("%.2f" % v for v in rgba[:3])), rgba, spec.get("rough", 0.5), spec.get("metal", 0.0), spec.get("transmission", 0.0),
                      spec.get("ior", 1.45), spec.get("coat", 0.0), spec.get("sheen", 0.0), spec.get("subsurface", 0.0))


# ------------------------------------------------------------------ environment from the Lab package (frame 0 poses)
objs = json.loads((LAB / "objects.json").read_text()); mats = {m["id"]: m["name"] for m in json.loads((LAB / "materials.json").read_text())}
for o in objs:
    if not o["name"].startswith("Unified"): continue
    if o["name"] in TASK.get("hide_env", []): continue
    z = np.load(LAB / o["variants"][0]["file"]); T = np.load(LAB / o["pose_file"], mmap_mode="r")[o["present_frames"][0]]
    me = bpy.data.meshes.new(o["name"]); me.from_pydata(z["v"].tolist(), [], z["f"].tolist())
    if len(z["uv"]):
        uv = z["uv"][np.array([l.vertex_index for l in me.loops])].astype(np.float32)
        for nm in ["UVMap", "PhotoSurfaceUV"]:
            layer = me.uv_layers.get(nm) or me.uv_layers.new(name=nm); layer.data.foreach_set("uv", uv.ravel())
    me.materials.append(M[mats[o["material"]]]); ob = bpy.data.objects.new(o["name"], me); s.collection.objects.link(ob); ob.matrix_world = Matrix(np.asarray(T).tolist())

if TASK.get("extend_worktop", True):
    wt = bpy.data.objects.get("Unified straight worktop")
    if wt is not None:
        bb = [wt.matrix_world @ Vector(c) for c in wt.bound_box]; x0, x1 = min(v.x for v in bb), max(v.x for v in bb); y0 = min(v.y for v in bb)
        y_new = SHIFT[1] + 0.01 * TASK.get("worktop_front_cm", -8.1)
        if y_new < y0:
            me = bpy.data.meshes.new("worktop front"); me.from_pydata([(x0, y_new, 0.0), (x1, y_new, 0.0), (x1, y0, 0.0), (x0, y0, 0.0)], [], [(0, 1, 2, 3)])
            me.materials.append(wt.active_material); ob = bpy.data.objects.new("Worktop front extension", me); s.collection.objects.link(ob)

# ------------------------------------------------------------------ helpers
_static = {}


def static(h):
    if h not in _static: _static[h] = np.load(CAP / "static" / (h + ".npy"))
    return _static[h]


def quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def sharp_edges(me, angle_deg=TASK.get("sharp_angle", 35.0)):
    """Smooth shading with edges sharper than angle_deg split (Blender 4.1+ honours the sharp_edge attribute)."""
    n = len(me.polygons)
    if n == 0: return
    me.polygons.foreach_set("use_smooth", [True] * n)
    if len(me.edges) == 0: return
    fn = np.zeros(n * 3, np.float32); me.polygons.foreach_get("normal", fn); fn = fn.reshape(-1, 3)
    ek = {}
    for p_ in me.polygons:
        for k in p_.edge_keys: ek.setdefault(k, []).append(p_.index)
    idx = {e.key: e.index for e in me.edges}; sharp = np.zeros(len(me.edges), bool)
    cosl = math.cos(math.radians(angle_deg))
    for k, fs in ek.items():
        if len(fs) == 2 and float(fn[fs[0]] @ fn[fs[1]]) < cosl: sharp[idx[k]] = True
        elif len(fs) != 2: sharp[idx[k]] = True
    attr = me.attributes.get("sharp_edge") or me.attributes.new("sharp_edge", "BOOLEAN", "EDGE"); attr.data.foreach_set("value", sharp.tolist())


CM = Matrix.Diagonal((0.01, 0.01, 0.01, 1.0)); SH = Matrix.Translation(Vector(SHIFT.tolist())); WORLD = SH @ CM
hide_re = [re.compile(r) for r in TASK.get("hide", [])] + [re.compile(r"^/cut")]
# cut-away mode: show only the original renderer's /cut_* copies, moved back by `dz` cm to where the real objects are,
# with no robot (as in the original cut-away pass); materials and smoothing are looked up under the uncut name.
CUTAWAY = TASK.get("cutaway")
if CUTAWAY: hide_re = [re.compile(r) for r in TASK.get("hide", [])]
mat_rules = [(re.compile(r), spec) for r, spec in TASK.get("materials", [])]
geo_cache = {}; inst_obs = {}; mesh_obs = {}; mesh_topo = {}; rest_pos = {}


def robot_material(body):
    if body == "world": return None
    b = body.split("/")[-1]
    if re.search(r"_(base|link\d)$", b): return HOUSING
    return SILVER


def get_geo(mesh_rec):
    key = (mesh_rec["pts"], mesh_rec["idx"])
    if key not in geo_cache:
        V = static(mesh_rec["pts"]).astype(np.float64); F = static(mesh_rec["idx"]).reshape(-1, 3)
        me = bpy.data.meshes.new("geo"); me.from_pydata(V.tolist(), [], F.tolist()); me.validate(); sharp_edges(me); me.materials.append(SILVER); geo_cache[key] = me
    return geo_cache[key]


def wood_material(name, rgb):
    if name in M: return M[name]
    m = bpy.data.materials.new(name); m.use_nodes = True; nt = m.node_tree; n = nt.nodes["Principled BSDF"]
    n.inputs["Roughness"].default_value = 0.55
    at = nt.nodes.new("ShaderNodeAttribute"); at.attribute_name = "rest"; at.attribute_type = "GEOMETRY"
    mp = nt.nodes.new("ShaderNodeMapping"); mp.inputs["Scale"].default_value = (0.35, 2.2, 0.35)
    wv = nt.nodes.new("ShaderNodeTexWave"); wv.wave_type = "RINGS"; wv.inputs["Scale"].default_value = 0.9; wv.inputs["Distortion"].default_value = 6.0; wv.inputs["Detail"].default_value = 3.0
    nz = nt.nodes.new("ShaderNodeTexNoise"); nz.inputs["Scale"].default_value = 3.0
    ramp = nt.nodes.new("ShaderNodeValToRGB"); ramp.color_ramp.elements[0].color = [v * 0.78 for v in rgb] + [1]; ramp.color_ramp.elements[1].color = [min(1, v * 1.08) for v in rgb] + [1]
    mx = nt.nodes.new("ShaderNodeMath"); mx.operation = "MULTIPLY_ADD"; mx.inputs[1].default_value = 0.7
    L = nt.links.new; L(at.outputs["Vector"], mp.inputs["Vector"]); L(mp.outputs["Vector"], wv.inputs["Vector"]); L(mp.outputs["Vector"], nz.inputs["Vector"])
    L(wv.outputs["Fac"], mx.inputs[0]); nz_fac = nz.outputs["Fac"]; mul = nt.nodes.new("ShaderNodeMath"); mul.operation = "MULTIPLY"; mul.inputs[1].default_value = 0.3; L(nz_fac, mul.inputs[0]); L(mul.outputs[0], mx.inputs[2])
    L(mx.outputs[0], ramp.inputs["Fac"]); L(ramp.outputs["Color"], n.inputs["Base Color"])
    M[name] = m; return m


def object_material(name, rec):
    c0 = rec.get("color")
    for rgb, spec in TASK.get("by_color", []):
        if c0 is not None and max(abs(a_ - b_) for a_, b_ in zip(rgb, c0)) < 0.02:
            if isinstance(spec, dict) and spec.get("wood"): return wood_material(spec.get("name", "wood"), spec["rgba"][:3])
            return mat_from_spec(spec, c0, name.strip("/"))
    for rx, spec in mat_rules:
        if rx.search(name) and isinstance(spec, dict) and spec.get("wood"): return wood_material(spec.get("name", "wood_" + "_".join("%.2f" % v for v in (c0 or [0.8, 0.6, 0.4]))), spec.get("rgba", c0 or [0.8, 0.6, 0.4])[:3])
    for rx, spec in mat_rules:
        if rx.search(name): return mat_from_spec(spec, rec.get("color"), name.strip("/").replace("/", "_"))
    if name.startswith("/fc_"): return SILVER
    if TASK.get("silver_rx") and re.search(TASK["silver_rx"], name): return SILVER   # hands drawn as solver collider meshes (cat's cradle)
    c = rec.get("color") or [0.7, 0.7, 0.7]
    return principled("auto_" + "_".join("%.2f" % v for v in c), c, rec.get("rough") or 0.5, rec.get("metal") or 0.0)


def smooth_angle(name):
    for rx, ang in TASK.get("smooth", []):
        if re.search(rx, name): return ang
    if name.startswith("/fc_"): return 180.0  # simulated fingertip envelopes are coarse ray-sampled shells: shade them fully smooth
    return TASK.get("sharp_angle", 35.0)


def place_camera(fr, z):
    cam_spec = TASK["camera"]; cam = s.camera
    if "pass" in cam_spec:
        cams = [c for c in fr["cams"]]; c = cams[min(cam_spec["pass"] + (len(cams) - TASK.get("n_passes", len(cams))), len(cams) - 1)]
        pos = np.array(c["pos"], float); yaw, pitch = math.radians(c["yaw"]), math.radians(c["pitch"])
        d = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)]); tgt = pos + 50.0 * d; fov = c["fov"] * cam_spec.get("fov_scale", 1.0)
        pos = pos + np.array(cam_spec.get("pos_add", [0, 0, 0]))
        if cam_spec.get("move_target", CUTAWAY is not None): tgt = tgt + np.array(cam_spec.get("pos_add", [0, 0, 0]))
    else:
        pos = np.array(cam_spec["pos"], float); tgt = np.array(cam_spec["target"], float); fov = cam_spec["fov"]
        if "follow" in cam_spec and cam_spec["follow"] in fr["meshes"]:
            P = z[fr["meshes"][cam_spec["follow"]]["pts"][1:]] if fr["meshes"][cam_spec["follow"]]["pts"].startswith("@") else static(fr["meshes"][cam_spec["follow"]]["pts"])
            c0 = np.array(cam_spec["follow_ref"], float); dlt = (P.mean(0) - c0) * np.array(cam_spec.get("follow_gain", [1, 1, 1]))
            pos = pos + dlt; tgt = tgt + dlt
    P = SHIFT + 0.01 * pos; Tg = SHIFT + 0.01 * tgt
    cam.location = Vector(P.tolist()); cam.rotation_euler = (Vector(Tg.tolist()) - Vector(P.tolist())).to_track_quat("-Z", "Y").to_euler()
    cam.data.sensor_fit = "VERTICAL"; cam.data.angle_y = math.radians(fov); cam.data.clip_start = 0.005; cam.data.clip_end = 50.0


cd = bpy.data.cameras.new("Lab camera"); camob = bpy.data.objects.new("Lab camera", cd); s.collection.objects.link(camob); s.camera = camob

# ------------------------------------------------------------------ frames
if a.frames == "all": ids = frames_all
elif ":" in a.frames:
    b0, b1, st = (a.frames.split(":") + ["1"])[:3]; ids = [i for i in frames_all[int(b0 or 0):(int(b1) if b1 else None):int(st)]]
else: ids = [frames_all[min(int(v), len(frames_all) - 1)] for v in a.frames.split(",")]
ids = [i * 1 for i in ids]
t_start = time.time()
for n_done, k in enumerate(ids):
    png = OUT / ("%05d.png" % k)
    if a.skip_existing and png.exists(): continue
    fr = json.loads((CAP / "frames" / ("f%05d.json" % k)).read_text()); z = np.load(CAP / "frames" / ("f%05d.npz" % k))
    seen = set()
    hide_fingers = set()
    for nm in fr["meshes"]:
        m_ = re.match(r"^/fc_(left|right)_(\w+?)_tip$", nm)
        if m_: hide_fingers.add((m_.group(1), m_.group(2)))
    # robot instances
    for name, ins in fr["instances"].items():
        if CUTAWAY: break
        X = z[ins["key"] + "x"]; S = z[ins["key"] + "s"]; labels = ins["labels"] or [{"body": "?"}] * len(X)
        if ins.get("mesh_rec") is None: continue
        me = get_geo(ins["mesh_rec"])
        for j in range(len(X)):
            body = labels[j]["body"] if j < len(labels) else "?"
            if body == "world" and any(rx.search("world:" + name) for rx in hide_re + [re.compile(r"shape_0$")]): continue
            if any(rx.search(body) for rx in hide_re): continue
            bshort = body.split("/")[-1]; mf = re.match(r"^(left|right)_(\w+?)_(DP|elastomer)$", bshort)
            if mf and (mf.group(1), mf.group(2)) in hide_fingers: continue
            if X[j, 2] < -1000.0: continue  # audited renderers park the robot's own copy of force-controlled links at z <= -50 m
            key = (name, j); ob = inst_obs.get(key)
            if ob is None:
                ob = bpy.data.objects.new("%s_%d" % (bshort, j), me); s.collection.objects.link(ob); inst_obs[key] = ob
                mt = robot_material(body) if body != "world" else HOUSING
                ob.material_slots[0].link = "OBJECT"; ob.material_slots[0].material = mt
            R = quat_mat(X[j, 3:]); Tm = np.eye(4); Tm[:3, :3] = R * S[j][None, :]; Tm[:3, 3] = X[j, :3]
            ob.matrix_world = WORLD @ Matrix(Tm.tolist()); ob.hide_render = False; seen.add(ob.name)
    # simulated / drawn meshes
    for name, rec in fr["meshes"].items():
        if name.startswith("/model") or name.startswith("/geometry"): continue
        if any(rx.search(name) for rx in hide_re): continue
        if CUTAWAY and not name.startswith("/cut_"): continue
        P = z[rec["pts"][1:]] if rec["pts"].startswith("@") else static(rec["pts"])
        if len(P) == 0: continue
        if CUTAWAY: P = P + np.array([0.0, 0.0, float(CUTAWAY.get("dz", -160.0))])
        mname = "/" + name[5:] if CUTAWAY else name
        c = P.mean(0)
        if c[2] > TASK.get("zmax_cm", 100.0) or c[2] < -1000.0 or abs(c[0]) > 150 or abs(c[1] - 30) > 150: continue
        F = static(rec["idx"]).reshape(-1, 3); ob = mesh_obs.get(name)
        # zero-thickness double-sided sheets (e.g. the buckle straps: each triangle listed twice, front and back winding on the
        # same vertices) flicker in Cycles; TASK "sheet_fix" [{rx, thick_cm, subdiv}] keeps one face per vertex triple and
        # gives the sheet a real thickness (render-time only)
        sf = next((d for d in TASK.get("sheet_fix", []) if re.search(d["rx"], mname)), None)
        if sf is not None:
            _, keep = np.unique(np.sort(F, 1), axis=0, return_index=True); F = F[np.sort(keep)]
        if ob is None or mesh_topo.get(name) != (rec["idx"], len(P)):
            me = bpy.data.meshes.new(name); me.from_pydata(P.astype(np.float64).tolist(), [], F.tolist())
            if sf is not None:
                import bmesh
                bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:]); bm.to_mesh(me); bm.free()
            if ob is None:
                ob = bpy.data.objects.new(name.strip("/"), me); s.collection.objects.link(ob); mesh_obs[name] = ob
                if sf is not None:
                    so = ob.modifiers.new("sheet_solidify", "SOLIDIFY"); so.thickness = float(sf.get("thick_cm", 0.1)); so.offset = 0.0
                    so.use_even_offset = True; so.use_quality_normals = True
                    if int(sf.get("subdiv", 1)) > 0:
                        md = ob.modifiers.new("sheet_subdiv", "SUBSURF"); md.levels = 0; md.render_levels = int(sf.get("subdiv", 1))
                if mname.startswith("/fc_"):  # fingertip envelopes: some arrive as unwelded triangles, so weld coincident vertices (render-time only), then optionally subdivide
                    mw = ob.modifiers.new("fc_weld", "WELD"); mw.merge_threshold = 1e-3
                    if TASK.get("fc_subdiv", 1) > 0:
                        md = ob.modifiers.new("fc_subdiv", "SUBSURF"); md.levels = 0; md.render_levels = int(TASK.get("fc_subdiv", 1))
            else:
                old = ob.data; ob.data = me; bpy.data.meshes.remove(old)
            me.materials.append(object_material(mname, rec)); sharp_edges(me, smooth_angle(mname)); mesh_topo[name] = (rec["idx"], len(P))
            if mname.startswith("/fc_") and "sharp_edge" in me.attributes: me.attributes.remove(me.attributes["sharp_edge"])  # fully smooth (open-shell borders too)
            rest = rest_pos.setdefault(name, P.astype(np.float32).copy()) if len(rest_pos.get(name, P)) == len(P) else P.astype(np.float32)
            ra = me.attributes.new("rest", "FLOAT_VECTOR", "POINT"); ra.data.foreach_set("vector", rest.ravel())
            ob.matrix_world = WORLD
        else:
            ob.data.vertices.foreach_set("co", P.astype(np.float32).ravel()); ob.data.update()
            if TASK.get("resmooth"): sharp_edges(ob.data, smooth_angle(mname))
        ob.hide_render = False; seen.add(ob.name)
    for ob in list(inst_obs.values()) + list(mesh_obs.values()):
        if ob.name not in seen: ob.hide_render = True
    place_camera(fr, z)
    s.render.filepath = str(png); bpy.ops.render.render(write_still=True)
    el = time.time() - t_start
    print("[lab] frame %d (%d/%d) t=%.3f  %.1f s/frame" % (k, n_done + 1, len(ids), fr["t"], el / (n_done + 1)), flush=True)
print(json.dumps({"cap": str(CAP), "out": str(OUT), "frames": len(ids)}))
