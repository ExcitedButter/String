#!/usr/bin/env python
"""Tri-view video of a harp run: the robot arms and hands replaying the recorded joint trajectory, the concert harp's frame
standing on the floor, the robot's table cut short where the soundbox leans in (the harp of tool/gen_harp.py stands on the
floor --table-height below the table, between the arms), and the SIMULATED strings (strings_<step>.npy) drawn as tubes.
Needs the Python environment of pyproject.toml and a GPU with EGL:

  EGL_DEVICE=0 uv run python tool/render_harp.py --run output/output/harp_play --config app/config/harp_play.json \
      --sim asset/harp/harp_play_sim.json --out output/demo/harp_play.mp4 --isolated [--frames 0,60 --png-dir DIR] [--audio]

Without --sim (the plectrum tests) the robot is left out and the colliders of x_<step>.npy are drawn instead. The strings
are drawn --string-radius mm thick (their real radius is 0.25-0.8 mm: invisible at video resolution), C strings red and
F strings blue as on a real harp. --audio makes the sound track from the run's bridge-force recording
(tool/harp_sound.py: the soundboard, the cavity and the radiation simulated; --sound mix for the plain weighted force sum of
tool/harp_audio.py) and muxes it into every clip. Cameras from --cams, asset/harp/cams.json or the built-in set (cm)."""
import argparse, json, os, re, subprocess, sys
import numpy as np
sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), d) for d in ("render", "robot", "")]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402  (headless EGL set up on import)
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog, draw_tag, font  # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw                 # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CAMS = [{"name": "LEFT", "pos": [-110.0, 42.0, 55.0], "target": [0.0, 42.0, 26.0], "fov": 40.0},
                {"name": "FRONT", "pos": [-118.0, 138.0, 72.0], "target": [0.0, 42.0, 25.0], "fov": 36.0},
                {"name": "RIGHT", "pos": [110.0, 42.0, 55.0], "target": [0.0, 42.0, 26.0], "fov": 40.0}]
WOOD = (0.55, 0.36, 0.20); WOOD_LIGHT = (0.80, 0.66, 0.42); PLECTRUM = (0.85, 0.85, 0.9)
TABLE = (0.92, 0.90, 0.86); PLATE = (0.25, 0.26, 0.28); PEDESTAL = (0.30, 0.30, 0.32); FLOOR = (0.36, 0.37, 0.39)


def box_mesh(lo, hi):
    lo, hi = np.asarray(lo, np.float32), np.asarray(hi, np.float32)
    V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])], np.float32)
    F = np.array([(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)], np.int32)
    return V, F


def stage_meshes(layout):
    """The robot's table (its top at z = 0, cut 2 cm short of where the soundbox crosses the table plane), the rig's rail plate,
    the pedestal under the table and the floor the harp stands on, in cm: [(name, V, F, colour)]."""
    fr = layout.get("frame", {}); floor = float(layout.get("floor_cm", -75.0))
    y_front = float(fr["box_at_table"][0]) - 2.0 if "box_at_table" in fr else 14.0
    return [("table", *box_mesh([-63.5, -36.0, -5.0], [63.5, y_front, 0.0]), TABLE),
            ("rail_plate", *box_mesh([-45.5, -13.0, 0.0], [45.5, 13.0, 2.54]), PLATE),
            ("pedestal", *box_mesh([-58.0, -33.0, floor], [58.0, y_front - 4.0, -5.0]), PEDESTAL),
            ("floor", *box_mesh([-300.0, -300.0, floor - 2.0], [300.0, 300.0, floor]), FLOOR)]


def load_obj(path, groups=False):
    """Vertices and triangles; with groups=True also [(object name, first face, last face)] from the file's "o" lines."""
    V, F, G = [], [], []
    for l in open(path):
        if l.startswith("v "): V.append([float(x) for x in l.split()[1:4]])
        elif l.startswith("f "): F.append([int(x.split("/")[0]) - 1 for x in l.split()[1:4]])
        elif l.startswith("o ") and groups:
            if G: G[-1][2] = len(F)
            G.append([l[2:].strip(), len(F), len(F)])
    if G: G[-1][2] = len(F)
    V, F = np.array(V, np.float32), np.array(F, np.int32)
    return (V, F, G) if groups else (V, F)


# the frame's objects by name prefix (tool/blender_harp.py names them): wood, the spruce soundboard strip, brass, the dark pedals
PART_COLOURS = (("board_", (0.86, 0.74, 0.50), 0.7), ("brass_", (0.70, 0.58, 0.32), 0.35), ("dark_", (0.12, 0.11, 0.10), 0.6), ("", WOOD, 0.55))


def part_colour(name):
    for prefix, col, rough in PART_COLOURS:
        if name.startswith(prefix): return col, rough
    return WOOD, 0.55


def tube(P, radius, sides=6):
    """A closed prism along the polyline P [n, 3] (cm): vertices [n*sides, 3], faces [(n-1)*sides*2, 3]."""
    n = len(P); t = np.gradient(P, axis=0); t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-12
    a = np.array([1.0, 0, 0]) if abs(t[0] @ [1, 0, 0]) < 0.9 else np.array([0, 1.0, 0])
    n1 = np.cross(t, a); n1 /= np.linalg.norm(n1, axis=1, keepdims=True) + 1e-12; n2 = np.cross(t, n1)
    ang = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    ring = (np.cos(ang)[None, :, None] * n1[:, None, :] + np.sin(ang)[None, :, None] * n2[:, None, :]) * radius
    V = (P[:, None, :] + ring).reshape(-1, 3)
    i = np.arange(n - 1)[:, None] * sides + np.arange(sides)[None, :]; j = (i // sides) * sides + (i % sides + 1) % sides
    F = np.concatenate([np.stack([i, j, i + sides], -1), np.stack([j, j + sides, i + sides], -1)], 1).reshape(-1, 3)
    return V.astype(np.float32), F.astype(np.int32)


def string_colour(name):
    if name.startswith("C"): return (0.85, 0.12, 0.12)
    if name.startswith("F"): return (0.12, 0.25, 0.85)
    return (0.93, 0.92, 0.86)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True); ap.add_argument("--config", required=True); ap.add_argument("--sim", default=None)
    ap.add_argument("--motion", default=None); ap.add_argument("--cams", default=None); ap.add_argument("--out", required=True)
    ap.add_argument("--frames", default=None, help="comma list of sim frames: PNGs only"); ap.add_argument("--png-dir", default=None)
    ap.add_argument("--every", type=int, default=1, help="render every N-th saved frame")
    ap.add_argument("--panel", type=int, nargs=2, default=[640, 340]); ap.add_argument("--ss", type=int, default=2)
    ap.add_argument("--isolated", action="store_true"); ap.add_argument("--iso-size", type=int, nargs=2, default=[1280, 680])
    ap.add_argument("--no-labels", action="store_true"); ap.add_argument("--fps", type=float, default=None, help="default: 1 / (dt * save_every)")
    ap.add_argument("--near", type=float, default=5.0); ap.add_argument("--string-radius", type=float, default=1.2, help="mm, drawn")
    ap.add_argument("--audio", action="store_true", help="make the sound track from the run's bridge forces and mux it into the clips")
    ap.add_argument("--sound", default="simulated", choices=["simulated", "mix"], help="simulated: tool/harp_sound.py, the soundboard, cavity and radiation simulated (default); mix: tool/harp_audio.py, the weighted force sum")
    ap.add_argument("--title", default="YAM + SHARPA  ·  playing the concert harp, simulated strings"); ap.add_argument("--case-id", default="08")
    a = ap.parse_args()
    cfg = json.load(open(a.config)); n_sub = int(cfg["simulation"]["save_every"]); dt = float(cfg["simulation"]["dt"])
    fps_out = a.fps or 1.0 / (dt * n_sub)
    asset_dir = os.path.join(ROOT, "asset", "harp")
    sim = json.load(open(a.sim)) if a.sim else None
    if a.cams is None:
        cj = os.path.join(asset_dir, "cams.json"); a.cams = cj if os.path.exists(cj) else None
    cams = json.load(open(a.cams)) if a.cams else DEFAULT_CAMS
    meta = json.load(open(os.path.join(a.run, "strings_meta.json"))); S = meta["strings"]
    layout = json.load(open(os.path.join(asset_dir, "harp_layout.json")))
    steps = sorted(int(m.group(1)) for m in (re.match(r"strings_(\d+)\.npy$", f) for f in os.listdir(a.run)) if m)
    sim_frames = [s // n_sub for s in steps if s % n_sub == 0]
    # static meshes: the harp frame; the other colliders (hands via the robot replay, or the plectrum from x_<step>.npy)
    frame_V, frame_F, frame_G = load_obj(os.path.join(ROOT, "asset", cfg["colliders"][0]["file"]), groups=True)
    frame_wp = wp.array(np.ascontiguousarray(frame_V * 100.0), dtype=wp.vec3)
    frame_parts = [(name, wp.array(frame_F[f0:f1].flatten(), dtype=wp.int32), *part_colour(name)) for name, f0, f1 in (frame_G or [("wood_frame", 0, len(frame_F))]) if f1 > f0]
    extra = []    # (name, i0, i1, faces) of colliders drawn from x_<step>.npy (the plectrum tests)
    if sim is None:
        Fs = np.load(os.path.join(a.run, "surface_faces.npy")).astype(np.int32); o = 0
        for c in cfg["colliders"]:
            Vc, _ = load_obj(os.path.join(ROOT, "asset", c["file"])); n = len(Vc)
            if c["name"] != cfg["colliders"][0]["name"]:
                sel = (Fs >= o).all(1) & (Fs < o + n).all(1); extra.append((c["name"], o, o + n, wp.array((Fs[sel] - o).flatten(), dtype=wp.int32)))
            o += n
    if sim is not None:
        from robot_scene import YamSharpaBench
        a.motion = a.motion or os.path.join(asset_dir, sim["motion"]); start = int(sim["start"])
        with np.load(a.motion, allow_pickle=True) as z:
            Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
            sc = json.loads(str(z["scene"])); phases = {"L": sc.get("left_phases", []), "R": sc.get("right_phases", [])}
        bench = YamSharpaBench(with_table=False)          # the table is drawn here, cut short of the soundbox
    else:
        bench = None; Q = None; start = 0; fps_rec = fps_out; phases = {"L": [], "R": []}
    stage = [(n, wp.array(np.ascontiguousarray(V), dtype=wp.vec3), wp.array(F.flatten(), dtype=wp.int32), c) for n, V, F, c in stage_meshes(layout)]
    disable_distance_fog()
    pw, ph = a.panel
    vw_, vh_ = a.iso_size if a.isolated else (pw, ph)
    assert abs(vw_ / vh_ - pw / ph) < 0.01, "--iso-size must have the panel's aspect"
    viewer = ViewerGL(width=vw_ * a.ss, height=vh_ * a.ss, headless=True)
    if bench is not None: viewer.set_model(bench.model)
    rnd = viewer.renderer
    rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0)
    rnd.draw_shadows = True; rnd.spotlight_enabled = False
    try: rnd.shadow_extents = 220.0
    except AttributeError: rnd._shadow_extents = 220.0
    if bench is not None:
        viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
    lay = Layout(pw, ph); names = [c["name"] for c in cams]
    radius_cm = a.string_radius / 10.0
    s_faces = {}
    for s in S:
        _, Fq = tube(np.zeros((s["n"], 3)) + np.arange(s["n"])[:, None] * [0, 0, 1.0], radius_cm); s_faces[s["name"]] = wp.array(Fq.flatten(), dtype=wp.int32)

    def phase_at(f, ph_):
        for p in ph_:
            if p["start"] <= f <= p["end"]: return p["name"]
        return ""
    def render(j):
        step = j * n_sub
        X = np.load(os.path.join(a.run, "strings_%d.npy" % step)).astype(np.float64) * 100.0
        meshes = []
        for s in S:
            Vt, _ = tube(X[s["first"]: s["first"] + s["n"]], radius_cm)
            meshes.append(("string_" + s["name"], wp.array(np.ascontiguousarray(Vt), dtype=wp.vec3), s_faces[s["name"]], string_colour(s["name"]), 0.35))
        if extra:
            Xc = np.load(os.path.join(a.run, "x_%d.npy" % step)).astype(np.float32) * 100.0
            for name, i0, i1, faces in extra: meshes.append((name, wp.array(np.ascontiguousarray(Xc[i0:i1]), dtype=wp.vec3), faces, PLECTRUM, 0.5))
        f = min(start + j, len(Q) - 1) if Q is not None else j
        if bench is not None: bench.joint_q[:] = Q[f]; bench._fk()
        views = []
        for cam in cams:
            viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = a.near
            viewer.begin_frame(j / fps_out)
            if bench is not None: viewer.log_state(bench.state)
            for name, fc, col, rough in frame_parts:
                viewer.log_mesh("/harp_" + name, frame_wp, fc, color=col, roughness=rough, backface_culling=False)
            for name, v, fc, col in stage:
                viewer.log_mesh("/" + name, v, fc, color=col, roughness=0.9, backface_culling=False)
            for name, v, fc, col, rough in meshes:
                viewer.log_mesh("/" + name, v, fc, color=col, roughness=rough, backface_culling=False)
            viewer.end_frame()
            im = Image.fromarray(read_frame_gl(viewer))
            views.append(im.resize((vw_, vh_), Image.LANCZOS) if a.ss > 1 else im)
        clock = "t = %5.2f s   |   sim frame %d" % (j / fps_out, j)
        lp, rp = phase_at(f, phases["L"]), phase_at(f, phases["R"])
        cap = "[left: %s | right: %s]   %d simulated strings (nylon, gut and steel-wound, a concert harp's lengths and gauges): the plucks are contact and friction between the fingertips and the strings" % (lp or "-", rp or "-", len(S))
        panels = [v if v.size == (pw, ph) else v.resize((pw, ph), Image.LANCZOS) for v in views]
        comp = lay.compose(panels, names, "%s   %s" % (a.case_id, a.title), clock, "strings ARE simulated  |  hands: recorded joint trajectory  |  sound: simulated soundboard + cavity driven by the simulated strings" if a.audio else "strings ARE simulated  |  hands: recorded joint trajectory", cap)
        return comp, views

    tag_k = max(1, round(vw_ / pw)); f_tag = font("DejaVuSansMono-Bold.ttf", 12 * tag_k)
    def standalone(view, name):
        if a.no_labels: return view
        view = view.copy(); draw_tag(ImageDraw.Draw(view), 8 * tag_k, 8 * tag_k, name, f_tag, tag_k)
        return view
    todo = sim_frames[::a.every]
    if a.frames:
        d = a.png_dir or os.path.join(a.run, "triview_png"); os.makedirs(d, exist_ok=True)
        for j in [int(s) for s in a.frames.split(",")]:
            comp, views = render(j)
            comp.save(os.path.join(d, "triview_%04d.png" % j)); print("frame", j)
            if a.isolated:
                for nme, v in zip(names, views): standalone(v, nme).save(os.path.join(d, "%s_%04d.png" % (nme, j)))
        viewer.close(); return
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    def writer(path): return iio.get_writer(path, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    stem = os.path.splitext(a.out)[0]
    silent = (stem + "_silent.mp4") if a.audio else a.out
    w = writer(silent)
    iso_paths = {nme: "%s_%s%s.mp4" % (stem, re.sub(r"[^A-Za-z0-9_-]", "_", nme), "_silent" if a.audio else "") for nme in names} if a.isolated else {}
    iso = {nme: writer(p) for nme, p in iso_paths.items()}
    for k, j in enumerate(todo):
        comp, views = render(j)
        w.append_data(np.asarray(comp))
        for nme, v in zip(names, views):
            if nme in iso: iso[nme].append_data(np.asarray(standalone(v, nme)))
        if k % 25 == 0: print("[harp] frame %d/%d" % (k, len(todo)))
    w.close()
    for x in iso.values(): x.close()
    viewer.close()
    if a.audio:
        wav = stem + ".wav"
        tool = "harp_sound.py" if a.sound == "simulated" else "harp_audio.py"
        subprocess.check_call([sys.executable, os.path.join(ROOT, "tool", tool), a.run, "--out", wav] + (["--report", stem + "_sound.json"] if a.sound == "simulated" else []))
        pairs = [(silent, a.out)] + [(p, p.replace("_silent.mp4", ".mp4")) for p in iso_paths.values()]
        for src, dst in pairs:
            subprocess.check_call([sys.executable, os.path.join(ROOT, "tool", tool), a.run, "--wav", wav, "--mux", src, "--out", dst])
            os.remove(src); print("wrote", dst)
    else:
        print("wrote", a.out)
        for nme in iso_paths: print("wrote", iso_paths[nme])


if __name__ == "__main__":
    main()
