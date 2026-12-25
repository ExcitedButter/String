#!/usr/bin/env python
"""Record what a task's existing newton-ViewerGL renderer draws, without drawing it.

    python capture.py --out DIR [--fps 30] [--t0 T] [--t1 T] -- path/to/render_xxx.py [its args...]

The task renderer runs unchanged, but newton.viewer.ViewerGL is replaced by CaptureViewer: every frame
(first camera pass of each new sim time, thinned to --fps) it stores the robot's shape instances (world
transforms + body labels), every log_mesh (points, triangles, colour), log_lines and log_points, and the
cameras of all passes. Static arrays are stored once by content hash.

Safety: the renderer must not touch other sessions' files. All writes (open() for writing, numpy saves,
PIL saves, imageio/ffmpeg/cv2 video writers, makedirs) outside DIR are swallowed or redirected into DIR/_redirect.
"""
import argparse, builtins, hashlib, io, json, os, runpy, subprocess, sys, types
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--fps", type=float, default=30.0)
ap.add_argument("--t0", type=float, default=-1e9); ap.add_argument("--t1", type=float, default=1e9)
ap.add_argument("--max-frames", type=int, default=0, help="stop after this many recorded frames (testing)")
ap.add_argument("--all-passes", action="store_true", help="record geometry of every camera pass, not just the first")
ap.add_argument("--cpu", action="store_true", help="force warp/newton onto the CPU (no GPU)")
ap.add_argument("script"); ap.add_argument("args", nargs=argparse.REMAINDER)
A = ap.parse_args()
OUT = os.path.abspath(A.out); os.makedirs(os.path.join(OUT, "static"), exist_ok=True); os.makedirs(os.path.join(OUT, "frames"), exist_ok=True)
RED = os.path.join(OUT, "_redirect"); os.makedirs(RED, exist_ok=True)
SCRIPT = os.path.abspath(A.script); SDIR = os.path.dirname(SCRIPT)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Objects", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [SDIR] + [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")]

# ------------------------------------------------------------------ write guards (before anything else runs)
_open = builtins.open
import tempfile
_ALLOW = (OUT + os.sep, os.path.expanduser("~/.cache") + os.sep, "/tmp/", "/dev/shm/", os.path.abspath(tempfile.gettempdir()) + os.sep, os.path.expanduser("~/.nv") + os.sep,
          os.path.expanduser("~/.config/matplotlib") + os.sep)
_inside = lambda p: str(p) in ("/dev/null",) or any(os.path.abspath(os.fsdecode(p)).startswith(a) for a in _ALLOW)
_redir_log = []


def _guard_path(p):
    if isinstance(p, int) or _inside(p): return p
    q = os.path.join(RED, os.path.abspath(str(p)).strip("/").replace("/", "__"))
    _redir_log.append(str(p)); return q


def guarded_open(file, mode="r", *a, **k):
    if isinstance(file, (str, bytes, os.PathLike)) and any(c in mode for c in "wax+"):
        file = _guard_path(os.fsdecode(file))
    return _open(file, mode, *a, **k)


builtins.open = guarded_open
io.open = guarded_open
_mk = os.makedirs
os.makedirs = lambda p, *a, **k: _mk(p, *a, **k) if _inside(p) else None
_mkdir = os.mkdir
os.mkdir = lambda p, *a, **k: _mkdir(p, *a, **k) if _inside(p) else None
for nm in ("remove", "unlink", "rename", "replace", "rmdir"):
    f0 = getattr(os, nm)
    setattr(os, nm, (lambda f0: lambda p, *a, **k: f0(p, *a, **k) if _inside(p) else None)(f0))
import shutil
shutil.rmtree = lambda p, *a, **k: None
shutil.move = lambda s, d, *a, **k: None
shutil.copy = shutil.copy2 = shutil.copyfile = lambda s, d, *a, **k: None


class _NullWriter:
    def __init__(self, *a, **k): pass
    def append_data(self, *a, **k): pass
    def write(self, *a, **k): pass
    def close(self, *a, **k): pass
    def release(self, *a, **k): pass
    def isOpened(self): return True
    def __enter__(self): return self
    def __exit__(self, *a): pass


class _NullProc:
    def __init__(self, *a, **k): self.stdin = _NullWriter(); self.stdout = io.BytesIO(); self.stderr = io.BytesIO(); self.returncode = 0
    def communicate(self, *a, **k): return b"", b""
    def wait(self, *a, **k): return 0
    def poll(self): return 0
    def kill(self): pass
    def terminate(self): pass


_Popen, _run, _call, _check_call = subprocess.Popen, subprocess.run, subprocess.call, subprocess.check_call
_is_ff = lambda cmd: "ffmpeg" in (cmd if isinstance(cmd, str) else " ".join(map(str, cmd)))
subprocess.Popen = lambda cmd, *a, **k: _NullProc() if _is_ff(cmd) else _Popen(cmd, *a, **k)
subprocess.run = lambda cmd, *a, **k: subprocess.CompletedProcess(cmd, 0, b"", b"") if _is_ff(cmd) else _run(cmd, *a, **k)
subprocess.call = lambda cmd, *a, **k: 0 if _is_ff(cmd) else _call(cmd, *a, **k)
subprocess.check_call = lambda cmd, *a, **k: 0 if _is_ff(cmd) else _check_call(cmd, *a, **k)
os.system = lambda cmd: 0

import imageio, imageio.v2 as iio2
for mod in (imageio, iio2):
    mod.get_writer = lambda *a, **k: _NullWriter()
    mod.imwrite = lambda *a, **k: None
    mod.mimwrite = mod.mimsave = lambda *a, **k: None
try:
    import imageio.v3 as iio3; iio3.imwrite = lambda *a, **k: None
except Exception: pass
from PIL import Image
_save = Image.Image.save
Image.Image.save = lambda self, fp, *a, **k: _save(self, fp, *a, **k) if (not isinstance(fp, (str, os.PathLike)) or _inside(fp)) else None
try:
    import cv2; cv2.VideoWriter = _NullWriter; cv2.imwrite = lambda *a, **k: True
except Exception: pass
try:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt; import matplotlib.figure as mfig
    mfig.Figure.savefig = lambda self, fname, *a, **k: None if isinstance(fname, (str, os.PathLike)) and not _inside(fname) else None
    plt.savefig = lambda *a, **k: None
except Exception: pass

# ------------------------------------------------------------------ device
import warp as wp
if A.cpu:
    wp.config.mode = "release"
    wp.set_device("cpu")
import newton
from newton._src.viewer.viewer import ViewerBase

_static = {}


def put_static(arr):
    arr = np.ascontiguousarray(arr)
    h = hashlib.sha1(arr.tobytes() + str(arr.dtype).encode() + str(arr.shape).encode()).hexdigest()[:20]
    if h not in _static:
        np.save(os.path.join(OUT, "static", h + ".npy"), arr); _static[h] = True
    return h


def to_np(x, dtype=None):
    if x is None: return None
    if hasattr(x, "numpy"): x = x.numpy()
    x = np.asarray(x)
    return x.astype(dtype) if dtype is not None else x


class _Dummy:
    """Accepts any attribute get/set/call (for viewer.renderer.*, viewer.ui.*)."""
    def __init__(self, **k): self.__dict__.update(k)
    def __getattr__(self, n): d = _Dummy(); object.__setattr__(self, n, d); return d
    def __call__(self, *a, **k): return _Dummy()
    def __bool__(self): return False


class _Camera:
    def __init__(self): self.pos = (0.0, 0.0, 0.0); self.pitch = 0.0; self.yaw = 0.0; self.fov = 45.0; self.near = 0.1; self.far = 1e5
    def __getattr__(self, n): d = _Dummy(); object.__setattr__(self, n, d); return d


STATE = {"next_t": None, "k": 0, "rec": False, "pass": 0, "t": None, "frame": None, "done": False}
_dt = 1.0 / A.fps


class CaptureViewer(ViewerBase):
    def __init__(self, *a, width=1280, height=720, **k):
        super().__init__()
        self.width, self.height = int(width), int(height)
        self.camera = _Camera(); self.renderer = _Dummy(); self.ui = _Dummy()
        self._labels = {}; self._last_colors = {}; self._mesh_last = {}

    def __getattr__(self, n):
        if n.startswith("_"): raise AttributeError(n)
        d = _Dummy(); object.__setattr__(self, n, d); return d

    # ---- camera
    def set_camera(self, pos, pitch, yaw):
        self.camera.pos = tuple(float(v) for v in pos); self.camera.pitch = float(pitch); self.camera.yaw = float(yaw)

    # ---- frame bracketing
    def begin_frame(self, time):
        t = float(time)
        if STATE["t"] is not None and abs(t - STATE["t"]) < 1e-9:
            STATE["pass"] += 1
        else:
            if STATE["frame"] is not None: self._flush()
            STATE["t"] = t; STATE["pass"] = 0
            ok = A.t0 - 1e-9 <= t <= A.t1 + 1e-9 and (STATE["next_t"] is None or t >= STATE["next_t"] - 1e-6)
            STATE["rec"] = ok
            if ok:
                STATE["next_t"] = (t if STATE["next_t"] is None else STATE["next_t"]) + _dt
                if t >= STATE["next_t"]: STATE["next_t"] = t + _dt
                STATE["frame"] = {"t": t, "meshes": {}, "instances": {}, "lines": {}, "points": {}, "cams": [], "arrays": {}}
        self._cur_pass = STATE["pass"]

    def end_frame(self):
        if STATE["rec"] and STATE["frame"] is not None:
            c = self.camera
            STATE["frame"]["cams"].append({"pass": STATE["pass"], "pos": list(c.pos), "pitch": c.pitch, "yaw": c.yaw, "fov": float(c.fov) if not isinstance(c.fov, _Dummy) else 45.0,
                                           "near": float(c.near) if not isinstance(c.near, _Dummy) else 0.1, "w": self.width, "h": self.height})

    def _geom_on(self):
        return STATE["rec"] and STATE["frame"] is not None

    def _flush(self):
        fr = STATE["frame"]; STATE["frame"] = None
        if fr is None: return
        k = STATE["k"]; arrays = fr.pop("arrays")
        np.savez(os.path.join(OUT, "frames", "f%05d.npz" % k), **arrays)
        with _open(os.path.join(OUT, "frames", "f%05d.json" % k), "w") as f: json.dump(fr, f)
        STATE["k"] += 1
        if k % 50 == 0: print("[capture] frame %d  t=%.3f  meshes=%d inst=%d lines=%d pts=%d" % (k, fr["t"], len(fr["meshes"]), len(fr["instances"]), len(fr["lines"]), len(fr["points"])), flush=True)
        if A.max_frames and STATE["k"] >= A.max_frames:
            finish(); os._exit(0)

    # ---- primitives
    def log_mesh(self, name, points, indices, normals=None, uvs=None, texture=None, hidden=False, backface_culling=True, color=None, roughness=None, metallic=None):
        # geometry registered by set_model / log_geo (robot shapes) is static: store whenever it is logged
        P = to_np(points, np.float32).reshape(-1, 3); I = to_np(indices, np.int32).reshape(-1)
        rec = {"idx": put_static(I), "color": None if color is None else [float(v) for v in color], "rough": roughness, "metal": metallic, "hidden": bool(hidden),
               "uv": put_static(to_np(uvs, np.float32).reshape(-1, 2)) if uvs is not None else None}
        if name.startswith("/model") or name.startswith("/geometry") or not STATE["rec"] or STATE["frame"] is None:
            rec["pts"] = put_static(P); self._mesh_last[name] = rec
            if STATE["frame"] is not None and self._geom_on(): STATE["frame"]["meshes"][name] = rec
            return
        if not self._geom_on() or name in STATE["frame"]["meshes"]: return
        key = "m%d" % len(STATE["frame"]["meshes"])
        STATE["frame"]["arrays"][key] = P; rec["pts"] = "@" + key
        STATE["frame"]["meshes"][name] = rec

    def log_instances(self, name, mesh, xforms, scales, colors, materials, hidden=False):
        if colors is not None: self._last_colors[name] = to_np(colors, np.float32).reshape(-1, 3).tolist()
        if not self._geom_on() or hidden or name in STATE["frame"]["instances"]: return
        X = to_np(xforms, np.float32).reshape(-1, 7); S = to_np(scales, np.float32).reshape(-1, 3) if scales is not None else np.ones((len(X), 3), np.float32)
        key = "i%d" % len(STATE["frame"]["instances"])
        STATE["frame"]["arrays"][key + "x"] = X; STATE["frame"]["arrays"][key + "s"] = S
        STATE["frame"]["instances"][name] = {"mesh": mesh, "key": key, "labels": self._labels.get(name), "colors": self._last_colors.get(name),
                                             "mesh_rec": self._mesh_last.get(mesh)}

    def log_capsules(self, name, mesh, xforms, scales, colors, materials, hidden=False):
        self.log_instances(name, mesh, xforms, scales, colors, materials, hidden)

    def log_lines(self, name, starts, ends, colors, width=0.01, hidden=False, **k):
        if not self._geom_on() or hidden or starts is None or name in STATE["frame"]["lines"]: return
        key = "l%d" % len(STATE["frame"]["lines"])
        S, E = to_np(starts, np.float32).reshape(-1, 3), to_np(ends, np.float32).reshape(-1, 3)
        STATE["frame"]["arrays"][key + "a"] = S; STATE["frame"]["arrays"][key + "b"] = E
        col = colors
        if col is not None and not isinstance(col, (tuple, list)):
            c = to_np(col, np.float32); STATE["frame"]["arrays"][key + "c"] = c; col = "@" + key + "c"
        STATE["frame"]["lines"][name] = {"key": key, "color": col if not isinstance(col, (tuple, list)) else [float(v) for v in col], "width": float(width) if np.isscalar(width) else None}

    def log_points(self, name, points, radii=None, colors=None, hidden=False, **k):
        if not self._geom_on() or hidden or points is None or name in STATE["frame"]["points"]: return
        key = "p%d" % len(STATE["frame"]["points"])
        STATE["frame"]["arrays"][key] = to_np(points, np.float32).reshape(-1, 3)
        r = radii
        if r is not None and not np.isscalar(r): STATE["frame"]["arrays"][key + "r"] = to_np(r, np.float32).reshape(-1); r = "@" + key + "r"
        col = colors
        if col is not None and not isinstance(col, (tuple, list)):
            STATE["frame"]["arrays"][key + "c"] = to_np(col, np.float32); col = "@" + key + "c"
        STATE["frame"]["points"][name] = {"key": key, "radii": r if (r is None or isinstance(r, str)) else float(r), "color": col if not isinstance(col, (tuple, list)) else [float(v) for v in col]}

    def log_array(self, name, array): pass
    def log_scalar(self, name, value, *a, **k): pass
    def apply_forces(self, state): pass
    def close(self): pass
    def is_running(self): return not STATE["done"]

    def log_state(self, state):
        if not self._labels and self.model is not None:
            m = self.model; sb = m.shape_body.numpy(); bl = [str(x) for x in m.body_label]
            sl = [str(x) for x in m.shape_label] if getattr(m, "shape_label", None) is not None else None
            for b in self._shape_instances.values():
                self._labels[b.name] = [{"shape": int(s), "body": (bl[sb[s]] if sb[s] >= 0 else "world"), "shape_label": (sl[s] if sl else "")} for s in b.model_shapes]
        super().log_state(state)

    def get_frame(self, *a, **k):
        return wp.zeros((self.height, self.width, 3), dtype=wp.uint8)


def finish():
    if STATE["frame"] is not None:
        v = object.__new__(CaptureViewer); CaptureViewer._flush(v)
    with _open(os.path.join(OUT, "capture.json"), "w") as f:
        json.dump({"script": SCRIPT, "args": A.args, "fps": A.fps, "frames": STATE["k"], "redirected_writes": sorted(set(_redir_log))[:200]}, f, indent=1)
    print("[capture] wrote %d frames to %s (%d redirected writes)" % (STATE["k"], OUT, len(set(_redir_log))), flush=True)


import newton.viewer as nv
nv.ViewerGL = CaptureViewer
try:
    import newton._src.viewer.viewer_gl as vgl; vgl.ViewerGL = CaptureViewer
except Exception: pass

# robot bench on the CPU when asked
if A.cpu:
    import robot_scene
    _init = robot_scene.YamSharpaBench.__init__
    def _cpu_init(self, device="cpu", *a, **k):
        k.pop("device", None); _init(self, "cpu", *a, **k)
    robot_scene.YamSharpaBench.__init__ = _cpu_init

# GL read-back -> black image of the viewer size
import render_mesh
render_mesh.read_frame_gl = lambda viewer: np.zeros((getattr(viewer, "height", 720), getattr(viewer, "width", 1280), 3), np.uint8)
os.environ.setdefault("EGL_DEVICE", "0")

sys.argv = [SCRIPT] + A.args
try:
    runpy.run_path(SCRIPT, run_name="__main__")
except SystemExit:
    pass
finish()
