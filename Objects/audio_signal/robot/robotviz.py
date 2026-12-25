"""The robot body for the audio scenes' renders: two YAM arms with Sharpa hands (the repo's asset/robot/yam_sharpa), posed by
inverse kinematics (the repo's tool/ik/yam_kin.py) to follow the scripted motion of each scene.

The robot is drawn, not simulated: it is not a collider in the solver, so the simulated objects and the sound do not change.
The rig's frame is centimetres with its rail plate on a table top at z = 0 and the arms reaching toward +y; a scene (metres)
is drawn in that frame: P_cm = (P_m - origin) * 100, with `origin` the point of the scene where the rig stands.

    rig = Rig(origin_m)                         # after CUDA_VISIBLE_DEVICES / EGL_DEVICE are set
    rig.palm("right", p_m, frac=0.5)            # palm centre at p_m, palm facing down, fingers curled by frac (0 open .. 1 fist)
    rig.apply(); viewer.log_state(rig.bench.state)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import sys
import numpy as np
FEM = (_sw.FEM); sys.path[:0] = [f"{FEM}/tool/render", f"{FEM}/tool/robot", f"{FEM}/tool/ik"]
from robot_scene import YamSharpaBench                                         # noqa: E402
from yam_kin import ArmKin, Point, Axis, Above, Posture                        # noqa: E402

BASE_X, RAIL = 0.2667, (0.455, 0.13, 0.0254)                                   # arm bases at x = +-BASE_X; rail plate half sizes x, y and its height (m)


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    F = np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]]); return V, F


class Rig:
    def __init__(self, origin_m, on_table=True):
        """on_table=False: the rig is on a stand, so the arm may reach below its own base in front of the stand."""
        self.on_table = on_table; self.O = np.asarray(origin_m, float); self.bench = YamSharpaBench(with_table=False)
        self.kin = {s: ArmKin(self.bench, s) for s in ("left", "right")}; self.ax = {s: k.hand_axes() for s, k in self.kin.items()}
        self.q = {}; self.err = {"left": [], "right": []}
        m = self.bench.model; col = m.shape_color.numpy(); lab = self.bench.body_labels                 # a plain palette instead of the loader's random colours
        for i, bdy in enumerate(m.shape_body.numpy()):
            n = lab[bdy].rsplit("/", 1)[-1] if bdy >= 0 else ""
            col[i] = ((0.16, 0.17, 0.19) if ("base" in n or "wrist_mount" in n or "flange" in n) else (0.20, 0.21, 0.23) if ("elastomer" in n or "fingertip" in n)
                      else (0.86, 0.87, 0.89) if "link" in n else (0.93, 0.92, 0.90))
        m.shape_color.assign(col)
        for s, k in self.kin.items():                                          # resting pose: hand hovering in front of its own base
            x = (-1 if s == "left" else 1) * BASE_X * 100; self.q[s] = k.home(); self.q[s] = self._solve(s, np.array([x * 1.75, 6.0, 9.0]), (0, 0, -1), (0, 1, 0), 0.25, multi=True)   # low and outboard, out of the cameras
        self.apply()

    def cm(self, P): return (np.asarray(P, float) - self.O) * 100.0

    def palm_local(self, side, standoff_cm=0.0): a = self.ax[side]; return a["fingers"] * 8.0 + a["palm"] * (2.5 + standoff_cm)

    def _solve(self, side, p_cm, palm_dir, fingers_dir, frac, multi=False, standoff_cm=0.0, w_fingers=2.0):
        k = self.kin[side]; a = self.ax[side]; q0 = np.array(self.q[side]); arm = k.arm
        q0[6:] = arm.finger_open_q + frac * (arm.finger_close_q - arm.finger_open_q)
        terms = [Point("hand_wrist", tuple(self.palm_local(side, standoff_cm)), tuple(p_cm), w=1.0), Axis("hand_wrist", tuple(a["palm"]), tuple(palm_dir), w=10.0),
                 ] + ([Above("link3", (0, 0, 0), (0, 0, 1), 6.0, w=1.0), Above("link4", (0, 0, 0), (0, 0, 1), 6.0, w=1.0)] if self.on_table else [])
        if fingers_dir is not None: terms.append(Axis("hand_wrist", tuple(a["fingers"]), tuple(fingers_dir), w=w_fingers))
        if multi: s = k.solve_multi(q0, k.ARM, terms, n_starts=16)[0]
        else: s = k.solve(q0, k.ARM, terms + [Posture(q0, w=0.03)])
        self.last = s; return s.q

    def start(self, side, p_m, palm_dir=(0, 0, -1), fingers_dir=None, frac=0.3, standoff_cm=0.0):
        """First pose of a motion: multi-start, and the fingers' direction that fits best if none is given."""
        cands = [fingers_dir] if fingers_dir is not None else [(0, 1, 0), (-0.7, 0.7, 0), (0.7, 0.7, 0), (-1, 0, 0), (1, 0, 0)]; best = None
        for fd in cands:
            q = self._solve(side, self.cm(p_m), palm_dir, fd, frac, multi=True, standoff_cm=standoff_cm); c = self.last.cost
            if best is None or c < best[0]: best = (c, q, fd, self.last)
        self.q[side] = best[1]; self.fd = getattr(self, "fd", {}); self.fd[side] = best[2]; self.err[side].append(best[3].pos_err); return best[3]

    def palm(self, side, p_m, palm_dir=(0, 0, -1), frac=0.3, standoff_cm=0.0, fingers_dir="keep"):
        """Next pose: continues from the previous one."""
        fd = self.fd[side] if isinstance(fingers_dir, str) else fingers_dir
        self.q[side] = self._solve(side, self.cm(p_m), palm_dir, fd, frac, standoff_cm=standoff_cm, w_fingers=0.5); self.err[side].append(self.last.pos_err); return self.last

    def apply(self):
        for s, k in self.kin.items(): self.bench.joint_q[k.q0: k.q0 + k.n_q] = self.q[s]
        self.bench._fk()

    def rail_mesh(self):
        """The plate the two bases stand on, in rig centimetres."""
        V, F = box([-RAIL[0] * 100, -RAIL[1] * 100, 0.0], [RAIL[0] * 100, RAIL[1] * 100, RAIL[2] * 100]); return V.astype(np.float32), F.astype(np.int32)

    def stand_mesh(self, floor_z_m, margin=0.03):
        """A stand under the rail plate down to the floor (for a rig that does not stand on a table), in rig centimetres."""
        V, F = box([-(RAIL[0] + margin) * 100, -(RAIL[1] + margin) * 100, (floor_z_m - self.O[2]) * 100], [(RAIL[0] + margin) * 100, (RAIL[1] + margin) * 100, 0.0])
        return V.astype(np.float32), F.astype(np.int32)

    def report(self):
        return {s: dict(frames=len(e), worst_palm_error_cm=round(float(max(e)), 3) if e else None) for s, e in self.err.items()}


class SceneView:
    """A coloured headless render of a scene given in metres, with or without the rig.
        sv = SceneView(960, 540, rig); im = sv.frame(t, (pos, target, fov), [(name, V_m, F, colour), ...])"""
    def __init__(self, W, H, rig=None, ss=2, shadow=6.0, ground=6.0, ground_z=0.0, bg=(0.04, 0.045, 0.055), ground_col=(0.20, 0.22, 0.25)):
        import warp as wp, newton
        from newton.viewer import ViewerGL
        from render_triview import look_at, read_frame_gl, disable_distance_fog
        self.wp = wp; self.look_at = look_at; self.read = read_frame_gl; self.rig = rig; self.W, self.H = W, H; self.SC = 100.0 if rig else 1.0; self.O = rig.O if rig else np.zeros(3)
        disable_distance_fog(); self.v = ViewerGL(width=W * ss, height=H * ss, headless=True); self.v.set_model(rig.bench.model if rig else newton.ModelBuilder().finalize()); r = self.v.renderer
        r.draw_sky = False; r.sky_upper = r.sky_lower = r.background_color = bg; r.draw_shadows = True; r.spotlight_enabled = False
        try: r.shadow_extents = shadow * self.SC
        except AttributeError: r._shadow_extents = shadow * self.SC
        gv, gf = box([-ground, -ground, ground_z - 0.1], [ground, ground, ground_z]); self.static = [("ground", self.X(gv), gf, ground_col)]
        if rig: self.v.begin_frame(0.0); self.v.log_state(rig.bench.state); self.v.end_frame(); rv, rf = rig.rail_mesh(); self.static.append(("rail", rv, rf, (0.45, 0.47, 0.50)))
        self._f = {}

    def X(self, P): return ((np.asarray(P, np.float64) - self.O) * self.SC).astype(np.float32)

    def add_static(self, name, V_drawing, F, col): self.static.append((name, V_drawing, F, col))

    def frame(self, t, cam, meshes):
        from PIL import Image
        wp = self.wp; pos, tgt, fov = cam; self.v.set_camera(*self.look_at(list(map(float, self.X(pos))), list(map(float, self.X(tgt))))); self.v.camera.fov = fov; self.v.begin_frame(t)
        if self.rig: self.v.log_state(self.rig.bench.state)
        for nm, V, F, col in self.static + [(n, self.X(V), F, c) for n, V, F, c in meshes]:
            if nm not in self._f: self._f[nm] = wp.array(np.ascontiguousarray(F, np.int32).flatten(), dtype=wp.int32)
            self.v.log_mesh("/" + nm, wp.array(np.ascontiguousarray(V, np.float32), dtype=wp.vec3), self._f[nm], color=tuple(col), roughness=0.6, backface_culling=False)
        self.v.end_frame(); return Image.fromarray(self.read(self.v)).resize((self.W, self.H), Image.LANCZOS)

    def close(self): self.v.close()
