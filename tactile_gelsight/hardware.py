"""The handheld GelSight-type sensor as it is drawn (not simulated): a rough model after the device of the ACTS page
(https://acts-anon.github.io/): a sensor module with the gel at its tip, hung under a bar; a grip at one end of the bar; two
tracking balls on the bar; a small wrist camera on the bar that looks past the module at the contact.

Sensor frame = the gel pad's frame: origin at the apex of the gel face, z into the sensor (up when the face looks down), the grip
toward `a` (a unit vector in the x-y plane). Units m. parts(a) -> [(name, V, F, colour)], grip_box(a), camera(a)."""
import numpy as np
import trimesh

DARK, GREY, WHITE, RED, SILVER, BLACK, LENS = (0.10, 0.11, 0.12), (0.70, 0.71, 0.72), (0.93, 0.93, 0.92), (0.95, 0.10, 0.08), (0.80, 0.82, 0.85), (0.03, 0.03, 0.035), (0.02, 0.05, 0.12)
PAD_T = 0.003; GRIP0, GRIP1, GRIP_R, BAR_Z = 0.075, 0.195, 0.015, 0.047          # the grip: along the bar from 75 to 195 mm, 30 mm across; the bar's axis 47 mm above the gel face


def _frame(a):
    a = np.array([a[0], a[1], 0.0]); a /= np.linalg.norm(a); return np.stack([a, np.cross([0, 0, 1.0], a), [0, 0, 1.0]], 1)      # columns: along the bar, across, up


def _box(lo, hi, B=None):
    m = trimesh.creation.box(extents=np.subtract(hi, lo)); m.apply_translation((np.add(lo, hi)) / 2); V = np.asarray(m.vertices); return (V @ B.T if B is not None else V), np.asarray(m.faces)


def _cyl(p0, p1, r, B, r1=None, seg=24):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); ax = p1 - p0; L = np.linalg.norm(ax); ax /= L; u = np.cross(ax, [0, 0, 1.0]); u = u / np.linalg.norm(u) if np.linalg.norm(u) > 1e-6 else np.array([1.0, 0, 0]); v = np.cross(ax, u)
    th = np.linspace(0, 2 * np.pi, seg, endpoint=False); ring = lambda c, rr: c + rr * (np.cos(th)[:, None] * u + np.sin(th)[:, None] * v); V = np.vstack([ring(p0, r), ring(p1, r if r1 is None else r1), p0, p1]); F = []
    for i in range(seg):
        j = (i + 1) % seg; F += [[i, j, seg + j], [i, seg + j, seg + i], [2 * seg, j, i], [2 * seg + 1, seg + i, seg + j]]
    return V @ B.T, np.array(F)


def _ball(c, r, B):
    m = trimesh.creation.icosphere(subdivisions=2, radius=r); return (np.asarray(m.vertices) + c) @ B.T, np.asarray(m.faces)


def _merge(items):
    Vs, Fs, o = [], [], 0
    for V, F in items: Vs.append(V); Fs.append(F + o); o += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def parts(a, I=np.eye(3)):
    """The drawn parts in the sensor frame. The module is square to the pad; the bar, grip, balls and camera follow `a`."""
    B = _frame(a); z = PAD_T; P = {}
    P["black"] = _merge([_box([-0.0125, -0.0125, z], [0.0125, 0.0125, z + 0.004]),                                     # the gel's frame and window
                         _box([-0.012, -0.012, 0.035], [0.012, 0.012, BAR_Z - 0.004]),                                  # the mount under the bar
                         _box([-0.070, -0.008, BAR_Z - 0.004], [GRIP0 + 0.004, 0.008, BAR_Z + 0.004], B),               # the bar
                         _cyl([GRIP0, 0, BAR_Z], [GRIP0 + 0.012, 0, BAR_Z], 0.009, B, GRIP_R), _cyl([GRIP0 + 0.012, 0, BAR_Z], [GRIP1, 0, BAR_Z], GRIP_R, B), _cyl([GRIP1, 0, BAR_Z], [GRIP1 + 0.006, 0, BAR_Z], GRIP_R, B, 0.011),
                         _cyl([0, 0, BAR_Z], [0, 0, BAR_Z + 0.020], 0.002, B), _cyl([-0.063, 0, BAR_Z], [-0.063, 0, BAR_Z + 0.020], 0.002, B),     # the balls' stalks
                         _box([0.060, -0.011, 0.008], [0.074, 0.011, 0.028], B), _box([0.063, -0.004, 0.028], [0.071, 0.004, BAR_Z - 0.004], B),   # the wrist camera's body and its strut
                         _cyl([0.0, 0.012, 0.030], [0.066, 0.012, 0.036], 0.0017, B), _cyl([0.066, 0.012, 0.036], [GRIP1 + 0.03, 0.022, 0.040], 0.0017, B)])   # the cable
    P["grey"] = _merge([_box([-0.015, -0.015, z + 0.004], [0.015, 0.015, 0.035])])                                       # the module's housing
    P["white"] = _merge([_box([-0.0156, -0.0156, 0.019], [0.0156, 0.0156, 0.024])])
    P["red"] = _merge([_box([-0.011, s * 0.0152 - 0.0004, z + 0.0055], [0.011, s * 0.0152 + 0.0004, z + 0.0075]) for s in (-1, 1)] + [_box([s * 0.0152 - 0.0004, -0.011, z + 0.0055], [s * 0.0152 + 0.0004, 0.011, z + 0.0075]) for s in (-1, 1)])   # the LED ring shining through
    P["silver"] = _merge([_ball([0, 0, BAR_Z + 0.024], 0.007, B), _ball([-0.063, 0, BAR_Z + 0.024], 0.007, B)])
    P["lens"] = _merge([_cyl([0.060, 0, 0.017], [0.0585, 0, 0.0166], 0.0055, B)])
    col = dict(black=DARK, grey=GREY, white=WHITE, red=RED, silver=SILVER, lens=LENS)
    return [(k, V, F, col[k]) for k, (V, F) in P.items()]


def grip_box(a):
    """The grip as a box for the hand to wrap: centre, rotation (columns: along the bar, across, up), half sizes."""
    B = _frame(a); return B @ np.array([(GRIP0 + 0.012 + GRIP1) / 2, 0, BAR_Z]), B, np.array([(GRIP1 - GRIP0 - 0.012) / 2, GRIP_R, GRIP_R])


def camera(a):
    """The wrist camera: position and the point it looks at (sensor frame), field of view (deg)."""
    B = _frame(a); return B @ np.array([0.057, 0, 0.0165]), B @ np.array([-0.030, 0, -0.006]), 88.0
