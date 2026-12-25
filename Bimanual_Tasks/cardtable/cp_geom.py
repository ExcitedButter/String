"""Card pyramid geometry (cm in the rig frame: z up, robot bases at x = +-26.67, y = 0; the solver uses metres).

The house is ROTATED relative to the source (card_pyramid/): every A-frame's apex line runs along x, its two cards face -y / +y,
so each hand reaches a card's SIDE edge from the side (left hand: the left edge x = -W/2, fingers +x; right hand: the right edge,
fingers -x). 2-level house = two A-frames on the pedestal (frame 0 near the robot, frame 1 behind it), one cross card on their
apexes, one A-frame on the cross card. Card A of a frame = its near card (leans toward +y), card B = its far card.

A card's pose: origin = the middle of its FOOT edge (bottom short edge), axes u (up the card, along its length L), v (across, its
width W, along +x), n = u x v. A card mesh vertex (a, b) in [0, L] x [-W/2, W/2] sits at origin + a u + b v.
Grip: the grip frame (cp_robot) sits on the card at (a = HG, b = -W/2 + DIN) for the left hand, (HG, +W/2 - DIN) for the right."""
import math
import numpy as np

L, W = 8.89, 6.35                 # poker card: length, width (cm)
T_CARD, XI, D_HAT = 0.03, 0.005, 0.02   # card thickness for bending (cm), contact half-thickness, barrier distance (cm)
THETA = math.radians(20.0)       # lean of each frame card from the vertical
GAP_APEX = 0.0305                # initial mid-surface clearance at a contact (source: 3.05e-4 m)
GAP_PLANE = 0.0255               # initial clearance of a foot from its support (source)
OVERHANG = 2.65                  # card beyond the stand edge (cm)
DIN = 0.8                        # grip point in from the held edge (cm): the web between thumb and index stays clear of the edge
HG = 2.0                         # grip point up the card from its foot (cm) when standing
PAD_OFF = 0.012                  # index pad surface to the card mid-surface when gripped (xi + barrier rest), cm

# site: pedestal (narrow in x so the hands can dip beside it)
Z_PED = 12.0                     # pedestal top (cm)
YC = 30.0                        # house centre (cm, y)
PED = dict(x0=-8.5, x1=8.5, y0=YC - 0.5 * W - 0.2, y1=YC + 0.5 * W + 0.2)
# side stands: a card lies flat on each (length along y), its held edge sticking out OVERHANG toward its hand
Z_STAND = 10.0
X_STAND_CARD = 15.0              # |x| of a waiting card's centre (cm)


def frame_layout(levels=2):
    """Frames and cross cards of the house: dict name -> (centre y, base z, tilt about x of the base (rad)).
    Bottom frames at YC -+ pitch/2; the cross card on their apexes; the top frame on the cross card (source layout, rotated)."""
    s, c = math.sin(THETA), math.cos(THETA)
    foot_w = GAP_APEX + 2 * L * s
    over = (L - foot_w - 0.2) / 4.0
    pitch = L - 2 * over
    return dict(foot_w=foot_w, over=over, pitch=pitch, apex_h=L * c)


def card_frame(u, v):
    u = np.asarray(u, float); u /= np.linalg.norm(u); v = np.asarray(v, float); v /= np.linalg.norm(v); return np.stack([u, v, np.cross(u, v)], 1)


def frame_cards(xc, zb, yc=None, gap=GAP_APEX, gap_plane=GAP_PLANE):
    """The two cards of a symmetric A-frame centred at x = xc (apex line along y at y = yc) standing on a support at height zb (cm).
    Returns {'A': (origin, Rc), 'B': (origin, Rc)} with Rc = [u, v, n], v = +y for both; A (left card) leans toward +x, B toward
    -x; their top edges face each other `gap` apart (mid-surfaces). n_A = (-c, 0, s) (A's outer face), n_B = (-c, 0, -s) (B's inner face)."""
    yc = YC if yc is None else yc
    s, c = math.sin(THETA), math.cos(THETA)
    oA = np.array([xc - 0.5 * gap - L * s, yc, zb + gap_plane]); uA = np.array([s, 0.0, c])
    oB = np.array([xc + 0.5 * gap + L * s, yc, zb + gap_plane]); uB = np.array([-s, 0.0, c])
    return {"A": (oA, card_frame(uA, [0, 1, 0])), "B": (oB, card_frame(uB, [0, 1, 0]))}


def grip_on_card(side):
    """(a, b) of the grip point on the card (both hands: the near side edge b = -W/2, fingers +v)."""
    return np.array([HG, -0.5 * W + DIN]), np.array([0.0, 1.0, 0.0])


def grip_from_card(side, origin, Rc, face, beta=0.0):
    """Grip target (P cm, R) for a card at (origin, Rc). face = +1: the index pad on the card's +n side pressing toward -n;
    -1: on the -n side pressing toward +n. beta (rad): the fingers point into the card from the held edge, turned by beta toward
    +u (beta < 0: toward the foot). Returns P on the index pad surface, R = [finger, pad normal, finger x pad]."""
    (a, b), fdir = grip_on_card(side)
    u, v, n = Rc[:, 0], Rc[:, 1], Rc[:, 2]
    vin = Rc @ fdir
    fing = np.cos(beta) * vin + np.sin(beta) * u; pad = -face * n
    P = origin + a * u + b * v + face * PAD_OFF * n
    return P, np.stack([fing, pad, np.cross(fing, pad)], 1)


def card_from_grip(side, P, R, face, beta=0.0):
    """Inverse of grip_from_card: the card pose (origin, Rc) held by a grip at (P, R)."""
    fing, pad = R[:, 0], R[:, 1]
    n = -face * pad
    s = 1.0 if side == "left" else -1.0                          # vin = s * v
    # fing = cos b * s v + sin b * u, with u = v x n ... solve in the plane orthogonal to n
    # u = v x n  ->  write v = cos(t) e1 + sin(t) e2 in a basis of the plane
    e1 = fing - n * (fing @ n); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
    # fing = e1 = cos b s v + sin b (v x n); with v = cos t e1 + sin t e2: v x n = cos t (e1 x n) + sin t (e2 x n) = -cos t e2 + sin t e1
    best = None
    for t in np.linspace(-np.pi, np.pi, 3601):
        v = np.cos(t) * e1 + np.sin(t) * e2; u = np.cross(v, n); f = np.cos(beta) * s * v + np.sin(beta) * u
        er = np.linalg.norm(f - e1)
        if best is None or er < best[0]: best = (er, v, u)
    _, v, u = best
    Rc = np.stack([u, v, n], 1)
    (a, b), _ = grip_on_card(side)
    origin = P - a * u - b * v - face * PAD_OFF * n
    return origin, Rc


def card_vertices(origin, Rc, nu=15, nv=11):
    """Mesh of a card (nu along the length, nv across), cm; vertex index i * nv + j."""
    a = np.linspace(0, L, nu); b = np.linspace(-0.5 * W, 0.5 * W, nv)
    A, B = np.meshgrid(a, b, indexing="ij")
    return origin + np.outer(A.ravel(), Rc[:, 0]) + np.outer(B.ravel(), Rc[:, 1])


def card_faces(nu=15, nv=11):
    f = []
    for i in range(nu - 1):
        for j in range(nv - 1):
            a, b, c, d = i * nv + j, (i + 1) * nv + j, (i + 1) * nv + j + 1, i * nv + j + 1
            f += [(a, b, c), (a, c, d)] if (i + j) % 2 == 0 else [(a, b, d), (b, c, d)]
    return np.array(f)


def lying_card(side, y_center, z_top=None, x_abs=None):
    """A card lying on its side stand (face up = +z), length along y, its held edge toward its hand. Returns (origin, Rc) in the
    card convention (origin = middle of the foot edge). The foot is the end that becomes the bottom when the card stands:
    left-hand cards (A, rolled -110 deg about x) have their foot at +y; right-hand cards (B, rolled -70 deg) at +y as well."""
    z_top = Z_STAND if z_top is None else z_top; x_abs = X_STAND_CARD if x_abs is None else x_abs
    sx = -1.0 if side == "left" else 1.0
    zc = z_top + GAP_PLANE
    origin = np.array([sx * x_abs, y_center + 0.5 * L, zc])
    u = np.array([0.0, -1.0, 0.0])                                # from the foot (+y end) toward the top (-y end)
    v = np.array([1.0, 0.0, 0.0])
    return origin, card_frame(u, v)


def stand_box(side, y_center, z_top=None, x_abs=None, depth=None):
    """Stand under a lying card: the card's held edge sticks out OVERHANG beyond the stand's face toward the hand."""
    z_top = Z_STAND if z_top is None else z_top; x_abs = X_STAND_CARD if x_abs is None else x_abs
    sx = -1.0 if side == "left" else 1.0
    edge = sx * (x_abs + 0.5 * W)                                 # the held edge's x
    inner = edge - sx * OVERHANG                                  # stand face toward the hand
    outer = sx * (x_abs - 0.5 * W - 1.0)                          # beyond the other edge
    x0, x1 = sorted([inner, outer])
    return dict(x0=x0, x1=x1, y0=y_center - 0.5 * L - 0.5, y1=y_center + 0.5 * L + 0.5, z0=0.0, z1=z_top)


# ------------------------------------------------------------------ oriented boxes (static colliders): dict(c=centre cm, R=3x3 axes, h=half extents cm)
def obox(c, R, h): return dict(c=np.asarray(c, float), R=np.asarray(R, float), h=np.asarray(h, float))


def abox(x0, x1, y0, y1, z0, z1): return obox([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], np.eye(3), [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2])


def obox_mesh(b):
    s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    V = b["c"] + (s * b["h"]) @ b["R"].T
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    c = V.mean(0)
    for t in F:
        n = np.cross(V[t[1]] - V[t[0]], V[t[2]] - V[t[0]])
        if n @ (V[t].mean(0) - c) < 0: t[1], t[2] = t[2], t[1]
    return V, F


GRIP = dict(face={"left": -1, "right": 1}, beta={"left": math.radians(20.0), "right": math.radians(30.0)}, t={"left": math.radians(80.0), "right": math.radians(80.0)})


def lying_pose(side, grip_xy, z_top, t=None):
    """A card lying on a stand, its index face DOWN (left: face -1 -> n = +z; right: face +1 -> n = -z), rotated about z by t
    (v = (cos t, sin t, 0)), placed so that its grip point is at grip_xy (cm). Returns (origin, Rc)."""
    t = GRIP["t"][side] if t is None else t; face = GRIP["face"][side]
    n = np.array([0.0, 0, 1.0 if face < 0 else -1.0]); v = np.array([math.cos(t), math.sin(t), 0.0]); u = np.cross(v, n); Rc = np.stack([u, v, n], 1)
    P0, _ = grip_from_card(side, np.zeros(3), Rc, face, GRIP["beta"][side])
    o = np.array([grip_xy[0] - P0[0], grip_xy[1] - P0[1], z_top + GAP_PLANE])
    return o, Rc


def lying_stand(side, origin, Rc, z_top):
    """Stand under a lying card: in the card's (u, v) frame, the held edge sticks out OVERHANG beyond the stand's face."""
    sb = -1.0                                                     # held edge at b = -W/2 (both hands)
    b_face = sb * (0.5 * W - OVERHANG); b_far = -sb * (0.5 * W + 1.0)
    b0, b1 = sorted([b_face, b_far]); a0, a1 = -0.5, L + 0.5
    u, v = Rc[:, 0], Rc[:, 1]; ez = np.array([0.0, 0, 1])
    c = origin + 0.5 * (a0 + a1) * u + 0.5 * (b0 + b1) * v; c[2] = 0.5 * z_top
    return obox(c, np.stack([u, v, ez], 1), [0.5 * (a1 - a0), 0.5 * (b1 - b0), 0.5 * z_top])


def card_slab(origin, Rc, thick=0.1, side=+1, inset=0.0):
    """A thin static slab with the shape of a card (a stand-in partner): its face at the card's mid-surface + side * XI."""
    u, v, n = Rc[:, 0], Rc[:, 1], Rc[:, 2]
    c = origin + 0.5 * L * u + side * (XI - 0.5 * thick) * n        # its face at +XI on the `side` side, the slab extending back through the card
    return obox(c, Rc, [0.5 * L, 0.5 * W, 0.5 * thick])
