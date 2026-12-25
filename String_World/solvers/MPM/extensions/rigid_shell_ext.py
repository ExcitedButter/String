"""Rigid shell colliders for the MPM grid: an open box (a container), a test
tube (a cylinder closed by a hemisphere at one end) and a cup (a cylinder
closed by a flat floor: a beaker, a flat-bottomed tube), each a wall of
finite thickness that can move and turn along a scripted pose; and a solid
capped cone (a pipette tip), which has no hollow.

The wall is a signed-distance field (negative inside the wall material)
evaluated at every grid node once per substep, and at every particle before
the transfer to the grid. Grid nodes within `margin` (1.5 cells) of a wall
face on either side lose the approaching normal component of their velocity
relative to the body (`slip`, the default, with Coulomb `friction` on that
contact; `sticky` nodes inside the wall and within `skin` of a face take the
body velocity instead); nodes deeper inside the wall than `skin` lose the
normal component both ways, since a node there cannot tell which side a
particle came from. Particles found inside the wall are pushed back to the
nearest face and lose their velocity into it (`shell_push_out`). The
approach-only constraint leaves fluid free to leave a wall, the push-out
keeps it from ever reaching the wall's middle (it would have to cross half
the thickness in one substep), so a two-cell wall is watertight without
holding anything against it. Earlier versions constrained the face nodes
both ways to stop leaks and held drops against the wall; with FLIP transfers,
which drive particles into walls harder than APIC, a quarter of a poured
tube clung to its lip.

Frames: the box's origin is the centre of its inner floor (the cavity is
|x| < hx, |y| < hy, z > 0, open above; the wall is `thickness` thick and the
inner height H); the tube's origin is the centre of its mouth, the axis +z
points out of the mouth, the cylinder of inner radius r runs from z = 0 down
to z = -L where a hemisphere of radius r closes it; the cup's origin is the
centre of its inner floor (the hollow is rho < r, z > 0, open above; the wall
is `thickness` thick, the floor too, and the rim is at z = H); the cone's
origin is the centre of its narrow end (radius r0 at z = 0, r1 at z = h,
solid between). `pose_fn(t)` returns
(center (3,), R (3, 3)) in domain units, R body -> world; the body velocity
is the central difference of the pose over one substep. The same signed
distances exist in numpy (`*_sdf_np`) for sampling the fluid inside a shell
(`ShellCollider.cavity_sdf`) and for meshing it (`ShellCollider.mesh`).

Extension of the pinned MPM/rigid_shell.py (sha256 d5d88ec4...b1aa), which
stays byte-for-byte for the original pour demo: this copy adds the cup and
cone kinds and the cup's held floor (`hold_floor`); box and tube are
unchanged. Review the delta with `diff -u ../rigid_shell.py rigid_shell_ext.py`.
"""
import numpy as np
import warp as wp

from warp_utils import MPMModelStruct, MPMStateStruct

KIND_BOX, KIND_TUBE, KIND_CUP, KIND_CONE = 0, 1, 2, 3
KINDS = {"box": KIND_BOX, "tube": KIND_TUBE, "cup": KIND_CUP, "cone": KIND_CONE}
N_DIMS = {"box": 3, "tube": 2, "cup": 2, "cone": 3}
MODES = {"sticky": 0, "slip": 1}


@wp.struct
class ShellParam:
    kind: int
    center: wp.vec3
    R: wp.mat33
    v: wp.vec3
    omega: wp.vec3
    dims: wp.vec3        # box: (hx, hy, H); tube: (r, L, 0); cup: (r, H, 0); cone: (r0, r1, h)
    thickness: float
    skin: float          # within this of a face (either side) nodes are one-sided; deeper inside, two-sided
    margin: float        # fluid-side band that stops approaching motion
    dx: float
    friction: float
    mode: int
    lo: wp.vec3          # world box around the wall: nodes outside skip the SDF
    hi: wp.vec3
    start_time: float
    end_time: float
    hold: float          # cup only: nodes over the floor and within this of it are two-sided (0: off)


@wp.func
def box_cavity_sdf(q: wp.vec3, hx: float, hy: float):
    return wp.max(wp.max(wp.abs(q[0]) - hx, wp.abs(q[1]) - hy), -q[2])


@wp.func
def box_solid_sdf(q: wp.vec3, hx: float, hy: float, H: float, t: float):
    outer = wp.max(wp.max(wp.abs(q[0]) - hx - t, wp.abs(q[1]) - hy - t),
                   wp.abs(q[2] - 0.5 * (H - t)) - 0.5 * (H + t))
    return wp.max(outer, -box_cavity_sdf(q, hx, hy))


@wp.func
def tube_cavity_sdf(q: wp.vec3, r: float, L: float):
    rho = wp.sqrt(q[0] * q[0] + q[1] * q[1])
    d_sph = wp.length(q - wp.vec3(0.0, 0.0, -L)) - r
    return wp.min(wp.max(rho - r, -L - q[2]), d_sph)


@wp.func
def tube_solid_sdf(q: wp.vec3, r: float, L: float, t: float):
    rho = wp.sqrt(q[0] * q[0] + q[1] * q[1])
    d_sph = wp.length(q - wp.vec3(0.0, 0.0, -L)) - r - t
    outer = wp.min(wp.max(rho - r - t, wp.abs(q[2] + 0.5 * L) - 0.5 * L), d_sph)
    return wp.max(outer, -tube_cavity_sdf(q, r, L))


@wp.func
def cup_cavity_sdf(q: wp.vec3, r: float):
    return wp.max(wp.sqrt(q[0] * q[0] + q[1] * q[1]) - r, -q[2])


@wp.func
def cup_solid_sdf(q: wp.vec3, r: float, H: float, t: float):
    rho = wp.sqrt(q[0] * q[0] + q[1] * q[1])
    outer = wp.max(rho - r - t, wp.abs(q[2] - 0.5 * (H - t)) - 0.5 * (H + t))
    return wp.max(outer, -cup_cavity_sdf(q, r))


@wp.func
def cone_solid_sdf(q: wp.vec3, r0: float, r1: float, h: float):
    # exact distance to a capped cone (radius r0 at z = 0, r1 at z = h)
    hh = 0.5 * h
    qx = wp.sqrt(q[0] * q[0] + q[1] * q[1])
    qy = q[2] - hh
    rc = r1
    if qy < 0.0:
        rc = r0
    cax = qx - wp.min(qx, rc)
    cay = wp.abs(qy) - hh
    k2x = r1 - r0
    k2y = 2.0 * hh
    s = wp.clamp(((r1 - qx) * k2x + (hh - qy) * k2y) / (k2x * k2x + k2y * k2y), 0.0, 1.0)
    cbx = qx - r1 + k2x * s
    cby = qy - hh + k2y * s
    sign = 1.0
    if cbx < 0.0 and cay < 0.0:
        sign = -1.0
    return sign * wp.sqrt(wp.min(cax * cax + cay * cay, cbx * cbx + cby * cby))


@wp.func
def shell_sdf(param: ShellParam, x: wp.vec3):
    q = wp.transpose(param.R) * (x - param.center)
    if param.kind == 0:
        return box_solid_sdf(q, param.dims[0], param.dims[1], param.dims[2], param.thickness)
    if param.kind == 2:
        return cup_solid_sdf(q, param.dims[0], param.dims[1], param.thickness)
    if param.kind == 3:
        return cone_solid_sdf(q, param.dims[0], param.dims[1], param.dims[2])
    return tube_solid_sdf(q, param.dims[0], param.dims[1], param.thickness)


@wp.kernel
def shell_collide(time: float, dt: float, state: MPMStateStruct,
                  model: MPMModelStruct, param: ShellParam):
    gx, gy, gz = wp.tid()
    if time < param.start_time or time >= param.end_time:
        return
    x = wp.vec3(float(gx), float(gy), float(gz)) * model.dx
    if (x[0] < param.lo[0] or x[1] < param.lo[1] or x[2] < param.lo[2]
            or x[0] > param.hi[0] or x[1] > param.hi[1] or x[2] > param.hi[2]):
        return
    d = shell_sdf(param, x)
    if d >= param.margin:
        return
    e = 0.25 * model.dx
    n = wp.vec3(
        shell_sdf(param, x + wp.vec3(e, 0.0, 0.0)) - shell_sdf(param, x - wp.vec3(e, 0.0, 0.0)),
        shell_sdf(param, x + wp.vec3(0.0, e, 0.0)) - shell_sdf(param, x - wp.vec3(0.0, e, 0.0)),
        shell_sdf(param, x + wp.vec3(0.0, 0.0, e)) - shell_sdf(param, x - wp.vec3(0.0, 0.0, e)))
    vb = param.v + wp.cross(param.omega, x - param.center)
    inside = d < param.skin            # in the wall or at a face
    deep = d < -param.skin             # inside the wall beyond the skin: two-sided
    if param.hold > 0.0 and param.kind == 2:
        # a cup's floor band holds the water both ways: the fluid may slide over the floor but not
        # leave it, as the air over a real pool keeps it down (with no air the sheet would hop off)
        qh = wp.transpose(param.R) * (x - param.center)
        if qh[2] < param.hold and wp.sqrt(qh[0] * qh[0] + qh[1] * qh[1]) < param.dims[0]:
            deep = True
    if inside and (param.mode == 0 or wp.length(n) < 1.0e-12):
        state.grid_v_out[gx, gy, gz] = vb
        return
    if wp.length(n) < 1.0e-12:
        return
    n = wp.normalize(n)
    vr = state.grid_v_out[gx, gy, gz] - vb
    vn = wp.dot(vr, n)
    if deep or vn < 0.0:
        vt = vr - n * vn
        if vn < 0.0 and param.friction > 0.0:
            lt = wp.length(vt)
            if lt > 1.0e-12:
                vt = vt * (wp.max(0.0, lt + param.friction * vn) / lt)
        state.grid_v_out[gx, gy, gz] = vb + vt


@wp.kernel
def shell_push_out(time: float, state: MPMStateStruct, param: ShellParam):
    """Before the transfer to the grid: a particle inside the wall goes back
    to the nearest face (a tenth of a cell outside it) and loses its velocity
    into the wall relative to the body."""
    p = wp.tid()
    if state.particle_selection[p] != 0:
        return
    if time < param.start_time or time >= param.end_time:
        return
    x = state.particle_x[p]
    if (x[0] < param.lo[0] or x[1] < param.lo[1] or x[2] < param.lo[2]
            or x[0] > param.hi[0] or x[1] > param.hi[1] or x[2] > param.hi[2]):
        return
    d = shell_sdf(param, x)
    if d >= 0.0:
        return
    e = 0.25 * param.dx
    n = wp.vec3(
        shell_sdf(param, x + wp.vec3(e, 0.0, 0.0)) - shell_sdf(param, x - wp.vec3(e, 0.0, 0.0)),
        shell_sdf(param, x + wp.vec3(0.0, e, 0.0)) - shell_sdf(param, x - wp.vec3(0.0, e, 0.0)),
        shell_sdf(param, x + wp.vec3(0.0, 0.0, e)) - shell_sdf(param, x - wp.vec3(0.0, 0.0, e)))
    if wp.length(n) < 1.0e-12:
        return
    n = wp.normalize(n)
    state.particle_x[p] = x + n * (0.1 * param.dx - d)
    vb = param.v + wp.cross(param.omega, x - param.center)
    vr = state.particle_v[p] - vb
    vn = wp.dot(vr, n)
    if vn < 0.0:
        state.particle_v[p] = vb + (vr - n * vn)


# ---- numpy twins (sampling, analysis, meshing) -------------------------------

def _pts(q):
    return np.asarray(q, dtype=np.float64).reshape(-1, 3)


def box_cavity_sdf_np(q, hx, hy):
    q = _pts(q)
    return np.maximum(np.maximum(np.abs(q[:, 0]) - hx, np.abs(q[:, 1]) - hy), -q[:, 2])


def box_solid_sdf_np(q, hx, hy, H, t):
    q = _pts(q)
    outer = np.maximum(np.maximum(np.abs(q[:, 0]) - hx - t, np.abs(q[:, 1]) - hy - t),
                       np.abs(q[:, 2] - 0.5 * (H - t)) - 0.5 * (H + t))
    return np.maximum(outer, -box_cavity_sdf_np(q, hx, hy))


def tube_cavity_sdf_np(q, r, L):
    q = _pts(q)
    rho = np.hypot(q[:, 0], q[:, 1])
    d_sph = np.linalg.norm(q - np.array([0.0, 0.0, -L]), axis=1) - r
    return np.minimum(np.maximum(rho - r, -L - q[:, 2]), d_sph)


def tube_solid_sdf_np(q, r, L, t):
    q = _pts(q)
    rho = np.hypot(q[:, 0], q[:, 1])
    d_sph = np.linalg.norm(q - np.array([0.0, 0.0, -L]), axis=1) - r - t
    outer = np.minimum(np.maximum(rho - r - t, np.abs(q[:, 2] + 0.5 * L) - 0.5 * L), d_sph)
    return np.maximum(outer, -tube_cavity_sdf_np(q, r, L))


def cup_cavity_sdf_np(q, r):
    q = _pts(q)
    return np.maximum(np.hypot(q[:, 0], q[:, 1]) - r, -q[:, 2])


def cup_solid_sdf_np(q, r, H, t):
    q = _pts(q)
    outer = np.maximum(np.hypot(q[:, 0], q[:, 1]) - r - t, np.abs(q[:, 2] - 0.5 * (H - t)) - 0.5 * (H + t))
    return np.maximum(outer, -cup_cavity_sdf_np(q, r))


def cone_solid_sdf_np(q, r0, r1, h):
    q = _pts(q)
    hh = 0.5 * h
    qx, qy = np.hypot(q[:, 0], q[:, 1]), q[:, 2] - hh
    cax = qx - np.minimum(qx, np.where(qy < 0.0, r0, r1))
    cay = np.abs(qy) - hh
    k2x, k2y = r1 - r0, 2.0 * hh
    s = np.clip(((r1 - qx) * k2x + (hh - qy) * k2y) / (k2x * k2x + k2y * k2y), 0.0, 1.0)
    cbx, cby = qx - r1 + k2x * s, qy - hh + k2y * s
    sign = np.where((cbx < 0.0) & (cay < 0.0), -1.0, 1.0)
    return sign * np.sqrt(np.minimum(cax * cax + cay * cay, cbx * cbx + cby * cby))


def cavity_sdf_np(kind, dims, q_local):
    """Signed distance to a shell's hollow by kind name ('box' / 'tube' /
    'cup'); a cone has none (+inf everywhere)."""
    if kind == "box":
        return box_cavity_sdf_np(q_local, dims[0], dims[1])
    if kind == "cup":
        return cup_cavity_sdf_np(q_local, dims[0])
    if kind == "cone":
        return np.full(len(_pts(q_local)), np.inf)
    return tube_cavity_sdf_np(q_local, dims[0], dims[1])


def solid_sdf_np(kind, dims, thickness, q_local):
    """Signed distance to a shell's wall material by kind name."""
    if kind == "box":
        return box_solid_sdf_np(q_local, dims[0], dims[1], dims[2], thickness)
    if kind == "cup":
        return cup_solid_sdf_np(q_local, dims[0], dims[1], thickness)
    if kind == "cone":
        return cone_solid_sdf_np(q_local, dims[0], dims[1], dims[2])
    return tube_solid_sdf_np(q_local, dims[0], dims[1], thickness)


def local_bounds(kind, dims, thickness):
    t = thickness
    if kind == "box":
        hx, hy, H = dims[0], dims[1], dims[2]
        return np.array([-hx - t, -hy - t, -t]), np.array([hx + t, hy + t, H])
    if kind == "cup":
        r, H = dims[0], dims[1]
        return np.array([-r - t, -r - t, -t]), np.array([r + t, r + t, H])
    if kind == "cone":
        rm = max(dims[0], dims[1])
        return np.array([-rm, -rm, 0.0]), np.array([rm, rm, dims[2]])
    r, L = dims[0], dims[1]
    return np.array([-r - t, -r - t, -L - r - t]), np.array([r + t, r + t, 0.0])


def shell_mesh(kind, dims, thickness, voxel):
    """Triangle mesh of a shell's wall in its body frame, by marching cubes
    of the wall's signed distance on a `voxel` grid: (verts (V, 3), faces (F, 3))."""
    from skimage.measure import marching_cubes
    lo, hi = local_bounds(kind, dims, thickness)
    pad = 2.0 * voxel
    lo, hi = lo - pad, hi + pad
    n = np.ceil((hi - lo) / voxel).astype(int) + 1
    ax = [lo[i] + voxel * np.arange(n[i]) for i in range(3)]
    g = np.stack(np.meshgrid(*ax, indexing="ij"), axis=-1).reshape(-1, 3)
    d = solid_sdf_np(kind, dims, thickness, g)
    verts, faces, _, _ = marching_cubes(d.reshape(tuple(n)), level=0.0, spacing=(voxel,) * 3)
    return verts + lo, faces


def rot_axis(axis, angle):
    """Rotation matrix turning by `angle` (rad) about `axis` (Rodrigues)."""
    a = np.asarray(axis, dtype=np.float64)
    a = a / np.linalg.norm(a)
    K = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


def smoothstep(s):
    s = float(np.clip(s, 0.0, 1.0))
    return s * s * (3.0 - 2.0 * s)


class ShellCollider:
    """One shell on the solver's grid.

    `kind` 'box' with dims (hx, hy, H), 'tube' with dims (r, L), 'cup' with
    dims (r, H) or 'cone' with dims (r0, r1, h) (frames in the module
    docstring); `thickness` the wall (unused by a cone); either a fixed `pose`
    (center, R) or a `pose_fn(t)`; `mode` 'slip' (default: nodes near a face
    stop approaching motion only) or 'sticky' (nodes inside the wall and
    within `skin` of a face take the body velocity); `skin` (default half a
    cell) also sets how deep inside the wall nodes turn two-sided; `margin`
    the band around a face that stops approaching motion (default 1.5
    cells); `friction` the Coulomb coefficient on approaching contact;
    `hold_floor` (cup only) makes the nodes over the floor within the margin
    two-sided, so fluid slides over the floor but does not lift off it.
    Particles inside the wall are pushed out every substep.
    """

    def __init__(self, solver, kind, dims, thickness, pose=None, pose_fn=None,
                 friction=0.0, mode="slip", skin=None, margin=None, hold_floor=False, device="cuda:0"):
        if kind not in KINDS:
            raise ValueError(f"unknown shell kind {kind!r}")
        if (pose is None) == (pose_fn is None):
            raise ValueError("give exactly one of pose or pose_fn")
        self.kind_name = kind
        self.kind = KINDS[kind]
        dims = tuple(float(d) for d in dims)
        if len(dims) != N_DIMS[kind]:
            raise ValueError(f"{kind} takes {N_DIMS[kind]} dims, got {dims}")
        self.dims = dims + (0.0,) * (3 - len(dims))
        self.thickness = float(thickness)
        self.dx = float(solver.mpm_model.dx)
        self.skin = float(0.5 * self.dx if skin is None else skin)
        self.margin = float(1.5 * self.dx if margin is None else margin)
        if self.margin < self.skin:
            raise ValueError("margin must be at least the skin")
        self.pose_fn = pose_fn
        self.device = device
        if mode not in ("slip", "sticky"):
            raise ValueError(f"mode is 'slip' or 'sticky', got {mode!r}")
        p = ShellParam()
        p.kind = self.kind
        p.dx = self.dx
        p.dims = wp.vec3(*self.dims)
        p.thickness = self.thickness
        p.skin = self.skin
        p.margin = self.margin
        p.friction = float(friction)
        p.mode = MODES[mode]
        if hold_floor and kind != "cup":
            raise ValueError("hold_floor is for a cup")
        p.hold = self.margin if hold_floor else 0.0
        p.start_time = 0.0
        p.end_time = 1.0e9
        self.param = p
        c, R = pose if pose is not None else pose_fn(0.0)
        self.set_pose(c, R)
        solver.collider_params.append(p)
        solver.grid_postprocess.append(shell_collide)
        solver.modify_bc.append(self._advance)
        solver.particle_velocity_modifier_params.append(p)
        solver.particle_velocity_modifiers.append(shell_push_out)

    # -- geometry ------------------------------------------------------------
    def local_bounds(self):
        return local_bounds(self.kind_name, self.dims, self.thickness)

    def to_local(self, x_world):
        return (_pts(x_world) - self.center) @ self.R

    def cavity_sdf(self, x_world):
        """Signed distance to the hollow (negative inside it), world points."""
        return cavity_sdf_np(self.kind_name, self.dims, self.to_local(x_world))

    def solid_sdf(self, x_world):
        """Signed distance to the wall material (negative inside the wall)."""
        return solid_sdf_np(self.kind_name, self.dims, self.thickness, self.to_local(x_world))

    def mesh(self, voxel):
        """Triangle mesh of the wall in the body frame: (verts (V, 3), faces (F, 3))."""
        return shell_mesh(self.kind_name, self.dims, self.thickness, voxel)

    def describe(self):
        return dict(kind=self.kind_name, dims=np.array(self.dims), thickness=self.thickness)

    # -- motion ----------------------------------------------------------------
    def set_pose(self, center, R, v=(0.0, 0.0, 0.0), omega=(0.0, 0.0, 0.0)):
        self.center = np.asarray(center, dtype=np.float64).reshape(3)
        self.R = np.asarray(R, dtype=np.float64).reshape(3, 3)
        lo, hi = self.local_bounds()
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                            for z in (lo[2], hi[2])])
        w = corners @ self.R.T + self.center
        pad = self.dx + self.margin
        p = self.param
        p.center = wp.vec3(*self.center)
        p.R = wp.mat33(*self.R.reshape(-1))
        p.v = wp.vec3(*np.asarray(v, dtype=np.float64))
        p.omega = wp.vec3(*np.asarray(omega, dtype=np.float64))
        p.lo = wp.vec3(*(w.min(axis=0) - pad))
        p.hi = wp.vec3(*(w.max(axis=0) + pad))

    def pose_at(self, t):
        if self.pose_fn is None:
            return self.center, self.R
        c, R = self.pose_fn(t)
        return np.asarray(c, dtype=np.float64), np.asarray(R, dtype=np.float64)

    def _advance(self, time, dt, param):
        """Called by the solver after each substep at `time`: set the pose the
        next substep (at time + dt) sees, with central-difference velocities."""
        if self.pose_fn is None:
            return
        t1 = time + dt
        c1, R1 = self.pose_at(t1)
        ca, Ra = self.pose_at(t1 - dt)
        cb, Rb = self.pose_at(t1 + dt)
        v = (cb - ca) / (2.0 * dt)
        dR = Rb @ Ra.T
        omega = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (4.0 * dt)
        self.set_pose(c1, R1, v, omega)
