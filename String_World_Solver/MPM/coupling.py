"""Robot->MPM one-way coupling: hand-link collider spheres as moving grid BCs.

The robot simulator (Newton) owns the hand's motion. Each control frame it
hands this module a set of collider spheres (world center + velocity + radius,
already in MPM domain units). Inside the MPM grid update, every grid node
within a sphere gets a rigid-contact velocity constraint against that sphere:
no interpenetration along the inward normal plus Coulomb friction on the
tangent (`sticky=1` instead pins the node to the sphere velocity outright).
Between control frames the spheres advance with their own velocity every MPM
substep, so the boundary stays consistent with the robot motion at MPM dt.
"""

from __future__ import annotations

import numpy as np
import warp as wp

from mpm_utils import MPMStateStruct, MPMModelStruct  # noqa: F401 (kernel signature)


@wp.struct
class HandSpheresParam:
    n: int
    centers: wp.array(dtype=wp.vec3)
    velocities: wp.array(dtype=wp.vec3)
    radii: wp.array(dtype=float)
    # per-sphere engagement: 1 = sticky (pad glued to pinched material),
    # 0 = one-sided rigid contact + Coulomb friction
    sticky_flags: wp.array(dtype=wp.int32)
    friction: float
    sticky: int
    # world-space thickness of the engaged glue capture skin. Constant in
    # meters, NOT in grid cells: refining the grid must not thin the glued
    # shell, or a grip that holds at 128^3 slips at 256^3.
    glue_skin: float
    # unused fields kept for parity with Dirichlet_collider-style params
    start_time: float
    end_time: float


@wp.kernel
def _advance_spheres(param: HandSpheresParam, dt: float):
    i = wp.tid()
    if i < param.n:
        param.centers[i] = param.centers[i] + param.velocities[i] * dt


@wp.func
def _constrain_node_by_sphere(
    grid_v_out: wp.array(dtype=wp.vec3, ndim=3),
    gx: int, gy: int, gz: int,
    node: wp.vec3, has_mass: bool, dx: float,
    center: wp.vec3, vel: wp.vec3, r: float, sticky_flag: int,
    friction: float, glue_skin: float,
):
    """One sphere acting on one grid node (the contact model of
    docs/bread_tear/CONTACT_BC.md). Shared by the flat and the grouped
    collider kernels so the two cannot drift apart. Returns 1 when the
    node is within the sphere's reach (engaged), else 0."""
    d = node - center
    # sub-cell fingertips need padding so a sweeping tip cannot pass
    # between nodes; full-size pads act exactly at their surface
    pad = wp.max(0.0, 0.75 * dx - r)
    r_out = r + pad
    dist2 = wp.dot(d, d)
    # mass-carrying nodes are constrained anywhere inside the sphere
    # (penetrating material must be handled); massless nodes participate
    # only in a one-cell skin at the surface -- they are the "wall" the
    # g2p stencil interpolates from. Deep massless nodes are skipped:
    # pinning them is what previously read as adhesion at a distance.
    r_in = wp.max(r - dx, 0.0)
    # engaged glue reaches a fixed world distance past the surface:
    # engagement is only set once contact is established, and without
    # the capture skin g2p averaging dilutes the glued layer until the
    # pad slips free
    if sticky_flag == 1:
        r_out = r + wp.max(glue_skin, 0.5 * dx)
    active = dist2 < r_out * r_out and (has_mass or dist2 >= r_in * r_in)
    if active:
        if sticky_flag == 1:
            # engagement is gated at the driver level (pinch detected);
            # one-sidedness below keeps a disengaged hand inert, this
            # branch is the deliberate glue
            grid_v_out[gx, gy, gz] = vel
        else:
            nrm = d
            ln = wp.length(nrm)
            if ln > 1e-9:
                nrm = nrm / ln
            else:
                nrm = wp.vec3(0.0, 0.0, 1.0)
            v = grid_v_out[gx, gy, gz]
            vrel = v - vel
            vn = wp.dot(vrel, nrm)
            if vn < 0.0:  # node moving into the sphere
                vt = vrel - vn * nrm
                vt_len = wp.length(vt)
                if vt_len > 1e-9:
                    vt = wp.max(0.0, vt_len + friction * vn) * (vt / vt_len)
                else:
                    vt = wp.vec3(0.0, 0.0, 0.0)
                grid_v_out[gx, gy, gz] = vel + vt
        return 1
    return 0


PUSH_TAU = wp.constant(1.0 / 15.0)   # s: material inside a shell is returned to its surface over ~2 control frames


@wp.func
def _push_out(
    grid_v_out: wp.array(dtype=wp.vec3, ndim=3),
    gx: int, gy: int, gz: int, depth: float, nrm: wp.vec3, vel: wp.vec3, dx: float,
):
    """Penetration recovery. The projection above only stops material from
    moving INTO a shell; material already inside (a hand rotating into snow
    pressed against the table by the other hand, measured: ~2400 particles
    per hand after the cupped pick's turn) was pinned to the shell's
    velocity and carried away as a grab. A mass node deeper than a quarter
    cell inside its shallowest shell gets at least the outward normal
    velocity that returns it to the surface in PUSH_TAU; nodes at the
    surface (the resting contact) are untouched."""
    band = 0.25 * dx
    if depth > band:
        push = (depth - band) / PUSH_TAU
        v = grid_v_out[gx, gy, gz]
        vn = wp.dot(v - vel, nrm)
        if vn < push:
            grid_v_out[gx, gy, gz] = v + (push - vn) * nrm


@wp.kernel
def _hand_spheres_collide(
    time: float,
    dt: float,
    state: MPMStateStruct,
    model: MPMModelStruct,
    param: HandSpheresParam,
):
    grid_x, grid_y, grid_z = wp.tid()
    has_mass = state.grid_m[grid_x, grid_y, grid_z] > 0.0
    node = wp.vec3(
        float(grid_x) * model.dx,
        float(grid_y) * model.dx,
        float(grid_z) * model.dx,
    )
    best_d = float(-1.0)
    best_n = wp.vec3(0.0, 0.0, 1.0)
    best_v = wp.vec3(0.0)
    for i in range(param.n):
        _constrain_node_by_sphere(
            state.grid_v_out, grid_x, grid_y, grid_z, node, has_mass, model.dx,
            param.centers[i], param.velocities[i], param.radii[i],
            param.sticky_flags[i], param.friction, param.glue_skin)
        if has_mass and param.sticky_flags[i] == 0:
            dd = node - param.centers[i]
            ln = wp.length(dd)
            depth = param.radii[i] + wp.max(0.0, 0.75 * model.dx - param.radii[i]) - ln
            if depth > 0.0 and (best_d < 0.0 or depth < best_d):
                best_d = depth
                best_n = dd / wp.max(ln, 1.0e-9)
                best_v = param.velocities[i]
    if best_d > 0.0:
        _push_out(state.grid_v_out, grid_x, grid_y, grid_z, best_d, best_n, best_v, model.dx)


@wp.struct
class GroupedSpheresParam:
    """Spheres in groups (one group per hand) with a world AABB per group,
    so a node only visits the spheres of hands it is actually near. A
    mesh-derived hand boundary (hand_boundary.py) has hundreds of spheres
    per hand; without culling every grid node would test all of them every
    substep."""
    n: int
    n_groups: int
    centers: wp.array(dtype=wp.vec3)
    velocities: wp.array(dtype=wp.vec3)
    radii: wp.array(dtype=float)
    sticky_flags: wp.array(dtype=wp.int32)
    frictions: wp.array(dtype=float)       # per-sphere Coulomb coefficient
    group_start: wp.array(dtype=wp.int32)  # n_groups + 1 offsets
    group_lo: wp.array(dtype=wp.vec3)      # AABB, already padded
    group_hi: wp.array(dtype=wp.vec3)
    # coarse level: a box per hand over a range of groups
    n_hands: int
    hand_start: wp.array(dtype=wp.int32)   # n_hands + 1 group offsets
    hand_lo: wp.array(dtype=wp.vec3)
    hand_hi: wp.array(dtype=wp.vec3)
    friction: float
    sticky: int
    glue_skin: float
    start_time: float
    end_time: float


@wp.kernel
def _advance_grouped_spheres(param: GroupedSpheresParam, dt: float):
    i = wp.tid()
    if i < param.n:
        param.centers[i] = param.centers[i] + param.velocities[i] * dt
    if i < param.n_groups:
        g = i
        param.group_lo[g] = param.group_lo[g] + param.velocities[param.group_start[g]] * dt
        param.group_hi[g] = param.group_hi[g] + param.velocities[param.group_start[g]] * dt
    if i < param.n_hands:
        h = i
        s0 = param.group_start[param.hand_start[h]]
        param.hand_lo[h] = param.hand_lo[h] + param.velocities[s0] * dt
        param.hand_hi[h] = param.hand_hi[h] + param.velocities[s0] * dt


@wp.kernel
def _grouped_spheres_collide(
    time: float,
    dt: float,
    state: MPMStateStruct,
    model: MPMModelStruct,
    param: GroupedSpheresParam,
):
    grid_x, grid_y, grid_z = wp.tid()
    node = wp.vec3(
        float(grid_x) * model.dx,
        float(grid_y) * model.dx,
        float(grid_z) * model.dx,
    )
    has_mass = state.grid_m[grid_x, grid_y, grid_z] > 0.0
    for h in range(param.n_hands):
        hlo = param.hand_lo[h]
        hhi = param.hand_hi[h]
        if (node[0] < hlo[0] or node[0] > hhi[0] or node[1] < hlo[1]
                or node[1] > hhi[1] or node[2] < hlo[2] or node[2] > hhi[2]):
            continue
        # the shallowest shell this node sits in (see _push_out)
        best_d = float(-1.0)
        best_n = wp.vec3(0.0, 0.0, 1.0)
        best_v = wp.vec3(0.0)
        for g in range(param.hand_start[h], param.hand_start[h + 1]):
            lo = param.group_lo[g]
            hi = param.group_hi[g]
            if (node[0] < lo[0] or node[0] > hi[0] or node[1] < lo[1]
                    or node[1] > hi[1] or node[2] < lo[2] or node[2] > hi[2]):
                continue
            for i in range(param.group_start[g], param.group_start[g + 1]):
                _constrain_node_by_sphere(
                    state.grid_v_out, grid_x, grid_y, grid_z, node, has_mass,
                    model.dx, param.centers[i], param.velocities[i],
                    param.radii[i], param.sticky_flags[i], param.frictions[i],
                    param.glue_skin)
                if has_mass and param.sticky_flags[i] == 0:
                    dd = node - param.centers[i]
                    ln = wp.length(dd)
                    depth = param.radii[i] + wp.max(0.0, 0.75 * model.dx - param.radii[i]) - ln
                    if depth > 0.0 and (best_d < 0.0 or depth < best_d):
                        best_d = depth
                        best_n = dd / wp.max(ln, 1.0e-9)
                        best_v = param.velocities[i]
        if best_d > 0.0:
            _push_out(state.grid_v_out, grid_x, grid_y, grid_z, best_d, best_n, best_v, model.dx)


class HandColliderBC:
    """Owns the sphere buffers and their registration in an MPM solver."""

    def __init__(self, solver, max_spheres: int, friction: float = 0.8,
                 sticky: bool = False, device: str = "cuda:0"):
        self.device = device
        self.max_spheres = max_spheres
        self.param = HandSpheresParam()
        self.param.n = 0
        self.param.friction = friction
        self.param.sticky = 1 if sticky else 0
        self.param.start_time = 0.0
        self.param.end_time = 1.0e9
        # one cell at the 128^3 reference resolution, in world units. A
        # half-cell shell holds soft plastic loaves but is MARGINAL for a
        # stiff elastic one (paper-parameter bread): the grip then flips
        # between holding and slipping on dt rounding alone.
        self.param.glue_skin = 1.0 / 128.0
        self.param.centers = wp.zeros(max_spheres, dtype=wp.vec3, device=device)
        self.param.velocities = wp.zeros(max_spheres, dtype=wp.vec3, device=device)
        self.param.radii = wp.zeros(max_spheres, dtype=float, device=device)
        self.param.sticky_flags = wp.zeros(max_spheres, dtype=wp.int32, device=device)

        solver.collider_params.append(self.param)
        solver.grid_postprocess.append(_hand_spheres_collide)
        solver.modify_bc.append(self._advance)

    def _advance(self, time, dt, param):
        if self.param.n > 0:
            wp.launch(_advance_spheres, dim=self.max_spheres,
                      inputs=[self.param, dt], device=self.device)

    def update(self, centers: np.ndarray, velocities: np.ndarray, radii: np.ndarray,
               sticky_mask: np.ndarray | None = None):
        """Set this control frame's spheres (MPM domain units).

        `sticky_mask` (bool, per sphere) marks pads whose adhesion is
        *engaged* this frame — see docs/bread_tear/CONTACT_BC.md. When omitted
        in sticky mode every sphere is engaged (legacy behavior); pass an
        explicit mask to gate stickiness on actual pinch contact."""
        n = len(centers)
        assert n <= self.max_spheres, f"{n} spheres > preallocated {self.max_spheres}"
        buf_c = np.zeros((self.max_spheres, 3), dtype=np.float32)
        buf_v = np.zeros((self.max_spheres, 3), dtype=np.float32)
        buf_r = np.zeros(self.max_spheres, dtype=np.float32)
        buf_s = np.zeros(self.max_spheres, dtype=np.int32)
        buf_c[:n] = centers
        buf_v[:n] = velocities
        buf_r[:n] = radii
        if sticky_mask is not None:
            buf_s[:n] = np.asarray(sticky_mask, dtype=np.int32)
        elif self.param.sticky == 1:
            buf_s[:n] = 1
        self.param.centers.assign(buf_c)
        self.param.velocities.assign(buf_v)
        self.param.radii.assign(buf_r)
        self.param.sticky_flags.assign(buf_s)
        self.param.n = n


class GroupedColliderBC:
    """Like HandColliderBC, for sphere sets organised two levels deep: hands
    (coarse world AABB) made of groups (one per link, fine AABB). A grid
    node skips a hand it is not near, then a link it is not near, and only
    tests the spheres of the links around it. `update` takes a list of
    hands, each a list of (centers, velocities, radii[, sticky_mask]) in
    MPM domain units. Boxes are padded by the largest radius, the glue
    skin, one cell, and the velocity spread over a control frame, and
    advance with their first sphere's velocity between control frames.
    A group may carry a fifth element, per-sphere friction coefficients
    (e.g. rubber pads vs. a smooth back); otherwise `friction` applies."""

    def __init__(self, solver, max_spheres: int, max_groups: int = 64,
                 max_hands: int = 2, friction: float = 0.8,
                 sticky: bool = False, device: str = "cuda:0"):
        self.device = device
        self.max_spheres = max_spheres
        self.max_groups = max_groups
        self.max_hands = max_hands
        self.dx = solver.mpm_model.dx
        self.param = GroupedSpheresParam()
        self.param.n = 0
        self.param.n_groups = 0
        self.param.n_hands = 0
        self.param.friction = friction
        self.param.sticky = 1 if sticky else 0
        self.param.glue_skin = 1.0 / 128.0
        self.param.start_time = 0.0
        self.param.end_time = 1.0e9
        self.param.centers = wp.zeros(max_spheres, dtype=wp.vec3, device=device)
        self.param.velocities = wp.zeros(max_spheres, dtype=wp.vec3, device=device)
        self.param.radii = wp.zeros(max_spheres, dtype=float, device=device)
        self.param.sticky_flags = wp.zeros(max_spheres, dtype=wp.int32, device=device)
        self.param.frictions = wp.array(np.full(max_spheres, friction, dtype=np.float32), device=device)
        self.param.group_start = wp.zeros(max_groups + 1, dtype=wp.int32, device=device)
        self.param.group_lo = wp.zeros(max_groups, dtype=wp.vec3, device=device)
        self.param.group_hi = wp.zeros(max_groups, dtype=wp.vec3, device=device)
        self.param.hand_start = wp.zeros(max_hands + 1, dtype=wp.int32, device=device)
        self.param.hand_lo = wp.zeros(max_hands, dtype=wp.vec3, device=device)
        self.param.hand_hi = wp.zeros(max_hands, dtype=wp.vec3, device=device)
        solver.collider_params.append(self.param)
        solver.grid_postprocess.append(_grouped_spheres_collide)
        solver.modify_bc.append(self._advance)

    def _advance(self, time, dt, param):
        if self.param.n > 0:
            wp.launch(_advance_grouped_spheres,
                      dim=max(self.max_spheres, self.max_groups, self.max_hands),
                      inputs=[self.param, dt], device=self.device)

    def update(self, hands, frame_dt=1.0 / 30.0):
        n_total = sum(len(g[0]) for hand in hands for g in hand)
        n_groups = sum(len(hand) for hand in hands)
        assert n_total <= self.max_spheres, \
            f"{n_total} spheres > preallocated {self.max_spheres}"
        assert n_groups <= self.max_groups and len(hands) <= self.max_hands
        buf_c = np.zeros((self.max_spheres, 3), dtype=np.float32)
        buf_v = np.zeros((self.max_spheres, 3), dtype=np.float32)
        buf_r = np.zeros(self.max_spheres, dtype=np.float32)
        buf_s = np.zeros(self.max_spheres, dtype=np.int32)
        buf_f = np.full(self.max_spheres, self.param.friction, dtype=np.float32)
        gstart = np.zeros(self.max_groups + 1, dtype=np.int32)
        glo = np.zeros((self.max_groups, 3), dtype=np.float32)
        ghi = np.zeros((self.max_groups, 3), dtype=np.float32)
        hstart = np.zeros(self.max_hands + 1, dtype=np.int32)
        hlo = np.zeros((self.max_hands, 3), dtype=np.float32)
        hhi = np.zeros((self.max_hands, 3), dtype=np.float32)
        base = max(self.param.glue_skin, 0.5 * self.dx) + self.dx + 0.75 * self.dx
        k = g = 0
        for h, hand in enumerate(hands):
            hstart[h] = g
            hand_lo = np.full(3, np.inf); hand_hi = np.full(3, -np.inf)
            v_first = None
            for grp in hand:
                c, v, r = (np.asarray(grp[0], dtype=np.float64),
                           np.asarray(grp[1], dtype=np.float64),
                           np.asarray(grp[2], dtype=np.float64))
                n = len(c)
                if n == 0:
                    continue
                buf_c[k:k + n] = c
                buf_v[k:k + n] = v
                buf_r[k:k + n] = r
                if len(grp) > 3 and grp[3] is not None:
                    buf_s[k:k + n] = np.asarray(grp[3], dtype=np.int32)
                elif self.param.sticky == 1:
                    buf_s[k:k + n] = 1
                if len(grp) > 4 and grp[4] is not None:
                    buf_f[k:k + n] = np.asarray(grp[4], dtype=np.float32)
                # the box rides on its first sphere; pad by how far the
                # others can drift from it over a control frame
                pad = r.max() + base + float(np.linalg.norm(v - v[0], axis=1).max()) * frame_dt
                glo[g] = c.min(axis=0) - pad
                ghi[g] = c.max(axis=0) + pad
                if v_first is None:
                    v_first = v[0]
                drift = float(np.linalg.norm(v - v_first, axis=1).max()) * frame_dt
                hand_lo = np.minimum(hand_lo, c.min(axis=0) - r.max() - base - drift)
                hand_hi = np.maximum(hand_hi, c.max(axis=0) + r.max() + base + drift)
                gstart[g + 1] = k + n
                k += n
                g += 1
            hstart[h + 1] = g
            if np.isfinite(hand_lo).all():
                hlo[h] = hand_lo; hhi[h] = hand_hi
        for gg in range(g, self.max_groups):
            gstart[gg + 1] = k
        for hh in range(len(hands), self.max_hands):
            hstart[hh + 1] = g
        self.param.centers.assign(buf_c)
        self.param.velocities.assign(buf_v)
        self.param.radii.assign(buf_r)
        self.param.sticky_flags.assign(buf_s)
        self.param.frictions.assign(buf_f)
        self.param.group_start.assign(gstart)
        self.param.group_lo.assign(glo)
        self.param.group_hi.assign(ghi)
        self.param.hand_start.assign(hstart)
        self.param.hand_lo.assign(hlo)
        self.param.hand_hi.assign(hhi)
        self.param.n = k
        self.param.n_groups = g
        self.param.n_hands = len(hands)


class RigToMPM:
    """rig frame (meters, tabletop z=0)  ->  MPM domain [0, grid_lim]^3."""

    def __init__(self, workspace_center_xy, table_z_mpm=0.10, scale=1.0):
        self.scale = float(scale)
        cx, cy = workspace_center_xy
        self.offset = np.array(
            [0.5 - cx * self.scale, 0.5 - cy * self.scale, table_z_mpm],
            dtype=np.float64,
        )

    def points(self, p_rig: np.ndarray) -> np.ndarray:
        return p_rig * self.scale + self.offset

    def vectors(self, v_rig: np.ndarray) -> np.ndarray:
        return v_rig * self.scale

    def lengths(self, l_rig) -> np.ndarray:
        return np.asarray(l_rig) * self.scale


@wp.struct
class FrictionPlaneParam:
    point: wp.vec3
    normal: wp.vec3
    friction: float
    start_time: float
    end_time: float


@wp.kernel
def _friction_plane(time: float, dt: float, state: MPMStateStruct,
                    model: MPMModelStruct, param: FrictionPlaneParam):
    """One-sided Coulomb contact with a plane: grid nodes at or below it
    keep whatever moves away from the plane, lose the inward normal
    velocity, and have their tangential velocity reduced by friction x the
    removed normal part (the hand spheres' contact model, on a plane).
    `MPM_Simulator_WARP.add_surface_collider` writes a zero velocity in its
    slip and friction branches, i.e. it is a sticky table; material packed
    on it cannot be lifted off."""
    gx, gy, gz = wp.tid()
    if time >= param.start_time and time < param.end_time:
        node = wp.vec3(float(gx) * model.dx, float(gy) * model.dx, float(gz) * model.dx)
        if wp.dot(node - param.point, param.normal) < 0.0:
            v = state.grid_v_out[gx, gy, gz]
            vn = wp.dot(v, param.normal)
            if vn < 0.0:
                vt = v - vn * param.normal
                vt_len = wp.length(vt)
                if vt_len > 1e-9:
                    vt = wp.max(0.0, vt_len + param.friction * vn) * (vt / vt_len)
                else:
                    vt = wp.vec3(0.0, 0.0, 0.0)
                state.grid_v_out[gx, gy, gz] = vt


def install_friction_plane(solver, point, normal, friction=0.6):
    """A table that material can slide on and lift off (see _friction_plane)."""
    n = np.asarray(normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    param = FrictionPlaneParam()
    param.point = wp.vec3(*[float(c) for c in point])
    param.normal = wp.vec3(*[float(c) for c in n])
    param.friction = float(friction)
    param.start_time = 0.0
    param.end_time = 1.0e9
    solver.collider_params.append(param)
    solver.grid_postprocess.append(_friction_plane)
    solver.modify_bc.append(None)


@wp.struct
class DomainGuardParam:
    lo: float
    hi: float
    start_time: float
    end_time: float


@wp.kernel
def _domain_guard(time: float, state: MPMStateStruct, param: DomainGuardParam):
    p = wp.tid()
    x = state.particle_x[p]
    cx = wp.clamp(x[0], param.lo, param.hi)
    cy = wp.clamp(x[1], param.lo, param.hi)
    cz = wp.clamp(x[2], param.lo, param.hi)
    if cx != x[0] or cy != x[1] or cz != x[2]:
        state.particle_x[p] = wp.vec3(cx, cy, cz)
        state.particle_v[p] = wp.vec3(0.0, 0.0, 0.0)


def install_domain_guard(solver, margin_cells=3):
    """Keep particles inside the MPM grid: escaping particles (e.g. slung by a
    fast boundary sphere) otherwise index out of the grid arrays in p2g and
    crash the CUDA context with an illegal memory access."""
    param = DomainGuardParam()
    param.lo = margin_cells * solver.mpm_model.dx
    param.hi = solver.mpm_model.grid_lim - margin_cells * solver.mpm_model.dx
    param.start_time = 0.0
    param.end_time = 1.0e9
    solver.particle_velocity_modifier_params.append(param)
    solver.particle_velocity_modifiers.append(_domain_guard)
