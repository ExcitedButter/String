"""Surface tension for the MPM water (mpm_utils.kirchoff_stress_water).

Water at the scale of the pour is held together by its surface: the capillary
length sqrt(gamma / (rho g)) is 2.7 mm, about two cells. The water model alone
has no surface energy, so a stream leaving a tube's lip stays a flat, holed
ribbon, the pool's surface stays crinkled at the grid scale, and nothing pulls
a sheet into a rope or a ligament into drops. This adds it.

The force is the continuum surface force (Brackbill, Kothe & Zemach 1992) in
the stress form of Lafaurie et al. (1994), the capillary stress

    T = gamma' (|g| I - g g^T / |g|),        g = grad c,

a tension gamma' |g| along the surface and none across it, whose divergence
is the CSF force gamma' kappa |g| n (for an interface of uniform profile). c is
the water's volume fraction on the grid: each node's mass after the transfer to
the grid over rho dx^3, at most 1 (a clump packed denser than water would
otherwise carry a surface of its own, and its tension would pack it tighter
still: the clumps the walls' push-out stacks up grew from 45 to 150 particles
per cell over a second of the pour). Each particle takes g from the grid as it takes grad v
(the quadratic B-spline's gradients), and T is scattered to the grid as the
pressure is, f_i = - sum_p V_p T_p grad w_ip: every particle's contributions
sum to zero over its nodes, so the force moves no momentum in total, and it is
the gradient of the discrete surface energy E = gamma' sum_p V_p |g_p|. The
grid velocity takes dt f_i / m_i before the colliders' constraints act.

Calibration. The particles fill only the water's half of the smeared
interface, so a flat surface's E per unit area is k gamma', with k from the
same transfers over a lattice-sampled slab (flat_energy_factor: 0.45 at
2 particles per cell along each axis, the bulk's sampling noise left out);
gamma' = gamma / k makes it gamma, and the Laplace pressure 2 gamma / R and
the oscillation of a drop follow (check_tension.py measures both).

Walls. The water's colour drops to 0 at a wall as it does at a free surface,
so the energy above counts the water against the glass as if it faced air:
the glass is one no water wets (a contact angle near 180 degrees), and the
surface's tension pulls the water's edge off it (the pool's surface sagged
2.6 mm toward the tube-sized cup's wall, the pool's edge drawing off the
glass). Giving the glass a colour of its own cannot repair that: the energy
is summed over the water only, so it can make the glass neutral at best. The
glass instead pulls the water: the work of adhesion (Dupre)
W = gamma (1 + cos theta) per area of glass the water covers, which with the
180 degrees the tension alone gives makes Young's gamma_sa - gamma_sl =
gamma cos theta. Each particle has the potential -(W / k_a) V psi(d) at
distance d from a wall: psi is 1 over the colliders' margin (1.5 cells,
where they hold the water) and falls as (1 - s)^2 over a further 1.5 cells,
and k_a = sum V psi per area of water at rest on the glass (0.7 cells,
measured; check_tension.py). The force, (W / k_a) V psi'(d) toward the glass,
goes onto the particle's nodes. At theta = 90 degrees the surface then meets
the glass flat, and at 30 degrees (water on clean glass) the meniscus holds
the gamma cos theta / (rho g) per length of glass that the force balance asks
(check_tension.py C2, C3).

Time step: explicit capillary waves need dt < sqrt(rho dx^3 / (2 pi gamma)),
about 2 ms at 1.25 mm cells, a hundred times the water's acoustic step.

Use: `SurfaceTension(solver, gamma, density, walls=[shell, ...], contact_angle)`
(one angle, or one per wall)
after the grid's final size is set and before the first step. It takes the
first slot of the solver's grid post-processing (before every collider), so
the colliders constrain the velocity it leaves.
"""
import math

import numpy as np
import warp as wp

from mpm_utils import compute_dweight
from rigid_shell_ext import ShellParam, shell_sdf
from warp_utils import MPMModelStruct, MPMStateStruct


ADHESION_K = 0.7     # k_a in cells: check_tension.py --only calibrate measures 0.69 (C2: flat at 90 degrees)


@wp.struct
class TensionParam:
    c: wp.array3d(dtype=float)       # the colour (volume fraction) per node
    f: wp.array3d(dtype=wp.vec3)     # the capillary force per node
    inv_rho_dx3: float


@wp.kernel
def tension_colour(time: float, dt: float, state: MPMStateStruct, model: MPMModelStruct, param: TensionParam):
    i, j, k = wp.tid()
    # capped at 1: water is never more than full. Uncapped, a clump of particles packed denser than
    # water (the pressure follows each particle's own volume, not their spacing, so nothing spreads
    # a clump the walls' push-out stacks up) would carry a surface of its own, and its tension would
    # pack it tighter still
    param.c[i, j, k] = wp.min(state.grid_m[i, j, k] * param.inv_rho_dx3, 1.0)


@wp.func
def adhesion_profile(d: float, a: float, w: float):
    """psi(d): 1 within `a` of the glass, (1 - s)^2 with s = (d - a) / w over the next `w`, 0 beyond."""
    if d <= a:
        return 1.0
    s = wp.min((d - a) / w, 1.0)
    return (1.0 - s) * (1.0 - s)


@wp.kernel
def tension_adhesion(state: MPMStateStruct, model: MPMModelStruct, f: wp.array3d(dtype=wp.vec3),
                     shell: ShellParam, strength: float, a: float, w: float, time: float):
    """The glass's pull on the water: each particle's potential -strength V psi(d) at distance d
    from the wall, as a force strength V psi'(d) grad d on its nodes (it acts only where psi falls,
    a < d < a + w)."""
    p = wp.tid()
    if state.particle_selection[p] != 0:
        return
    if time < shell.start_time or time >= shell.end_time:
        return
    x = state.particle_x[p]
    if (x[0] < shell.lo[0] or x[1] < shell.lo[1] or x[2] < shell.lo[2]
            or x[0] > shell.hi[0] or x[1] > shell.hi[1] or x[2] > shell.hi[2]):
        return
    d = shell_sdf(shell, x)
    if d <= a or d >= a + w:
        return
    e = 0.25 * model.dx
    n = wp.vec3(shell_sdf(shell, x + wp.vec3(e, 0.0, 0.0)) - shell_sdf(shell, x - wp.vec3(e, 0.0, 0.0)),
                shell_sdf(shell, x + wp.vec3(0.0, e, 0.0)) - shell_sdf(shell, x - wp.vec3(0.0, e, 0.0)),
                shell_sdf(shell, x + wp.vec3(0.0, 0.0, e)) - shell_sdf(shell, x - wp.vec3(0.0, 0.0, e)))
    if wp.length(n) < 1.0e-12:
        return
    n = wp.normalize(n)
    s = (d - a) / w
    V = state.particle_vol[p] * wp.determinant(state.particle_F[p])
    F = n * (strength * V * (-2.0 * (1.0 - s) / w))     # toward the glass
    grid_pos = x * model.inv_dx
    bx = wp.int(grid_pos[0] - 0.5)
    by = wp.int(grid_pos[1] - 0.5)
    bz = wp.int(grid_pos[2] - 0.5)
    fx = grid_pos - wp.vec3(wp.float(bx), wp.float(by), wp.float(bz))
    wa = wp.vec3(1.5) - fx
    wb = fx - wp.vec3(1.0)
    wc = fx - wp.vec3(0.5)
    wt = wp.matrix_from_cols(wp.cw_mul(wa, wa) * 0.5, wp.vec3(0.0) - wp.cw_mul(wb, wb) + wp.vec3(0.75),
                             wp.cw_mul(wc, wc) * 0.5)
    for i in range(3):
        for j in range(3):
            for k in range(3):
                wp.atomic_add(f, bx + i, by + j, bz + k, F * (wt[0, i] * wt[1, j] * wt[2, k]))


@wp.kernel
def tension_scatter(state: MPMStateStruct, model: MPMModelStruct, c: wp.array3d(dtype=float),
                    f: wp.array3d(dtype=wp.vec3), gamma: float):
    p = wp.tid()
    if state.particle_selection[p] != 0:
        return
    grid_pos = state.particle_x[p] * model.inv_dx
    bx = wp.int(grid_pos[0] - 0.5)
    by = wp.int(grid_pos[1] - 0.5)
    bz = wp.int(grid_pos[2] - 0.5)
    fx = grid_pos - wp.vec3(wp.float(bx), wp.float(by), wp.float(bz))
    wa = wp.vec3(1.5) - fx
    wb = fx - wp.vec3(1.0)
    wc = fx - wp.vec3(0.5)
    w = wp.matrix_from_cols(wp.cw_mul(wa, wa) * 0.5, wp.vec3(0.0) - wp.cw_mul(wb, wb) + wp.vec3(0.75),
                            wp.cw_mul(wc, wc) * 0.5)
    dw = wp.matrix_from_cols(fx - wp.vec3(1.5), -2.0 * (fx - wp.vec3(1.0)), fx - wp.vec3(0.5))
    g = wp.vec3(0.0)
    for i in range(3):
        for j in range(3):
            for k in range(3):
                g = g + c[bx + i, by + j, bz + k] * compute_dweight(model, w, dw, i, j, k)
    gl = wp.length(g)
    if gl < 1.0e-6 * model.inv_dx:
        return
    I33 = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    T = gamma * (gl * I33 - wp.outer(g, g) * (1.0 / gl))
    V = state.particle_vol[p] * wp.determinant(state.particle_F[p])
    for i in range(3):
        for j in range(3):
            for k in range(3):
                wp.atomic_add(f, bx + i, by + j, bz + k, -V * (T * compute_dweight(model, w, dw, i, j, k)))


@wp.kernel
def tension_apply(state: MPMStateStruct, f: wp.array3d(dtype=wp.vec3), dt: float):
    i, j, k = wp.tid()
    fi = f[i, j, k]
    m = state.grid_m[i, j, k]
    if m > 1.0e-15:
        state.grid_v_out[i, j, k] = state.grid_v_out[i, j, k] + fi * (dt / m)
    f[i, j, k] = wp.vec3(0.0)


def flat_energy_factor(per_cell=2, cells=16, depth=10, seed=0):
    """k: the discrete surface energy sum_p V_p |grad c_p| of a flat surface per unit area (with
    gamma' = 1), over a slab sampled as the runs sample their water (per_cell^3 particles per cell,
    one per lattice cell, jittered), with the solver's transfers (quadratic B-splines; the slab
    wraps around sideways). Both faces of the slab count, so the energy is divided by 2 A."""
    rng = np.random.default_rng(seed)
    s = 1.0 / per_cell                                   # dx = 1
    u = (np.arange(cells * per_cell) + 0.5) * s
    v = (np.arange(depth * per_cell) + 0.5) * s
    X = np.stack(np.meshgrid(u, u, v, indexing="ij"), -1).reshape(-1, 3)
    X += (rng.random(X.shape) - 0.5) * s
    X[:, 2] += 4.0                                       # room under the slab
    vp = s ** 3
    nz = depth + 9
    base = np.floor(X - 0.5).astype(int)
    fx = X - base
    w = [0.5 * (1.5 - fx) ** 2, 0.75 - (fx - 1.0) ** 2, 0.5 * (fx - 0.5) ** 2]
    dw = [fx - 1.5, -2.0 * (fx - 1.0), fx - 0.5]
    c = np.zeros((cells, cells, nz))
    nodes = []
    for i in range(3):
        for j in range(3):
            for k in range(3):
                ix, iy, iz = (base[:, 0] + i) % cells, (base[:, 1] + j) % cells, base[:, 2] + k
                wt = w[i][:, 0] * w[j][:, 1] * w[k][:, 2]
                gw = np.c_[dw[i][:, 0] * w[j][:, 1] * w[k][:, 2], w[i][:, 0] * dw[j][:, 1] * w[k][:, 2],
                           w[i][:, 0] * w[j][:, 1] * dw[k][:, 2]]
                np.add.at(c, (ix, iy, iz), wt * vp)       # volume / dx^3 = the volume fraction
                nodes.append((ix, iy, iz, gw))
    c = np.minimum(c, 1.0)                                # as tension_colour
    g = np.zeros_like(X)
    for ix, iy, iz, gw in nodes:
        g += c[ix, iy, iz][:, None] * gw
    gl = np.linalg.norm(g, axis=1)
    # the sampling's jitter leaves a little grid-scale gradient in the bulk too (|g| dx about 0.02,
    # whose stress is noise of a few pascals); the surface's energy is the excess over that level
    z = X[:, 2] - 4.0
    bulk = gl[(z > 3.0) & (z < depth - 3.0)].mean()
    return float(vp * (gl - bulk).sum() / (2.0 * cells * cells))


class SurfaceTension:
    """gamma (N/m) on the water of `solver`, density `density` (kg/m^3); `walls`: ShellColliders
    the water wets at `contact_angle` degrees (one for all, or one per wall; see the module's docstring)."""

    def __init__(self, solver, gamma, density, walls=(), contact_angle=30.0, per_cell=2, adhesion_k=None,
                 device="cuda:0"):
        m = solver.mpm_model
        self.solver = solver
        self.device = device
        self.shape = (int(m.grid_dim_x), int(m.grid_dim_y), int(m.grid_dim_z))
        self.dx = float(m.dx)
        self.gamma = float(gamma)
        self.k = flat_energy_factor(per_cell)
        self.gamma_eff = self.gamma / self.k
        self.walls = list(walls)
        angles = list(contact_angle) if hasattr(contact_angle, "__len__") else [contact_angle] * len(self.walls)
        if len(angles) != len(self.walls):
            raise ValueError("one contact angle per wall, or one for all")
        self.contact_angle = [float(t) for t in angles]
        # the glass's pull: the work of adhesion W = gamma (1 + cos theta) per area of glass the water
        # covers, through psi, flat over the colliders' margin (where the water is held) and falling
        # to 0 over a further 1.5 cells; k_a = sum V psi per wetted area of water at rest on the glass
        self.adh_a = [float(w_.margin) for w_ in self.walls]
        self.adh_w = 1.5 * self.dx
        self.adhesion_k = float(ADHESION_K if adhesion_k is None else adhesion_k) * self.dx
        self.work = [self.gamma * (1.0 + math.cos(math.radians(t))) for t in self.contact_angle]
        self.adhesion = [w_ / self.adhesion_k for w_ in self.work]
        p = TensionParam()
        p.c = wp.zeros(self.shape, dtype=float, device=device)
        p.f = wp.zeros(self.shape, dtype=wp.vec3, device=device)
        p.inv_rho_dx3 = 1.0 / (float(density) * self.dx ** 3)
        self.param = p
        # the first post-processing slot: the colour from this step's grid masses (the kernel), then
        # the walls' colour, the particles' capillary stress scattered to the nodes and the nodes'
        # velocity change (the callback), before any collider acts on the grid velocity
        solver.grid_postprocess.insert(0, tension_colour)
        solver.collider_params.insert(0, p)
        solver.modify_bc.insert(0, self._step)

    def describe(self):
        return dict(gamma=self.gamma, flat_energy_factor=self.k, gamma_eff=self.gamma_eff,
                    contact_angle_deg=self.contact_angle, work_of_adhesion=self.work,
                    adhesion_k_m=self.adhesion_k, adhesion_plateau_m=self.adh_a, adhesion_ramp_m=self.adh_w)

    def stored_adhesion(self, x):
        """sum over particles x (domain frame, (N, 3)) of V psi(d), per wall: for calibrating k_a."""
        from rigid_shell_ext import solid_sdf_np
        out = []
        for w_, a in zip(self.walls, self.adh_a):
            d = solid_sdf_np(w_.kind_name, w_.dims, w_.thickness, w_.to_local(x))
            s = np.clip((d - a) / self.adh_w, 0.0, 1.0)
            out.append(np.where(d <= a, 1.0, (1.0 - s) ** 2) * (d > 0))
        return out

    def _step(self, time, dt, param):
        s, m = self.solver.mpm_state, self.solver.mpm_model
        wp.launch(tension_scatter, dim=self.solver.n_particles,
                  inputs=[s, m, param.c, param.f, self.gamma_eff], device=self.device)
        for w_, a, adh in zip(self.walls, self.adh_a, self.adhesion):
            if adh > 0.0:
                wp.launch(tension_adhesion, dim=self.solver.n_particles,
                          inputs=[s, m, param.f, w_.param, adh, a, self.adh_w, time], device=self.device)
        wp.launch(tension_apply, dim=self.shape, inputs=[s, param.f, dt], device=self.device)
