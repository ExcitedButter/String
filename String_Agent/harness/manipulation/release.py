"""Inspect a released lace under external loads, in material order."""
import numpy as np

from String_World.harness.measurements.common import array, unit


def _runs(active):
    """Count contiguous runs, including a pulse at the start of a trace."""
    return int(np.count_nonzero(np.diff(np.r_[False, active].astype(int)) == 1))


def _outward(offset, force, active):
    # Project onto the support plane. A vertical lift supplies no evidence
    # about the direction of a pull in the plane.
    d = np.linalg.norm(offset, axis=-1)
    f = np.linalg.norm(force, axis=-1)
    resolved = active & (d > 0) & (f > 0)
    projection = np.einsum("ti,ti->t", offset, force)
    scale = d * f
    tolerance = 1e-12 * scale
    inward = resolved & (projection < -tolerance)
    outward = resolved & (projection > tolerance)
    unresolved = active & ~(inward | outward)
    return dict(outward_samples=int(outward.sum()),
                inward_frames=np.flatnonzero(inward).tolist(),
                unresolved_frames=np.flatnonzero(unresolved).tolist())


def lace_release(time_s, knot_m, ends_m, loop_marks_m, forces_N,
                 temporary_grips, support_normal, *, load_tolerance_N=0.0):
    """Audit the supplied trace from release, without certifying knot strength.

    Track both ends in material order even if they change sides. Report both
    the release direction and the changing direction relative to the knot.
    A support attached at a permanent eyelet is outside temporary_grips.
    """
    t = array(time_s, name="time_s")
    if t.ndim != 1 or len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError("Use at least two strictly increasing timestamps")
    if not np.isscalar(load_tolerance_N) or not np.isfinite(load_tolerance_N) or load_tolerance_N < 0:
        raise ValueError("Load tolerance must be finite and nonnegative")
    center = array(knot_m, (len(t), 3), "knot_m")
    shape = (len(t), 2, 3)
    ends = array(ends_m, shape, "ends_m")
    loops = array(loop_marks_m, shape, "loop_marks_m")
    force = array(forces_N, shape, "forces_N")
    grips = array(temporary_grips, (len(t),), "temporary_grips")
    if np.any(grips < 0) or np.any(grips != np.floor(grips)):
        raise ValueError("Temporary grip counts must be nonnegative integers")
    normal = unit(support_normal)

    def planar(x):
        projection = x - (x @ normal)[..., None] * normal
        tiny = np.linalg.norm(projection, axis=-1) <= 1e-12 * np.linalg.norm(x, axis=-1)
        return np.where(tiny[..., None], 0., projection)

    radial = planar(ends - center[:, None])
    lateral = planar(force)
    magnitude = np.linalg.norm(force, axis=-1)
    loaded = magnitude > load_tolerance_N
    active = loaded.any(axis=1)
    released = ~active & (grips == 0)
    # Only the uninterrupted free interval at the end counts as rest.
    start = int(np.flatnonzero(~released)[-1] + 1) if not released.all() else 0
    rest = None
    if start < len(t):
        drift = np.linalg.norm(center[start:] - center[start], axis=-1)
        motion = np.linalg.norm(loops[start:] - loops[start], axis=-1)
        rest = dict(first_frame=start, duration_s=float(t[-1] - t[start]),
                    max_center_drift_m=float(drift.max()),
                    max_loop_motion_m=motion.max(axis=0).tolist())

    sides = []
    for i in range(2):
        current = radial[:, i]
        base = np.broadcast_to(current[0], current.shape)
        sides.append(dict(material_side=i, peak_force_N=float(magnitude[:, i].max()),
                          loaded_samples=int(loaded[:, i].sum()), pulses=_runs(loaded[:, i]),
                          release_direction=_outward(base, lateral[:, i], loaded[:, i]),
                          instantaneous=_outward(current, lateral[:, i], loaded[:, i])))
    gap = np.linalg.norm(loops[:, 1] - loops[:, 0], axis=1)
    relative = loops - center[:, None]
    return dict(status="measured", sides=sides,
                active_grip_frames=np.flatnonzero(grips > 0).tolist(),
                loaded_grip_frames=np.flatnonzero(active & (grips > 0)).tolist(),
                net_knot_displacement_m=float(np.linalg.norm(center[-1] - center[0])),
                peak_knot_motion_m=float(np.linalg.norm(center - center[0], axis=1).max()),
                loop_separation_m=dict(initial=float(gap[0]), minimum=float(gap.min()),
                                       final=float(gap[-1]), minimum_frame=int(gap.argmin())),
                final_loop_motion_relative_to_knot_m=np.linalg.norm(
                    relative[-1] - relative[0], axis=1).tolist(),
                free_interval=rest,
                scope="Sampled positions, external loads and declared grips. "
                      "Check threading, contact thickness, free evolution and the solver separately.")
