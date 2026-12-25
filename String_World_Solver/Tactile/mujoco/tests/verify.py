#!/usr/bin/env python
"""Checks of the MuJoCo Tacmap sensor: where the pixels sit, a press test, the independent mj_ray path, negative controls.
  source env.sh; $PY -I tests/verify.py"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import os, sys, json
import numpy as np
import mujoco
from scipy.spatial import ConvexHull
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from String_World_Solver.Tactile.mujoco import tm
from String_World_Solver.Tactile.mujoco.tacmap import point_mesh_distance, deform_map

FAILED = []; REPORT = {}


def check(name, ok, detail=""):
    print("%s  %-64s %s" % ("PASS" if ok else "FAIL", name, detail), flush=True)
    if not ok: FAILED.append(name)


def registration():
    m, _ = tm.build(); d = mujoco.MjData(m); h = tm.Hand(m); rng = np.random.default_rng(1)
    for j in range(6, m.njnt):                                    # a bent, displaced hand, not the rest pose
        lo, hi = m.jnt_range[j]; d.qpos[m.jnt_qposadr[j]] = lo + rng.random() * 0.6 * (hi - lo)
    d.qpos[:6] = [0.05, -0.03, 0.1, 0.4, -0.7, 1.1]; mujoco.mj_forward(m, d)
    grp = np.zeros(6, np.uint8); grp[3] = 1; gid = np.zeros(1, np.int32)
    for i, f in enumerate(tm.FINGERS):
        g = h.pad[i]; mid = m.geom_dataid[g]; V = m.mesh_vert[m.mesh_vertadr[mid]: m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        W = V @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]; hull = ConvexHull(W)
        O, U = h.rays(d, i); sub = slice(None, None, 151); o = O[sub]; u = U[sub]
        dist = point_mesh_distance(o, W, hull.simplices)
        check("%s map lies on the collision hull of its pad" % f, np.median(dist) < 5e-5, "distance: median %.4f mm, 95%% %.3f mm, max %.3f mm (%d pixels sampled)" % (np.median(dist) * 1e3, np.percentile(dist, 95) * 1e3, dist.max() * 1e3, len(o)))
        own = []; first = []
        for k in range(0, len(o), 2):                                # MuJoCo ray-casts a mesh triangle by triangle: a sample is enough
            t = mujoco.mj_rayMesh(m, d, g, o[k] - 1e-3 * u[k], u[k]); own.append(abs(t - 1e-3) < 2e-5)
            mujoco.mj_ray(m, d, o[k] - 1e-3 * u[k], u[k], grp, 1, -1, gid); first.append(gid[0] == g)
        check("%s: MuJoCo's ray on the pad mesh from 1 mm outside lands on the pixel" % f, np.mean(own) > 0.97, "%.1f%% of sampled pixels at 1.000 +- 0.02 mm" % (100 * np.mean(own)))
        print("        (for %.1f%% of the pixels the pad is the first hand geom along that ray; the rest sit behind the rim of the fingertip shell)" % (100 * np.mean(first)))
        who = own
        REPORT["registration_" + f] = dict(median_mm=float(np.median(dist) * 1e3), p95_mm=float(np.percentile(dist, 95) * 1e3), mjray_ok=float(np.mean(who)))


def press(shape):
    """A probe on a slide joint pushed into the index pad along its normal with a commanded force; the hand's joints are locked
    by welding the index fingertip to the world, so the only compliance is the pad's contact."""
    m0, _ = tm.build(); d0 = mujoco.MjData(m0); mujoco.mj_forward(m0, d0); h0 = tm.Hand(m0)
    O, U = h0.rays(d0, 1); c = O[len(O) // 2]; P, N, valid = tm.load_sensor_map("4F")
    ctr = O[np.argmin(np.linalg.norm(O - O.mean(0), axis=1))]; nrm = -U[np.argmin(np.linalg.norm(O - O.mean(0), axis=1))]
    z = nrm; x = np.cross([0, 1, 0], z); x /= np.linalg.norm(x); y = np.cross(z, x)
    quat = np.zeros(4); mujoco.mju_mat2Quat(quat, np.stack([x, y, z], 1).ravel())
    R = 0.005 if shape == "sphere" else 0.002
    geom = '<geom name="obj_probe" class="obj" type="sphere" size="%g" pos="0 0 %g" rgba="0.9 0.5 0.1 1"/>' % (R, R + 0.002) if shape == "sphere" else \
           '<geom name="obj_probe" class="obj" type="cylinder" size="%g 0.006" pos="0 0 %g" quat="0.7071 0.7071 0 0" rgba="0.9 0.5 0.1 1"/>' % (R, R + 0.002)
    world = '<body name="probe" pos="%g %g %g" quat="%g %g %g %g"><joint name="probe" type="slide" axis="0 0 -1" damping="20"/><inertial pos="0 0 0" mass="0.05" diaginertia="1e-5 1e-5 1e-5"/>%s</body>' % (*ctr, *quat, geom)
    m, _ = tm.build(world=world, actuator='<motor name="push" joint="probe" gear="1" ctrlrange="0 50"/>', gravity="0 0 0",
                    extra='<equality><weld body1="right_index_DP" solref="0.002 1"/><weld body1="right_hand_C_MC" solref="0.002 1"/></equality>')
    d = mujoco.MjData(m); h = tm.Hand(m); aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "push"); rows = []
    for F in (0.1, 0.25, 0.5, 1, 1.5, 2):      # above about 2.5 N the 5 mm ball is through the pad and onto the shell behind it
        d.ctrl[aid] = F
        for _ in range(600): mujoco.mj_step(m, d)
        x = h.sense(d, 1); fr = h.forces(d)[1]; ray = tm.sense_mjray(m, d, h, 1, stride=5)
        full = np.zeros(len(h.maps[1][0])) if x is None else x
        rows.append((F, fr[0], full.max() * 1e3, fr[2] * 1e3, int((full > 0).sum()), np.abs(full[::5] - ray).max() * 1e3, ray.max() * 1e3, int(deform_map(full, h.maps[1][2]).max())))
    A = np.array(rows)
    print("   %s probe, radius %.0f mm:  commanded N | contact N | Tacmap peak mm | MuJoCo penetration mm | pixels | max |analytic - mj_ray| mm | image peak level" % (shape, R * 1e3))
    for r in rows: print("      %6.2f | %6.2f | %.4f | %.4f | %5d | %.5f | %d" % (r[0], r[1], r[2], r[3], r[4], r[5], r[7]))
    check("%s: contact force equals the commanded force" % shape, np.abs(A[:, 1] - A[:, 0]).max() < 0.02 * A[:, 0].max() + 0.02, "largest difference %.3f N" % np.abs(A[:, 1] - A[:, 0]).max())
    check("%s: Tacmap depth rises with force" % shape, np.all(np.diff(A[:, 2]) > 0), "%.3f mm at %.2f N to %.3f mm at %.0f N" % (A[0, 2], A[0, 0], A[-1, 2], A[-1, 0]))
    rel = np.abs(A[:, 2] - A[:, 3]); check("%s: Tacmap peak depth equals MuJoCo's contact penetration" % shape, rel.max() < 0.01, "largest difference %.4f mm (median %.4f) over depths %.3f..%.3f mm" % (rel.max(), np.median(rel), A[0, 3], A[-1, 3]))
    check("%s: closed-form rays equal MuJoCo's mj_ray (two-pass)" % shape, A[:, 5].max() < 1e-3, "largest difference %.5f mm on every 5th pixel" % A[:, 5].max())
    REPORT["press_" + shape] = [dict(force_N=float(r[1]), tacmap_mm=float(r[2]), mj_penetration_mm=float(r[3]), pixels=r[4], level=r[7]) for r in rows]
    # negative control at the last state: the other four pads have no contact and must read zero
    others = [h.sense(d, i) for i in (0, 2, 3, 4)]; fo = h.forces(d)[[0, 2, 3, 4]]
    check("%s: pads with no contact read zero" % shape, all(o is None for o in others) and fo[:, 3].sum() == 0)
    d.ctrl[aid] = 0; d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "probe")]] = -0.003; d.qvel[:] = 0; mujoco.mj_forward(m, d)
    check("%s: probe 1 mm clear of the pad reads zero" % shape, h.sense(d, 1) is None and h.forces(d)[1, 3] == 0)


if __name__ == "__main__":
    registration(); press("sphere"); press("cylinder")
    os.makedirs(os.path.join(_sw.OUT, "validation", "tactile_mujoco"), exist_ok=True)
    json.dump(REPORT, open(os.path.join(_sw.OUT, "validation", "tactile_mujoco", "verify.json"), "w"), indent=1)
    print("\n%d failed" % len(FAILED)); sys.exit(1 if FAILED else 0)
