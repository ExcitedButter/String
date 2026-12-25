"""The same press tests as String World's calib / probe_ball / probe_edge scenes, in MuJoCo, two ways:
  A  rigid pad, soft contact: the usual MuJoCo tactile setup. The pad is a rigid box on a vertical slide joint, held at each
     depth by a stiff position servo against a fixed indenter; force = the servo's force at rest. The contact's stiffness is the
     one free number: it is set so that the flat plate at 0.5 mm gives String World's force. The picture is the rigid-penetration
     depth map (ray cast onto the indenter, as TACTO / Taxim do) and MuJoCo's touch_grid pressure map.
  B  soft gel as a MuJoCo flex: String World's own pad tet mesh (gel.Pad, same size, dome and material) as a 3D flex with
     MuJoCo's elasticity (young, poisson), its back vertices pinned to a body that a stiff servo steps down onto the fixed indenter as the
     pad's back does in String World. Force = the sum of the contact forces; picture = how far each face vertex is pushed in. MuJoCo's default soft contact
     scales with the vertex mass (0.1 mg here) and gives almost no force, so the contact is given a direct stiffness (solref < 0).
     The mesh is coarser than String World's (0.75 mm cells instead of 0.3 mm) to keep MuJoCo's run time in minutes.
    mujoco_compare.py [plate ball edge] -> out/mujoco/<test>.npz (depth mm, force_A, force_B, height_A, height_B, pressure_A, timing)"""
import os, sys, time, numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{HERE}/.."); import gel   # noqa: E402
OUT = f"{HERE}/../out/mujoco"; os.makedirs(OUT, exist_ok=True)
SIZE, THICK, SAG = (0.018, 0.018), 0.003, 0.0005; E, NU, RHO = 1.5e5, 0.45, 1050.0; MU = 1.0
DEPTHS = np.arange(1, 9) * 1e-4; GAP = 1e-3                                    # 0.1 .. 0.8 mm; the pad starts 1 mm clear
TOP = 0.01                                                                      # indenter top (m), as in String World's tests


def indenter(kind):
    if kind == "plate": return f'<geom name="ind" type="box" size=".03 .03 {TOP / 2}" pos="0 0 {TOP / 2}" friction="{MU} .005 .0001"/>'
    if kind == "ball": return f'<geom name="ind" type="sphere" size=".004" pos="0 0 {TOP - 0.004}" friction="{MU} .005 .0001"/>'
    return f'<geom name="ind" type="box" size=".015 .03 {TOP / 2}" pos=".015 0 {TOP / 2}" friction="{MU} .005 .0001"/>'          # covers x >= 0: its edge crosses the pad


def face_grid(n=61):
    x = np.linspace(-SIZE[0] / 2, SIZE[0] / 2, n); y = np.linspace(-SIZE[1] / 2, SIZE[1] / 2, n); X, Y = np.meshgrid(x, y, indexing="ij")
    return X, Y, SAG * (X ** 2 + Y ** 2) / ((SIZE[0] ** 2 + SIZE[1] ** 2) / 4)       # the dome: corners this far back


# ------------------------------------------------------------------------------------------------- A: rigid pad, soft contact
def run_A(kind, K):
    m = 0.02; xml = f'''<mujoco><extension><plugin plugin="mujoco.sensor.touch_grid"/></extension>
<option timestep="0.0002" gravity="0 0 0" cone="elliptic" integrator="implicitfast"/>
<worldbody>{indenter(kind)}
<body name="pad" pos="0 0 {TOP + GAP + THICK / 2}"><joint name="z" type="slide" axis="0 0 1" damping="50"/>
 <geom name="padg" type="box" size="{SIZE[0] / 2} {SIZE[1] / 2} {THICK / 2}" mass="{m}" friction="{MU} .005 .0001" solref="{-K} -400" solimp="0.95 0.95 0.001"/>
 <site name="face" pos="0 0 {-THICK / 2 + 0.009}" zaxis="0 0 1"/></body></worldbody>
<actuator><position name="servo" joint="z" kp="1e7" kv="2000"/></actuator>
<sensor><plugin name="tg" plugin="mujoco.sensor.touch_grid" objtype="site" objname="face"><config key="size" value="40 40"/><config key="fov" value="90 90"/><config key="gamma" value="0"/><config key="nchannel" value="1"/></plugin></sensor>
</mujoco>'''
    M = mujoco.MjModel.from_xml_string(xml); D = mujoco.MjData(M); X, Y, dome = face_grid(); F, Hs, Ps, t0 = [], [], [], time.time()
    for d in DEPTHS:
        D.ctrl[0] = -(GAP + d)                                                  # the pad's face (flat, rigid) this far into the indenter's top
        for _ in range(int(0.25 / M.opt.timestep)): mujoco.mj_step(M, D)
        F.append(-D.actuator_force[0]); z_face = D.xpos[1][2] - THICK / 2; Hs.append(rigid_depth(M, D, X, Y, z_face + dome)); Ps.append(D.sensordata.reshape(40, 40).copy())
    return np.array(F), np.array(Hs), np.array(Ps), time.time() - t0


def rigid_depth(M, D, X, Y, z_face):
    """Penetration of the (rigid, flat) pad face into the indenter at each face point: TACTO-style depth map."""
    gid = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_GEOM, "ind"); pad_body = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "pad"); H = np.zeros(X.shape); n = np.array([0, 0, -1.0]); geomid = np.zeros(1, np.int32)
    for i in range(X.shape[0]):
        for j in range(X.shape[1]):
            p = np.array([X[i, j], Y[i, j], TOP + 0.02]); s = mujoco.mj_ray(M, D, p, n, None, 1, pad_body, geomid)
            if s >= 0 and geomid[0] == gid: H[i, j] = max(0.0, (p[2] - s) - (z_face[i, j] if np.ndim(z_face) else z_face))
    return H


# ------------------------------------------------------------------------------------------------- B: soft gel as a MuJoCo flex
def run_B(kind, cell=0.00075):
    pad = gel.Pad(size=SIZE, thick=THICK, cell=cell, sag=SAG); V, T = pad.V, pad.T
    pts = " ".join("%.7g %.7g %.7g" % tuple(v) for v in V); els = " ".join(" ".join(map(str, t)) for t in T); pins = " ".join(map(str, pad.back))
    mass = RHO * SIZE[0] * SIZE[1] * THICK; z0 = TOP + GAP
    xml = f'''<mujoco><option timestep="0.0001" gravity="0 0 0" cone="elliptic" integrator="discrete"/>
<worldbody>{indenter(kind)}
<body name="back" pos="0 0 {z0}"><joint name="z" type="slide" axis="0 0 1" damping="50"/><geom type="box" size=".009 .009 .0005" pos="0 0 {THICK + 0.0006}" mass="0.02" contype="0" conaffinity="0"/>
 <flexcomp name="gel" type="direct" dim="3" point="{pts}" element="{els}" mass="{mass}" radius="0.00005">
  <elasticity young="{E}" poisson="{NU}" damping="0.0005"/><edge equality="false" damping="0.0"/>
  <contact condim="3" friction="{MU} .005 .0001" selfcollide="none" solref="-1e9 -1e4"/>
  <pin id="{pins}"/></flexcomp></body></worldbody>
<actuator><position name="servo" joint="z" kp="1e7" kv="2000"/></actuator></mujoco>'''
    M = mujoco.MjModel.from_xml_string(xml); D = mujoco.MjData(M); mujoco.mj_forward(M, D)
    nv0 = M.flex_vertadr[0]; face = pad.face.ravel(); F, Hs, t0, steps = [], [], time.time(), 0; f6 = np.zeros(6)
    for d in DEPTHS:
        tgt = -(GAP + d); z_start = D.ctrl[0]; bid = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "back")
        n_ramp, n_hold = int(0.05 / M.opt.timestep), int(0.1 / M.opt.timestep)
        for k in range(n_ramp + n_hold):
            D.ctrl[0] = z_start + (tgt - z_start) * min(1.0, (k + 1) / n_ramp); mujoco.mj_step(M, D); steps += 1
        fz = 0.0
        for c in range(D.ncon): mujoco.mj_contactForce(M, D, c, f6); fz += abs(f6[0] * D.contact[c].frame[2])
        F.append(fz); X = D.flexvert_xpos[nv0:nv0 + M.flex_vertnum[0]] - D.xpos[bid]
        Hs.append((X[face, 2] - V[face, 2]).reshape(pad.face.shape))
        print(kind, "B depth %.1f mm force %.2f N contacts %d  (%.0f s)" % (d * 1e3, fz, D.ncon, time.time() - t0), flush=True)
    return np.array(F), np.array(Hs), time.time() - t0, steps, M.nflexvert, len(T)


def main(tests):
    K = None
    for kind in tests:
        if K is None:                                                           # A's one free number: the plate at 0.5 mm as in String World
            K0 = 1e6; f, *_ = run_A("plate", K0); K = K0 * 14.75 / f[4]; print("A: contact stiffness set to", K, "(plate 0.5 mm: %.2f N at K0)" % f[4], flush=True)
        fA, hA, pA, tA = run_A(kind, K); print(kind, "A forces", np.round(fA, 2), "(%.0f s)" % tA, flush=True)
        fB, hB, tB, steps, nvert, ntet = run_B(kind)
        np.savez_compressed(f"{OUT}/{kind}.npz", depth=DEPTHS * 1e3, force_A=fA, height_A=hA, pressure_A=pA, time_A=tA, K_A=K, force_B=fB, height_B=hB, time_B=tB, steps_B=steps, nvert_B=nvert, ntet_B=ntet)


if __name__ == "__main__": main(sys.argv[1:] or ["plate", "ball", "edge"])
