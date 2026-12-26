"""MuJoCo fingertip contact scene for push_t."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation.hand import POKE, Script, TABLE, base_for, pose
from tasks.tactile import finish


def push_t(name, offset_y, title, subtitle):
    hz = 0.03
    # as in the usual Push-T, the block moves in the plane against viscous resistance (no stick-slip on the table)
    T = ('<body name="T" pos="0.06 0 %g"><joint name="Tx" type="slide" axis="1 0 0" damping="90"/><joint name="Ty" type="slide" axis="0 1 0" damping="90"/>'
         '<joint name="Tyaw" type="hinge" axis="0 0 1" pos="0.022 0 0" damping="0.12"/>'
         '<geom name="obj_T_bar" class="obj" type="box" size="0.0125 0.05 %g" pos="0 0 0" rgba="0.16 0.55 0.58 1" mass="0.10"/>'
         '<geom name="obj_T_stem" class="obj" type="box" size="0.0375 0.0125 %g" pos="0.05 0 0" rgba="0.16 0.55 0.58 1" mass="0.08"/></body>') % (hz + 0.0005, hz, hz)
    goal = '<geom type="box" size="0.0125 0.05 0.0003" pos="0.14 0 0.0003" rgba="0.3 0.75 0.4 0.5" contype="0" conaffinity="0"/><geom type="box" size="0.0375 0.0125 0.0003" pos="0.19 0 0.0003" rgba="0.3 0.75 0.4 0.5" contype="0" conaffinity="0"/>'
    m, xml = tm.build(world=TABLE + T + goal, cam='pos="0.10 -0.42 0.30" xyaxes="1 0 0 0 0.58 0.81"')
    d = mujoco.MjData(m); hand = tm.Hand(m, pad_friction=0.6); q = pose(("index",))
    p0, nrm = base_for(m, hand, "index", [0.06 - 0.0125 - 0.012, offset_y, hz + 0.012], POKE, q)
    keys = [(0.0, dict(q, x=p0[0], y=p0[1], z=p0[2], roll=POKE[0], pitch=POKE[1], yaw=POKE[2])), (0.4, dict(x=p0[0])), (3.4, dict(x=p0[0] + 0.012 + 0.08)), (4.0, dict(x=p0[0] + 0.012 + 0.08))]
    sc = Script(hand, d, keys); sc.start(m); rec = tm.Recorder(m, d, hand, rate=50)
    jadr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "Tyaw")]
    yaw = lambda d: float(np.degrees(d.qpos[jadr]))
    rec.run(4.0, sc, extra=yaw)
    return finish(name, title, subtitle, m, xml, rec, "T Rotation (deg)", tips=[1])


SCENES = {
    "push_t_centred": lambda: push_t("push_t_centred", 0.0, "Push-T, Centred Push", "The Index Pad Pushes The Middle Of The Bar: The T Slides Straight And The Contact Stays Centred"),
    "push_t_off_centre": lambda: push_t("push_t_off_centre", 0.034, "Push-T, Off-Centre Push", "The Same Push 34 mm Off The Middle: The T Turns And The Contact Moves Across The Pad"),
}
