"""MuJoCo fingertip contact scene for button_press."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation.hand import CAM_NEAR, TABLE, apply, jdof, jq, pose, press_pose, press_targets, start
from tasks.tactile import finish


def button(name, title, subtitle):
    zt = 0.05
    world = TABLE + ('<body name="panel" pos="0.1 0 0"><geom type="box" size="0.03 0.03 0.02" pos="0 0 0.02" rgba="0.3 0.32 0.36 1"/>'
                     '<body name="key" pos="0 0 %g"><joint name="key" type="slide" axis="0 0 -1" range="0 0.0062" limited="true" damping="1.5" armature="0.05" solreflimit="0.004 1"/>'
                     '<geom name="obj_key" class="obj" type="box" size="0.011 0.011 0.005" rgba="0.9 0.55 0.15 1" mass="0.004"/></body></body>') % zt
    m, xml = tm.build(world=world, cam=CAM_NEAR); d = mujoco.MjData(m); hand = tm.Hand(m)
    q = pose(("index",)); R = press_pose(m, hand, "index", q); top = zt + 0.005; dof = jdof(m, "key")
    up = press_targets(m, hand, "index", q, R, [0.1, 0, top + 0.004])

    def dome(x):                                                      # a snap dome: resistance rises to 0.9 N at 3 mm, collapses to 0.3 N by 4.5 mm
        xm = x * 1e3
        return np.interp(xm, [0, 3.0, 4.5, 6.2], [0.1, 0.9, 0.3, 0.45])

    st = dict(z=up["z"], t_hold=None)

    def ctl(t):                                                       # press at 6 mm/s until the key has travelled 5.9 mm, hold 0.6 s, lift
        x = jq(m, d, "key"); dt = m.opt.timestep
        if st["t_hold"] is None:
            if t > 0.3: st["z"] -= 0.006 * dt
            if x >= 0.0059: st["t_hold"] = t
        elif t > st["t_hold"] + 0.6: st["z"] = min(st["z"] + 0.012 * dt, up["z"])
        T = dict(up); T["z"] = st["z"]; apply(hand, d, T)
        d.qfrc_applied[dof] = -dome(x)

    start(m, hand, d, up); rec = tm.Recorder(m, d, hand, rate=100)
    rec.run(5.0, ctl, extra=lambda d: jq(m, d, "key") * 1e3)
    return finish(name, title, subtitle, m, xml, rec, "Key Travel (mm)", tips=[1], fps=50)


SCENES = {
    "button_click": lambda: button("button_click", "Push Button With A Click", "The Index Presses A Key On A Snap Dome: The Resistance Builds, Collapses (The Click), Then The Key Bottoms Out"),
}
