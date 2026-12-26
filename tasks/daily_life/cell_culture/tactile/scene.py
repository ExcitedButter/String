"""MuJoCo fingertip contact scene for cell_culture."""
import mujoco
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation.hand import CAM_NEAR, OPEN, TABLE, apply, jdof, jq, press_pose, press_targets, start
from tasks.tactile import finish


def pipette(name, travel, title, subtitle):
    x1 = 0.010; k1 = 110.0; k2 = 900.0; zt = 0.16
    world = TABLE + ('<body name="pipette" pos="0.1 0 0"><geom type="cylinder" size="0.011 0.055" pos="0 0 0.085" rgba="0.92 0.92 0.95 1"/><geom type="cylinder" size="0.004 0.03" pos="0 0 0.03" rgba="0.92 0.92 0.95 1"/>'
                     '<geom type="cylinder" size="0.0015 0.012" pos="0 0 0.006" rgba="0.95 0.85 0.3 0.8" contype="0" conaffinity="0"/>'
                     '<body name="plunger" pos="0 0 %g"><joint name="plunger" type="slide" axis="0 0 -1" range="0 0.0145" limited="true" stiffness="%g" damping="3" armature="0.05" solreflimit="0.004 1"/>'
                     '<geom type="cylinder" size="0.003 0.012" pos="0 0 -0.012" rgba="0.6 0.6 0.65 1" contype="0" conaffinity="0" mass="0.002"/>'
                     '<geom name="obj_button" class="obj" type="cylinder" size="0.008 0.003" pos="0 0 0.003" rgba="0.2 0.45 0.85 1" mass="0.004"/></body></body>') % (zt, k1)
    m, xml = tm.build(world=world, cam=CAM_NEAR.replace("0.22", "0.26")); d = mujoco.MjData(m); hand = tm.Hand(m)
    q = dict(OPEN, index_MCP_FE=-0.15); R = press_pose(m, hand, "thumb", q); top = zt + 0.006; dof = jdof(m, "plunger")
    up = press_targets(m, hand, "thumb", q, R, [0.1, 0, top + 0.004])

    st = dict(z=up["z"], t_hold=None)

    def ctl(t):                                                       # press at 8 mm/s until the plunger has travelled `travel`, hold 0.8 s, lift
        x = jq(m, d, "plunger"); dt = m.opt.timestep
        if st["t_hold"] is None:
            if t > 0.3: st["z"] -= 0.008 * dt
            if x >= travel: st["t_hold"] = t
        elif t > st["t_hold"] + 0.8: st["z"] = min(st["z"] + 0.012 * dt, up["z"])
        T = dict(up); T["z"] = st["z"]; apply(hand, d, T)
        d.qfrc_applied[dof] = -k2 * max(x - x1, 0.0)                  # the second spring engages at the first stop

    start(m, hand, d, up); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(5.0, ctl, extra=lambda d: jq(m, d, "plunger") * 1e3)
    return finish(name, title, subtitle, m, xml, rec, "Plunger Travel (mm)", tips=[0])


SCENES = {
    "pipette_first_stop": lambda: pipette("pipette_first_stop", 0.0098, "Pipette, To The First Stop", "The Thumb Presses The Plunger Against Its Soft Spring And Stops Where The Resistance Is About To Jump"),
    "pipette_second_stop": lambda: pipette("pipette_second_stop", 0.0128, "Pipette, Past The First Stop", "The Same Press Carried On: At 10 mm A Stiff Second Spring Engages And The Force Climbs Steeply"),
}
