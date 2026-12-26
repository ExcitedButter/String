"""MuJoCo fingertip contact scene for rope."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation import pinch
from String_Agent.harness.manipulation.hand import OPEN, TABLE, apply, chain, lerp, minjerk, start
from tasks.tactile import finish


def rope(name, title, subtitle):
    seg = 0.01; n = 15; r = 0.0025; zt = 0.33
    bob = '<geom name="obj_bob" class="obj" type="sphere" size="0.009" rgba="0.85 0.3 0.25 1" mass="0.02"/>'
    world = TABLE + '<body name="ropetop" pos="0.1 0 %g"><freejoint name="rope"/><inertial pos="0 0 0" mass="0.003" diaginertia="1e-6 1e-6 1e-6"/>%s</body>' % (zt, chain("rope", n, seg, r, "0.85 0.8 0.6 1", 0.0015, bob))
    m, xml = tm.build(world=world, cam='pos="0.10 -0.38 0.27" xyaxes="1 0 0 0 0.2 0.98"', timestep=0.001,
                      extra='<equality><weld name="hang" body1="ropetop" solref="0.004 1"/></equality>'); d = mujoco.MjData(m); hand = tm.Hand(m)
    qo, c, ax, io = pinch.solve(m, hand, 0.022); qc, _, _, _ = pinch.solve(m, hand, 0.002, io["x"]); R0 = pinch.frame(c, ax); ctr = np.array([0.1, 0, zt - 0.018])
    eq = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "hang"); bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obj_bob")

    def ctl(t):
        grip = minjerk((t - 0.2) / 1.0); d.eq_active[eq] = 1 if t < 1.4 else 0                      # the rope hangs from a hook until the fingers have it
        amp = 0.012 * minjerk((t - 1.7) / 1.0) * (1 - minjerk((t - 5.0) / 0.8)); w = 2 * np.pi * 1.25
        apply(hand, d, pinch.targets(m, hand, lerp(dict(OPEN, **qo), dict(OPEN, **qc), grip), R0, ctr + [amp * np.cos(w * t), amp * np.sin(w * t), 0]))

    start(m, hand, d, pinch.targets(m, hand, dict(OPEN, **qo), R0, ctr)); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(6.0, ctl, extra=lambda d: float(np.hypot(d.geom_xpos[bid][0] - 0.1, d.geom_xpos[bid][1]) * 1e3))
    return finish(name, title, subtitle, m, xml, rec, "Bob Distance From The Axis (mm)", tips=[0, 1])


SCENES = {
    "rope_twirl": lambda: rope("rope_twirl", "Twirling A Rope", "A Weighted Rope Pinched At Its Top; The Hand Circles At 1.25 Hz And The Rope Swings Round"),
}
