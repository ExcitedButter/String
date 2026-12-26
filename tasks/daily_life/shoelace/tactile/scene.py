"""MuJoCo fingertip contact scene for shoelace."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation import pinch
from String_Agent.harness.manipulation.hand import OPEN, TABLE, apply, chain, jq, lerp, minjerk, start
from tasks.tactile import finish


def lace(name, title, subtitle):
    """A lace coming up out of an eyelet; the fingers take its free end from above and pull up against a spring behind the eyelet
    (the shoe closing). Tying the knot itself is beyond a scripted two-finger pinch and is not attempted."""
    zt = 0.24; seg = 0.01; n = 15; r = 0.0025; ze = zt - n * seg
    world = TABLE + ('<geom type="box" size="0.03 0.05 %g" pos="0.1 0 %g" rgba="0.35 0.3 0.28 1"/><geom type="cylinder" size="0.006 0.0015" pos="0.1 0 %g" rgba="0.8 0.7 0.3 1" contype="0" conaffinity="0"/>'
                     '<body name="anchor" pos="0.1 0 %g"><joint name="anchor" type="slide" axis="0 0 1" stiffness="110" damping="4" range="-0.002 0.05" limited="true"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-6 1e-6 1e-6"/></body>'
                     '<body name="lacetop" pos="0.1 0 %g"><freejoint name="lace"/><inertial pos="0 0 0" mass="0.003" diaginertia="1e-6 1e-6 1e-6"/>%s</body>') % (
        (ze - 0.004) / 2, (ze - 0.004) / 2, ze - 0.003, ze, zt, chain("lace", n, seg, r, "0.95 0.95 0.9 1", 0.0015))
    m, xml = tm.build(world=world, cam='pos="0.10 -0.36 0.24" xyaxes="1 0 0 0 0.3 0.954"', timestep=0.001,
                      extra='<equality><weld name="hang" body1="lacetop" solref="0.004 1"/><connect name="eyelet" body1="lace%d" body2="anchor" anchor="0 0 %g" solref="0.004 1"/></equality>' % (n - 1, -seg))
    d = mujoco.MjData(m); hand = tm.Hand(m)
    qo, c, ax, io = pinch.solve(m, hand, 0.022); qc, _, _, _ = pinch.solve(m, hand, 0.002, io["x"]); R0 = pinch.frame(c, ax); ctr = np.array([0.1, 0, zt - 0.018])
    eq = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "hang")

    def ctl(t):
        grip = minjerk((t - 0.2) / 1.0); d.eq_active[eq] = 1 if t < 1.4 else 0               # the free end is held up until the fingers have it
        pull = minjerk((t - 1.7) / 2.0) - minjerk((t - 4.3) / 0.6)
        apply(hand, d, pinch.targets(m, hand, lerp(dict(OPEN, **qo), dict(OPEN, **qc), grip), R0, ctr + [0, 0, 0.02 * pull]))

    start(m, hand, d, pinch.targets(m, hand, dict(OPEN, **qo), R0, ctr)); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(5.0, ctl, extra=lambda d: jq(m, d, "anchor") * 110.0)
    return finish(name, title, subtitle, m, xml, rec, "Lace Tension At The Eyelet (N)", tips=[0, 1])


SCENES = {
    "lace_pull": lambda: lace("lace_pull", "Pulling A Shoelace Tight", "Thumb And Index Take The Free End Of A Lace And Pull It Up Against The Shoe's Resistance; At About 1 N It Slips Out Of The Pinch"),
}
