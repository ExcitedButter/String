"""MuJoCo fingertip contact scene for pinch_slip."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation import pinch
from String_Agent.harness.manipulation.hand import CAM_NEAR, OPEN, TABLE, apply, jq, lerp, minjerk, start
from tasks.tactile import finish


def slip(name, title, subtitle):
    z0 = 0.10; hw = 0.006
    world = TABLE + ('<geom type="box" size="0.02 0.02 %g" pos="0.1 0 %g" rgba="0.4 0.4 0.45 1"/>'
                     '<body name="plate" pos="0.1 0 %g"><joint name="plate" type="slide" axis="0 0 1" damping="0.3"/>'
                     '<geom name="obj_plate" class="obj" type="box" size="%g 0.02 0.03" rgba="0.3 0.65 0.45 1" mass="0.10"/></body>') % ((z0 - 0.03) / 2, (z0 - 0.03) / 2, z0, hw)
    m, xml = tm.build(world=world, cam=CAM_NEAR); d = mujoco.MjData(m); hand = tm.Hand(m)
    qo, c, ax, io = pinch.solve(m, hand, 0.030); qc, _, _, _ = pinch.solve(m, hand, 0.004, io["x"]); qr, _, _, _ = pinch.solve(m, hand, 0.016, io["x"]); R0 = pinch.frame(c, ax); ctr = np.array([0.1, 0, z0 + 0.012])

    def ctl(t):
        grip = minjerk(t / 0.9); lift = minjerk((t - 1.1) / 1.0); relax = minjerk((t - 2.6) / 2.6)
        q = lerp(lerp(dict(OPEN, **qo), dict(OPEN, **qc), grip), dict(OPEN, **qr), relax)
        apply(hand, d, pinch.targets(m, hand, q, R0, ctr + [0, 0, 0.03 * lift]))

    start(m, hand, d, pinch.targets(m, hand, dict(OPEN, **qo), R0, ctr)); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(5.6, ctl, extra=lambda d: jq(m, d, "plate") * 1e3)
    return finish(name, title, subtitle, m, xml, rec, "Plate Height Above Its Stand (mm)", tips=[0, 1])


SCENES = {
    "pinch_slip": lambda: slip("pinch_slip", "Grip Relaxed Until The Object Slips", "A 100 g Plate Is Pinched And Lifted, Then The Grip Opens Slowly: The Normal Force Falls Until The Plate Slides Out"),
}
