"""MuJoCo fingertip contact scene for screw_cap."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from String_Agent.harness.manipulation.hand import CAM_NEAR, POKE, Script, TABLE, base_for, jdof, jq, pose
from tasks.tactile import finish


def cap(name, tighten, title, subtitle):
    """A winged cap on a bottle, turned by the index pad pushing one wing. (Turning a round cap in a thumb-index pinch was tried
    first: with Sharpa's finger gains the index holds about 2 N, the pads slide round the cap and let go before it breaks loose.)"""
    zc = 0.12; rw = 0.025; side = 1.0 if tighten else -1.0
    world = TABLE + ('<body name="bottle" pos="0.1 0 0"><geom type="cylinder" size="0.022 0.045" pos="0 0 0.045" rgba="0.55 0.75 0.85 0.9"/><geom type="cylinder" size="0.011 0.012" pos="0 0 0.100" rgba="0.55 0.75 0.85 0.9"/>'
                     '<body name="cap" pos="0 0 %g"><joint name="cap" type="hinge" axis="0 0 1" damping="0.01" armature="0.002" %s/>'
                     '<geom type="cylinder" size="0.014 0.009" rgba="0.85 0.25 0.2 1" mass="0.004" contype="0" conaffinity="0"/>'
                     '<geom name="obj_wing_a" class="obj" type="box" size="0.004 0.011 0.009" pos="0 %g 0" rgba="0.85 0.25 0.2 1" mass="0.001"/>'
                     '<geom name="obj_wing_b" class="obj" type="box" size="0.004 0.011 0.009" pos="0 %g 0" rgba="0.85 0.25 0.2 1" mass="0.001"/></body></body>') % (
        zc, 'range="-0.6 6" limited="true" solreflimit="0.01 1"' if tighten else "", rw, -rw)
    m, xml = tm.build(world=world, cam=CAM_NEAR); d = mujoco.MjData(m); hand = tm.Hand(m, pad_friction=0.6); q = pose(("index",)); dof = jdof(m, "cap")
    p0, _ = base_for(m, hand, "index", [0.1 - 0.004 - 0.012, side * (rw + 0.001), zc + 0.001], POKE, q)
    go = 0.012 + (rw * np.sin(0.6) + 0.004 if tighten else 0.022)
    keys = [(0.0, dict(q, x=p0[0], y=p0[1], z=p0[2], roll=POKE[0], pitch=POKE[1], yaw=POKE[2])), (0.4, dict(x=p0[0])), (3.4, dict(x=p0[0] + go)), (4.3, dict(x=p0[0] + go)), (5.0, dict(x=p0[0] + go - 0.01))]
    sc = Script(hand, d, keys); sc.start(m)

    def ctl(t):
        sc(t)
        if not tighten: m.dof_frictionloss[dof] = 0.03 if abs(jq(m, d, "cap")) < 0.26 else 0.004    # seated: holds 0.03 N m for the first 15 degrees, then runs on its thread
        else: m.dof_frictionloss[dof] = 0.004                                                        # runs on its thread until it seats (the joint limit) at 34 degrees

    rec = tm.Recorder(m, d, hand, rate=50); rec.run(5.0, ctl, extra=lambda d: float(np.degrees(jq(m, d, "cap"))))
    return finish(name, title, subtitle, m, xml, rec, "Cap Angle (deg)", tips=[1])


SCENES = {
    "cap_unscrew": lambda: cap("cap_unscrew", False, "Unscrewing A Winged Bottle Cap", "The Index Pushes One Wing Of A Seated Cap: The Force Builds Until The Cap Breaks Loose At 15 Degrees, Then Drops"),
    "cap_tighten": lambda: cap("cap_tighten", True, "Tightening A Winged Bottle Cap", "The Cap Runs Freely On Its Thread Until It Seats At 34 Degrees: The Force On The Pad Jumps"),
}
