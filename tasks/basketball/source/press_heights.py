"""O01 press_heights.py adapted to the portable scene and the sampled film clock."""
import mujoco as mj
import numpy as np


class Heights:
    """Read G1 landmarks and sole sphere clearances after forward kinematics."""

    def __init__(self, model):
        self.model = model
        self.data = mj.MjData(model)
        sides = ("left", "right")
        self.sole = np.array([
            [model.geom(f"{s}_ankle_roll_link_sole{i}").id for i in range(1, 5)]
            for s in sides
        ])
        if not np.all(model.geom_type[self.sole] == mj.mjtGeom.mjGEOM_SPHERE):
            raise ValueError("unexpected G1 sole geometry")
        self.wrists = [model.body(s + "_wrist_yaw_link").id for s in sides]

    def measure(self, q):
        model, state = self.model, self.data
        state.qpos[:] = q
        mj.mj_fwdPosition(model, state)
        z = state.geom_xpos[self.sole, 2] - model.geom_size[self.sole, 0]
        clearance = z.min(axis=1)
        heights = {
            "ball_z_m": state.body("basketball").xpos[2],
            "left_wrist_z_m": state.xpos[self.wrists[0], 2],
            "right_wrist_z_m": state.xpos[self.wrists[1], 2],
            "pelvis_z_m": state.body("pelvis").xpos[2],
        }
        return heights, clearance
