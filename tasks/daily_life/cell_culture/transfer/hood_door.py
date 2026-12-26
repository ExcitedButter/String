"""Poses of the two VEVOR door leaves about their horizontal hinge axes."""
import math

import numpy as np


def door_frames(hood):
    spec = hood["door"]
    def pose(location,angle):
        c,s = math.cos(angle),math.sin(angle)
        return np.array([[1,0,0,location[0]],[0,c,-s,location[1]],
                         [0,s,c,location[2]],[0,0,0,1.]])
    top = pose([hood["center_x"],hood["front_y"]+spec["head_pivot_setback"],hood["height"]],
               spec["upper_angle_rad"])
    hinge = top @ [0,0,-spec["upper_length"],1.]
    lower = pose(hinge[:3],spec["upper_angle_rad"]+spec["fold_angle_rad"])
    return top, lower


def door_points(hood):
    top,lower = door_frames(hood)
    d = hood["door"]
    half = hood["half_width"]
    # In the folded pose the middle hinge forms the opening's lower boundary.
    edge = [lower @ [x,0,0,1.] for x in (-half,half)]
    anchors = [lower @ [hood["handle_x"]-hood["center_x"] + i*hood["handle_width"]/2,
                        d["hinge_offset"]-.007,-d["handle_from_middle"],1.] for i in (-1,1)]
    return np.asarray(edge)[:,:3],np.asarray(anchors)[:,:3]


def set_door_pose(hood, lift_m=0., upper_delta_rad=0., fold_delta_rad=0.):
    if "door" not in hood:
        if upper_delta_rad or fold_delta_rad:
            raise ValueError("A hinge rotation requires the manufacturer door model")
        hood["opening"] += lift_m
        return
    if lift_m:
        raise ValueError("The VEVOR door opens at two hinges; use angular adjustments")
    hood["door"]["upper_angle_rad"] += upper_delta_rad
    hood["door"]["fold_angle_rad"] += fold_delta_rad
    _,lower = door_frames(hood)
    end = lower @ [0.,0.,-hood["door"]["lower_length"],1.]
    hood["opening"] = float(min(lower[2,3],end[2]))
    _,anchors = door_points(hood)
    hood["handle_height_above_edge"] = float(anchors[0,2]-hood["opening"])
