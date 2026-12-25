"""Evaluate independently measured TCP positions against an arm MJCF with synchronized encoder samples."""
import argparse
import csv
import json
from pathlib import Path

import mujoco
import numpy as np


def evaluate(scene, site, rows):
    model=mujoco.MjModel.from_xml_path(str(scene))
    data=mujoco.MjData(model)
    joints=[model.joint(j) for j in range(model.njnt) if model.jnt_type[j]==mujoco.mjtJoint.mjJNT_HINGE]
    if len(joints)!=model.nq:
        raise ValueError("This check expects a fixed-base arm with only revolute joints")
    tip=model.site(site).id
    residuals=[]
    prev_time=-np.inf
    for row in rows:
        t=float(row["time_s"])
        q=np.array([float(row[j.name+"_rad"]) for j in joints])
        measured=np.array([float(row["tcp_"+a+"_m"]) for a in "xyz"])
        if not np.isfinite([t,*q,*measured]).all() or t<=prev_time:
            raise ValueError("Use finite samples at strictly increasing, synchronized times")
        prev_time=t
        for j,val in zip(joints,q):
            data.qpos[j.qposadr[0]]=val
        mujoco.mj_kinematics(model,data)
        residuals.append(1000*(data.site_xpos[tip]-measured))
    if not residuals:raise ValueError("No measurements")
    d=np.array(residuals)
    r=np.linalg.norm(d,axis=1)
    return {"samples":len(r),"rms_mm":float(np.sqrt(np.mean(r*r))),"p95_mm":float(np.percentile(r,95)),
            "max_mm":float(r.max()),"mean_xyz_error_mm":d.mean(axis=0).tolist(),
            "frame":"TCP and independent measurements both expressed in the MJCF world frame"}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("scene",type=Path);p.add_argument("csv",type=Path);p.add_argument("--site",default="attachment_site")
    a=p.parse_args()
    with a.csv.open(newline='') as f:print(json.dumps(evaluate(a.scene,a.site,csv.DictReader(f)),indent=2))
