"""Test the left policy on a saved, stationary left-arm pose with nonzero tool offset. No device I/O."""
import sys,json,math,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent
W=HERE.parents[1]
sys.path[:0]=[str(HERE),str(HERE.parent/'dual_agent'),str(W.parent)]
from dual_replay import project,check,arm_model
from policy import simulate,watch

def read(path): return json.loads(path.read_bytes())
def transform(v):
    arr=np.array(v,dtype=float)
    check(arr.shape==(6,) and np.isfinite(arr).all(),'Invalid offset')
    M=np.eye(4)
    M[:3,:3]=Rotation.from_euler('xyz',arr[3:]).as_matrix()
    M[:3,3]=arr[:3]
    return M

def tool(model,q):
    chain,world,offset=model
    return project((chain,world),q)@offset

def run(path,profile):
    raw=read(path)
    check(raw['ip']==profile['ip']=='192.0.2.13' and raw['side']=='left' and
          raw['motion_sent'] is False and raw['settings_changed'] is False,'Wrong arm or source')
    rows=raw['frames']
    base=rows[-1]
    keys=['joints_rad','state','tcp_payload_kg','tcp_offset_mm_rad','world_offset_mm_rad','tcp_center_of_mass_raw',
          'firmware','collision_tool_type','self_collision_detection','collision_sensitivity']
    check(len(rows)>=10 and all(r['robot_type']==9 and r['axes']==6 and r['state'] in (2,5) and
          r['error_code']==r['warn_code']==r['cmd_num']==r['mode']==0 and r['diagnostics']['target_joint_speed_rad_s']==[0]*6 and
          all(r[k]==base[k] for k in keys) for r in rows),'Nonstationary or inconsistent readings')
    check(np.allclose([base['tcp_payload_kg'],*base['tcp_center_of_mass_raw']],profile['load_kg_and_center_mm'],rtol=0,atol=1e-5)
        and np.allclose(base['tcp_offset_mm_rad'],profile['tcp_mm_rad'],rtol=0,atol=1e-5),'Tool profile mismatch')
    root=W/'calibration/inputs/arm_models'
    meta=read(root/'arm_capture.json')['arms']['left']
    check(meta['status']=='received' and meta['file']=='lite6_kinematics_left.yaml' and all(meta['before'][k]==base[k] for k in ('firmware','world_offset_mm_rad')),'Wrong geometry or frame')
    model=(arm_model.origins(root/meta['file'],meta['sha256']),transform(base['world_offset_mm_rad']),transform(base['tcp_offset_mm_rad']))
    q=np.asarray(base['joints_rad'])
    reported=transform([*(np.asarray(base['controller_tcp_m'])*1000),*base['controller_tcp_rpy_rad']])
    pred=tool(model,q)
    pos=float(np.linalg.norm(reported[:3,3]-pred[:3,3]))
    ang=math.degrees(Rotation.from_matrix(pred[:3,:3].T@reported[:3,:3]).magnitude())
    output=dict(input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),sampled=raw['t1'],state=base['state'],
        status=watch(base),tool_model=base['collision_tool_type'],tcp_applied_once=True,
        model_report_delta_mm=pos,model_report_delta_deg=ang,tests={},hardware_actions=[],deployment_approved=False,
        scope='Recorded pose. Simulated kinematics only, no dynamics, contact or collision and no control channel.')
    for name,expected in [('nominal',None),('perturb',None),('stale','stale'),('fault','fault'),('frozen','phase_timeout')]:
        v=simulate(model,q,tool,name)
        v.pop('history')
        check(v['stop_reason']==expected and v['complete']==(expected is None),'Unexpected simulation result')
        if expected is None:check(len(v['transitions'])==4 and v['final_max_joint_error_deg']<.003,'Return did not converge')
        output['tests'][name]=v
    return output
if __name__=='__main__':
    print(json.dumps(run(Path(sys.argv[1]),read(W/'calibration/inputs/left_studio_profile.json')),indent=2,allow_nan=False))
