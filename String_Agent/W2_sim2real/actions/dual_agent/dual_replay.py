"""Offline only. Two per-arm models, no device access and no motion backend."""
from pathlib import Path
import json,sys,hashlib,math
import numpy as np
from scipy.spatial.transform import Rotation
here=Path(__file__).resolve().parent
w=here.parents[1]
sys.path[:0]=[str(w.parent),str(here.parent/'left_agent')]
from harness.sim2real import arm_model
import policy

def project(model,q):
    chain,world=model
    mat=world.copy()
    for qi,(d,r) in zip(q,chain,strict=True):
        mat[:3,3]+=mat[:3,:3]@d
        mat[:3,:3]=mat[:3,:3]@r@Rotation.from_euler('z',qi).as_matrix()
    return mat

def check(ok,msg):
    if not ok:raise ValueError(msg)

def run(path):
    raw=json.loads(path.read_text())
    check(raw['hardware_commands'] is False and raw['port']==30002 and raw['deployment_approved'] is False,'Unexpected input')
    root=w/'calibration/inputs/arm_models'
    meta=json.loads((root/'arm_capture.json').read_text())
    ver=arm_model.verify(root,meta,raw)['arms']
    out=dict(source=path.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
      start_utc=raw['started_at'],end_utc=raw['finished_at'],motion_sent=False,settings_changed=False,
      deployment_approved=False,hardware_actions=[],task='Offline controller checks, no contact, no cross-arm registration or collision verification.',
      order=['left','right'],feedback_test_threshold_ms=1000*policy.STALE,arms={})
    for side in out['order']:
        rows=raw['arms'][side]
        r=rows[-1]
        check(len(rows)>1 and all(x['state'] in (2,5) and x['mode']==x['error_code']==x['warn_code']==x['cmd_num']==0 and
            x['diagnostics']['target_joint_speed_rad_s']==[0]*6 and
            all(x[k]==r[k] for k in ('state','joints_rad','tcp_payload_kg','tcp_offset_mm_rad','collision_tool_type','world_offset_mm_rad','collision_sensitivity','self_collision_detection')) for x in rows),'unstable input')
        z=ver[side]
        chain=arm_model.origins(root/meta['arms'][side]['file'],z['model_sha256'])
        v=r['world_offset_mm_rad'];world=np.eye(4)
        world[:3,3]=v[:3];world[:3,:3]=Rotation.from_euler('xyz',v[3:]).as_matrix()
        q=np.array(r['joints_rad'])
        model=(chain,world)
        pos=project(model,q)
        check(abs(np.linalg.norm(pos[:3,3]-1000*np.array(r['controller_tcp_m']))-z['max_position_difference_mm'])<1e-5,'model convention')
        times=(np.array([f['received_ns'] for f in rows],dtype=np.int64)-rows[0]['received_ns'])*1e-9
        gaps=np.diff(times)*1000
        check(min(gaps)>=0,'timestamps')
        a=out['arms'][side]=dict(physical_status={k:r[k] for k in ('state','cmd_num','warn_code','error_code','tcp_payload_kg','collision_tool_type','collision_sensitivity','self_collision_detection')},
            decision=policy.watch(r),factory_comparison=z,frames=len(rows),span_s=round(times[-1],4),
            receive_intervals_ms=dict(median=round(float(np.median(gaps)),3),maximum=round(float(max(gaps)),3),at_least_100ms=int(sum(gaps>=100))),
            scenarios={})
        for trial,reason in [('nominal',None),('perturb',None),('stale','stale'),('fault','fault'),('frozen','phase_timeout'),('recorded_gaps','observe')]:
            res=policy.simulate(model,q,project,trial,times)
            hist=res.pop('history')
            if trial=='nominal':
                a['trace']=[[x['sim_s'],x['delta_deg'][5],round(float(project(model,q+np.deg2rad(x['delta_deg']))[2,3]-pos[2,3]),6)] for x in hist]
            if reason!='observe':
                check(res['stop_reason']==reason and res['complete']==(reason is None),'unexpected simulation result')
                if reason is None:check(len(res['transitions'])==4 and res['final_max_joint_error_deg']<.003,'return mismatch')
            a['scenarios'][trial]=res
        print(side,a['decision'],a['receive_intervals_ms'],[(k,x['end_sim_s'],x['stop_reason']) for k,x in a['scenarios'].items()],flush=True)
        fast=path.with_name(side+'-fast.json')
        if fast.exists():
            y=json.loads(fast.read_text())
            check(y['side']==side and y['port']==30003 and y['motion_sent'] is False and
                  all(all(f[k]==r[k] for k in ('state','joints_rad','mode','cmd_num')) for f in y['frames']), 'unexpected fast feedback')
            stamps=np.array(sorted(set(f['received_ns'] for f in y['frames'])),dtype=np.int64)
            delta=(stamps-stamps[0])*1e-9
            replay=policy.simulate(model,q,project,'recorded_gaps',delta)
            replay.pop('history')
            a['fast']=dict(started_at=y['started_at'],finished_at=y['fast_finished_at'],frames=len(y['frames']),batches=len(stamps),
                gaps_over_100ms=int(sum(np.diff(delta)>.1)),longest_gap_ms=round(float(max(np.diff(delta))*1000),3),
                timing_replay=replay,matched_joint_feedback=True,source=fast.name,sha256=hashlib.sha256(fast.read_bytes()).hexdigest())
            print(side,'fast feedback timing',replay['stop_reason'],replay['end_sim_s'])
    out['trace_columns']=['time_s','wrist_joint6_delta_deg','flange_delta_local_user_z_mm']
    return out
if __name__=='__main__':
    x=run(Path(sys.argv[1]))
    Path(sys.argv[2]).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
