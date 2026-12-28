"""Reconstruct the reported solver locally. Numerical comparison only. No network I/O."""
from pathlib import Path
import hashlib
import math
import sys
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve()
sys.path.insert(0,str(HERE.parents[2]))
from harness.io import read_json,atomic_json
from harness.runner import inspect_run
from harness.sim2real import arm_model

def xyzr(v):
    a=np.eye(4)
    a[:3,:3]=Rotation.from_euler('xyz',v[3:]).as_matrix()
    a[:3,3]=v[:3]
    return a

def err(a,b):
    angle=Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude()
    return dict(mm=float(np.linalg.norm(a[:3,3]-b[:3,3])),deg=math.degrees(angle))

def axes(c):
    # The relative transform about one joint is a rotation around a fixed spatial line.
    # Solve its closest point to the user origin. Neither world pose nor tool is calibrated.
    if len(c['pairs'])!=6:raise ValueError('Missing joint samples')
    out=[]
    q0=np.array(c['origin']['q'])
    for i,(lo,hi) in enumerate(c['pairs']):
        plus=math.radians(8)*np.eye(6)[i]
        if not (np.allclose(lo['q'],q0-plus,atol=1e-8,rtol=0) and np.allclose(hi['q'],q0+plus,atol=1e-8,rtol=0)):
            raise ValueError('Invalid one-axis pair')
        d=xyzr(hi['pose']) @ np.linalg.inv(xyzr(lo['pose']))
        w=Rotation.from_matrix(d[:3,:3]).as_rotvec()
        if abs(np.linalg.norm(w)-math.radians(16))>1.e-4:raise ValueError('Invalid rotation')
        w=w/np.linalg.norm(w)
        p=np.linalg.lstsq(np.vstack((np.eye(3)-d[:3,:3],w)),np.r_[d[:3,3],0.],rcond=None)[0]
        out.append(dict(direction=w.tolist(),point_mm=p.tolist()))
    return out

def project(model,q):
    if len(q)!=6 or not np.isfinite(q).all():raise ValueError('Invalid joint vector')
    x=np.eye(4)
    for a,t,v in zip(model['axes'],model['origin']['q'],q,strict=True):
        r=Rotation.from_rotvec((v-t)*np.asarray(a['direction'])).as_matrix()
        g=np.eye(4)
        g[:3,:3]=r
        g[:3,3]=(np.eye(3)-r)@np.asarray(a['point_mm'])
        x=x@g
    return x@xyzr(model['origin']['pose'])

def fit(c):
    if not c['complete'] or c['ip']!='192.0.2.13' or any(c[k] is not False for k in ('motion_sent','settings_changed','deployment_approved','execution_tested')):
        raise ValueError('Invalid numerical source')
    r=c['before'][0]
    if (len(c['checks'])!=9 or len(c['holdout'])!=12 or len(c['queries'])!=160 or
        set(c['queries'])!={'get_state','get_joint_states','get_cmdnum','get_err_code','is_joint_limit','is_tcp_limit','get_fk','get_ik'} or
        any(b['state']!=r['state'] or b['queue'] or b['error'] or b['warn'] for b in c['checks'])):
        raise ValueError('Missing or inconsistent queries')
    if r['state'] not in (2,5) or r['tcp_offset_mm_rad'] != [0.]*6:raise ValueError('Unexpected report')
    if any(any(v[k]!=r[k] for k in ('state','mode','firmware','tcp_offset_mm_rad','world_offset_mm_rad','joints_rad')) for v in c['before']+c['after']):
        raise ValueError('Reports differ')
    q0=np.asarray(c['origin']['q'])
    if not all(np.allclose(v['q'],[a+math.radians(4*math.sin((i+1)*(j+1)*.713)) for j,a in enumerate(q0)],atol=1e-8,rtol=0)
               for i,v in enumerate(c['holdout'])):raise ValueError('Holdout set mismatch')
    return dict(axes=axes(c),origin=c['origin'],world_offset_mm_rad=r['world_offset_mm_rad'],firmware=r['firmware'],
                provenance='Local numerical controller model in L_lite6 at zero TCP offset. No physical calibration.',
                execution_tested=False,deployment_approved=False)

def compare(c,folder):
    model=fit(c)
    meta=read_json(folder/'arm_capture.json')['arms']['left']
    ref=c['before'][0]
    if meta['before']['world_offset_mm_rad']!=ref['world_offset_mm_rad'] or meta['before']['firmware']!=ref['firmware']:
        raise ValueError('Different factory export frame')
    chain=arm_model.origins(folder/'lite6_kinematics_left.yaml',meta['sha256'])
    peak=lambda xs:{k:max(r[k] for r in xs) for k in ('mm','deg')}
    def check(group):
        samples=[dict(ref,joints_rad=t['q'],controller_tcp_m=[x/1000 for x in t['pose'][:3]],controller_tcp_rpy_rad=t['pose'][3:]) for t in group]
        return dict(count=len(samples),offline_max=peak([err(project(model,v['q']),xyzr(v['pose'])) for v in group]),
                    yaml=arm_model.compare(chain,samples))
    g=xyzr(ref['world_offset_mm_rad'])[:3,:3] @ np.array(ref['diagnostics']['gravity_direction'])
    up=-g/np.linalg.norm(g)
    independent=check(c['holdout'])
    trials={}
    for name in ('J6','Z'):
        group=c['samples'][name]
        if [r['fraction'] for r in group]!=[i/10 for i in range(11)]:raise ValueError('Incomplete sample grid')
        q=np.rad2deg(np.array([row['q'] for row in group])-np.array(model['origin']['q']))
        p0=xyzr(model['origin']['pose'])
        deltas=[err(p0,xyzr(v['pose'])) for v in group]
        p=xyzr(group[-1]['pose'])[:3,3]-p0[:3,3]
        trials[name]=dict(**check(group),limit_flags=sum(int(row['joint_limit'] or row['tcp_limit']) for row in group),
                            max_joint_step_deg=float(np.max(np.abs(np.diff(q,axis=0)))),
                            max_delta_deg_by_axis=np.max(abs(q),axis=0).tolist(),
                            flange_end_delta_mm=p.tolist(),flange_delta_max=peak(deltas),
                            end_projection_on_configured_up_mm=float(up@p),
                            end_lateral_to_configured_up_mm=float(np.linalg.norm(p-up*(up@p))),
                            ik_residual_max=peak([err(xyzr(v['goal']),xyzr(v['pose'])) for v in group]))
    return dict(model=model,holdout=independent,cases=trials,configured_Z_to_up_deg=math.degrees(math.acos(np.clip(up[2],-1,1))),
                factory_yaml_sha256=meta['sha256'],ip=c['ip'],state=ref['state'],query_count=len(c['queries']),
                from_utc=c['started_at'],to_utc=c['finished_at'],motion_sent=False,settings_changed=False,
                execution_tested=False,deployment_approved=False,
                limits='Only numerical samples near one reference. No physical collision checks, tool model, calibration, path execution or measured accuracy.')

def main(path,folder):
    rec=inspect_run(path)
    src=path/'math.json'
    digest=hashlib.sha256(src.read_bytes()).hexdigest()
    if rec['status']!='completed' or not any(o['sha256']==digest and Path(o['path']).resolve()==src.resolve() for o in rec['outputs']):
        raise ValueError('Invalid runner receipt')
    result=compare(read_json(src),folder)
    result['source_sha256']=digest
    output=path/'comparison.json'
    if output.exists() and read_json(output)!=result:raise ValueError('Output exists with different content')
    if not output.exists():atomic_json(output,result)
    print('12 independent FK samples',result['holdout'])
    print('Configured Z to up angle (deg)',result['configured_Z_to_up_deg'])
    for k,v in result['cases'].items():print(k,v)
    print(output)
if __name__=='__main__':
    main(Path(sys.argv[1]).resolve(strict=True),HERE.parents[1]/'calibration/inputs/arm_models')
