"""Check diversity of actual joint-state readbacks. Never estimate tool mass from motor current."""
import numpy as np
from scipy.spatial.transform import Rotation
from itertools import combinations
import hashlib,json,math
from pathlib import Path
from envelope import check
from left_compare import project

def evaluate(runs,model):
    sources=['left-debug/servo.json']+['left-review-'+str(i)+'/left.json' for i in range(1,5)]
    inputs=[]; measured=[]
    for f in sources:
        data=(runs/f).read_bytes()
        x=json.loads(data)
        first=x['before']
        if isinstance(first,dict):
            ip=first['ip']
            check(x['status']=='completed','Incomplete diagnostic')
            r=first['rows'][0]
        else:
            ip=x['ip']
            check(x['diagnostic_complete'],'Incomplete diagnostic')
            r=first[0]
        check(ip=='192.0.2.13' and not x['motion_sent'] and not x['deployment_approved'] and r['firmware']==model['firmware']
              and r['tcp_offset_mm_rad']==[0]*6 and r['world_offset_mm_rad']==model['world_offset_mm_rad'],'Incompatible left archive')
        qs=[q['reply'] for q in x['queries'] if q['method']=='get_joint_states']
        for row in qs:
            check(len(row)==22 and row[0]==0 and not any(row[8:14]) and np.isfinite(row).all(),'Unexpected sample')
            measured.append(row[1:7])
        inputs.append(dict(source=f,count=len(qs),sha256=hashlib.sha256(data).hexdigest()))
    t=[project(model,q) for q in measured]
    max_angle=max(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude() for a,b in combinations(t,2))
    max_baseline=max(np.linalg.norm(a[:3,3]-b[:3,3]) for a,b in combinations(t,2))
    return dict(inputs=inputs,count=len(measured),max_joint_spread_deg=np.degrees(np.ptp(measured,axis=0)).tolist(),
        max_pairwise_orientation_deg=math.degrees(max_angle),max_pairwise_flange_position_mm=float(max_baseline),
        gravity_unit_vector_pair_change_upper_bound=2*math.sin(max_angle/2),mass_kg=None,com_mm=None,
        assessed='Only archived left-arm replies retaining full joint-state triples. No synthetic IK/FK probes counted as observations.',
        limitations=['No independently calibrated wrench for the isolated assembly. No matched unloaded-arm baseline.',
                     'When orientation is fixed, gravity torque does not constrain the center-of-mass component parallel to gravity. Small readback differences are not calibrated independent attitudes.'])
