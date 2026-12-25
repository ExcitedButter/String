from pathlib import Path
import sys,json,numpy as np
R=Path('/data/hymanzzs/codex/air_neutral_hold_20261115');sys.path.insert(0,str(R/'AERO/tool/plane'));from gen_throw_motion import MeshDistance
Z=np.load(R/'source/robot-highres.npz');parts=json.loads((R/'source/robot-highres.json').read_text())['parts'];p=np.load(R/'source/task-scene.npz');faces=p['plane_faces'];from bgeo import read_bgeo
from scipy.spatial import cKDTree
a=read_bgeo(R/'run/surface_0.bgeo')[0];_,ix=cKDTree(a).query(p['plane'][0]);frames=list(range(0,161,4));V={f:read_bgeo(R/f'run/surface_{f}.bgeo')[0][ix] for f in frames};geom={}
for part in parts:
 if part['role']!='silver_hand':continue
 k=part['id'];v=Z[f'verts_{k}'].astype(float);f=Z[f'faces_{k}'];geom[k]=(v,v[f],MeshDistance(v,f),v.min(0),v.max(0),part['name'])
def inside(P,T):
 ans=[]
 for c in np.array_split(P,max(1,(len(P)+7)//8)):
  d=T[None]-c[:,None,None];a,b,e=d[:,:,0],d[:,:,1],d[:,:,2];la=np.linalg.norm(a,axis=2);lb=np.linalg.norm(b,axis=2);lc=np.linalg.norm(e,axis=2);num=np.einsum('bti,bti->bt',a,np.cross(b,e));den=la*lb*lc+np.einsum('bti,bti->bt',a,b)*lc+np.einsum('bti,bti->bt',b,e)*la+np.einsum('bti,bti->bt',e,a)*lb;w=np.sum(2*np.arctan2(num,den),axis=1);ans.extend(abs(w)>2*np.pi)
 return np.array(ans)
rows=[]
for angle in [0]:
 z=Z;rr=[]
 for fi in frames:
  pv=V[fi];pts=np.concatenate([pv,pv[faces].mean(1)]);depth=0;who=None;count=0
  for k,(v,tri,md,lo,hi,name) in geom.items():
   T=z[f'poses_{k}'][fi];local=(pts-T[:3,3])@T[:3,:3];sel=((local>=lo)&(local<=hi)).all(1)
   if not sel.any():continue
   Q=local[sel];ins=inside(Q,tri)
   if not ins.any():continue
   dd=float(md.min_dist(Q[ins],.05).max());count+=int(ins.sum())
   if dd>depth:depth=dd;who=name
  rr.append(dict(frame=fi,max_depth_m=depth,part=who,inside_samples=count))
 row=dict(angle=angle,max_depth_m=max(r['max_depth_m'] for r in rr),frames=rr);rows.append(row);print(json.dumps({k:v for k,v in row.items() if k!='frames'}),flush=True)
(R/'preflight-depth.json').write_text(json.dumps(rows[0],indent=2))
