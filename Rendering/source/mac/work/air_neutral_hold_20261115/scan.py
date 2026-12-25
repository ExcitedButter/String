from pathlib import Path
import json,sys,numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull,cKDTree
W=Path(__file__).resolve().parents[2];O=W/'outputs/air_neutral_hold_20261115';A=W/'work/air_preview_20261108/String_World/AERO';sys.path.insert(0,str(W/'work/snowball_render_20261021'));import inspect_fk as fk;fk.BASE=A/'asset/aero/robot'
old=dict(np.load(W/'outputs/air_resting_arms_20261109/original-robot-highres.npz'));parts=json.loads((W/'outputs/air_release_forward_20261109/source/robot-highres.json').read_text())['parts'];refs=json.loads((W/'outputs/air_natural_hold_20261110/hold-candidates.json').read_text());sc=dict(np.load(W/'outputs/air_release_forward_20261109/source/task-scene.npz'));top=float(sc['table'][:,2].max());eq=ConvexHull(sc['table'][:,:2]).equations;rng=np.random.default_rng(1115)
rigs={s:fk.Rig(s)for s in ['left','right']}; roots={s:np.array(refs[s]['root'])for s in rigs}
def fit(side,M):
 r=rigs[side];root=roots[side];q0=np.array(refs[side]['original_q']);lo=np.array([float(j.find('limit').get('lower'))for j in r.moving]);hi=np.array([float(j.find('limit').get('upper'))for j in r.moving]);goal=M@old['poses_7'if side=='left'else'poses_43'][0];rows=[]
 def fun(a):
  q=q0.copy();q[:6]=a;T=root@r.fk(q)[side+'_hand_wrist'];return np.r_[20*(T[:3,3]-goal[:3,3]),3*Rotation.from_matrix(goal[:3,:3].T@T[:3,:3]).as_rotvec()]
 lowq=np.array(json.loads((W/'outputs/air_tabletop_inboard_20261110/selected-pose.json').read_text())[side]['q'])
 for i in range(8):
  seed=lowq[:6]if i==0 else q0[:6]if i==1 else rng.uniform(lo[:6]+.001,hi[:6]-.001);res=least_squares(fun,seed,bounds=(lo[:6]+1e-5,hi[:6]-1e-5),max_nfev=140)
  if np.linalg.norm(fun(res.x))>1e-4:continue
  q=q0.copy();q[:6]=res.x;Ts={k:root@v for k,v in r.fk(q).items()};arm=[];hand=[]
  for p in parts:
   if not p['name'].startswith(side+'_'):continue
   k=p['id'];T=M@old[f'poses_{k}'][0]if p['role']=='silver_hand'else Ts[p['name']];v=old[f'verts_{k}'][::4]@T[:3,:3].T+T[:3,3]
   if p['role']=='silver_hand':hand.append(v)
   elif not p['name'].endswith(('base','link1')):arm.append(v[np.linalg.norm(v[:,:2]-root[:2,3],axis=1)>.085])
  arm=np.concatenate(arm);hand=np.concatenate(hand);inside=np.max(arm[:,:2]@eq[:,:2].T+eq[:,2],axis=1)<0;clear=float(arm[inside,2].min()-top)if inside.any()else 1.;hc=float(hand[:,2].min()-top);margin=float(-(hand[:,:2]@eq[:,:2].T+eq[:,2]).max())
  if min(clear,hc)<.007 or margin<.006:
   print('REJECT',side,'clearance',clear,hc,'margin',margin,flush=True);continue
  score=float(arm[:,2].max()+.025*np.linalg.norm(res.x-q0[:6]));rows.append(dict(q=q.tolist(),M=M.tolist(),wrist=goal.tolist(),score=score,table_arm_clearance_m=clear,hand_clearance_m=hc,hand_inboard_margin_m=margin,arm_max_height_m=float(arm[:,2].max()),wrist_pose_error=float(np.linalg.norm(fun(res.x)))))
 if not rows:print('NO FIT',side,goal[:3,3].tolist(),flush=True)
 return min(rows,key=lambda x:x['score'])if rows else None
rows=[];dry=dict(np.load(A/'asset/aero/dryer_arm_pose_rig.npz'));axis=dry['grip_handle_dir'];point=dry['grip_handle_point_m']
for x,y,z in [(1.55,1.05,.61),(1.55,1.05,.64),(1.5,1.05,.64)]:
 G=np.eye(4);G[:3,3]=np.array([x,y,z])-[1.35,.97,.96];right=fit('right',G)
 if right is None:continue
 D=G.copy();D[0,3]+=.25
 options=[]
 for angle in [60,90,120,150]:
  H=np.eye(4);H[:3,:3]=Rotation.from_rotvec(axis*np.radians(angle)).as_matrix();H[:3,3]=point-H[:3,:3]@point
  ll=fit('left',D@H)
  if ll is not None:ll.update(handle_rotation_deg=angle);options.append(ll)
 left=min(options,key=lambda v:v['score']+.001*abs(v['handle_rotation_deg']-90))if options else None
 if left is None:continue
 rv=[];lv=[]
 for p in parts:
  k=p['id'];s='right'if p['name'].startswith('right_')else'left';row=right if s=='right'else left;M=np.array(row['M']);T=M@old[f'poses_{k}'][0]if p['role']=='silver_hand'else roots[s]@rigs[s].fk(row['q'])[p['name']];v=old[f'verts_{k}'][::5]@T[:3,:3].T+T[:3,3];(rv if s=='right'else lv).append(v)
 gap=float(cKDTree(np.concatenate(rv)).query(np.concatenate(lv))[0].min())
 if gap<.015:continue
 right.update(G=G.tolist(),H=np.eye(4).tolist(),pinch=[x,y,z],yaw=0);left.update(dryer_M=D.tolist(),nozzle=(D@np.array([.8,1,1,1.]))[:3].tolist(),axis=[1,0,0]);row=dict(right=right,left=left,score=right['score']+left['score'],sampled_interarm_gap_m=gap,nose_orientation='unchanged original +X forward; no diagonal yaw',original_base_roots={s:roots[s].tolist()for s in roots});rows.append(row);print('CANDIDATE',len(rows),[x,y,z],row['score'],gap,flush=True)
assert rows,'No natural low neutral pose fits original mounts';rows.sort(key=lambda x:x['score']);(O/'candidates.json').write_text(json.dumps(rows,indent=2));(O/'selected-pose.json').write_text(json.dumps(rows[0],indent=2));print('SELECTED',rows[0]['right']['pinch'],flush=True)
