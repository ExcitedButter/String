from pathlib import Path
import shutil,json,numpy as np,hashlib
from scipy.spatial.transform import Rotation
R=Path('/data/hymanzzs/codex/air_neutral_hold_20261115');B=R.with_name('air_puff_settle_20261109');S=R/'source';N=1601

if S.exists(): S.rename(R/'source-preclearance')
shutil.copytree(B/'source',S)
row=json.loads((R/'preview-source/pose.json').read_text());G=np.array(row['right']['G']);MR=G@np.array(row['right']['H']);ML=np.array(row['left']['M']);D=np.array(row['left']['dryer_M'])
def points(x,T):return x@T[:3,:3].T+T[:3,3]
def obj_xform(src,dst,T):
 lines=[]
 for line in src.read_text().splitlines():
  a=line.split()
  if a and a[0]=='v':line='v '+' '.join(format(x,'.17g') for x in points(np.array(list(map(float,a[1:4]))),T))
  lines.append(line)
 dst.write_text('\n'.join(lines)+'\n')
for name,T in [('hand_right_hold.obj',MR),('hand_left_rig.obj',ML),('dryer_rig.obj',D)]:obj_xform(B/'source/asset'/name,S/'asset'/name,T)
kf=np.load(B/'source/asset/hand_right_release_kf.npy');np.save(S/'asset/hand_right_release_kf.npy',points(kf,MR))
held=np.load(B/'source/asset/plane_held.npy');np.save(S/'asset/plane_held.npy',points(held,G))
for name in ['robot-highres.npz','camera.npz']:
 z=np.load(R/'preview-source'/name);d={}
 for k,v in z.items():
  if k.startswith('poses_') or name=='camera.npz':v=np.concatenate([v,np.repeat(v[-1:],max(0,N-len(v)),axis=0)],axis=0)[:N]
  d[k]=v
 np.savez_compressed(S/name,**d)
shutil.copy2(R/'preview-source/robot-highres.json',S/'robot-highres.json')
z=np.load(R/'preview-source/task-scene.npz');d=dict(z.items());d['plane']=np.repeat(z['plane'][:1],N,axis=0);np.savez_compressed(S/'task-scene.npz',**d)
meta=json.loads((S/'task-scene.json').read_text());meta['frames']=N;(S/'task-scene.json').write_text(json.dumps(meta,indent=2))
d=json.loads((B/'source/scene.json').read_text().replace(str(B),str(R)));d['simulation'].update(frames=N-1,output_dir=str(R/'run'));d['air']['driver'].update(last_frame=N-1,output_base_dir=str(R/'run'))
body=d['bodies'][0];T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',body['rotation'],degrees=True).as_matrix();T[:3,3]=body['translation'];T=G@T;body['rotation']=Rotation.from_matrix(T[:3,:3]).as_euler('xyz',degrees=True).tolist();body['translation']=T[:3,3].tolist()
nozzle=d['air']['scene']['box']['solids'][0];nozzle['center']=row['left']['nozzle'];nozzle['axis']=row['left']['axis']
d['newton']['increment_velocity_tol']=.0001
assert np.linalg.norm(np.array(d['air']['scene']['box']['solids'][0]['axis'])-[1,0,0])<1e-8
d['_comment']='Original bases, table, camera and models. Both hands near tabletop from frame zero, static low holding posture. Same physical parameters and puff, newly simulate release from this lower position.'
(S/'scene.json').write_text(json.dumps(d,indent=2))

for name in ['AERO','build','runtime']:
 if not (R/name).exists():(R/name).symlink_to(B/name,target_is_directory=True)
old=np.load(B/'render-source/robot-highres.npz');new=np.load(S/'robot-highres.npz');parts=json.loads((S/'robot-highres.json').read_text())['parts']
for p in parts:
 k=p['id'];assert np.array_equal(old[f'verts_{k}'],new[f'verts_{k}']) and np.array_equal(old[f'faces_{k}'],new[f'faces_{k}'])
 if p['name'].endswith('base'):assert np.array_equal(old[f'poses_{k}'][0],new[f'poses_{k}'][0])
assert np.array_equal(np.load(B/'source/task-scene.npz')['table'],np.load(S/'task-scene.npz')['table'])
cam0=np.load(B/'render-source/camera.npz');cam1=np.load(S/'camera.npz');assert np.array_equal(cam0['poses'][0],cam1['poses'][0]) and cam0['fovy'][0]==cam1['fovy'][0]
report=dict(original_bases_unchanged=True,original_geometry_scale_unchanged=True,table_unchanged=True,camera_unchanged=True,arms_static_from_start=True,plane_pinch_height_m=row['right']['pinch'][2],table_height_m=meta['table']['top_z_m'],left_nozzle=row['left']['nozzle'],left_jet_axis=row['left']['axis'],new_physics_required=True,reason='User requests both hands near tabletop, with fixed base setup; replaces raised-arm version.',pose=row)
(R/'setup-lock.json').write_text(json.dumps(report,indent=2));print('PREPARED',R)
