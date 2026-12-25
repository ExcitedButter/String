from pathlib import Path
import numpy as np,json,sys,hashlib
W=Path(__file__).resolve().parents[2];A=W/'work/air_preview_20261108/String_World/AERO';O=W/'outputs/air_neutral_hold_20261115'
sys.path.insert(0,str(W/'work/snowball_render_20261021'));import inspect_fk as fk;fk.BASE=A/'asset/aero/robot'
old=np.load(W/'outputs/air_resting_arms_20261109/original-robot-highres.npz');parts=json.loads((W/'outputs/air_release_forward_20261109/source/robot-highres.json').read_text())['parts'];scene=np.load(W/'outputs/air_release_forward_20261109/source/task-scene.npz');cam=np.load(W/'outputs/air_release_forward_20261109/source/camera.npz');refs=json.loads((W/'outputs/air_natural_hold_20261110/hold-candidates.json').read_text());rows=[json.loads((O/'selected-pose.json').read_text())]
for ix in [0]:
 row=rows[ix];S=O/f'final-pose/source';S.mkdir(parents=True,exist_ok=True);G=np.array(row['right']['G']);Mright=G@np.array(row['right']['H']);Mleft=np.array(row['left']['M']);D=np.array(row['left']['dryer_M']);n=241;out={k:(v[:n].copy() if k.startswith('poses_') else v.copy()) for k,v in old.items()}
 for side,M in [('right',Mright),('left',Mleft)]:
  rig=fk.Rig(side);root=np.array(refs[side]['root']);Ts={k:root@v for k,v in rig.fk(row[side]['q']).items()}
  for p in parts:
   if not p['name'].startswith(side+'_'):continue
   k=p['id']
   if p['role']=='silver_hand':out[f'poses_{k}']=np.einsum('ij,fjk->fik',M,old[f'poses_{k}'][:n]).astype(np.float32)
   elif not p['name'].endswith('base'):out[f'poses_{k}']=np.repeat(Ts[p['name']][None],n,axis=0).astype(np.float32)
 for p in parts:
  if p['name'].endswith('base'):assert np.array_equal(out[f"poses_{p['id']}"],old[f"poses_{p['id']}"][:n])
 np.savez_compressed(S/'robot-highres.npz',**out);(S/'robot-highres.json').write_text(json.dumps(dict(parts=parts),indent=2))
 a={k:v.copy() for k,v in scene.items()};a['plane']=(a['plane']@G[:3,:3].T+G[:3,3]).astype(np.float32);a['dryer']=a['dryer']@D[:3,:3].T+D[:3,3];np.savez_compressed(S/'task-scene.npz',**a);np.savez(S/'camera.npz',**dict(cam.items()));(S/'task-scene.json').write_bytes((W/'outputs/air_release_forward_20261109/source/task-scene.json').read_bytes());(S/'pose.json').write_text(json.dumps(row,indent=2))
 print(S)
