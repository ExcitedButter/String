from pathlib import Path
import json,numpy as np,itertools
from scipy.ndimage import gaussian_filter1d,maximum_filter1d
R=Path('/data/hymanzzs/codex/lab_seven_20261115');sign=np.array(list(itertools.product([-1,1],repeat=3)))
def bounds(v):return np.asarray(v).min(0),np.asarray(v).max(0)
def affine_bounds(t,lo,hi):
 c=(lo+hi)/2+sign*(hi-lo)/2;q=c@t[:3,:3].T+t[:3,3];return q.min(0),q.max(0)
def path(name,lo,hi,table_z):
 d=R/name;lo=np.array(lo);hi=np.array(hi);target=gaussian_filter1d((lo+hi)/2,60,axis=0,mode='nearest');t=np.linspace(0,1,900);e=t*t*t*(10-15*t+6*t*t);yaw=np.deg2rad(24-37*e);el=np.deg2rad(50-8*e);offset=np.c_[np.sin(yaw)*np.cos(el),np.cos(yaw)*np.cos(el),np.sin(el)];forward=-offset;right=np.cross(forward,[0,0,1]);right/=np.linalg.norm(right,axis=1)[:,None];up=np.cross(right,forward);tv=np.tan(np.deg2rad(40/2));th=tv*16/9
 focus=(lo+hi)[:,None,:]/2+sign[None,:,:]*(hi-lo)[:,None,:]/2;delta=focus-target[:,None,:];dep=np.einsum('nkj,nj->nk',delta,offset);hor=abs(np.einsum('nkj,nj->nk',delta,right));ver=abs(np.einsum('nkj,nj->nk',delta,up));req=np.max(dep+1.18*np.maximum(hor/th,ver/tv),axis=1)+.06;minimum=.75 if name.startswith('shoelace')else .90;rad=np.maximum(minimum,gaussian_filter1d(maximum_filter1d(req,size=241,mode='nearest'),35,mode='nearest')+.15)+.08*(1-e);assert np.min(rad-req)>.02
 poses=np.repeat(np.eye(4)[None],900,axis=0);poses[:,:3,0]=right;poses[:,:3,1]=up;poses[:,:3,2]=offset;poses[:,:3,3]=target+rad[:,None]*offset;assert np.linalg.norm(np.diff(poses[:,:3,3],axis=0),axis=1).max()<.006;center=np.median(target,0);np.savez_compressed(d/'pretty-camera.npz',poses=poses,fovy=np.array(40.),table_center=center,table_z=np.array(table_z));(d/'camera-design-pretty.json').write_text(json.dumps(dict(frames=900,duration_s=30,source_motion_modified=False,camera_motion='continuous small orbit and gentle dolly',initial_radius=float(rad[0]),final_radius=float(rad[-1]),max_position_step_m=float(np.linalg.norm(np.diff(poses[:,:3,3],axis=0),axis=1).max()),fovy_deg=40,framing_uses='object, plates and interacting hands'),indent=2));print('CAMERA',name,rad.min(),rad.max(),center.tolist(),flush=True)
# Original box: preserve every selected model's own mesh and all relative rig poses.
d=R/'box_pretty';z=dict(np.load(d/'scene.npz'));j=json.loads((d/'scene.json').read_text());mapping=json.loads((d/'display-map.json').read_text());los=[];his=[];mesh_bounds={k:bounds(v)for k,v in z.items()if k.startswith('verts_')}
for fi in mapping:
 parts=j['geometry_variants'][int(z['variants'][fi])]['parts'];primary=[];hands=[]
 for k,g in enumerate(parts):
  if g['role']=='black_arm':continue
  if g['type']==7:a,b=mesh_bounds[f"verts_{g['mesh']}"]
  else:a=-np.array(g['size']);b=-a
  a,b=affine_bounds(z['poses'][fi,k],a,b);a+=np.array([-.1,.696121523803,0]);b+=np.array([-.1,.696121523803,0]);(primary if g['role']=='object'else hands).append((a,b))
 a=np.min([q[0]for q in primary],0);b=np.max([q[1]for q in primary],0)
 for l,h in hands:
  c=(l+h)/2
  if np.linalg.norm(np.maximum(np.maximum(a-c,c-b),0))<.18:a=np.minimum(a,l);b=np.maximum(b,h)
 los.append(a);his.append(b)
path('box_pretty',los,his,0)
# Bread: same accepted surface, plate positions, hand transforms and 30s source map.
d=R/'bread_pretty';z=dict(np.load(d/'scene/scene.npz'));j=json.loads((d/'scene/scene.json').read_text());mapping=json.loads((d/'display-map.json').read_text());offset=np.array(json.loads((d/'setup-offset.json').read_text())['translation_world_m']);plate=[];hand=[]
for k,g in enumerate(j['geoms']):
 if g['name'].startswith('serve_plate'):plate.append(k)
 elif g['name'].startswith(('left_','right_'))and'link'not in g.get('mesh_name','')and'base'not in g.get('mesh_name',''):hand.append(k)
los=[];his=[]
for fi in mapping:
 aa=[];bb=[]
 for k in plate:
  g=j['geoms'][k];v=z[f"mesh_{g['mesh']}_verts"]if g['type']==7 else np.array([-np.array(g['size']),np.array(g['size'])]);l,h=affine_bounds(z['transforms'][fi,k],*bounds(v));aa.append(l+offset);bb.append(h+offset)
 l=np.min(aa,0);h=np.max(bb,0)
 for k in hand:
  p=z['transforms'][fi,k,:3,3]+offset
  if np.linalg.norm(np.maximum(np.maximum(l-p,p-h),0))<.18:l=np.minimum(l,p-.035);h=np.maximum(h,p+.035)
 h[2]=max(h[2],.15);los.append(l);his.append(h)
path('bread_pretty',los,his,float(json.loads((d/'layout.json').read_text())['surface_z']))
# Shoe: original accepted restored shoe/collision envelope, frozen laces and hand motion.
d=R/'shoelace_pretty';E=Path('/data/hymanzzs/codex/tying_E10_pretty_20261031/export');j=json.loads((E/'metadata.json').read_text());mapping=json.loads((d/'display-map.json').read_text());A=np.array(json.loads((d/'camera-design.json').read_text())['lab_scene_transform']);lace=np.load(E/'motion_lace.npy',mmap_mode='r');pos=np.load(E/'motion_positions.npy',mmap_mode='r');los=[];his=[]
for fi in mapping:
 v=lace[fi]@A[:3,:3].T+A[:3,3];a,b=bounds(v);a=np.minimum(a,v.mean(0)+[-.12,-.17,-.08]);b=np.maximum(b,v.mean(0)+[.12,.17,.08])
 for k,g in enumerate(j['geoms']):
  if 'shoe'in g['name']:continue
  p=A[:3,:3]@pos[fi,k]+A[:3,3]
  if np.linalg.norm(np.maximum(np.maximum(a-p,p-b),0))<.16:a=np.minimum(a,p-.03);b=np.maximum(b,p+.03)
 los.append(a);his.append(b)
path('shoelace_pretty',los,his,float(json.loads((d/'layout.json').read_text())['surface_z']))
