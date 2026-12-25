from pathlib import Path
import json,sys,hashlib,struct,numpy as np,csv
from scipy.spatial import cKDTree
R=Path('/data/hymanzzs/codex/air_neutral_hold_20261115');S=R/'source';N=int(sys.argv[1]);Q=R/f'prefix-source-{N:04d}';Q.mkdir(exist_ok=False);assert N%4==0;assert(R/f'run/fluid{N:04d}.airdump').exists();rec={'scope':'partial simulation preview only','last_frame':N,'rest_decision_pending':True};frames=list(range(0,N+1,4))
assert all(hashlib.sha256((R/k).read_bytes()).hexdigest()==h for k,h in json.loads((R/'frozen-run.json').read_text()).items())
sys.path.insert(0,str(R/'AERO/tool/plane'));from bgeo import read_bgeo
z=np.load(S/'task-scene.npz');a={k:z[k] for k in z.files};init=a['plane'][0];v0,f0=read_bgeo(R/'run/surface_0.bgeo');tr=cKDTree(v0);di,ix=tr.query(init);assert di.max()<2e-6 and len(np.unique(ix))==len(ix)
h=np.load(S/'asset/hand_right_release_kf.npy');di,hi=tr.query(h[0]);assert di.max()<2e-6 and len(np.unique(hi))==len(hi);other=np.setdiff1d(np.arange(len(v0)),np.r_[ix,hi]);sel=json.loads((S/'scene.json').read_text())['bodies'][0]['dirichlet'][0]['select'];held=static=opening=0.;samples=[]
for f in frames:
 v,tri=read_bgeo(R/f'run/surface_{f}.bgeo');assert np.isfinite(v).all() and np.array_equal(tri,f0);x=v[ix];samples.append(x)
 if f<=40:held=max(held,float(np.abs(x[sel]-init[sel]).max()))
 static=max(static,float(np.abs(v[other]-v0[other]).max()));opening=max(opening,float(np.abs(v[hi]-h[f//4]).max()))
assert max(held,static,opening)<2e-6
x=np.array(samples,np.float32);full=np.empty((N+1,*init.shape),np.float32);full[::4]=x
for j in range(1,4):full[j:N:4]=x[:-1]*(1-j/4)+x[1:]*(j/4)
a['plane']=full;np.savez_compressed(Q/'task-scene.npz',**a)
z=np.load(S/'robot-highres.npz');np.savez_compressed(Q/'robot-highres.npz',**{k:(z[k][:N+1] if k.startswith('poses_') else z[k]) for k in z.files});(Q/'robot-highres.json').write_bytes((S/'robot-highres.json').read_bytes());z=np.load(S/'camera.npz');np.savez(Q/'camera.npz',**{k:z[k][:N+1] for k in z.files});d=json.loads((S/'task-scene.json').read_text());d['frames']=N+1;(Q/'task-scene.json').write_text(json.dumps(d,indent=2))
air=Q/'air';air.mkdir(exist_ok=True);ar=[]
for f in frames:
 b=(R/f'run/fluid{f:04d}.airdump').read_bytes();assert b[:8]==b'AIRDUMP2';dim,cells,h0,level,nt,nc=struct.unpack_from('<iifiqi',b,8);tags=[b[36+8*i:44+8*i].rstrip(b'\0').decode() for i in range(nc)];dtype=np.dtype([('head','<i4',4),('type','u1',cells),('data','<f4',(nc,cells))]);assert len(b)==36+8*nc+nt*dtype.itemsize;tiles=np.frombuffer(b,dtype,count=nt,offset=36+8*nc);dye=tiles['data'][:,tags.index('dye')];ti,ci=np.nonzero((dye>.003)&np.isfinite(dye)&((tiles['type']&15)!=4));head=tiles['head'][ti];sz=h0/2.**head[:,3];abc=np.column_stack([ci//64,(ci//8)%8,ci%8]);xyz=((head[:,:3]*8+abc+.5)*sz[:,None]).astype(np.float32);rad=np.maximum(sz*.9,.008).astype(np.float32);den=(np.clip(dye[ti,ci],0,1)*(sz/rad)**3).astype(np.float32);np.savez_compressed(air/f'{f:04d}.npz',points=xyz,radius=rad,dye=den,cell_dye=dye[ti,ci],cell_size=sz.astype(np.float32));ar.append(dict(frame=f,raw_sha256=hashlib.sha256(b).hexdigest(),points=len(xyz),tiles=nt,level=level))
stats=list(csv.DictReader((R/'run/stats.csv').open()));stats=[s for s in stats if s.get('max_penetration')];mp=max(float(s['max_penetration']) for s in stats);assert mp<.001,mp

report=dict(scope='partial simulation preview; release and flight only, rest decision pending',ending_frame=N,physics_duration_s=N*.005,saved_samples=len(frames),source_frames=frames,release_time_s=.2,fully_open_time_s=.34,initial_velocity=[0,0,0],arm_throw=False,settling=rec,max_held_vertex_error_before_release_m=held,max_static_collider_error_m=static,max_opening_hand_replay_error_m=opening,maximum_reported_penetration_m=mp,source_geometry_sha256=hashlib.sha256(full.tobytes()).hexdigest(),all_states_finite=True,topology_constant=True,air_samples=ar)
(R/'early-physics-audit.json').write_text(json.dumps(report,indent=2));print('EXPORTED',N,len(frames),flush=True)

style=R/'render_gpu.py';locks=dict(source_frame_end=N,width=1920,height=1080,samples=96,original_render_style_sha256=hashlib.sha256(style.read_bytes()).hexdigest(),frozen_run_sha256=hashlib.sha256((R/'frozen-run.json').read_bytes()).hexdigest(),frames={str(f):dict(surface_sha256=hashlib.sha256((R/f'run/surface_{f}.bgeo').read_bytes()).hexdigest(),air_sha256=hashlib.sha256((R/f'run/fluid{f:04d}.airdump').read_bytes()).hexdigest())for f in frames});(Q/'prefix-input-lock.json').write_text(json.dumps(locks,indent=2))
