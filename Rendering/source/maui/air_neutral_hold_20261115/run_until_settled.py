from pathlib import Path
import subprocess,os,json,time,hashlib,fcntl,re,csv,sys,traceback
import numpy as np
from scipy.spatial import cKDTree
R=Path('/data/hymanzzs/codex/air_neutral_hold_20261115');G='GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b';S=R/'status.json';lock=(R/'workflow.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
sys.path.insert(0,str(R/'AERO/tool/plane'));from bgeo import read_bgeo
P=json.loads((R/'settling-policy.json').read_text());q=None

def state(phase,**kw):
 d=dict(phase=phase,pid=os.getpid(),at=time.time(),**kw);tmp=S.with_suffix('.tmp');tmp.write_text(json.dumps(d,indent=2));tmp.replace(S)
def box_finished():
 p=R.with_name('lab_seven_20261115')/'box_pretty/frames-launch.json'
 if not p.exists():return False
 d=json.loads(p.read_text());rc=d.get('returncode')
 if rc is not None and rc!=0:raise RuntimeError('Pretty box did not finish; retain GPU queue without launching physics')
 return rc==0
def idle(g):
 active=subprocess.check_output(['nvidia-smi','-i',g,'--query-compute-apps=pid','--format=csv,noheader,nounits'],text=True).strip();mem=int(subprocess.check_output(['nvidia-smi','-i',g,'--query-gpu=memory.used','--format=csv,noheader,nounits'],text=True).strip());return not active and mem<10
try:
 state('checking');assert not (R/'run/surface_0.bgeo').exists()
 while not box_finished() or not idle(G):
  state('waiting_for_pretty_box_gpu',gpu=G,reason='Only start after the current authorized box render exits; no other processes stopped.');time.sleep(20)
 (R/'gpu-start.json').write_text(json.dumps(dict(at=time.time(),gpu=G,sharing_explicitly_approved=False,existing_processes=subprocess.check_output(['nvidia-smi','-i',G,'--query-compute-apps=pid,used_memory','--format=csv,noheader,nounits'],text=True)),indent=2))
 env=os.environ.copy();env.update(CUDA_VISIBLE_DEVICES=G,CUDA_DEVICE_ORDER='PCI_BUS_ID',LD_LIBRARY_PATH='/usr/local/cuda/lib64:'+env.get('LD_LIBRARY_PATH',''),OMP_NUM_THREADS='4',OPENBLAS_NUM_THREADS='1')
 args=[str(R/'build/aero_run'),str(R/'source/scene.json'),'--profile','s7']
 with (R/'check.log').open('w') as f:subprocess.run(args+['--check'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
 files=[R/'build/aero_run',*sorted(p for p in (R/'source').rglob('*') if p.is_file())];(R/'frozen-run.json').write_text(json.dumps({str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},indent=2))
 log=(R/'simulation.log').open('w');q=subprocess.Popen(args,env=env,stdout=log,stderr=subprocess.STDOUT);selected=None;mapping=None;last_report=None;settle=None;visible_cache={};visible_passes=[];last_visible=-1
 while True:
  time.sleep(5);code=q.poll();ls=[x for x in (R/'simulation.log').read_text().splitlines() if re.search(r'\bframe\s+\d+\s+t',x)];frame=int(re.search(r'\bframe\s+(\d+)',ls[-1])[1]) if ls else 0
  info=dict(gpu=G,child_pid=q.pid,last_complete_frame=frame,max_frames=P['max_frames'],last_frame_log=ls[-1] if ls else None)
  if (R/'run/sheet.csv').exists():
   rows=list(csv.DictReader((R/'run/sheet.csv').open()));rows=[x for x in rows if x.get('speed_max') and x.get('finite')]
   if rows:info.update(simulation_time_s=float(rows[-1]['t']),last_max_vertex_speed_m_s=float(rows[-1]['speed_max']))
  else:rows=[]
  F=frame//4*4
  if F*.005>=P['min_time_s'] and rows:
   t=F*.005;window=[x for x in rows if t-P['quiet_window_s']-1e-8<=float(x['t'])<=t+1e-8]
   quiet=len(window)>10 and float(window[0]['t'])<=t-P['quiet_window_s']+.001 and all(int(x['finite'])==1 and float(x['speed_max'])<=P['max_vertex_speed_m_s'] for x in window)
   if quiet and (R/f'run/surface_{F}.bgeo').exists() and (R/f'run/fluid{F:04d}.airdump').exists():
    if mapping is None:
     initial=np.load(R/'source/task-scene.npz')['plane'][0];v0,_=read_bgeo(R/'run/surface_0.bgeo');dist,mapping=cKDTree(v0).query(initial);assert max(dist)<2e-6
    x,_=read_bgeo(R/f'run/surface_{F}.bgeo');F0=F-round(P['quiet_window_s']/.005);x0,_=read_bgeo(R/f'run/surface_{F0}.bgeo');delta=float(np.linalg.norm(x[mapping]-x0[mapping],axis=1).max());top=float(np.load(R/'source/task-scene.npz')['table'][:,2].max());gap=float(x[mapping,2].min()-top)
    info.update(quiet_window_displacement_m=delta,table_gap_m=gap)
    if delta<=P['max_vertex_window_displacement_m'] and -.001<=gap<=P['table_clearance_max_m']:
     selected=F;settle=dict(first_frame=F0,last_frame=F,window_s=P['quiet_window_s'],max_vertex_speed_m_s=max(float(a['speed_max']) for a in window),max_vertex_displacement_m=delta,min_table_gap_m=gap,finite=True);break
  VF=(frame//4-1)*4
  if VF>=round(P['min_time_s']/.005) and VF!=last_visible:
   last_visible=VF;frames=list(range(VF-80,VF+1,4))
   if mapping is None:
    initial=np.load(R/'source/task-scene.npz')['plane'][0];v0,_=read_bgeo(R/'run/surface_0.bgeo');dist,mapping=cKDTree(v0).query(initial);assert max(dist)<2e-6
   for f in frames:
    if f not in visible_cache:visible_cache[f]=read_bgeo(R/f'run/surface_{f}.bgeo')[0][mapping]
   visible_cache={k:v for k,v in visible_cache.items() if k>=frames[0]};vx=np.array([visible_cache[f] for f in frames]);span=float(np.linalg.norm(np.ptp(vx,axis=0),axis=1).max());cs=float(np.linalg.norm(np.ptp(vx.mean(1),axis=0)));top=float(np.load(R/'source/task-scene.npz')['table'][:,2].max());gap=float(vx[-1,:,2].min()-top)
   good=span<.0015 and cs<.00025 and -.001<=gap<=.003 and np.isfinite(vx).all()
   info['visible_rest']=dict(first_frame=frames[0],last_frame=VF,max_vertex_range_m=span,centroid_range_m=cs,table_gap_m=gap,passed=bool(good))
   (R/'visible-rest-progress.json').write_text(json.dumps(info['visible_rest'],indent=2))
   if good:visible_passes.append(VF)
   else:visible_passes=[]
   if len(visible_passes)>=2 and visible_passes[-1]-visible_passes[0]>=8:
    selected=VF;wr=[x for x in rows if frames[0]*.005<=float(x['t'])<=VF*.005];settle=dict(first_frame=frames[0],last_frame=VF,window_s=.4,max_vertex_speed_m_s=max(float(x['speed_max']) for x in wr),max_vertex_displacement_m=span,max_vertex_range_m=span,centroid_range_m=cs,min_table_gap_m=gap,finite=True,confirmation_frames=visible_passes,method='Full sampled 3D vertex envelope <1.5mm and centroid envelope <0.25mm across 0.4s, twice confirmed; no imposed rest pose or frozen frames.');break
  state('simulating',**info)
  if code is not None:raise RuntimeError(f'Runner ended ({code}) without satisfying rest conditions at frame {frame}')
 if q.poll() is None:q.terminate()
 q.wait(timeout=60);log.close();(R/'settling-receipt.json').write_text(json.dumps(dict(**settle,runner_exit_code=q.returncode,exit_reason='Measured rest condition reached; stopped beyond the last verified saved frame.',policy=P),indent=2));state('settled',ending_frame=selected,settling=settle)
 state('exporting',ending_frame=selected);subprocess.run([sys.executable,str(R/'export_final.py')],check=True)
 state('settled_pending_motion_visual_review',ending_frame=selected,physics_audit=str(R/'physics-audit.json'))
except BaseException as e:
 if q is not None and q.poll() is None:
  q.terminate()
  try:q.wait(timeout=30)
  except subprocess.TimeoutExpired:q.kill();q.wait()
 state('failed',error=repr(e));traceback.print_exc();raise
