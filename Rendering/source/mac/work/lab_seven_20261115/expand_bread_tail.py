"""After purple shoe rendering finishes, use both approved GPUs on remaining bread frames."""
from pathlib import Path
import os,json,time,signal,subprocess,fcntl,hashlib
R=Path('/data/hymanzzs/codex/lab_seven_20261115');D=R/'bread_lab';S=R/'shoelace_lab';G1='GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8';G3='GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b';lock=(D/'tail-expansion.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
assert not(D/'tail-expansion.json').exists(),'Do not duplicate tail workers'
sj=json.loads((S/'frames-launch.json').read_text());assert sj.get('returncode')==0,'Shoe must finish naturally first'
j=json.loads((D/'frames-launch.json').read_text());pid=j['renderer_pid'];supervisor=j['pid']
def active(p):
 q=Path('/proc')/str(p)/'stat'
 return q.exists()and q.read_text().rsplit(')',1)[1].split()[0]!='Z'
def apps():return subprocess.check_output(['nvidia-smi','--query-compute-apps=gpu_uuid,pid','--format=csv,noheader,nounits'],text=True)
a=apps();one=[l.split(',')for l in a.splitlines()if l.startswith(G1)];assert len(one)==1 and int(one[0][1])==2233795,one
three=[l.split(',')for l in a.splitlines()if l.startswith(G3)];assert len(three)==1 and int(three[0][1])==pid,three
cmd=(Path('/proc')/str(pid)/'cmdline').read_bytes().replace(b'\0',b' ').decode();assert str(D/'sources/render.py')in cmd and os.getpgid(pid)==pid
os.killpg(pid,signal.SIGTERM)
for _ in range(150):
 if not active(pid)and not active(supervisor):break
 time.sleep(.1)
assert not active(pid)and not active(supervisor),'Original compute/controller must be dead before resuming'
a=apps();assert not any(l.startswith(G3)for l in a.splitlines());one=[l.split(',')for l in a.splitlines()if l.startswith(G1)];assert len(one)==1 and int(one[0][1])==2233795
old=json.loads((D/'frames-launch.json').read_text());assert old['returncode']!=0;(D/'single-gpu-launch-history.json').write_text(json.dumps(old,indent=2))
valid=[];mapping=json.loads((D/'display-map.json').read_text())
for i in range(900):
 p=D/'frames'/f'frame-{i:04d}.png'
 if not all(x.exists()for x in[p,p.with_suffix('.json'),p.with_suffix('.camera.json')]):continue
 src=json.loads(p.with_suffix('.json').read_text());cam=json.loads(p.with_suffix('.camera.json').read_text());assert src['frame']==mapping[i]and src['output_frame']==i and src['plate_material']['shared_by_both_plates']and cam['resolution']==[1280,720]and cam['samples']==96
 valid.append(i)
missing=sorted(set(range(900))-set(valid));assert missing;split=(len(missing)+1)//2;shards=[missing[:split],missing[split:]];workers=[];processes=[]
for index,g,frames in zip([1,3],[G1,G3],shards):
 if not frames:continue
 e=os.environ.copy();e.update(CUDA_VISIBLE_DEVICES=g,MATCH_DEVICE='GPU',MATCH_THREADS='16',MATCH_WIDTH='1280',MATCH_SAMPLES='96',MATCH_CAMERA=str(D/'camera.json'),COMMON_ENVIRONMENT=str(R/'common-environment.json'),LAB_LIGHTING_PROFILE=str(D/'final-lighting.json'),PYTHONPATH=str(D/'sources')+':/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='16')
 f=(D/'logs'/f'tail-gpu-{index}.log').open('w');p=subprocess.Popen(['/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11',str(D/'sources/render.py'),'--root',str(D),'--out',str(D/'frames'),'--frames',','.join(map(str,frames)),'--width','1280','--height','720','--samples','96'],env=e,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);workers.append(dict(gpu=index,gpu_uuid=g,pid=p.pid,frames=frames));processes.append(p)
report=dict(task='bread_lab',pid=os.getpid(),phase='two_gpu_tail_rendering',old_own_renderer_pid=pid,old_own_supervisor_pid=supervisor,old_compute_death_verified=True,valid_frames_preserved=len(valid),workers=workers,preserved_model_service_pid=2233795,source_camera_geometry_material_unchanged=True,started=time.time());(D/'tail-expansion.json').write_text(json.dumps(report,indent=2));(D/'frames-launch.json').write_text(json.dumps(report,indent=2));print('Tail workers started',len(valid),'valid preserved',[(w['gpu'],w['pid'],len(w['frames']))for w in workers],flush=True)
codes=[p.wait()for p in processes];report.update(returncode=next((c for c in codes if c),0),returncodes=codes,ended=time.time(),phase='rendered'if not any(codes)else'failed');(D/'tail-expansion.json').write_text(json.dumps(report,indent=2));(D/'frames-launch.json').write_text(json.dumps(report,indent=2));assert codes==[0]*len(codes)
