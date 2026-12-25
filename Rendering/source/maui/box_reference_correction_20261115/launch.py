"""One approved renderer per Maui GPU, disjoint exact-source replay frames."""
from pathlib import Path
import os,json,time,subprocess,hashlib,fcntl
R=Path('/data/hymanzzs/codex/box_reference_correction_20261115');G1='GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8';G3='GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
lk=(R/'launch.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB);assert not(R/'launch.json').exists(),'Do not launch duplicate renderer'
review=json.loads((R/'preview-review.json').read_text());assert review['passed']and review['scope']=='static'
info=json.loads((R/'scene.json').read_text());assert info['reference_video_sha256']=='383f2c810dddd4144ca600e552a54fdd8c766d011cbc82f5b34823c76f8cc449'
apps=subprocess.check_output(['nvidia-smi','--query-compute-apps=gpu_uuid,pid,used_memory','--format=csv,noheader,nounits'],text=True)
rows=[r.split(',')for r in apps.splitlines()if r.startswith(G1)];assert len(rows)==1 and int(rows[0][1])==2233795 and int(rows[0][2])<125000,rows
assert not any(r.startswith(G3)for r in apps.splitlines()),'Approved GPU3 no longer idle'
mem=subprocess.check_output(['nvidia-smi','--query-gpu=uuid,memory.used','--format=csv,noheader,nounits'],text=True);assert next(int(r.split(',')[1])for r in mem.splitlines()if r.startswith(G3))<=10
F=R/'frames';F.mkdir(exist_ok=True)
for fi in review['frames']:
 for ext in ['.png','.json','.camera.json']:
  src=R/'preview'/f'frame-{fi:04d}{ext}';assert src.exists();assert not(F/src.name).exists();os.link(src,F/src.name)
files=['render.py','scene.json','scene.npz','camera.json','common-environment.json','unified_environment.py','matched_camera.py','source-receipts.json']
(R/'render-lock.json').write_text(json.dumps(dict(at=time.time(),files={n:sha(R/n)for n in files},source_execution_unchanged=True,calibration='estimated visual table registration',native_physics_steps=0),indent=2))
missing=sorted(set(range(1632))-set(review['frames']));split=(len(missing)+1)//2;shards=[missing[:split],missing[split:]];workers=[];processes=[]
for ix,g,frames in zip([1,3],[G1,G3],shards):
 e=os.environ.copy();e.update(CUDA_VISIBLE_DEVICES=g,MATCH_DEVICE='GPU',MATCH_THREADS='16',MATCH_WIDTH='1280',MATCH_SAMPLES='64',MATCH_CAMERA=str(R/'camera.json'),COMMON_ENVIRONMENT=str(R/'common-environment.json'),PYTHONPATH='/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='16')
 f=(R/f'gpu-{ix}.log').open('w');p=subprocess.Popen(['/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11',str(R/'render.py'),'--frames',','.join(map(str,frames)),'--out','frames'],env=e,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);workers.append(dict(gpu_index=ix,gpu_uuid=g,pid=p.pid,frames=frames));processes.append(p)
assert not(set(shards[0])&set(shards[1]));report=dict(at=time.time(),pid=os.getpid(),supervisor=True,phase='two_approved_gpu_rendering',workers=workers,frames=1632,preview_pngs_reused=len(review['frames']),preserved_service_pid=2233795,other_task_processes_stopped=False,source_execution_unchanged=True,reference_video_sha256=info['reference_video_sha256'])
(R/'launch.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items()if k!='workers'}|{'worker_pids':[w['pid']for w in workers]}),flush=True)
codes=[p.wait()for p in processes];report.update(completed_at=time.time(),returncodes=codes,phase='rendered'if not any(codes)else'failed');(R/'launch.json').write_text(json.dumps(report,indent=2));assert codes==[0,0],codes
