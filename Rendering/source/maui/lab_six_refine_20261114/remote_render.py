"""Bounded single queue on existing Maui CPU resources. No GPU/job mutation."""
from pathlib import Path
import os,json,subprocess,sys,fcntl,time,hashlib
R=Path('/data/hymanzzs/codex/lab_six_refine_20261114')
PY='/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11'
def command(case,frames,preview,worker):
 p=R/case;w=640 if preview else 1280;samples=16 if preview else 48 if case=='shoelace'else 96;out=p/('preview'if preview else'frames');base=[PY,'-u',str(p/'sources/render.py')]
 if case in ['rope','cloth','shuffle']:
  d=json.loads((p/'case-args.json').read_text());base+=['--case',case,'--look','lab','--display-offset-y',str(.4 if case!='shuffle'else .27),'--scene-root',d['lab_scene_root'],'--references',d['references'],'--table-layout',str(p/'layout.json'),'--material-map',d['material_map'],'--lab-camera-file',d['lab_camera_file'],'--camera-file',d['lab_camera_file'],'--view','head','--output',str(out),'--width',str(w),'--height',str(w*9//16),'--samples',str(samples),'--frames',','.join(map(str,frames))]
 elif case=='bread':base+=['--root',str(p),'--out',str(out),'--frames',','.join(map(str,frames)),'--width',str(w),'--height',str(w*9//16),'--samples',str(samples)]
 elif case=='pipette':base+=['--root',str(p),'--look','lab','--out',str(out),'--frames',','.join(map(str,frames)),'--width',str(w),'--height',str(w*9//16),'--samples',str(samples)]
 else:base+=['--allocation',('preview-'if preview else'final-')+str(worker),'--out',str(out),'--device','CPU','--threads','2'if preview else'4','--frames',','.join(map(str,frames))]
 env=os.environ.copy();env.update(CUDA_VISIBLE_DEVICES='',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='2'if preview else'4',PYTHONPATH=str(p/'sources')+':/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',COMMON_ENVIRONMENT=str(R/'common-environment.json'),MATCH_DEVICE='CPU',MATCH_WIDTH=str(w),MATCH_SAMPLES=str(samples),MATCH_THREADS='2'if preview else'4',MATCH_CAMERA=str(p/'camera.json'),MATCH_LAYOUT=str(p/'layout.json'),LAB_LIGHTING_PROFILE=str((p/'final-lighting.json')if(p/'final-lighting.json').exists()else Path('/data/hymanzzs/codex/lab_lighting_match_20261110/final-lighting.json')))
 if not preview and os.environ.get('MATCH_APPROVED_GPU'):
  uuid=os.environ['MATCH_APPROVED_GPU'];env.update(CUDA_VISIBLE_DEVICES=uuid,MATCH_DEVICE='GPU')
  if case=='shoelace':base[base.index('--device')+1]='GPU';base+=['--uuid',uuid]
 return base,env
def main():
 preview='--preview'in sys.argv;wid=int(sys.argv[-1]);lk=(R/f'{"preview"if preview else"final"}-worker-{wid}.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB)
 if preview:
  rows=json.loads((R/'motion-lock.json').read_text())['cases'];jobs=[]
  for r in rows:
   f=r['native_render_indices'];frames=[f[0],f[len(f)//2],f[-1]]
   jobs.append(dict(case=r['case'],frames=frames))
 else:
  review=json.loads((R/'camera-review.json').read_text());assert review['passed_for_full_render']
  for rel,expected in review['frozen_files_sha256'].items():assert hashlib.sha256((R/rel).read_bytes()).hexdigest()==expected,rel
  jobs=json.loads((R/'jobs.json').read_text())
 (R/'done').mkdir(exist_ok=True);(R/'claims').mkdir(exist_ok=True)
 for ji,j in enumerate(jobs):
  if preview and ji%2!=wid:continue
  key=('preview-'if preview else'')+str(ji);done=R/'done'/f'{key}.json';claim=R/'claims'/key
  if done.exists():continue
  try:claim.mkdir()
  except FileExistsError:continue
  (claim/'owner.json').write_text(json.dumps(dict(pid=os.getpid(),worker=wid,case=j['case'],frames=j['frames'],started=time.time())))
  args,env=command(j['case'],j['frames'],preview,wid);start=time.time();log=R/j['case']/'logs'/f'{key}.log'
  with log.open('w')as f:proc=subprocess.run(args,env=env,stdout=f,stderr=subprocess.STDOUT)
  result=dict(**j,returncode=proc.returncode,elapsed=time.time()-start,log=str(log),worker=wid,pid=os.getpid())
  if proc.returncode:
   (R/f'error-{key}.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True);return
  out=R/j['case']/('preview'if preview else'frames')
  assert all((out/f'frame-{fi:04d}.png').exists()for fi in j['frames'])
  done.write_text(json.dumps(result,indent=2));(claim/'owner.json').unlink();claim.rmdir();print(json.dumps(result),flush=True)
 (R/f'{"preview"if preview else"final"}-worker-{wid}-complete.json').write_text(json.dumps(dict(at=time.time(),pid=os.getpid())))
if __name__=='__main__':main()
