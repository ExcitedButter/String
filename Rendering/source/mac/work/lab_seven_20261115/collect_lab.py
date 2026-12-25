from pathlib import Path
import json,subprocess,time,tarfile,io,shlex,sys,fcntl
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';R='/data/hymanzzs/codex/lab_seven_20261115';names=['bread_lab','shoelace_lab'];lk=(O/'collection.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB)
def remote(c,timeout=40):
 p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10','maui','python3 -c '+shlex.quote(c)],capture_output=True,timeout=timeout)
 if p.returncode:raise RuntimeError(p.stderr.decode(errors='replace')[-1000:])
 return p.stdout
done=set();last=None
while len(done)<len(names):
 try:
  c='''from pathlib import Path;import json,time
r=Path(ROOT);rows=[]
for n in NAMES:
 d=r/n;p=d/'frames-launch.json';j=json.loads(p.read_text())if p.exists()else{};rows.append(dict(task=n,frames=sum(all((d/'frames'/f'frame-{i:04d}{s}').exists()for s in['.png','.json','.camera.json'])for i in range(900)),launch=j))
print(json.dumps(dict(at=time.time(),tasks=rows)))
'''.replace('ROOT',repr(R)).replace('NAMES',repr(names));s=json.loads(remote(c));(O/'render-status.json').write_text(json.dumps(s,indent=2));current=tuple(r['frames']//100 for r in s['tasks'])
  if current!=last:print(json.dumps({r['task']:r['frames']for r in s['tasks']}),flush=True);last=current
  for row in s['tasks']:
   n=row['task']
   if n in done or row['frames']<900:continue
   p=subprocess.run(['ssh','-o','BatchMode=yes','maui',f'/data/hf_home/envs/deform360_full/bin/python {R}/encode_task.py {n}'],capture_output=True,text=True,timeout=240);assert p.returncode==0,p.stderr[-2500:];print(p.stdout,flush=True)
   c='''from pathlib import Path;import tarfile,sys;r=Path(ROOT)/NAME
with tarfile.open(fileobj=sys.stdout.buffer,mode='w|gz')as t:
 for p in(r/'delivery').glob('*'):
  if p.suffix in['.mp4','.json']:t.add(p,arcname=p.name)
 for n in['frames-launch.json','render-lock.json','preview-review.json','camera.json','display-map.json']:t.add(r/n,arcname=n)
'''.replace('ROOT',repr(R)).replace('NAME',repr(n));b=remote(c,timeout=180);dest=O/'native'/n;dest.mkdir(parents=True,exist_ok=True)
   with tarfile.open(fileobj=io.BytesIO(b),mode='r:gz')as t:
    for m in t:
     assert m.isfile()and '/'not in m.name;(dest/m.name).write_bytes(t.extractfile(m).read())
   done.add(n);(O/'collected.json').write_text(json.dumps(dict(at=time.time(),complete=len(done)==2,tasks=sorted(done)),indent=2));print('COLLECTED',n,flush=True)
 except (subprocess.TimeoutExpired,RuntimeError)as e:print('Connection/check issue',type(e).__name__,flush=True)
 if len(done)<2:time.sleep(20)
