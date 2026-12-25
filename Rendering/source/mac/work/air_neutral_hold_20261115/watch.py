from pathlib import Path
import json,time,subprocess,shlex,fcntl,tarfile,io,hashlib,sys
W=Path(__file__).resolve().parents[2];O=W/'outputs/air_neutral_hold_20261115';R='/data/hymanzzs/codex/air_neutral_hold_20261115';lock=(O/'collection.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);last=None

def remote(code,timeout=35):
 p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10','maui','python3 -c '+shlex.quote(code)],capture_output=True,timeout=timeout)
 if p.returncode:raise RuntimeError(p.stderr.decode(errors='replace')[-1500:])
 return p.stdout
while True:
 try:
  d=json.loads(remote('from pathlib import Path;print((Path('+repr(R)+')/"status.json").read_text())'));tmp=O/'status.tmp';tmp.write_text(json.dumps(d,indent=2));tmp.replace(O/'status.json')
  key=(d['phase'],d.get('last_complete_frame',0)//50)
  if key!=last:print(json.dumps(d),flush=True);last=key
  if d['phase']=='failed':raise ValueError(d)
  if d['phase']=='settled_pending_motion_visual_review':
   code='''from pathlib import Path
import subprocess,json,os,time
r=Path(ROOT);p=r/'final-controller.json'
if not p.exists():
 assert json.loads((r/'motion-preview-review.json').read_text())['passed'];e=os.environ.copy();e.update(PYTHONPATH=str(r/'runtime'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4');f=(r/'final-controller.log').open('w');q=subprocess.Popen(['/data/hf_home/envs/deform360_full/bin/python',str(r/'finish.py')],env=e,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);p.write_text(json.dumps(dict(pid=q.pid,at=time.time()),indent=2));print('Full frame rendering launched',q.pid)
'''.replace('ROOT',repr(R));print(remote(code).decode(),flush=True)
  if d['phase']=='ready':break
 except (subprocess.TimeoutExpired,RuntimeError)as e:print('Read/connection issue',type(e).__name__,flush=True)
 time.sleep(25)
code='''from pathlib import Path
import tarfile,sys
r=Path(ROOT)/'delivery'
with tarfile.open(fileobj=sys.stdout.buffer,mode='w|gz')as t:
 for p in r.iterdir():
  if p.is_file():t.add(p,arcname=p.name)
'''.replace('ROOT',repr(R));b=remote(code,180)
with tarfile.open(fileobj=io.BytesIO(b),mode='r:gz')as t:
 for m in t:
  assert m.isfile()and '/'not in m.name;(O/m.name).write_bytes(t.extractfile(m).read())
for name,h in json.loads((O/'delivery-sha256.json').read_text()).items():assert hashlib.sha256((O/name).read_bytes()).hexdigest()==h
(O/'delivery-status.json').write_text(json.dumps(dict(phase='downloaded_pending_visual_review',at=time.time()),indent=2));print('Air movies collected and SHA verified; actual final visual review remains',flush=True)
