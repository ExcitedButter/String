from pathlib import Path
import subprocess,shlex,json,time,hashlib,fcntl,tarfile,io,os
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_logo_refine_20261115';R='/data/hymanzzs/codex/lab_logo_refine_20261115'
lock=(O/'collection.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);(O/'collection.pid').write_text(str(os.getpid()))
def remote(code,timeout=35):
    p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10','maui','/data/hf_home/envs/deform360_full/bin/python -c '+shlex.quote(code)],capture_output=True,timeout=timeout)
    assert p.returncode==0,p.stderr.decode(errors='replace')[-1500:]
    return p.stdout
last=None
while True:
    d=json.loads(remote('from pathlib import Path;print((Path('+repr(R)+')/"status.json").read_text())'));t=O/'status.tmp';t.write_text(json.dumps(d,indent=2));t.replace(O/'status.json')
    key=(d['phase'],d.get('native_done',0)//50)
    if key!=last:print(json.dumps(d),flush=True);last=key
    if d['phase']=='failed':raise RuntimeError(d)
    if d['phase']=='ready':break
    time.sleep(20)
code='''from pathlib import Path
import tarfile,sys
r=Path(ROOT)
with tarfile.open(fileobj=sys.stdout.buffer,mode='w|gz')as t:
 for p in (r/'cloth/delivery').iterdir():
  if p.is_file():t.add(p,arcname=p.name)
 for n in ['camera-review.json','invariant-inputs.json','source-provenance.json','selected-palette.json','full-launch.json']:
  t.add(r/n,arcname=n)
'''.replace('ROOT',repr(R))
b=remote(code,180);dest=O/'native';dest.mkdir(exist_ok=True)
with tarfile.open(fileobj=io.BytesIO(b),mode='r:gz')as t:
    for m in t:
        assert m.isfile()and'/'not in m.name
        (dest/m.name).write_bytes(t.extractfile(m).read())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
j=json.loads((dest/'cloth-estimated-head-camera.json').read_text());assert sha(dest/'cloth-estimated-head-camera.mp4')==j['sha256'];assert sha(dest/'all-source-receipts.json')==j['receipts_sha256'];assert j['frames']==900 and j['full_decode_passed']and j['cloth_vertex_count']==14948 and j['native_source_frame_count']==3865
(O/'collection-status.json').write_text(json.dumps(dict(phase='collected_pending_visual_review',at=time.time(),native_sha256=j['sha256']),indent=2));print('COLLECTED; full visual review remains',flush=True)
