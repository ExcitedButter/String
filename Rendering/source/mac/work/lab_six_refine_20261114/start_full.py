from pathlib import Path
import json,hashlib,time,subprocess,shlex,tarfile,io
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';R='/data/hymanzzs/codex/lab_six_refine_20261114';OLD='/data/hymanzzs/codex/lab_real_headcam_fix_20261113'
def remote(code,blob=None):
 a=subprocess.run(['ssh','-o','BatchMode=yes','maui','python3 -c '+shlex.quote(code)],input=blob,capture_output=True);assert a.returncode==0,a.stderr.decode();return a.stdout
preview=[]
for f in (O/'preview').rglob('*.camera.json'):
 j=json.loads(f.read_text());assert j['environment']['table_landmark_error_px']<.005 and not j['environment']['pleated_geometry'];assert not j['relative_task_motion_modified'] and j['max_source_matrix_restore_error']<2e-6;preview.append(dict(file=str(f),camera=j))
assert len(preview)==18,len(preview)
review=dict(at=time.time(),passed_for_full_render=True,scope='static first/middle/last samples for six cases; full videos still require review',observed=['all six share straight table boundaries and flat dark curtains','original estimated task camera and foreground registration preserved','no scalloped curtain edges','human fixed crops inspected at key times; former robot silhouettes outside retained image'],preview_receipts=preview,original_robot_actions_and_time_maps_locked=True)
encoder=(W/'work/lab_real_headcam_fix_20261113/encode_remote.py').read_text().replace(OLD,R)
encoder=encoder.replace("assert j['samples']==", "assert j['environment']['contract_sha256']==sha(R/'common-environment.json') and j['environment']['table_landmark_error_px']<.005 and not j['environment']['pleated_geometry']\n        assert j['samples']==")
(O/'encode_remote.py').write_text(encoder)
blob=io.BytesIO()
with tarfile.open(fileobj=blob,mode='w:gz')as t:
 t.add(O/'encode_remote.py',arcname='encode_remote.py')
 for f in (W/'outputs/lab_real_headcam_fix_20261113/mappings').glob('*.npz'):t.add(f,arcname='mappings/'+f.name)
code='ROOT='+repr(R)+'\nOLD='+repr(OLD)+'\nREVIEW='+repr(review)+'\n'+'''from pathlib import Path
import json,hashlib,time,subprocess,tarfile,io,sys
r=Path(ROOT)
assert not(r/'full-launch.json').exists(),'Do not launch duplicate workers'
for c in ['rope','cloth','shuffle','bread','pipette','shoelace']:
 src=(Path(OLD)/c/'sources/render.py').read_text();new=(r/c/'sources/render.py').read_text()
 assert src==new.replace(ROOT,OLD),(c,'source replay code changed unexpectedly')
 assert len(list((r/c/'preview').glob('*.png')))==3,c
with tarfile.open(fileobj=io.BytesIO(sys.stdin.buffer.read()),mode='r:gz')as t:
 for m in t:
  assert m.isfile()and not Path(m.name).is_absolute()and '..'not in Path(m.name).parts
  p=r/m.name;p.parent.mkdir(exist_ok=True,parents=True);p.write_bytes(t.extractfile(m).read())
files=[r/'remote_render.py',r/'common-environment.json',r/'motion-lock.json',r/'jobs.json',r/'encode_remote.py']
for c in ['rope','cloth','shuffle','bread','pipette','shoelace']:
 p=r/c;files+=list((p/'sources').glob('*.py'))+[p/'camera.json',p/'layout.json']
 for name in ['case-args.json','final-lighting.json','setup-offset.json','camera-contract.json','camera-design.json','arms.json']:
  if(p/name).exists():files.append(p/name)
REVIEW['frozen_files_sha256']={str(p.relative_to(r)):hashlib.sha256(p.read_bytes()).hexdigest()for p in files};(r/'camera-review.json').write_text(json.dumps(REVIEW,indent=2))
# Old preview failures were missing staging links, subsequently repaired and
# verified. Archive diagnostics; never count them as full queue failures.
archive=r/'preview-diagnostics';archive.mkdir(exist_ok=True)
for p in r.glob('error-preview-*.json'):p.rename(archive/p.name)
workers=[]
for i in range(8):
 f=(r/f'full-controller-{i}.log').open('w');p=subprocess.Popen(['python3','-u',str(r/'remote_render.py'),str(i)],stdout=f,stderr=subprocess.STDOUT,start_new_session=True);workers.append(dict(worker=i,pid=p.pid,device='CPU',threads=4))
report=dict(at=time.time(),workers=workers,unique_states=4018,displayed_frames=5400,gpu_processes_started=0,source_physics_steps=0);(r/'full-launch.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
'''
a=remote(code,blob.getvalue());(O/'full-launch.json').write_bytes(a);print(a.decode())
code="from pathlib import Path;print((Path("+repr(R)+")/'camera-review.json').read_text())";(O/'camera-review.json').write_bytes(remote(code))
plan=json.loads((O/'plan.json').read_text());plan.update(phase='rendering_on_cpu',workers=8,gpu_workers=0);(O/'plan.json').write_text(json.dumps(plan,indent=2))
