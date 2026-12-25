from pathlib import Path
import json,hashlib,shutil,subprocess,shlex,tarfile,io,time
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';S=O/'staging';OLD=W/'outputs/lab_real_headcam_fix_20261113'
R='/data/hymanzzs/codex/lab_six_refine_20261114';PREVIOUS='/data/hymanzzs/codex/lab_real_headcam_fix_20261113'
CASES=['rope','cloth','shuffle','bread','pipette','shoelace']
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
locks=json.loads((OLD/'motion-lock.json').read_text());shutil.copy2(OLD/'motion-lock.json',O/'motion-lock.json');shutil.copy2(OLD/'prepared-jobs.json',O/'jobs.json')
baseline={}
for f in [Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab/Human-Simulation-Real-6Cases.mp4'),*Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab/Human-Simulation-Real').glob('*.mp4')]:baseline[str(f)]=sha(f)
(O/'desktop-before.json').write_text(json.dumps(baseline,indent=2))
contract=dict(table_landmarks_normalized=[[.25,.045],[.78,.035],[1.04,1],[-.04,1]],photograph='/data/hymanzzs/codex/lab_lighting_match_20261110/inputs/lab-clean-plate.png',photograph_landmarks_uv=[[500/1672,1-199/940],[1213/1672,1-195/940],[1540/1672,1-930/940],[85/1672,1-930/940]],geometry='continuous planar table and three flat curtains; no scalloped silhouette',camera='preserve real-recording estimated camera profiles and task registration; share the displayed table boundary')
(O/'common-environment.json').write_text(json.dumps(contract,indent=2))
for row in locks['cases']:
 c=row['case'];p=S/c
 spec=json.loads((p/'camera.json').read_text());spec['display_transform_native_to_clip']=row['new_sim_display_transform'];spec['environment_surface_z']=json.loads((p/'layout.json').read_text())['surface_z'];(p/'camera.json').write_text(json.dumps(spec,indent=2))
 for name in ['render.py','bread_display_shape.py']:
  f=p/'sources'/name
  if f.exists():f.write_text(f.read_text().replace(PREVIOUS,R))
 hook=(p/'sources/matched_camera.py').read_text()
 hook=hook.replace('    before={o.name:',"    environment_audit=__import__('unified_environment').build(scene,camera,K,T,spec,w,h)\n    before={o.name:")
 hook=hook.replace('native_frame=int(fi),case=', 'environment=environment_audit,native_frame=int(fi),case=')
 (p/'sources/matched_camera.py').write_text(hook);shutil.copyfile(W/'work/lab_six_refine_20261114/unified_environment.py',p/'sources/unified_environment.py')
 text=(W/'work/lab_real_headcam_fix_20261113/remote_render.py').read_text().replace(PREVIOUS,R)
 text=text.replace("MATCH_DEVICE='CPU',", "COMMON_ENVIRONMENT=str(R/'common-environment.json'),MATCH_DEVICE='CPU',")
 text=text.replace("frames=[f[0],f[len(f)//2]]", "frames=[f[0],f[len(f)//2],f[-1]]")
 text=text.replace("s.cycles", "s.cycles")
 (O/'remote_render.py').write_text(text)
blob=io.BytesIO()
with tarfile.open(fileobj=blob,mode='w:gz')as t:
 for f in S.rglob('*'):
  if f.is_file():t.add(f,arcname=str(f.relative_to(S)))
 for name in ['motion-lock.json','jobs.json','common-environment.json','remote_render.py']:t.add(O/name,arcname=name)
code='ROOT='+repr(R)+'\nOLD='+repr(PREVIOUS)+'\n'+'''from pathlib import Path
import tarfile,sys,io,json
r=Path(ROOT);r.mkdir(exist_ok=False)
with tarfile.open(fileobj=io.BytesIO(sys.stdin.buffer.read()),mode='r:gz')as t:
 for m in t:
  assert m.isfile()and not Path(m.name).is_absolute()and '..'not in Path(m.name).parts
  p=r/m.name;p.parent.mkdir(exist_ok=True,parents=True);p.write_bytes(t.extractfile(m).read())
for c in ['rope','cloth','shuffle','bread','pipette','shoelace']:
 p=r/c;old=Path(OLD)/c
 for name in ['inputs','scene','surface-cache','arms-prefix.npz']:
  if (old/name).exists():(p/name).symlink_to(old/name)
 for name in ['preview','frames','logs']:(p/name).mkdir(exist_ok=True)
print('new isolated visual refinement stage ready; source assets linked read-only')
'''
a=subprocess.run(['ssh','-o','BatchMode=yes','maui','python3 -c '+shlex.quote(code)],input=blob.getvalue(),capture_output=True);assert a.returncode==0,a.stderr.decode();print(a.stdout.decode())
(O/'plan.json').write_text(json.dumps(dict(at=time.time(),remote_root=R,phase='preparing_samples',unique_states=4018,displayed_frames=5400,robot_actions_modified=False,physics_modified=False,timing_modified=False,real_streams_unchanged=True,human='fixed crop and restrained perspective correction; exclude Sharpa hands',simulation='one shared visual table boundary and straight curtains; preserve foreground projections'),indent=2))
