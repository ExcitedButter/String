"""Finish CPU-held tail states on the now-idle own approved GPU, preserving PNGs."""
from pathlib import Path
import json,subprocess,os,signal,time,hashlib,traceback
R=Path('/data/hymanzzs/codex/pipette_cleanup_20261115');G='GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert not(R/'gpu-recovery.json').exists(),'Inspect existing recovery before repeating'
data=subprocess.run(['nvidia-smi','--query-compute-apps=gpu_uuid,pid,used_memory','--format=csv,noheader,nounits'],capture_output=True,text=True,check=True).stdout
rows=[r.split(',')for r in data.splitlines()if r.startswith(G)];assert len(rows)==1 and int(rows[0][1])==2233795,rows
launch=json.loads((R/'launch.json').read_text());stopped=[]
for w in launch['workers']:
    pid=w['pid'];p=Path('/proc')/str(pid)
    if not(p/'cmdline').exists():continue
    cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode()
    if not cmd:continue
    assert str(R/'run.py')in cmd and ' worker 'in cmd,(pid,cmd)
    assert os.getpgid(pid)==pid,(pid,os.getpgid(pid))
    members=[]
    for q in Path('/proc').iterdir():
        if not q.name.isdigit():continue
        try:
            stat=(q/'stat').read_text().rsplit(')',1)[1].split()
            if int(stat[2])==pid:members.append(dict(pid=int(q.name),command=(q/'cmdline').read_bytes().replace(b'\0',b' ').decode()))
        except (FileNotFoundError,PermissionError,ProcessLookupError):continue
    assert all(str(R)in q['command']for q in members),members
    os.killpg(pid,signal.SIGTERM);stopped.append(dict(pid=pid,command=cmd,members=members))
time.sleep(3)
for row in stopped:
    for q in row['members']:
        p=Path('/proc')/str(q['pid'])/'stat'
        assert not p.exists()or p.read_text().rsplit(')',1)[1].split()[0]=='Z',(q['pid'],'still alive')
info=json.loads((R/'scene/scene.json').read_text());lighting=sha(R/'lighting.json')
def valid(p):
    if not all(q.exists()for q in[p,p.with_suffix('.json'),p.with_suffix('.camera.json')]):return False
    j=json.loads(p.with_suffix('.json').read_text());i=j['frame'];c=json.loads(p.with_suffix('.camera.json').read_text())
    assert j['source_state_sha256']==info['source_state_hashes'][i]and j['pose_error']<2e-6
    assert j['visual_removed_bodies']==['waste']and j['lighting_profile_sha256']==lighting and j['samples']==96
    assert c['projection_error_px']<.002 and c['environment']['table_landmark_error_px']<.005
    return True
for p in(R/'batches').glob('*/frame-*.png'):
    if valid(p):
        for q in[p,p.with_suffix('.json'),p.with_suffix('.camera.json')]:
            target=R/'frames'/q.name
            if not target.exists():os.link(q,target)
selected=json.loads((R/'timing.json').read_text())['selected_frames'];missing=[fi for fi in selected if not valid(R/'frames'/f'frame-{fi:04d}.png')]
report=dict(at=time.time(),stopped_only_exact_own_process_groups=stopped,death_verified_on_compute=True,valid_images_preserved=len(selected)-len(missing),remaining_frames=missing,preserved_service_pid=2233795,remaining_device='GPU',source_motion_or_timings_changed=False)
(R/'gpu-recovery.json').write_text(json.dumps(report,indent=2));print('GPU_TAIL',len(missing),flush=True)
if missing:
    e=os.environ.copy();e.update(CUDA_VISIBLE_DEVICES=G,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4',MATCH_THREADS='4',MATCH_WIDTH='1280',MATCH_SAMPLES='96',MATCH_CAMERA=str(R/'camera.json'),COMMON_ENVIRONMENT=str(R/'common-environment.json'),LAB_LIGHTING_PROFILE=str(R/'lighting.json'),MATCH_DEVICE='GPU',PYTHONPATH='/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime')
    with(R/'gpu-tail-render.log').open('w')as f:
        p=subprocess.run(['/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11',str(R/'render.py'),'--root',str(R),'--look','lab','--frames',','.join(map(str,missing)),'--width','1280','--height','720','--samples','96','--out',str(R/'frames'),'--cup-mode','nominal'],env=e,stdout=f,stderr=subprocess.STDOUT)
    assert p.returncode==0,p.returncode
assert all(valid(R/'frames'/f'frame-{i:04d}.png')for i in selected)
for job in json.loads((R/'jobs.json').read_text()):
    p=R/'done'/f"{job['id']:03d}.json"
    if not p.exists():p.write_text(json.dumps(dict(job=job,recovered_after_own_cpu_exit=True,validated_existing_pngs=True,recovery='gpu-recovery.json',at=time.time())))
report.update(completed_at=time.time(),all_frames_validated=True);(R/'gpu-recovery.json').write_text(json.dumps(report,indent=2));print('ALL824VALID',flush=True)
