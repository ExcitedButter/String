"""Bounded rendering of existing saved states, with exclusive own queue claims."""
from pathlib import Path
import os,json,subprocess,sys,time,hashlib,fcntl,traceback
R=Path('/data/hymanzzs/codex/pipette_cleanup_20261115')
PY='/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11'
GPU='GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def env(device):
    e=os.environ.copy();e.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4',MATCH_THREADS='4',MATCH_WIDTH='1280',MATCH_SAMPLES='96',MATCH_CAMERA=str(R/'camera.json'),COMMON_ENVIRONMENT=str(R/'common-environment.json'),LAB_LIGHTING_PROFILE=str(R/'lighting.json'),MATCH_DEVICE=device,PYTHONPATH='/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',CUDA_VISIBLE_DEVICES=GPU if device=='GPU'else '')
    return e
def render(frames,out,device):
    out.mkdir(exist_ok=True)
    with (out/'render.log').open('w')as log:
        p=subprocess.run([PY,'-u',str(R/'render.py'),'--root',str(R),'--look','lab','--frames',','.join(map(str,frames)),'--width','1280','--height','720','--samples','96','--out',str(out),'--cup-mode','nominal'],env=env(device),stdout=log,stderr=subprocess.STDOUT)
    assert p.returncode==0,(p.returncode,str(out/'render.log'))
def check_gpu():
    data=subprocess.run(['nvidia-smi','--query-compute-apps=gpu_uuid,pid,used_memory','--format=csv,noheader,nounits'],capture_output=True,text=True,check=True).stdout
    rows=[r.split(',')for r in data.splitlines()if r.startswith(GPU)]
    assert len(rows)==1 and int(rows[0][1])==2233795,rows
    assert int(rows[0][2])<125000,rows
def worker(i,device):
    lk=(R/f'worker-{i}.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB)
    recipe=json.loads((R/'render-lock.json').read_text())
    for n,h in recipe['files'].items():assert sha(R/n)==h,n
    info=json.loads((R/'scene/scene.json').read_text())
    for j in json.loads((R/'jobs.json').read_text()):
        if list(R.glob('error-*.json')):break
        try:fd=os.open(R/'claims'/f"{j['id']:03d}.json",os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
        except FileExistsError:continue
        with os.fdopen(fd,'w')as f:json.dump(dict(job=j,pid=os.getpid(),device=device,worker=i,at=time.time()),f)
        try:
            out=R/'batches'/f"{j['id']:03d}";render(j['frames'],out,device)
            for fi in j['frames']:
                p=out/f'frame-{fi:04d}.png';s=json.loads(p.with_suffix('.json').read_text());c=json.loads(p.with_suffix('.camera.json').read_text())
                assert s['source_state_sha256']==info['source_state_hashes'][fi]and s['pose_error']<2e-6
                assert s['visual_removed_bodies']==['waste']and s['lighting_profile_sha256']==sha(R/'lighting.json')
                assert c['environment']['table_landmark_error_px']<.005
                for q in [p,p.with_suffix('.json'),p.with_suffix('.camera.json')]:os.link(q,R/'frames'/q.name)
            (R/'done'/f"{j['id']:03d}.json").write_text(json.dumps(dict(job=j,worker=i,device=device,at=time.time())))
            print('DONE',j['id'],flush=True)
        except BaseException:
            (R/f'error-{i}.json').write_text(json.dumps(dict(error=traceback.format_exc(),job=j)));raise
def launch():
    lk=(R/'launch.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB)
    assert not(R/'launch.json').exists(),'Do not duplicate existing rendering'
    review=json.loads((R/'preview-review.json').read_text());assert review['passed']and review['scope']=='static'
    check_gpu()
    for n in ['claims','done','batches','frames']:(R/n).mkdir(exist_ok=True)
    selected=json.loads((R/'timing.json').read_text())['selected_frames'];reused=review['frames']
    for fi in reused:
        for suf in ['.png','.json','.camera.json']:
            p=R/'preview'/f'frame-{fi:04d}{suf}';os.link(p,R/'frames'/p.name)
    todo=[f for f in selected if f not in reused]
    jobs=[dict(id=i,frames=todo[k:k+16])for i,k in enumerate(range(0,len(todo),16))]
    (R/'jobs.json').write_text(json.dumps(jobs))
    files=['render.py','run.py','scene/scene.json','scene/scene.npz','camera.json','camera-design.json','layout.json','common-environment.json','lighting.json','bomex.py','water_cache.py','fluid_surface.py','matched_camera.py','appearance_environment.py','unified_environment.py','mapping.npz','timing.json','physical-check.json']
    (R/'render-lock.json').write_text(json.dumps(dict(samples=96,files={n:sha(R/n)for n in files},reused_static_frames=reused),indent=2))
    ws=[]
    for i in range(17):
        device='GPU'if i==16 else 'CPU';log=(R/f'worker-{i}.log').open('w');p=subprocess.Popen(['python3','-u',str(R/'run.py'),'worker',str(i),device],stdout=log,stderr=subprocess.STDOUT,start_new_session=True);ws.append(dict(worker=i,pid=p.pid,device=device))
    (R/'launch.json').write_text(json.dumps(dict(at=time.time(),workers=ws,gpu_uuid=GPU,preserved_service=2233795,unique_states=len(selected),jobs=len(jobs),source_execution_unchanged=True),indent=2))
    print(json.dumps(dict(workers=len(ws),unique_states=len(selected),jobs=len(jobs))))
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='preview':check_gpu();render([0,1000,2201,2904],R/'preview','GPU')
    elif mode=='launch':launch()
    elif mode=='worker':worker(int(sys.argv[2]),sys.argv[3])
