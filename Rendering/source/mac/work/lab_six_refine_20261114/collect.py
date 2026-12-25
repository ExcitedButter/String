"""Single-instance collection of this run only; never relaunches rendering."""
from pathlib import Path
import json,time,subprocess,shlex,os,fcntl,hashlib,tarfile,io,sys
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';R='/data/hymanzzs/codex/lab_six_refine_20261114';PY='/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11';FF='/opt/homebrew/bin/ffmpeg';FP='/opt/homebrew/bin/ffprobe'
def remote(code,binary=False,timeout=45):
    for attempt in range(3):
        try:
            p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10','maui','python3 -c '+shlex.quote(code)],capture_output=True,timeout=timeout)
            if p.returncode:raise RuntimeError(p.stderr.decode()[-1500:])
            return p.stdout if binary else json.loads(p.stdout)
        except subprocess.TimeoutExpired:
            if attempt==2:raise RuntimeError('Maui read timed out three times; collection stopped with previous verified files retained')
            time.sleep(5)

STATUS='ROOT='+repr(R)+'\n'+'''from pathlib import Path
import json,time,subprocess,os
r=Path(ROOT);jobs=json.loads((r/'jobs.json').read_text());launch=json.loads((r/'full-launch.json').read_text());done={int(p.stem)for p in(r/'done').glob('*.json')if p.stem.isdigit()};streams={}
for c in ['rope','cloth','shuffle','bread','pipette','shoelace']:
 ids=set(i for j in jobs if j['case']==c for i in j['frames']);p=r/c/'frames';valid=[i for i in ids if(p/f'frame-{i:04d}.png').exists()and(p/(f'frame-{i:04d}.render.camera.json'if c=='bread'else f'frame-{i:04d}.camera.json')).exists()];complete=len(valid)==len(ids)and all(j['id']in done for j in jobs if j['case']==c);video=r/c/'delivery'/(c+'-estimated-head-camera.mp4');record=video.with_suffix('.json');streams[c]=dict(rendered=len(valid),total=len(ids),render_complete=complete,video_ready=video.exists()and record.exists());report=r/c/'encode-exit.json'
 if report.exists():streams[c]['encoder_exit']=json.loads(report.read_text())
workers=[]
for w in launch['workers']:
 p=Path('/proc')/str(w['pid'])/'cmdline';workers.append(dict(**w,running=p.exists()))
print(json.dumps(dict(at=time.time(),phase='rendering_and_collecting',streams=streams,total_rendered=sum(s['rendered']for s in streams.values()),total_expected=4018,complete_batches=len(done),total_batches=len(jobs),complete_render_streams=sum(s['render_complete']for s in streams.values()),errors={p.name:json.loads(p.read_text())for p in r.glob('error-[0-9]*.json')},workers=workers)))
'''
def start_encoder(case):
    code='ROOT='+repr(R)+'\nCASE='+repr(case)+'\nPY='+repr(PY)+'\n'+'''from pathlib import Path
import subprocess,os,json,time,fcntl
r=Path(ROOT);p=r/CASE;lk=(p/'encode-launch.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB);record=p/'encode-launch.json'
if record.exists():print(json.dumps(dict(reused=True,launch=json.loads(record.read_text()))));raise SystemExit(0)
env=os.environ.copy();env.update(PYTHONPATH='/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='2')
code="import subprocess,json,time;from pathlib import Path;r=Path("+repr(str(r))+");p=subprocess.run(["+repr(PY)+",'-u',str(r/'encode_remote.py'),"+repr(CASE)+"]);(r/"+repr(CASE)+"/'encode-exit.json').write_text(json.dumps(dict(code=p.returncode,at=time.time())))"
f=(p/'encode-controller.log').open('w');child=subprocess.Popen([PY,'-u','-c',code],env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);report=dict(pid=child.pid,at=time.time());record.write_text(json.dumps(report));print(json.dumps(report))
'''
    return remote(code)
def fetch(case):
    code='ROOT='+repr(R)+'\nCASE='+repr(case)+'\n'+'''from pathlib import Path
import tarfile,sys
p=Path(ROOT)/CASE/'delivery'
with tarfile.open(fileobj=sys.stdout.buffer,mode='w|gz')as t:
 for name in [CASE+'-estimated-head-camera.mp4',CASE+'-estimated-head-camera.json','all-source-receipts.json']:
  t.add(p/name,arcname=name)
'''
    blob=remote(code,binary=True,timeout=180);dest=O/'native';dest.mkdir(exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(blob),mode='r:gz')as tar:
        for m in tar.getmembers():
            assert m.isfile()and'..'not in Path(m.name).parts and not Path(m.name).is_absolute()
            name=case+'-all-source-receipts.json'if m.name=='all-source-receipts.json'else m.name;p=dest/name;temp=p.with_suffix(p.suffix+'.partial');temp.write_bytes(tar.extractfile(m).read());temp.replace(p)
    movie=dest/(case+'-estimated-head-camera.mp4');j=json.loads(movie.with_suffix('.json').read_text());assert hashlib.sha256(movie.read_bytes()).hexdigest()==j['sha256'];assert hashlib.sha256((dest/(case+'-all-source-receipts.json')).read_bytes()).hexdigest()==j['receipts_sha256']
    probe=subprocess.run([FP,'-v','error','-select_streams','v:0','-show_entries','stream=width,height,nb_frames,r_frame_rate','-of','json',str(movie)],capture_output=True,text=True,check=True);v=json.loads(probe.stdout)['streams'][0];assert(v['width'],v['height'],int(v['nb_frames']),v['r_frame_rate'])==(1280,720,900,'30/1'),v
    subprocess.run([FF,'-v','error','-xerror','-i',str(movie),'-f','null','-'],check=True,capture_output=True)
    j['local_file']=str(movie);j['local_sha_and_full_decode_verified']=True;return j
def main():
    lock=(O/'collection.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);(O/'collection.pid').write_text(str(os.getpid()));collected={}
    if(O/'status.json').exists():collected=json.loads((O/'status.json').read_text()).get('videos',{})
    while True:
        try:
            status=remote(STATUS)
            for c,s in status['streams'].items():
                if s.get('encoder_exit',{}).get('code',0)!=0:raise RuntimeError('Encoder failed for '+c)
                if s['video_ready']and c not in collected:collected[c]=fetch(c);print('COLLECTED',c,flush=True)
                elif s['render_complete']and not s['video_ready']:start_encoder(c)
            status['videos']=collected;status['collected_streams']=len(collected);status['last_error']=None
            if len(collected)==6:status['phase']='collected_pending_full_visual_review'
            (O/'status.json').write_text(json.dumps(status,ensure_ascii=False,indent=2)+'\n')
            if status['errors']:raise RuntimeError('Render errors: '+','.join(status['errors']))
            if len(collected)==6:print('ALL_SIX_COLLECTED_PENDING_VISUAL_REVIEW',flush=True);return
        except Exception as e:
            old=json.loads((O/'status.json').read_text())if(O/'status.json').exists()else{};old.update(last_error=str(e),collector_stopped_at=time.time(),phase='collection_requires_attention');(O/'status.json').write_text(json.dumps(old,ensure_ascii=False,indent=2));raise
        time.sleep(30)
if __name__=='__main__':main()
