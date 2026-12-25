from pathlib import Path
import subprocess,json,os,time,hashlib,sys,fcntl
R=Path('/data/hymanzzs/codex/lab_seven_20261115');name=sys.argv[1];mode=sys.argv[2];gpu=int(sys.argv[3]);assert mode in ['preview','frames'];assert gpu in[1,3];d=R/name
G={1:'GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8',3:'GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b'}[gpu];lk=(d/(mode+'-controller.lock')).open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB);assert not(d/(mode+'-launch.json')).exists(),'Inspect existing run before duplicate launch'
a=subprocess.check_output(['nvidia-smi','--query-compute-apps=gpu_uuid,pid,used_memory','--format=csv,noheader,nounits'],text=True);rows=[l.split(',')for l in a.splitlines()if l.startswith(G)]
if gpu==1:assert len(rows)==1 and int(rows[0][1])==2233795,rows
else:assert not rows,rows
pretty=name.endswith('pretty');width=1920 if pretty else 1280;samples=96 if pretty or name.startswith('bread')else 48
files=list((d/'sources').glob('*.py'))+[d/'display-map.json']+[d/n for n in ['camera.json','pretty-camera.npz','scene.npz','scene.json','camera-design.json','layout.json','final-lighting.json']if(d/n).exists()];sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
if mode=='frames':assert json.loads((d/'preview-review.json').read_text())['passed'];(d/'render-lock.json').write_text(json.dumps({str(p):sha(p)for p in files},indent=2))
frames=[0,450,899]if mode=='preview'else list(range(900))
if mode=='frames':
 for p in(d/'preview').glob('frame-*'):
  if p.is_file()and p.suffix in['.png','.json']:os.link(p,d/'frames'/p.name)
 epreview=json.loads((d/'preview-review.json').read_text());assert epreview['resolution']==[width,width*9//16]and epreview['samples']==samples
frames=[fi for fi in frames if not all((d/mode/f'frame-{fi:04d}{ext}').exists()for ext in['.png','.json','.camera.json'])]
if not frames:raise RuntimeError('Already complete; encode existing frames')
e=os.environ.copy();e.update(CUDA_VISIBLE_DEVICES=G,MATCH_DEVICE='GPU',MATCH_THREADS='16',MATCH_WIDTH=str(width),MATCH_SAMPLES=str(samples),MATCH_CAMERA=str(d/'camera.json'),COMMON_ENVIRONMENT=str(R/'common-environment.json'),LAB_LIGHTING_PROFILE=str(d/'final-lighting.json'),PYTHONPATH=str(d/'sources')+':/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',OMP_NUM_THREADS='16',OPENBLAS_NUM_THREADS='1')
if pretty:e.update(PRETTY_MODE='1',PRETTY_ROOT=str(d))
args=['/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11',str(d/'sources/render.py')]
if name.startswith('bread'):args+=['--root',str(d),'--out',str(d/mode),'--frames',','.join(map(str,frames)),'--width',str(width),'--height',str(width*9//16),'--samples',str(samples)]
elif name.startswith('shoelace'):args+=['--allocation',name+'-'+mode,'--out',mode,'--device','GPU','--threads','16','--uuid',G,'--frames',','.join(map(str,frames))]
else:args+=['--frames',','.join(map(str,frames)),'--out',mode]
f=(d/'logs'/f'{mode}.log').open('w');p=subprocess.Popen(args,env=e,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);j=dict(task=name,mode=mode,pid=os.getpid(),renderer_pid=p.pid,gpu=gpu,gpu_uuid=G,started=time.time(),frames=len(frames),resolution=[width,width*9//16],samples=samples,preserved_service_pid=2233795);(d/(mode+'-launch.json')).write_text(json.dumps(j,indent=2));print(json.dumps(j),flush=True);rc=p.wait();j.update(returncode=rc,ended=time.time());(d/(mode+'-launch.json')).write_text(json.dumps(j,indent=2));assert rc==0,(name,rc)
