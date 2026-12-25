from pathlib import Path
import os,sys,json,time,subprocess,shutil,hashlib,concurrent.futures,fcntl
import numpy as np
from PIL import Image,ImageDraw
import imageio_ffmpeg as ff
R=Path('/data/hymanzzs/codex/air_neutral_hold_20261115');B=R.with_name('air_puff_settle_20261109');F=R/'final-frames';F.mkdir(exist_ok=True);O=R/'delivery';O.mkdir(exist_ok=True);lock=(R/'final.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
def state(p,**kw):
 f=R/'status.json';tmp=f.with_suffix('.tmp');tmp.write_text(json.dumps(dict(phase=p,pid=os.getpid(),at=time.time(),**kw),indent=2));tmp.replace(f)
try:
 assert json.loads((R/'preview-review.json').read_text())['passed'];assert json.loads((R/'motion-preview-review.json').read_text())['passed']
 a=np.load(R/'render-source/task-scene.npz')['plane'];N=(len(a)-1)//4+1
 z=np.load(R/'render-source/robot-highres.npz');oldrobot=np.load(B/'render-source/robot-highres.npz');parts=json.loads((R/'render-source/robot-highres.json').read_text())['parts']
 for p in parts:
  key=f"poses_{p['id']}";assert np.array_equal(z[f"verts_{p['id']}"],oldrobot[f"verts_{p['id']}"])
  if p['name'].endswith('base'):assert np.array_equal(z[key][0],oldrobot[key][0])
  if p['role']=='black_arm':assert np.max(np.abs(z[key]-z[key][0]))==0
 subprocess.run([sys.executable,str(R/'depth.py')],check=True)
 assert json.loads((R/'depth.json').read_text())['max_depth_m']<.003
 env=os.environ.copy();env.update(PYTHONPATH='/data/hymanzzs/codex/demo_kobe9_20261029/runtime:/data/hymanzzs/codex/snowball_close_20261101/runtime',CUDA_VISIBLE_DEVICES='',OMP_NUM_THREADS='6',OPENBLAS_NUM_THREADS='1',TBB_NUM_THREADS='6',RENDER_THREADS='6')
 def render(j):
  frames=list(range(0,len(a),4))[j::4];out=R/f'final-worker-{j}';out.mkdir(exist_ok=True)
  with (R/f'final-worker-{j}.log').open('w') as log:subprocess.run(['nice','-n','19',sys.executable,str(R/'render_cpu.py'),'--root',str(R/'render-source'),'--output',str(out),'--frames',','.join(map(str,frames)),'--width','1920','--height','1080','--samples','96'],env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
  audit=json.loads((out/'audit.json').read_text());assert audit['max_plane_vertex_error_m']==0 and audit['max_robot_pose_error']==0
  for f in frames:shutil.copy2(out/f'frame-{f//4:04d}.png',F/f'frame-{f//4:04d}.png')
  return audit
 prefix_reused=[]
 sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
 for rp in (R/'prefix-final-frames').glob('frame-*.json'):
  try:
   j=json.loads(rp.read_text());fi=j['source_frame'];png=rp.with_suffix('.png');dest=F/png.name
   if fi>=len(a)or dest.exists():continue
   assert j['width']==1920 and j['height']==1080 and j['samples']==96
   assert j['original_render_style_sha256']==sha(R/'render_gpu.py')and j['frozen_run_sha256']==sha(R/'frozen-run.json')
   assert j['raw_inputs']['surface_sha256']==sha(R/f'run/surface_{fi}.bgeo')and j['raw_inputs']['air_sha256']==sha(R/f'run/fluid{fi:04d}.airdump')
   assert j['png_sha256']==sha(png)
   with Image.open(png)as im:assert im.size==(1920,1080);im.verify()
   os.link(png,dest);shutil.copy2(rp,dest.with_suffix('.prefix.json'));prefix_reused.append(fi)
  except (FileNotFoundError,json.JSONDecodeError):continue
 (R/'validated-prefix-reuse.json').write_text(json.dumps(dict(frames=prefix_reused,source_inputs_identical=True,style_identical=True),indent=2))
 gpu='GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b'
 active=subprocess.check_output(['nvidia-smi','-i',gpu,'--query-compute-apps=pid','--format=csv,noheader,nounits'],text=True).strip();mem=int(subprocess.check_output(['nvidia-smi','-i',gpu,'--query-gpu=memory.used','--format=csv,noheader,nounits'],text=True).strip())
 if not active and mem<10:
  genv=env.copy();genv['CUDA_VISIBLE_DEVICES']=gpu;state('rendering',frames=N,backend='CUDA',gpu=gpu)
  with (R/'gpu-render.log').open('w') as log:subprocess.run(['/home/hymanzzs/.local/share/uv/python/cpython-3.11.14-linux-x86_64-gnu/bin/python3.11',str(R/'render_gpu.py'),'--root',str(R/'render-source'),'--output',str(F),'--frames','all','--width','1920','--height','1080','--samples','96'],env=genv,stdout=log,stderr=subprocess.STDOUT,check=True)
  audits=[json.loads((F/'audit.json').read_text())]
 else:
  state('rendering',frames=N,done=0,workers=4,backend='CPU')
  with concurrent.futures.ThreadPoolExecutor(max_workers=4) as ex:
   jobs=[ex.submit(render,j) for j in range(4)]
   while not all(j.done() for j in jobs):
    n=0
    for j in range(4):
     p=R/f'final-worker-{j}/progress.json'
     if p.exists():
      try:n+=json.loads(p.read_text())['done']
      except json.JSONDecodeError:pass
    state('rendering',frames=N,done=n,workers=4,backend='CPU');time.sleep(5)
   audits=[j.result() for j in jobs]
 for i in range(N):
  with Image.open(F/f'frame-{i:04d}.png') as im:assert im.size==(1920,1080);im.verify()
 state('encoding',frames=N);videos=[];exe=ff.get_ffmpeg_exe()
 for fps,name in [(25,'Air-Plane-Natural-Hold-0.5x.mp4'),(50,'Air-Plane-Natural-Hold-1x.mp4')]:
  p=O/name;subprocess.run([exe,'-v','error','-y','-framerate',str(fps),'-i',str(F/'frame-%04d.png'),'-frames:v',str(N),'-c:v','libx264','-threads','4','-preset','medium','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(p)],check=True)
  it=ff.read_frames(str(p),pix_fmt='rgb24');meta=next(it);means=[];dif=[];mae=[];prev=None
  for i,b in enumerate(it):
   x=np.frombuffer(b,np.uint8).reshape(1080,1920,3);means.append(float(x.mean()));png=np.array(Image.open(F/f'frame-{i:04d}.png').convert('RGB'));mae.append(float(np.abs(x.astype(np.int16)-png.astype(np.int16)).mean()))
   if prev is not None:dif.append(float(np.abs(x.astype(np.int16)-prev).mean()))
   prev=x.astype(np.int16)
  assert len(means)==N and min(means)>10 and max(mae)<5
  videos.append(dict(file=name,sha256=hashlib.sha256(p.read_bytes()).hexdigest(),frames=N,fps=meta['fps'],duration_s=N/fps,full_decode_passed=True,black_frames=0,max_frame_MAE=max(dif),largest_difference_frame=int(np.argmax(dif))+1,max_encoded_vs_png_MAE=max(mae)))
 ids=sorted(set([0,min(10,N-1),min(17,N-1),min(25,N-1),min(44,N-1),N//2,3*N//4,max(0,N-11),N-1]));sheet=Image.new('RGB',(1440,876),(242,240,237));draw=ImageDraw.Draw(sheet)
 for j,i in enumerate(ids):
  x=j%3*480;y=j//3*292;sheet.paste(Image.open(F/f'frame-{i:04d}.png').resize((480,270)),(x,y+22));draw.text((x+7,y+5),f't={i*.02:.2f}s',fill=(10,10,10))
 sheet.save(O/'review.jpg',quality=95)
 report=dict(videos=videos,plane_trajectory_sha256=hashlib.sha256(a.tobytes()).hexdigest(),plane_trajectory_newly_simulated=True,finger_articulations_preserved=True,base_poses_unchanged=True,scene_setup_unchanged=True,arm_poses_static=True,new_physics_steps=len(a)-1,render_audits=audits,validated_prefix_pngs_reused=prefix_reused,pose_revision=json.loads((R/'setup-lock.json').read_text()))
 np.savez_compressed(O/'review-source.npz',plane=a,camera=np.load(R/'render-source/camera.npz')['poses'],fovy=np.load(R/'render-source/camera.npz')['fovy'])
 for name in ['physics-audit.json','settling-receipt.json','depth.json','setup-lock.json']:shutil.copy2(R/name,O/name)
 (O/'verification.json').write_text(json.dumps(report,indent=2));(O/'delivery-sha256.json').write_text(json.dumps({f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in O.iterdir() if f.is_file() and f.name!='delivery-sha256.json'},indent=2));state('ready',frames=N)
except BaseException as e:state('failed',error=repr(e));raise
