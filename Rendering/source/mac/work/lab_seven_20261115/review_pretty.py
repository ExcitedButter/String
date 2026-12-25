from pathlib import Path
import json,hashlib,numpy as np,subprocess,math,sys
from PIL import Image,ImageDraw
from fractions import Fraction
class ff:
 @staticmethod
 def read_frames(path,pix_fmt='rgb24'):
  m=json.loads(subprocess.check_output(['/opt/homebrew/bin/ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height,r_frame_rate','-of','json',path]))['streams'][0];w=m['width'];h=m['height'];yield dict(size=(w,h),fps=float(Fraction(m['r_frame_rate'])))
  p=subprocess.Popen(['/opt/homebrew/bin/ffmpeg','-v','error','-xerror','-threads','2','-i',path,'-f','rawvideo','-pix_fmt',pix_fmt,'pipe:1'],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
  try:
   while True:
    b=p.stdout.read(w*h*3)
    if not b:break
    assert len(b)==w*h*3;yield b
   err=p.stderr.read();assert p.wait()==0 and not err,err
  finally:
   if p.poll()is None:p.kill();p.wait()

W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';Q=O/'pretty-review';Q.mkdir(exist_ok=True);sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();reports=[]
box=json.loads((W/'outputs/box_reference_correction_20261115/delivery/all-source-receipts.json').read_text());box={r['frame']:r['source']for r in box}
for name in (sys.argv[1:]or ['box_pretty','bread_pretty','shoelace_pretty']):
 d=O/'native'/name;p=d/f'{name}.mp4';j=json.loads(p.with_suffix('.json').read_text());assert sha(p)==j['sha256'];cached=Q/f'numeric-{name}.json'
 if cached.exists():
  r=json.loads(cached.read_text())
  if r['sha256']==sha(p)and r['full_decode_passed']:reports.append(r);continue
 rows=json.loads((d/'all-receipts.json').read_text());assert len(rows)==900;mapping=json.loads((d/'display-map.json').read_text());cam=np.load(d/'pretty-camera.npz')['poses'];camera_sha=sha(d/'pretty-camera.npz');lab=None
 if name!='box_pretty':lab=json.loads((O/'native'/name.replace('pretty','lab')/'all-receipts.json').read_text())
 for i,r in enumerate(rows):
  s=r['source'];c=r['camera'];assert r['output_frame']==s['output_frame']==i;assert s['physics_steps']==0 and c['physics_steps']==0;assert c['camera_path_sha256']==camera_sha;assert np.max(abs(np.array(c['camera_world'])-cam[i]))<1e-10;assert c['resolution']==[1920,1080]and c['samples']==96
  if name=='box_pretty':
   old=box[mapping[i]];assert s['source_state_sha256']==old['source_state_sha256']and s['geometry_variant']==old['geometry_variant']and s['pose_error']<2e-6 and s['original_video_frame']==old['original_video_frame']
  elif name=='bread_pretty':
   old=lab[i]['source'];assert s['source_particle_sha256']==old['source_particle_sha256']and s['recipe_sha256']==old['recipe_sha256']and s['max_transform_error']<2e-6 and s['plate_material']['shared_by_both_plates']
  else:assert s['source_hashes']==lab[i]['source']['source_hashes'] and s['unique_frame']==lab[i]['source']['unique_frame']and s['lace_color']=='uniform purple'
 it=ff.read_frames(str(p),pix_fmt='rgb24');meta=next(it);assert meta['size']==(1920,1080)and meta['fps']==30;mean=[];mad=[];small=[];prev=None
 for b in it:
  x=np.frombuffer(b,np.uint8).reshape(1080,1920,3)[::4,::4].astype(np.int16);mean.append(float(x.mean()));small.append(x.astype(np.uint8))
  mad.append(0 if prev is None else float(abs(x-prev).mean()));prev=x
 assert len(mean)==900 and min(mean)>10
 ids=[0,100,200,300,450,600,700,800,899];candidates=sorted(set(k for i in np.argsort(mad)[-5:]for k in range(max(0,i-1),min(900,i+2))))
 for kind,indices in [('keyframes',ids),('motion-neighbors',candidates)]:
  z=Image.new('RGB',(1440,292*math.ceil(len(indices)/3)),(240,240,240));draw=ImageDraw.Draw(z)
  for n,i in enumerate(indices):
   x=n%3*480;y=n//3*292;z.paste(Image.fromarray(small[i]).resize((480,270)),(x,y+22));draw.text((x+5,y+5),f'{name} f{i} t{i/30:.2f}s MAD{mad[i]:.2f}',fill=(10,10,10))
  z.save(Q/f'{name}-{kind}.jpg',quality=95)
 reports.append(dict(task=name,sha256=sha(p),frames=900,fps=30,duration_s=30,full_decode_passed=True,all_source_receipts_match_previous_accepted_physics=True,all_camera_poses_match_frozen_path=True,min_frame_mean=min(mean),max_adjacent_mad=max(mad),keyframes_for_actual_review=ids,motion_candidates_for_actual_review=candidates,manual_every_frame_viewed=False,visual_decision_pending=True))
for r in reports:(Q/f"numeric-{r['task']}.json").write_text(json.dumps(r,indent=2))
(Q/'numeric-review.json').write_text(json.dumps(reports,indent=2));print(str(len(reports)*900)+' Pretty frames verified; all source receipts and camera matrices matched accepted states')
