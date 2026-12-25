from pathlib import Path
import json,subprocess,hashlib,numpy as np,math
from fractions import Fraction
from PIL import Image,ImageDraw
W=Path(__file__).resolve().parents[2];O=W/'outputs/air_neutral_hold_20261115';Q=O/'final-review';Q.mkdir(exist_ok=True);v=json.loads((O/'verification.json').read_text());sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();rows=[]
for r in v['videos']:
 p=O/r['file'];assert sha(p)==r['sha256'];m=json.loads(subprocess.check_output(['/opt/homebrew/bin/ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height,r_frame_rate','-of','json',str(p)]))['streams'][0];assert(m['width'],m['height'])==(1920,1080);fps=float(Fraction(m['r_frame_rate']));assert fps==r['fps'];N=r['frames'];proc=subprocess.Popen(['/opt/homebrew/bin/ffmpeg','-v','error','-xerror','-threads','2','-i',str(p),'-pix_fmt','rgb24','-f','rawvideo','pipe:1'],stdout=subprocess.PIPE,stderr=subprocess.PIPE);means=[];mads=[];small=[];prev=None
 try:
  while True:
   b=proc.stdout.read(1920*1080*3)
   if not b:break
   assert len(b)==1920*1080*3;x=np.frombuffer(b,np.uint8).reshape(1080,1920,3);xx=x[::4,::4].astype(np.int16);means.append(float(xx.mean()));mads.append(0 if prev is None else float(abs(xx-prev).mean()));small.append(xx.astype(np.uint8));prev=xx
  err=proc.stderr.read();assert proc.wait()==0 and not err,err
 finally:
  if proc.poll()is None:proc.kill();proc.wait()
 assert len(means)==N and min(means)>10
 ids=sorted(set(i for i in [0,9,10,11,16,17,18,N//4,N//2,3*N//4,N-11,N-1,*range(max(0,int(np.argmax(mads))-2),min(N,int(np.argmax(mads))+3))]if 0<=i<N))
 if not rows:
  z=Image.new('RGB',(1440,292*math.ceil(len(ids)/3)),(242,240,237));draw=ImageDraw.Draw(z)
  for j,i in enumerate(ids):
   x=j%3*480;y=j//3*292;z.paste(Image.fromarray(small[i]),(x,y+22));draw.text((x+4,y+4),f'physics frame{i*4} t{i*.02:.2f}s MAD{mads[i]:.2f}',fill=(10,10,10))
  z.save(Q/'keyframes.jpg',quality=95)
  for i in [0,int(np.argmax(mads)),N-1]:subprocess.run(['/opt/homebrew/bin/ffmpeg','-v','error','-y','-i',str(p),'-vf',f'select=eq(n\\,{i})','-frames:v','1',str(Q/f'frame-{i:04d}.png')],check=True)
 rows.append(dict(file=str(p),sha256=sha(p),frames=N,fps=fps,duration_s=N/fps,full_decode_passed=True,min_mean_luma=min(means),max_adjacent_mad=max(mads),largest_difference_frame=int(np.argmax(mads)),selected_frames_for_actual_review=ids))
z=np.load(O/'review-source.npz');a=z['plane'];poses=z['camera'];fov=z['fovy'];T=np.linalg.inv(poses[0]);xyz=a[::4]@T[:3,:3].T+T[:3,3];depth=-xyz[:,:,2];fy=540/np.tan(np.deg2rad(float(fov[0]))/2);uv=np.stack([960+fy*xyz[:,:,0]/depth,540-fy*xyz[:,:,1]/depth],-1);inside=(depth>0)&(uv[:,:,0]>=0)&(uv[:,:,0]<1920)&(uv[:,:,1]>=0)&(uv[:,:,1]<1080);rec=json.loads((O/'settling-receipt.json').read_text());x=a[rec['first_frame']:rec['last_frame']+1:4];report=dict(videos=rows,all_source_vertices_finite=bool(np.isfinite(a).all()),plane_frame_coverage_passed=bool(inside.all()),minimum_on_screen_vertex_fraction=float(inside.mean(1).min()),maximum_rest_vertex_range_m=float(np.linalg.norm(np.ptp(x,axis=0),axis=1).max()),rest_window_s=(rec['last_frame']-rec['first_frame'])*.005,setup_unchanged=v['base_poses_unchanged']and v['scene_setup_unchanged'],source_pose_and_vertices_preserved=all(r['max_plane_vertex_error_m']==0 and r['max_robot_pose_error']==0 for r in v['render_audits']),visual_decision_pending=True,manual_every_frame_viewed=False)
assert report['all_source_vertices_finite']and report['source_pose_and_vertices_preserved'];(Q/'checks.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
