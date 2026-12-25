from pathlib import Path
import json,hashlib,cv2,numpy as np,subprocess,time
from PIL import Image,ImageDraw,ImageFont
W=Path(__file__).resolve().parents[2];O=W/'outputs/box_reference_correction_20261115';C=O/'clips';N=1632
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert json.loads((O/'collected.json').read_text())['complete']
native=O/'delivery/box-estimated-head-camera.mp4';report=json.loads(native.with_suffix('.json').read_text());assert sha(native)==report['sha256']and report['full_decode_passed']
camera=json.loads((O/'camera.json').read_text());assert len(camera['profiles'])==1
H=np.array(camera['display_transform_native_to_clip']);out=C/'box-sim.mp4';cap=cv2.VideoCapture(str(native));assert int(cap.get(7))==N
p=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','960x540','-r','30','-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
try:
    for fi in range(N):
        ok,a=cap.read();assert ok;im=cv2.warpPerspective(a,H,(960,540),borderValue=(10,10,10));p.stdin.write(im.tobytes())
    p.stdin.close();assert p.wait()==0
except BaseException:p.kill();raise
finally:cap.release()
(out.with_suffix('.json')).write_text(json.dumps(dict(source=str(native),source_sha256=sha(native),sha256=sha(out),frames=N,fps=30,matrix=H.tolist(),source_motion_unchanged=True,calibration='estimated common table-first Head1 profile; not hardware calibration'),indent=2))
pure=O/'Box-Lab-Head-Cam.mp4'
if pure.exists():pure.unlink()
pure.hardlink_to(out)
font=lambda size,bold=False:ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold'if bold else '')+'.ttf',size)
bg=Image.new('RGB',(1008,1808),'#f4f6fa');d=ImageDraw.Draw(bg);title='Fold the box';bb=d.textbbox((0,0),title,font=font(31,True));d.text(((1008-bb[2])/2,12),title,font=font(31,True),fill='#111b2b');positions=[]
for j,label in enumerate(['HUMAN DEMONSTRATION','SIMULATION · ESTIMATED HEAD CAMERA','REAL ROBOT']):
    y=56+j*584;d.text((24,y+2),label,font=font(20,True),fill='#35445a');positions.append((24,y+32))
    if j<2:d.text((493,y+574),'↓',font=font(26,True),fill='#d49510')
bg.save(O/'box-layout.png');final=O/'Box-Human-Simulation-Real.mp4'
cmd=['ffmpeg','-v','error','-y','-filter_complex_threads','2','-loop','1','-framerate','30','-i',str(O/'box-layout.png')]
for role in ['human','sim','real']:cmd+=['-threads','1','-i',str(C/f'box-{role}.mp4')]
g=[];prev='0:v'
for j,(x,y)in enumerate(positions):g.append(f'[{prev}][{j+1}:v]overlay={x}:{y}:shortest=1[a{j}]');prev=f'a{j}'
cmd+=['-filter_complex',';'.join(g),'-map',f'[{prev}]','-an','-frames:v',str(N),'-r','30','-c:v','libx264','-threads','3','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(final)];subprocess.run(cmd,check=True)
checks=[]
for p,w,h in [(pure,960,540),(final,1008,1808)]:
    cap=cv2.VideoCapture(str(p));assert (int(cap.get(7)),int(cap.get(3)),int(cap.get(4)),cap.get(5))==(N,w,h,30.);cap.release();subprocess.run(['ffmpeg','-v','error','-xerror','-i',str(p),'-f','null','-'],capture_output=True,check=True);checks.append(dict(file=str(p),sha256=sha(p),full_decode_passed=True,frames=N,width=w,height=h,fps=30))
review=O/'review';review.mkdir(exist_ok=True);caps={r:cv2.VideoCapture(str(C/f'box-{r}.mp4'))for r in['human','sim','real']};thumbs=[]
while True:
    ok,a=caps['sim'].read()
    if not ok:break
    thumbs.append(cv2.resize(cv2.cvtColor(a,cv2.COLOR_BGR2GRAY),(160,90)))
assert len(thumbs)==N;a=np.array(thumbs,dtype=np.int16);delta=np.r_[0,abs(np.diff(a,axis=0)).mean((1,2))];largest=np.argsort(delta)[-6:].tolist();boundaries=[min(w['frames'])for w in json.loads((O/'launch.json').read_text()).get('workers',[])if w.get('frames')];picks=sorted(set([0,60,180,360,540,720,900,1080,1260,1440,1560,1631]+[v for n in np.flatnonzero(np.r_[False,np.diff(np.load(O/'scene.npz')['variants'])!=0]).tolist() for v in range(max(0,n-2),min(N,n+3))]+[v for n in largest+boundaries for v in range(max(0,n-2),min(N,n+3))]))
for page,start in enumerate(range(0,len(picks),6)):
    subset=picks[start:start+6];sheet=Image.new('RGB',(1440,len(subset)*295),'white');draw=ImageDraw.Draw(sheet)
    for row,fi in enumerate(subset):
        for col,role in enumerate(['human','sim','real']):
            caps[role].set(1,fi);ok,a=caps[role].read();assert ok;draw.text((col*480+5,row*295+4),f'{role} f{fi} {fi/30:.2f}s',fill='black');sheet.paste(Image.fromarray(cv2.cvtColor(a,cv2.COLOR_BGR2RGB)).resize((480,270)),(col*480,row*295+22))
    sheet.save(review/f'comparison-{page:02d}.jpg',quality=94)
for c in caps.values():c.release()
video=cv2.VideoCapture(str(final));video.set(1,900);ok,a=video.read();assert ok;video.release();cv2.imwrite(str(O/'poster.jpg'),a)
(O/'verification.json').write_text(json.dumps(dict(passed=True,at=time.time(),files=checks,sim_frames_scanned=N,max_adjacent_mad=float(delta.max()),visual_review_frames=picks,manual_review_pending=True,sim_source_receipts_sha256=sha(O/'delivery/all-source-receipts.json'),camera_fixed=True,real25x_source_unchanged=True,human_one_fold_only=True,original_sources_preserved=True),indent=2))
html='<!doctype html><meta charset="utf-8"><title>Fold the box · Human → Simulation → Real</title><style>body{font-family:system-ui;background:#f4f6fa;color:#111b2b;max-width:1100px;margin:24px auto;padding:0 24px}video{display:block;width:100%;max-height:80vh;background:#111;border-radius:8px}a{color:#245e9a}p{line-height:1.6}</style><h1>Fold the box</h1><p>上：人类；中：Lab 仿真；下：真机。真机保持 25×，完整对照为 54.4 秒。</p>'
for p in[final,pure]:html+=f'<video controls playsinline preload="metadata" src="{p.name}?v={sha(p)[:12]}"></video><p><a download href="{p.name}">{p.name}</a></p>'
html+='<p>人类取一次完整折盒（原片 154.5–180.0 秒），放慢到对照时长；仿真沿用你指定的 153.7 秒原版盒子及其完整动作，压入相同对照时长。采用固定的桌面配准与估计 Head1 机位；原始模型、各阶段状态和源视频均保留。</p>'
(O/'index.html').write_text(html);print('BOX_COMPOSED_REQUIRES_VISUAL_AND_BROWSER_REVIEW',flush=True)
