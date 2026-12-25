"""Prepare reviewable updated comparisons; leave current desktop movies intact."""
from pathlib import Path
import json,hashlib,shutil,importlib.util,time,subprocess,cv2,numpy as np
from PIL import Image,ImageDraw
W=Path(__file__).resolve().parents[2];O=W/'outputs/pipette_cleanup_20261115';P=W/'outputs/lab_six_refine_20261114';C=O/'candidate';C.mkdir(exist_ok=True)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert json.loads((O/'collected.json').read_text())['passed']
if not(O/'before.json').exists():
    delivery=json.loads((P/'delivery.json').read_text());(O/'before.json').write_text(json.dumps(dict(at=time.time(),delivery=delivery,clips={str(p):sha(p)for p in(P/'clips').glob('*.mp4')},human_pipette_sha256=sha(P/'clips/pipette-human.mp4'),real_pp43_sha256=sha(P/'clips/pipette-real.mp4')),indent=2))
for name in ['clips','native']:(C/name).mkdir(exist_ok=True)
shutil.copy2(P/'motion-lock.json',C/'motion-lock.json')
for p in(P/'clips').iterdir():
    if p.name.startswith('pipette-sim'):continue
    dst=C/'clips'/p.name
    if not dst.exists():
        if p.name.startswith('pipette-real'):shutil.copy2(p,dst)
        else:dst.symlink_to(p)
for p in(P).glob('*-Human-Simulation-Real.mp4'):
    if p.name.startswith('Pipette'):continue
    dst=C/p.name
    if not dst.exists():dst.symlink_to(p)
for name in ['pipette-estimated-head-camera.mp4','pipette-estimated-head-camera.json']:
    shutil.copy2(O/'delivery'/name,C/'native'/name)
spec=importlib.util.spec_from_file_location('accepted_build',W/'work/lab_six_refine_20261114/build_display.py');b=importlib.util.module_from_spec(spec);spec.loader.exec_module(b);b.O=C;b.clips(['pipette']);b.assemble(['pipette'])
pure=O/'Pipette-Lab-Head-Cam.mp4'
if not pure.exists():pure.hardlink_to(C/'clips/pipette-sim.mp4')
for name,w,h in [('Pipette-Human-Simulation-Real.mp4',1008,1808),('Human-Simulation-Real-6Cases.mp4',3840,1280)]:
    p=C/name;cap=cv2.VideoCapture(str(p));assert (int(cap.get(7)),int(cap.get(3)),int(cap.get(4)))==(900,w,h);cap.release();subprocess.run(['ffmpeg','-v','error','-xerror','-i',str(p),'-f','null','-'],check=True,capture_output=True)
cap=cv2.VideoCapture(str(C/'clips/pipette-sim.mp4'));thumb=[]
while True:
    ok,a=cap.read()
    if not ok:break
    thumb.append(cv2.resize(cv2.cvtColor(a,cv2.COLOR_BGR2GRAY),(160,90)))
cap.release();assert len(thumb)==900
a=np.array(thumb,dtype=np.int16);delta=np.r_[0,abs(np.diff(a,axis=0)).mean((1,2))];largest=np.argsort(delta)[-8:].tolist();picks=sorted(set([0,60,210,450,540,600,660,720,750,780,810,840,899]+[i for n in largest for i in range(max(0,n-1),min(900,n+2))]))
review=O/'review';review.mkdir(exist_ok=True)
real=cv2.VideoCapture(str(C/'clips/pipette-real.mp4'));old=cv2.VideoCapture(str(P/'clips/pipette-sim.mp4'));new=cv2.VideoCapture(str(C/'clips/pipette-sim.mp4'))
for page,start in enumerate(range(0,len(picks),6)):
    sel=picks[start:start+6];sheet=Image.new('RGB',(1440,295*len(sel)),'white');d=ImageDraw.Draw(sheet)
    for row,n in enumerate(sel):
        old.set(1,n);ok,prev=old.read();assert ok;real.set(1,n);ok,r=real.read();assert ok;new.set(1,n);ok,now=new.read();assert ok
        for col,(label,im)in enumerate([('Real PP43',r),('Previous Sim',prev),('New Sim',now)]):
            d.text((col*480+5,row*295+4),f'{label} f{n} {n/30:.2f}s; delta {delta[n]:.2f}',fill='black');sheet.paste(Image.fromarray(cv2.cvtColor(im,cv2.COLOR_BGR2RGB)).resize((480,270)),(col*480,row*295+22))
    sheet.save(review/f'comparison-{page:02d}.jpg',quality=94)
real.release();old.release();new.release()
(O/'numerical-review.json').write_text(json.dumps(dict(passed=True,frames_scanned=900,max_adjacent_change=float(delta.max()),brightness_min=float(a.mean((1,2)).min()),brightness_max=float(a.mean((1,2)).max()),largest_motion_transitions=largest,visual_review_frames=picks,manual_review_pending=True,files=[dict(file=str(C/n),sha256=sha(C/n))for n in ['Pipette-Human-Simulation-Real.mp4','Human-Simulation-Real-6Cases.mp4']]),indent=2))
names=['Human-Simulation-Real-6Cases.mp4','Pipette-Human-Simulation-Real.mp4'];html='<!doctype html><meta charset="utf-8"><title>Pipette updated Lab</title><style>body{background:#f4f6fa;font-family:system-ui;margin:24px}video{display:block;width:100%;max-height:800px;background:#111;margin-bottom:24px}h1{font-size:22px}</style><h1>Updated Lab · Human → Simulation → Real</h1>'
for n in names:html+=f'<video controls playsinline preload="metadata" src="{n}?v={sha(C/n)[:12]}"></video>'
(C/'index.html').write_text(html);print('Two updated movies ready for actual visual and browser review',flush=True)
