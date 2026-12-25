from pathlib import Path
import cv2,numpy as np,json,hashlib
from PIL import Image,ImageDraw
O=Path(__file__).resolve().parents[2]/'outputs/lab_seven_20261115';R=O/'review';R.mkdir(exist_ok=True);reports=[]
old=json.loads((O.parent/'lab_six_refine_20261114/camera-review.json').read_text())['frozen_files_sha256']
for c in['bread','shoelace']:
 p=O/'clips'/f'{c}-sim.mp4';cap=cv2.VideoCapture(str(p));a=[]
 while True:
  ok,b=cap.read()
  if not ok:break
  a.append(cv2.resize(cv2.cvtColor(b,cv2.COLOR_BGR2GRAY),(160,90)))
 cap.release();a=np.array(a,dtype=np.float32);assert len(a)==900;mean=a.mean((1,2));assert mean.min()>15;delta=np.r_[0,abs(np.diff(a,axis=0)).mean((1,2))];iso=np.r_[0,abs(a[1:-1]-(a[:-2]+a[2:])/2).mean((1,2)),0];ids=set(np.argsort(delta)[-3:].tolist()+np.argsort(iso)[-3:].tolist());picks=sorted({n for i in ids for n in range(max(0,i-1),min(900,i+2))});cap=cv2.VideoCapture(str(p))
 for pg,start in enumerate(range(0,len(picks),9)):
  subset=picks[start:start+9];im=Image.new('RGB',(1440,292*((len(subset)+2)//3)),'white');d=ImageDraw.Draw(im)
  for k,fi in enumerate(subset):cap.set(1,fi);ok,b=cap.read();assert ok;row,col=divmod(k,3);im.paste(Image.fromarray(cv2.cvtColor(b,cv2.COLOR_BGR2RGB)).resize((480,270)),(480*col,292*row+22));d.text((480*col+4,292*row+4),f'{c} f{fi} MAD{delta[fi]:.2f} isolated{iso[fi]:.2f}',fill='black')
  im.save(R/f'{c}-motion-{pg}.jpg',quality=94)
 cap.release();camera=O/'native'/f'{c}_lab'/'camera.json';h=hashlib.sha256(camera.read_bytes()).hexdigest();expected=next(v for k,v in old.items()if k.endswith(c+'/camera.json'));assert h==expected,(c,h,expected)
 reports.append(dict(case=c,frames_scanned=900,min_mean_luma=float(mean.min()),max_adjacent_mad=float(delta.max()),candidates_for_actual_visual_review=picks,original_accepted_camera_contract_unchanged=True,camera_sha256=h,numeric_scan_passed=True,visual_review_pending=True))
(O/'new-sim-temporal-review.json').write_text(json.dumps(reports,indent=2));print('All1800 new Sim frames numerically screened; original camera hashes match')
