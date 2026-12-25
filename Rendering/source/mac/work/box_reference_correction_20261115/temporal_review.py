from pathlib import Path
import cv2,json,numpy as np
from PIL import Image,ImageDraw
O=Path(__file__).resolve().parents[2]/'outputs/box_reference_correction_20261115';P=O/'clips/box-sim.mp4';cap=cv2.VideoCapture(str(P));small=[]
while True:
 ok,a=cap.read()
 if not ok:break
 small.append(cv2.resize(cv2.cvtColor(a,cv2.COLOR_BGR2GRAY),(160,90)))
cap.release();a=np.array(small,dtype=np.float32);assert len(a)==1632
mean=a.mean((1,2));delta=abs(np.diff(a,axis=0)).mean((1,2));isolated=abs(a[1:-1]-(a[:-2]+a[2:])/2).mean((1,2));ids=(np.argsort(isolated)[-6:]+1).tolist();picks=sorted({f for i in ids for f in range(i-1,i+2)})
assert mean.min()>15,'Potential blank frame requires actual review'
cap=cv2.VideoCapture(str(P))
for pg,start in enumerate(range(0,len(picks),9)):
 subset=picks[start:start+9];sheet=Image.new('RGB',(1440,292*((len(subset)+2)//3)),'white');d=ImageDraw.Draw(sheet)
 for n,fi in enumerate(subset):
  cap.set(1,fi);ok,b=cap.read();assert ok;row,col=divmod(n,3);sheet.paste(Image.fromarray(cv2.cvtColor(b,cv2.COLOR_BGR2RGB)).resize((480,270)),(col*480,row*292+22));d.text((col*480+5,row*292+3),f'frame {fi}, {fi/30:.2f}s; isolated score {isolated[fi-1]:.2f}',fill='black')
 sheet.save(O/'review'/f'temporal-{pg:02d}.jpg',quality=94)
cap.release();(O/'temporal-review.json').write_text(json.dumps(dict(frames_scanned=len(a),min_mean_luma=float(mean.min()),max_mean_luma=float(mean.max()),max_adjacent_mad=float(delta.max()),highest_isolated_frame_candidates=ids,candidate_neighbors_for_visual_review=picks,potential_blank_frames=[],numeric_screen_complete=True,manual_review_pending=True,claim='All frames screened numerically; candidates need visual inspection, not an assertion that every frame was manually watched'),indent=2));print('Temporal numeric screen complete; visual inspection required',ids)
