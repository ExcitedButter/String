"""One spatial warp from the original accepted sources; exact old frame map."""
from pathlib import Path
import json,hashlib,subprocess,cv2,numpy as np,time
from PIL import Image,ImageDraw
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';P=O/'human-review';C=O/'clips';C.mkdir(exist_ok=True)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def prepare():
 old=W/'outputs/human_sim_real_20261113/clips'
 rects={'rope':[0,0,960,540],'cloth':[0,0,960,540],'shuffle':[40,50,880,490],'bread':[85,102,790,438],'pipette':[71,80,818,460],'shoelace':[32,42,896,498]}
 plan={}
 for c,(x,y,w,h) in rects.items():
  A=np.array([[960/w,0,-x*960/w],[0,540/h,-y*540/h],[0,0,1]],float)
  rec=json.loads((old/f'{c}-human.json').read_text());H=A@np.array(rec['matrix_source_pixels_to_output']);picks=np.load(old/f'{c}-human-source-indices.npy');np.save(P/f'{c}-source-indices.npy',picks)
  plan[c]=dict(source=rec['source'],source_sha256=rec['source_sha256'],source_indices_file=str(P/f'{c}-source-indices.npy'),source_indices_sha256=sha(P/f'{c}-source-indices.npy'),matrix_source_pixels_to_output=H.tolist(),matrix_from_previous_clip=A.tolist(),crop_previous_clip=[x,y,w,h],anisotropy=float((960/w)/(540/h)),timing_changed=False,task_independent_fixed_transform=True)
 (O/'human-crop-plan.json').write_text(json.dumps(plan,indent=2))
def build():
 plan=json.loads((O/'human-crop-plan.json').read_text())
 for c,row in plan.items():
  src=Path(row['source']);assert sha(src)==row['source_sha256'];picks=np.load(row['source_indices_file']);assert len(picks)==900 and np.all(np.diff(picks)>=0)
  out=C/f'{c}-human.mp4';receipt=out.with_suffix('.json')
  signature=hashlib.sha256(json.dumps(row,sort_keys=True).encode()).hexdigest()
  if out.exists()and receipt.exists()and json.loads(receipt.read_text()).get('signature')==signature:continue
  H=np.array(row['matrix_source_pixels_to_output']);cap=cv2.VideoCapture(str(src));cap.set(1,int(picks[0]));index=int(picks[0])-1;last=-1
  temp=out.with_suffix('.partial.mp4');enc=subprocess.Popen(['/opt/homebrew/bin/ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','960x540','-r','30','-i','-','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)],stdin=subprocess.PIPE)
  try:
   for k,fi in enumerate(picks):
    while index<fi:assert cap.grab(),(c,index);index+=1
    if fi!=last:
     ok,im=cap.retrieve();assert ok;(h,w)=im.shape[:2];frame=cv2.warpPerspective(im,H,(960,540),flags=cv2.INTER_LINEAR,borderValue=(10,10,10));data=frame.tobytes();last=fi
    enc.stdin.write(data)
   enc.stdin.close();assert enc.wait()==0
  except BaseException:enc.kill();raise
  finally:cap.release()
  temp.replace(out);subprocess.run(['/opt/homebrew/bin/ffmpeg','-v','error','-xerror','-i',str(out),'-f','null','-'],check=True,capture_output=True)
  receipt.write_text(json.dumps(dict(**row,signature=signature,sha256=sha(out),frames=900,fps=30,full_decode_passed=True,source_times_modified=False,one_spatial_resampling=True),indent=2));print('HUMAN',c,flush=True)
  # Review every 15th displayed frame and the full-height border where robot
  # fingers previously appeared. Human high-lift/near-lens occlusion remains real.
  cap=cv2.VideoCapture(str(out));sheet=Image.new('RGB',(1600,1080),'#eee');d=ImageDraw.Draw(sheet)
  for j,fi in enumerate(range(0,900,15)):
   cap.set(1,fi);ok,im=cap.read();assert ok;pic=Image.fromarray(cv2.cvtColor(im,cv2.COLOR_BGR2RGB)).resize((160,90));sheet.paste(pic,((j%10)*160,(j//10)*180+16));d.text(((j%10)*160+3,(j//10)*180+2),str(fi),fill='black');border=Image.fromarray(cv2.cvtColor(im[:100],cv2.COLOR_BGR2RGB)).resize((160,50));sheet.paste(border,((j%10)*160,(j//10)*180+111))
  cap.release();sheet.save(P/f'{c}-full-span-crop-review.jpg',quality=96)
if __name__=='__main__':prepare();build()
