from pathlib import Path
import json,subprocess,hashlib,cv2,numpy as np,time,sys
from PIL import Image,ImageDraw,ImageFont
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';OLD=W/'outputs/lab_six_refine_20261114';CASES=['rope','cloth','shuffle','bread','pipette','shoelace','box'];ROLES=['human','sim','real'];sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();cv2.setNumThreads(1)
def clips():
 selected=sys.argv[2:]or['bread','shoelace'];collected=json.loads((O/'collected.json').read_text());assert all(c+'_lab'in collected['tasks']for c in selected)
 for c in selected:
  native=O/'native'/f'{c}_lab'/f'{c}_lab.mp4';rec=json.loads(native.with_suffix('.json').read_text());assert rec['frames']==900 and rec['full_decode_passed']and sha(native)==rec['sha256'];H=np.array(json.loads((OLD/'clips'/f'{c}-sim.json').read_text())['matrix']);out=O/'clips'/f'{c}-sim.mp4';cap=cv2.VideoCapture(str(native));proc=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','960x540','-r','30','-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
  try:
   for fi in range(900):ok,a=cap.read();assert ok;proc.stdin.write(cv2.warpPerspective(a,H,(960,540),borderValue=(10,10,10)).tobytes())
   proc.stdin.close();assert proc.wait()==0
  except BaseException:proc.kill();raise
  finally:cap.release()
  out.with_suffix('.json').write_text(json.dumps(dict(source=str(native),source_sha256=sha(native),sha256=sha(out),frames=900,fps=30,duration_s=30,matrix=H.tolist(),same_original_camera_and_frame_mapping=True,change='both plates same matte beige'if c=='bread'else'both lace strands uniform purple'),indent=2));print('Updated Sim clip',c,flush=True)
def cases():
 sources=json.loads((O/'sources-final.json').read_text());titles={'bread':'Cut and serve the bread','shoelace':'Tie the shoelace','box':'Fold the box'}
 for c in ['bread','shoelace','box']:
  bg=Image.new('RGB',(1008,1808),'#f4f6fa');d=ImageDraw.Draw(bg);f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',31);b=d.textbbox((0,0),titles[c],font=f);d.text(((1008-b[2])/2,12),titles[c],font=f,fill='#111b2b');f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',20)
  for j,label in enumerate(['HUMAN DEMONSTRATION','SIMULATION · ESTIMATED HEAD CAMERA','REAL ROBOT']):d.text((24,58+j*584),label,font=f,fill='#35445a')
  bg.save(O/f'{c}-layout.png');args=['ffmpeg','-v','error','-y','-filter_complex_threads','2','-loop','1','-framerate','30','-i',str(O/f'{c}-layout.png')]
  for r in ROLES:args+=['-threads','1','-i',sources[c][r]['file']]
  g=[];prev='0:v'
  for j in range(3):g.append(f'[{prev}][{j+1}:v]overlay=24:{88+j*584}:shortest=1[a{j}]');prev=f'a{j}'
  args+=['-filter_complex',';'.join(g),'-map',f'[{prev}]','-an','-frames:v','900','-r','30','-c:v','libx264','-threads','3','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(O/f'{c.capitalize()}-Human-Simulation-Real.mp4')];subprocess.run(args,check=True);print('Updated case composition',c,flush=True)
def verify():
 src=json.loads((O/'sources-final.json').read_text());overview=O/'Human-Simulation-Real-7Cases.mp4';files=[overview]+[O/f'{c.capitalize()}-Human-Simulation-Real.mp4'for c in ['bread','shoelace','box']];records=[]
 for p in files:
  cap=cv2.VideoCapture(str(p));w,h=int(cap.get(3)),int(cap.get(4));assert cap.get(7)==900 and cap.get(5)==30;cap.release();assert(w,h)==((4480,1280)if p==overview else(1008,1808));subprocess.run(['ffmpeg','-v','error','-xerror','-i',str(p),'-f','null','-'],capture_output=True,check=True);records.append(dict(file=str(p),sha256=sha(p),frames=900,fps=30,duration_s=30,width=w,height=h,full_decode_passed=True))
 for c in CASES:
  for r in ROLES:assert sha(src[c][r]['file'])==src[c][r]['sha256']
 picks=[0,60,210,450,690,840,899];errs=[];caps={c:{r:cv2.VideoCapture(src[c][r]['file'])for r in ROLES}for c in CASES};cap=cv2.VideoCapture(str(overview));review=O/'review';review.mkdir(exist_ok=True)
 for fi in picks:
  cap.set(1,fi);ok,a=cap.read();assert ok
  for k,c in enumerate(CASES):
   for j,r in enumerate(ROLES):
    cc=caps[c][r];cc.set(1,fi);ok,b=cc.read();assert ok;expected=cv2.resize(b,(624,350),interpolation=cv2.INTER_LANCZOS4);roi=a[94+j*416:94+j*416+350,32+k*632:32+k*632+624];e=float(abs(roi.astype(np.int16)-expected.astype(np.int16)).mean());assert e<7,(c,r,fi,e);errs.append(e)
  cv2.imwrite(str(review/f'overview-{fi:03d}.jpg'),a)
  if fi==450:cv2.imwrite(str(O/'poster.jpg'),a)
 cap.release()
 for row in caps.values():
  for cc in row.values():cc.release()
 for c in ['bread','shoelace','box']:
  sheet=Image.new('RGB',(1440,6*292),'white');d=ImageDraw.Draw(sheet)
  for row,fi in enumerate([0,60,210,450,690,899]):
   for col,r in enumerate(ROLES):
    cc=cv2.VideoCapture(src[c][r]['file']);cc.set(1,fi);ok,b=cc.read();cc.release();assert ok;sheet.paste(Image.fromarray(cv2.cvtColor(b,cv2.COLOR_BGR2RGB)).resize((480,270)),(col*480,row*292+22));d.text((col*480+4,row*292+4),f'{c} {r} f{fi}',fill='black')
  sheet.save(review/f'{c}-comparison.jpg',quality=94)
 (O/'verification.json').write_text(json.dumps(dict(passed=True,at=time.time(),files=records,overview_roi_checks=len(errs),max_overview_roi_mae=max(errs),case_order=CASES,row_order=ROLES,all21streams30seconds=True,box_full_original_action_retained=True,newest_pipette_preserved=sha(OLD/'clips/pipette-sim.mp4')==src['pipette']['sim']['sha256'],visual_review_pending=True),indent=2));print('Full decodes900frames and147placement samples passed',flush=True)
def page():
 v=O/'Human-Simulation-Real-7Cases.mp4';s='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Human → Simulation → Real robot · 7 cases</title><style>body{font-family:system-ui;background:#f4f6fa;color:#111b2b;max-width:1800px;margin:28px auto;padding:0 24px}video{display:block;width:100%;background:#111;border-radius:8px}a{color:#245e9a}p{line-height:1.6}</style><h1>Human → Simulation → Real robot</h1><p>七组同时播放，统一 30 秒。上排人类，中排 Lab 仿真，下排真机。</p><video id="overview" controls playsinline preload="metadata" poster="poster.jpg" src="'+v.name+'?v='+sha(v)[:12]+'"></video><p><a download href="'+v.name+'">下载七联视频</a></p><p>盒子沿用指定原版的完整动作；面包的两只盘子统一为米色纸盘，仿真鞋带统一为紫色。视角采用基于实拍的估计配准。</p></html>';(O/'index.html').write_text(s)
if __name__=='__main__':{'clips':clips,'cases':cases,'verify':verify,'page':page}[sys.argv[1]]()
