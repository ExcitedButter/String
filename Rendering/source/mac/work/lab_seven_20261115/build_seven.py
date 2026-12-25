from pathlib import Path
import json,hashlib,subprocess,time,sys,cv2,numpy as np
from PIL import Image,ImageDraw,ImageFont
from concurrent.futures import ThreadPoolExecutor
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';OLD=W/'outputs/lab_six_refine_20261114';BOX=W/'outputs/box_reference_correction_20261115';C=O/'clips';C.mkdir(exist_ok=True)
CASES=['rope','cloth','shuffle','bread','pipette','shoelace','box'];ROLES=['human','sim','real'];TITLES=['Knot the rope','Fold the T-shirt','Shuffle the cards','Cut and serve the bread','Pipette transfer','Tie the shoelace','Fold the box'];LABELS=['HUMAN DEMONSTRATION','SIMULATION · ESTIMATED HEAD CAMERA','REAL ROBOT'];sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();cv2.setNumThreads(1)
def retime(role):
 src=BOX/'clips'/f'box-{role}.mp4';out=C/f'box-{role}.mp4';indices=np.rint(np.linspace(0,1631,900)).astype(int);cap=cv2.VideoCapture(str(src));assert cap.get(7)==1632;proc=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','960x540','-r','30','-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
 try:
  k=0
  for fi in range(1632):
   ok,a=cap.read();assert ok
   if k<900 and fi==indices[k]:proc.stdin.write(a.tobytes());k+=1
  proc.stdin.close();assert proc.wait()==0 and k==900
 except BaseException:proc.kill();raise
 finally:cap.release()
 out.with_suffix('.json').write_text(json.dumps(dict(source=str(src),source_sha256=sha(src),sha256=sha(out),frames=900,fps=30,duration_s=30,source_duration_s=54.4,speed_factor=54.4/30,source_indices=indices.tolist(),first_and_last_source_frame_included=True,no_action_segment_cut=True,real_speed=25*54.4/30 if role=='real'else None),indent=2));return str(out)
def prepare():
 protected=[]
 for root in [OLD,BOX]:
  for row in json.loads((root/'delivery.json').read_text())['files']:
   p=Path(row['desktop']);assert sha(p)==row['sha256'];protected.append(dict(file=str(p),sha256=sha(p)))
 (O/'desktop-before.json').write_text(json.dumps(protected,indent=2))
 with ThreadPoolExecutor(max_workers=3)as pool:list(pool.map(retime,ROLES))
 sources={}
 for case in CASES:
  sources[case]={}
  for role in ROLES:
   src=(C if case=='box'else OLD/'clips')/f'{case}-{role}.mp4';sources[case][role]=dict(file=str(src),sha256=sha(src))
 (O/'sources.json').write_text(json.dumps(sources,indent=2));print('Box three streams retimed end-to-end54.4s->30s; original six unchanged',flush=True)
def font(n,bold=False):return ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold'if bold else '')+'.ttf',n)
def center(d,x,y,text,f):
 bb=d.textbbox((0,0),text,font=f);d.text((x-(bb[2]-bb[0])/2,y),text,font=f,fill='#111b2b')
def assemble():
 sources=json.loads((O/'sources.json').read_text())
 for c in ['bread','shoelace']:
  p=C/f'{c}-sim.mp4';j=json.loads(p.with_suffix('.json').read_text());assert sha(p)==j['sha256'];sources[c]['sim']=dict(file=str(p),sha256=sha(p))
 (O/'sources-final.json').write_text(json.dumps(sources,indent=2))
 for c in CASES:
  for r in ROLES:
   p=Path(sources[c][r]['file']);assert sha(p)==sources[c][r]['sha256'];cap=cv2.VideoCapture(str(p));assert cap.get(7)==900 and cap.get(5)==30;cap.release()
 bg=Image.new('RGB',(4480,1280),'#f4f6fa');d=ImageDraw.Draw(bg)
 for k,t in enumerate(TITLES):center(d,32+k*632+312,12,t,font(29,True))
 for role,y in zip(LABELS,[94,510,926]):
  d.text((32,y-35),role,font=font(22,True),fill='#35445a')
  if y>94:center(d,2240,y-36,'↓',font(25,True))
 bg.save(O/'overview-layout.png');items=[(c,r)for r in ROLES for c in CASES];args=['ffmpeg','-v','error','-y','-filter_complex_threads','3','-loop','1','-framerate','30','-i',str(O/'overview-layout.png')]
 for c,r in items:args+=['-threads','1','-i',sources[c][r]['file']]
 graph=[];layout=[]
 for k,(c,r)in enumerate(items):graph.append(f'[{k+1}:v]scale=624:350:flags=lanczos,setsar=1,format=rgba[s{k}]');layout.append(f'{CASES.index(c)*632}_{ROLES.index(r)*416}')
 graph.append(''.join(f'[s{k}]'for k in range(21))+'xstack=inputs=21:layout='+'|'.join(layout)+':fill=0x00000000[tiles]');graph.append('[0:v][tiles]overlay=32:94:shortest=1:format=auto[overview]');(O/'overview.filter.txt').write_text(';\n'.join(graph));temp=O/'overview.assembling.mp4';args+=['-filter_complex_script',str(O/'overview.filter.txt'),'-map','[overview]','-an','-frames:v','900','-r','30','-c:v','libx264','-threads','4','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart','-progress',str(O/'overview.progress'),str(temp)];subprocess.run(args,check=True);temp.replace(O/'Human-Simulation-Real-7Cases.mp4');print('Seven-case overview assembled',flush=True)
if __name__=='__main__':{'prepare':prepare,'assemble':assemble}[sys.argv[1]]()
