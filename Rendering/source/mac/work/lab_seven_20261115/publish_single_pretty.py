from pathlib import Path
import sys,json,hashlib,shutil,time,urllib.request
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';case=sys.argv[1];names={'box':'Box-Pretty-30s.mp4','bread':'Bread-Cut-and-Serve-Pretty-30s.mp4','shoelace':'Shoelace/Shoelace-Pretty-Purple-30s.mp4'};assert case in names;n=case+'_pretty';sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();s=O/'native'/n/f'{n}.mp4';v=json.loads((O/'pretty-review'/f'visual-{n}.json').read_text());assert v['passed']and v['sha256']==sha(s);b=json.loads((O/f'{case}-pretty-browser-review.json').read_text());assert b['passed']and b['actual_playback_to_end'];p=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Pretty')/names[case];p.parent.mkdir(parents=True,exist_ok=True)
if p.exists()and sha(p)!=sha(s):
 prev=O/'previous/pretty'/names[case];prev.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,prev)
t=p.with_suffix('.installing.mp4');shutil.copy2(s,t);t.replace(p);assert sha(s)==sha(p)
u='http://127.0.0.1:8766/outputs/lab_seven_20261115/native/'+n+'/'+n+'.mp4'
with urllib.request.urlopen(u,timeout=30)as r:assert r.status==200 and hashlib.sha256(r.read()).hexdigest()==sha(s)
j=dict(passed=True,at=time.time(),file=str(p),sha256=sha(s),frames=900,fps=30,duration_s=30,width=1920,height=1080,http_sha_verified=True,browser_review=f'{case}-pretty-browser-review.json',visual_review=f'pretty-review/visual-{n}.json');(O/f'{case}-pretty-delivery.json').write_text(json.dumps(j,indent=2));print(str(p))
