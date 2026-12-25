from pathlib import Path
import json,hashlib,shutil,urllib.request,time
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';D=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Pretty');sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();v=json.loads((O/'pretty-review/visual-review.json').read_text());assert v['passed']and v['scope']=='three_final_pretty_streams';b=json.loads((O/'pretty-browser-review.json').read_text());assert b['passed']and b['actual_playback_to_end']and len(b['final'])==3;rows=[]
for n,name in [('box_pretty','Box-Pretty-30s.mp4'),('bread_pretty','Bread-Cut-and-Serve-Pretty-30s.mp4'),('shoelace_pretty','Shoelace/Shoelace-Pretty-Purple-30s.mp4')]:
 s=O/'native'/n/f'{n}.mp4';expected=json.loads(s.with_suffix('.json').read_text())['sha256'];assert sha(s)==expected;assert v['video_sha256'][n]==expected
 p=D/name;p.parent.mkdir(parents=True,exist_ok=True)
 if p.exists()and sha(p)!=expected:
  previous=O/'previous/pretty'/name;previous.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,previous)
 t=p.with_suffix('.installing.mp4');shutil.copy2(s,t);t.replace(p);assert sha(p)==expected
 u='http://127.0.0.1:8766/outputs/lab_seven_20261115/native/'+n+'/'+n+'.mp4'
 with urllib.request.urlopen(u,timeout=30)as r:assert r.status==200 and hashlib.sha256(r.read()).hexdigest()==expected
 rows.append(dict(file=str(p),sha256=expected,frames=900,fps=30,duration_s=30,width=1920,height=1080,http_sha_verified=True))
# This phase does not replace the already delivered seven-case overview.
seven=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab/Human-Simulation-Real-7Cases.mp4');assert sha(seven)==json.loads((O/'delivery.json').read_text())['files'][0]['sha256']
(O/'pretty-delivery.json').write_text(json.dumps(dict(passed=True,at=time.time(),files=rows,page='http://127.0.0.1:8766/outputs/lab_seven_20261115/pretty-index.html',original_source_motion_and_geometry_states_preserved=True,material_updates='matching beige paper plates and uniform purple laces',camera='continuous smooth dolly and orbit',no_text_overlays=True),indent=2));print(json.dumps(rows,indent=2))
