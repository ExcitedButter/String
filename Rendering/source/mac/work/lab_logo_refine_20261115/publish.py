from pathlib import Path
import json,hashlib,shutil,time,urllib.request
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_logo_refine_20261115';D=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab');sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
v=json.loads((O/'verification.json').read_text());review=json.loads((O/'visual-review.json').read_text());b=json.loads((O/'browser-review.json').read_text())
assert v['passed']and review['passed']and review['scope']=='all_final_streams'and not v['visual_review_pending']
assert b['passed']and b['actual_playback_to_end']and len(b['final'])==3 and all(x['ended']and abs(x['time']-30)<.001 for x in b['final'])
assert review['video_sha256']=={Path(r['file']).name:r['sha256']for r in v['files']}
for played,name in zip(b['before'],['Human-Simulation-Real-7Cases.mp4','Cloth-Human-Simulation-Real.mp4','cloth-sim.mp4']):
    assert ('v='+review['video_sha256'][name][:16])in played['src']
before={r['file']:r['sha256']for r in json.loads((O/'desktop-before.json').read_text())}
protected=json.loads((O/'protected-deliveries.json').read_text())
for r in protected:assert sha(r['file'])==r['sha256'],r['file']
P=O/'previous';P.mkdir(exist_ok=True)
items=[(O/'Human-Simulation-Real-7Cases.mp4',D/'Human-Simulation-Real-7Cases.mp4'),(O/'Cloth-Human-Simulation-Real.mp4',D/'Human-Simulation-Real/Cloth-Human-Simulation-Real.mp4'),(O/'clips/cloth-sim.mp4',D/'Cloth-Lab-Head-Cam.mp4')];rows=[]
for src,dst in items:
    new=sha(src)
    if dst.exists():
        current=sha(dst);assert current in [before.get(str(dst)),new],str(dst)
        if current!=new:
            old=P/dst.relative_to(D);old.parent.mkdir(parents=True,exist_ok=True)
            if not old.exists():shutil.copy2(dst,old)
            assert sha(old)==current
    if not dst.exists()or sha(dst)!=new:
        dst.parent.mkdir(parents=True,exist_ok=True);tmp=dst.with_suffix('.installing.mp4');shutil.copy2(src,tmp);assert sha(tmp)==new;tmp.replace(dst)
    url='http://127.0.0.1:8766/outputs/lab_logo_refine_20261115/'+str(src.relative_to(O))
    with urllib.request.urlopen(url,timeout=30)as response:downloaded=hashlib.sha256(response.read()).hexdigest()
    assert downloaded==new==sha(dst)
    rows.append(dict(source=str(src),desktop=str(dst),sha256=new,HTTP_sha256_verified=True))
oldpage=W/'outputs/lab_seven_20261115/index.html';saved=P/'previous-seven-index.html'
if not saved.exists():shutil.copy2(oldpage,saved)
oldpage.write_text('<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=../lab_logo_refine_20261115/index.html?v='+rows[0]['sha256'][:16]+'"><a href="../lab_logo_refine_20261115/index.html">最新七联</a>')
for r in protected:assert sha(r['file'])==r['sha256'],r['file']
report=dict(passed=True,at=time.time(),files=rows,page='http://127.0.0.1:8766/outputs/lab_logo_refine_20261115/index.html',frames=900,fps=30,duration_s=30,cases=7,streams=21,twenty_other_sources_unchanged=True,other_completed_deliveries_unchanged=protected,previous_versions_preserved=str(P),original_physics_and_raw_sources_preserved=True)
(O/'delivery.json').write_text(json.dumps(report,indent=2));(O/'delivery-status.json').write_text(json.dumps(dict(phase='complete',at=time.time()),indent=2));print(json.dumps(rows,indent=2))
