from pathlib import Path
import hashlib,json,shutil,time,urllib.request
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_seven_20261115';D=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab');sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
v=json.loads((O/'verification.json').read_text());assert v['passed'];review=json.loads((O/'visual-review.json').read_text());assert review['passed']and review['scope']=='seven_case_final_delivery';browser=json.loads((O/'browser-review.json').read_text());assert browser['passed']and browser['actual_playback_to_end']and len(browser['final'])==1 and browser['final'][0]['ended']
baseline={r['file']:r['sha256']for r in json.loads((O/'desktop-before.json').read_text())};P=O/'previous';P.mkdir(exist_ok=True)
for path,h in baseline.items():assert sha(path)==h,path
items=[(O/'Human-Simulation-Real-7Cases.mp4',D/'Human-Simulation-Real-7Cases.mp4')]+[(O/f'{c.capitalize()}-Human-Simulation-Real.mp4',D/'Human-Simulation-Real'/f'{c.capitalize()}-Human-Simulation-Real.mp4')for c in['bread','shoelace','box']]+[(O/'clips'/f'{c}-sim.mp4',D/f'{c.capitalize()}-Lab-Head-Cam.mp4')for c in['bread','shoelace','box']];records=[]
for src,dest in items:
 if dest.exists():
  b=P/'desktop'/dest.relative_to(D);b.parent.mkdir(parents=True,exist_ok=True)
  if not b.exists():shutil.copy2(dest,b)
  assert sha(dest)==sha(b)
 dest.parent.mkdir(parents=True,exist_ok=True);tmp=dest.with_suffix('.installing.mp4');shutil.copy2(src,tmp);tmp.replace(dest);assert sha(dest)==sha(src)
 url='http://127.0.0.1:8766/outputs/lab_seven_20261115/'+str(src.relative_to(O))
 with urllib.request.urlopen(url,timeout=20)as u:b=u.read();assert u.status==200 and hashlib.sha256(b).hexdigest()==sha(src)
 records.append(dict(source=str(src),desktop=str(dest),sha256=sha(src),url=url,http_sha_verified=True))
changed={str(d)for _,d in items};untouched=[]
for path,h in baseline.items():
 if path not in changed:assert sha(path)==h;untouched.append(path)
page=W/'outputs/lab_six_refine_20261114/index.html';shutil.copy2(page,P/'previous-six-case-index.html');page.write_text('<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=../lab_seven_20261115/index.html?v=seven30-matchingplates-purplelaces"><a href="../lab_seven_20261115/index.html">最新七联，30秒</a>')
# Keep the earlier source movies and frozen physics packages intact; active links use the seven-case revision.
report=dict(passed=True,at=time.time(),files=records,page='http://127.0.0.1:8766/outputs/lab_seven_20261115/index.html',case_count=7,row_count=3,frames=900,fps=30,duration_s=30,complete_box_action_sped_up=54.4/30,box_real_speed=25*54.4/30,matching_beige_plates=True,uniform_purple_sim_laces=True,newest_pipette_included=True,previous_versions_recoverable=str(P),other_desktop_files_byte_identical=untouched,visual_review_sha256=sha(O/'visual-review.json'),browser_review_sha256=sha(O/'browser-review.json'))
(O/'delivery.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));(O/'status.json').write_text(json.dumps(dict(phase='seven_published_verified',at=time.time(),frames=900,streams=21,case_count=7,duration_s=30),indent=2));print(json.dumps(dict(passed=True,overview=records[0]['desktop'],seconds=30,frames=900,streams=21)))
