from pathlib import Path
import json,hashlib,shutil,time,urllib.request
W=Path(__file__).resolve().parents[2];O=W/'outputs/box_reference_correction_20261115';D=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab');P=W/'outputs/lab_six_refine_20261114'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
check=json.loads((O/'verification.json').read_text());assert check['passed']
visual=json.loads((O/'visual-review.json').read_text());assert visual['passed']and visual['scope']=='all_final_box_streams'
browser=json.loads((O/'browser-review.json').read_text());assert browser['passed']and browser['actual_playback_to_end']
assert all(v['ended']and abs(v['time']-54.4)<.001 and not v['error']for v in browser['final'])
old_delivery=json.loads((P/'delivery.json').read_text());assert all(sha(r['desktop'])==r['sha256']for r in old_delivery['files'])
assert json.loads((O/'source-hash-audit.json').read_text())['passed']
assert json.loads((O/'geometry-audit.json').read_text())['passed']
targets=[(O/'Box-Human-Simulation-Real.mp4',D/'Human-Simulation-Real/Box-Human-Simulation-Real.mp4'),(O/'Box-Lab-Head-Cam.mp4',D/'Box-Lab-Head-Cam.mp4')];records=[];backup=O/'previous';backup.mkdir(exist_ok=True)
for src,dest in targets:
    assert sha(src)==next(r['sha256']for r in check['files']if Path(r['file']).name==src.name)
    if dest.exists()and sha(dest)!=sha(src):
        p=backup/dest.name
        if not p.exists():shutil.copy2(dest,p)
        assert sha(dest)==sha(p)
    dest.parent.mkdir(exist_ok=True);temp=dest.with_suffix('.installing.mp4');shutil.copy2(src,temp);temp.replace(dest);assert sha(dest)==sha(src)
    url='http://127.0.0.1:8766/outputs/box_reference_correction_20261115/'+src.name
    with urllib.request.urlopen(url,timeout=20)as r:assert r.status==200 and int(r.headers['Content-Length'])==src.stat().st_size
    records.append(dict(file=str(src),desktop=str(dest),sha256=sha(src),url=url,http_verified=True))
assert all(sha(r['desktop'])==r['sha256']for r in old_delivery['files'])
page=P/'index.html';html=page.read_text()
if 'id="box-case"'not in html:
    shutil.copy2(page,backup/'six-case-index-before-box-link.html')
    html=html.replace('</main>','<section id="box-case"><h2>Fold the box</h2><p><a href="../box_reference_correction_20261115/index.html">纸箱：人类 → Lab 仿真 → 真机对照</a> · <a href="../box_reference_correction_20261115/Box-Lab-Head-Cam.mp4">纯 Lab 视频</a></p></section></main>');page.write_text(html)
delivery=dict(at=time.time(),passed=True,files=records,page='http://127.0.0.1:8766/outputs/box_reference_correction_20261115/index.html',frames=1632,fps=30,duration_s=54.4,real_speed=25,human_single_fold_source_interval_s=[154.5,180],sim_source_duration_s=153.7,sim_complete_fold_and_hands_free_hold=True,reference_video_sha256='383f2c810dddd4144ca600e552a54fdd8c766d011cbc82f5b34823c76f8cc449',source_lineage_assistance_preserved=True,sim_physics_steps_during_render=0,source_files_preserved=True,existing_six_movies_byte_identical=True,calibration='Fixed common visually estimated robotHead1;not hardware calibration',browser_review_sha256=sha(O/'browser-review.json'),visual_review_sha256=sha(O/'visual-review.json'))
(O/'delivery.json').write_text(json.dumps(delivery,ensure_ascii=False,indent=2));(O/'status.json').write_text(json.dumps(dict(at=time.time(),phase='published_verified',frames=1632,total=1632,final_videos=2),indent=2));print('PublishedBoxcomparisonandpureLab;allsevenexistingdesktopmoviesunchanged',flush=True)

legacy=W/'outputs/box_human_sim_real_20261115/index.html'
legacy.write_text('<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=../box_reference_correction_20261115/index.html"><p><a href="../box_reference_correction_20261115/index.html">已按指定原版修正盒子，请查看新版</a></p>')
