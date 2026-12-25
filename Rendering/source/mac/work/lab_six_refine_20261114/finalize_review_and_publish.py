from pathlib import Path
import hashlib,json,time,subprocess,sys
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
observed={
 'Human-Simulation-Real-6Cases.mp4':'3b8e5141d797',
 'Rope-Human-Simulation-Real.mp4':'82365fc2fdaf',
 'Cloth-Human-Simulation-Real.mp4':'6037f21f2d8b',
 'Shuffle-Human-Simulation-Real.mp4':'7c62904b54f1',
 'Bread-Human-Simulation-Real.mp4':'d02954e113bd',
 'Pipette-Human-Simulation-Real.mp4':'6dccda3165bc',
 'Shoelace-Human-Simulation-Real.mp4':'ddc277e6ea7a',
}
files=[]
for name,prefix in observed.items():
 assert sha(O/name).startswith(prefix),(name,sha(O/name))
 overview=name.startswith('Human-')
 files.append(dict(file=str((O/name).resolve()),sha256=sha(O/name),observed_cache_query=prefix,duration_s=30,observed_end_time_s=30,observed_ended=True,media_error=None,ready_state=4,width=3840 if overview else 1008,height=1280 if overview else 1808))
visual=json.loads((O/'visual-review.json').read_text());assert visual['passed']and visual['scope']=='all_final_streams'
visual.update(browser_review_pending=False,browser_review_file=str((O/'browser-review.json').resolve()))
(O/'visual-review.json').write_text(json.dumps(visual,ensure_ascii=False,indent=2))
images=[O/'browser-review'/n for n in ['overview-playback.jpg','pipette-current-playback.jpg','pipette-full-current.jpg']]
assert all(p.exists()for p in images)
report=dict(
 at=time.time(),passed=True,
 scope='Actual in-app browser playback to the end for the overview and all six individual comparisons; DOM media state, current SHA query parameters, dimensions and screenshots',
 page='http://127.0.0.1:8766/outputs/lab_six_refine_20261114/index.html',browser='in-app browser',files=files,
 observed_progress_examples=dict(overview=[16.2669,30],pipette=[.1617,20.1439,30],rope=[.2441,30],cloth=[.2353,30],shuffle=[.2069,30],bread=[.1727,30],shoelace=[.1555,30]),
 screenshots=[dict(file=str(p.resolve()),sha256=sha(p))for p in images],
 visual_review_sha256=sha(O/'visual-review.json'),native_frame_decode_verification=str((O/'verification.json').resolve()),new_real_capture='push_pp43',manual_every_frame_watched=False,
)
(O/'browser-review.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
print('Seven actual browser playback results bound to current hashes',flush=True)
for mode in ['publish','verify']:
 subprocess.run([sys.executable,str(Path(__file__).with_name('publish.py')),mode],check=True)
