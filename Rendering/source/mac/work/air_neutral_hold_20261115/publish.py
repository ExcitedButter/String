from pathlib import Path
import hashlib,json,shutil,time,urllib.request

W=Path(__file__).resolve().parents[2]
O=W/'outputs/air_neutral_hold_20261115'
D=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Pretty')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
v=json.loads((O/'verification.json').read_text())
checks=json.loads((O/'final-review/checks.json').read_text())
review=json.loads((O/'visual-review.json').read_text())
browser=json.loads((O/'browser-review.json').read_text())
assert review['passed'] and review['scope']=='all_final_streams'
assert browser['passed'] and browser['actual_playback_to_end']
assert checks['plane_frame_coverage_passed'] and checks['source_pose_and_vertices_preserved']
assert review['video_sha256']=={r['file']:r['sha256'] for r in v['videos']}
targets={'Air-Plane-Natural-Hold-0.5x.mp4':'Paper-Plane.mp4','Air-Plane-Natural-Hold-1x.mp4':'Paper-Plane-Realtime.mp4'}
previous=O/'previous-desktop';previous.mkdir(exist_ok=True)
rows=[]
for r in v['videos']:
    src=O/r['file'];dst=D/targets[r['file']]
    assert sha(src)==r['sha256']
    if dst.exists() and sha(dst)!=r['sha256']:
        old=previous/dst.name
        if old.exists():assert sha(old)==sha(dst)
        else:shutil.copy2(dst,old)
    if not dst.exists() or sha(dst)!=r['sha256']:
        tmp=dst.with_suffix('.tmp.mp4');shutil.copy2(src,tmp)
        assert sha(tmp)==r['sha256'];tmp.replace(dst)
    url='http://127.0.0.1:8766/outputs/air_neutral_hold_20261115/'+src.name
    with urllib.request.urlopen(url,timeout=30)as response:received=hashlib.sha256(response.read()).hexdigest()
    assert received==sha(dst)==r['sha256']
    rows.append(dict(source=str(src),desktop=str(dst),sha256=received,frames=r['frames'],duration_s=r['duration_s'],HTTP_sha256_verified=True))
(O/'delivery.json').write_text(json.dumps(dict(passed=True,at=time.time(),videos=rows,full_browser_playback_verified=True,original_arm_bases_and_scene_unchanged=True,newly_simulated_flight=True,previous_desktop_files_preserved=str(previous)),indent=2))
(O/'delivery-status.json').write_text(json.dumps(dict(phase='complete',at=time.time()),indent=2))
print(json.dumps(rows,indent=2))
