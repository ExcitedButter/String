"""Prepare reviewable outputs once collection finishes; never approves/publishes."""
from pathlib import Path
import json,subprocess,time,fcntl,os
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';S=W/'work/lab_six_refine_20261114'
lock=(O/'finish.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);(O/'finish.pid').write_text(str(os.getpid()))
while True:
    status=json.loads((O/'status.json').read_text())
    if status.get('last_error'):raise RuntimeError(status['last_error'])
    if status.get('collected_streams')==6:break
    time.sleep(30)
for script,args in [('build_display.py',['clips']),('build_display.py',['assemble']),('verify.py',[]),('temporal_review.py',[])]:
    print('START',script,args,flush=True);subprocess.run(['python3',str(S/script),*args],cwd=W,check=True)
(O/'ready-for-visual-review.json').write_text(json.dumps(dict(at=time.time(),all_deliveries_assembled=True,numerical_verification_passed=True,full_visual_review_pending=True,browser_playback_pending=True,desktop_published=False),indent=2))
print('READY_FOR_VISUAL_REVIEW; NO_DESKTOP_REPLACEMENT',flush=True)
