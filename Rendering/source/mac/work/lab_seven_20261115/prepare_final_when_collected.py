from pathlib import Path
import subprocess,json,time,fcntl,sys
W=Path(__file__).resolve().parents[2];T=W/'work/lab_seven_20261115';O=W/'outputs/lab_seven_20261115';lk=(O/'finish.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB);assert not(O/'ready-for-final-review.json').exists(),'Final movie already prepared; review existing files'
while True:
 p=O/'collected.json'
 if p.exists()and json.loads(p.read_text()).get('complete'):break
 time.sleep(10)
def call(n,args):subprocess.run(['python3',str(T/n),*args],check=True)
call('finish_seven.py',['clips','bread']);call('build_seven.py',['assemble']);call('finish_seven.py',['cases']);call('finish_seven.py',['verify']);call('finish_seven.py',['page'])
(O/'ready-for-final-review.json').write_text(json.dumps(dict(at=time.time(),complete=True,visual_review_still_required=True,browser_playback_still_required=True,frames=900,fps=30,duration_s=30,case_count=7),indent=2));print('Seven-case and refreshed cases ready for actual visual and browser review',flush=True)
