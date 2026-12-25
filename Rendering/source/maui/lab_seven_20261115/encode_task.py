from pathlib import Path
import json,hashlib,subprocess,time,sys,fcntl
R=Path('/data/hymanzzs/codex/lab_seven_20261115');name=sys.argv[1];d=R/name;F='/data/hymanzzs/codex/tying_E10_pretty_20261031/bin/ffmpeg';sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();lk=(d/'encode.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB)
locks=json.loads((d/'render-lock.json').read_text())
for p,h in locks.items():assert sha(Path(p))==h,p
mapping=json.loads((d/'display-map.json').read_text());receipts=[];source_hashes=None
for i in range(900):
 p=d/'frames'/f'frame-{i:04d}.png';j=json.loads(p.with_suffix('.json').read_text());c=json.loads(p.with_suffix('.camera.json').read_text());assert j['output_frame']==i;assert j.get('physics_steps')==0;assert c['physics_steps']==0;assert c['resolution']==[1280,720] if name.endswith('lab')else c['resolution']==[1920,1080]
 if name.startswith('bread'):
  assert j['frame']==mapping[i]and j['plate_material']['shared_by_both_plates']and j['max_transform_error']<2e-6 and not j['source_relative_motion_modified']
 elif name.startswith('shoelace'):
  assert j['unique_frame']==mapping[i]and j['lace_color']=='uniform purple'
  if source_hashes is None:source_hashes=j['source_hashes']
  else:assert source_hashes==j['source_hashes']
 elif name.startswith('box'):assert j['frame']==mapping[i]and j['reference_video_sha256']=='383f2c810dddd4144ca600e552a54fdd8c766d011cbc82f5b34823c76f8cc449'
 if name.endswith('lab'):assert c['environment']['table_landmark_error_px']<.005 and not c['environment']['pleated_geometry']
 receipts.append(dict(output_frame=i,png_sha256=sha(p),source=j,camera=c))
(d/'delivery').mkdir(exist_ok=True);out=d/'delivery'/f'{name}.mp4';log=(d/'delivery/encode.log').open('w');p=subprocess.Popen([F,'-v','error','-y','-f','image2pipe','-framerate','30','-i','pipe:0','-an','-vf','setsar=1','-r','30','-frames:v','900','-c:v','libx264','-threads','2','-preset','fast','-crf','15','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE,stderr=log)
try:
 for i in range(900):p.stdin.write((d/'frames'/f'frame-{i:04d}.png').read_bytes())
 p.stdin.close();assert p.wait()==0
except BaseException:p.kill();raise
p=subprocess.run([F,'-v','error','-xerror','-i',str(out),'-progress','pipe:1','-f','null','-'],capture_output=True,text=True);assert p.returncode==0 and not p.stderr.strip(),p.stderr;assert [int(l.split('=')[1])for l in p.stdout.splitlines()if l.startswith('frame=')][-1]==900
(d/'delivery/all-receipts.json').write_text(json.dumps(receipts));(out.with_suffix('.json')).write_text(json.dumps(dict(task=name,frames=900,fps=30,duration_s=30,sha256=sha(out),full_decode_passed=True,source_indices=mapping,source_motion_modified=False,physics_steps=0,source_hashes=source_hashes,receipts_sha256=sha(d/'delivery/all-receipts.json'),at=time.time()),indent=2));print('ENCODED',name,flush=True)
