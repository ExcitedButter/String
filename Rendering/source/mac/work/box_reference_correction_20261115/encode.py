from pathlib import Path
import json,hashlib,subprocess,time
R=Path('/data/hymanzzs/codex/box_reference_correction_20261115');F='/data/hymanzzs/codex/tying_E10_pretty_20261031/bin/ffmpeg'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
recipe=json.loads((R/'render-lock.json').read_text())
for n,h in recipe['files'].items():assert sha(R/n)==h,n
info=json.loads((R/'scene.json').read_text());source_receipts=json.loads((R/'source-receipts.json').read_text());receipts=[]
for fi in range(1632):
    p=R/'frames'/f'frame-{fi:04d}.png';s=json.loads(p.with_suffix('.json').read_text());c=json.loads(p.with_suffix('.camera.json').read_text())
    assert s['source_state_sha256']==info['source_state_hashes'][fi]and s['pose_error']<2e-6 and s['physics_steps']==0
    assert s['reference_video_sha256']==info['reference_video_sha256']
    assert s['original_video_frame']==source_receipts[fi]['original_video_frame'] and s['geometry_variant']==source_receipts[fi]['geometry_variant']
    assert c['camera_contract_sha256']==sha(R/'camera.json')and c['projection_error_px']<.002
    assert c['environment']['table_landmark_error_px']<.005 and not c['environment']['pleated_geometry']and c['resolution']==[1280,720]and c['samples']==64
    receipts.append(dict(frame=fi,png_sha256=sha(p),source=s,camera=c))
(R/'delivery').mkdir(exist_ok=True);out=R/'delivery/box-estimated-head-camera.mp4'
with(R/'delivery/encode.log').open('w')as log:
    p=subprocess.Popen([F,'-v','error','-y','-f','image2pipe','-framerate','30','-i','pipe:0','-an','-vf','setsar=1','-r','30','-frames:v','1632','-c:v','libx264','-threads','2','-preset','fast','-crf','15','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE,stderr=log)
    try:
        for fi in range(1632):p.stdin.write((R/'frames'/f'frame-{fi:04d}.png').read_bytes())
        p.stdin.close();assert p.wait()==0
    except BaseException:p.kill();raise
test=subprocess.run([F,'-v','error','-xerror','-i',str(out),'-progress','pipe:1','-f','null','-'],capture_output=True,text=True);assert test.returncode==0 and not test.stderr.strip(),test.stderr
counts=[int(l.split('=')[1])for l in test.stdout.splitlines()if l.startswith('frame=')];assert counts[-1]==1632
(R/'delivery/all-source-receipts.json').write_text(json.dumps(receipts))
(out.with_suffix('.json')).write_text(json.dumps(dict(at=time.time(),sha256=sha(out),file=str(out),frames=1632,fps=30,duration_s=54.4,width=1280,height=720,full_decode_passed=True,source_execution_unchanged=True,source=str(info['source']),source_duration_s=info['source_duration_s'],physics_steps=0,complete_execution=True,calibration='estimated table registration,not hardware calibration',receipts_sha256=sha(R/'delivery/all-source-receipts.json')),indent=2));print('BOX_ENCODED',sha(out))
