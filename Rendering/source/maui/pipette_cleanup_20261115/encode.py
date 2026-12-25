"""Verify every new native state/camera/fluid receipt and encode900 display frames."""
from pathlib import Path
import json,hashlib,subprocess,time,fcntl
import numpy as np
from PIL import Image
R=Path('/data/hymanzzs/codex/pipette_cleanup_20261115');F='/data/hymanzzs/codex/tying_E10_pretty_20261031/bin/ffmpeg'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
dest=R/'delivery';dest.mkdir(exist_ok=True);lk=(R/'encoding.lock').open('a');fcntl.flock(lk,fcntl.LOCK_EX|fcntl.LOCK_NB)
plan=json.loads((R/'timing.json').read_text());info=json.loads((R/'scene/scene.json').read_text());recipe=json.loads((R/'render-lock.json').read_text())
for path,digest in recipe['files'].items():assert sha(R/path)==digest,path
for path,digest in recipe.get('external_files',{}).items():assert sha(Path(path))==digest,path
physical=json.loads((R/'physical-check.json').read_text());assert physical['local_validation_passed']
receipts=[]
for fi in plan['selected_frames']:
 p=R/'frames'/f'frame-{fi:04d}.png';source=json.loads(p.with_suffix('.json').read_text());camera=json.loads(p.with_suffix('.camera.json').read_text())
 assert source['source_state_sha256']==info['source_state_hashes'][fi] and source['source_qpos_sha256']==info['source_qpos_hashes'][fi]
 assert source['source_states_sha256']==info['source_files']['states.h5']['sha256'] and source['pose_error']<2e-6
 assert source['visual_removed_bodies']==['waste'] and source['lighting_profile_sha256']==sha(R/'lighting.json')
 assert source['cup']['height_m']==.095 and source['cup']['outer_body_diameter_m']==.07 and source['cup']['receiver_only']
 assert not source['water']['source_particle_positions_modified'] and source['water']['physics_steps']==0
 assert camera['camera_contract_sha256']==sha(R/'camera.json') and camera['projection_error_px']<.002
 assert camera['max_source_matrix_restore_error']<2e-6 and camera['environment']['contract_sha256']==sha(R/'common-environment.json')
 assert camera['environment']['table_landmark_error_px']<.005 and not camera['environment']['pleated_geometry']
 with Image.open(p)as image:assert image.size==(1280,720);image.load()
 receipts.append(dict(frame=fi,png_sha256=sha(p),source_receipt=source,camera_receipt=camera))
mapping=np.load(R/'mapping.npz')['native_render_state'];assert len(mapping)==900 and set(mapping.tolist())==set(plan['selected_frames'])
movie=dest/'pipette-estimated-head-camera.mp4';temp=movie.with_suffix('.partial.mp4')
with (dest/'encode.log').open('w')as log:
 p=subprocess.Popen([F,'-v','error','-y','-f','image2pipe','-framerate','30','-i','pipe:0','-an','-vf','setsar=1','-frames:v','900','-r','30','-c:v','libx264','-threads','2','-preset','fast','-crf','15','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)],stdin=subprocess.PIPE,stderr=log)
 try:
  for fi in mapping:p.stdin.write((R/'frames'/f'frame-{fi:04d}.png').read_bytes())
  p.stdin.close();assert p.wait()==0
 except BaseException:p.kill();raise
test=subprocess.run([F,'-v','error','-xerror','-i',str(temp),'-progress','pipe:1','-f','null','-'],capture_output=True,text=True);assert test.returncode==0 and not test.stderr.strip(),test.stderr
frames=[int(l.split('=')[1])for l in test.stdout.splitlines()if l.startswith('frame=')];assert frames[-1]==900
temp.replace(movie);(dest/'all-source-receipts.json').write_text(json.dumps(receipts))
report=dict(case='pipette',file=str(movie),sha256=sha(movie),frames=900,fps=30,resolution=[1280,720],duration_s=30,native_render_states=len(receipts),source_indices=mapping.tolist(),mapping_sha256=sha(R/'mapping.npz'),camera_contract_sha256=sha(R/'camera.json'),full_decode_passed=True,physics_steps=0,source_motion_modified=True,source_timing_modified=True,user_authorized_replacement=True,render_scope='Replay of saved coupled simulation; no render-time dynamic state edits',actual_physics_check_sha256=sha(R/'physical-check.json'),actual_physics_check=physical,calibration='estimated from real recording; table-first registration; not hardware calibration',receipts_sha256=sha(dest/'all-source-receipts.json'),at=time.time(),visual_removed_bodies=['waste'],lighting_profile=json.loads((R/'lighting.json').read_text()),same_previous_native_execution=True)
movie.with_suffix('.json').write_text(json.dumps(report,indent=2));print(json.dumps(dict(sha256=report['sha256'],frames=900,native_render_states=len(receipts),full_decode_passed=True)))
