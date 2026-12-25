"""Isolated visual correction; retain the completed native execution and timings."""
from pathlib import Path
import json,shutil,hashlib,subprocess,os,time

OLD=Path('/data/hymanzzs/codex/pipette_bomex_update_20261114/variant')
R=Path('/data/hymanzzs/codex/pipette_cleanup_20261115')
R.mkdir(exist_ok=True)
assert not (R/'prepared.json').exists(), 'Inspect existing correction before preparing again'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
lock=json.loads((OLD/'render-lock.json').read_text())
for n,h in lock['files'].items():assert sha(OLD/n)==h,n
for n in ['scene','water-surfaces']:(R/n).symlink_to(OLD/n,target_is_directory=True)
for n in ['camera.json','camera-design.json','layout.json','common-environment.json','bomex.py','water_cache.py','fluid_surface.py','matched_camera.py','appearance_environment.py','unified_environment.py','mapping.npz','timing.json','physical-check.json','water-cache-complete.json']:
    shutil.copy2(OLD/n,R/n)
profile=dict(exposure_ev=.65,world_color=[.10,.10,.10],world_strength=.35,light_color=[1.,1.,1.],light_power_multiplier=1.35,reason='Match current real PP43 brightness with neutral illumination; preserve black arms and dark curtains')
(R/'lighting.json').write_text(json.dumps(profile,indent=2))
src=(OLD/'render.py').read_text()
needle="if g['body']!='beaker'"
assert src.count(needle)==1
src=src.replace(needle,"if g['body'] not in ['beaker','waste']")
needle='for si,bi,rr in [(2,2,.004),(3,4,.043)]:'
assert src.count(needle)==1
src=src.replace(needle,'for si,bi,rr in [(2,2,.004)]:')
needle="source_pose_sha256=source_poses_sha,resolution="
assert src.count(needle)==1
src=src.replace(needle,"source_pose_sha256=source_poses_sha,visual_removed_bodies=['waste'],lighting_profile_sha256=hashlib.sha256((root/'lighting.json').read_bytes()).hexdigest(),preserved_pour_receiver='BOMEX250',resolution=")
(R/'render.py').write_text(src)
parts=json.loads((OLD/'scene/scene.json').read_text())['parts']
removed=[g['name']for g in parts if g['body']=='waste']
assert len(removed)==33
(R/'prepared.json').write_text(json.dumps(dict(at=time.time(),old=str(OLD),source_files_unchanged=True,mapping_sha256=sha(R/'mapping.npz'),removed_visual_body='waste',removed_visual_geometries=removed,preserved_receiver='BOMEX250 nominal70x95mm',native_dynamics_recomputed=False,source_tip_drop_and_solver_parcels_unchanged=True,lighting=profile),indent=2))
print('Prepared isolated correction;33 waste-bin parts omitted;BOMEX receiver retained')
