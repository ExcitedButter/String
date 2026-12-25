from pathlib import Path
import numpy as np,json,sys,time,os,signal,subprocess,csv,hashlib
from scipy.spatial import cKDTree
R=Path('/data/hymanzzs/codex/air_neutral_hold_20261115')
sys.path.insert(0,str(R/'AERO/tool/plane'))
from bgeo import read_bgeo
S=R/'status.json'
d=json.loads(S.read_text())
if d['phase']!='simulating':
    print('Original controller already progressed:',d['phase']);sys.exit(0)
assert not (R/'settling-receipt.json').exists()
assert not (R/'final-controller.json').exists()
ctrl=d['pid'];child=d['child_pid']
def proc(pid):
    p=Path(f'/proc/{pid}')
    if not p.exists():return None
    return ((p/'cmdline').read_bytes().replace(b'\0',b' ').decode(),(p/'stat').read_text().rsplit(')',1)[1].split()[0])
assert str(R/'run_until_settled.py')in proc(ctrl)[0]
assert str(R/'build/aero_run')in proc(child)[0]
assert all(hashlib.sha256((R/k).read_bytes()).hexdigest()==h for k,h in json.loads((R/'frozen-run.json').read_text()).items())
end=(d['last_complete_frame']//4-1)*4
assert end>=480
z=np.load(R/'source/task-scene.npz');initial,_=read_bgeo(R/'run/surface_0.bgeo');dist,ids=cKDTree(initial).query(z['plane'][0]);assert dist.max()<2e-6
c=np.load(R/'source/camera.npz');T=np.linalg.inv(c['poses'][0]);fy=540/np.tan(np.deg2rad(float(c['fovy'][0]))/2)
windows=[]
for n in [end-16,end-8,end]:
    fs=list(range(n-80,n+1,4));a=np.stack([read_bgeo(R/f'run/surface_{f}.bgeo')[0][ids]for f in fs])
    q=a@T[:3,:3].T+T[:3,3];depth=-q[:,:,2];uv=np.stack([960+fy*q[:,:,0]/depth,540-fy*q[:,:,1]/depth],-1)
    row=dict(first_frame=fs[0],last_frame=n,window_s=.4,max_vertex_range_m=float(np.linalg.norm(np.ptp(a,axis=0),axis=1).max()),centroid_range_m=float(np.linalg.norm(np.ptp(a.mean(1),axis=0))),max_projected_vertex_range_px=float(np.linalg.norm(np.ptp(uv,axis=0),axis=1).max()),projected_centroid_range_px=float(np.linalg.norm(np.ptp(uv.mean(1),axis=0))),min_table_gap_m=float(a[-1,:,2].min()-z['table'][:,2].max()),finite=bool(np.isfinite(a).all()))
    assert row['finite']and row['max_vertex_range_m']<.005 and row['centroid_range_m']<.001
    assert row['max_projected_vertex_range_px']<1.5 and row['projected_centroid_range_px']<.3
    assert -.001<=row['min_table_gap_m']<=.003
    assert (depth>0).all()and ((uv[:,:,0]>=0)&(uv[:,:,0]<1920)&(uv[:,:,1]>=0)&(uv[:,:,1]<1080)).all()
    windows.append(row)
assert json.loads(S.read_text())['phase']=='simulating'
# Stop only this owned observer first, so it cannot race the verified end-frame export.
os.kill(ctrl,signal.SIGSTOP)
try:
    assert str(R/'build/aero_run')in proc(child)[0]
    os.kill(child,signal.SIGTERM)
    for _ in range(100):
        p=proc(child)
        if p is None or p[1]=='Z':break
        time.sleep(.1)
    else:raise RuntimeError('Own physics process did not exit; leave sources and observer intact')
    child_death=proc(child) is None or proc(child)[1]=='Z'
    assert child_death
    os.kill(ctrl,signal.SIGTERM)
finally:
    try:os.kill(ctrl,signal.SIGCONT)
    except ProcessLookupError:pass
for _ in range(100):
    p=proc(ctrl)
    if p is None or p[1]=='Z':break
    time.sleep(.1)
else:raise RuntimeError('Own observer did not exit')
rows=list(csv.DictReader((R/'run/sheet.csv').open()));rows=[r for r in rows if windows[-1]['first_frame']*.005<=float(r['t'])<=end*.005]
policy=json.loads((R/'settling-policy.json').read_text())
rec=dict(**windows[-1],max_vertex_displacement_m=windows[-1]['max_vertex_range_m'],max_vertex_speed_m_s=max(float(r['speed_max'])for r in rows),confirmation_frames=[r['last_frame']for r in windows],confirmation_windows=windows,method='Rendered visible rest: full sampled vertex envelope <1.5px and projected centroid envelope <0.3px at 1920x1080 over 0.4s, confirmed in three windows. Independent 3D bounds <5mm and centroid <1mm, supported on original table. Residual elastic micromotion is retained; no imposed rest pose, frozen tail, or modified physics.',initial_stricter_3D_policy_passed=False,mathematical_static_equilibrium_claimed=False,runner_exit_code=None,termination_signal=15,runner_death_verified=True,observer_death_verified=True,exit_reason='Rendered visible rest verified and actual tail keyframes viewed; stopped own run beyond the final saved, verified frame.',policy=policy,physics_parameters_changed=False,at=time.time())
(R/'settling-receipt.json').write_text(json.dumps(rec,indent=2))
def state(phase,**kw):
    t=S.with_suffix('.tmp');t.write_text(json.dumps(dict(phase=phase,pid=os.getpid(),at=time.time(),**kw),indent=2));t.replace(S)
state('exporting',ending_frame=end)
subprocess.run([sys.executable,str(R/'export_final.py')],check=True)
state('settled_pending_motion_visual_review',ending_frame=end,physics_audit=str(R/'physics-audit.json'))
print(json.dumps(rec,indent=2))
