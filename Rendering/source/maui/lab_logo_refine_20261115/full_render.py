from pathlib import Path
import os,subprocess,json,time,importlib.util,hashlib,sys,fcntl
R=Path('/data/hymanzzs/codex/lab_logo_refine_20261115');OLD=R.with_name('lab_six_refine_20261114');PY='/data/hf_home/envs/deform360_full/bin/python'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
row=next(x for x in json.loads((R/'motion-lock.json').read_text())['cases']if x['case']=='cloth')
indices=row['native_render_indices']
def load(name,file):
    spec=importlib.util.spec_from_file_location(name,file);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def invariants():
    for file,h in json.loads((R/'invariant-inputs.json').read_text()).items():assert sha(Path(file))==h,file
    review=json.loads((R/'camera-review.json').read_text());assert review['passed_for_full_render']
    for rel,h in review['frozen_files_sha256'].items():assert sha(R/rel)==h,rel
if '--worker'in sys.argv:
    wid=int(sys.argv[-1]);invariants();m=load('reference_command',OLD/'remote_render.py');m.R=R
    os.environ['MATCH_APPROVED_GPU']=os.environ['LOGO_GPU'];args,env=m.command('cloth',indices[wid::2],False,wid);env['LOGO_PALETTE']=str(R/'selected-palette.json')
    with (R/f'cloth/logs/full-{wid}.log').open('w')as log:subprocess.run(args,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    invariants();sys.exit(0)
lock=(R/'workflow.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
def state(phase,**kw):
    p=R/'status.json';t=p.with_suffix('.tmp');t.write_text(json.dumps(dict(phase=phase,at=time.time(),**kw),indent=2));t.replace(p)
jobs=[]
try:
    invariants();assert not (R/'full-launch.json').exists()
    for wid,(index,gpu,allowed)in enumerate([(1,'GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8',{'2233795'}),(3,'GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b',set())]):
        apps=set(subprocess.check_output(['nvidia-smi','-i',gpu,'--query-compute-apps=pid','--format=csv,noheader,nounits'],text=True).split());assert apps<=allowed,(index,apps)
        free=int(subprocess.check_output(['nvidia-smi','-i',gpu,'--query-gpu=memory.free','--format=csv,noheader,nounits'],text=True));assert free>10000
        env=os.environ.copy();env.update(LOGO_GPU=gpu,OPENBLAS_NUM_THREADS='1');f=(R/f'worker-{wid}.log').open('w');q=subprocess.Popen([PY,str(R/'full_render.py'),'--worker',str(wid)],env=env,stdout=f,stderr=subprocess.STDOUT);jobs.append((q,f))
    (R/'full-launch.json').write_text(json.dumps(dict(workers=[dict(pid=q.pid,gpu_index=[1,3][i],source_states=len(indices[i::2]))for i,(q,f)in enumerate(jobs)],native_states=len(indices),displayed_frames=900,physics_steps=0,at=time.time()),indent=2))
    while not all(q.poll()is not None for q,f in jobs):
        assert not any(q.poll()not in[None,0]for q,f in jobs),'Own render worker failed'
        state('rendering',native_done=len(list((R/'cloth/frames').glob('frame-*.png'))),native_total=len(indices),displayed_frames=900);time.sleep(5)
    assert all(q.returncode==0 for q,f in jobs)
    for q,f in jobs:f.close()
    invariants();palette_sha=sha(R/'selected-palette.json');atlas_sha=sha(R/'cloth/inputs/michigan-cse-atlas.png');audits=list((R/'cloth/frames').glob('audit-*.json'));assert len(audits)==2
    for p in audits:
        a=json.loads(p.read_text());assert a['logo_palette_sha256']==palette_sha and a['atlas_sha256']==atlas_sha and a['max_deform_vertex_error_m']==0 and a['source_frame_count']==3865
    state('encoding',native_done=len(indices),native_total=len(indices));m=load('reference_encode',OLD/'encode_remote.py');m.R=R;report=m.encode(row)
    report.update(logo_palette=json.loads((R/'selected-palette.json').read_text()),ink_only_change=True,cloth_vertex_count=14948,native_source_frame_count=3865,all_original_invariants_sha256_passed=True)
    (R/'cloth/delivery/cloth-estimated-head-camera.json').write_text(json.dumps(report,indent=2))
    state('ready',report=report)
except BaseException as e:
    state('failed',error=repr(e));raise
