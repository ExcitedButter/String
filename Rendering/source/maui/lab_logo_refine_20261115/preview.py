from pathlib import Path
import os,subprocess,json,time,importlib.util,hashlib
R=Path('/data/hymanzzs/codex/lab_logo_refine_20261115')
old=R.with_name('lab_six_refine_20261114')
spec=importlib.util.spec_from_file_location('reference_command',old/'remote_render.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);m.R=R
G='GPU-bf5f9a9b-fa08-3a04-2a7e-acd0e59b1b6b'
apps=subprocess.check_output(['nvidia-smi','-i',G,'--query-compute-apps=pid','--format=csv,noheader,nounits'],text=True).strip()
mem=int(subprocess.check_output(['nvidia-smi','-i',G,'--query-gpu=memory.used','--format=csv,noheader,nounits'],text=True))
assert not apps and mem<10
os.environ['MATCH_APPROVED_GPU']=G
for name in ['reference-charcoal','muted-navy']:
    folder=R/'cloth/preview'/name;folder.mkdir()
    args,env=m.command('cloth',[537,735],False,0);args[args.index('--output')+1]=str(folder);env['LOGO_PALETTE']=str(R/'palettes'/(name+'.json'))
    with (R/'cloth/logs'/('preview-'+name+'.log')).open('w')as log:subprocess.run(args,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    audit=json.loads((folder/'audit-0537.json').read_text());assert audit['max_deform_vertex_error_m']==0 and audit['max_transform_matrix_error']<2e-6
(R/'preview-complete.json').write_text(json.dumps(dict(at=time.time(),palettes=['reference-charcoal','muted-navy'],native_frames=[537,735],resolution=[1280,720],samples=96,source_geometry_unchanged=True),indent=2))
