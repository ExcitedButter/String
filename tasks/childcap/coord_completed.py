"""Offline completed-cap measurements; no policy decisions or GPU work."""
import sys,json,numpy as np
from pathlib import Path
import os; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
import cap_scene as S
for nm in sys.argv[1:]:
 p=Path(SP.out('sweep','childcap',make=False))/'runs'/nm;a=json.loads((p/'analysis.json').read_text());ep=json.loads((p/'episode.json').read_text());z=np.load(p/'truth.npz');t=z['t'];j=int(np.argmin(abs(t-(t[-1]-1))))
 xyz=np.stack([z['outer_'+k+'_mm'] for k in ['dx','dy','dz']],1);drift=float(np.linalg.norm(xyz[-1]-xyz[j]));step=ep['runner']['steps'];x=np.load(p/'sim'/('x_%d.npy'%step));sl=S.body_slices(ep['info']);outer=x[sl['outer']];inner=x[sl['inner']]
 xy=float(np.hypot(*a['outer_final_dxy_mm']));tilt=float(z['outer_tilt_deg'][-1]);oz=float(outer[:,2].min()*1000);iz=float(inner[:,2].min()*1000)
 # Evaluation definition fixed before the current bank completes; not fed to the controller.
 removed=bool(xy>40 and a['inner_rise_max_mm']>10)
 table_rest=bool(-.5<oz<1.5 and tilt<5 and drift<1)
 out=dict(run=nm,policy_free=ep['result'].get('free'),strokes=ep['result'].get('strokes'),inner_rise_max_mm=a['inner_rise_max_mm'],outer_xy_mm=xy,outer_final_tilt_deg=tilt,outer_min_z_mm=oz,inner_min_z_mm=iz,last_second_drift_mm=drift,bottle_slide_max_mm=a['bottle_slide_max_mm'],removed=removed,upright_table_rest=table_rest,removed_and_upright_table_rest=removed and table_rest,solver='original cs_run_spring')
 (p/'coord_outcome.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out))
