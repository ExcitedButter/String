"""Bind a camera archive and a left arm report to the local STRING harness. Offline."""
import argparse, sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
STATION=HERE.parents[1]
V=STATION/'calibration/vkl'
sys.path.insert(0,str(STATION.parent))
from harness.runner import run_experiment

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ['recording','audit','report','output']: parser.add_argument(name,type=Path)
    parser.add_argument('--scope',choices=('left','dual'),default='left',help='dual is for legacy offline archives only')
    args=parser.parse_args()
    dest=args.output.resolve()
    if dest.exists() or dest.is_relative_to(STATION.parent.parent):
        parser.error('choose a fresh SW_OUT run directory')
    inputs=[v.resolve(strict=True) for v in [args.recording,args.audit,args.report,HERE/'measurements.json']]
    code=[HERE/f for f in ['review.py','run_review.py','fit.py','vision.py']]
    code+=[V/'inspect_vk_mcap.py',V/'audit_vkl.py',V/'vkl_pixels.py']+sorted((V/'vk-schema').rglob('*.capnp'))
    spec=dict(phase='infrastructure',question='What rack evidence and arm discrepancies are reproducible in this archived scene?',
              task_revision=2,identity=dict(workflow=args.scope+'-tube-review', hardware_commands=False),
              cwd=str(HERE),wall_timeout_s=80,argv=[sys.executable,'-I','-B',str(HERE/'review.py'),
                   *map(str,inputs),sys.executable,args.scope],
              files=[dict(path=str(f),role='code') for f in code]+[dict(path=str(f),role='input') for f in inputs],
              expected_outputs=[dict(path='review.json',format='json',required_keys=['scene','arms','issues','geometry'],
              required_values={'scope':args.scope,'decision':'HOLD','hardware_commands':False,'deployment_approved':False}),
                                dict(path='overview.jpg',min_bytes=1024)])
    out=run_experiment(spec,dest)
    print(out['status'],dest)
    if out['status']!='completed':
        print(out.get('errors'),(dest/'stderr.log').read_text()[-1200:])
        raise SystemExit(1)

if __name__=='__main__':main()
