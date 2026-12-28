"""Receive one set of passive .13 reports. No command channel or other device."""
import json, os, sys
from pathlib import Path
from importlib.metadata import version

STATION=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(STATION.parent))
from harness.io import now
from harness.sim2real import direct

def observe(path):
    path=path.resolve()
    if not path.parent.is_dir() or path.exists() or path.is_relative_to(STATION.parent.parent):
        raise ValueError('Choose a new report outside the repository')
    device=json.loads((STATION/'environment/robot-station.json').read_bytes())['left']
    if (device!={'ip':'192.0.2.13','mac':'02:00:00:00:00:13'} or
            direct.PORT!=30002 or version('xarm-python-sdk')!='1.18.18'):
        raise ValueError('Unexpected left arm, report port or SDK')
    os.environ['HOME']=str(path.parent)
    from xarm.x3.report import ReportDataStructure
    start=now()
    rows=direct.listen(device,25,ReportDataStructure)
    if len(rows)!=25 or not all(r['firmware']=='v2.7.1' and
            r['diagnostics']['report_bytes']==574 and
            r['diagnostics']['mode_flags_agree'] is True for r in rows):
        raise ValueError('Invalid or changed report stream')
    data=dict(started_at=start,finished_at=now(),reports_per_arm=len(rows),arms={'left':rows},
              hardware_commands=False,deployment_approved=False,port=30002,source_ip=device['ip'])
    with path.open('x',encoding='utf8') as out:
        json.dump(data,out,allow_nan=False)
    print(data['finished_at'],len(rows),{k:sorted({r[k] for r in rows}) for k in
          ['state','mode','error_code','cmd_num','warn_code','tcp_payload_kg','collision_sensitivity']})
    print('Tool feedback frames',sum(bool(r['diagnostics'].get('tool_monitor_raw')) for r in rows))

if __name__=='__main__':
    observe(Path(sys.argv[1]))
