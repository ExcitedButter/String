"""Agent on local kinematics. Physical input is limited to passive .13 telemetry."""
from datetime import datetime
from pathlib import Path
import os
import sys
import hashlib
import math

HERE=Path(__file__).resolve()
W=HERE.parents[2]
R=W/'real_robot'
sys.path[:0]=[str(HERE.parent),str(R),str(W.parent)]
from harness.io import read_json, atomic_json, now
from harness.sim2real import direct
from harness.runner import run_experiment, inspect_run
import left_compare as lc
from policy import simulate,watch
import numpy as np
from importlib.metadata import version

LEFT={'ip':'192.0.2.13','mac':'02:00:00:00:00:13'}
MATH=R/'runs/left-math-archive'
TRACE=R/'runs/left-trace-archive'
FLAGS=dict(motion_sent=False,settings_changed=False,execution_tested=False,deployment_approved=False)
CONFIG=W/'environment/robot-station.json'

def evidence(path):
    rec=inspect_run(path.parent)
    if rec['status']!='completed' or not any(Path(f['path']).resolve()==path.resolve() and
            f['sha256']==hashlib.sha256(path.read_bytes()).hexdigest() for f in rec['outputs']):
        raise ValueError('Missing or changed source')
    doc=read_json(path)
    if not doc['complete'] or doc['ip']!=LEFT['ip'] or any(doc[k] is not False for k in FLAGS):
        raise ValueError('Unexpected trace or solver capture')
    return doc

def read_passive():
    cfg=read_json(CONFIG)
    direct.validate(cfg)
    if cfg['left']!=LEFT or direct.PORT!=30002 or version('xarm-python-sdk')!='1.18.18':
        raise ValueError('Unexpected device or SDK')
    from xarm.x3.report import ReportDataStructure
    return direct.listen(LEFT,8,ReportDataStructure)

def task(out,live):
    raw=evidence(MATH/'math.json')
    trace=evidence(TRACE/'trace.json')
    model=lc.fit(raw)
    batches=[r['received_ns'] for r in trace['frames']]
    if len(batches)<2 or batches!=sorted(batches):raise ValueError('Invalid timing data')
    times=[(n-batches[0])*1e-9 for n in sorted(set(batches))]
    out.update(source='left_arm_passive_30002' if live else 'recorded_left_arm',physical_actions=[],
               timing_source='Recorded Mac receive intervals, starting with first complete batch.',
               platform='Kinematic local model, synthetic velocity lag, no contact or physical execution.')
    out['before']=read_passive() if live else raw['before']
    base=out['before'][0]
    out['decision']=watch(base)
    def validate(rows):
        for r in rows:
            if any(r[k]!=base[k] for k in ('state','mode','joints_rad','cmd_num','collision_sensitivity',
                'self_collision_detection','tcp_payload_kg','tcp_center_of_mass_raw','collision_tool_type')):
                raise ValueError('Changed observation, no continuation')
            if (r['axes']!=6 or r['robot_type']!=9 or r['firmware']!=model['firmware'] or
                r['world_offset_mm_rad']!=model['world_offset_mm_rad'] or r['tcp_offset_mm_rad']!=[0.]*6 or
                r['state'] not in (2,5) or r['mode'] or r['error_code'] or r['warn_code'] or r['cmd_num'] or
                r['diagnostics'].get('target_joint_speed_rad_s')!=[0.]*6 or
                any(list(x)!=[0,0] for x in r['diagnostics']['servo_status_codes'])):
                raise ValueError('Observation outside the tested stationary context')
            q=np.asarray(r['joints_rad'])
            if q.shape!=(6,) or not np.isfinite(q).all() or max(abs(q-model['origin']['q']))>math.radians(4):
                raise ValueError('Outside local numerical model domain')
            against=lc.xyzr([*(np.array(r['controller_tcp_m'])*1000),*r['controller_tcp_rpy_rad']])
            mismatch=lc.err(lc.project(model,q),against)
            if mismatch['mm']>.01 or mismatch['deg']>.01:
                raise ValueError('Local model mismatch')
    validate(out['before'])
    tests=out['simulation']={}
    expected={'nominal':None,'perturb':None,'fault':'fault','stale':'stale','frozen':'phase_timeout','recorded_gaps':'stale'}
    for name in expected:
        result=simulate(model,base['joints_rad'],lc.project,name,times)
        tests[name]=result
        if (result['complete']!=(expected[name] is None) or result['stop_reason']!=expected[name] or
            (not expected[name] and (len(result['transitions'])!=4 or result['final_max_joint_error_deg']>.003))):
            raise RuntimeError('Scenario did not match expected behavior: '+name)
    out['after']=read_passive() if live else raw['after']
    validate(out['after'])
    out['all_observations']=[watch(r) for r in out['before']+out['after']]
    out['simulation_tests_passed']=True

def worker(live):
    root=Path(os.environ['H4D_RUN_DIR'])
    os.environ['HOME']=str(root)
    out=dict(started_at=now(),ip=LEFT['ip'],simulation_tests_passed=False,**FLAGS)
    try:
        task(out,live)
    except Exception as exc:
        out['error']=str(exc)
        raise
    finally:
        out['finished_at']=now()
        atomic_json(root/'agent.json',out,compact=True)

def launch(live):
    root=(R/'runs').resolve(strict=True)
    name='left-policy-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    target=root/name
    sources=[HERE,HERE.with_name('policy.py'),R/'left_compare.py',Path(direct.__file__)]
    inputs=[MATH/'math.json',TRACE/'trace.json',CONFIG]
    spec=dict(phase='infrastructure',task_revision=1,question='Does the local left-arm policy converge and reject stale feedback?',
          identity=dict(workflow='left-policy',live_observation=live,**FLAGS),cwd=str(W.parent),
          wall_timeout_s=45,argv=[sys.executable,'-I','-B',str(HERE),'--worker','live' if live else 'offline'],
          files=[dict(path=str(p),role='code') for p in sources]+[dict(path=str(p),role='input') for p in inputs],
          expected_outputs=[dict(path='agent.json',format='json',required_keys=['simulation','decision','all_observations'],
                            required_values=dict(simulation_tests_passed=True,physical_actions=[],**FLAGS))])
    print('读取左臂状态，只在本地模型执行动作。' if live else '使用已保存的左臂姿态离线运行。',flush=True)
    print('记录目录',target,flush=True)
    rec=run_experiment(spec,target)
    if rec['status']!='completed':raise RuntimeError('本次未完成，请查看 agent.json 或 stderr.log')
    o=read_json(target/'agent.json')
    print('实机',o['decision']['decision'],o['decision']['issues'],'实机动作 0')
    for name,v in o['simulation'].items():
        print('仿真',name,'完成' if v['complete'] else '退出 '+v['stop_reason'],v['end_sim_s'],'秒')
if __name__=='__main__':
    a=sys.argv[1:]
    if a==['--live-read']:
        from agentic import launch as observe_left
        raise SystemExit(observe_left('observe',8))
    elif not a:launch(False)
    elif a in (['--worker','live'],['--worker','offline']):worker(a[1]=='live')
    else:raise SystemExit('Usage: left_agent.py [--live-read]')
