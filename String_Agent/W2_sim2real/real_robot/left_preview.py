"""Local Lite 6 model check, .13 only. Numerical SDK queries only. No motion API."""
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from importlib.metadata import version

HERE = Path(__file__).resolve()
STATION = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(STATION.parent))
from left_diagnostics import LEFT, stable
from harness.io import atomic_json, now, read_json
from harness.runner import run_experiment
from harness.sim2real import direct


def compute(cmd, base, out):
    """Sample mathematical FK, IK and limit functions. No actual trajectory or timed command."""
    def get(method, count, *args):
        result = list(method(*args))
        out['queries'].append(method.__name__)
        if len(result) != count+1 or not all(map(math.isfinite,result)) or result[0] != 0:
            raise ValueError('Invalid SDK reply from ' + method.__name__)
        time.sleep(.025)
        return result[1:]

    def check():
        s, = get(cmd.get_state,1)
        err, warn = get(cmd.get_err_code,2)
        queue, = get(cmd.get_cmdnum,1)
        if s != base['state'] or err or warn or queue:
            raise ValueError('Status changed or pending event')
        q = get(cmd.get_joint_states,21,3)
        if any(q[7:13]) or any(abs(x-y)>math.radians(.1) for x,y in zip(q[:6],base['joints_rad'],strict=True)):
            raise ValueError('Readings diverged during stationary checks')
        out['checks'].append(dict(at=now(),state=s,measured_rad=q[:6],error=err,warn=warn,queue=queue))
        return q[:6]

    def fk(angles):
        return get(cmd.get_fk,6,angles+[0.])

    q0 = check()
    p0 = fk(q0)
    out['origin'] = dict(q=q0, pose=p0)
    # For each axis, query two hypothetical FK values about a common reference.
    # No numerical endpoint in this file is an actuation request.
    for i in range(6):
        pair=[]
        for sign in (-1,1):
            q=q0.copy()
            q[i] += math.radians(sign*8)
            pair.append(dict(q=q,pose=fk(q)))
        out['pairs'].append(pair)
        if i%3 == 2:
            check()
    # Deterministic held-out combinations. Only used for comparing FK functions.
    for i in range(12):
        q=[a+math.radians(4*math.sin((i+1)*(j+1)*.713)) for j,a in enumerate(q0)]
        out['holdout'].append(dict(q=q,pose=fk(q)))
        if i%6 == 5:
            check()
    for name in ('J6','Z'):
        series=out['samples'][name]=[]
        for step in range(11):
            t=step/10
            if name=='J6':
                requested=q0.copy()
                requested[5]+=math.radians(.5*t)
                target=fk(requested)
            else:
                target=p0.copy()
                target[2]+=t
            q=get(cmd.get_ik,7,target)[:6]
            solved=fk(q)
            joint,=get(cmd.is_joint_limit,1,q+[0.])
            tcp,=get(cmd.is_tcp_limit,1,target)
            if joint not in (0,1) or tcp not in (0,1):
                raise ValueError('Invalid limit flag')
            series.append(dict(fraction=t,q=q,pose=solved,goal=target,joint_limit=bool(joint),tcp_limit=bool(tcp)))
            if step in (5,10):
                check()


def run(config):
    started=now()
    out=dict(started_at=started,ip=LEFT['ip'],queries=[],checks=[],samples={},pairs=[],holdout=[],
             motion_sent=False,settings_changed=False,execution_tested=False,deployment_approved=False,
             complete=False,scope='Numerical model queries only. Independent hypothetical inputs. No actuation.')
    try:
        inventory=read_json(config)
        direct.validate(inventory)
        if inventory['left']!=LEFT or version('xarm-python-sdk')!='1.18.18':
            raise ValueError('Unexpected identity or SDK version')
        from xarm.core.comm import SocketPort
        from xarm.core.config.x_config import XCONF
        from xarm.core.wrapper import UxbusCmdTcp
        from xarm.x3.report import ReportDataStructure
        before=out['before']=direct.listen(LEFT,8,ReportDataStructure)
        base=stable(before)
        if base['tcp_offset_mm_rad']!=[0]*6:
            raise ValueError('This flange comparison requires a zero tool offset')
        p=SocketPort(LEFT['ip'],XCONF.SocketConf.TCP_CONTROL_PORT,heartbeat=False,forbid_uds=True)
        try:
            if not p.connected:
                raise ConnectionError('No SDK connection')
            compute(UxbusCmdTcp(p),base,out)
        finally:
            p.close()
        after=out['after']=direct.listen(LEFT,8,ReportDataStructure)
        stable(before+after)
        out['complete']=True
    except Exception as e:
        out['error']=type(e).__name__+' '+str(e)
    out['finished_at']=now()
    return out


def launch():
    devices=STATION/'environment/robot-station.json'
    root=(HERE.parent/'runs').resolve(strict=True)
    target=root/('left-math-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+str(os.getpid()))
    spec=dict(phase='infrastructure',question='How closely does the offline left model follow the controller solver?',
        identity=dict(workflow='left-math',motion_sent=False),task_revision=1,
        cwd=str(STATION.parent),wall_timeout_s=90,
        argv=[sys.executable,'-I','-B',str(HERE),'--query',str(devices)],
        files=[dict(path=str(p),role='code') for p in [HERE,HERE.with_name('left_diagnostics.py'),Path(direct.__file__)]]+
              [dict(path=str(devices),role='devices')],
        expected_outputs=[dict(path='math.json',format='json',required_keys=['queries','complete'],
                        required_values=dict(motion_sent=False,settings_changed=False,
                                             deployment_approved=False,execution_tested=False))])
    print('左臂控制器数值试算，不改设置或发送运动。',target,flush=True)
    rec=run_experiment(spec,target)
    if rec['status']!='completed':
        raise RuntimeError('采集失败，请检查运行记录')
    data=read_json(target/'math.json')
    if not data['complete']:
        raise RuntimeError(data['error'])
    print('只读查询完成。',len(data['queries']),'项查询，包括',len(data['holdout']),'个独立验证姿态。')
    print('未进行实机运动或避碰验证。')


if __name__=='__main__':
    if len(sys.argv)==1:
        launch()
    elif len(sys.argv)==3 and sys.argv[1]=='--query':
        work=Path(os.environ['H4D_RUN_DIR'])
        os.environ['HOME']=str(work)
        atomic_json(work/'math.json',run(sys.argv[2]))
    else:
        raise SystemExit(2)
