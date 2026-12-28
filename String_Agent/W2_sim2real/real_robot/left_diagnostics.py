"""Station A. Read the left Lite 6 and check its current pose and two mathematical cases. No actuator methods."""
from datetime import datetime
from importlib.metadata import version
from pathlib import Path
import math
import os
import sys
import time

HERE = Path(__file__).resolve()
STATION = HERE.parents[1]
sys.path.insert(0, str(STATION.parent))
from harness.io import atomic_json, now, read_json
from harness.sim2real import direct, probe
from harness.runner import run_experiment

LEFT = {'ip':'192.0.2.13', 'mac':'02:00:00:00:00:13'}
KEYS = ('state','mode','cmd_num','error_code','warn_code','motor_enable_mask','motor_brake_mask',
        'world_offset_mm_rad','tcp_offset_mm_rad','tcp_center_of_mass_raw','tcp_payload_kg',
        'collision_sensitivity','self_collision_detection','collision_tool_type','firmware')
EXTRA = ('gravity_direction','servo_status_codes','collision_tool_params','is_reduced_mode','is_fence_mode')

def stable(rows):
    if not rows:
        raise ValueError('没有收到左臂数据')
    first = rows[0]
    for r in rows:
        if (r['state'] not in (2,5) or r['mode'] != 0 or r['cmd_num'] or r['error_code'] or
            r['warn_code'] or r['motor_enable_mask'] != 63 or r['motor_brake_mask'] != 63
            or r['firmware'] != 'v2.7.1' or r['axes']!=6 or r['robot_type']!=9):
            raise ValueError('状态、固件或电机反馈与本次静态诊断不符')
        d = r['diagnostics']
        if (len(d.get('servo_status_codes',[])) != 6 or
            any(list(code) != [0,0] for code in d['servo_status_codes']) or
            d.get('target_joint_speed_rad_s') != [0]*6 or d.get('target_tcp_speed') != 0):
            raise ValueError('伺服或目标速度反馈异常或缺失')
        if any(first[k]!=r[k] for k in KEYS) or any(d[k]!=first['diagnostics'][k] for k in EXTRA):
            raise ValueError('采样期间出现状态或配置变化')
        if first['joints_rad'] != r['joints_rad']:
            raise ValueError('关节报告在静态采样期间发生变化')
    return first

def inspect_pose(cmd, base, result):
    from scipy.spatial.transform import Rotation
    def get(method, count, *args):
        t = time.monotonic()
        response = list(method(*args))
        log = dict(method=method.__name__, at=now(), ms=round(1000*(time.monotonic()-t),3))
        result['queries'].append(log)
        if len(response)!=count+1 or not all(math.isfinite(x) for x in response):
            raise ValueError('无效响应 ' + method.__name__)
        log['reply'] = response
        if response[0] != 0:
            raise ValueError(f'{method.__name__} 返回 {response[0]}')
        return response[1:]
    def status():
        state, = get(cmd.get_state,1)
        error, warning = get(cmd.get_err_code,2)
        queue, = get(cmd.get_cmdnum,1)
        if state!=base['state'] or error or warning or queue:
            raise ValueError('查询期间状态改变、出现报错或队列非空')
    def difference(a,b):
        ra,rb=(Rotation.from_euler('xyz',x[3:]) for x in (a,b))
        return dict(mm=math.dist(a[:3],b[:3]),deg=math.degrees((ra.inv()*rb).magnitude()))
    status()
    debug=get(cmd.servo_get_dbmsg,16)
    result['servo_codes']=[debug[i:i+2] for i in range(0,12,2)]
    if any(debug[:12]):
        raise ValueError('关节诊断返回非零代码')
    pairs=[]
    for i in range(5):
        reported=get(cmd.get_joint_pos,7)[:6]
        measured=get(cmd.get_joint_states,21,3)
        if reported!=base['joints_rad'] or any(measured[7:13]):
            raise ValueError('当前关节位置或速度与静态采样不一致')
        pairs.append([abs(math.degrees(a-b)) for a,b in zip(reported,measured[:6])])
        if i<4:
            time.sleep(.25)
    result['max_readback_delta_deg']=list(map(max,zip(*pairs)))
    result['position_pairs']=len(pairs)
    status()
    # The only inputs to the kinematic getters are existing joint and TCP readings.
    # No jog, target offset, recovery or controller setting command exists here.
    q=measured[:6]+[0.]
    actual=get(cmd.get_tcp_pose,6)
    fk=get(cmd.get_fk,6,q)
    inverse=get(cmd.get_ik,7,actual)[:6]+[0.]
    check=get(cmd.get_fk,6,inverse)
    jl,=get(cmd.is_joint_limit,1,q)
    tl,=get(cmd.is_tcp_limit,1,actual)
    if jl not in (0,1) or tl not in (0,1):
        raise ValueError('限位反馈无效')
    status()
    result['current_pose_math']=dict(
        reported_vs_measured_fk=difference(actual,fk),
        inverse_roundtrip=difference(actual,check),
        inverse_joint_delta_deg=[math.degrees(a-b) for a,b in zip(inverse[:6],q[:6])],
        joint_limit_reported=bool(jl),tcp_limit_reported=bool(tl))

def collect(path):
    out=dict(started_at=now(),ip=LEFT['ip'],queries=[],sdk=version('xarm-python-sdk'),
             motion_sent=False,settings_changed=False,deployment_approved=False,
             execution_tested=False,diagnostic_complete=False)
    try:
        cfg=read_json(path)
        direct.validate(cfg)
        if cfg['left']!=LEFT or out['sdk']!='1.18.18':
            raise ValueError('左臂身份配置或 SDK 版本不匹配')
        from xarm.core.comm import SocketPort
        from xarm.core.config.x_config import XCONF
        from xarm.core.wrapper import UxbusCmdTcp
        from xarm.x3.report import ReportDataStructure
        out['before']=direct.listen(LEFT,10,ReportDataStructure)
        base=stable(out['before'])
        out['state']=base['state']
        out['controller_status']={2:'READY',5:'MODE_CHANGED'}[base['state']]
        port=SocketPort(LEFT['ip'],XCONF.SocketConf.TCP_CONTROL_PORT,heartbeat=False,forbid_uds=True)
        try:
            if not port.connected:
                raise ConnectionError('控制器查询通道未连通')
            cmd=UxbusCmdTcp(port)
            inspect_pose(cmd,base,out)
            out['endpoint_math']=probe.static_math(cmd,out['before'])
        finally:
            port.close()
        out['after']=direct.listen(LEFT,10,ReportDataStructure)
        stable(out['before']+out['after'])
        out['diagnostic_complete']=True
    except Exception as exc:
        out['error']=f'{type(exc).__name__}: {exc}'
    out['finished_at']=now()
    return out

def launch():
    devices=STATION/'environment/robot-station.json'
    root=(HERE.parent/'runs').resolve(strict=True)
    name='left-review-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+str(os.getpid())
    target=root/name
    spec=dict(phase='infrastructure',question='Can the left Lite 6 report servo status and solve its present pose?',
              identity=dict(workflow='left-readback',motion_sent=False),task_revision=1,
              cwd=str(STATION.parent),wall_timeout_s=50,
              argv=[sys.executable,'-I','-B',str(HERE),'--read',str(devices)],
              files=[dict(path=str(p),role=r) for p,r in [(HERE,'code'),(Path(direct.__file__),'code'),(Path(probe.__file__),'code'),(devices,'devices')]],
              expected_outputs=[dict(path='left.json',format='json',required_keys=['queries','diagnostic_complete'],
                                     required_values=dict(motion_sent=False,settings_changed=False,
                                                          deployment_approved=False,execution_tested=False))])
    print('左臂只读诊断，不复位、不使能、不改变设置、不移动。',flush=True)
    receipt=run_experiment(spec,target)
    print('记录目录',target)
    if receipt['status']!='completed':
        print('采集未完成，请查看运行日志。')
        return 1
    x=read_json(target/'left.json')
    if not x['diagnostic_complete']:
        print('本次检查未完成。',x.get('error'))
        return 1
    print('左臂状态',x['state'],x['controller_status'])
    if x['state']==5:
        print('控制器报告设置变更后未就绪。状态 5 本身不能指出具体改动。')
    r=x['before'][0]
    print('负载 kg',r['tcp_payload_kg'],'碰撞灵敏度',r['collision_sensitivity'],'自碰撞检测',r['self_collision_detection'])
    print('五组角度读数的最大差值（度）',[round(d,6) for d in x['max_readback_delta_deg']])
    pose=x['current_pose_math']
    print('当前位置逆解回算差值',pose['inverse_roundtrip'])
    print('当前位置关节限位标志',pose['joint_limit_reported'],'TCP 限位标志',pose['tcp_limit_reported'])
    for label, case in x['endpoint_math']['cases'].items():
        print('仅试算',label,'最大单轴角差（度）',round(case['max_ik_delta_deg'],6),
              '关节限位',case['joint_limit'],'TCP 限位',case['tcp_limit'],'回算差值',case['round_trip'])
    print('以上为静态测量与计算，未验证动态性能、夹具配置或运动安全。')
    return 0

if __name__=='__main__':
    if len(sys.argv)==1:
        raise SystemExit(launch())
    if len(sys.argv)!=3 or sys.argv[1]!='--read':
        raise SystemExit(2)
    output=Path(os.environ['H4D_RUN_DIR'])
    os.environ['HOME']=str(output)
    atomic_json(output/'left.json',collect(sys.argv[2]))
