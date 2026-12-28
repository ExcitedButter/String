"""One bounded, receive-only left Lite 6 trace. No command channel."""
import argparse
from datetime import datetime
from importlib.metadata import version
import math
import os
from pathlib import Path
import socket
import struct
import sys
import time

HERE = Path(__file__).resolve()
STATION = HERE.parents[1]
sys.path.insert(0, str(STATION.parent))
from harness.io import atomic_json, now, read_json
from harness.runner import run_experiment
from harness.sim2real import direct

LEFT = {'ip': '192.0.2.13', 'mac': '02:00:00:00:00:13'}
PORT, SIZE = 30003, 135  # Verified wire layout for this station's v2.7.1.
FLAGS = dict(hardware_commands=False, motion_sent=False, settings_changed=False,
             execution_tested=False, deployment_approved=False)


def duration(seconds):
    if type(seconds) is not int or not 1 <= seconds <= 120:
        raise ValueError('记录时长须为 1 至 120 的整数秒')
    return seconds


def feed(buffer, frames, batch, stamp):
    # Preserve the order of ALL frames, including a change and return in one read.
    while len(buffer) >= 4:
        if int.from_bytes(buffer[:4], 'big') != SIZE:
            raise ValueError('不支持的 30003 帧长度')
        if len(buffer) < SIZE:
            break
        state, mode = buffer[4] & 15, buffer[4] >> 4
        q = list(struct.unpack_from('<6f', buffer, 7))
        if mode > 11 or state > 9 or not all(map(math.isfinite, q)):
            raise ValueError('无效的 30003 状态或角度')
        frames.append(dict(frame=len(frames)+1, batch=batch, received_ns=stamp, mode=mode,
                           state=state, cmd_num=int.from_bytes(buffer[5:7], 'big'), joints_rad=q))
        del buffer[:SIZE]


def receive(conn, seconds, out):
    """Finish on the first complete batch at or after the requested time."""
    rows, buf = out['frames'], bytearray()
    conn.settimeout(2)
    start = out['start_ns'] = time.monotonic_ns()
    deadline = start + duration(seconds)*10**9
    last = start
    batch = 0
    while True:
        data = conn.recv(16384)
        stamp = time.monotonic_ns()
        if not data:
            raise ConnectionError('左臂反馈流提前中断')
        if stamp - last >= 2_000_000_000:
            raise TimeoutError('连续两秒没有收到完整反馈')
        batch += 1
        buf.extend(data)
        count = len(rows)
        feed(buf, rows, batch, stamp)
        if len(rows) > 500*(seconds+2):
            raise ValueError('超出本机记录容量')
        if len(rows) > count:
            last = stamp
            if stamp >= deadline:
                if rows[0]['batch'] == batch:
                    raise ValueError('只有一个完整收包批次')
                out.update(receives=batch, tail_fragment_bytes=len(buf),
                           elapsed_s=(stamp-start)/1e9, fast_finished_at=now())
                return


def summarize(rows):
    def status(r):
        return {key:r[key] for key in ('mode','state','cmd_num')}
    events, stamps = [], [rows[0]['received_ns']]
    changed = 0
    travel = [0.]*6
    for a, b in zip(rows, rows[1:]):
        if b['batch'] != a['batch']:
            stamps.append(b['received_ns'])
        if status(a) != status(b):
            events.append(dict(frame=b['frame'],batch=b['batch'],received_ns=b['received_ns'],
                               before=status(a),after=status(b)))
        if a['joints_rad'] != b['joints_rad']:
            changed += 1
            for j,(x,y) in enumerate(zip(a['joints_rad'],b['joints_rad'])):
                travel[j] += abs(math.degrees(y-x))
    net = [math.degrees(b-a) for a,b in zip(rows[0]['joints_rad'],rows[-1]['joints_rad'])]
    spans = [math.degrees(max(v)-min(v)) for v in zip(*(r['joints_rad'] for r in rows))]
    gaps = [(b-a)/1e6 for a,b in zip(stamps,stamps[1:])]
    return dict(frame_count=len(rows), batches_with_frames=len(stamps), gap_max_ms=max(gaps,default=None),
                gaps_over_100ms=sum(g>100 for g in gaps), first=status(rows[0]),last=status(rows[-1]),
                events=events,joint_change_frames=changed,joint_span_deg=spans,
                joint_net_deg=net,joint_travel_deg=travel,
                axes_with_reversal=[i+1 for i,(s,d) in enumerate(zip(travel,net)) if s>abs(d)+1e-10])


def rich():
    from xarm.x3.report import ReportDataStructure
    rows = direct.listen(LEFT, 3, ReportDataStructure)
    if len(rows)!=3 or any(r['firmware']!='v2.7.1' or r['diagnostics']['report_bytes']!=574 for r in rows):
        raise ValueError('左臂固件或详细报告格式与本站不符')
    return rows


def differences(rows):
    keys = ('error_code','warn_code','motor_enable_mask','motor_brake_mask','collision_sensitivity',
            'self_collision_detection','collision_tool_type','tcp_payload_kg','tcp_center_of_mass_raw',
            'tcp_offset_mm_rad','world_offset_mm_rad')
    extra = ('gravity_direction','collision_tool_params','servo_status_codes','is_fence_mode','is_reduced_mode')
    return ([k for k in keys if any(r[k]!=rows[0][k] for r in rows)] +
            [k for k in extra if any(r['diagnostics'][k]!=rows[0]['diagnostics'][k] for r in rows)])


def collect(cfg, seconds, out):
    duration(seconds)
    direct.validate(cfg)
    if cfg['left'] != LEFT or direct.PORT != 30002 or version('xarm-python-sdk')!='1.18.18':
        raise ValueError('左臂设备、报告端口或 SDK 不匹配')
    out['before'] = rich()
    with socket.create_connection((LEFT['ip'],PORT),timeout=4) as conn:
        out['fast_started_at'] = now()
        receive(conn, seconds, out)
    out['summary'] = summarize(out['frames'])
    out['after'] = rich()
    out['rich_fields_changed'] = differences(out['before']+out['after'])
    out['complete'] = True


def worker(seconds):
    root = Path(os.environ['H4D_RUN_DIR'])
    os.environ['HOME'] = str(root)
    out = dict(started_at=now(), ip=LEFT['ip'],port=PORT,requested_s=seconds,complete=False,frames=[],
               clock='Mac monotonic receive ns. Frames completed by the same recv share a batch. No device timestamps.',
               scope='Reported angles only. No sender attribution. Settings observed before and after only.',**FLAGS)
    try:
        collect(read_json(STATION/'environment/robot-station.json'),seconds,out)
    except (Exception, KeyboardInterrupt) as exc:
        out['error'] = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        out['finished_at'] = now()
        atomic_json(root/'trace.json',out,compact=True)


def launch(seconds):
    root = (HERE.parent/'runs').resolve(strict=True)
    target = root/('left-trace-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    spec = dict(phase='infrastructure',question='What changes in the left Lite 6 report stream?',
                task_revision=1,identity=dict(workflow='left-trace',**FLAGS),
                cwd=str(STATION.parent),wall_timeout_s=duration(seconds)+40,
                argv=[sys.executable,'-I','-B',str(HERE),'--worker','--seconds',str(seconds)],
                files=[dict(path=str(p),role='code') for p in (HERE,Path(direct.__file__))]+
                      [dict(path=str(STATION/'environment/robot-station.json'),role='devices')],
                expected_outputs=[dict(path='trace.json',format='json',required_keys=['frames','summary','before','after'],
                                       required_values=dict(complete=True,requested_s=seconds,**FLAGS))])
    print(f'只接收左臂反馈，记录 {seconds} 秒。不会启动或停止机械臂。',flush=True)
    print('记录目录', target, flush=True)
    receipt = run_experiment(spec,target)
    if receipt['status']!='completed':
        print('采集未完成', receipt['status'], '请查看 run.json 和 stderr.log')
        return 1
    record = read_json(target/'trace.json')
    s = record['summary']
    print('完整帧数',s['frame_count'],'首尾状态',s['first'],s['last'],'状态或队列变化次数',len(s['events']))
    print('各轴报告范围（度）',s['joint_span_deg'],'出现往返变化的轴',s['axes_with_reversal'])
    print('批次最长间隔（毫秒）',s['gap_max_ms'],'详细反馈中变化的字段',record['rich_fields_changed'])
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=int,default=30)
    parser.add_argument('--worker',action='store_true',help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 120:
        parser.error('时长须为 1 至 120 秒')
    raise SystemExit(worker(args.seconds) if args.worker else launch(args.seconds))
