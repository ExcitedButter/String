"""Read-only solver queries for scaled, independent W2 phase openings. No actuator APIs."""
from concurrent.futures import ThreadPoolExecutor
from importlib.metadata import version
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from ..io import atomic_json, file_record, now, read_json
from . import ROOT, direct


def validate(data):
    if data.get("deployment_approved") is not False or data.get("hardware_commands") is not False:
        raise ValueError("Require an offline segments report")
    ids = set()
    if not 1 <= len(data['segments']) <= 200:
        raise ValueError("Unexpected number of segments")
    for row in data['segments']:
        if row['id'] in ids:
            raise ValueError("Repeated segment")
        ids.add(row['id'])
        if row['kind'] == 'instant':
            continue
        if row['kind'] != 'window' or set(row['arms']) != set(direct.SIDES):
            raise ValueError('Missing arm data')
        for item in row['arms'].values():
            if item['kind'] == 'hold_or_below_resolution':
                continue
            if item['kind'] != 'calculation':
                raise ValueError('Unexpected action type')
            for k, limit in [('local_mm', .5), ('local_rotvec_rad', math.radians(.2))]:
                x = np.asarray(item[k], float)
                if x.shape != (3,) or not np.isfinite(x).all() or np.linalg.norm(x) > limit + 1.e-10:
                    raise ValueError('Unexpected or nonfinite displacement')


def solve(cmd, side, segments, before, result):
    def get(method, count, *args):
        r = method(*args)
        if len(r) != count+1 or r[0] != 0 or not all(math.isfinite(x) for x in r):
            raise ValueError(f'{method.__name__}: {r}')
        return list(r[1:])

    def status():
        state, = get(cmd.get_state, 1)
        err = get(cmd.get_err_code, 2)
        queue, = get(cmd.get_cmdnum, 1)
        if state != before['state'] or any(err) or queue:
            raise ValueError(f'State changed or fault: {state}, {err}, queue {queue}')
        q = get(cmd.get_joint_states, 7, 1)[:6]
        if np.max(np.abs(np.array(q) - before['joints_rad'])) > math.radians(.1):
            raise ValueError('Arm position changed during calculation')
        return q

    q0 = status()
    pose = get(cmd.get_fk, 6, q0 + [0.])
    origin = np.array(pose[:3])
    rot = Rotation.from_euler('xyz', pose[3:])
    result.update(anchor_rad=q0, fk_anchor_mm_rad=pose)
    n = 0
    for row in segments:
        if row['kind'] == 'instant':
            continue
        item = row['arms'][side]
        if item['kind'] != 'calculation':
            continue
        if n and n % 10 == 0:
            status()
        pos = origin + rot.apply(item['local_mm'])
        r = rot * Rotation.from_rotvec(item['local_rotvec_rad'])
        target = pos.tolist() + r.as_euler('xyz').tolist()
        q = get(cmd.get_ik, 7, target)[:6]
        solved = get(cmd.get_fk, 6, q + [0.])
        jl, = get(cmd.is_joint_limit, 1, q + [0.])
        tl, = get(cmd.is_tcp_limit, 1, target)
        if jl not in (0, 1) or tl not in (0, 1):
            raise ValueError('Bad limit response')
        d = float(np.max(np.abs(np.rad2deg(np.array(q) - q0))))
        mm = math.dist(pos, solved[:3])
        deg = math.degrees((r.inv()*Rotation.from_euler('xyz', solved[3:])).magnitude())
        result['results'][row['id']] = dict(joint_limit=bool(jl), tcp_limit=bool(tl),
            max_joint_delta_deg=d, fk_error_mm=mm, fk_error_deg=deg,
            within_diagnostic_bounds=not jl and not tl and d<=2 and mm<=.01 and deg<=.01)
        n += 1
        time.sleep(.04)
    status()


def query(side, device, segments):
    from xarm.core.comm import SocketPort
    from xarm.core.config.x_config import XCONF
    from xarm.core.wrapper import UxbusCmdTcp
    from xarm.x3.report import ReportDataStructure
    record = dict(started_at=now(), ip=device['ip'], results={}, complete=False)
    try:
        samples = direct.listen(device, 8, ReportDataStructure)
        base = record['before'] = samples[-1]
        # A controller in state 5 can be queried for mathematics only. Keep
        # the actual state visible. No transition to standby is performed.
        if any(s['state'] not in (2, 5) or s['state'] != base['state'] or s['mode'] != 0 or
               s['error_code'] or s['warn_code'] or s['cmd_num'] or s['motor_enable_mask'] != 63
               for s in samples):
            raise ValueError('Unexpected arm status before queries')
        port = SocketPort(device['ip'], XCONF.SocketConf.TCP_CONTROL_PORT, heartbeat=False, forbid_uds=True)
        try:
            if not port.connected:
                raise ConnectionError('SDK unavailable')
            solve(UxbusCmdTcp(port), side, segments, base, record)
        finally:
            port.close()
        tail = direct.listen(device, 8, ReportDataStructure)
        record['after'] = tail[-1]
        keys = ('state','mode','cmd_num','error_code','warn_code','motor_enable_mask',
                'self_collision_detection','collision_sensitivity','tcp_offset_mm_rad','world_offset_mm_rad')
        if any(s[k]!=base[k] for s in samples+tail for k in keys):
            raise ValueError('Controller report changed during diagnostics')
        record['spread_deg'] = max(math.degrees(max(x)-min(x)) for x in zip(*(s['joints_rad'] for s in samples+tail)))
        if record['spread_deg'] > .1:
            raise ValueError('Sample windows disagree')
        record['complete'] = True
    except Exception as exc:
        record['error'] = f'{type(exc).__name__}: {exc}'
    record['finished_at'] = now()
    return record


def run(devices, source):
    inventory, data = read_json(devices), read_json(source)
    direct.validate(inventory)
    validate(data)
    if version('xarm-python-sdk') != '1.18.18':
        raise ValueError('Use xarm-python-sdk 1.18.18')
    start = now()
    with ThreadPoolExecutor(2) as executor:
        jobs = {s:executor.submit(query, s, inventory[s], data['segments']) for s in direct.SIDES}
        arms = {s:f.result() for s,f in jobs.items()}
    return dict(arms=arms, started_at=start, finished_at=now(), motion_sent=False, deployment_approved=False,
                source_sha256=file_record(source)['sha256'], complete=all(r['complete'] for r in arms.values()),
                scope='Scaled local IK diagnostics. No motion, collision simulation or verified tool mapping.')


def submit(devices, source, folder):
    from ..runner import run_experiment
    if folder.exists() or folder.is_relative_to(ROOT):
        raise ValueError('Use a new external output folder')
    direct.validate(read_json(devices))
    validate(read_json(source))
    here = Path(__file__).resolve()
    spec = dict(phase='infrastructure', task_revision=1, question='Can both controllers solve the local deltas?',
                identity=dict(workflow='sim2real-segment-queries', motion_sent=False), cwd=str(ROOT/'String_Agent'),
                argv=[sys.executable, '-B', '-m', 'harness.sim2real.solve_segments', str(devices), str(source)],
                wall_timeout_s=180, files=[dict(path=str(p), role='input') for p in (devices,source)] +
                [dict(path=str(p),role='code') for p in (here,here.with_name('direct.py'))],
                expected_outputs=[dict(path='solves.json',format='json',required_keys=['arms'],
                                       required_values=dict(motion_sent=False,deployment_approved=False,complete=True))])
    receipt = run_experiment(spec, folder)
    print(receipt['status'], folder)
    if (folder/'solves.json').exists():
        for s,a in read_json(folder/'solves.json')['arms'].items():
            print(s, len(a['results']), a.get('error',''))
    if receipt['status'] != 'completed':
        print(receipt['errors'], (folder/'stderr.log').read_text()[-500:])
        raise SystemExit(1)


if __name__ == '__main__':
    if len(sys.argv) == 4:
        submit(*(Path(s).resolve() for s in sys.argv[1:]))
    elif len(sys.argv) == 3 and 'H4D_RUN_DIR' in os.environ:
        root = Path(os.environ['H4D_RUN_DIR'])
        os.environ['HOME'] = str(root)
        atomic_json(root/'solves.json', run(Path(sys.argv[1]),Path(sys.argv[2])))
    else:
        raise SystemExit('Usage: python -m harness.sim2real.solve_segments DEVICES SEGMENTS NEW_DIRECTORY')
