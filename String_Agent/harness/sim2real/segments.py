"""Offline extraction of independent, small W2 flange displacements for solver diagnostics."""
import hashlib
import os
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation, RotationSpline
from scipy.interpolate import CubicSpline

from ..io import atomic_json, file_record, read_json
from . import HARP, PLANE, ROOT, inputs
from .sources import load, strict_time

TASKS = ROOT / 'tasks/daily_life'
SIDES = ('left', 'right')
LOCAL = ('cards/data/cards_scene.npz', 'bread/data/v6/poses.npz', 'robotfit/bread_links_order.npz',
         'harp/data/harp_scene.npz', 'snow/NOTES_v7.md')


def pair(names, transforms):
    ids = list(names)
    if len(ids) != len(set(ids)):
        raise ValueError('Ambiguous flange names')
    return transforms[:, [ids.index(s + '_hand_flange') for s in SIDES]]


def excerpts(task, time, poses, intervals, source):
    """One bounded rigid delta per side and phase, no absolute robot target."""
    time = strict_time(time)
    if poses.shape != (len(time), 2, 4, 4) or not np.isfinite(poses).all():
        raise ValueError('Invalid flange samples')
    rot = poses[..., :3, :3]
    if (not np.allclose(poses[..., 3, :], [0, 0, 0, 1], rtol=0, atol=1e-6)
            or np.max(abs(rot.swapaxes(-1, -2) @ rot - np.eye(3))) > 2e-5
            or np.min(np.linalg.det(rot)) < .99998):
        raise ValueError('Nonrigid sample')
    out = []
    for number, (name, a, b) in enumerate(intervals):
        a, b = int(a), int(b)
        item = dict(task=task, id=f'{task}-{number:03d}', phase=str(name), source=source)
        out.append(item)
        if a == b == -1 and name == 'release':
            item.update(event_s=1.05, kind='instant')
            continue
        if not 0 <= a <= b < len(time):
            raise ValueError('Invalid interval')
        item.update(first=a, last=b, first_s=float(time[a]), last_s=float(time[b]),
                    kind='window', arms={})
        for j, side in enumerate(SIDES):
            m = poses[a:b+1, j].astype(float)
            R = Rotation.from_matrix(m[:, :3, :3])
            displacement = (m[:, :3, 3] - m[0, :3, 3])*1000
            angle = (R[0].inv()*R).magnitude()
            active = np.flatnonzero((np.linalg.norm(displacement, axis=1) > .05) |
                                    (np.rad2deg(angle) > .02))
            if not len(active):
                item['arms'][side] = dict(kind='hold_or_below_resolution')
                continue
            # Select the very first measurable change. Never join adjacent
            # phases, assume a path through gaps or accumulate deltas.
            k = int(active[0])
            delta = R[0].inv().apply(displacement[k])
            dr = (R[0].inv()*R[k]).as_rotvec()
            mm, deg = float(np.linalg.norm(delta)), float(np.rad2deg(angle[k]))
            scale = min(1., .5/max(1e-12, mm), .2/max(1e-12, deg))
            item['arms'][side] = dict(kind='calculation', end=a+k, end_s=float(time[a+k]),
                gap_s=float(time[a+k]-time[a]), source_mm=mm, source_deg=deg,
                factor=scale, local_mm=(delta*scale).tolist(), local_rotvec_rad=(dr*scale).tolist())
    return out


def water(path):
    from tasks.daily_life.water_pour.trajectory import TICKS, clock, instants
    files = read_json(TASKS/'cell_culture/replay/files.json')['files']
    for name in ('scene.json', 'scene.npz'):
        entry, = [x for x in files if x['path'] == 'native_sources/'+name]
        if file_record(path/name)['sha256'] != entry['sha256']:
            raise ValueError('Unexpected water recording')
    parts = read_json(path/'scene.json')['parts']
    ids = []
    for s in SIDES:
        i, = [k for k, part in enumerate(parts) if part['mesh_name'] == s+'_flange']
        ids.append(i)
    with np.load(path/'scene.npz', allow_pickle=False) as src:
        t = strict_time(src['time_s'])
        poses = src['poses'][:, ids].astype(float)
    at = instants(t, TICKS)
    fitted = np.broadcast_to(np.eye(4), (len(at), 2, 4, 4)).copy()
    fitted[:, :, :3, 3] = CubicSpline(t, poses[:, :, :3, 3], extrapolate=False)(at)
    for i in range(2):
        fitted[:, i, :3, :3] = RotationSpline(t, Rotation.from_matrix(poses[:, i, :3, :3]))(at).as_matrix()
    indices = np.unique(clock()[2])
    if not np.all(np.diff(indices) == 1):
        raise ValueError('Edited liquid clock has a gap')
    return excerpts('water_pour', at, fitted, [('pour', indices[0], indices[-1])],
                    'Native flange mesh poses at W2 integration times. One take, no repeated cut.')


def collect(cfg):
    world = Path(cfg['world'])
    rows = []
    for task in ('harp', 'paper_plane', 'snowball'):
        _, tracks = load(Path(cfg[task]), task, None)
        if task == 'harp':
            with np.load(HARP, allow_pickle=False) as f:
                intervals = list(zip(f['phase_names'], f['phase_start'], f['phase_end'], strict=True))
                if not np.array_equal(f['phase_start'][1:], f['phase_end'][:-1]):
                    raise ValueError('Harp phase boundary mismatch')
            source = 'Full bound rig. Shared phase endpoints on the original 50 Hz clock.'
        elif task == 'paper_plane':
            with np.load(PLANE[0], allow_pickle=False) as f:
                intervals = list(zip(f['phase_names'], f['phase_first_frame'], f['phase_last_frame'], strict=True))
                if not np.isclose(f['t_release'], 1.05):
                    raise ValueError('Release time mismatch')
            source = 'Right throw and static left dryer. Release is an event without a joint sample.'
        else:
            intervals = [('close', 0, 86), ('separate', 87, 90), ('knead', 90, 340)]
            source = 'W2 fitted links. Look 7 display annotations clipped to the 341 available frames.'
        rows.extend(excerpts(task, tracks['time_s'], pair(tracks['link_names'], tracks['world_from_link']),
                             intervals, source))
    with np.load(world/LOCAL[0], allow_pickle=False) as f:
        t = f['time'].astype(float)
        if not np.allclose(t, np.arange(11, 3622, 10)*.002, rtol=0, atol=1e-6):
            raise ValueError('Unexpected G2 clock')
        a = int(np.searchsorted(t, .5))
        b = int(np.searchsorted(t, .5 + 191/60, side='right')-1)
        rows.extend(excerpts('shuffle', t, pair(f['link_name'], f['link_M']), [('shuffle', a, b)],
                             'Local G2 fitted links in the first camera pass. Repeated close-up omitted.'))
    with np.load(world/LOCAL[1], allow_pickle=False) as f, np.load(world/LOCAL[2], allow_pickle=False) as rig, \
            np.load(world/LOCAL[3], allow_pickle=False) as template:
        spec = read_json(TASKS/'bread/knife.json')
        t = f['T'].astype('<f8')
        if (hashlib.sha256(t.tobytes()).hexdigest() != spec['time_s_sha256']
                or not np.array_equal(f['sel'], spec['key_indices'])
                or not np.array_equal(rig['link_name'], template['link_name'])):
            raise ValueError('Unexpected bread sample selection or mesh order')
        a = int(np.searchsorted(t, 145.))
        b = int(np.searchsorted(t, max(145+.12*spec['material_hold'], 157+.12*max(spec['field_map'])), side='right')-1)
        rows.extend(excerpts('bread', t, pair(rig['link_name'], f['link_M']), [('knife_pass', a, b)],
                             'Local v6 hand transforms on the verified cut clock. No blade target.'))
    if 'water' in cfg:
        rows.extend(water(Path(cfg['water'])))
    return dict(segments=rows, hardware_commands=False, deployment_approved=False, units='mm, rad, seconds',
                scope='Independent local geometric perturbations. No tool, load, station or collision registration.')


def submit(path, folder):
    from ..runner import run_experiment
    directory = folder.resolve()
    if directory.exists() or directory.is_relative_to(ROOT):
        raise ValueError('Choose a new directory outside the repository')
    cfg = read_json(path)
    paths = [path, *(Path(cfg['world'])/p for p in LOCAL), TASKS/'bread/knife.json']
    for name in ('harp', 'snowball', 'paper_plane'):
        task, files = inputs(Path(cfg[name]))
        if name != task:
            raise ValueError('Task mismatch')
        paths.extend(files)
    code = list(Path(__file__).parent.glob('*.py'))
    if 'water' in cfg:
        paths.extend([Path(cfg['water'])/'scene.json', Path(cfg['water'])/'scene.npz',
                      TASKS/'cell_culture/replay/files.json', TASKS/'cell_culture/pour/out/run/run.json'])
        code.extend(TASKS/p for p in ('water_pour/measure.py', 'water_pour/trajectory.py',
                                      'cell_culture/pour/containment.py', 'cell_culture/pour/sampling.py'))
    spec = dict(phase='infrastructure', task_revision=1, question='How does each W2 flange segment begin?',
                identity=dict(workflow='sim2real-segments', hardware_commands=False), cwd=str(ROOT/'String_Agent'),
                argv=[sys.executable, '-B', '-m', 'harness.sim2real.segments', str(path)], wall_timeout_s=120,
                files=[dict(path=str(p.resolve()), role='input') for p in dict.fromkeys(paths)] +
                      [dict(path=str(p.resolve()), role='code') for p in code],
                expected_outputs=[dict(path='segments.json', format='json', required_keys=['segments'],
                                       required_values=dict(hardware_commands=False, deployment_approved=False))])
    result = run_experiment(spec, directory)
    print(result['status'], directory)
    if result['status'] != 'completed':
        print(result['errors'], (directory/'stderr.log').read_text()[-1100:])
        raise SystemExit(1)


if __name__ == '__main__':
    if len(sys.argv) == 3:
        submit(Path(sys.argv[1]).resolve(strict=True), Path(sys.argv[2]))
    elif len(sys.argv) == 2 and 'H4D_RUN_DIR' in os.environ:
        atomic_json(Path(os.environ['H4D_RUN_DIR'])/'segments.json', collect(read_json(Path(sys.argv[1]))))
    else:
        raise SystemExit('Usage: python -m harness.sim2real.segments INPUTS.json NEW_DIRECTORY')
