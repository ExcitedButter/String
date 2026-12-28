"""Replay saved reception times on the offline left J6 model. Never opens a device."""
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here))
import offset_review as off
import policy


class WristOnly(policy.SimPolicy):
    """Use only the two virtual wrist targets, with the Studio test amplitude."""
    def __init__(self, model, q0, project):
        super().__init__(model, q0, project)
        wrist = self.q0.copy()
        wrist[5] += 0.1 * policy.DEG
        self.goals = [('wrist', project(model, wrist)), ('return_wrist', project(model, self.q0))]


def run(path):
    t = off.read(path)
    off.check(t['ip'] == '192.0.2.13' and t['complete'] is True and
              all(t[k] is False for k in ('hardware_commands','settings_changed','motion_sent')),
              'Need a complete, passive left trace')
    r = t['before'][0]
    full = t['before'] + t['after']
    off.check(len(t['before']) >= 3 and len(t['after']) >= 3 and not t['rich_fields_changed'] and
              all(not policy.watch(f)['issues'] for f in full), 'Inconsistent controller observations')
    off.check(all(all(f[k] == r[k] for k in ('joints_rad','mode','state','cmd_num'))
                  for f in t['frames'] + full), 'Need a stationary trace')
    root = off.W / 'calibration/inputs'
    profile = off.read(root / 'left_studio_profile.json')
    meta = off.read(root / 'arm_models/arm_capture.json')['arms']['left']
    off.check(meta['status']=='received' and meta['file']=='lite6_kinematics_left.yaml' and
              all(meta['before'][k] == r[k] for k in ('firmware','world_offset_mm_rad')) and
              np.allclose(profile['tcp_mm_rad'], r['tcp_offset_mm_rad'], rtol=0, atol=1e-5) and
              np.allclose(profile['load_kg_and_center_mm'], [r['tcp_payload_kg'], *r['tcp_center_of_mass_raw']],rtol=0,atol=1e-5),
              'Model or profile mismatch')
    chain = off.arm_model.origins(root/'arm_models'/meta['file'],meta['sha256'])
    model = (chain, off.transform(r['world_offset_mm_rad']), off.transform(r['tcp_offset_mm_rad']))
    q = np.array(r['joints_rad'])
    stamps = np.asarray([f['received_ns'] for f in t['frames']],dtype=np.int64)
    off.check(len(stamps)>1 and (np.diff(stamps)>=0).all(), 'Invalid ordering')
    stamps = np.unique(stamps)
    gaps = np.diff(stamps)/1e6
    off.check(len(gaps)>0, 'Need at least two arrivals')
    with patch.object(policy, 'SimPolicy', WristOnly):
        ref = policy.simulate(model,q,off.tool)
        ref.pop('history')
        off.check(ref['complete'] and len(ref['transitions'])==2 and ref['final_max_joint_error_deg'] < .003,
                  'Ideal model did not complete')
        trials = []
        for i, stamp in enumerate(stamps[:-1]):
            times = (stamps[i:]-stamp)/1e9
            if times[-1] < ref['end_sim_s']:
                break
            v = policy.simulate(model,q,off.tool,'recorded_gaps',times)
            if v['end_sim_s'] > times[-1]:
                continue  # exclude trials truncated by the end of the recording
            trials.append(dict(start_batch=i+1, end_sim_s=v['end_sim_s'], complete=v['complete'],
                               stop_reason=v['stop_reason'], phases_completed=len(v['transitions'])))
    off.check(bool(trials), 'Insufficient timing coverage')
    return dict(source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                synthetic_goal='J6 +0.1 deg and return. Simulated feedback only. No actuator or contact model.',
                reception_model='Age since latest batch at Mac, ignoring source latency. Overlapping starts from one recording.',
                period_ms=policy.DT*1000,local_stale_ms=policy.STALE*1000,ideal=ref,
                gap_max_ms=float(max(gaps)),gap_p95_ms=float(np.percentile(gaps,95)),
                gaps_gt_100_ms=int(sum(gaps>100)),frames=len(t['frames']),batches=len(stamps),
                tested_starts=len(trials),complete_count=sum(x['complete'] for x in trials),
                stale_count=sum(x['stop_reason']=='stale' for x in trials), trials=trials,
                motion_sent=False, deployment_approved=False)


if __name__ == '__main__':
    print(json.dumps(run(Path(sys.argv[1])), indent=2, allow_nan=False))
