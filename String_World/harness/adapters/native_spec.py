"""Generate a relocatable infrastructure-only MuJoCo fixture specification."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    out = Path(args.out).resolve()
    if out == ROOT or ROOT in out.parents or out.exists():
        parser.error('Choose a new output file outside the framework')
    spec = {'question': 'Does the native observer preserve state and report fixture loads?',
            'phase': 'infrastructure', 'task_revision': 1,
            'identity': {'kind': 'synthetic_fixture', 'real_object_measurement': False},
            'argv': [sys.executable, '-B', str(HERE / 'native_probe.py')], 'cwd': str(ROOT),
            'files': [{'path': str((HERE / p).resolve())} for p in ['native_probe.py', 'native_box.xml',
                'mujoco_observer.py', '../measurements/loads.py', '../measurements/response.py']],
            'progress_file': 'progress.json', 'min_progress_step': 350, 'wall_timeout_s': 60,
            'stall_timeout_s': 15,
            'expected_outputs': [{'path': 'result.json', 'format': 'json', 'required_values': {'status': 'PASS'}}]}
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open('x') as f:
        json.dump(spec, f, indent=2)
    print(out)


if __name__ == '__main__':
    main()
