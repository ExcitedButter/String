"""Validate reusable sources; all receipts and temporary outputs stay external."""
import argparse
import importlib
import io
import os
from pathlib import Path
import re
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parent)]
from harness.io import atomic_json, file_record


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    out = Path(args.out).resolve()
    if out == ROOT or ROOT in out.parents:
        parser.error('Validation outputs must be outside the reusable framework')
    if out.exists():
        parser.error('Use a new validation output directory')
    out.mkdir(parents=True)
    os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
    os.environ['PYTHONPATH'] = os.pathsep.join([str(ROOT), str(ROOT.parent), os.environ.get('PYTHONPATH', '')])
    with tempfile.TemporaryDirectory(dir=out, prefix='fixtures_') as tmp:
        tempfile.tempdir = tmp
        os.environ['TMPDIR'] = tmp
        stream = io.StringIO()
        suite = unittest.TestLoader().discover(str(ROOT / 'harness/tests'))
        # Include original integration tests after the solver ownership split.
        for component in ('adapters', 'measurements', 'self_evolution'):
            tests = ROOT.parent / 'String_World/harness' / component
            suite.addTests(unittest.TestLoader().discover(str(tests)))
        result = unittest.TextTestRunner(stream=stream, verbosity=2).run(suite)
        (out / 'tests.txt').write_text(stream.getvalue())
    problems = []
    import yaml
    for path in sorted((ROOT / '.agents/skills').glob('*/SKILL.md')):
        content = path.read_text()
        front = re.match(r'^---\n(.*?)\n---', content, re.S)
        data = yaml.safe_load(front.group(1)) if front else {}
        if data.get('name') != path.parent.name or not data.get('description'):
            problems.append('Invalid skill frontmatter: ' + str(path.relative_to(ROOT)))
    toml = importlib.import_module('tomllib' if sys.version_info >= (3, 11) else 'tomli')
    for path in (ROOT / '.codex/agents').glob('*.toml'):
        data = toml.loads(path.read_text())
        if not all(data.get(key) for key in ('name', 'description', 'developer_instructions')):
            problems.append('Invalid role: ' + str(path.relative_to(ROOT)))
    for path in ROOT.rglob('*.md'):
        for target in re.findall(r'\]\(([^)]+)\)', path.read_text()):
            if '://' not in target and not target.startswith('#'):
                if not (path.parent / target.split('#')[0]).exists():
                    problems.append('Missing link: ' + str(path.relative_to(ROOT)) + ' -> ' + target)
    # This checks packaging cleanliness, not semantic absence of all possible leakage.
    banned_dirs = {'runs', 'workspaces', 'research', 'evidence', 'previews', '__pycache__'}
    banned_suffixes = {'.pyc', '.mp4', '.avi', '.npy', '.npz', '.pt', '.pth', '.log'}
    for path in ROOT.rglob('*'):
        if path.is_symlink() or (path.is_dir() and path.name in banned_dirs) or path.suffix in banned_suffixes:
            problems.append('Non-source artifact in clean package: ' + str(path.relative_to(ROOT)))
        if path.name in {'state.json', 'physics_usage.json', 'run.json'}:
            problems.append('Runtime state in clean package: ' + str(path.relative_to(ROOT)))
    versions = {}
    for name in ('numpy', 'mujoco'):
        try:
            versions[name] = importlib.import_module(name).__version__
        except ImportError:
            versions[name] = None
    receipt = {'status': 'PASS' if result.wasSuccessful() and not result.skipped and not problems else 'FAIL',
               'tests_run': result.testsRun, 'failures': len(result.failures), 'errors': len(result.errors),
               'skipped': len(result.skipped), 'package_problems': problems, 'versions': versions,
               'scope': 'Synthetic mechanics/control-flow and source packaging; no real-object success claim',
               'source_manifest': [file_record(p) for p in sorted(ROOT.rglob('*')) if p.is_file()]}
    atomic_json(out / 'validation.json', receipt)
    print({k: v for k, v in receipt.items() if k != 'source_manifest'})
    if receipt['status'] != 'PASS':
        print(stream.getvalue())
    return 0 if receipt['status'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
