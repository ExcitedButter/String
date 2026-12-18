"""Regression checks for task/solver ownership and the imported branch migration."""
import ast
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
AREAS = (
    'Objects/audio_signal', 'Objects/bimanual', 'Objects/tactile',
    'String_World/Audio', 'String_World/Tactile',
    'String_World/FEM/extensions', 'Rendering/bimanual',
    'String_World/Robotics', 'Rendering/robot_viewer', 'Objects/robot_arm_lab',
    'Objects/humanoid', 'Objects/humanoid_shot', 'String_Agent/h4d/humanoid',
    'String_World/MPM/extensions', 'Rendering/pipette_pour', 'Objects/pipette/pour',
)


def git(*args):
    return subprocess.check_output(['git', '-C', str(ROOT), *args], text=True)


class RepositoryLayoutTests(unittest.TestCase):
    def test_only_four_code_roots_and_canonical_tasks(self):
        roots = {p.name for p in ROOT.iterdir() if p.is_dir() and not p.name.startswith('.')}
        self.assertEqual(roots, {'Objects', 'String_World', 'Rendering', 'String_Agent'})
        for name in AREAS:
            self.assertTrue((ROOT / name).is_dir(), name)
        for name in ['audio_signal', 'Bimanual_Tasks', 'tactile', 'tactile_mujoco']:
            self.assertFalse((ROOT / name).exists(), name)

    def test_migrated_scripts_parse_and_solver_import_targets_exist(self):
        for area in AREAS:
            for path in (ROOT / area).rglob('*.py'):
                tree = ast.parse(path.read_text(), filename=str(path))
                for node in ast.walk(tree):
                    if isinstance(node, ast.ImportFrom) and node.module and node.module.startswith('String_World'):
                        target = ROOT.joinpath(*node.module.split('.'))
                        self.assertTrue(target.is_dir() or target.with_suffix('.py').is_file(), (path, node.module))
                        if target.is_dir():
                            for alias in node.names:
                                child = target / alias.name
                                self.assertTrue(child.is_dir() or child.with_suffix('.py').is_file(), (path, alias.name))
                self.assertNotIn('/home/ubuntu/', path.read_text(), str(path))
            for path in (ROOT / area).rglob('*.sh'):
                result = subprocess.run(['bash', '-n', str(path)], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, (path, result.stderr))
                self.assertNotIn('/home/ubuntu/', path.read_text(), str(path))

    def test_local_markdown_links(self):
        docs = [ROOT / name for name in ('README.md', 'GUIDE.md', 'REPRODUCIBILITY.md', 'AGENTS.md',
                                            'Objects/README.md', 'String_World/ARCHITECTURE.md',
                                            'Rendering/README.md', 'Rendering/replay/README.md')]
        for area in AREAS:
            docs.extend((ROOT/area).rglob('*.md'))
        for path in docs:
            for target in re.findall(r'\]\(([^)]+)\)', path.read_text()):
                if '://' not in target and not target.startswith('#'):
                    self.assertTrue((path.parent / target.split('#')[0]).exists(), (path, target))

    def test_portable_python_and_shell_paths_from_another_cwd(self):
        spec = importlib.util.spec_from_file_location('layout_paths', ROOT/'String_World/paths.py')
        paths = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(paths)
        values = {'mass': 0.12, 'gravity': [0, 0, -9.81], 'file': '../../Objects/audio_signal/configs/av_pluck_A1.json'}
        resolved = paths.resolve_paths(values)
        self.assertEqual(resolved['mass'], values['mass'])
        self.assertEqual(resolved['gravity'], values['gravity'])
        self.assertTrue(Path(resolved['file']).is_file())
        self.assertFalse(Path(paths.task_output(Path(paths.AUDIO)/'shakebox', create=False)).is_relative_to(ROOT))
        env = dict(os.environ, SW_OUT='/tmp/string world output override', STRING_WORLD_FEM='/tmp/custom FEM build', SW_PY='/tmp/custom Python/bin/python')
        env.pop('SW_CS_RUN', None)
        command = 'source "$1"; printf "%s\\n" "$SW_REPO" "$SW_BT" "$SW_RENDERING" "$SW_OUT" "$SW_FEM" "$SW_CS_RUN" "$SW_PY"'
        output = subprocess.check_output(['bash', '-c', command, 'paths', str(ROOT/'Objects/bimanual/common/env.sh')], cwd='/tmp', env=env, text=True).splitlines()
        self.assertEqual(output, [str(ROOT), str(ROOT/'Objects/bimanual'), str(ROOT/'Rendering/bimanual'), env['SW_OUT'], env['STRING_WORLD_FEM'], env['STRING_WORLD_FEM']+'/build/release/cs_run', env['SW_PY']])
        with patch.dict(os.environ, env, clear=True):
            spec = importlib.util.spec_from_file_location('bimanual_paths', ROOT/'Objects/bimanual/common/swpaths.py')
            bimanual_paths = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(bimanual_paths)
            self.assertEqual(bimanual_paths.FEM, env['STRING_WORLD_FEM'])
            self.assertEqual(bimanual_paths.CS_RUN, env['STRING_WORLD_FEM']+'/build/release/cs_run')
            self.assertEqual(bimanual_paths.PY, env['SW_PY'])

    def test_imported_binary_and_result_artifacts_unchanged(self):
        migration = json.loads((ROOT/'Objects/layout-migration.json').read_text())
        sources = migration['source_branches']
        base_files = set(git('ls-tree', '-r', '--name-only', sources['main']).splitlines())
        expected = {}
        binary = {'.npy', '.npz', '.mp4', '.webm', '.png', '.jpg', '.wav', '.obj', '.mesh', '.stl', '.bgeo', '.bin'}
        for branch, sha in sources.items():
            if branch == 'main':
                continue
            for row in git('ls-tree', '-r', sha).splitlines():
                meta, old = row.split('\t', 1)
                if old in base_files:
                    continue
                artifact = any(part.startswith('out') for part in Path(old).parts)
                artifact |= Path(old).name in {'LICENSE', 'NOTICE'} or 'solver_patches' in Path(old).parts
                if Path(old).suffix.lower() not in binary and not artifact:
                    continue
                new = old
                for move in migration['moves']:
                    if new == move['from'] or new.startswith(move['from'] + '/'):
                        new = move['to'] + new[len(move['from']):]
                expected[new] = meta.split()[2]
        self.assertGreater(len(expected), 100)
        for path in expected:
            self.assertTrue((ROOT/path).is_file(), path)
        result = subprocess.run(['git', '-C', str(ROOT), 'hash-object', '--stdin-paths'], input='\n'.join(expected)+'\n', capture_output=True, text=True, check=True)
        self.assertEqual(result.stdout.splitlines(), list(expected.values()))


if __name__ == '__main__':
    unittest.main()
