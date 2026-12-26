"""Regression checks for task/solver ownership and the imported branch migration."""
import ast
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from .validate_repository import repository_files
else:
    from validate_repository import repository_files

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from String_World.paths import task_group


def task_readmes(tasks):
    for path in tasks.glob('*/*/README.md'):
        if path.parent == tasks / 'daily_life/precise_force_control':
            continue  # Video index linking to existing task owners.
        if path.parent == tasks / 'daily_life/tactile':
            yield from path.parent.glob('*/README.md')
        else:
            yield path


AREAS = (
    'Rendering/CAD', 'Rendering/harness/wet_lab',
    'Rendering/harness/studio', 'tasks', 'String_World/sensors/audio', 'String_World/sensors/tactile',
    'String_World/solvers/FEM/extensions', 'Rendering/harness/bimanual', 'Rendering/harness/audio',
    'String_World/solvers/mujoco', 'Rendering/viewers', 'Rendering/harness/tactile',
    'String_Agent/harness/humanoid', 'String_World/solvers/MPM/extensions', 'Rendering/harness/pipette',
)


def git(*args):
    return subprocess.check_output(['git', '-C', str(ROOT), *args], text=True)


class RepositoryLayoutTests(unittest.TestCase):
    def test_only_four_code_roots_and_canonical_tasks(self):
        roots = {p.name for p in ROOT.iterdir() if p.is_dir() and not p.name.startswith('.')}
        self.assertEqual(roots, {'tasks', 'String_World', 'Rendering', 'String_Agent', 'docs'})
        for name in AREAS:
            self.assertTrue((ROOT / name).is_dir(), name)
        for folder in (ROOT / 'tasks').iterdir():
            if folder.is_dir() and not folder.name.startswith(('.', '__')):
                self.assertNotRegex(folder.name, r'^[Bb]\d+$')
                self.assertTrue((folder / 'README.md').is_file(), folder)
        for name in ['Objects', 'audio_signal', 'Bimanual_Tasks', 'tactile', 'tactile_mujoco']:
            self.assertFalse((ROOT / name).exists(), name)
        for name in ['humanoid', 'humanoid_shot', 'O01_basketball', 'pipette', 'pipette_lab_transfer',
                     'audio_signal', 'bimanual', 'tactile', 'payload_manifests']:
            self.assertFalse((ROOT / 'tasks' / name).exists(), name)
        for name in ['basketball/drills', 'basketball/shot', 'basketball/olympics', 'basketball/audio',
                     'surgery/replay', 'surgery/friction_study',
                     'cell_culture/transfer', 'cell_culture/pour', 'cell_culture/tactile', 'shoelace/tactile']:
            group = task_group(name)
            self.assertTrue((ROOT / 'tasks' / group / name).is_dir(), name)

    def test_readme_world_previews(self):
        text = (ROOT / 'README.md').read_text(encoding='utf-8')
        for name in ('air', 'bread', 'cards', 'harp', 'liquid', 'snow'):
            path = f'docs/media/world/{name}.webp'
            self.assertIn('src="' + path + '"', text)
            with (ROOT / path).open('rb') as stream:
                header = stream.read(12)
            self.assertEqual(header[:4], b'RIFF', path)
            self.assertEqual(header[8:], b'WEBP', path)
            self.assertEqual(int.from_bytes(header[4:8], 'little') + 8,
                             (ROOT / path).stat().st_size, path)

    def test_render_worker_and_viewer_paths(self):
        for entry in ('viewers/studio.js', 'harness/studio/capture.cjs',
                      'harness/studio/blender.py', 'harness/studio/frame_worker.py',
                      'harness/studio/frames.py', 'harness/studio/devices.py'):
            path = ROOT / 'Rendering' / entry
            self.assertTrue(path.is_file(), path)
            self.assertEqual(path.resolve(), path, path)

    def test_tasks_include_source_or_data(self):
        tasks = ROOT / 'tasks'
        populated = set()
        for path in repository_files(ROOT, ('tasks',), ''):
            parts = path.relative_to(tasks).parts
            if len(parts) < 3 or any(part.startswith(('.', '__')) for part in parts):
                continue
            if path.suffix.lower() in {'.md', '.rst', '.html'} or path.is_symlink():
                continue
            if path.is_file() and path.stat().st_size:
                populated.add(parts[2] if parts[:2] == ('daily_life', 'tactile') else parts[1])
        declared = {path.parent.name for path in task_readmes(tasks)}
        self.assertEqual(declared - populated, set(), 'Tasks with no source or data')

    def test_task_directory_and_replay_links(self):
        tasks = ROOT / 'tasks'
        text = (tasks / 'README.md').read_text()
        entries = re.findall(r'^\| \[([a-zA-Z0-9_]+)\]\(([^/]+/(?:tactile/)?[^/]+)/README\.md\)', text, re.M)
        folders = [p.parent.relative_to(tasks).as_posix() for p in task_readmes(tasks)]
        self.assertCountEqual(entries, [(Path(name).name, name) for name in folders])
        for link in re.findall(r'href="([^"]+)"', (tasks / 'index.html').read_text()):
            if '://' not in link:
                self.assertTrue((tasks / link).is_file(), link)
        metadata = json.loads((tasks / 'downloads.json').read_text())
        self.assertEqual(set(metadata['cases']), {'cell_culture', 'box', 'bread', 'cloth', 'rope', 'shoelace', 'shuffle'})
        transfer = tasks / 'daily_life/cell_culture/transfer/config.json'
        self.assertEqual(json.loads(transfer.read_text())['task_id'], 'cell_culture')
        for name, case in metadata['cases'].items():
            folder = tasks / case['group'] / name
            asset = json.loads((folder / 'asset.json').read_text())
            self.assertEqual(asset['id'], name)
            self.assertEqual((folder / asset['asset_payloads']).resolve(), tasks / 'downloads.json')
            self.assertEqual(case['install_path'], name + '/replay')
            manifest = tasks / case['group'] / case['files_manifest']
            self.assertEqual(manifest, folder / 'replay/files.json')
            self.assertEqual(hashlib.sha256(manifest.read_bytes()).hexdigest(), case['files_manifest_sha256'])
            entries = {r['path'] for r in json.loads(manifest.read_text())['files']}
            for rel, override in case.get('repository_overrides', {}).items():
                self.assertIn(rel, entries)
                data = (folder / 'replay' / rel).read_bytes()
                self.assertEqual(hashlib.sha256(data).hexdigest(), override['sha256'])

    def test_audio_inputs_are_referenced_and_unique_per_task(self):
        tasks = ROOT / 'tasks'
        for task in ('selfdrop', 'tabledrop', 'shakebox'):
            folder = tasks / 'daily_life' / task
            files = {p for p in (folder / 'assets').iterdir() if p.is_file()}
            referenced = set()
            for config in (folder / 'configs').glob('*.json'):
                text = config.read_text()
                json.loads(text)
                links = re.findall(r'"\.\./\.\./\.\./(tasks/[^"]+/assets/[^"]+)"', text)
                self.assertTrue(links, config)
                referenced.update(ROOT / link for link in links)
            self.assertEqual(files, referenced, task)
            hashes = {hashlib.sha256(p.read_bytes()).digest() for p in files}
            self.assertEqual(len(hashes), len(files), task)

    def test_every_tactile_scene_has_one_owner(self):
        tasks = ROOT / 'tasks'
        spec = importlib.util.spec_from_file_location('tactile_paths', tasks / 'tactile_paths.py')
        paths = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(paths)
        self.assertEqual(len(paths.OWNER), 10)
        guide = (ROOT / 'tasks/TACTILE.md').read_text()
        sections = re.findall(r'^### (\w+)\n(.*?)(?=^##+ |\Z)', guide, re.M | re.S)
        self.assertCountEqual([key for key, _ in sections], paths.OWNER.keys())
        for name, owner in paths.OWNER.items():
            scene = tasks / task_group(owner) / owner / 'tactile/scene.py'
            self.assertIn(name, scene.read_text())
            section = dict(sections)[name]
            self.assertIn(f'"$PY" -B tasks/tactile.py {name}`', section)
            self.assertIn(f'({scene.relative_to(tasks).as_posix()})', section)
            archived = paths.output_folder(name, archived=True)
            self.assertEqual(archived, scene.parent / 'out' / name)
            self.assertEqual(json.loads((archived / 'summary.json').read_text())['scene'], name)
            self.assertFalse(paths.output_folder(name).is_relative_to(ROOT))

    def test_migrated_scripts_parse_and_solver_import_targets_exist(self):
        for path in repository_files(ROOT, AREAS, '.py'):
            tree = ast.parse(path.read_text(), filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module and node.module.startswith('String_World'):
                    target = ROOT.joinpath(*node.module.split('.'))
                    self.assertTrue(target.is_dir() or target.with_suffix('.py').is_file(), (path, node.module))
                    if target.is_dir():
                        for alias in node.names:
                            child = target / alias.name
                            self.assertTrue(child.is_dir() or child.with_suffix('.py').is_file(), (path, alias.name))
            self.assertNotIn('/home/' + 'ubuntu/', path.read_text(), str(path))
        for path in repository_files(ROOT, AREAS, '.sh'):
            result = subprocess.run(['bash', '-n', str(path)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, (path, result.stderr))
            self.assertNotIn('/home/' + 'ubuntu/', path.read_text(), str(path))

    def test_local_markdown_links(self):
        docs = [ROOT / name for name in ('README.md', 'REPRODUCIBILITY.md', 'AGENTS.md',
                                            'tasks/README.md', 'String_World/README.md',
                                            'Rendering/README.md', 'Rendering/harness/replay/README.md')]
        docs.extend(repository_files(ROOT, AREAS, '.md'))
        for path in docs:
            for target in re.findall(r'\]\(([^)]+)\)', path.read_text()):
                if '://' not in target and not target.startswith('#'):
                    self.assertTrue((path.parent / target.split('#')[0]).exists(), (path, target))

    def test_scan_keeps_tracked_and_new_docs_but_skips_local_archive_links(self):
        with tempfile.TemporaryDirectory(prefix='local archive ') as tmp:
            root = Path(tmp).resolve()/'checkout'
            parent = root/'tasks/Olympics/basketball'
            archive = parent/'last_exam'
            archive.mkdir(parents=True)
            external = root.parent/'old notes.md'
            external.write_text('[private input](../../old.mp4)')
            (archive/'private.md').symlink_to(external)
            new_doc = parent/'new example.md'
            new_doc.write_text('Example')
            self.assertEqual(repository_files(root, ('tasks',), '.md'), [new_doc])
            subprocess.run(['git', 'init', '-q', '--template=', str(root)], check=True)
            (parent/'.gitignore').write_text('/last_exam/\n')
            tracked = archive/'tracked.md'
            tracked.write_text('Tracked even inside an ignored directory')
            subprocess.run(['git', '-C', str(root), 'add', '-f', '--', str(tracked)], check=True)
            self.assertEqual(repository_files(root, ('tasks',), '.md'), sorted([new_doc, tracked]))

    def test_generated_scene_inputs_stay_external_and_task_local(self):
        spec = importlib.util.spec_from_file_location('layout_paths', ROOT/'String_World/paths.py')
        paths = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(paths)
        first = ROOT/'tasks/daily_life/selfdrop'
        second = ROOT/'tasks/daily_life/tabledrop'
        case = 'drop_left_s0'
        pattern = 'drop_*_s*.json'
        with tempfile.TemporaryDirectory(prefix='scene inputs ') as out, patch.object(paths, 'OUT', out):
            original = paths.scene_config(first, case)
            self.assertEqual(original, first/'configs'/f'{case}.json')
            self.assertIn(case, paths.scene_names(first, pattern))
            self.assertFalse(list(Path(out).iterdir()))
            generated = paths.scene_config(first, case, generate=True)
            self.assertEqual(generated, Path(out).resolve()/'selfdrop/inputs'/f'{case}.json')
            self.assertTrue(generated.with_suffix('').is_dir())
            generated.write_text('{}')
            self.assertEqual(paths.scene_config(first, case), generated)
            self.assertEqual(paths.scene_names(first, pattern), [case])
            self.assertEqual(paths.scene_config(second, case), second/'configs'/f'{case}.json')
            nested = paths.scene_config(ROOT/'tasks/Olympics/basketball/audio', 'spin', generate=True)
            self.assertEqual(nested, Path(out).resolve()/'basketball/audio/inputs/spin.json')
            for invalid in ('', '.', '..', '../escape', 'nested/input'):
                with self.assertRaises(ValueError):
                    paths.scene_config(first, invalid, generate=True)
            (generated.parent/'linked').symlink_to(first, target_is_directory=True)
            with self.assertRaises(ValueError):
                paths.scene_config(first, 'linked', generate=True)
        with patch.object(paths, 'OUT', str(ROOT/'tasks')), self.assertRaises(ValueError):
            paths.scene_config(first, case, generate=True)

    def test_paired_views_share_one_front_and_preserve_failed_output(self):
        spec = importlib.util.spec_from_file_location('paired_views', ROOT/'Rendering/harness/audio/paired_views.py')
        views = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(views)
        names = ['drop_left_s3', 'drop_back_s3']
        calls = []

        def render(cmd, check):
            self.assertTrue(check)
            calls.append((cmd[2], cmd[cmd.index('--view') + 1]))
            Path(cmd[cmd.index('--out') + 1]).write_text(cmd[2])

        def mux(video, audio, destination, pad):
            destination.write_text(video.read_text() + ' / ' + audio.read_text())

        with tempfile.TemporaryDirectory(prefix='movie runs ') as out, \
                patch.object(views.paths, 'OUT', out), \
                patch.object(sys, 'argv', ['paired_views.py', 'tabledrop']), \
                patch.dict(os.environ, {'JOBS': '1'}), \
                patch.object(views.subprocess, 'run', render):
            folder = Path(out)/'tabledrop/out'
            folder.mkdir(parents=True)
            for name in names:
                views.paths.scene_config(ROOT/'tasks/daily_life/tabledrop', name, generate=True).write_text('{}')
                (folder/f'{name}.wav').write_text(name)
            with patch.object(views, 'mux', mux):
                views.main()
            reference = sorted(names)[0]
            self.assertEqual(calls, [(reference, 'front')] + [(n, 'top') for n in sorted(names)])
            with patch.object(views, 'mux', side_effect=RuntimeError('encoding failed')):
                with self.assertRaises(RuntimeError):
                    views.main()
            for name in names:
                self.assertEqual((folder/f'{name}_front.mp4').read_text(), f'{reference} / {name}')
                self.assertEqual((folder/f'{name}_verify.mp4').read_text(), f'{name} / {name}')
            self.assertFalse(list(folder.parent.glob('views-*')))

    def test_portable_python_and_shell_paths_from_another_cwd(self):
        spec = importlib.util.spec_from_file_location('layout_paths', ROOT/'String_World/paths.py')
        paths = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(paths)
        values = {'mass': 0.12, 'gravity': [0, 0, -9.81], 'file': '../../tasks/daily_life/harp/configs/av_pluck_A1.json'}
        resolved = paths.resolve_paths(values)
        self.assertEqual(resolved['mass'], values['mass'])
        self.assertEqual(resolved['gravity'], values['gravity'])
        self.assertTrue(Path(resolved['file']).is_file())
        self.assertFalse(Path(paths.task_output(Path(paths.AUDIO)/'shakebox', create=False)).is_relative_to(ROOT))
        env = dict(os.environ, SW_OUT='/tmp/string world output override', STRING_WORLD_FEM='/tmp/custom FEM build', SW_PY='/tmp/custom Python/bin/python')
        env.pop('SW_CS_RUN', None)
        command = 'source "$1"; printf "%s\\n" "$SW_REPO" "$SW_BT" "$SW_RENDERING" "$SW_OUT" "$SW_FEM" "$SW_CS_RUN" "$SW_PY"'
        output = subprocess.check_output(['bash', '-c', command, 'paths', str(ROOT/'String_World/env.sh')], cwd='/tmp', env=env, text=True).splitlines()
        self.assertEqual(output, [str(ROOT), str(ROOT/'tasks/daily_life/tactile'), str(ROOT/'Rendering/harness/bimanual'), env['SW_OUT'], env['STRING_WORLD_FEM'], env['STRING_WORLD_FEM']+'/build/release/cs_run', env['SW_PY']])
        with patch.dict(os.environ, env, clear=True):
            spec = importlib.util.spec_from_file_location('bimanual_paths', ROOT/'String_World/paths.py')
            bimanual_paths = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(bimanual_paths)
            self.assertEqual(bimanual_paths.FEM, env['STRING_WORLD_FEM'])
            self.assertEqual(bimanual_paths.CS_RUN, env['STRING_WORLD_FEM']+'/build/release/cs_run')
            self.assertEqual(bimanual_paths.PY, env['SW_PY'])

    def test_imported_binary_and_result_artifacts_unchanged(self):
        migration = json.loads((ROOT/'tasks/layout-migration.json').read_text())
        sources = migration['source_branches']
        if not (ROOT / '.git').exists() or any(subprocess.run(
                ['git', '-C', str(ROOT), 'cat-file', '-e', sha + '^{tree}'],
                capture_output=True).returncode for sha in sources.values()):
            self.skipTest('Upstream provenance comparison needs a full Git checkout with the source branches')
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
                if new.startswith('Bimanual_Tasks/videos/'):
                    relative = new.split('/', 1)[1]
                    task = Path(relative).name.split('_')[0]
                    if task == 'cradle':
                        task = 'cats_cradle'
                    new = f'tasks/{task}/{relative}'
                for move in migration['moves']:
                    if new == move['from'] or new.startswith(move['from'] + '/'):
                        new = move['to'] + new[len(move['from']):]
                if new in expected:
                    self.assertEqual(expected[new], meta.split()[2], f'Divergent shared asset {new}')
                expected[new] = meta.split()[2]
        self.assertGreater(len(expected), 100)
        cache = migration['cache_archive']
        cached = git('ls-tree', '-r', cache['revision'], '--', cache['path']).splitlines()
        self.assertEqual(len(cached), 5)
        for entry in cached:
            meta, old = entry.split('\t', 1)
            current = old.replace('Rendering/audio/', 'Rendering/harness/audio/')
            self.assertEqual(meta.split()[2], expected.pop(current), old)
            self.assertFalse((ROOT / old).exists())
            self.assertFalse((ROOT / current).exists())
        # The original temporary files still have to match the upstream bytes.
        # Read them from the migration commit so a clean tree need not ship them.
        archived = migration['run_archive']['revision']
        snapshot = {}
        for row in git('ls-tree', '-r', archived, '--', 'tasks').splitlines():
            meta, name = row.split('\t', 1)
            snapshot[name] = meta.split()[2]
        # Identify obsolete paddle and tray assets from the original configs,
        # independently of the current checkout. Their bytes stay in Git history.
        prefix = 'tasks/tabledrop/assets/'
        linked = set(git('grep', '-hoE', prefix + '[[:alnum:]_.-]+', archived,
                         '--', 'tasks/tabledrop/configs').splitlines())
        unused = {p for p in expected if p.startswith(prefix)} - linked
        self.assertEqual((len(linked), len(unused)), (58, 64))
        for path in unused:
            self.assertEqual(snapshot[path], expected.pop(path), path)
            self.assertFalse((ROOT / path).exists(), path)
        # Every original alias must be byte-identical to the shared file.
        # Keep different task trajectories and all seed-specific inputs separate.
        for task, files in migration['shared_inputs'].items():
            base = Path('tasks') / task / 'assets'
            for name in files:
                originals = [p for p in expected if Path(p).parent == base and p.endswith('_' + name)]
                self.assertEqual(len(originals), 2 if task == 'shakebox' else 9, (task, name))
                blobs = {expected[p] for p in originals}
                self.assertEqual(len(blobs), 1, originals)
                for path in originals:
                    self.assertEqual(snapshot[path], expected.pop(path), path)
                    self.assertFalse((ROOT/path).exists(), path)
                expected[(base / name).as_posix()] = blobs.pop()
        for path in list(expected):
            parts = Path(path).parts
            if (path.startswith('tasks/harp/console/jobs/') or
                    '/out_robot/tmp/' in path or '/out_norobot_tmp/' in path or
                    (path.startswith('tasks/') and path.endswith('.log') and
                     any(x.startswith('out') for x in parts))):
                self.assertEqual(snapshot.get(path), expected.pop(path), path)
                self.assertFalse((ROOT / path).exists(), path)
        # Resolve the historical pre-group paths only after checking the archived trees.
        def grouped(path):
            if not path.startswith('tasks/'):
                return path
            group = task_group(path[6:])
            return 'tasks/' + group + '/' + path[6:]

        expected = {grouped(path): sha for path, sha in expected.items()}
        for path in expected:
            self.assertTrue((ROOT/path).is_file(), path)
        result = subprocess.run(['git', '-C', str(ROOT), 'hash-object', '--stdin-paths'], input='\n'.join(expected)+'\n', capture_output=True, text=True, check=True)
        self.assertEqual(result.stdout.splitlines(), list(expected.values()))


if __name__ == '__main__':
    unittest.main()
