"""Validate layout and retained source identities without running physics."""
from pathlib import Path
import hashlib,json,os,re,subprocess,sys
ROOT=Path(__file__).resolve().parents[1]
PIN='7dd1aac672ec81b0f0a1e8e5fcbd46b194bf9827'


def repository_files(root, areas, suffix):
    """Include tracked files and new source, skipping ignored runs and local archives."""
    if (root / '.git').exists():
        files = subprocess.check_output([
            'git', '-C', str(root), 'ls-files', '-z', '--cached', '--others',
            '--exclude-standard', '--', *areas,
        ])
        ending = os.fsencode(suffix)
        return sorted(root / os.fsdecode(name) for name in files.split(b'\0')
                      if name.endswith(ending))
    # A source download has no Git index. Keep its regular files and local links.
    return sorted(p for area in areas for p in (root / area).rglob('*' + suffix)
                  if p.is_file() and (not p.is_symlink() or p.resolve().is_relative_to(root)))


def main():
 sys.path.insert(0,str(ROOT/'String_Agent'))
 from h4d.schema_store import load_schema_collection
 actual={p.name for p in ROOT.iterdir()if p.is_dir()and not p.name.startswith('.')}
 assert actual=={'String_Agent','String_World','tasks','Rendering'},actual
 assert json.loads((ROOT/'String_Agent/integrations/String_World-source.json').read_text())['commit']==PIN
 source=json.loads((ROOT/'String_Agent/integrations/String_World-solver-files.json').read_text())
 assert source['commit']==PIN
 expected=set()
 for row in source['files']:
  name=row['path'];expected.add(name);p=ROOT/'String_World'/name
  assert p.stat().st_size==row['bytes']and hashlib.sha256(p.read_bytes()).hexdigest()==row['sha256'],name
 # Excludes ignored runtime artifacts; tracked source coverage stays exact.
 if (ROOT/'.git').exists():
  tracked=subprocess.check_output(['git','-C',str(ROOT),'ls-files','--','String_World'],text=True).splitlines()
  if tracked:
   current={str(Path(p).relative_to('String_World'))for p in tracked}
   assert expected<=current,sorted(expected-current)
   extensions=('Audio/','Tactile/','FEM/extensions/','MPM/extensions/','Robotics/')
   support={'paths.py','extensions_env.sh','AGENTS.md','ARCHITECTURE.md'}
   extra=current-expected
   assert all(p.startswith(extensions) or p in support for p in extra),sorted(extra)
 assert json.loads((ROOT/'tasks/downloads.json').read_text())['repository']=='ExcitedButter/String'
 checks=0
 for line in (ROOT/'Rendering/SOURCE_SHA256SUMS').read_text().splitlines():
  digest,name=line.split('  ',1);assert hashlib.sha256((ROOT/'Rendering'/name).read_bytes()).hexdigest()==digest,name;checks+=1
 counts={};events=schemas=0
 for case in ['box','bread','cloth','B13','rope','shoelace','shuffle']:
  p=ROOT/'tasks'/case;es=json.loads((p/'experience/event-index.json').read_text());ss=load_schema_collection(p/'experience/schemas')['schemas']
  assert not (p/'experience/schemas.json').exists()
  assert len(list((p/'experience/schemas').glob('*.json')))==len(ss)
  frames=json.loads((p/'replay/frames.json').read_text());manifest=json.loads((p/'replay/manifest.json').read_text())
  assert len(frames)==900 and manifest['frames']==900 and manifest['fps']==30 and not manifest['dynamics_enabled']
  counts[case]={'events':len(es),'schemas':len(ss),'display_frames':900};events+=len(es);schemas+=len(ss)
  for row in es.values():assert hashlib.sha256((p/'experience'/row['path']).read_bytes()).hexdigest()==row['sha256']
 assert(events,schemas)==(105,41)
 subprocess.run([sys.executable,'-B',str(ROOT/'tasks/verify_experience.py')],check=True)
 docs=repository_files(ROOT, ('String_Agent', 'tasks'), '.md')
 for p in [ROOT/'README.md',ROOT/'Rendering/README.md',ROOT/'Rendering/replay/README.md',*docs]:
  for target in re.findall(r'\]\(([^)]+)\)',p.read_text()):
   if '://'not in target and not target.startswith('#'):assert (p.parent/target.split('#')[0]).exists(),(p,target)
 print(json.dumps({'passed':True,'folders':sorted(actual),'solver_commit':PIN,'source_snapshots_verified':checks,'solver_files_verified':len(source['files']),'objects':counts,'events':events,'schemas':schemas}))
if __name__=='__main__':main()
