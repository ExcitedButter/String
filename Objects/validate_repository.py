"""Validate layout and retained source identities without running physics."""
from pathlib import Path
import hashlib,json,re,subprocess,sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'String_World_Harness'))
from h4d.schema_store import load_schema_collection
PIN='7dd1aac672ec81b0f0a1e8e5fcbd46b194bf9827'
def main():
 actual={p.name for p in ROOT.iterdir()if p.is_dir()and not p.name.startswith('.')}
 assert actual=={'String_World_Harness','String_World_Solver','Objects','Rendering'},actual
 assert json.loads((ROOT/'String_World_Harness/integrations/String_World-source.json').read_text())['commit']==PIN
 source=json.loads((ROOT/'String_World_Harness/integrations/String_World-solver-files.json').read_text())
 assert source['commit']==PIN
 expected=set()
 for row in source['files']:
  name=row['path'];expected.add(name);p=ROOT/'String_World_Solver'/name
  assert p.stat().st_size==row['bytes']and hashlib.sha256(p.read_bytes()).hexdigest()==row['sha256'],name
 # Excludes ignored runtime artifacts; tracked source coverage stays exact.
 if (ROOT/'.git').exists():
  tracked=subprocess.check_output(['git','-C',str(ROOT),'ls-files','--','String_World_Solver'],text=True).splitlines()
  if tracked:
   current={str(Path(p).relative_to('String_World_Solver'))for p in tracked}
   assert expected<=current,sorted(expected-current)
   extensions=('Audio/','Tactile/','FEM/extensions/')
   support={'paths.py','extensions_env.sh','AGENTS.md','ARCHITECTURE.md'}
   extra=current-expected
   assert all(p.startswith(extensions) or p in support for p in extra),sorted(extra)
 assert json.loads((ROOT/'Objects/payloads.json').read_text())['repository']=='ExcitedButter/String_World'
 checks=0
 for line in (ROOT/'Rendering/SOURCE_SHA256SUMS').read_text().splitlines():
  digest,name=line.split('  ',1);assert hashlib.sha256((ROOT/'Rendering'/name).read_bytes()).hexdigest()==digest,name;checks+=1
 counts={};events=schemas=0
 for case in ['box','bread','cloth','pipette','rope','shoelace','shuffle']:
  p=ROOT/'Objects'/case;es=json.loads((p/'experience/event-index.json').read_text());ss=load_schema_collection(p/'experience/schemas')['schemas']
  assert not (p/'experience/schemas.json').exists()
  assert len(list((p/'experience/schemas').glob('*.json')))==len(ss)
  frames=json.loads((p/'replay/frames.json').read_text());manifest=json.loads((p/'replay/manifest.json').read_text())
  assert len(frames)==900 and manifest['frames']==900 and manifest['fps']==30 and not manifest['dynamics_enabled']
  counts[case]={'events':len(es),'schemas':len(ss),'display_frames':900};events+=len(es);schemas+=len(ss)
  for row in es.values():assert hashlib.sha256((p/'experience'/row['path']).read_bytes()).hexdigest()==row['sha256']
 assert(events,schemas)==(105,41)
 subprocess.run([sys.executable,'-B',str(ROOT/'Objects/verify_experience.py')],check=True)
 for p in [ROOT/'README.md',ROOT/'Rendering/README.md',ROOT/'Rendering/replay/README.md',*(ROOT/'String_World_Harness').rglob('*.md'),*(ROOT/'Objects').rglob('*.md')]:
  for target in re.findall(r'\]\(([^)]+)\)',p.read_text()):
   if '://'not in target and not target.startswith('#'):assert (p.parent/target.split('#')[0]).exists(),(p,target)
 print(json.dumps({'passed':True,'folders':sorted(actual),'solver_commit':PIN,'source_snapshots_verified':checks,'solver_files_verified':len(source['files']),'objects':counts,'events':events,'schemas':schemas}))
if __name__=='__main__':main()
