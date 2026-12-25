from pathlib import Path
import json,hashlib,math,sys
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'String_World_Harness'))
from h4d.schema_store import load_schema_collection
checks=0
for folder in ROOT.iterdir():
 if not (folder/'experience').is_dir():continue
 p=folder/'experience';index=json.loads((p/'event-index.json').read_text());events={}
 for eid,item in index.items():
  f=p/item['path'];assert f.is_file();assert hashlib.sha256(f.read_bytes()).hexdigest()==item['sha256'];e=json.loads(f.read_text());assert e['id']==eid;events[eid]=e
 for s in load_schema_collection(p/'schemas')['schemas']:
  for e in s['evidence']:
   for q in e['numeric_refs']:
    ev=events[q['event_id']]['physics'];a,b=ev['sample_indices_inclusive'];i,j=q['start_index'],q['end_index'];assert a<=i<=j<=b
    v=ev['channels'][q['channel']]['values'][i-a:j-a+1];assert all(x is not None for x in v)
    f={'first':lambda x:x[0],'last':lambda x:x[-1],'delta':lambda x:x[-1]-x[0],'min':min,'max':max,'mean':lambda x:sum(x)/len(x)}[q['statistic']];assert math.isclose(f(v),q['value'],rel_tol=1e-9,abs_tol=1e-9);checks+=1
print(json.dumps({'passed':True,'numeric_checks':checks,'objects':7}))
