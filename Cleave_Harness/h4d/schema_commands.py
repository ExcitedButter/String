"""Freeze Event evidence and validate model-authored experience; no model or physics calls."""
from pathlib import Path
import math
from .io import atomic_json, digest, file_record, read_json, verify_record, encoded

ROOT=Path(__file__).resolve().parents[1]
CONTRACT=Path(__file__).resolve().parent/'schemas/experience.schema.json'

def _shape(value,schema,path='response'):
    kind=schema.get('type');kinds={'object':dict,'array':list,'string':str,'number':(int,float),'integer':int}
    if kind in kinds and (not isinstance(value,kinds[kind]) or kind in {'number','integer'} and isinstance(value,bool)):
        raise ValueError(path+' has wrong type')
    if kind=='number' and not math.isfinite(value):raise ValueError(path+' must be finite')
    if 'enum'in schema and value not in schema['enum']:raise ValueError(path+' has invalid value')
    if kind=='object':
        missing=set(schema.get('required',()))-value.keys();extra=value.keys()-schema.get('properties',{}).keys()
        if missing or schema.get('additionalProperties') is False and extra:raise ValueError(path+' has missing/extra fields')
        for k,v in value.items():
            if k in schema.get('properties',{}):_shape(v,schema['properties'][k],path+'.'+k)
    if kind=='array':
        for i,v in enumerate(value):_shape(v,schema.get('items',{}),path+f'[{i}]')

def prepare_schema_input(event_paths,directory,facts_path=None,prior_path=None):
    root=Path(directory).resolve()
    if root.exists():raise ValueError('Use a new schema analysis directory')
    events=[];records=[];ids=set()
    for name in event_paths:
        p=Path(name).resolve();e=read_json(p)
        if not isinstance(e.get('id'),str) or not e['id'] or any(x in e['id'] for x in ['/', '\\']) or e['id'] in ids:raise ValueError('Missing or duplicate Event ID')
        if not all(k in e for k in ['run_id','physics']):raise ValueError('Event missing run or physical channels')
        ids.add(e['id']);events.append(e);records.append(file_record(p,'event'))
    if not events:raise ValueError('Schema input needs existing evidence Events')
    facts=read_json(Path(facts_path).resolve()) if facts_path else {}
    prior=read_json(Path(prior_path).resolve()) if prior_path else {'schemas':[]}
    if not isinstance(facts,dict):raise ValueError('facts must be an object')
    if facts_path:records.append(file_record(Path(facts_path).resolve(),'facts'))
    if prior_path:records.append(file_record(Path(prior_path).resolve(),'prior_schemas'))
    packet={'events':events,'facts':facts,'prior_schemas':prior.get('schemas',[]),'scope':'Existing logs only. No simulation or automatic adoption. Model must distinguish measured, derived and missing quantities.'}
    root.mkdir(parents=True);atomic_json(root/'input.json',packet);atomic_json(root/'input_manifest.json',{'files':records,'input_sha256':digest(packet),'event_ids':sorted(ids)})
    return {'status':'awaiting_schema_response','directory':str(root),'input':str(root/'input.json'),'events':len(events)}

def save_schema_response(directory,response_path,asset_directory):
    root=Path(directory).resolve();manifest=read_json(root/'input_manifest.json')
    for row in manifest['files']:verify_record(row)
    packet=read_json(root/'input.json')
    if digest(packet)!=manifest['input_sha256']:raise ValueError('Frozen schema input changed')
    response=read_json(response_path);_shape(response,read_json(CONTRACT))
    events={e['id']:e for e in packet['events']};facts=packet['facts'];checks=[];schema_ids=set()
    for schema in response['schemas']:
        if schema['id'] in schema_ids:raise ValueError('Duplicate Schema ID')
        schema_ids.add(schema['id']);evidence_ids={e['id']for e in schema['evidence']}
        if len(evidence_ids)!=len(schema['evidence']):raise ValueError('Duplicate evidence ID')
        if not schema['evidence']:raise ValueError('Candidate needs evidence')
        for role in schema['physical_context']['roles']:
            for binding in role['bindings']:
                if not any(e['run_id']==binding['run_id'] and binding['participant'] in e.get('participants',[]) for e in events.values()):
                    raise ValueError('Unknown physical role binding')
        for item in schema['experience']+schema['diagnostic_requirements']:
            if not set(item['evidence_ids'])<=evidence_ids:raise ValueError('Unknown evidence link')
        for evidence in schema['evidence']:
            if not set(evidence['fact_refs'])<=facts.keys():raise ValueError('Unknown fact reference')
            if not evidence['numeric_refs']and not evidence['fact_refs']:raise ValueError('Unsupported evidence')
            for ref in evidence['numeric_refs']:
                e=events[ref['event_id']];p=e['physics'];a,b=p['sample_indices_inclusive'];i,j=ref['start_index'],ref['end_index']
                if not a<=i<=j<=b:raise ValueError('Numeric reference outside Event window')
                values=p['channels'][ref['channel']]['values'][i-a:j-a+1]
                if not values or any(v is None or isinstance(v,bool)or not isinstance(v,(float,int))or not math.isfinite(v)for v in values):raise ValueError('Missing or nonfinite numeric evidence')
                fn={'first':lambda v:v[0],'last':lambda v:v[-1],'min':min,'max':max,'mean':lambda v:sum(v)/len(v),'delta':lambda v:v[-1]-v[0]}[ref['statistic']]
                observed=fn(values)
                if not math.isclose(observed,ref['value'],rel_tol=1e-9,abs_tol=1e-9):raise ValueError('Numeric citation mismatch')
                checks.append({'schema_id':schema['id'],'event_id':e['id'],'computed':observed})
    for item in response['unassigned_events']:
        if item['event_id']not in events:raise ValueError('Unknown unassigned Event')
    known={s['id']for s in packet['prior_schemas']}
    if any(u['prior_schema_id']not in known for u in response['updates']):raise ValueError('Unknown prior Schema')
    dest=Path(asset_directory).resolve()/'experience';target=dest/'schemas.json'
    if target.exists() and encoded(read_json(target))!=encoded(response):raise ValueError('Existing experience differs; use a new asset revision')
    for eid,e in events.items():
        ep=dest/'events'/(eid+'.json')
        if ep.exists() and encoded(read_json(ep))!=encoded(e):raise ValueError('Existing Event differs')
    dest.mkdir(parents=True,exist_ok=True);atomic_json(target,response);atomic_json(dest/'facts.json',facts)
    index={}
    for eid,e in events.items():
        ep=dest/'events'/(eid+'.json')
        if ep.exists() and encoded(read_json(ep))!=encoded(e):raise ValueError('Existing Event differs')
        atomic_json(ep,e);index[eid]={'path':'events/'+ep.name,'sha256':file_record(ep,'event')['sha256']}
    atomic_json(dest/'event-index.json',index)
    receipt={'status':'saved_candidate_experience','schemas':len(response['schemas']),'events':len(events),'numeric_checks':checks,'input_sha256':manifest['input_sha256'],'semantic_adoption':False,'physics_steps':0}
    atomic_json(dest/'schema-validation.json',receipt)
    from .experience_report import write_experience_report
    report=write_experience_report(dest)
    return {**receipt,'directory':str(dest),'readable_report':report['path']}
