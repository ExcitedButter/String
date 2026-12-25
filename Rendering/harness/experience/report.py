"""Readable, self-contained views of unchanged physical logs and candidate schemas."""
from pathlib import Path
from html import escape
import hashlib
import json
import math
from harness.schema_store import load_schema_collection

def _text(value):
    return escape(value if isinstance(value, str) else json.dumps(value, ensure_ascii=False))

def _anchor(event_id, channel=''):
    return 'e-' + hashlib.sha256((event_id+'\0'+channel).encode()).hexdigest()[:16]

def _plot(values):
    finite=[(i,float(v)) for i,v in enumerate(values) if isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)]
    if not finite:return '<p>No finite samples.</p>'
    low=min(v for _,v in finite);high=max(v for _,v in finite);span=high-low or 1
    # Min/max per display bin retains brief extrema without changing source data.
    selected=[];width=760;step=max(1,math.ceil(len(values)/width))
    for start in range(0,len(finite),step):
        chunk=finite[start:start+step]
        selected.extend(sorted({min(chunk,key=lambda p:p[1]),max(chunk,key=lambda p:p[1])}))
    points=' '.join(f'{8+744*i/max(1,len(values)-1):.2f},{108-96*(v-low)/span:.2f}' for i,v in selected)
    return (f'<svg viewBox="0 0 760 120" role="img" aria-label="Recorded channel plot"><polyline points="{points}" fill="none" stroke="#2765a6" stroke-width="1.3"/></svg>'
            f'<p class="muted">min {low:.8g} · max {high:.8g} · {len(finite)}/{len(values)} finite samples. '
            'Plot uses min/max display bins; JSON retains all samples. Gaps and nulls remain listed below.</p>')

def _selection_labels(root):
    labels={}
    for receipt_path in sorted((root/'extraction').glob('*/receipt.json')):
        selection=receipt_path.with_name('selection.json')
        if not selection.exists():continue
        receipt=json.loads(receipt_path.read_text());proposals=json.loads(selection.read_text()).get('events',[])
        for event_id,proposal in zip(receipt.get('event_ids',[]),proposals):labels[event_id]=proposal
    return labels

def write_experience_report(directory):
    root=Path(directory).resolve();index_path=root/'event-index.json'
    if index_path.exists():index=json.loads(index_path.read_text())
    else:index={p.stem:{'path':str(p.relative_to(root))} for p in sorted((root/'events').glob('*.json'))}
    source=root/'schemas' if (root/'schemas').is_dir() else root/'schemas.json'
    schemas=load_schema_collection(source) if source.exists() else {'schemas':[]}
    schema_paths={s['id']:'schemas/'+s['id']+'.json' for s in schemas['schemas']} if source.is_dir() else {}
    labels=_selection_labels(root);parts=[];event_count=0
    title=root.parent.name if root.name=='experience' else root.name
    parts.append(f'<h1>{_text(title)} — Events &amp; physical experience</h1><p>Source observations and candidate interpretations are shown separately. These records do not certify task success or a causal law.</p>')
    parts.append(f'<p><b>{len(index)} Events · {len(schemas.get("schemas",[]))} candidate Schemas</b></p>')
    parts.append('<p>'+' · '.join(f'<a href="{name}">{label}</a>' for name,label in [('schemas/','Individual Schema files'),('schema-notes.json','Shared method notes'),('event-index.json','Event index'),('facts.json','Setup facts')] if (root/name).exists())+'</p>')
    parts.append('<nav><a href="#schemas">Schemas</a> · <a href="#events">Events and channel plots</a> · <a href="#limits">Unassigned evidence / limits</a></nav><h2 id="schemas">Reusable candidate experience</h2>')
    for s in schemas.get('schemas',[]):
        parts.append(f'<article><h3>{_text(s["name"])}</h3><code>{_text(s["id"])}</code> <span class="badge">{_text(s.get("status","candidate"))}</span>')
        if s['id'] in schema_paths:parts.append(f'<p><a href="{_text(schema_paths[s["id"]])}">This Schema JSON</a></p>')
        for item in s.get('experience',[]):parts.append('<p>'+_text(item['statement'])+'</p>')
        for item in s.get('use_guidance',[]):parts.append('<p><b>Use:</b> '+_text(item['guidance'])+'</p><p><b>Insufficient when:</b> '+_text(item['when_insufficient'])+'</p>')
        parts.append('<details><summary>Physical roles, conditions and diagnostic requirements</summary><pre>'+_text({'physical_context':s.get('physical_context'), 'diagnostic_requirements':s.get('diagnostic_requirements')})+'</pre></details>')
        for ev in s.get('evidence',[]):
            parts.append('<section><h4>'+_text(ev.get('role','evidence'))+'</h4><p>'+_text(ev.get('observation',''))+'</p><ul>')
            for ref in ev.get('numeric_refs',[]):
                aid=_anchor(ref['event_id'],ref['channel'])
                parts.append(f'<li><a href="#{aid}">{_text(ref["channel"])}</a> · indices {ref["start_index"]}–{ref["end_index"]} · {_text(ref["statistic"])} = {_text(ref["value"])}</li>')
            for fact in ev.get('fact_refs',[]):parts.append('<li>Setup fact: '+_text(fact)+' (see facts.json)</li>')
            parts.append('</ul></section>')
        parts.append('<p><b>Observed scope:</b> '+_text(s.get('boundaries',{}).get('observed_scope',''))+'</p><details><summary>Transfer limits and unknowns</summary><pre>'+_text(s.get('boundaries',{}))+'</pre></details></article>')
    parts.append('<h2 id="events">Recorded Events</h2>')
    for eid,row in index.items():
        path=root/row['path'];e=json.loads(path.read_text());p=e['physics'];label=labels.get(eid,{})
        parts.append(f'<article id="{_anchor(eid)}"><h3>{_text(label.get("title",e.get("run_id",eid)))}</h3><p><a href="{_text(row["path"])}">Full unchanged Event JSON</a> · <code>{_text(eid)}</code></p>')
        clock_windows={k:[v[0],v[-1]] for k in ['force_time_s','state_time_s'] if (v:=p.get(k))}
        parts.append('<p><b>Run:</b> '+_text(e.get('run_id'))+' · <b>Sample window:</b> '+_text(p.get('sample_indices_inclusive'))+' · <b>Recorded clock windows (s):</b> '+_text(clock_windows)+'</p>')
        for key,heading in [('observation','Observed'),('why_record','Why retain'),('why_window','Window selection')]:
            if label.get(key):parts.append(f'<p><b>{heading}:</b> '+_text(label[key])+'</p>')
        parts.append('<details><summary>Commands, provenance and missing data</summary><pre>'+_text({k:e.get(k) for k in ['action','provenance','missing_data','coverage']})+'</pre></details>')
        for name,ch in p.get('channels',{}).items():
            definition=ch.get('definition',{});values=ch.get('values',[])
            missing=[i for i,v in enumerate(values) if v is None]
            parts.append(f'<details id="{_anchor(eid,name)}"><summary>{_text(name)} · {_text(definition.get("unit"))} · {_text(definition.get("clock"))} clock</summary><p>{_text(definition.get("meaning",""))}</p>'+_plot(values)+'<p class="muted">Horizontal axis: recorded sample order. Native clock range is listed above. Missing-value offsets: '+_text(missing[:25])+(' …' if len(missing)>25 else '')+'</p><pre>'+_text(definition)+'</pre></details>')
        parts.append('</article>');event_count+=1
    parts.append('<h2 id="limits">Unassigned evidence and method</h2><pre>'+_text({k:schemas.get(k) for k in ['unassigned_events','updates','method_note']})+'</pre>')
    style='body{font:16px/1.55 system-ui;max-width:1100px;margin:36px auto;padding:0 20px;color:#1b2937;background:#f6f8fb}article{background:white;border:1px solid #dce3eb;border-radius:10px;padding:22px;margin:20px 0}h1,h2,h3{line-height:1.25}h2{margin-top:42px}a{color:#1759a0}pre{white-space:pre-wrap;overflow-wrap:anywhere;font-size:13px}code{font-size:12px;overflow-wrap:anywhere}summary{cursor:pointer;padding:9px 0}svg{width:100%;max-height:160px;background:#f3f6fa}.muted{font-size:12px;color:#536372}.badge{background:#fff0cd;padding:3px 8px;border-radius:6px;font-size:12px}section{border-left:3px solid #dbe6f2;padding-left:15px}nav{margin:20px 0}'
    out=root/'index.html';out.write_text('<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>'+_text(title)+' experience</title><style>'+style+'</style>'+''.join(parts)+'</html>')
    md=[f'# {title}: Events and physical experience','',f'{len(index)} selected Events; {len(schemas.get("schemas",[]))} candidate Schemas. Counts follow distinct evidence and practical use, not a quota.','',
        'Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.','','## Candidate experience','']
    for s in schemas.get('schemas',[]):
        md += ['### '+s['name'],'',f'`{s["id"]}` · candidate experience','']
        if s['id'] in schema_paths:md += ['[This Schema JSON]('+schema_paths[s['id']]+')','']
        md += [x['statement']+'\n' for x in s.get('experience',[])]
        md += ['**Use:** '+x['guidance']+'\n\n**Limits:** '+x['when_insufficient']+'\n' for x in s.get('use_guidance',[])]
        md += ['**Observed scope:** '+s.get('boundaries',{}).get('observed_scope',''),'','Evidence:','']
        for ev in s.get('evidence',[]):
            md += ['- '+ev.get('role','evidence')+': '+ev.get('observation','')]
            for ref in ev.get('numeric_refs',[]):
                path=index.get(ref['event_id'],{}).get('path','')
                md += [f'  - [{ref["channel"]}]({path}): samples {ref["start_index"]}–{ref["end_index"]}, {ref["statistic"]} = {ref["value"]}.']
        md += ['']
    md += ['## Recorded Events','']
    for eid,row in index.items():
        e=json.loads((root/row['path']).read_text());label=labels.get(eid,{});p=e['physics']
        md += ['### '+label.get('title',e.get('run_id',eid)),'',f'[{eid}]({row["path"]})','',f'Run: `{e.get("run_id")}`; source samples: `{p.get("sample_indices_inclusive")}`.','']
        for clock in ['force_time_s','state_time_s']:
            if p.get(clock):md += [f'{clock}: {p[clock][0]}–{p[clock][-1]} s.','']
        for key,heading in [('observation','Observed'),('why_record','Why retain'),('why_window','Window selection')]:
            if label.get(key):md += ['**'+heading+':** '+label[key],'']
        md += ['Channels: '+', '.join('`'+x+'`' for x in p.get('channels',{})), '']
        if e.get('missing_data'):md += ['Limitations:','']+['- '+x for x in e['missing_data']]+['']
    md += ['## Unassigned evidence and method','',schemas.get('method_note','No new Schema inference in this view.'),'']
    md += ['- '+x['event_id']+': '+x['reason'] for x in schemas.get('unassigned_events',[])]
    (root/'README.md').write_text('\n'.join(md).rstrip()+'\n')
    return {'path':str(out),'events':event_count,'schemas':len(schemas.get('schemas',[])),'source_logs_modified':False}
