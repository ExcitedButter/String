"""Mac observer for the left Lite 6. Passive telemetry only, never issues commands.
Offline usage: left_feedback.py INPUT_DIRECTORY NEW_JSON
Optional: left_feedback.py --receive NEW_DIRECTORY
"""
import argparse, importlib.metadata, json, math, os, re, socket, statistics
import struct, subprocess, sys, time
from pathlib import Path

W=Path(__file__).resolve().parents[2]
EXPECTED={'ip':'192.0.2.13','mac':'02:00:00:00:00:13'}
LENGTH=784
COUNT=250
DOC_VERSION=(2,7,101)

def check(flag,problem):
    if not flag:
        raise ValueError(problem)

def interpret(data, summary, raw=None):
    """Decode a bounded sequence; availability does not establish jaw clearance."""
    check(data.get('source_ip')==EXPECTED['ip'] and data.get('port')==30002
          and data.get('hardware_commands') is False and set(data['arms'])=={'left'},
          'Expected left-only passive 30002 reports')
    check(summary.get('host')==EXPECTED['ip'] and summary.get('port')==30000 and
          summary.get('tcp_application_bytes_sent')==0, 'Wrong stream')
    rows=data['arms']['left']
    check(len(rows)==data['reports_per_arm']>=2 and all(r['robot_type']==9 and r['axes']==6
          and r['firmware']==rows[0]['firmware'] for r in rows),'Inconsistent report identity')
    fw=rows[0]['firmware']
    match=re.fullmatch(r'v?(\d+)\.(\d+)\.(\d+)',fw)
    check(match,'Unrecognized version')
    lengths=summary.get('observed_sizes',[])
    check(0<len(lengths)<=COUNT and all(n==LENGTH for n in lengths),'Unsupported 30000 report format')
    result=dict(source_ip=EXPECTED['ip'],firmware=fw,
                meets_documented_30000_version=tuple(map(int,match.groups()))>=DOC_VERSION,
                rich_frames=len(rows),rich_bytes=sorted({r['diagnostics']['report_bytes'] for r in rows}),
                rich_tool_block_frames=sum('tool_monitor_raw' in r['diagnostics'] for r in rows),
                report_30000_frames=len(lengths),report_30000_bytes=LENGTH,
                observed_at=summary['started_at'],device_fields='payload_not_saved',
                physical_gap_mm=None,contact_confirmed=None,motion_sent=False,configuration_written=False)
    if raw is None:
        return result
    check(len(raw)==LENGTH*len(lengths) and len(lengths)>=3,'Incomplete report stream')
    timestamps=[]; tools=[]; states=set(); deltas=[]
    ref=rows[-1]['joints_rad']
    check(len(ref)==6 and all(map(math.isfinite,ref)),'Missing reference joints')
    for i in range(0,len(raw),LENGTH):
        n,t,flags=struct.unpack_from('>IQB',raw,i)
        check(n==LENGTH and t>0 and (not timestamps or t>timestamps[-1]),'Bad frame header or clock')
        timestamps.append(t)
        states.add((flags&15,flags>>4))
        q=struct.unpack_from('<6f',raw,i+116)
        check(all(map(math.isfinite,q)),'Invalid joint data')
        deltas.append(max(abs(a-b) for a,b in zip(q,ref)))
        tools.append(struct.unpack_from('>BBhhh',raw,i+736))
    types=sorted({v[0] for v in tools})
    result.update(controller_median_step_us=statistics.median(b-a for a,b in zip(timestamps,timestamps[1:])),
                  candidate_type_codes=types,raw_block_all_zero=all(not any(v) for v in tools),
                  raw_block_variants=len(set(tools)),max_joint_difference_rad=max(deltas))
    # Cross-stream plausibility check only. Never treat it as safe to move.
    if states!={(r['state'],r['mode']) for r in rows} or len(states)!=1 or max(deltas)>0.001:
        status='inconsistent_stationary_comparison'
    elif types==[0]:
        status='no_device_reported'
    elif len(types)!=1 or types[0] not in (1,2,3,4):
        status='unknown_or_changing_device'
    else:
        status='unverified_raw_fields'
        result['last_raw']=dict(zip(('type','status','position','speed','current_or_force'),tools[-1]))
    result['device_fields']=status
    return result

def direct_route():
    route=subprocess.run(['/sbin/route','-n','get',EXPECTED['ip']],capture_output=True,
                         text=True,timeout=3,check=True).stdout
    m=re.search(r'interface:\s+(en\d+)\s',route)
    check(m,'No direct LAN interface. No connection attempted.')
    local=subprocess.check_output(['/usr/sbin/ipconfig','getifaddr',m.group(1)],text=True,timeout=3).strip()
    check(local.startswith('192.0.2.') and local!=EXPECTED['ip'],'Unexpected local network')

def receive(dest):
    check(not dest.exists() and not dest.is_relative_to(W.parent.parent),'Use a new external run directory')
    direct_route()
    sys.path.insert(0,str(W.parent))
    from harness.sim2real import direct
    from harness.io import now
    left=json.loads((W/'environment/robot-station.json').read_bytes())['left']
    check(left==EXPECTED and direct.PORT==30002 and
          importlib.metadata.version('xarm-python-sdk')=='1.18.18','Station or SDK mismatch')
    dest.mkdir(mode=0o700)
    os.environ['HOME']=str(dest)
    from xarm.x3.report import ReportDataStructure
    start=now()
    rows=direct.listen(left,8,ReportDataStructure)
    check(all(r['axes']==6 and r['robot_type']==9 and r['diagnostics']['report_bytes']==574
              and r['firmware']=='v2.7.1' and r['diagnostics']['mode_flags_agree'] is True
              for r in rows),'Station changed. Review the SDK layout before interpreting.')
    data=dict(arms={'left':rows},reports_per_arm=len(rows),port=30002,source_ip=left['ip'],
              hardware_commands=False,started_at=start,finished_at=now())
    (dest/'left.json').write_text(json.dumps(data,allow_nan=False))
    direct_route()
    direct.verify_neighbor(left)
    chunks=[]
    meta=dict(started_at=now(),host=left['ip'],port=30000,tcp_application_bytes_sent=0)
    with socket.create_connection((left['ip'],30000),timeout=3) as s:
        deadline=time.monotonic()+6
        remaining=COUNT*LENGTH
        while remaining:
            limit=deadline-time.monotonic()
            if limit<=0:raise TimeoutError('Incomplete report window')
            s.settimeout(min(limit,2.5))
            buf=s.recv(min(remaining,16384))
            if not buf:raise EOFError('Short report window')
            remaining-=len(buf)
            chunks.append(buf)
    raw=b''.join(chunks)
    meta.update(finished_at=now(),observed_sizes=[int.from_bytes(raw[i:i+4],'big') for i in range(0,len(raw),LENGTH)])
    (dest/'30000.bin').write_bytes(raw)
    (dest/'passive-30000.json').write_text(json.dumps(meta))
    return dest/'feedback.json'

def main():
    os.umask(0o077)
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receive',action='store_true')
    parser.add_argument('directory',type=Path)
    parser.add_argument('output',type=Path,nargs='?')
    args=parser.parse_args(); d=args.directory.resolve()
    if args.receive and args.output is not None:parser.error('Use one fresh directory for capture')
    out=receive(d) if args.receive else args.output
    if out is None:parser.error('Supply a new JSON output for replay')
    raw=d/'30000.bin'
    result=interpret(json.loads((d/'left.json').read_bytes()),json.loads((d/'passive-30000.json').read_bytes()),
                     raw.read_bytes() if raw.is_file() else None)
    with out.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result,allow_nan=False))

if __name__=='__main__':main()
