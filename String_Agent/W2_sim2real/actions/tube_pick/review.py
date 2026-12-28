"""Offline evidence policy for one empty practice tube and the left Lite 6 (optional dual archive replay)."""
from pathlib import Path
import tempfile, os, sys, json, subprocess, hashlib, math
HERE = Path(__file__).resolve().parent
V = HERE.parents[1]/'calibration/vkl'
sys.path[:0]=[str(HERE),str(V)]
import fit

def require(flag, msg):
    if not flag:
        raise ValueError(msg)

def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()

def cameras(src, audit, vision, out):
    # Reuse the station's native VKL schema and camera audit. Every counted frame
    # is checked against the same recording; source hashes do not imply freshness.
    import capnp, inspect_vk_mcap as vk
    from mcap.reader import NonSeekingReader
    require(audit['profile']=='VisualKit' and audit['sha256']==digest(src)
            and audit['hardware_commands'] is False, 'Recording/audit mismatch')
    counts={c['topic']:c['messages'] for c in audit['channels'] if c['messages']}
    require(set(counts)==vk.VISUALKIT_TOPICS and max(counts.values())<=1200 and
            all(c['image_check']['decoded_jpeg']==c['messages'] and c['invalid_frames']==0
                for c in audit['channels'] if c['messages']), 'Invalid capture')
    mod=capnp.load(str(vk.SCHEMA),imports=[str(vk.SCHEMA.parent),str(Path(capnp.__file__).resolve().parent.parent)])
    stamps={c:{} for c in counts}
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        root=Path(tmp)
        for ch in counts: (root/ch[-1]).mkdir()
        with src.open('rb') as f:
            vk._check_container(f,src.stat().st_size)
            for schema,ch,m in NonSeekingReader(f,validate_crcs=True,record_size_limit=vk.MAX_RECORD).iter_messages(log_time_order=False):
                require(ch.topic in counts and vk._evidence('VisualKit',schema,ch),'unrecognized stream')
                with mod.Image.from_bytes(m.data,traversal_limit_in_words=vk.MAX_FRAME//8,nesting_limit=16) as im:
                    key=im.header.seq,im.header.stamp
                    require(key not in stamps[ch.topic] and im.sensorIdx=='abcd'.index(ch.topic[-1]) and
                            str(im.encoding)=='jpeg' and (im.width,im.height)==(1280,800),'unexpected frame')
                    stamps[ch.topic][key]=m.log_time
                    if ch.topic[-1]!='c':
                        with (root/ch.topic[-1]/('%016d.jpg'%key[0])).open('xb') as dest:
                            dest.write(im.data)
        common=sorted(set.intersection(*(set(v) for v in stamps.values())))
        require(counts=={ch:len(v) for ch,v in stamps.items()} and len(common)>=3 and
                len(common)==audit['synchrony']['same_seq_and_monotonic_stamp_across_four'],'Incomplete streams')
        t=common[len(common)//2]
        p=root/'a'/('%016d.jpg'%t[0])
        # Keep only one unaltered frame in the private run for local visual review.
        (out/'overview.jpg').write_bytes(p.read_bytes())
        check=subprocess.run([vision,'-B','-I',str(HERE/'vision.py'),str(root)],
                             capture_output=True,check=True,timeout=45,text=True)
        result=json.loads(check.stdout)
        result.update(frame_seq=t[0],frame_sha256=digest(p),log_time_ns=stamps['S0/cama'][t],
                      matched_keys=len(common),counts=counts,recording_sha256=audit['sha256'],
                      board_corners_max=max(c['image_check']['max_charuco_corners'] for c in audit['channels'] if c['messages']),
                      exposure_and_arm_sync_verified=False)
        return result

def selected_sides(scope,arms):
    require(scope in ('left','dual'), 'Unsupported scope')
    sides=('left',) if scope=='left' else ('left','right')
    require(isinstance(arms,dict) and set(sides)<=set(arms)<={'left','right'},'Missing or invalid arm identity')
    return sides

def arm_summary(data,scope='left'):
    require(data.get('hardware_commands') is False and data.get('port')==30002,
            'Require a passive capture on the report port')
    require('source_ip' not in data or (scope=='left' and data['source_ip']=='192.0.2.13'),
            'Unexpected source identity')
    result={}
    for side in selected_sides(scope,data.get('arms')):
        rows=data['arms'][side]
        require(isinstance(rows,list) and len(rows)>=2 and len(rows)==data.get('reports_per_arm'),'Incomplete arm reports')
        gaps=[(b['received_ns']-a['received_ns'])/1e6 for a,b in zip(rows,rows[1:])]
        require(min(gaps)>=0,'Invalid arrival ordering')
        for row in rows:
            require(row['axes']==6 and row['robot_type']==9 and len(row['joints_rad'])==6
                    and row['diagnostics']['mode_flags_agree'] is True,'Incompatible arm report')
        fields=['state','mode','cmd_num','error_code','warn_code','collision_tool_type','self_collision_detection',
                'collision_sensitivity','tcp_payload_kg','tcp_offset_mm_rad','tcp_center_of_mass_raw']
        latest=rows[-1]
        issues=[]
        changed=[k for k in fields if any(r[k]!=latest[k] for r in rows)]
        if changed: issues.append('report_fields_changed')
        if any(r['state']!=2 for r in rows): issues.append('not_ready')
        if any(r['error_code'] or r['warn_code'] or r['cmd_num'] for r in rows): issues.append('fault_warning_or_queue')
        if any(r['tcp_payload_kg']<=0 or not any(r['tcp_offset_mm_rad']) for r in rows): issues.append('mounted_gripper_profile_incomplete')
        if any(r['collision_tool_type']==0 for r in rows): issues.append('no_tool_shape_reported')
        if not all(r['diagnostics'].get('tool_monitor_raw') for r in rows): issues.append('missing_tool_monitor')
        if not all(r['diagnostics'].get('is_reduced_mode') is True for r in rows): issues.append('reduced_mode_not_observed')
        span=max(math.degrees(max(j)-min(j)) for j in zip(*(r['joints_rad'] for r in rows)))
        result[side]=dict(last={k:latest[k] for k in fields},frames=len(rows),changed=changed,
                          max_report_gap_ms=round(max(gaps),3),joint_span_deg=span,issues=issues)
    return result

def decide(scene,arms,measurements,scope='left'):
    sides=selected_sides(scope,arms)
    views=scene['rack_regions']
    enough=all(views.get(k,{}).get('total',0)>=3 and
               views[k]['detections']>=.9*views[k]['total'] for k in 'abd')
    next_check=('recheck_rack_views' if not enough else
                'review_individual_tube_identity' if scene['main_view_loops'] else 'obtain_more_detail')
    geometry=fit.assess(measurements)
    roles={'left':'sole candidate for pickup'}
    issues=['archive_only','individual_tube_unverified','no_validated_contact_feedback']
    if scope=='left':
        issues+=['no_registration_to_left_base','left_workspace_clearance_unverified']
    else:
        roles={'left':'potential primary','right':'clearance review only'}
        issues+=['no_registration_to_arm_bases','no_shared_swept_path_check']
        if arms['left']['last']['mode']!=arms['right']['last']['mode']:
            issues.append('different_controller_modes')
    if not enough: issues.append('inconsistent_rack_evidence')
    if geometry['unknowns'] or geometry['blockers']: issues.append('finger_fit_unresolved')
    for side in sides:
        issues.extend(side+'.'+item for item in arms[side]['issues'])
    return dict(decision='HOLD',next_evidence=next_check,issues=issues,geometry=geometry,
                scope=scope,roles=roles,
                selected_tube=None,hardware_commands=False,deployment_approved=False)

def main():
    src,audit,report,measurements,vision=map(Path,sys.argv[1:6])
    scope=sys.argv[6] if len(sys.argv)>6 else 'left'
    out=Path(os.environ['H4D_RUN_DIR'])
    read=lambda p:json.loads(p.read_bytes())
    scene=cameras(src,read(audit),str(vision),out)
    data=read(report)
    arms=arm_summary(data,scope)
    report_data=decide(scene,arms,read(measurements),scope)
    report_data.update(scene=scene,arms=arms,started_at=data['started_at'],finished_at=data['finished_at'],
                       arm_report_sha256=digest(report))
    (out/'review.json').write_text(json.dumps(report_data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(report_data['decision'],report_data['next_evidence'])

if __name__=='__main__':
    main()
