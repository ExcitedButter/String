from pathlib import Path
import json,hashlib,shutil,subprocess,sys,time,urllib.request
W=Path(__file__).resolve().parents[2];O=W/'outputs/pipette_cleanup_20261115';P=W/'outputs/lab_six_refine_20261114';C=O/'candidate'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
changed=['Human-Simulation-Real-6Cases.mp4','Pipette-Human-Simulation-Real.mp4']
def install():
    review=json.loads((O/'visual-review.json').read_text());assert review['passed']and review['scope']=='all_changed_final_streams'
    before=json.loads((O/'before.json').read_text());backup=O/'previous';backup.mkdir(exist_ok=True)
    if not(O/'parent-installed.json').exists():
        relatives=['verification.json','visual-review.json','browser-review.json','delivery.json','delivery-verification.json','status.json','index.html','poster.jpg','clips/pipette-sim.mp4','clips/pipette-sim.json','native/pipette-estimated-head-camera.mp4','native/pipette-estimated-head-camera.json','native/pipette-all-source-receipts.json']+changed
        for rel in relatives:
            src=P/rel
            if src.exists():
                dest=backup/'parent'/rel;dest.parent.mkdir(parents=True,exist_ok=True)
                if not dest.exists():shutil.copy2(src,dest)
        for row in before['delivery']['files']:
            assert sha(row['desktop'])==row['sha256']
            if Path(row['source']).name not in changed:assert sha(row['source'])==row['sha256']
        for name in changed:
            dest=P/name;tmp=dest.with_suffix('.installing.mp4');shutil.copy2(C/name,tmp);tmp.replace(dest)
        for rel in ['native/pipette-estimated-head-camera.mp4','native/pipette-estimated-head-camera.json','clips/pipette-sim.mp4','clips/pipette-sim.json']:
            shutil.copy2(C/rel,P/rel)
        shutil.copy2(O/'delivery/all-source-receipts.json',P/'native/pipette-all-source-receipts.json')
        (O/'parent-installed.json').write_text(json.dumps(dict(at=time.time(),files={n:sha(P/n)for n in changed}),indent=2))
    assert sha(P/'clips/pipette-real.mp4')==before['real_pp43_sha256']and sha(P/'clips/pipette-human.mp4')==before['human_pipette_sha256']
    subprocess.run([sys.executable,str(W/'work/lab_six_refine_20261114/verify.py')],check=True)
    old=json.loads((backup/'parent/visual-review.json').read_text());old.update(at=time.time(),passed=True,scope='all_final_streams',latest_pipette_visual_correction=str((O/'visual-review.json').resolve()),latest_pipette_receipts_sha256=sha(P/'native/pipette-all-source-receipts.json'),unchanged_five_reused=True,manual_every_frame_viewed=False,browser_review_pending=True)
    (P/'visual-review.json').write_text(json.dumps(old,ensure_ascii=False,indent=2))
    subprocess.run([sys.executable,str(W/'work/lab_six_refine_20261114/publish.py'),'page'],check=True)
    # The review page uses the exact installed files and cache queries.
    html=(C/'index.html').read_text()
    for name in changed:html=html.replace('src="'+name+'?','src="/outputs/lab_six_refine_20261114/'+name+'?')
    (C/'index.html').write_text(html);print('Installed reviewable current web files;desktop remains previous until browser review',flush=True)
def publish():
    assert json.loads((P/'verification.json').read_text())['passed']
    br=json.loads((O/'browser-review.json').read_text());assert br['passed']and br['actual_playback_to_end']
    assert all(v['ended']and v['time']==30 and v['error']is None for v in br['final'])
    before=json.loads((O/'before.json').read_text());backup=O/'previous';rows=[]
    for row in before['delivery']['files']:
        name=Path(row['source']).name;src=P/name;desk=Path(row['desktop']);new=sha(src)
        assert sha(desk)in[row['sha256'],new]
        if name in changed:
            saved=backup/'desktop'/name;saved.parent.mkdir(exist_ok=True)
            if not saved.exists():shutil.copy2(desk,saved)
            assert sha(saved)==row['sha256']
            tmp=desk.with_suffix('.installing.mp4');shutil.copy2(src,tmp);tmp.replace(desk)
        else:assert new==sha(desk)==row['sha256']
        assert sha(desk)==new;rows.append(dict(source=str(src),desktop=str(desk),sha256=new))
    browser_before=json.loads((backup/'parent/browser-review.json').read_text());browser_before.update(at=time.time(),passed=True,latest_two_actual_playback=br,unchanged_five_sha_bound_to_previous_review=True,manual_every_frame_watched=False)
    (P/'browser-review.json').write_text(json.dumps(browser_before,ensure_ascii=False,indent=2))
    visual=json.loads((P/'visual-review.json').read_text());visual['browser_review_pending']=False;(P/'visual-review.json').write_text(json.dumps(visual,ensure_ascii=False,indent=2))
    delivery=dict(at=time.time(),files=rows,page='http://127.0.0.1:8766/outputs/lab_six_refine_20261114/index.html',pipette_correction='waste-tip bin removed from rendering,neutral brighter illumination;BOMEX final pour receiver retained',source_actions_and_30s_mapping_unchanged=True,latest_real_source='push_pp43',previous_desktop_files_recoverable=str(backup/'desktop'),original_sources_preserved=True)
    (P/'delivery.json').write_text(json.dumps(delivery,ensure_ascii=False,indent=2))
    subprocess.run([sys.executable,str(W/'work/lab_six_refine_20261114/publish.py'),'verify'],check=True)
    status=json.loads((P/'status.json').read_text());status.update(at=time.time(),phase='published_verified',pipette_visual_correction='pipette_cleanup_20261115',pipette_bin_removed=True,pipette_lighting='neutral brighter',real_pp43_preserved=True);(P/'status.json').write_text(json.dumps(status,ensure_ascii=False,indent=2))
    (O/'delivery.json').write_text(json.dumps(delivery,ensure_ascii=False,indent=2));print('Published two changed desktop files;five othercase movies byte-identical',flush=True)
if __name__=='__main__':{'install':install,'publish':publish}[sys.argv[1]]()
