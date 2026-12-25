"""Verify every fresh PNG/camera receipt, then encode the frozen 900-frame map."""
from pathlib import Path
import json,hashlib,subprocess,os,fcntl,time,io
import numpy as np
from PIL import Image
R=Path('/data/hymanzzs/codex/lab_six_refine_20261114');F='/data/hymanzzs/codex/tying_E10_pretty_20261031/bin/ffmpeg';assert Path(F).is_file()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def encode(row):
    c=row['case'];p=R/c;folder=p/'frames';dest=p/'delivery';dest.mkdir(exist_ok=True)
    lock=(p/'encoding.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    movie=dest/(c+'-estimated-head-camera.mp4');record=movie.with_suffix('.json')
    if movie.exists()and record.exists():return json.loads(record.read_text())
    review=json.loads((R/'camera-review.json').read_text());contract=json.loads((p/'camera.json').read_text());calibsha=sha(p/'camera.json')
    for rel,digest in review['frozen_files_sha256'].items():assert sha(R/rel)==digest,rel
    receipts=[];batch_audits={}
    if c in ['rope','cloth','shuffle']:
        expected=json.loads((p/'case-args.json').read_text())['lab_source_transform_sha256']
        for auditpath in folder.glob('audit-*.json'):
            audit=json.loads(auditpath.read_text())
            assert audit['source_transform_sha256']==expected and audit['physics_steps']==0
            assert audit['max_transform_matrix_error']<2e-6 and audit['max_deform_vertex_error_m']<1e-6
            for index in audit['rendered_indices']:batch_audits[index]=dict(file=auditpath.name,sha256=sha(auditpath),audit=audit)
    for fi in row['native_render_indices']:
        png=folder/f'frame-{fi:04d}.png';assert png.exists(),str(png)
        cp=folder/(f'frame-{fi:04d}.render.camera.json'if c=='bread'else f'frame-{fi:04d}.camera.json');j=json.loads(cp.read_text())
        allowed=review.get('camera_receipt_history',{}).get(c,[])
        assert j['native_frame']==fi and j['camera_contract_sha256']in[calibsha,*allowed]and j['resolution']==[1280,720]
        assert j['environment']['contract_sha256']==sha(R/'common-environment.json') and j['environment']['table_landmark_error_px']<.005 and not j['environment']['pleated_geometry']
        assert j['samples']==(48 if c=='shoelace'else 96)and j['physics_steps']==0 and j['projection_error_px']<.002 and j['max_source_matrix_restore_error']<2e-6
        profile=contract['profiles'][0]
        for item in contract['profiles']:
            if fi>=item['native_start']:profile=item
        K=np.array(profile['K_panel']);K[:2]*=2;T=np.array(profile['camera_to_station_blender']);T[:3,3]+=contract['station_origin_in_display_world_m']
        assert abs(K-np.array(j['effective_K'])).max()<1e-6
        assert abs(T-np.array(j['camera_to_display_world'])).max()<2e-6
        assert abs(np.array(j['foreground_registration'])-contract['foreground_registration']).max()<1e-9
        with Image.open(png)as im:assert im.size==(1280,720);im.load()
        source_receipt=batch_audits[fi]if c in ['rope','cloth','shuffle']else json.loads(png.with_suffix('.json').read_text())
        receipts.append(dict(frame=fi,png_sha256=sha(png),camera_receipt=j,source_receipt=source_receipt,legacy_camera_fields_superseded_by_actual_camera_receipt=True))
    mapping=np.load(R/'mappings'/f'{c}.npz');native=mapping['native_render_state'];assert len(native)==900 and set(native.tolist())==set(row['native_render_indices'])
    temp=movie.with_suffix('.partial.mp4');log=dest/'encode.log'
    with log.open('w')as stderr:
        proc=subprocess.Popen([F,'-v','error','-y','-f','image2pipe','-framerate','30','-i','pipe:0','-an','-vf','setsar=1','-frames:v','900','-r','30','-c:v','libx264','-threads','2','-preset','fast','-crf','15','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)],stdin=subprocess.PIPE,stderr=stderr)
        try:
            for fi in native:proc.stdin.write((folder/f'frame-{fi:04d}.png').read_bytes())
            proc.stdin.close();assert proc.wait()==0
        except BaseException:proc.kill();raise
    check=subprocess.run([F,'-v','error','-i',str(temp),'-progress','pipe:1','-f','null','-'],capture_output=True,text=True);assert check.returncode==0 and not check.stderr.strip(),check.stderr
    frames=[int(l.split('=')[1])for l in check.stdout.splitlines()if l.startswith('frame=')];assert frames[-1]==900,frames
    temp.replace(movie);(dest/'all-source-receipts.json').write_text(json.dumps(receipts))
    report=dict(case=c,file=str(movie),sha256=sha(movie),frames=900,fps=30,resolution=[1280,720],duration_s=30,native_render_states=len(receipts),source_indices=native.tolist(),mapping_sha256=sha(R/'mappings'/f'{c}.npz'),camera_contract_sha256=calibsha,full_decode_passed=True,physics_steps=0,source_motion_modified=False,source_timing_modified=False,calibration='estimated from real recording; table-first registration; not hardware calibration',receipts_sha256=sha(dest/'all-source-receipts.json'),at=time.time())
    record.write_text(json.dumps(report,indent=2));return report
if __name__=='__main__':
    import sys
    rows=json.loads((R/'motion-lock.json').read_text())['cases']
    for row in rows:
        if len(sys.argv)>1 and row['case']!=sys.argv[1]:continue
        print(json.dumps(encode(row)),flush=True)
