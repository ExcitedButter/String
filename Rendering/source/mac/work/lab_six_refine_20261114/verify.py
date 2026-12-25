from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import json,subprocess,hashlib,time,cv2,numpy as np
from PIL import Image
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';OLD=W/'outputs/human_sim_real_20261113';CASES=['rope','cloth','shuffle','bread','pipette','shoelace'];ROLES=['human','sim','real'];PICKS=[0,60,210,450,690,840,899]
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def video(path,w,h):
    c=cv2.VideoCapture(str(path));info=dict(frames=int(c.get(cv2.CAP_PROP_FRAME_COUNT)),fps=c.get(cv2.CAP_PROP_FPS),width=int(c.get(3)),height=int(c.get(4)));c.release();assert info==dict(frames=900,fps=30.,width=w,height=h),info
    subprocess.run(['ffmpeg','-v','error','-xerror','-threads','1','-i',str(path),'-f','null','-'],capture_output=True,check=True)
    return dict(file=str(path),sha256=sha(path),full_decode=True,**info)
def sample(path,n):
    cap=cv2.VideoCapture(str(path));cap.set(cv2.CAP_PROP_POS_FRAMES,n);ok,im=cap.read();cap.release();assert ok,(path,n);return im
def check_sim(row):
    c=row['case'];p=O/'clips'/f'{c}-sim.mp4';rec=json.loads(p.with_suffix('.json').read_text());assert sha(rec['source'])==rec['source_sha256'];assert np.max(abs(np.array(rec['matrix'])-row['new_sim_display_transform']))==0
    native=O/'native'/f'{c}-estimated-head-camera.mp4';report=json.loads(native.with_suffix('.json').read_text());mapping=np.load(row['mapping_file']);assert mapping['native_render_state'].tolist()==report['source_indices'];assert sha(row['mapping_file'])==row['mapping_sha256']
    errors=[]
    for n in PICKS:
        a=sample(native,n);expected=cv2.warpPerspective(a,np.array(row['new_sim_display_transform']),(960,540),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(10,10,10));actual=sample(p,n);error=float(abs(actual.astype(np.int16)-expected.astype(np.int16)).mean());assert error<6,(c,n,error);errors.append(error)
    check=video(p,960,540);check.update(matches_frozen_case_mapping=True,same_display_transform_as_real=not bool(row.get('new_real_source')),same_display_table_target_as_real=True,max_display_transform_mae=max(errors));return check
def main():
    rows=json.loads((O/'motion-lock.json').read_text())['cases'];reuse=[]
    replacement=json.loads((O/'pipette-replacement.json').read_text())if(O/'pipette-replacement.json').exists()else None
    for row in rows:
        for role in ['real']:
            old=row['previous_comparison_streams'][role];p=O/'clips'/f'{row["case"]}-{role}.mp4';assert sha(p)==old['sha256']==sha(old['file'])
            changed=bool(row.get('authorized_pipette_replacement'));assert not changed or row['case']=='pipette'
            if changed:
                assert replacement and replacement['other_five_motion_rows_identical'] and not replacement['human_real_pouring_fabricated']
                original=replacement.get('new_real_source',replacement['original_real']);assert sha(original['file'])==original['sha256']
                for n in PICKS:
                    if replacement.get('new_real_source'):
                        q=np.load(original['source_indices_file']);expected=sample(original['file'],q[n]);expected=cv2.warpPerspective(expected,np.array(original['matrix_source_pixels_to_output']),(960,540),flags=cv2.INTER_LINEAR,borderValue=(10,10,10))
                    else:expected=sample(original['file'],replacement['real_previous_display_indices'][n])
                    actual=sample(p,n);assert abs(expected.astype(np.int16)-actual.astype(np.int16)).mean()<6
            reuse.append(dict(case=row['case'],role=role,sha256=sha(p),bit_identical_to_previous_accepted_stream=not changed,user_authorized_pipette_retime=changed))
    human=[]
    for row in rows:
        c=row['case'];p=O/'clips'/f'{c}-human.mp4';rec=json.loads(p.with_suffix('.json').read_text());prior=json.loads((OLD/'clips'/f'{c}-human.json').read_text());picks=np.load(rec['source_indices_file']);oldpicks=np.load(OLD/'clips'/f'{c}-human-source-indices.npy')
        changed=bool(row.get('authorized_pipette_replacement'));assert not changed or(c=='pipette'and replacement and rec.get('user_authorized_retime'))
        expected_picks=oldpicks[np.asarray(replacement['human_previous_display_indices'])]if changed else oldpicks
        assert np.array_equal(picks,expected_picks)and sha(rec['source'])==rec['source_sha256']==prior['source_sha256'];human.append(video(p,960,540))
        assert bool(rec['source_times_modified'])==changed and .97<rec['anisotropy']<1.03
        cap=cv2.VideoCapture(rec['source']);errs=[]
        for n in PICKS:
            cap.set(1,int(picks[n]));ok,a=cap.read();assert ok
            expected=cv2.warpPerspective(a,np.array(rec['matrix_source_pixels_to_output']),(960,540),flags=cv2.INTER_LINEAR,borderValue=(10,10,10));actual=sample(p,n);err=float(abs(actual.astype(np.int16)-expected.astype(np.int16)).mean());assert err<6,(c,n,err);errs.append(err)
        cap.release();human[-1].update(exact_original_frame_map=not changed,user_authorized_pipette_retime=changed,max_source_warp_mae=max(errs))
    with ThreadPoolExecutor(max_workers=3)as pool:sims=list(pool.map(check_sim,rows))
    files=[(O/'Human-Simulation-Real-6Cases.mp4',3840,1280)]+[(O/f'{c.capitalize()}-Human-Simulation-Real.mp4',1008,1808)for c in CASES]
    with ThreadPoolExecutor(max_workers=3)as pool:finals=list(pool.map(lambda v:video(*v),files))
    errors=[]
    for n in PICKS:
        grid=sample(files[0][0],n)
        for y,role in zip([94,510,926],ROLES):
            for k,c in enumerate(CASES):
                im=sample(O/'clips'/f'{c}-{role}.mp4',n);expected=cv2.resize(im,(624,350),interpolation=cv2.INTER_LANCZOS4);roi=grid[y:y+350,28+632*k:28+632*k+624];err=float(abs(expected.astype(np.int16)-roi.astype(np.int16)).mean());assert err<7,(c,role,n,err);errors.append(err)
        Image.fromarray(cv2.cvtColor(grid,cv2.COLOR_BGR2RGB)).resize((1920,640)).save(O/f'final-overview-{n:03d}.jpg',quality=94)
        if n==450:Image.fromarray(cv2.cvtColor(grid,cv2.COLOR_BGR2RGB)).save(O/'poster.jpg',quality=94)
    report=dict(passed=True,at=time.time(),scope='full decodes, preserved case maps and five human/real timelines; explicit pipette replacement and retiming, shared display transform and final placement; separate full visual/browser review required',unchanged_real=reuse,new_human=human,new_sim=sims,finals=finals,overview_roi_samples=len(errors),max_overview_roi_mae=max(errors),visual_review_pending=True)
    (O/'verification.json').write_text(json.dumps(report,indent=2));print('Verified seven final videos, six new simulations, five unchanged Real streams, authorized pipette retiming and six fixed Human crops')
if __name__=='__main__':main()
