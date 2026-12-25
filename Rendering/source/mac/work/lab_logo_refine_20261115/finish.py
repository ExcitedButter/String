from pathlib import Path
import json,subprocess,hashlib,shutil,cv2,numpy as np,time,math
from PIL import Image,ImageDraw
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_logo_refine_20261115';OLD=W/'outputs/lab_seven_20261115';SIX=W/'outputs/lab_six_refine_20261114'
CASES=['rope','cloth','shuffle','bread','pipette','shoelace','box'];ROLES=['human','sim','real'];sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();cv2.setNumThreads(1)
C=O/'clips';C.mkdir(exist_ok=True);Q=O/'review';Q.mkdir(exist_ok=True)
def source_audit():
    j=json.loads((O/'native/cloth-estimated-head-camera.json').read_text());assert j['frames']==900 and j['cloth_vertex_count']==14948 and j['native_source_frame_count']==3865
    assert sha(O/'native/cloth-estimated-head-camera.mp4')==j['sha256']
    old=json.loads((SIX/'native/cloth-all-source-receipts.json').read_text());old={r['frame']:r for r in old};new=json.loads((O/'native/all-source-receipts.json').read_text());assert len(new)==len(old)==647
    for row in new:
        prior=old[row['frame']];a=row['source_receipt']['audit'];b=prior['source_receipt']['audit']
        for key in ['source_transform_sha256','source_deform_sha256','source_frame_count','display_translation_world_m']:assert a[key]==b[key],(row['frame'],key)
        assert a['max_deform_vertex_error_m']==0 and a['max_transform_matrix_error']<2e-6
        assert a['logo_palette_sha256']==sha(O/'native/selected-palette.json') and a['atlas_sha256']==sha(W/'outputs/lab_michigan_cse_20261031/michigan-cse-atlas.png')
        a=row['camera_receipt'];b=prior['camera_receipt']
        for key in ['effective_K','camera_to_display_world','foreground_registration','resolution','samples','camera_contract_sha256']:assert a[key]==b[key],(row['frame'],key)
        assert a['environment']['contract_sha256']==b['environment']['contract_sha256']and a['environment']['table_landmark_error_px']<.005
    assert j['source_indices']==json.loads((SIX/'native/cloth-estimated-head-camera.json').read_text())['source_indices']
    (O/'source-review.json').write_text(json.dumps(dict(passed=True,native_states=647,displayed_frames=900,all_geometry_and_pose_hashes_match_previous=True,all_camera_matrices_and_intrinsics_match_previous=True,all_source_time_indices_identical=True,atlas_pixels_alpha_and_uv_unchanged=True,cloth_source_shape=[3865,14948,3],physics_steps=0),indent=2))
def make_clip():
    native=O/'native/cloth-estimated-head-camera.mp4';H=np.array(json.loads((SIX/'clips/cloth-sim.json').read_text())['matrix']);out=C/'cloth-sim.mp4';cap=cv2.VideoCapture(str(native));assert cap.get(7)==900 and cap.get(5)==30
    p=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','960x540','-r','30','-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
    try:
        for i in range(900):
            ok,a=cap.read();assert ok;p.stdin.write(cv2.warpPerspective(a,H,(960,540),borderValue=(10,10,10)).tobytes())
        p.stdin.close();assert p.wait()==0
    finally:
        cap.release()
        if p.poll()is None:p.kill();p.wait()
    out.with_suffix('.json').write_text(json.dumps(dict(source=str(native),source_sha256=sha(native),sha256=sha(out),frames=900,fps=30,duration_s=30,matrix=H.tolist(),same_original_camera_and_frame_mapping=True,change='Shirt ink palette matched to actual recording; original atlas and physical geometry preserved'),indent=2))
def compose():
    src=json.loads((OLD/'sources-final.json').read_text())
    for row in src.values():
        for r in row.values():assert sha(r['file'])==r['sha256']
    src['cloth']['sim']=dict(file=str(C/'cloth-sim.mp4'),sha256=sha(C/'cloth-sim.mp4'));(O/'sources-final.json').write_text(json.dumps(src,indent=2))
    shutil.copy2(SIX/'cloth-layout.png',O/'cloth-layout.png')
    args=['ffmpeg','-v','error','-y','-filter_complex_threads','2','-loop','1','-framerate','30','-i',str(O/'cloth-layout.png')]
    for r in ROLES:args+=['-threads','1','-i',src['cloth'][r]['file']]
    g=[];previous='0:v'
    for j in range(3):g.append(f'[{previous}][{j+1}:v]overlay=24:{88+j*584}:shortest=1[a{j}]');previous=f'a{j}'
    args+=['-filter_complex',';'.join(g),'-map',f'[{previous}]','-an','-frames:v','900','-r','30','-c:v','libx264','-threads','3','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(O/'Cloth-Human-Simulation-Real.mp4')];subprocess.run(args,check=True)
    shutil.copy2(OLD/'overview-layout.png',O/'overview-layout.png');shutil.copy2(OLD/'overview.filter.txt',O/'overview.filter.txt')
    args=['ffmpeg','-v','error','-y','-filter_complex_threads','3','-loop','1','-framerate','30','-i',str(O/'overview-layout.png')]
    for r in ROLES:
        for c in CASES:args+=['-threads','1','-i',src[c][r]['file']]
    args+=['-filter_complex_script',str(O/'overview.filter.txt'),'-map','[overview]','-an','-frames:v','900','-r','30','-c:v','libx264','-threads','4','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart','-progress',str(O/'overview.progress'),str(O/'Human-Simulation-Real-7Cases.mp4')];subprocess.run(args,check=True)
    return src
def verify(src):
    files=[]
    for p in [O/'native/cloth-estimated-head-camera.mp4',C/'cloth-sim.mp4',O/'Cloth-Human-Simulation-Real.mp4',O/'Human-Simulation-Real-7Cases.mp4']:
        cap=cv2.VideoCapture(str(p));width,height=int(cap.get(3)),int(cap.get(4));assert cap.get(7)==900 and cap.get(5)==30;cap.release();subprocess.run(['ffmpeg','-v','error','-xerror','-threads','2','-i',str(p),'-f','null','-'],check=True,capture_output=True);files.append(dict(file=str(p),sha256=sha(p),frames=900,fps=30,duration_s=30,width=width,height=height,full_decode_passed=True))
    original=json.loads((OLD/'sources-final.json').read_text());unchanged=[]
    for c in CASES:
        for r in ROLES:
            if (c,r)==('cloth','sim'):continue
            assert src[c][r]==original[c][r]and sha(src[c][r]['file'])==src[c][r]['sha256'];unchanged.append(c+'/'+r)
    cap=cv2.VideoCapture(str(C/'cloth-sim.mp4'));small=[];mad=[];means=[];prior=None
    for i in range(900):
        ok,a=cap.read();assert ok;x=cv2.resize(a,(320,180)).astype(np.int16);small.append(x.astype(np.uint8));means.append(float(x.mean()));mad.append(0 if prior is None else float(abs(x-prior).mean()));prior=x
    cap.release();assert min(means)>10;ids=sorted(set([0,100,150,210,245,300,450,690,840,899,*[k for i in np.argsort(mad)[-5:]for k in range(max(0,i-1),min(900,i+2))]]))
    sheet=Image.new('RGB',(1440,292*math.ceil(len(ids)/3)),(242,243,245));draw=ImageDraw.Draw(sheet)
    for j,i in enumerate(ids):
        x=j%3*480;y=j//3*292;im=Image.fromarray(cv2.cvtColor(small[i],cv2.COLOR_BGR2RGB)).resize((480,270));sheet.paste(im,(x,y+22));draw.text((x+5,y+4),f'cloth f{i} {i/30:.2f}s MAD{mad[i]:.2f}',fill='black')
    sheet.save(Q/'cloth-motion-review.jpg',quality=95)
    errs=[];caps={(c,r):cv2.VideoCapture(src[c][r]['file'])for c in CASES for r in ROLES};cap=cv2.VideoCapture(str(O/'Human-Simulation-Real-7Cases.mp4'))
    for fi in [0,60,210,450,690,840,899]:
        cap.set(1,fi);ok,a=cap.read();assert ok
        for k,c in enumerate(CASES):
            for j,r in enumerate(ROLES):
                cc=caps[c,r];cc.set(1,fi);ok,b=cc.read();assert ok;e=cv2.resize(b,(624,350),interpolation=cv2.INTER_LANCZOS4);roi=a[94+j*416:444+j*416,32+k*632:656+k*632];err=float(abs(roi.astype(np.int16)-e.astype(np.int16)).mean());assert err<7,(c,r,fi,err);errs.append(err)
        cv2.imwrite(str(Q/f'overview-{fi:03d}.jpg'),a)
        if fi==450:cv2.imwrite(str(O/'poster.jpg'),a)
    cap.release()
    for cc in caps.values():cc.release()
    report=dict(passed=True,files=files,source_receipt_audit_passed=True,twenty_other_source_streams_byte_identical=unchanged,all21streams30seconds=True,overview_roi_checks=len(errs),maximum_ROI_MAE=max(errs),newest_pipette_preserved=True,matching_beige_plates_preserved=True,purple_sim_laces_preserved=True,full_original_box_preserved=True,cloth_motion_keyframes=ids,cloth_max_adjacent_MAD=max(mad),visual_review_pending=True,at=time.time());(O/'verification.json').write_text(json.dumps(report,indent=2))
def page():
    def video(name,extra=''):
        return '<video controls muted playsinline preload="auto" '+extra+' src="'+name+'?v='+sha(O/name)[:16]+'"></video>'
    name='Human-Simulation-Real-7Cases.mp4'
    content='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Human → Simulation → Real robot</title><style>body{font-family:system-ui;background:#f4f6fa;color:#111b2b;max-width:1800px;margin:28px auto;padding:0 24px}video{width:100%;display:block;background:#111;border-radius:8px}a{color:#245e9a}p{line-height:1.6}.grid{display:grid;grid-template-columns:1fr 1fr;gap:24px;margin-top:28px}.grid video{max-height:700px;object-fit:contain}article{min-width:0}h2{font-size:20px}</style><h1>Human → Simulation → Real robot</h1><p>七组同时播放，统一 30 秒。上排人类，中排 Lab 仿真，下排真机。</p>'+video(name,'poster="poster.jpg"')+'<p><a download href="'+name+'">下载七联视频</a></p><div class="grid"><article><h2>衣服单项</h2>'+video('Cloth-Human-Simulation-Real.mp4')+'</article><article><h2>衣服 Lab</h2>'+video('clips/cloth-sim.mp4')+'</article></div><p><a href="/outputs/lab_seven_20261115/pretty-index.html">Pretty renders</a> · <a href="/outputs/air_neutral_hold_20261115/index.html">Paper plane</a></p><p>印花颜色按实拍衣服调整。仿真视角为依据实拍估计配准，保留各项原动作和当前展示节奏。</p></html>'
    (O/'index.html').write_text(content)
if __name__=='__main__':
    source_audit();print('647 source, camera, palette and timing receipts passed',flush=True);make_clip();src=compose();verify(src);page();print('READY_FOR_ACTUAL_VISUAL_REVIEW',flush=True)
