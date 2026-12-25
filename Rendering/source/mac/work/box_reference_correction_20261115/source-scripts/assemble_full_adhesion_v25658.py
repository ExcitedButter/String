"""Reuse the verified complete prefix and exact same-state adhesive finish."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import copy, getpass, json, os, shutil, subprocess
os.environ['OPENCV_FFMPEG_CAPTURE_OPTIONS']='threads;2'
import cv2
import numpy as np
from h4d.io import atomic_json, file_record, verify_record
from recovered_receipts_v9148 import require_completed

R=Path(__file__).resolve().parents[1]
base=R/'research/end_to_end_same_model25489'
tail=R/'research/adhesion_release_clean25651'
out=R/'research/end_to_end_adhesion25659';out.mkdir(exist_ok=False)
def read(p):return json.loads(p.read_text())
br,tr=read(base/'review.json'),read(tail/'review.json')
assert br['full_decode_passed'] and tr['all_frames_decoded']
assert br['playback_speed']==tr['playback_speed']==1
require_completed(R/'research/adhesion_actual25650_run')
result=read(R/'research/adhesion_result25652/review.json')
assert result['authorized_simplified_release_passed']
bm,tm=read(base/'frame_map.json')['frames'],read(tail/'frame_map.json')['frames']
cut=next(i for i,r in enumerate(bm) if abs(r['native_s']-tm[0]['native_s'])<1e-8)
assert cut==4379
for i in range(7):assert abs(bm[cut+i]['native_s']-tm[i]['native_s'])<1e-8

old_proof=read(R/'research/same_model_release_clean25488/review.json')['prefix_proof']
def shared(proofs):
    return next(p for p in proofs if 'passive_backwall_press_actual25477_run' in p['prefix']['path'])
a,b=shared(old_proof),shared(tr['prefix_proof'])
assert a['prefix']==b['prefix'] and a['exact_qpos_qvel_boundary_equal'] and b['exact_qpos_qvel_boundary_equal']
verify_record(a['prefix'])
for proof in tr['prefix_proof']:
    assert proof['exact_qpos_qvel_boundary_equal'];verify_record(proof['prefix'])

fps=30;total=cut+len(tm);offset=cut/fps
frames=copy.deepcopy(bm[:cut]);held_raw=copy.deepcopy(bm[cut-1]['raw'])
for i,row in enumerate(tm):
    r=copy.deepcopy(row)
    r.update(frame=cut+i,video_s=(cut+i)/fps,reused_render=str(tail),suffix_video_s=i/fps,
             raw=held_raw,reference_end_held=True,reference_requested_s=178.,
             reference_note='Continue the already-held178s reference frame; do not replay175-178s.')
    frames.append(r)
times=np.array([r['native_s'] for r in frames])
assert len(frames)==4611 and np.all(np.diff(times)>=0)
# The archived prefix already contains nearest-state holds at15 frames in
# its more sparsely sampled52s/83s passages. Preserve that exact footage and
# mapping; do not delete holds or claim denser historical observations.
np.testing.assert_array_equal(times[:cut],[r['native_s'] for r in bm[:cut]])
new_intervals=np.diff(times[cut-1:])
assert np.all(new_intervals>0) and new_intervals.max()<=1/fps+.005
inherited_holds=int(np.count_nonzero(np.diff(times[:cut])==0))
assert abs(times[-1]-153.6700000007422)<1e-8
atomic_json(out/'frame_map.json',dict(frames=frames),compact=True)

events=[copy.deepcopy(e) for e in read(base/'manual_events.json')
        if e.get('native_s') is None or e['native_s']<tm[0]['native_s']-1e-8]
for event in read(tail/'manual_events.json'):
    if event.get('native_s') is None or event['native_s']<tm[0]['native_s']-1e-8:continue
    e=copy.deepcopy(event);e['video_s']=offset+(e['native_s']-tm[0]['native_s']);events.append(e)
events.sort(key=lambda e:-1 if e.get('video_s') is None else e['video_s'])
atomic_json(out/'manual_events.json',events)

cap=cv2.VideoCapture(str(base/'ref_vs_robot_full_original_speed_clean.mp4'))
cap.set(cv2.CAP_PROP_POS_FRAMES,cut-1);ok,frame=cap.read();cap.release()
assert ok and frame.shape==(720,1920,3)
hold=out/'reference_final_hold.png';assert cv2.imwrite(str(hold),frame[:360])

def run(command,label):
    shutil.copyfile('/nfs/turbo/coe-zmao/hymanzzs/Sia/example.sh',R/'runtime/current_resources_example.txt')
    subprocess.run(['squeue','-u',getpass.getuser(),'-h','-o','%.10i %.8T %.10L %.10R'],check=True)
    with (out/(label+'.log')).open('w') as log:
        subprocess.run(command,cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True)

def encode(comparison):
    name='ref_vs_robot_full_original_speed_clean.mp4' if comparison else 'robot_full_original_speed_clean.mp4'
    command=['ffmpeg','-v','error','-nostdin','-threads','2','-i',str(base/name),
             '-threads','2','-i',str(tail/'actual_original_speed_clean.mp4')]
    graph=f'[0:v]trim=end_frame={cut},setpts=N/(30*TB)[p];[1:v]setpts=N/(30*TB)[r];'
    if comparison:
        command+=['-loop','1','-framerate','30','-i',str(hold)]
        graph+=f'[2:v]trim=end_frame={len(tm)},setpts=N/(30*TB)[h];[h][r]vstack=shortest=1[s];[p][s]concat=n=2:v=1:a=0[v]'
    else:graph+='[p][r]concat=n=2:v=1:a=0[v]'
    command+=['-filter_complex_threads','1','-filter_complex',graph,'-map','[v]',
              '-an','-frames:v',str(total),'-c:v','libx264','-preset','veryfast','-crf','18',
              '-threads','2','-pix_fmt','yuv420p','-r','30','-fps_mode','cfr',
              '-video_track_timescale','30000','-movflags','+faststart',str(out/name)]
    run(command,name)
    cap=cv2.VideoCapture(str(out/name));count=0;height=720 if comparison else 360
    while True:
        ok,frame=cap.read()
        if not ok:break
        assert frame.shape==(height,1920,3)
        if not comparison and count in (0,cut-1,cut,cut+96,total-1):
            assert cv2.imwrite(str(out/f'robot_frame_{count:04d}.jpg'),frame)
        count+=1
    cap.release();assert count==total,(name,count,total)
    probe=json.loads(subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0',
        '-show_entries','stream=avg_frame_rate,nb_frames,width,height:format=duration','-of','json',str(out/name)]))
    assert probe['streams'][0]['avg_frame_rate']=='30/1'
    assert int(probe['streams'][0]['nb_frames'])==total
    assert abs(float(probe['format']['duration'])-total/30)<1e-5
    return name,dict(file=file_record(out/name),probe=probe,full_decode_passed=True)

atomic_json(out/'progress.json',dict(phase='encoding_full_actual',terminal=False,frames=total))
with ThreadPoolExecutor(max_workers=2) as ex:
    results=list(ex.map(encode,[False,True]))
lineage=dict(prefix_manifest=file_record(base/'source_lineage.json'),prefix_review=file_record(base/'review.json'),
    suffix_review=file_record(tail/'review.json'),prefix_frames=cut,suffix_frames=len(tm),
    replacement_native_start_s=tm[0]['native_s'],identical_overlap_frame_count=7,
    common_actual_state_proof=a,suffix_exact_state_joins=tr['prefix_proof'],
    discarded_old_release='same_model_release_actual25485_run is NOT included after the branch point',
    initialized_events=file_record(out/'manual_events.json'),
    no_new_simulation=True,no_pose_interpolation=True,no_deleted_pauses=True,
    inherited_nearest_state_hold_frames=inherited_holds,new_hold_frames=0)
atomic_json(out/'source_lineage.json',lineage)
atomic_json(out/'review.json',dict(videos=dict(results),frames=total,duration_s=total/30,
    native_window_s=[float(times[0]),float(times[-1])],playback_speed=1.,fps=30,
    actual_saved_states_only=True,no_annotations=True,no_deleted_pauses=True,
    exact_native_join_qpos_and_qvel=True,all_frames_decoded=True,
    frame_index_PTS_prevents_mixed_timebase_duplicates=True,
    inherited_nearest_state_hold_frames=inherited_holds,new_hold_frames=0,
    reference_after_splice_is_held_at_178s=True,
    adhesive_assisted_finish=True,friction_only_success=False,
    glue_activation_video_s=offset+3.2,
    release_review=file_record(R/'research/adhesion_result25652/review.json'),
    clearance_review=file_record(R/'research/adhesion_result25652/clearance_review25654.json')))
(out/'README.txt').write_text(
    '完整实际执行：0–153.670秒，原速30fps，共4611帧，成片153.7秒。\n'
    '包含完整前段、卷边侧锁、落桌、合盖插耳、按授权粘连、双手撤离及稳定保持。无标注、不剪停顿、不加速。\n'
    '约149.17秒（2:29）启用圆耳E与翻边F粘连；末段保持依赖该授权简化。\n'
    '人工归耳、上板初始化、理想侧锁和模型变更见manual_events.json；不称为全程无人工初始化或纯摩擦闭锁。\n'
    '对照版末段延续已到178秒的ref末帧；实际机器人视频仍按原速继续。\n')
atomic_json(out/'progress.json',dict(phase='complete',terminal=True,frames=total))
for name,_ in results:print(out/name,flush=True)
