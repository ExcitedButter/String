"""Uncut1x verified faster-table candidate ancestry, saved integration states and exact model per run.

No predicted motion, interpolation, deleted waits or speed changes. Manual
events have a separate subtitle track/ledger; the video pixels stay clean.
"""
import json,subprocess
from pathlib import Path
import mujoco_egl_compat
import mujoco,numpy as np,cv2
from h4d.io import atomic_json,file_record
from render_exact_geometry_v16164 import render_model
import argparse
ap=argparse.ArgumentParser();ap.add_argument('--output',required=True);ap.add_argument('runs',nargs='+');args=ap.parse_args()
R=Path(__file__).resolve().parents[1];out=R/args.output;out.mkdir(exist_ok=False)
available={};manual=[];previous_run=None;previous_end=None
for name in args.runs:
    run=R/name;review=json.loads((run/'review.json').read_text())
    from recovered_receipts_v9148 import require_completed
    require_completed(run)
    assert review['complete_restart_command_verified']and review['complete_native_repeat_bitwise']and all(v['passed']for v in review['independent_checks'])
    start,end=review['window_s'];steps=round((end-start)/.005)
    identity=json.loads((run/'executor_identity.json').read_text())
    if previous_run is not None:
        assert Path(identity['source_boundary'])==previous_run/'terminal_boundary'
        assert abs(start-previous_end)<1e-8
    else:
        join=json.loads((run/'join_review.json').read_text())
        if 'explicit_counterfactual_layout'in join:
            manual.append(dict(native_s=start,event='Authorized initial planar layout counterfactual; not a physical move from the unshifted prefix',details=join['explicit_counterfactual_layout']))
    for ix in np.rint(np.linspace(0,steps,round((end-start)*30)+1)).astype(int):
        p=run/'terminal_boundary/planning_boundary.npz'if ix==steps else run/f'checkpoints/block_{ix:04d}/planning_boundary.npz'
        assert p.exists(),p
        available[start+ix*.005]=(p,run)
    previous_run=run;previous_end=end
times=np.array(sorted(available));start,end=times[0],times[-1]
fps=30;requests=start+np.arange(int(np.floor((end-start)*fps))+1)/fps
video=out/'actual_full_original_speed_clean.mp4'
proc=subprocess.Popen(['ffmpeg','-v','error','-nostdin','-f','rawvideo','-pix_fmt','bgr24','-s','1920x360','-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','19','-threads','2','-pix_fmt','yuv420p','-movflags','+faststart',str(video)],stdin=subprocess.PIPE)
current=None;ren=None;mapping=[];metrics=[];models={};model_fields={}
for index,t in enumerate(requests):
    k=int(np.argmin(abs(times-t)));p,run=available[times[k]]
    if run!=current:
        if ren is not None:ren.close()
        modelpath=run/'native_model.mjb'
        if not modelpath.exists():modelpath=run/'model.mjb'
        sm=mujoco.MjModel.from_binary_path(str(modelpath));sd=mujoco.MjData(sm)
        m,fields=render_model(modelpath);d=mujoco.MjData(m)
        for gi in range(m.ngeom):
            if m.geom(gi).name.startswith('sharpa_')and m.geom(gi).name.endswith('_elastomer'):m.geom_rgba[gi]=m.geom('sharpa_left__left_index_DP').rgba
        ren=mujoco.Renderer(m,height=360,width=640);opt=mujoco.MjvOption();opt.geomgroup[:]=1;opt.geomgroup[1]=0
        alpha=m.geom_rgba[:,3].copy();ghost=[i for i in range(m.ngeom)if m.body(int(m.geom_bodyid[i])).name.startswith('yam_')]
        current=run;models[str(run)]=file_record(modelpath);model_fields[str(run)]=fields
        folds=[m.joint('hinge_'+name).qposadr[0]for name in('frontwall','backwall','lid','tuck','left_wall','left_rollover','right_wall','right_rollover')]
    with np.load(p)as z:mujoco.mj_setState(sm,sd,z['integration'],mujoco.mjtState.mjSTATE_INTEGRATION)
    d.qpos[:]=sd.qpos;mujoco.mj_kinematics(m,d);mujoco.mj_camlight(m,d)
    tiles=[]
    for camera in('cam1','cam2','head'):
        m.geom_rgba[:,3]=alpha
        if camera=='cam2':m.geom_rgba[ghost,3]=.12
        ren.update_scene(d,camera='audit_'+camera,scene_option=opt);tiles.append(cv2.cvtColor(ren.render(),cv2.COLOR_RGB2BGR))
    frame=np.hstack(tiles);proc.stdin.write(frame.tobytes())
    if index%300==0:cv2.imwrite(str(out/f'frame_{index:04d}.jpg'),frame)
    if index==len(requests)-1:cv2.imwrite(str(out/'final_frame.jpg'),frame)
    mapping.append(dict(frame=index,video_s=index/fps,requested_native_s=float(t),native_s=float(sd.time),source=str(p),actual_execution=True))
    ar=d.xmat[m.body('base').id].reshape(3,3)
    metrics.append(dict(video_s=index/fps,native_s=float(sd.time),run=str(run.relative_to(R)),A_deg=float(np.degrees(np.arccos(np.clip(ar[2,2],-1,1)))),A_position_m=d.xpos[m.body('base').id].tolist(),folds_deg=np.degrees(d.qpos[folds]).tolist(),robot_max_joint_speed_deg_s=float(np.degrees(np.max(abs(sd.qvel[20:]))))))
    if index%60==0:atomic_json(out/'progress.json',dict(frame=index,total=len(requests),terminal=False));print(index,len(requests),flush=True)
proc.stdin.close();assert proc.wait()==0;ren.close()
def stamp(t):
    ms=round(t*1000);h,ms=divmod(ms,3600000);minute,ms=divmod(ms,60000);sec,ms=divmod(ms,1000);return f'{h:02}:{minute:02}:{sec:02},{ms:03}'
sub=[]
for i,event in enumerate(manual):
    when=event['native_s']-start;event['video_s']=when
    sub.append(f'{i+1}\n{stamp(when)} --> {stamp(when+2)}\n{event["event"]}; not robot insertion.\n')
(out/'manual_events.srt').write_text('\n'.join(sub))
atomic_json(out/'manual_events.json',manual);atomic_json(out/'frame_map.json',dict(frames=mapping),compact=True)
atomic_json(out/'kinematic_phase_samples.json',dict(fold_order=['U','B','lid','tuck','left_C','left_F','right_C','right_F'],samples=metrics),compact=True)
cap=cv2.VideoCapture(str(video));n=0
while True:
    ok,frame=cap.read()
    if not ok:break
    assert frame.shape==(360,1920,3);n+=1
cap.release();assert n==len(mapping)
atomic_json(out/'review.json',dict(video=file_record(video),frames=n,fps=fps,playback_speed=1.,native_window_s=[float(start),float(end)],duration_s=n/fps,no_cut_pauses=True,no_interpolation=True,actual_execution_only=True,prediction_only=False,models=models,exact_model_fields=model_fields,manual_initializations=manual,subtitle=file_record(out/'manual_events.srt'),no_pixel_annotations=True,task_success=False,scope='Uncut original-speed actual segment only. Declared initial layout at frame0, no unshifted prefix splicing. Model18938 connected-ear/artificial-initialization ancestry retained. This clip is not complete-table, closed-lid or final-release proof.',native_steps=0,solver_calls=0))
atomic_json(out/'progress.json',dict(frame=n,total=n,terminal=True));print(video,flush=True)
