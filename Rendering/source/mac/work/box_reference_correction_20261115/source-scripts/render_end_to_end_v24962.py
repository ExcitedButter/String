"""Saved native states only: full 1x lineage, no simulation or interpolation."""
import os
os.environ.setdefault('MUJOCO_GL','osmesa')
import copy,json,subprocess,time,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco,numpy as np,cv2,h5py
from h4d.io import atomic_json,file_record

R=Path(__file__).resolve().parents[1];out=R/'research/end_to_end_video24960'
manifest=json.loads((out/'source_lineage.json').read_text());segments=manifest['segments']
fps=30;end=manifest['native_window_s'][1]
requests=np.arange(int(np.floor(end*fps))+1)/fps
starts=np.array([s['start_s'] for s in segments]);cache=manifest['cache_eligible_frames']
cache_times=np.array([r['native_s']for r in cache]);cache_video=cv2.VideoCapture(manifest['cache_video'])
assert cache_video.isOpened()
cache_position=-1;cached_frame=None
current=None;renderer=None;data=None;model=None;source=None;source_data=None
trajectory=None;archive=None;last_archive=None;models={};mapping=[]
drawdir=out/'render_models';drawdir.mkdir(exist_ok=True)
template=ET.parse(R/'runtime/bundle_forward2640/model.xml').getroot()

def writer(path,height):
    return subprocess.Popen(['ffmpeg','-v','error','-nostdin','-f','rawvideo','-pix_fmt','bgr24','-s',f'1920x{height}','-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','19','-threads','2','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)

def setup(s):
    global current,renderer,data,model,source,source_data,trajectory,alpha,ghost,option
    run=Path(s['run'])
    if renderer is not None:renderer.close()
    source=mujoco.MjModel.from_binary_path(str(run/'native_model.mjb'));source_data=mujoco.MjData(source)
    tree=ET.parse(run/'model.xml');root=tree.getroot()
    existing={c.get('name')for c in root.iter('camera')}
    for cam in template.iter('camera'):
        if cam.get('name','').startswith('audit_') and cam.get('name')not in existing:root.find('worldbody').append(copy.deepcopy(cam))
    visual=root.find('visual')
    if visual is not None:root.remove(visual)
    root.append(copy.deepcopy(template.find('visual')))
    draw=drawdir/(run.name+'.xml');tree.write(draw,encoding='unicode')
    model=mujoco.MjModel.from_xml_path(str(draw))
    assert(model.nq,model.nv,model.ngeom)==(source.nq,source.nv,source.ngeom)
    fields=[]
    for name in dir(source):
        if not name.startswith(('body_','jnt_','dof_','geom_','mesh_','bvh_')):continue
        a=getattr(source,name);b=getattr(model,name)
        if isinstance(a,np.ndarray):
            assert a.shape==b.shape,name;b[:]=a;np.testing.assert_array_equal(a,b);fields.append(name)
    model.vis.global_.offwidth=640;model.vis.global_.offheight=360
    for g in range(model.ngeom):
        if model.geom(g).name.startswith('sharpa_')and model.geom(g).name.endswith('_elastomer'):model.geom_rgba[g]=model.geom('sharpa_left__left_index_DP').rgba
    data=mujoco.MjData(model);renderer=mujoco.Renderer(model,height=360,width=640)
    option=mujoco.MjvOption();option.geomgroup[:]=1;option.geomgroup[1]=0
    alpha=model.geom_rgba[:,3].copy();ghost=[i for i in range(model.ngeom)if model.body(int(model.geom_bodyid[i])).name.startswith('yam_')]
    trajectory=None
    if s.get('actual_trajectory'):
        with np.load(s['actual_trajectory'])as z:trajectory={k:z[k].copy()for k in ('time','qpos','qvel')}
    current=s['run'];models[current]=dict(model=file_record(run/'native_model.mjb'),exact_model_fields=fields)
    print('model',run.name,'native',s['start_s'],s['end_s'],flush=True)

def native_state(s,t):
    global archive,last_archive
    run=Path(s['run'])
    if s.get('archive'):
        chunk=min(5,max(0,int(t/.1+1e-6)));p=run/f'native_archive/chunk_{chunk:04d}.npz'
        if last_archive!=p:
            with np.load(p)as z:archive={k:z[k].copy()for k in ('loaded_sim_s','loaded_qpos')}
            last_archive=p
        k=int(np.argmin(abs(archive['loaded_sim_s']-t)))
        return archive['loaded_qpos'][k],dict(native_s=float(archive['loaded_sim_s'][k]),source=str(p),state_index=k)
    if trajectory is not None:
        k=int(np.argmin(abs(trajectory['time']-t)))
        return trajectory['qpos'][k],dict(native_s=float(trajectory['time'][k]),source=s['actual_trajectory'],state_index=k)
    k=int(round((t-s['full_run_window_s'][0])/.005))
    p=run/f'checkpoints/block_{k:04d}/planning_boundary.npz'
    if not p.exists():p=run/'terminal_boundary/planning_boundary.npz'
    with np.load(p)as z:mujoco.mj_setState(source,source_data,z['integration'],mujoco.mjtState.mjSTATE_INTEGRATION)
    assert abs(source_data.time-t)<.0051,(p,source_data.time,t)
    return source_data.qpos.copy(),dict(native_s=float(source_data.time),source=str(p),state_index=k)

video=out/'robot_full_original_speed_clean.mp4';process=writer(video,360);wall=time.time()
try:
    for i,t in enumerate(requests):
        s=segments[max(0,int(np.searchsorted(starts,t+1e-8,side='right')-1))]
        if 4.6-1e-8<=t<87.475-1e-8:
            k=int(np.argmin(abs(cache_times-t)));rec=cache[k];fi=rec['cache_frame']
            assert abs(rec['native_s']-t)<.04,(rec,t)
            assert fi>=cache_position
            while cache_position<fi:
                ok,cached_frame=cache_video.read();assert ok,(cache_position,fi);cache_position+=1
            frame=cached_frame
            row=dict(native_s=rec['native_s'],source=rec['source'],cache_frame=fi,cache_video=manifest['cache_video'],run=rec['run'],reused_render=True)
        else:
            if current!=s['run']:setup(s)
            q,row=native_state(s,t);data.qpos[:]=q
            mujoco.mj_kinematics(model,data);mujoco.mj_camlight(model,data)
            tiles=[]
            for camera in ('cam1','cam2','head'):
                model.geom_rgba[:,3]=alpha
                if camera=='cam2':model.geom_rgba[ghost,3]=.12
                renderer.update_scene(data,camera='audit_'+camera,scene_option=option)
                tiles.append(cv2.cvtColor(renderer.render(),cv2.COLOR_RGB2BGR))
            frame=np.hstack(tiles);row.update(run=s['run'],reused_render=False)
        process.stdin.write(frame.tobytes());mapping.append(dict(frame=i,video_s=float(t),requested_native_s=float(t),actual_execution=True,**row))
        if i in(0,len(requests)//2,len(requests)-1):assert cv2.imwrite(str(out/f'robot_frame_{i:04d}.jpg'),frame)
        if i%90==0:
            atomic_json(out/'progress.json',dict(stage='robot',frame=i,total=len(requests),elapsed_s=time.time()-wall,terminal=False));print('frame',i,len(requests),round(time.time()-wall,1),flush=True)
finally:
    process.stdin.close()
    rc=process.wait()
    if renderer is not None:renderer.close()
    cache_video.release()
assert rc==0 and len(mapping)==len(requests)
atomic_json(out/'frame_map.json',dict(frames=mapping),compact=True)
atomic_json(out/'render_models.json',models)

# Both rows play at their own true speed. The short human cycle finishes first
# and its final image is held; no retiming of robot or reference motion.
raw=Path('/nfs/turbo/coe-zmao/zhi_example/box');cameras=('cam1','cam2','head');origin=1791772339.577529
with h5py.File(raw/'episode.h5','r')as f:raw_times={c:f['observation/'+c+'_t'][:]-origin for c in cameras}
raw_caps={c:cv2.VideoCapture(str(raw/c/'rgb.mp4'))for c in cameras};raw_last={c:None for c in cameras};raw_frames={}
robot=cv2.VideoCapture(str(video));comparison=out/'ref_vs_robot_full_original_speed_clean.mp4';cp=writer(comparison,720)
refmap=[]
for i,t in enumerate(requests):
    ok,frame=robot.read();assert ok
    ref_t=min(180.,159.+t);tiles=[];record={}
    for c in cameras:
        k=int(np.argmin(abs(raw_times[c]-ref_t)))
        if raw_last[c]!=k:
            raw_caps[c].set(cv2.CAP_PROP_POS_FRAMES,k);ok,img=raw_caps[c].read();assert ok
            raw_frames[c]=cv2.resize(img,(640,360));raw_last[c]=k
        tiles.append(raw_frames[c]);record[c]=dict(frame=k,time_s=float(raw_times[c][k]))
    combined=np.vstack((np.hstack(tiles),frame));cp.stdin.write(combined.tobytes())
    if i in(0,len(requests)//2,len(requests)-1):assert cv2.imwrite(str(out/f'comparison_frame_{i:04d}.jpg'),combined)
    refmap.append(dict(frame=i,video_s=float(t),reference_requested_s=ref_t,reference_end_held=bool(159.+t>180.),raw=record))
    if i%300==0:atomic_json(out/'progress.json',dict(stage='comparison',frame=i,total=len(requests),terminal=False));print('comparison',i,flush=True)
cp.stdin.close();assert cp.wait()==0;robot.release()
for c in raw_caps.values():c.release()
atomic_json(out/'reference_frame_map.json',dict(reference_and_robot_clocks_independent=True,reference_window_s=[159.,180.],frames=refmap),compact=True)
decoded={}
for p,height in [(video,360),(comparison,720)]:
    cap=cv2.VideoCapture(str(p));count=0
    while True:
        ok,f=cap.read()
        if not ok:break
        assert f.shape==(height,1920,3);count+=1
    cap.release();assert count==len(mapping),(p,count,len(mapping));decoded[p.name]=count
events=manifest['manual_and_physics_events'];atomic_json(out/'manual_events.json',events)
atomic_json(out/'review.json',dict(robot=file_record(video),comparison=file_record(comparison),native_window_s=[0.,end],duration_s=len(mapping)/fps,fps=fps,frames=len(mapping),fully_decoded=decoded,actual_saved_states_only=True,native_steps=0,solver_calls=0,playback_speed=1.,no_pause_removed=True,no_state_interpolation=True,no_pixel_annotations=True,reference_clocks_independent=True,reference_window_s=[159.,180.],reference_final_frame_held=True,scope=manifest['scope'],task_success=False,terminal_lid_reopening_mm=4.438,terminal_hands_clear_s=4.325,source_lineage=file_record(out/'source_lineage.json'),frame_map=file_record(out/'frame_map.json'),manual_events=file_record(out/'manual_events.json')))
atomic_json(out/'progress.json',dict(stage='complete',frame=len(mapping),total=len(mapping),elapsed_s=time.time()-wall,terminal=True))
print('COMPLETE',video,comparison,flush=True)
