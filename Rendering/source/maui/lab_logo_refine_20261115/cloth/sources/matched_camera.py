"""Camera-only override at the final render boundary; no task state edits."""
import json,os,hashlib,time
from pathlib import Path
import numpy as np,bpy
from mathutils import Matrix,Vector
from bpy_extras.object_utils import world_to_camera_view

def render(scene,camera,fi,operation):
    path=Path(os.environ['MATCH_CAMERA']);spec=json.loads(path.read_text())
    profile=spec['profiles'][0]
    for item in spec['profiles']:
        if fi>=item['native_start']:profile=item
    w=int(os.environ.get('MATCH_WIDTH',1280));h=w*9//16
    scene.render.resolution_x=w;scene.render.resolution_y=h;scene.render.resolution_percentage=100
    scene.render.threads=int(os.environ.get('MATCH_THREADS',4))
    scene.cycles.samples=int(os.environ.get('MATCH_SAMPLES',48))
    if os.environ.get('MATCH_DEVICE')=='CPU':scene.cycles.device='CPU';scene.cycles.denoising_use_gpu=False
    K=np.array(profile['K_panel'],float);K[0]*=w/640;K[1]*=h/360
    T=np.array(profile['camera_to_station_blender'],float);T[:3,3]+=spec['station_origin_in_display_world_m']
    camera.matrix_world=Matrix(T.tolist());cd=camera.data
    fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2]
    # Blender clamps both pixel-aspect properties to >=1. Keep the ratio exact
    # when a recorder has horizontally squeezed the source view.
    scene.render.pixel_aspect_x=float(max(1,fy/fx));scene.render.pixel_aspect_y=float(max(1,fx/fy))
    cd.sensor_fit='HORIZONTAL';cd.sensor_width=36.;cd.lens=float(fx*36/w)
    cd.shift_x=float((w/2-cx)/w);cd.shift_y=float((cy-h/2)*(fx/fy)/w)
    bpy.context.view_layer.update();errors=[]
    for q in [(0,0,1),(.12,.08,1.1),(-.14,.16,1.4)]:
        q=np.array(q);point=camera.matrix_world@Vector((q[0],-q[1],-q[2]));ndc=world_to_camera_view(scene,camera,point)
        errors.append(float(abs(np.array([ndc.x*w,(1-ndc.y)*h])-(K@q)[:2]/q[2]).max()))
    assert max(errors)<.002,errors
    environment_audit=__import__('unified_environment').build(scene,camera,K,T,spec,w,h)
    before={o.name:np.array(o.matrix_world).copy()for o in scene.objects if o.type in ['MESH','CURVE']}
    registration=np.array(spec.get('foreground_registration',np.eye(4)),float)
    def depth(ob):
        d=0
        while ob.parent is not None:d+=1;ob=ob.parent
        return d
    foreground=sorted([scene.objects[n]for n in before if not scene.objects[n].get('matched_static_environment',False)],key=depth)
    for ob in foreground:ob.matrix_world=Matrix((registration@before[ob.name]).tolist())
    start=time.time()
    try:result=operation(write_still=True)
    finally:
        for ob in foreground:ob.matrix_world=Matrix(before[ob.name].tolist())
    err=max((float(abs(np.array(scene.objects[n].matrix_world)-p).max())for n,p in before.items()),default=0.)
    assert err<2e-6,err
    dst=Path(scene.render.filepath);receipt=dst.with_suffix('.camera.json')
    receipt.write_text(json.dumps(dict(environment=environment_audit,native_frame=int(fi),case=spec['case'],camera_contract_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),camera_to_display_world=T.tolist(),effective_K=K.tolist(),resolution=[w,h],samples=scene.cycles.samples,profile=profile['name'],calibration_kind='estimated_from_real_recording',projection_error_px=max(errors),foreground_registration=registration.tolist(),relative_task_motion_modified=False,max_source_matrix_restore_error=err,physics_steps=0,device=scene.cycles.device,elapsed_s=time.time()-start)))
    return result
