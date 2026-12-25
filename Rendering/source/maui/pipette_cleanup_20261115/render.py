from pathlib import Path
import argparse,json,hashlib,math,time,os
import numpy as np,bpy
from mathutils import Matrix,Vector
ap=argparse.ArgumentParser();ap.add_argument('--root',required=True);ap.add_argument('--look',choices=['lab','pretty'],required=True);ap.add_argument('--frames',default='0,210,450,990,1440,1830,1980');ap.add_argument('--width',type=int,default=1280);ap.add_argument('--height',type=int,default=720);ap.add_argument('--samples',type=int,default=96);ap.add_argument('--out');ap.add_argument('--cup-mode',choices=['nominal','original-volume'],default='nominal');ap.add_argument('--camera-index',type=int,default=1);a=ap.parse_args();root=Path(a.root);out=Path(a.out) if a.out else root/a.look;out.mkdir(parents=True,exist_ok=True);z=np.load(root/'scene/scene.npz');info=json.loads((root/'scene/scene.json').read_text());poses=z['poses'];source_poses_sha=hashlib.sha256(np.ascontiguousarray(poses).tobytes()).hexdigest();assert source_poses_sha==info['poses_sha256'];keep=[i for i,g in enumerate(info['parts'])if g['body'] not in ['beaker','waste']];info['parts']=[info['parts'][i]for i in keep];poses=poses[:,keep];info['source_states_sha256']=info['source_files']['states.h5']['sha256'];times=z['time_s'];frames=list(range(info['frames'])) if a.frames=='all' else list(map(int,a.frames.split(',')))
bpy.ops.wm.read_factory_settings(use_empty=True);s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=a.samples;s.cycles.use_adaptive_sampling=True;s.cycles.adaptive_threshold=.025;s.cycles.adaptive_min_samples=16;s.cycles.use_denoising=True
s.cycles.max_bounces=12;s.cycles.transmission_bounces=10;s.cycles.glossy_bounces=4;s.cycles.caustics_reflective=False;s.cycles.caustics_refractive=False;s.render.use_persistent_data=True;s.render.threads_mode='FIXED';s.render.threads=3
pr=bpy.context.preferences.addons['cycles'].preferences;pr.compute_device_type='CUDA';pr.get_devices();dev=[d for d in pr.devices if d.type=='CUDA'];assert os.environ.get('MATCH_DEVICE')=='CPU' or len(dev)==1,[(d.type,d.name) for d in pr.devices]
for d in pr.devices:d.use=d.type=='CUDA'
s.cycles.device='GPU';s.render.resolution_x=a.width;s.render.resolution_y=a.height;s.render.resolution_percentage=100;s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.render.image_settings.compression=12;s.render.fps=30
s.world=bpy.data.worlds.new('Neutral light');s.world.use_nodes=True;s.world.node_tree.nodes['Background'].inputs['Color'].default_value=(1,1,1,1);s.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.12
s.view_settings.view_transform='AgX' if a.look=='pretty' else 'Standard';s.view_settings.look='AgX - Medium High Contrast' if a.look=='pretty' else 'None';s.view_settings.exposure=0

def mat(name,rgb,metal=0,rough=.5):
 m=bpy.data.materials.new(name);m.use_nodes=True;p=m.node_tree.nodes['Principled BSDF'];p.inputs['Base Color'].default_value=(*rgb,1);p.inputs['Metallic'].default_value=metal;p.inputs['Roughness'].default_value=rough;return m

def mesh(name,v,f,material,smooth=True):
 m=bpy.data.meshes.new(name);m.from_pydata(v,[],f);m.update();m.materials.append(material);o=bpy.data.objects.new(name,m);s.collection.objects.link(o)
 for p in m.polygons:p.use_smooth=True
 return o

def box(name,pos,half,material):
 bpy.ops.mesh.primitive_cube_add(size=2,location=pos);o=bpy.context.object;o.name=name;o.scale=half;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);o.data.materials.append(material);return o

def area(name,pos,power,size,target):
 l=bpy.data.lights.new(name,'AREA');l.energy=power;l.shape='DISK';l.size=size;l.color=(1,1,1);o=bpy.data.objects.new(name,l);s.collection.objects.link(o);o.location=pos;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler()
arm=mat('Satin black arm',(.025,.028,.032),.35,.4);silver=mat('Silver Sharpa',(.50,.52,.55),.5,.33)
if a.look=='pretty':
 wood=mat('Pale wood table',(.67,.56,.40),0,.65);box('Bench',(0,0,-.02),tuple(info['table_size'][:2]+[.02]),wood);box('Studio floor',(0,0,-.78),(20,20,.02),mat('Limestone',(.60,.58,.53),0,.8));area('Broad overhead',(.2,-.3,2.4),260,2.7,(0,0,0));area('Soft front fill',(-1,-1,1.6),90,2,(0,0,.25))
else:
 from types import SimpleNamespace
 from appearance_environment import build_environment
 layout=root/'layout.json'
 audit,_,_=build_environment(dict(args=SimpleNamespace(look='lab',view='head',table_layout=str(layout)),s=s,material=mat,arm=arm,palm=silver,finger=silver,rope=mat('unusedrope',(.2,0,0)),brass=mat('unusedbrass',(.5,.3,.1)),mesh=mesh))
objects=[];shared={}
for j,g in enumerate(info['parts']):
 role=g['role'];material=arm if role=='black_arm' else silver if role=='silver_hand' else None
 if material is None:
  rgb=g['rgba'][:3];key=tuple(rgb)
  if key not in shared:shared[key]=mat('Object '+str(key),rgb,0,.38 if max(rgb)-min(rgb)>.1 else .45)
  if g['rgba'][3]<.99:
   shader=shared[key].node_tree.nodes['Principled BSDF'];shader.inputs['Transmission Weight'].default_value=.90;shader.inputs['Roughness'].default_value=.12;shader.inputs['IOR'].default_value=1.47
  material=shared[key]
 kind=g['type'];size=g['size'];name=g['name']
 if kind==7:
  key=(g['mesh'],material.name)
  if key not in shared:ob=mesh(name,z[f"verts_{g['mesh']}"].tolist(),z[f"faces_{g['mesh']}"].tolist(),material);shared[key]=ob.data
  else:ob=bpy.data.objects.new(name,shared[key]);s.collection.objects.link(ob)
 elif kind==6:ob=box(name,(0,0,0),size,material)
 elif kind==5:
  bpy.ops.mesh.primitive_cylinder_add(vertices=48,radius=size[0],depth=2*size[1]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(material)
 elif kind in [2,3,4]:
  if kind==4:
   rr,hh=size[:2];verts=[];faces=[];rings=[(-hh+rr*math.sin(t),rr*math.cos(t)) for t in np.linspace(-math.pi/2,0,9)]+[(hh+rr*math.sin(t),rr*math.cos(t)) for t in np.linspace(0,math.pi/2,9)]
   for zz,rad in rings:
    for t in np.linspace(0,2*math.pi,32,endpoint=False):verts.append([rad*math.cos(t),rad*math.sin(t),zz])
   for ri in range(len(rings)-1):
    for ci in range(32):faces.append([ri*32+ci,ri*32+(ci+1)%32,(ri+1)*32+(ci+1)%32,(ri+1)*32+ci])
   ob=mesh(name,verts,faces,material)
  else:
   bpy.ops.mesh.primitive_uv_sphere_add(segments=32,ring_count=16,radius=size[0]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(material)
  if kind==3:ob.scale=np.array(size)/size[0]
 else:raise ValueError((name,kind))
 objects.append(ob)
# Merge only components on the same recorded rigid body; world geometry is preserved.
groups={}
for j,g in enumerate(info['parts']):groups.setdefault(g['body'],[]).append(j)
merged=[];refs=[];max_rigid_error=0.
for body,ids in groups.items():
 ref=ids[0];ref0=poses[0,ref].astype(float);inv=np.linalg.inv(ref0)
 for j in ids:
  expected=poses[:,ref].astype(float)@(inv@poses[0,j].astype(float));max_rigid_error=max(max_rigid_error,float(abs(expected-poses[:,j]).max()))
 assert max_rigid_error<3e-6,max_rigid_error
 bpy.ops.object.select_all(action='DESELECT')
 for j in ids:objects[j].matrix_world=Matrix(poses[0,j].tolist());objects[j].select_set(True)
 active=objects[ref];active.data=active.data.copy();bpy.context.view_layer.objects.active=active
 if len(ids)>1:bpy.ops.object.join()
 active.name='Saved rigid body '+body;merged.append(active);refs.append(ref)
objects=merged;poses=poses[:,refs].copy()
for ob in objects:ob.rotation_mode='QUATERNION'
cd=bpy.data.cameras.new('Shared Lab head camera' if a.look=='lab' else 'Slow studio orbit');cam=bpy.data.objects.new(cd.name,cd);s.collection.objects.link(cam);s.camera=cam;cd.clip_start=.001;cd.clip_end=100
camera_spec=json.loads((root/'camera-design.json').read_text());placement=np.eye(4)
if a.look=='lab':
 placement=np.array(camera_spec['lab_scene_transform'],float);poses=placement@poses
 cam.matrix_world=Matrix(camera_spec['fixed_lab_camera'])
 K=np.array(camera_spec['intrinsics'],float);wh=camera_spec['intrinsics_resolution'];K[0]*=a.width/wh[0];K[1]*=a.height/wh[1]
 fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2];s.render.pixel_aspect_x=1;s.render.pixel_aspect_y=float(fx/fy);cd.sensor_fit='HORIZONTAL';cd.sensor_width=36;cd.lens=float(fx*36/a.width);cd.shift_x=float((a.width/2-cx)/a.width);cd.shift_y=float((cy-a.height/2)*(fx/fy)/a.width)
else:
 cd.sensor_fit='VERTICAL';cd.sensor_height=24;cd.lens=32
from bomex import build as build_beaker
from water_cache import SavedWater
water=SavedWater(root);cup,cup_meta=build_beaker(height=.095 if a.cup_mode=='nominal'else .060,radius=.035 if a.cup_mode=='nominal'else .0325)
water_mat=mat('Clear water from recorded solver',(.48,.72,.86),0,.055);wp=water_mat.node_tree.nodes['Principled BSDF'];wp.inputs['Transmission Weight'].default_value=.95;wp.inputs['IOR'].default_value=1.333
cup.rotation_mode='QUATERNION'
water_objects=[]
start=time.time();errors=[]
for fi in frames:
 path=out/f'frame-{fi:04d}.png'
 if path.exists() and path.with_suffix('.json').exists():
  old=json.loads(path.with_suffix('.json').read_text());assert old.get('resolution')==[a.width,a.height] and old.get('samples')==a.samples;continue
 for j,ob in enumerate(objects):ob.matrix_world=Matrix(poses[fi,j].tolist())
 cup.matrix_world=Matrix((placement@z['body_poses'][fi,0]).tolist())
 for ob in water_objects:bpy.data.objects.remove(ob,do_unlink=True)
 water_objects=[];wv,wf,water_report=water.frame(fi)
 ob=mesh('Saved MPM water surface',wv.tolist(),wf.tolist(),water_mat);ob.matrix_world=Matrix(placement.tolist());water_objects.append(ob)
 # The fine-lumen/small-destination volumes are the stored native plugin state.
 # No phase-driven or invented filling animation is used.
 for si,bi,rr in [(2,2,.004)]:
  volume=float(z['plugin_states'][fi,si]);height=volume/(8*math.sin(math.pi/8)*rr*rr)
  if height<=1e-8:continue
  bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=rr*.98,depth=height);ob=bpy.context.object;ob.name='Recorded reduced liquid '+info['bodies'][bi];ob.data.materials.append(water_mat);local=np.eye(4);local[2,3]=.004+height/2;ob.matrix_world=Matrix((placement@z['body_poses'][fi,bi]@local).tolist());water_objects.append(ob)
 if a.look=='pretty':
  u=fi/(info['frames']-1);ease=.5-.5*math.cos(math.pi*u);angle=math.radians(-55+35*ease);radius=1.06-.24*ease
  target=Vector((.10,.035,.22));cam.location=(target.x+radius*math.cos(angle),target.y+radius*math.sin(angle),.86-.20*ease);cam.rotation_euler=(target-cam.location).to_track_quat('-Z','Y').to_euler()
 bpy.context.view_layer.update();measurements=[(float(np.max(abs(np.asarray(ob.matrix_world)-poses[fi,j]))),ob.name,np.asarray(ob.matrix_world).tolist(),poses[fi,j].tolist())for j,ob in enumerate(objects)];err=max(x[0]for x in measurements);assert err<2e-6,sorted(measurements,reverse=True)[:2];errors.append(err)
 s.cycles.seed=79;s.render.filepath=str(path);__import__('matched_camera').render(s,cam,fi,bpy.ops.render.render);rec=dict(cup=cup_meta,source_state_sha256=info['source_state_hashes'][fi],source_qpos_sha256=info['source_qpos_hashes'][fi],water=water_report,source_pose_sha256=source_poses_sha,visual_removed_bodies=['waste'],lighting_profile_sha256=hashlib.sha256((root/'lighting.json').read_bytes()).hexdigest(),preserved_pour_receiver='BOMEX250',resolution=[a.width,a.height],samples=a.samples,frame=fi,time_s=float(times[fi]),pose_error=err,look=a.look,physics_steps=0,source_states_sha256=info['source_states_sha256'],camera_design_sha256=hashlib.sha256((root/'camera-design.json').read_bytes()).hexdigest(),scene_transform=placement.tolist());path.with_suffix('.json').write_text(json.dumps(rec));(out/'progress.json').write_text(json.dumps(dict(done=len(list(out.glob('frame-*.png'))),total=info['frames'],last_frame=fi,elapsed=time.time()-start)));print('FRAME',fi,flush=True)
(out/'audit.json').write_text(json.dumps(dict(frames=frames,max_pose_error=max(errors,default=0),physics_steps=0,source_scene_sha256=hashlib.sha256((root/'scene/scene.npz').read_bytes()).hexdigest(),source_states_sha256=info['source_states_sha256'],camera_design_sha256=hashlib.sha256((root/'camera-design.json').read_bytes()).hexdigest(),scene_transform=placement.tolist(),liquid_source='saved coupled solver parcels and native fine-lumen volumes; render-only reconstruction',camera='Shared image-fitted fixed robot head camera; rigid scene placement, not hardware calibration' if a.look=='lab' else 'Continuous eased35degree studio orbit and gentle push-in',camera_design=camera_spec,resolution=[a.width,a.height],samples=a.samples,merged_rigid_components=len(refs),max_rigid_error=max_rigid_error),indent=2))
