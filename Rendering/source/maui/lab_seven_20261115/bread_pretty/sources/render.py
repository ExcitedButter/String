"""Appearance-only Lab replay of the exact 2,691-frame checkpoint preview."""
from pathlib import Path
import argparse,json,hashlib,time,os,re
import numpy as np
import bpy
from mathutils import Matrix
from scipy.ndimage import gaussian_filter,map_coordinates
from scipy.spatial import cKDTree
from skimage.measure import marching_cubes

ap=argparse.ArgumentParser();ap.add_argument('--root',required=True);ap.add_argument('--out',required=True);ap.add_argument('--frames',required=True);ap.add_argument('--samples',type=int,default=128);ap.add_argument('--width',type=int,default=1920);ap.add_argument('--height',type=int,default=1080);ap.add_argument('--camera-json');ap.add_argument('--draft-cpu',action='store_true');a=ap.parse_args()
r=Path(a.root);out=Path(a.out);out.mkdir(parents=True,exist_ok=True);source=r/'scene';cache=r/'surface-cache';cache.mkdir(exist_ok=True)
info=json.loads((source/'scene.json').read_text());z=np.load(source/'scene.npz',allow_pickle=False);poses=z['transforms'];assert len(poses)==info['frames']==2691
frames=list(range(900)) if a.frames=='all' else list(map(int,a.frames.split(',')));display_map=json.loads((r/'display-map.json').read_text())
offset_path=r/'setup-offset.json';offset_info=json.loads(offset_path.read_text());offset=np.array(offset_info['translation_world_m'],float);assert offset.shape==(3,) and np.all(np.isfinite(offset))
full_size=128+2691*72915*3*4
points=np.load(source/'particles.npy',mmap_mode='r') if (source/'particles.npy').exists() and (source/'particles.npy').stat().st_size==full_size else None
assert points is not None or all((source/f'preview-particles-{display_map[i]}.npy').exists() for i in frames)
def sha(x):return hashlib.sha256(memoryview(np.ascontiguousarray(x)).cast('B')).hexdigest()
assert sha(poses)==info['transforms_sha256']
def material(name,col,metal=0,rough=.5):
 m=bpy.data.materials.new(name);m.use_nodes=True;p=m.node_tree.nodes['Principled BSDF'];p.inputs['Base Color'].default_value=(*col[:3],1);p.inputs['Metallic'].default_value=metal;p.inputs['Roughness'].default_value=rough;return m

def mesh(name,v,f,mat,smooth=False):
 v=np.asarray(v,np.float32);f=np.asarray(f,np.int32);m=bpy.data.meshes.new(name)
 if f.ndim==2 and f.shape[1]==3:
  m.vertices.add(len(v));m.vertices.foreach_set('co',v.ravel());m.loops.add(f.size);m.loops.foreach_set('vertex_index',f.ravel());m.polygons.add(len(f));m.polygons.foreach_set('loop_start',np.arange(0,f.size,3,dtype=np.int32));m.polygons.foreach_set('loop_total',np.full(len(f),3,np.int32))
 else:m.from_pydata(v.tolist(),[],f.tolist())
 m.update();ob=bpy.data.objects.new(name,m);bpy.context.scene.collection.objects.link(ob);m.materials.append(mat)
 if smooth:m.polygons.foreach_set('use_smooth',np.ones(len(m.polygons),dtype=np.bool_))
 return ob

bpy.ops.wm.read_factory_settings(use_empty=True);s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=a.samples;s.cycles.use_adaptive_sampling=True;s.cycles.adaptive_threshold=.015;s.cycles.adaptive_min_samples=24;s.cycles.use_denoising=True;s.cycles.denoising_use_gpu=False;s.cycles.max_bounces=8;s.cycles.diffuse_bounces=4;s.cycles.glossy_bounces=4;s.render.use_persistent_data=True;s.render.threads_mode='FIXED';s.render.threads=12
devices=[]
if a.draft_cpu or os.environ.get('MATCH_DEVICE')=='CPU':
 assert not a.draft_cpu or (len(frames)<=3 and a.samples<=32 and a.width<=640);s.cycles.device='CPU';s.cycles.denoising_use_gpu=False;s.render.threads=2
else:
 prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='CUDA';prefs.get_devices();devices=[d for d in prefs.devices if d.type=='CUDA'];assert devices
 for d in prefs.devices:d.use=d.type=='CUDA'
 s.cycles.device='GPU';s.cycles.denoising_use_gpu=True
s.render.resolution_x=a.width;s.render.resolution_y=a.height;s.render.resolution_percentage=100;s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.render.image_settings.compression=12;s.render.fps=20
s.world=bpy.data.worlds.new('Lab ambient');s.world.use_nodes=True
arm=material('Black robot housing',(.038,.043,.048),.55,.38);silver=material('Silver Sharpa hands',(.43,.46,.48),.42,.31);steel=material('Fruit knife steel',(.50,.55,.60),.85,.25);handle=material('Fruit knife black handle',(.025,.027,.03),.1,.5)
from types import SimpleNamespace
from appearance_environment import build_environment
from bread_display_shape import BreadDisplay
args=SimpleNamespace(look='lab',view='head',table_layout=str(r/'layout.json'));rope=material('Unused rope',(.22,.0045,.006));brass=material('Unused brass',(.52,.33,.075),.92,.27)
lab_audit,_,lab_desc=build_environment(dict(args=args,s=s,material=material,arm=arm,palm=silver,finger=silver,rope=rope,brass=brass,mesh=mesh))
objects=[];shared={}
for j,g in enumerate(info['geoms']):
 name=g['name'];kind=g['type'];mid=g['mesh']
 if name.startswith('serve_plate'):
  key='Matched beige paper plates'
  if key not in shared:
   shared[key]=material(key,(.58,.52,.41),0,.74)
   shared[key].node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.12
  mat=shared[key]
 elif name=='knife_blade':mat=steel
 elif name=='knife_handle':mat=handle
 elif re.match(r'^(left|right)_(base|link[1-5])$',g['mesh_name']):mat=arm
 else:mat=silver
 if kind==7:
  key=(mid,mat.name)
  if key not in shared:
   ob=mesh(name,z[f'mesh_{mid}_verts'],z[f'mesh_{mid}_faces'],mat,not name.startswith('serve_plate'));shared[key]=ob.data
   if not name.startswith('serve_plate') and f'mesh_{mid}_normals' in z:ob.data.normals_split_custom_set(z[f'mesh_{mid}_normals'][z[f'mesh_{mid}_facenormals'].ravel()].tolist())
  else:ob=bpy.data.objects.new(name,shared[key]);s.collection.objects.link(ob)
 elif kind==6:
  bpy.ops.mesh.primitive_cube_add(size=2);ob=bpy.context.object;ob.name=name;ob.scale=g['size'];bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);ob.data.materials.append(mat)
 elif kind==5:
  bpy.ops.mesh.primitive_cylinder_add(vertices=96,radius=g['size'][0],depth=2*g['size'][1]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(mat)
 elif kind==2:
  bpy.ops.mesh.primitive_uv_sphere_add(segments=24,ring_count=12,radius=g['size'][0]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(mat)
 else:raise ValueError((name,kind))
 objects.append((j,ob))
camera_path=Path(a.camera_json) if a.camera_json else r/'camera-contract.json';contract=json.loads(camera_path.read_text());T=np.array(contract['camera_relative_to_base'],float);T[:3,3]+=z['anchor']
cd=bpy.data.cameras.new('Fitted D435 head camera');cam=bpy.data.objects.new(cd.name,cd);s.collection.objects.link(cam);s.camera=cam;cam.matrix_world=Matrix(T.tolist());cd.clip_start=.002;cd.clip_end=15
K=np.array(contract['intrinsics'],float);wh=contract['intrinsics_resolution'];K[0]*=a.width/wh[0];K[1]*=a.height/wh[1];fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2];s.render.pixel_aspect_x=1;s.render.pixel_aspect_y=float(fx/fy);cd.sensor_fit='HORIZONTAL';cd.sensor_width=36;cd.lens=float(fx*36/a.width);cd.shift_x=float((a.width/2-cx)/a.width);cd.shift_y=float((cy-a.height/2)*(fx/fy)/a.width)
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector
bpy.context.view_layer.update();errors=[]
for q in [(0,0,1),(.1,.1,1.2),(-.1,.2,1.4)]:
 q=np.array(q);v=cam.matrix_world@Vector((q[0],-q[1],-q[2]));ndc=world_to_camera_view(s,cam,v);actual=np.array([ndc.x*a.width,(1-ndc.y)*a.height]);pred=(K@q)[:2]/q[2];errors.append(float(abs(actual-pred).max()))
assert max(errors)<.002,errors
bread=material('Toasted crust and fresh crumb',(.55,.32,.15),0,.60);n=bread.node_tree.nodes;l=bread.node_tree.links;bs=n['Principled BSDF'];bs.inputs['Specular IOR Level'].default_value=.19;bs.inputs['Subsurface Weight'].default_value=.04;bs.inputs['Subsurface Radius'].default_value=(.001,.0006,.0003)
color=n.new('ShaderNodeVertexColor');color.layer_name='bread_albedo';l.new(color.outputs['Color'],bs.inputs['Base Color']);attr=n.new('ShaderNodeAttribute');attr.attribute_name='rest_coordinate';noise=n.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=650;noise.inputs['Detail'].default_value=2;l.new(attr.outputs['Vector'],noise.inputs['Vector']);bump=n.new('ShaderNodeBump');bump.inputs['Distance'].default_value=.000035;bump.inputs['Strength'].default_value=.14;l.new(noise.outputs['Fac'],bump.inputs['Height']);l.new(bump.outputs['Normal'],bs.inputs['Normal'])
# Continuous density display only. No changes to any saved particle or robot state.
pitch=.00065;sigma=.00095/pitch;level=.25/((2*np.pi)**1.5*sigma**3)
rheight=z['rest'][:,2];crust_rgb=np.tile(np.array([.80,.67,.40]),(len(rheight),1));top=(rheight>.026);crust_rgb[top]=[.67,.36,.105]
xx=z['rest'][:,0];line=np.exp(-(xx/.004)**2)*(rheight>.049);crust_rgb=crust_rgb*(1-line[:,None]*.28)+np.array([.88,.68,.40])*line[:,None]*.28
rgb=np.where(z['crust'][:,None],crust_rgb,np.array([.94,.85,.65]));rgb=np.where(rgb<=.04045,rgb/12.92,((rgb+.055)/1.055)**2.4)
recipe_sha=hashlib.sha256(Path(__file__).read_bytes()+camera_path.read_bytes()+(r/'layout.json').read_bytes()+(r/'sources/appearance_environment.py').read_bytes()+offset_path.read_bytes()+Path(__file__).with_name('bread_display_shape.py').read_bytes()+Path(os.environ['LAB_LIGHTING_PROFILE']).read_bytes()).hexdigest()
x0=np.array(points[0]);display=BreadDisplay(z,x0)
old=None;last_surface_signature=None;started=time.time();records=[]
for output_fi in frames:
 fi=int(display_map[output_fi])
 dst=out/f'frame-{output_fi:04d}.png';receipt=out/f'frame-{output_fi:04d}.json'
 if dst.exists() and receipt.exists():
  prev=json.loads(receipt.read_text());assert prev.get('recipe_sha256') in {recipe_sha,*json.loads((r/'accepted-surface-recipes.json').read_text())} and prev.get('resolution')==[a.width,a.height] and prev.get('samples')==a.samples;continue
 t0=time.time();x=np.array(points[fi] if points is not None else np.load(source/f'preview-particles-{fi}.npy'));sourcehash=sha(x);assert sourcehash==info['particle_frame_sha256'][fi]
 cp=cache/f'frame-{fi:04d}.npz'
 if cp.exists():
  sf=np.load(cp);assert str(sf['source_sha256'])==sourcehash;v=sf['v'];f=sf['f'];owner=sf['owner'];support=float(sf['max_support'])
 else:
  lo=np.floor((x.min(0)-.004)/pitch)*pitch;hi=x.max(0)+.004;dims=np.ceil((hi-lo)/pitch).astype(int)+1;assert np.prod(dims)<130_000_000,(fi,dims)
  coords=(x-lo)/pitch;idx=np.floor(coords).astype(int);frac=coords-idx;field=np.zeros(dims,np.float32)
  for dx in [0,1]:
   for dy in [0,1]:
    for dz in [0,1]:
     dd=np.array([dx,dy,dz]);ii=idx+dd;np.add.at(field,(ii[:,0],ii[:,1],ii[:,2]),np.prod(np.where(dd,frac,1-frac),axis=1))
  gaussian_filter(field,sigma=sigma,output=field,mode='constant',truncate=3)
  assert np.all(map_coordinates(field,coords.T,order=1,mode='constant')>level)
  v,f,_,_=marching_cubes(field,level=level,spacing=(pitch,)*3,allow_degenerate=False);v=(v+lo).astype(np.float32);f=f.astype(np.int32)
  dist,owner=cKDTree(x).query(v,workers=12,distance_upper_bound=.022);support=float(dist.max());assert support<.004,(fi,support)
  tmp=cp.with_suffix(f'.{os.getpid()}.npz');np.savez_compressed(tmp,v=v,f=f,owner=owner.astype(np.int32),source_sha256=np.array(sourcehash),max_support=np.array(support));tmp.replace(cp)
 v_display=display.map(v,owner,x)
 hand_points=[]
 for gj,gg in enumerate(info['geoms']):
  if gg['name'].startswith(('left_','right_')) and gg['type']==7 and not re.match(r'^(left|right)_(base|link[1-5])$',gg['mesh_name']):
   vv=z[f"mesh_{gg['mesh']}_verts"];tt=poses[fi,gj];hand_points.append(vv@tt[:3,:3].T+tt[:3,3])
 near,_=cKDTree(np.concatenate(hand_points)).query(v,workers=12,distance_upper_bound=.022);blend=np.clip((near-.006)/.016,0,1);blend=blend*blend*(3-2*blend);v_display=v+(v_display-v)*blend[:,None]
 surface_signature=sha(np.asarray(v_display+offset,np.float32))+sha(f)+sha(owner)
 surface_reused=old is not None and surface_signature==last_surface_signature
 if not surface_reused:
  if old:
   data=old.data;bpy.data.objects.remove(old,do_unlink=True);bpy.data.meshes.remove(data)
  old=mesh('Real-reference rounded rectangular loaf',v_display+offset,f,bread,True);me=old.data;sm=old.modifiers.new('Suppress particle-scale roughness','SMOOTH');sm.factor=.6;sm.iterations=30;c=me.color_attributes.new(name='bread_albedo',type='FLOAT_COLOR',domain='POINT');c.data.foreach_set('color',np.c_[rgb[owner],np.ones(len(v))].astype(np.float32).ravel());rc=me.attributes.new(name='rest_coordinate',type='FLOAT_VECTOR',domain='POINT');rc.data.foreach_set('vector',z['rest'][owner].astype(np.float32).ravel())
 last_surface_signature=surface_signature
 pe=0
 for j,ob in objects:
  display_pose=np.array(poses[fi,j],copy=True);display_pose[:3,3]+=offset;ob.matrix_world=Matrix(display_pose.tolist());restored=np.asarray(ob.matrix_world).copy();restored[:3,3]-=offset;pe=max(pe,float(abs(restored-poses[fi,j]).max()))
 assert pe<2e-6
 s.cycles.seed=79;s.render.filepath=str(dst);__import__('matched_camera').render(s,cam,output_fi if os.environ.get('PRETTY_MODE') else fi,bpy.ops.render.render)
 rec=dict(visual_surface_max_change_m=float(np.linalg.norm(v_display-v,axis=1).max()),visual_surface_modified=True,recipe_sha256=recipe_sha,resolution=[a.width,a.height],samples=a.samples,frame=fi,source_time_s=float(z['times'][fi]),source_particle_sha256=sourcehash,particle_count=len(x),surface_vertices=len(v),source_density_surface_support_m=support,max_transform_error=pe,source_particle_states_modified=False,render_world_translation_m=offset.tolist(),source_relative_motion_modified=False,presentation_only_geometry_refinement=True,physics_steps=0,elapsed_s=time.time()-t0,renderer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest());rec['byte_identical_surface_reused']=surface_reused;rec['output_frame']=output_fi;rec['plate_material']={'name':'Matched beige paper plates','base_color_linear':[.58,.52,.41],'roughness':.74,'specular':.12,'shared_by_both_plates':True};receipt.write_text(json.dumps(rec));records.append(rec)
 (out/f'progress-{frames[0]:04d}.json').write_text(json.dumps(dict(last_frame=fi,completed=len(records),expected=len(frames),elapsed_s=time.time()-started)));print('FRAME',json.dumps(rec),flush=True)
(out/f'audit-{frames[0]:04d}.json').write_text(json.dumps(dict(frames=frames,samples=a.samples,resolution=[a.width,a.height],camera_world=T.tolist(),render_world_translation_m=offset.tolist(),intrinsics=K.tolist(),projection_error_px=max(errors),lab_environment=lab_audit,physics_steps=0,source_frames=2691,checkpoint_join_preserved=2040,devices=[d.name for d in devices]),indent=2))
