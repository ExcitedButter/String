from pathlib import Path
import argparse,json,hashlib,math,time
import bpy,numpy as np
from mathutils import Matrix,Vector
p=argparse.ArgumentParser();p.add_argument('--root',required=True);p.add_argument('--output',required=True);p.add_argument('--frames',default='0,200,300,472');p.add_argument('--width',type=int,default=1920);p.add_argument('--height',type=int,default=1080);p.add_argument('--samples',type=int,default=128);a=p.parse_args();root=Path(a.root);out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
z=np.load(root/'task-scene.npz');robot=np.load(root/'robot-highres.npz');ri=json.loads((root/'robot-highres.json').read_text());c=np.load(root/'camera.npz');meta=json.loads((root/'task-scene.json').read_text())
locks=json.loads((root/'prefix-input-lock.json').read_text());plane_positions=z['plane'];robot_poses={d['id']:robot[f"poses_{d['id']}"] for d in ri['parts']}
frames=list(range(0,len(plane_positions),4)) if a.frames=='all' else list(map(int,a.frames.split(',')))
bpy.ops.wm.read_factory_settings(use_empty=True);s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=a.samples;s.cycles.use_adaptive_sampling=True;s.cycles.adaptive_threshold=.03;s.cycles.adaptive_min_samples=16;s.cycles.use_denoising=True;s.cycles.denoising_use_gpu=True;s.cycles.max_bounces=8;s.cycles.diffuse_bounces=4;s.cycles.glossy_bounces=4;s.render.use_persistent_data=True;s.render.threads_mode='FIXED';s.render.threads=16
pr=bpy.context.preferences.addons['cycles'].preferences;pr.compute_device_type='CUDA';pr.get_devices();dev=[d for d in pr.devices if d.type=='CUDA'];assert dev
for d in pr.devices:d.use=d.type=='CUDA'
s.cycles.device='GPU';s.render.resolution_x=a.width;s.render.resolution_y=a.height;s.render.resolution_percentage=100;s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.render.image_settings.compression=15;s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast';s.view_settings.exposure=.2
s.world=bpy.data.worlds.new('Neutral studio ambient');s.world.use_nodes=True;s.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.80,.79,.76,1);s.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.38

def mat(name,color,metal=0,rough=.5):
 m=bpy.data.materials.new(name);m.use_nodes=True;n=m.node_tree.nodes['Principled BSDF'];n.inputs['Base Color'].default_value=(*color,1);n.inputs['Metallic'].default_value=metal;n.inputs['Roughness'].default_value=rough;return m
def mesh(name,v,f,m,smooth=False):
 d=bpy.data.meshes.new(name);d.from_pydata(v,[],f);d.update();o=bpy.data.objects.new(name,d);s.collection.objects.link(o);d.materials.append(m)
 if smooth:
  for p in d.polygons:p.use_smooth=True
 return o
def box(name,xyz,sz,m,bevel=0):
 bpy.ops.mesh.primitive_cube_add(size=2,location=xyz);o=bpy.context.object;o.name=name;o.scale=np.array(sz)/2;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);o.data.materials.append(m)
 if bevel:
  mod=o.modifiers.new('Manufactured radius','BEVEL');mod.width=bevel;mod.segments=3;o.modifiers.new('Corner normals','WEIGHTED_NORMAL')
 return o
def area(name,pos,power,size,target):
 l=bpy.data.lights.new(name,'AREA');l.energy=power;l.shape='RECTANGLE';l.size=size[0];l.size_y=size[1];l.color=(1,.99,.97);o=bpy.data.objects.new(name,l);s.collection.objects.link(o);o.location=pos;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler()
arm=mat('Satin black YAM',(.025,.029,.034),.20,.42);silver=mat('Brushed silver Sharpa',(.52,.55,.59),.60,.31);silver.node_tree.nodes['Principled BSDF'].inputs['Anisotropic'].default_value=.15
paper=mat('Natural white folded paper',(.86,.87,.83),0,.73);paper.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.12
n=paper.node_tree.nodes;l=paper.node_tree.links;tex=n.new('ShaderNodeTexNoise');tex.inputs['Scale'].default_value=1800;tex.inputs['Detail'].default_value=2;bump=n.new('ShaderNodeBump');bump.inputs['Distance'].default_value=.000004;bump.inputs['Strength'].default_value=.12;l.new(tex.outputs['Fac'],bump.inputs['Height']);l.new(bump.outputs['Normal'],n['Principled BSDF'].inputs['Normal'])
wood=mat('Pale beige oak',(.72,.62,.46),0,.60);leg=mat('Warm oak legs',(.47,.35,.23),0,.62);floor=mat('Warm limestone floor',(.62,.58,.50),0,.84);wall=mat('Ivory plaster',(.78,.72,.63),0,.9);dryer=mat('Ivory dryer housing',(.36,.38,.39),.1,.33)
# Only the appearance of the stage changes. The saved task's coordinate system stays fixed.
top=meta['table']['top_z_m'];floor_z=meta['table']['floor_z_m']
mesh('Shared dual-arm bench tabletop',z['table'].tolist(),z['table_faces'].tolist(),wood)
corners=np.unique(z['table'][z['table'][:,2]>top-.001,:2],axis=0);centre=corners.mean(0)
for xy in centre+.90*(corners-centre):box('Standard bench leg',(*xy,(top-.02+floor_z)/2),(.04,.04,top-.02-floor_z),leg,.003)
box('Continuous studio floor',(3,1,floor_z-.025),(60,60,.05),floor)
box('Soft studio background',(3,-10,floor_z+4),(40,.06,8),wall)
area('Large neutral overhead',(2.8,1.4,4),420,(5,4),(2.8,1.4,.5));area('Gentle front fill',(4,5,2.7),95,(4,3),(3,1.5,.6))
mesh('Saved dryer',z['dryer'].tolist(),z['dryer_faces'].tolist(),dryer,True)
plane=mesh('Unchanged simulated paper plane',z['plane'][0].tolist(),z['plane_faces'].tolist(),paper,False)
objects=[]
for d in ri['parts']:
 i=d['id'];o=mesh(d['name'],robot[f'verts_{i}'].tolist(),robot[f'faces_{i}'].tolist(),silver if d['role']=='silver_hand' else arm,True);objects.append(o)

# The only added visual layer is reconstructed from the recorded dye field.
volume_mat=bpy.data.materials.new('Pale cyan airflow tracer');volume_mat.use_nodes=True
nt=volume_mat.node_tree;nt.nodes.clear();outnode=nt.nodes.new('ShaderNodeOutputMaterial');vnode=nt.nodes.new('ShaderNodeVolumePrincipled')
vnode.inputs['Color'].default_value=(.15,.60,.73,1)
vnode.inputs['Density'].default_value=12.0
if 'Density Attribute' in vnode.inputs:vnode.inputs['Density Attribute'].default_value='density'
vnode.inputs['Anisotropy'].default_value=.1
nt.links.new(vnode.outputs['Volume'],outnode.inputs['Volume'])
cloud_mesh=bpy.data.meshes.new('Recorded dye samples');cloud=bpy.data.objects.new('Recorded airflow concentration',cloud_mesh);s.collection.objects.link(cloud)
g=bpy.data.node_groups.new('Saved dye field to visible volume','GeometryNodeTree')
g.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry');g.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
gi=g.nodes.new('NodeGroupInput');go=g.nodes.new('NodeGroupOutput');pts=g.nodes.new('GeometryNodeMeshToPoints');pts.mode='VERTICES';vol=g.nodes.new('GeometryNodePointsToVolume');vol.resolution_mode='VOXEL_SIZE';vol.inputs['Voxel Size'].default_value=.012
radius=g.nodes.new('GeometryNodeInputNamedAttribute');radius.data_type='FLOAT';radius.inputs['Name'].default_value='tracer_radius'
density=g.nodes.new('GeometryNodeInputNamedAttribute');density.data_type='FLOAT';density.inputs['Name'].default_value='tracer_density'
setmat=g.nodes.new('GeometryNodeSetMaterial');setmat.inputs['Material'].default_value=volume_mat
g.links.new(gi.outputs['Geometry'],pts.inputs['Mesh']);g.links.new(radius.outputs['Attribute'],pts.inputs['Radius']);g.links.new(pts.outputs['Points'],vol.inputs['Points']);g.links.new(radius.outputs['Attribute'],vol.inputs['Radius']);vol.inputs['Density'].default_value=.8;g.links.new(vol.outputs['Volume'],setmat.inputs['Geometry']);g.links.new(setmat.outputs['Geometry'],go.inputs['Geometry'])
mod=cloud.modifiers.new('Recorded dye volume','NODES');mod.node_group=g
s.cycles.volume_step_rate=.75;s.cycles.volume_max_steps=1024

def update_air(fi):
 p=root/'air'/f'{fi:04d}.npz'
 if not p.exists():cloud.hide_render=True;return
 a=np.load(p);points=a['points'];cloud.hide_render=len(points)==0
 cloud_mesh.clear_geometry();cloud_mesh.vertices.add(len(points));cloud_mesh.vertices.foreach_set('co',points.ravel())
 for key,values in [('tracer_radius',1.4*a['radius']*np.cbrt(np.clip(a['cell_dye']/.03,.02,1.))),('tracer_density',a['dye'])]:
  old=cloud_mesh.attributes.get(key)
  if old:cloud_mesh.attributes.remove(old)
  att=cloud_mesh.attributes.new(key,'FLOAT','POINT');att.data.foreach_set('value',values)
 cloud_mesh.update()

camdata=bpy.data.cameras.new('Presentation camera');cam=bpy.data.objects.new(camdata.name,camdata);s.collection.objects.link(cam);s.camera=cam;camdata.sensor_fit='VERTICAL';camdata.sensor_height=24;camdata.clip_start=.003;camdata.clip_end=100
started=time.monotonic();done=[];max_vert=0.;max_pose=0.
for index,fi in enumerate(frames):
 path=out/f'frame-{fi//4:04d}.png'
 if path.exists() and path.read_bytes()[-12:]==b'\0\0\0\0IEND\xaeB`\x82':done.append(fi);continue
 update_air(fi)
 plane.data.vertices.foreach_set('co',plane_positions[fi].ravel());plane.data.update();check=np.empty_like(plane_positions[fi]);plane.data.vertices.foreach_get('co',check.ravel());max_vert=max(max_vert,float(np.abs(check-plane_positions[fi]).max()))
 for ob,d in zip(objects,ri['parts']):
  T=robot_poses[d['id']][fi];ob.matrix_world=Matrix(T.tolist());max_pose=max(max_pose,float(np.abs(np.asarray(ob.matrix_world)-T).max()))
 cam.matrix_world=Matrix(c['poses'][fi].tolist());camdata.lens=12/math.tan(math.radians(float(c['fovy'][fi])/2));s.cycles.seed=79;s.render.filepath=str(path);bpy.ops.render.render(write_still=True);done.append(fi);receipt=path.with_suffix('.json');temp=receipt.with_suffix('.json.tmp');temp.write_text(json.dumps(dict(source_frame=fi,png_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),raw_inputs=locks['frames'][str(fi)],original_render_style_sha256=locks['original_render_style_sha256'],frozen_run_sha256=locks['frozen_run_sha256'],width=a.width,height=a.height,samples=a.samples)));temp.replace(receipt)
 status={'done':len(done),'total':len(frames),'source_frame':fi,'elapsed_s':time.monotonic()-started};(out/'progress.json').write_text(json.dumps(status));print('FRAME',json.dumps(status),flush=True)
assert max_vert==0 and max_pose<2e-6
report={'rendered_source_frames':done,'output_frames':len(done),'source_dt_s':.005,'sampling_step':4,'source_geometry_sha256':hashlib.sha256(plane_positions.tobytes()).hexdigest(),'max_plane_vertex_error_m':max_vert,'max_robot_pose_error':max_pose,'silver_parts':sum(d['role']=='silver_hand' for d in ri['parts']),'black_arm_parts':sum(d['role']=='black_arm' for d in ri['parts']),'source_geometry_modified':False,'physics_steps':0,'resolution':[a.width,a.height],'samples':a.samples,'denoising':True,'backend':'CUDA','elapsed_s':time.monotonic()-started,'source_scope':'New air-coupled free-flight simulation after a stationary release; common dual-arm rig with finger opening only; pale cyan volume from newly recorded dye'}
report.update(camera_pose_variation=float(np.max(np.abs(c['poses']-c['poses'][0]))),camera_fov_variation=float(np.ptp(c['fovy'])),camera_sha256=hashlib.sha256(c['poses'].tobytes()).hexdigest())
report.update(airflow_visualization='recorded dye',air_frames=frames,air_density_material=12.0,camera_motion='fixed dual-arm bench camera')
(out/'audit.json').write_text(json.dumps(report,indent=2));print('COMPLETE',json.dumps(report),flush=True)
