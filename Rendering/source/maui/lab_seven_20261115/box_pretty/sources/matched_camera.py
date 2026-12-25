"""Common ivory studio and a continuous bounded camera orbit; no source edits."""
from pathlib import Path
import os,json,hashlib,time,math
import bpy,numpy as np
from mathutils import Matrix,Vector
_initialized=False

def render(scene,camera,fi,operation):
 global _initialized
 root=Path(os.environ['PRETTY_ROOT']);data=np.load(root/'pretty-camera.npz');T=data['poses'][fi]
 if not _initialized:
  for ob in list(scene.objects):
   if ob.type=='LIGHT' or ob.get('matched_static_environment',False):bpy.data.objects.remove(ob,do_unlink=True)
  scene.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.72,.70,.66,1);scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.20
  scene.view_settings.view_transform='AgX';scene.view_settings.look='AgX - Medium High Contrast';scene.view_settings.exposure=-.65
  for mat0 in bpy.data.materials:
   if not mat0.use_nodes:continue
   bs=mat0.node_tree.nodes.get('Principled BSDF')
   if bs is None:continue
   if 'arm' in mat0.name.lower() or 'housing' in mat0.name.lower():
    bs.inputs['Base Color'].default_value=(.022,.026,.032,1);bs.inputs['Metallic'].default_value=.12;bs.inputs['Roughness'].default_value=.46
  def material(name,c,rough):
   m=bpy.data.materials.new(name);m.use_nodes=True;p=m.node_tree.nodes['Principled BSDF'];p.inputs['Base Color'].default_value=(*c,1);p.inputs['Roughness'].default_value=rough;p.inputs['Specular IOR Level'].default_value=.15;return m
  center=data['table_center'];z=float(data['table_z']);table=material('Ivory matte presentation worktop',(.68,.64,.56),.74);floor=material('Warm gray studio floor',(.28,.26,.23),.86)
  for name,loc,scale,mat in [('Presentation table',[*center[:2],z-.025],[2.5,2.1,.05],table),('Seamless studio floor',[*center[:2],z-.79],[200,200,.05],floor)]:
   bpy.ops.mesh.primitive_cube_add(size=2,location=loc);ob=bpy.context.object;ob.name=name;ob.scale=np.array(scale)/2;ob.data.materials.append(mat)
   if name=='Presentation table':mod=ob.modifiers.new('Soft manufactured edge','BEVEL');mod.width=.006;mod.segments=3
  target=Vector((center[0],center[1],z+.08))
  for name,offset,power,size in [('Large soft key',(.6,.6,2.0),100,2.2),('Gentle front fill',(-.8,1.0,1.3),35,1.8),('Soft rim',(.2,-1.1,1.6),50,1.6)]:
   l=bpy.data.lights.new(name,'AREA');l.energy=power;l.shape='DISK';l.size=size;l.color=(1,.99,.97);ob=bpy.data.objects.new(name,l);scene.collection.objects.link(ob);ob.location=target+Vector(offset);ob.rotation_euler=(target-ob.location).to_track_quat('-Z','Y').to_euler()
  _initialized=True
 width=int(os.environ.get('MATCH_WIDTH','1920'));height=width*9//16;scene.render.resolution_x=width;scene.render.resolution_y=height;scene.render.resolution_percentage=100;scene.render.pixel_aspect_x=scene.render.pixel_aspect_y=1
 scene.render.threads=int(os.environ.get('MATCH_THREADS','16'));scene.cycles.samples=int(os.environ.get('MATCH_SAMPLES','96'));scene.cycles.denoising_use_gpu=scene.cycles.device=='GPU';scene.cycles.adaptive_threshold=.025;scene.cycles.adaptive_min_samples=16
 camera.matrix_world=Matrix(T.tolist());cd=camera.data;cd.sensor_fit='HORIZONTAL';cd.sensor_width=36;cd.lens=18/math.tan(math.radians(float(data['fovy']))/2)/(16/9);cd.shift_x=cd.shift_y=0;cd.clip_start=.001;cd.clip_end=250;cd.dof.use_dof=False
 start=time.time();res=operation(write_still=True);p=Path(scene.render.filepath);p.with_suffix('.camera.json').write_text(json.dumps(dict(output_frame=fi,look='pretty',camera_path_sha256=hashlib.sha256((root/'pretty-camera.npz').read_bytes()).hexdigest(),camera_world=T.tolist(),fovy_deg=float(data['fovy']),resolution=[width,height],samples=scene.cycles.samples,source_geometry_modified=False,source_motion_modified=False,physics_steps=0,elapsed_s=time.time()-start,studio='ivory matte table, soft neutral three-light studio',camera='continuous task-framed dolly/orbit')));return res
