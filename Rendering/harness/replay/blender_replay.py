"""Render the packaged evaluated geometry with Blender; no original paths or physics."""
from pathlib import Path
import argparse,json,sys,os
import numpy as np
import bpy
from mathutils import Matrix,Vector
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from Rendering.harness.studio import cycles_device,devices
p=argparse.ArgumentParser();p.add_argument('case');p.add_argument('--root',default=str(Path(__file__).resolve().parents[3]/'tasks/daily_life'));p.add_argument('--output',required=True);p.add_argument('--frames',default='0');p.add_argument('--camera',choices=['original','custom'],default='original');p.add_argument('--azimuth',type=float,default=12);p.add_argument('--width',type=int,default=1280);p.add_argument('--samples',type=int,default=32);p.add_argument('--device',choices=devices.POLICIES,type=str.upper);a=p.parse_args(sys.argv[sys.argv.index('--')+1:] if '--'in sys.argv else sys.argv[1:]);r=Path(a.root)/('cell_culture' if a.case=='pipette' and (Path(a.root)/'cell_culture').is_dir() else a.case);r=r/'replay' if (r/'replay/manifest.json').exists() else r;out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
read=lambda n:json.loads((r/n).read_text());frames=read('frames.json');objects=read('objects.json');materials=read('materials.json');meta={x['id']:x for x in materials};bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene
cycles_device.standalone(s,a.device)
s.render.use_persistent_data=True
s.cycles.denoising_use_gpu=False
s.cycles.samples=a.samples;s.cycles.use_denoising=True;s.render.resolution_x=a.width;s.render.resolution_y=a.width*9//16;s.render.resolution_percentage=100;s.render.image_settings.file_format='PNG';s.view_settings.view_transform='Standard';s.view_settings.look='None';s.view_settings.exposure=.5
rigs=sorted((r/'rendering').glob('rig-*.blend'))
if not rigs:raise FileNotFoundError('Original Lab lighting/material rig is required')
rig=min(rigs,key=lambda p:abs(int(p.stem.split('-')[-1])-frames[0]['source_frame']))
settings_path=rig.with_name(rig.name.replace('rig-','settings-')).with_suffix('.json')
if rig.exists():
 with bpy.data.libraries.load(str(rig),link=False)as(src,dst):dst.materials=src.materials;dst.worlds=src.worlds;dst.objects=src.objects
 for ob in dst.objects:
  if ob and ob.type in ['LIGHT','EMPTY']:s.collection.objects.link(ob)
 settings=json.loads(settings_path.read_text());s.world=bpy.data.worlds.get(settings['world_name']);s.view_settings.view_transform=settings['view_transform'];s.view_settings.look=settings['look'];s.view_settings.exposure=settings['exposure'];s.view_settings.gamma=settings['gamma']
 for key,val in settings['cycles'].items():setattr(s.cycles,key,val)
 # These resources must travel with the asset, not resolve on the author machine.
 missing=[im.name for im in bpy.data.images if im.source=='FILE' and not im.packed_file and not Path(bpy.path.abspath(im.filepath)).exists()]
 if missing:raise FileNotFoundError('Unpacked image dependencies: '+', '.join(missing))
else:
 s.world=bpy.data.worlds.new('Neutral room');s.world.use_nodes=True;s.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.4,.4,.4,1);s.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.35
 library=r/'materials/material-library.blend'
 if library.exists():
  with bpy.data.libraries.load(str(library),link=False)as(src,dst):dst.materials=src.materials
mat={}
for mid,m in meta.items():
 ma=bpy.data.materials.get(m['name'])
 if ma is None:
  ma=bpy.data.materials.new(m['name']);ma.use_nodes=True;n=ma.node_tree.nodes.get('Principled BSDF');n.inputs['Base Color'].default_value=m['rgba'];n.inputs['Roughness'].default_value=m['roughness'];n.inputs['Metallic'].default_value=m['metallic']
  if m.get('texture'):
   tex=ma.node_tree.nodes.new('ShaderNodeTexImage');tex.image=bpy.data.images.load(str(r/m['texture']));ma.node_tree.links.new(tex.outputs['Color'],n.inputs['Base Color'])
 mat[mid]=ma
poses={o['id']:np.load(r/o['pose_file'],mmap_mode='r')for o in objects};obs={};last={}
for o in objects:
 me=bpy.data.meshes.new(o['id']);ob=bpy.data.objects.new(o['name'],me);s.collection.objects.link(ob);obs[o['capture_key']]=ob
cd=bpy.data.cameras.new('Replay camera');cam=bpy.data.objects.new('Replay camera',cd);s.collection.objects.link(cam);s.camera=cam;cd.clip_start=.001
for name,pos,energy,size in ([] if rig.exists() else [('Key',(0,.5,1.8),110,1.5),('Fill',(-.8,.3,1.2),40,1.5)]):
 light=bpy.data.lights.new(name,'AREA');light.energy=energy;light.shape='DISK';light.size=size;ob=bpy.data.objects.new(name,light);s.collection.objects.link(ob);ob.location=pos;ob.rotation_euler=(Vector((0,.45,.1))-ob.location).to_track_quat('-Z','Y').to_euler()
ids=range(len(frames))if a.frames=='all'else map(int,a.frames.split(','))
for i in ids:
 fr=frames[i]
 for ob in obs.values():ob.hide_render=True
 for o in objects:
  key=o['capture_key']
  if key not in fr['objects']:continue
  ob=obs[key];ob.hide_render=False;row=fr['objects'][key]
  if last.get(key)!=row['file']:
   z=np.load(r/row['file']);me=ob.data;me.clear_geometry();me.from_pydata(z['v'].tolist(),[],z['f'].tolist());me.materials.clear();me.materials.append(mat[row['material']]);me.update()
   if len(z['uv']):
    uv=z['uv'][np.array([x.vertex_index for x in me.loops])].astype(np.float32)
    for name in ['UVMap','Michigan CSE fixed garment coordinates','PhotoSurfaceUV']:
     layer=me.uv_layers.get(name)or me.uv_layers.new(name=name);layer.data.foreach_set('uv',uv.ravel())
   for poly in me.polygons:poly.use_smooth=True
   if 'n'in z:
    try:me.normals_split_custom_set_from_vertices(z['n'].tolist())
    except (RuntimeError,AttributeError):pass
   last[key]=row['file']
  ob.matrix_world=Matrix(poses[o['id']][i].tolist())
 T=np.array(fr['camera_to_world']);rw,rh=fr['resolution'];px,py=fr['pixel_aspect'];cd.sensor_fit='HORIZONTAL';cd.sensor_width=fr['camera_sensor_mm'];cd.lens=fr['camera_lens_mm'];cd.shift_x,cd.shift_y=fr['camera_shift'];s.render.pixel_aspect_x=px;s.render.pixel_aspect_y=py
 if a.camera=='custom':
  theta=np.deg2rad(a.azimuth);rot=np.array([[np.cos(theta),-np.sin(theta),0],[np.sin(theta),np.cos(theta),0],[0,0,1]]);f=-T[:3,2];target=T[:3,3]+f*(-T[2,3]/f[2]);T[:3,3]=target+rot@(T[:3,3]-target);T[:3,:3]=rot@T[:3,:3]
 cam.matrix_world=Matrix(T.tolist());s.render.filepath=str(out/f'{i:04d}.png');cycles_device.render_still(s)
 (out/f'{i:04d}.render.json').write_text(json.dumps({'case':a.case,'frame':i,'source_frame':fr['source_frame'],'camera':a.camera,'rig':rig.name,'lights':[ob.name for ob in s.objects if ob.type=='LIGHT'],'material_count':len(mat),'packed_images':sum(bool(im.packed_file) for im in bpy.data.images),'physics_steps':0,'width':s.render.resolution_x,'height':s.render.resolution_y},indent=2))
print(json.dumps({'case':a.case,'output':str(out),'physics_steps':0}))
