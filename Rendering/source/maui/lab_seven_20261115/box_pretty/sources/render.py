"""Render saved full-box states in the shared straight-edged Lab environment."""
from pathlib import Path
import json,os,argparse,hashlib,time,math
import numpy as np,bpy
from mathutils import Matrix,Vector
P=argparse.ArgumentParser();P.add_argument('--frames',default='0,600,1100,1631');P.add_argument('--out',default='preview');a=P.parse_args()
R=Path('/data/hymanzzs/codex/lab_seven_20261115/box_pretty');O=R/a.out;O.mkdir(exist_ok=True)
info=json.loads((R/'scene.json').read_text());z=np.load(R/'scene.npz');poses=z['poses'];display_map=json.loads((R/'display-map.json').read_text())
assert hashlib.sha256(np.ascontiguousarray(poses).tobytes()).hexdigest()==info['poses_sha256']
bpy.ops.wm.read_factory_settings(use_empty=True);s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=64;s.cycles.use_adaptive_sampling=True;s.cycles.adaptive_threshold=.025;s.cycles.adaptive_min_samples=16;s.cycles.use_denoising=True;s.cycles.max_bounces=8;s.cycles.device='CPU';s.cycles.denoising_use_gpu=False;s.render.use_persistent_data=True;s.render.threads_mode='FIXED';s.render.threads=4
s.render.resolution_x=1280;s.render.resolution_y=720;s.render.resolution_percentage=100;s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.render.image_settings.compression=12
if os.environ.get('MATCH_DEVICE')=='GPU':
    preferences=bpy.context.preferences.addons['cycles'].preferences;preferences.compute_device_type='CUDA';preferences.get_devices();devices=[d for d in preferences.devices if d.type=='CUDA'];assert len(devices)==1
    for d in preferences.devices:d.use=d.type=='CUDA'
    s.cycles.device='GPU';s.cycles.denoising_use_gpu=True
s.world=bpy.data.worlds.new('Neutral Lab');s.world.use_nodes=True;s.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.1,.1,.1,1);s.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.35;s.view_settings.view_transform='Standard';s.view_settings.look='None';s.view_settings.exposure=.65
def mat(name,color,metal=0,rough=.5):
    m=bpy.data.materials.new(name);m.use_nodes=True;p=m.node_tree.nodes['Principled BSDF'];p.inputs['Base Color'].default_value=(*color,1);p.inputs['Metallic'].default_value=metal;p.inputs['Roughness'].default_value=rough;return m
arm=mat('Satin black YAM',(.038,.043,.048),.55,.38);hand=mat('Silver Sharpa',(.43,.46,.48),.42,.31);card=mat('Natural brown carton',(.30,.18,.08),0,.84)
def mesh(name,v,f,material):
    me=bpy.data.meshes.new(name);me.from_pydata(v,[],f);me.update();me.materials.append(material);ob=bpy.data.objects.new(name,me);s.collection.objects.link(ob);return ob
objects=[];shared={};variant_objects=[]
for g in info['parts']:
    material=arm if g['role']=='black_arm'else hand if g['role']=='silver_hand'else card
    kind=g['type'];size=g['size'];name=g['name']
    if kind==7:
        key=(g['mesh'],material.name)
        if key not in shared:
            ob=mesh(name,z[f"verts_{g['mesh']}"].tolist(),z[f"faces_{g['mesh']}"].tolist(),material);shared[key]=ob.data
            for p in ob.data.polygons:p.use_smooth=g['role']!='object'
        else:ob=bpy.data.objects.new(name,shared[key]);s.collection.objects.link(ob)
    elif kind==6:
        bpy.ops.mesh.primitive_cube_add(size=2);ob=bpy.context.object;ob.name=name;ob.scale=size;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);ob.data.materials.append(material)
    elif kind==5:
        bpy.ops.mesh.primitive_cylinder_add(vertices=40,radius=size[0],depth=2*size[1]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(material)
    elif kind in [2,3]:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=24,ring_count=12,radius=size[0]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(material)
        if kind==3:ob.scale=np.array(size)/size[0]
    elif kind==4:
        rr,hh=size[:2];v=[];f=[];rings=[(-hh+rr*math.sin(t),rr*math.cos(t))for t in np.linspace(-math.pi/2,0,9)]+[(hh+rr*math.sin(t),rr*math.cos(t))for t in np.linspace(0,math.pi/2,9)]
        for zz,rad in rings:
            for t in np.linspace(0,2*math.pi,32,endpoint=False):v.append([rad*math.cos(t),rad*math.sin(t),zz])
        for j in range(len(rings)-1):
            for i in range(32):f.append([j*32+i,j*32+(i+1)%32,(j+1)*32+(i+1)%32,(j+1)*32+i])
        ob=mesh(name,v,f,material)
    else:raise ValueError((name,kind))
    ob.rotation_mode='QUATERNION';objects.append(ob)
for name,pos,power,size in [('Overhead',(.17,.83,1.9),51.3,1.9),('Room fill',(-.8,.2,1.5),10.8,2)]:
    l=bpy.data.lights.new(name,'AREA');l.energy=power;l.shape='DISK';l.size=size;ob=bpy.data.objects.new(name,l);s.collection.objects.link(ob);ob.location=pos;ob.rotation_euler=(Vector((0,.6,0))-ob.location).to_track_quat('-Z','Y').to_euler()
cd=bpy.data.cameras.new('Estimated robot Head1');cam=bpy.data.objects.new(cd.name,cd);s.collection.objects.link(cam);s.camera=cam;cd.clip_start=.001;cd.clip_end=100
placement=np.eye(4);placement[:3,3]=[-.1,.696121523803,0];poses=placement@poses
current_variant=-1
for output_fi in (range(900)if a.frames=='all'else list(map(int,a.frames.split(',')))):
    fi=int(display_map[output_fi])
    path=O/f'frame-{output_fi:04d}.png'
    if path.exists()and path.with_suffix('.json').exists():continue
    variant=int(z['variants'][fi])
    if variant!=current_variant:
        for j,g in enumerate(info['geometry_variants'][variant]['parts']):
            ob=objects[j];assert ob.name==g['name'],(ob.name,g['name'])
            if g['type']==7:
                material=arm if g['role']=='black_arm'else hand if g['role']=='silver_hand'else card
                key=(g['mesh'],material.name)
                if key not in shared:
                    tmp=mesh('variant_mesh',z[f"verts_{g['mesh']}"].tolist(),z[f"faces_{g['mesh']}"].tolist(),material);shared[key]=tmp.data
                    for poly in tmp.data.polygons:poly.use_smooth=g['role']!='object'
                    bpy.data.objects.remove(tmp,do_unlink=True)
                ob.data=shared[key]
            else:assert g['type']==info['parts'][j]['type'] and g['size']==info['parts'][j]['size'],('nonmesh geometry variant change',g['name'])
        current_variant=variant
    for j,ob in enumerate(objects):ob.matrix_world=Matrix(poses[fi,j].tolist())
    bpy.context.view_layer.update();error=max(float(abs(np.array(ob.matrix_world)-poses[fi,j]).max())for j,ob in enumerate(objects));assert error<2e-6
    s.cycles.seed=79;s.render.filepath=str(path);__import__('matched_camera').render(s,cam,output_fi,bpy.ops.render.render)
    path.with_suffix('.json').write_text(json.dumps(dict(output_frame=output_fi,frame=fi,source_state_sha256=info['source_state_hashes'][fi],pose_error=error,source_time_s=float(z['time_s'][fi]),physics_steps=0,source_modified=False,lighting='neutral.65EV',complete_source=True,original_video_frame=int(z['source_indices'][fi]),geometry_variant=variant,reference_video_sha256=info['reference_video_sha256'])))
    (O/'progress.json').write_text(json.dumps(dict(done=len(list(O.glob('frame-*.png'))),last_frame=fi,at=time.time())));print('FRAME',fi,flush=True)
