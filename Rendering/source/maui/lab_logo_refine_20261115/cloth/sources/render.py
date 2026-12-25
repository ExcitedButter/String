"""Reference-informed Cycles appearance rendering of frozen physical trajectories."""
from pathlib import Path
import argparse,hashlib,json,math,time,os
import bpy,numpy as np
from mathutils import Matrix,Vector

ap=argparse.ArgumentParser()
ap.add_argument('--case',required=True,choices=['rope','cloth','shuffle'])
ap.add_argument('--scene-root',required=True);ap.add_argument('--camera-file');ap.add_argument('--lab-camera-file')
ap.add_argument('--third-person-camera-file')
ap.add_argument('--table-layout',required=True);ap.add_argument('--material-map',required=True)
ap.add_argument('--look',choices=['lab','beige'],required=True)
ap.add_argument('--output',required=True);ap.add_argument('--references',required=True)
ap.add_argument('--view',choices=['head','left_wrist','right_wrist'],required=True)
ap.add_argument('--frames');ap.add_argument('--start',type=int,default=0);ap.add_argument('--count',type=int)
ap.add_argument('--width',type=int,default=1280);ap.add_argument('--height',type=int,default=720)
ap.add_argument('--samples',type=int,default=128);ap.add_argument('--profile',choices=['neutral','soft'],default='soft')
ap.add_argument('--draft-cpu',action='store_true',help='Small appearance checks only; never a final CPU fallback.')
ap.add_argument('--display-offset-y',type=float,default=0.)
args=ap.parse_args();display_shift=np.array([0.,args.display_offset_y,0.]);display_matrix=np.eye(4);display_matrix[:3,3]=display_shift;root=Path(args.scene_root);out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
refs=Path(args.references);info=json.loads((root/'scene.json').read_text());z=np.load(root/'scene.npz')
material_map=json.loads(Path(args.material_map).read_text());role_map=material_map['roles']
assert material_map['counts']['silver_hand']==60 and material_map['counts']['black_arm']==12
poses=z['transforms'];N=len(poses);vi=['head','left_wrist','right_wrist'].index(args.view)
assert N==info['frames']
if args.case=='shuffle':cameras=z['cameras'];fovy=info['fovy_deg'][vi]
else:
    cameras=np.load(args.camera_file)['poses'];fovy=([65,80,80] if args.case=='rope' else [48,80,80])[vi]
if args.lab_camera_file:
    camera_input=np.load(args.lab_camera_file);cameras=camera_input['poses'];fovy=float(camera_input['fovy_deg'][vi])
assert len(cameras)==N
frames=[int(x) for x in args.frames.split(',')] if args.frames else list(range(args.start,min(N,args.start+(args.count or N))))
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=args.samples
s.cycles.use_adaptive_sampling=False;s.cycles.use_denoising=True;s.cycles.denoising_use_gpu=True
s.cycles.max_bounces=8;s.cycles.diffuse_bounces=4;s.cycles.glossy_bounces=4;s.cycles.transparent_max_bounces=8
s.render.use_persistent_data=True;s.render.threads_mode='FIXED';s.render.threads=4
prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='CUDA';prefs.get_devices()
devices=[d for d in prefs.devices if d.type=='CUDA']
if args.draft_cpu or os.environ.get('MATCH_DEVICE')=='CPU':
    assert not args.draft_cpu or (len(frames)<=3 and args.samples<=32 and max(args.width,args.height)<=640)
    s.cycles.device='CPU';s.cycles.denoising_use_gpu=False;s.render.threads=2
else:
    if not devices:raise RuntimeError('A CUDA GPU is required; refusing CPU fallback')
    for d in prefs.devices:d.use=d.type=='CUDA'
    s.cycles.device='GPU'
s.render.resolution_x=args.width;s.render.resolution_y=args.height;s.render.resolution_percentage=100
s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.render.image_settings.compression=15
s.render.fps=int(info['fps']);s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
s.view_settings.exposure=.30
s.world=bpy.data.worlds.new('Shared laboratory indirect illumination');s.world.use_nodes=True
s.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.78,.80,.83,1)
s.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.60

def material(name,color,metal=0,rough=.5):
    m=bpy.data.materials.new(name);m.use_nodes=True;p=m.node_tree.nodes['Principled BSDF']
    p.inputs['Base Color'].default_value=(*color,1);p.inputs['Metallic'].default_value=metal;p.inputs['Roughness'].default_value=rough
    return m

def micro(m,scale,roughness,depth,strength=.12,uv=False):
    n=m.node_tree.nodes;l=m.node_tree.links;p=n['Principled BSDF'];tc=n.new('ShaderNodeTexCoord')
    noise=n.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=scale;noise.inputs['Detail'].default_value=2
    l.new(tc.outputs['UV' if uv else 'Generated'],noise.inputs['Vector'])
    ramp=n.new('ShaderNodeMapRange');ramp.inputs['To Min'].default_value=roughness[0];ramp.inputs['To Max'].default_value=roughness[1]
    l.new(noise.outputs['Fac'],ramp.inputs['Value']);l.new(ramp.outputs['Result'],p.inputs['Roughness'])
    bump=n.new('ShaderNodeBump');bump.inputs['Distance'].default_value=depth;bump.inputs['Strength'].default_value=strength
    l.new(noise.outputs['Fac'],bump.inputs['Height']);l.new(bump.outputs['Normal'],p.inputs['Normal'])

arm=material('Black anodized robot housing',(.025,.029,.034),.20,.45);micro(arm,650,(.33,.43),.000004)
palm=material('Satin silver palm cover',(.66,.69,.73),.55,.30);micro(palm,1000,(.28,.34),.000003)
finger=material('Fine brushed finger shells',(.68,.71,.75),.65,.28);micro(finger,900,(.26,.33),.000003)
finger.node_tree.nodes['Principled BSDF'].inputs['Anisotropic'].default_value=.18
rubber=material('Gray elastomer contact pads',(.055,.06,.065),0,.80);micro(rubber,400,(.71,.84),.00001)
rope=material('Red textile rope',(.19,.004,.007),0,.83)
rope.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.30
rope.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.23
micro(rope,450,(.72,.84),.000025,.18,True)
# Broad braid shading remains attached to the saved capsule UVs. It never displaces the surface.
rn=rope.node_tree.nodes;rl=rope.node_tree.links;rp=rn['Principled BSDF']
tc=rn.new('ShaderNodeTexCoord');sp=rn.new('ShaderNodeSeparateXYZ');rl.new(tc.outputs['UV'],sp.inputs[0])
def braid_math(op,left,right=None):
    q=rn.new('ShaderNodeMath');q.operation=op
    if isinstance(left,(int,float)):q.inputs[0].default_value=left
    else:rl.new(left,q.inputs[0])
    if right is not None:
        if isinstance(right,(int,float)):q.inputs[1].default_value=right
        else:rl.new(right,q.inputs[1])
    return q.outputs[0]
u=braid_math('MULTIPLY',sp.outputs['X'],math.tau*12);v=braid_math('MULTIPLY',sp.outputs['Y'],math.tau*12)
weave=braid_math('MAXIMUM',braid_math('SINE',braid_math('ADD',u,v)),braid_math('SINE',braid_math('SUBTRACT',u,v)))
braid=rn.new('ShaderNodeBump');braid.inputs['Strength'].default_value=.18;braid.inputs['Distance'].default_value=.00010
rl.new(weave,braid.inputs['Height'])
old_bump=next(n for n in rn if n.type=='BUMP' and n!=braid);rl.new(old_bump.outputs['Normal'],braid.inputs['Normal'])
rl.new(braid.outputs['Normal'],rp.inputs['Normal'])
brass=material('Brushed brass end caps',(.53,.31,.063),.90,.29);micro(brass,700,(.23,.35),.000003)
cotton=material('Mustard yellow cotton knit',(.56,.255,.010),0,.82)
cotton.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.22
cotton.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.19
micro(cotton,1700,(.78,.88),.000016,.18,True)
red=material('Red coated paper cards',(.52,.012,.018),0,.40);micro(red,1200,(.35,.46),.000002,.06,True)
blue=material('Blue coated paper cards',(.012,.047,.43),0,.40);micro(blue,1200,(.35,.46),.000002,.06,True)
paper=material('Clean neutral white satin worktop',(.78,.79,.80),0,.65)
paper.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.24
micro(paper,1700,(.61,.71),.000003,.06)
curtain=material('Black woven laboratory enclosure',(.008,.010,.013),0,.95)
curtain.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.15
curtain.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.15
micro(curtain,400,(.88,.98),.000015)
curtain.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.05
cn=curtain.node_tree.nodes;cl=curtain.node_tree.links;ct=cn.new('ShaderNodeTexImage')
ct.image=bpy.data.images.load(str(refs/'curtain-albedo.png'));ct.extension='REPEAT'
cl.new(ct.outputs['Color'],cn['Principled BSDF'].inputs['Base Color'])
steel=material('Dark bench extrusion',(.09,.105,.12),.75,.34)
black=material('Matte mounting hardware',(.012,.015,.020),.18,.48)
wall=material('Off white room wall',(.47,.49,.49),0,.88)

def mesh(name,verts,faces,mat,smooth=False):
    me=bpy.data.meshes.new(name);me.from_pydata(verts,[],faces);me.update();ob=bpy.data.objects.new(name,me);s.collection.objects.link(ob);me.materials.append(mat)
    if smooth:
        for p in me.polygons:p.use_smooth=True
    return ob

def set_uv(ob,coords):
    layer=ob.data.uv_layers.new(name='Object fixed material coordinates');ids=np.empty(len(ob.data.loops),np.int32)
    ob.data.loops.foreach_get('vertex_index',ids);layer.data.foreach_set('uv',np.asarray(coords,dtype=np.float32)[ids].ravel())

def cube(name,pos,size,mat,bevel=0):
    bpy.ops.mesh.primitive_cube_add(size=2,location=pos);o=bpy.context.object;o.name=name;o.scale=np.array(size)/2
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);o.data.materials.append(mat)
    if bevel:
        b=o.modifiers.new('Manufactured edge radius','BEVEL');b.width=bevel;b.segments=3
        o.modifiers.new('Corner normals','WEIGHTED_NORMAL')
    return o

def capsule(name,r,h,phase):
    # Identical tessellation and surface coordinates to the previous saved-geometry renderer.
    verts=[];faces=[];uv=[];sides=64;half=10
    rings=[(-h+r*math.sin(-math.pi/2+j*math.pi/(2*half)),r*math.cos(-math.pi/2+j*math.pi/(2*half))) for j in range(half+1)]
    rings += [(h+r*math.sin(j*math.pi/(2*half)),r*math.cos(j*math.pi/(2*half))) for j in range(half+1)]
    for zz,rr in rings:
        for i in range(sides):verts.append((rr*math.cos(math.tau*i/sides),rr*math.sin(math.tau*i/sides),zz))
    for j in range(len(rings)-1):
        for i in range(sides):
            ni=(i+1)%sides;faces.append((j*sides+i,j*sides+ni,(j+1)*sides+ni,(j+1)*sides+i))
            u0=i/sides;u1=(i+1)/sides;v0=(rings[j][0]+phase)/(math.tau*r);v1=(rings[j+1][0]+phase)/(math.tau*r)
            uv.extend([(u0,v0),(u1,v0),(u1,v1),(u0,v1)])
    ob=mesh(name,verts,faces,rope,True);layer=ob.data.uv_layers.new();layer.data.foreach_set('uv',np.asarray(uv,np.float32).ravel());return ob

def robot_material(g):
    role=role_map[str(g['id'])]
    if role=='silver_hand':
        return palm if any(t in g['name'].lower() for t in ['wrist','flange','c_mc']) else finger
    if role=='black_arm':return arm
    name=g['name']
    if name.startswith('serve_plate_'):return ceramic
    if name.startswith('rope_geom'):return rope
    if name.startswith('end_proxy'):return brass
    if g['type']==0 or name in ['table','rail']:return paper
    raise ValueError(('Unclassified displayed geometry',g['id'],name))

objects=[];gids=[];cache={};phase=0.
for j,g in enumerate(info['geoms']):
    if g['type']==0 or g['name'] in ['table','rail']:continue
    kind=g['type'];name=g['name'];size=g['size'];mat=robot_material(g)
    if kind==7:
        mid=g['mesh'];key=(mid,mat.name)
        if key not in cache:
            ob=mesh(name,z[f'mesh_{mid}_verts'].tolist(),z[f'mesh_{mid}_faces'].tolist(),mat,True)
            if f'mesh_{mid}_normals' in z:
                normals=z[f'mesh_{mid}_normals'][z[f'mesh_{mid}_facenormals'].ravel()]
                ob.data.normals_split_custom_set(normals.tolist())
            cache[key]=ob.data
        else:ob=bpy.data.objects.new(name,cache[key]);s.collection.objects.link(ob)
    elif kind==3:
        ob=capsule(name,size[0],size[1],phase if name.startswith('rope_geom') else 0)
        if name.startswith('rope_geom'):phase+=2*size[1]
        ob.data.materials[0]=mat
    elif kind==6:ob=cube(name,(0,0,0),np.asarray(size)*2,mat)
    elif kind==5:
        bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=size[0],depth=2*size[1]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(mat)
    elif kind==2:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=64,ring_count=32,radius=size[0]);ob=bpy.context.object;ob.name=name;ob.data.materials.append(mat)
    else:raise RuntimeError(('Unsupported frozen geometry',kind,name))
    ob.rotation_mode='QUATERNION';objects.append(ob);gids.append(j)

deforms=[]
if args.case=='cloth':
    a=np.load(root/'cloth.npy',mmap_mode='r');ob=mesh('Unchanged saved garment',a[0].tolist(),z['cloth_faces'].tolist(),cotton,True)
    rest=root/'reference.obj'
    rest=np.array([list(map(float,l.split()[1:4])) for l in rest.read_text().splitlines() if l.startswith('v ')]) if rest.exists() else a[0]
    _,_,basis=np.linalg.svd(rest-rest.mean(0),full_matrices=False);set_uv(ob,(rest-rest.mean(0))@basis[:2].T)
    # Permanent material coordinates on the undeformed garment: never a screen overlay.
    print_uv=np.column_stack([(rest[:,0]+.36)/.78,(rest[:,1]+.48)/.80])
    layer=ob.data.uv_layers.new(name='Michigan CSE fixed garment coordinates')
    loop_ids=np.empty(len(ob.data.loops),np.int32);ob.data.loops.foreach_get('vertex_index',loop_ids)
    layer.data.foreach_set('uv',np.asarray(print_uv,dtype=np.float32)[loop_ids].ravel())
    ob.data.uv_layers.active_index=0
    ink=cotton.copy();ink.name='Michigan Block M and CSE chest print'
    nodes=ink.node_tree.nodes;links=ink.node_tree.links;bs=nodes['Principled BSDF']
    tex=nodes.new('ShaderNodeTexImage');tex.image=bpy.data.images.load(str(Path(__file__).resolve().parent.parent/'inputs/michigan-cse-atlas.png'));tex.extension='EXTEND';tex.interpolation='Linear'
    uvn=nodes.new('ShaderNodeUVMap');uvn.uv_map=layer.name;links.new(uvn.outputs['UV'],tex.inputs['Vector'])
    mix=nodes.new('ShaderNodeMixRGB');mix.blend_type='MIX';mix.inputs[1].default_value=bs.inputs['Base Color'].default_value
    # Calibrate the two ink albedos from the actual worn shirt, keeping every atlas pixel and alpha unchanged.
    _palette=json.loads(Path(os.environ['LOGO_PALETTE']).read_text())
    def _linear_hex(h):
        x=np.array([int(h[j:j+2],16)/255 for j in [1,3,5]])
        return np.where(x<=.04045,x/12.92,((x+.055)/1.055)**2.4)
    _dark=_linear_hex(_palette['dark_ink_srgb']);_light=_linear_hex(_palette['light_ink_srgb'])
    _old_dark=_linear_hex('#00274C');_old_light=_linear_hex('#F0F0E6');_luma=np.array([.2126,.7152,.0722])
    _bw=nodes.new('ShaderNodeRGBToBW');links.new(tex.outputs['Color'],_bw.inputs['Color'])
    _range=nodes.new('ShaderNodeMapRange');_range.clamp=True;_range.inputs['From Min'].default_value=float(_old_dark@_luma);_range.inputs['From Max'].default_value=float(_old_light@_luma);links.new(_bw.outputs[0],_range.inputs['Value'])
    _ink_mix=nodes.new('ShaderNodeMixRGB');_ink_mix.blend_type='MIX';_ink_mix.inputs[1].default_value=(*_dark,1);_ink_mix.inputs[2].default_value=(*_light,1);links.new(_range.outputs['Result'],_ink_mix.inputs[0])
    links.new(tex.outputs['Alpha'],mix.inputs[0]);links.new(_ink_mix.outputs[0],mix.inputs[2]);links.new(mix.outputs[0],bs.inputs['Base Color'])
    ob.data.materials.append(ink)
    # The original mesh has a front and back. Print only its upward-facing rest surface.
    rf=z['cloth_faces'];normals=np.cross(rest[rf[:,1]]-rest[rf[:,0]],rest[rf[:,2]]-rest[rf[:,0]])
    for poly,norm in zip(ob.data.polygons,normals):
        if norm[2]>1e-14:poly.material_index=1

    deforms.append((ob,a));center=np.median(a[0,:,:2],axis=0)
elif args.case=='shuffle':
    for ci,card in enumerate(info['cards']):
        a=z[f'card_{ci}_verts'];ob=mesh(card['name'],a[0].tolist(),z[f'card_{ci}_faces'].tolist(),red if card['side']=='red' else blue)
        _,_,basis=np.linalg.svd(a[0]-a[0].mean(0),full_matrices=False);set_uv(ob,(a[0]-a[0].mean(0))@basis[:2].T)
        deforms.append((ob,a))
    center=np.asarray(info['table_center_xy'])
else:
    ids=[j for j,g in enumerate(info['geoms']) if g['name'].startswith('rope_geom')];center=np.median(poses[0,ids,:2,3],axis=0)

# A rigid presentation translation of the complete setup, never a state edit.
for _ob,_a in deforms:_ob.matrix_world=Matrix(display_matrix.tolist())
if 'surface_ob' in locals():surface_ob.matrix_world=Matrix(display_matrix.tolist())

# Snapshot every task object, including the separately reconstructed bread surface.
task_objects=set(s.objects)
task_materials={ob:tuple(m.name for m in ob.data.materials) for ob in task_objects if ob.type=='MESH'}
from appearance_environment import build_environment
table_layout_audit,environment_frame,environment_description=build_environment(globals())
assert all(tuple(m.name for m in ob.data.materials)==names for ob,names in task_materials.items()), 'Task appearance was overwritten by the background'
original_camera_hash=hashlib.sha256(memoryview(np.ascontiguousarray(cameras)).cast('B')).hexdigest()
if args.third_person_camera_file:
    camera_override=np.load(args.third_person_camera_file);cameras=camera_override['poses'];fovy=float(camera_override['fovy_deg'][vi]);assert len(cameras)==N
cd=bpy.data.cameras.new('Frozen '+args.view+' camera');cam=bpy.data.objects.new(cd.name,cd);s.collection.objects.link(cam);s.camera=cam
cd.sensor_fit='VERTICAL';cd.sensor_height=24;cd.lens=12/math.tan(math.radians(fovy/2));cd.clip_start=.002;cd.clip_end=10;cam.rotation_mode='QUATERNION'

# Native RGB intrinsics from the saved 4D camera fit. Preserve principal point
# and fx/fy, rather than substituting a centred generic field of view.
if args.lab_camera_file and 'intrinsics_K' in camera_input.files:
    _K=camera_input['intrinsics_K'].astype(float).copy()
    _wh=camera_input['intrinsics_resolution'].astype(float)
    _K[0]*=args.width/_wh[0];_K[1]*=args.height/_wh[1]
    _fx,_fy,_cx,_cy=_K[0,0],_K[1,1],_K[0,2],_K[1,2]
    s.render.pixel_aspect_x=1;s.render.pixel_aspect_y=float(_fx/_fy)
    cd.sensor_fit='HORIZONTAL';cd.sensor_width=36.;cd.lens=float(_fx*36/args.width)
    cd.shift_x=float((args.width/2-_cx)/args.width)
    cd.shift_y=float((_cy-args.height/2)*(_fx/_fy)/args.width)
    cam.matrix_world=Matrix(cameras[frames[0],vi].tolist())
    bpy.context.view_layer.update()
    from bpy_extras.object_utils import world_to_camera_view
    _test=[]
    for _p in [(0,0,1),(.12,.08,1.1),(-.14,.16,1.4)]:
        _q=np.array(_p);_world=cam.matrix_world@Vector((_q[0],-_q[1],-_q[2]))
        _ndc=world_to_camera_view(s,cam,_world);_actual=np.array([_ndc.x*args.width,(1-_ndc.y)*args.height])
        _pred=(_K@_q)[:2]/_q[2];_test.append(float(np.max(abs(_actual-_pred))))
    assert max(_test)<.002,('Native intrinsic projection mismatch',_test)


# Preserve the original first-person pose and FOV, using its complete native sensor.
def crop_photo_output(path,fi):
    # Selected original Agent room is rendered directly, without photo compositing.
    return

def sha(a):return hashlib.sha256(memoryview(np.ascontiguousarray(a)).cast('B')).hexdigest()
source_hash=sha(poses);camera_hash=sha(cameras);deform_hashes={ob.name:(info['cloth_vertex_sha256'] if args.case=='cloth' else sha(a)) for ob,a in deforms}
max_pose_error=0.;max_vertex_error=0.;max_camera_error=0.;started=time.monotonic();completed=[]
for fi in frames:
    path=out/f'frame-{fi:04d}.png'
    if path.exists():
        with path.open('rb') as f:
            f.seek(-12,2)
            if f.read()==b'\x00\x00\x00\x00IEND\xaeB`\x82':completed.append(fi);continue
    for ob,j in zip(objects,gids):
        ob.matrix_world=Matrix((display_matrix@poses[fi,j]).tolist())
        max_pose_error=max(max_pose_error,float(np.abs(np.linalg.inv(display_matrix)@np.array(ob.matrix_world)-poses[fi,j]).max()))
    for ob,a in deforms:
        ob.data.vertices.foreach_set('co',a[fi].ravel());ob.data.update()
        actual=np.empty_like(a[fi],dtype=np.float32);ob.data.vertices.foreach_get('co',actual.ravel())
        max_vertex_error=max(max_vertex_error,float(np.abs(actual-a[fi]).max()))
    assert max_pose_error<2e-6 and max_vertex_error<1e-6,(max_pose_error,max_vertex_error)
    cam.matrix_world=Matrix(cameras[fi,vi].tolist())
    max_camera_error=max(max_camera_error,float(np.abs(np.array(cam.matrix_world)-cameras[fi,vi]).max()))
    assert max_camera_error<2e-6
    s.cycles.seed=79
    s.render.filepath=str(path);__import__('matched_camera').render(s,cam,fi,bpy.ops.render.render);crop_photo_output(path,fi);completed.append(fi)
    status=dict(case=args.case,view=args.view,completed=len(completed),total=len(frames),last_frame=fi,elapsed_s=time.monotonic()-started)
    (out/'progress.json').write_text(json.dumps(status));print('FRAME',json.dumps(status),flush=True)
audit=dict(display_translation_world_m=display_shift.tolist(),geometry_audited_after_removing_display_translation=True,camera_shifted=False,case=args.case,view=args.view,rendered_indices=completed,source_frame_count=N,fps=info['fps'],resolution=[args.width,args.height],
           background_preserved_after_foreground_tonemapping=False,fixed_image_crop='None; original Agent room, native sensor',engine='Cycles',backend='CPU draft only' if args.draft_cpu else 'CUDA',devices=[] if args.draft_cpu else [d.name for d in devices],samples=args.samples,adaptive_sampling=False,denoising=True,
           source_transform_sha256=source_hash,source_camera_sha256=camera_hash,original_camera_sha256=original_camera_hash,designed_third_person=bool(args.third_person_camera_file),source_deform_sha256=deform_hashes,
           max_transform_matrix_error=max_pose_error,max_deform_vertex_error_m=max_vertex_error,physics_steps=0,
           max_camera_matrix_error=max_camera_error,
           geometry_modifiers_on_task_objects=[],appearance_revision='real-shirt-ink-palette-v2',logo_palette=_palette,logo_palette_sha256=hashlib.sha256(Path(os.environ['LOGO_PALETTE']).read_bytes()).hexdigest(),atlas_sha256=hashlib.sha256((Path(__file__).resolve().parent.parent/'inputs/michigan-cse-atlas.png').read_bytes()).hexdigest(),cloth_print='Block M, CSE and Computer Science and Engineering; fixed reference-garment UVs; front only',profile=args.look,source_scope=info.get('scope'),
           material_assignment_counts=material_map['counts'],sharpa_hand_material='silver on all60 palm/finger/tip geometries;0black',environment_frame=environment_frame.tolist(),table_layout=table_layout_audit,
           environment=environment_description,
           limitations=['Room dimensions and light/reflectance parameters estimated from photos, not metrically or photometrically calibrated.',
                        'Designed third-person camera; not calibrated real footage.',
                        'Appearance render of saved trajectories; does not establish a new physical success.'],elapsed_s=time.monotonic()-started)
(out/f'audit-{frames[0]:04d}.json').write_text(json.dumps(audit,indent=2));print('COMPLETE',args.case,args.view,flush=True)
