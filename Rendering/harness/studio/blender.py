"""Turn a validated, embedded GLB into an editable Cycles stage."""
import json
import math
import os
import sys
from pathlib import Path

import bpy
from mathutils import Vector
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from Rendering.harness.studio.cycles_device import assigned

options=json.loads(sys.argv[sys.argv.index('--')+1])
source=options['source']
action=options['action']

def summary(s):
    deps=bpy.context.evaluated_depsgraph_get()
    meshes=[o for o in s.objects if o.type=='MESH']
    triangles=0
    for obj in meshes:
        m=obj.evaluated_get(deps).data
        m.calc_loop_triangles()
        triangles+=len(m.loop_triangles)
    missing=[Path(bpy.path.abspath(i.filepath)).name for i in bpy.data.images if i.source=='FILE' and i.filepath and not i.packed_file and not Path(bpy.path.abspath(i.filepath)).is_file()]
    result={'meshes':len(meshes),'triangles':triangles,'actions':len(bpy.data.actions),
            'lights':sum(o.type=='LIGHT'for o in s.objects),'frame':s.frame_current,
            'range':[s.frame_start,s.frame_end],'missing':missing}
    if not meshes or not triangles or missing:raise ValueError(result)
    if action=='render':
        result['backend']=os.environ['STUDIO_RENDER_BACKEND']
    print('STUDIO '+json.dumps(result),flush=True)

def new_object(kind,data,s):
    ob=bpy.data.objects.new(kind,data)
    s.collection.objects.link(ob)
    return ob

def create():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s=bpy.context.scene
    s.name='Studio'
    s.render.fps=30
    s.render.fps_base=1.
    s.render.resolution_x,s.render.resolution_y=options['size']
    s.render.resolution_percentage=100
    s.render.image_settings.file_format='PNG'
    s.render.image_settings.color_mode='RGB'
    s.render.engine='CYCLES'
    s.cycles.samples=options['samples']
    s.cycles.use_denoising=True
    s.cycles.denoiser='OPENIMAGEDENOISE'
    s.cycles.max_bounces=10
    s.cycles.sample_clamp_indirect=7.
    s.view_settings.view_transform='AgX'
    s.view_settings.look='AgX - Medium High Contrast'
    bpy.ops.import_scene.gltf(filepath=source,merge_vertices=False)
    objs=[o for o in s.objects if o.type=='MESH']
    if not objs:raise ValueError('No polygon geometry in GLB')
    for o in s.objects:
        if o.type=='LIGHT':o.hide_render=True
    for img in bpy.data.images:
        if img.source=='FILE' and not img.packed_file:img.pack()
    ranges=[a.frame_range[:]for a in bpy.data.actions]
    s.frame_start=int(math.floor(min([a for a,b in ranges],default=0)))
    s.frame_end=max(s.frame_start+1,int(math.ceil(max([b for a,b in ranges],default=1))))
    frame=s.frame_start+round(options['time']*s.render.fps)
    if frame>s.frame_end and ranges:raise ValueError('Requested time is later than the GLB animation.')
    frame=min(frame,s.frame_end)
    angle=math.radians(options['angle'])
    direction=Vector((math.sin(angle),-math.cos(angle),.385)).normalized()
    orientation=(-direction).to_track_quat('-Z','Y')
    bounds=[]
    # Use evaluated geometry and sample animated extrema. A moving aperture
    # or a swinging mass can leave the box of its rest pose.
    frames=set(round(s.frame_start+(s.frame_end-s.frame_start)*k/24.)for k in range(25))|{frame}
    for n in sorted(frames):
        s.frame_set(n)
        deps=bpy.context.evaluated_depsgraph_get()
        for o in objs:
            obj=o.evaluated_get(deps)
            bounds.extend(orientation.inverted()@(obj.matrix_world@Vector(p))for p in obj.bound_box)
    s.frame_set(frame)
    lo=Vector(min(q[k]for q in bounds)for k in range(3))
    hi=Vector(max(q[k]for q in bounds)for k in range(3))
    center=orientation@((lo+hi)*.5)
    extent=hi-lo
    scale=extent.length
    if scale<1.e-6:raise ValueError('Degenerate bounds in GLB')
    cam=new_object('Studio camera',bpy.data.cameras.new('Studio camera'),s)
    s.camera=cam
    w,h=options['size']
    cam.data.type='ORTHO'
    cam.data.ortho_scale=1.155*max(w,h)*max(extent.x/w,extent.y/h)
    cam.data.clip_start=.001*scale
    cam.data.clip_end=100*scale
    cam.location=center+direction*scale*3
    cam.rotation_euler=orientation.to_euler()
    s.world=bpy.data.worlds.new('Warm white')
    s.world.use_nodes=True
    world=s.world.node_tree
    bg=world.nodes['Background']
    bg.inputs[0].default_value=(.64,.757,.92,1.)
    bg.inputs[1].default_value=.39
    visible=world.nodes.new('ShaderNodeBackground')
    visible.inputs[0].default_value=(.97,.947,.895,1.)
    visible.inputs[1].default_value=2.25
    view=world.nodes.new('ShaderNodeLightPath')
    mix=world.nodes.new('ShaderNodeMixShader')
    world.links.new(view.outputs['Is Camera Ray'],mix.inputs[0])
    world.links.new(bg.outputs[0],mix.inputs[1]);world.links.new(visible.outputs[0],mix.inputs[2])
    world.links.new(mix.outputs[0],world.nodes['World Output'].inputs[0])
    for label,delta,color,power,sz in [
       ('Window',(-.64,.83,1.17),(1.,.892,.766),47.,.98),
       ('Bounce',(1.15,.24,.83),(.71,.84,1.),24.,1.22),
       ('Edge',(.37,.91,-.92),(.97,.99,1.),72.,.75),
       ('Lower card',(-.65,-1.12,.23),(.93,.78,.68),12.,.72)]:
        o=new_object(label,bpy.data.lights.new(label,type='AREA'),s)
        o.location=center+orientation@Vector(delta)*scale
        o.rotation_euler=(center-o.location).to_track_quat('-Z','Y').to_euler()
        o.data.energy=power*scale*scale
        o.data.color=color;o.data.shape='DISK';o.data.size=scale*sz
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                space=area.spaces.active
                space.region_3d.view_perspective='CAMERA'
                space.overlay.show_overlays=False
                space.clip_start=.0001*scale
                space.clip_end=100.*scale
    s['Source file']=Path(source).name
    s['Lighting']='Four softboxes and an independent camera background'
    s.render.filepath='//studio-'
    bpy.context.preferences.filepaths.save_version=0
    if action=='save':bpy.ops.wm.save_as_mainfile(filepath=options['output'],compress=True,relative_remap=False,check_existing=False)
    else:
        assigned(s)
        s.cycles.denoising_use_gpu=False
        s.render.filepath=options['output']
        if 'FINISHED' not in bpy.ops.render.render(write_still=True):
            raise RuntimeError('Cycles did not finish the still')
    return s

if action=='inspect':
    bpy.ops.wm.open_mainfile(filepath=source,load_ui=False,use_scripts=False)
    summary(bpy.context.scene)
else:summary(create())
