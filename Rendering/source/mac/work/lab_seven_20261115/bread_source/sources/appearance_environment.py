"""Original robot-setup Agent appearance, applied to unchanged saved cases.

The user selected the right-hand panel from the original 81-frame comparison.
Reference: render_agent_reference.py and render_setup_agent.py (not appearance-v2).
"""
from pathlib import Path
import json, math
import numpy as np
import bpy
from mathutils import Matrix, Vector


def build_environment(ns):
    args=ns['args']; scene=ns['s']; make=ns['material']; _previous=set(scene.objects)
    import os
    lighting=json.loads(Path(os.environ['LAB_LIGHTING_PROFILE']).read_text()) if os.environ.get('LAB_LIGHTING_PROFILE') else {}
    assert args.look=='lab'
    layout=json.loads(Path(os.environ.get('MATCH_LAYOUT',args.table_layout)).read_text())
    c=np.array(layout['table_center_world'],float);c[2]=float(layout['surface_z'])
    B=np.column_stack([layout['right_world'],layout['forward_world'],[0,0,1]])
    W,D=float(layout['width_m']),float(layout['depth_m'])
    frame=np.eye(4);frame[:3,:3]=B;frame[:3,3]=c
    def point(local):return c+B@np.array(local,float)
    def old_point(world):
        # Original reference table frame: origin (-.025,.08,0), axes (-X,-Y,+Z).
        return point([-(world[0]+.025),-(world[1]-.08),world[2]])
    def set_surface(mat,color,metal,rough,spec):
        p=mat.node_tree.nodes['Principled BSDF'];links=mat.node_tree.links
        for key in ['Base Color','Metallic','Roughness','Specular IOR Level','Normal']:
            for link in list(p.inputs[key].links):links.remove(link)
        p.inputs['Base Color'].default_value=(*color,1)
        p.inputs['Metallic'].default_value=metal;p.inputs['Roughness'].default_value=rough
        p.inputs['Specular IOR Level'].default_value=spec
        p.inputs['Anisotropic'].default_value=0
    for name in ['palm','finger']:set_surface(ns[name],(.43,.46,.48),.42,.31,.28)
    set_surface(ns['arm'],(.038,.043,.048),.55,.38,.28)
    rope=ns['rope'];set_surface(rope,(.22,.0045,.006),0,.82,.25)
    p=rope.node_tree.nodes['Principled BSDF'];p.inputs['Sheen Weight'].default_value=.12
    p.inputs['Sheen Tint'].default_value=(.3,.008,.01,1)
    n=rope.node_tree.nodes;l=rope.node_tree.links
    geo=n.new('ShaderNodeNewGeometry');noise=n.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value=900;noise.inputs['Detail'].default_value=2
    bump=n.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.12;bump.inputs['Distance'].default_value=.00012
    l.new(geo.outputs['Position'],noise.inputs['Vector']);l.new(noise.outputs['Fac'],bump.inputs['Height']);l.new(bump.outputs['Normal'],p.inputs['Normal'])
    set_surface(ns['brass'],(.52,.33,.075),.92,.27,.5)
    scene.view_settings.view_transform='Standard';scene.view_settings.look='None'
    scene.view_settings.exposure=lighting.get('exposure_ev',0) if args.view=='head' else .8
    scene.render.film_transparent=False;scene.use_nodes=False
    bg=scene.world.node_tree.nodes['Background']
    for link in list(bg.inputs['Color'].links):scene.world.node_tree.links.remove(link)
    bg.inputs['Color'].default_value=tuple(lighting.get('world_color',[.08,.10,.09]))+(1,);bg.inputs['Strength'].default_value=lighting.get('world_strength',.35)
    for ob in list(scene.objects):
        if ob.type=='LIGHT':bpy.data.objects.remove(ob,do_unlink=True)
    for name,location,power,size in [('Observed broad overhead light',(-.18,-.12,1.9),38,1.9),('Weak room fill',(.8,.5,1.5),8,2.0)]:
        light=bpy.data.lights.new(name,'AREA');light.energy=power*lighting.get('light_power_multiplier',1);light.shape='DISK';light.size=size;light.color=tuple(lighting.get('light_color',[.88,1.,.94]))
        ob=bpy.data.objects.new(name,light);scene.collection.objects.link(ob);ob.location=old_point(location)
        ob.rotation_euler=(Vector(old_point((0,.1,0)))-ob.location).to_track_quat('-Z','Y').to_euler()
    env=make('Original lab tablecloth texture on its physical plane',(.65,.70,.66),0,.96)
    n=env.node_tree.nodes;l=env.node_tree.links;p=n['Principled BSDF'];p.inputs['Specular IOR Level'].default_value=.12
    geo=n.new('ShaderNodeNewGeometry');sub=n.new('ShaderNodeVectorMath');sub.operation='SUBTRACT';sub.inputs[1].default_value=c;l.new(geo.outputs['Position'],sub.inputs[0])
    def dot(axis):
        q=n.new('ShaderNodeVectorMath');q.operation='DOT_PRODUCT';q.inputs[1].default_value=axis;l.new(sub.outputs['Vector'],q.inputs[0]);return q.outputs['Value']
    xx,yy=dot(B[:,0]),dot(B[:,1])
    # Same source photograph, cropped by a planar homography of the visible
    # tabletop. Curtains have their own dark cloth material, so table edges
    # cannot bend upward when a lower viewpoint sees the room walls.
    points=[(-W/2,-D/2),(W/2,-D/2),(W/2,D/2),(-W/2,D/2)]
    uvpoints=[(85/1672,1-930/940),(1540/1672,1-930/940),(1213/1672,1-195/940),(500/1672,1-199/940)]
    rows=[];rhs=[]
    for (x,y),(u,v) in zip(points,uvpoints):
        rows.extend([[x,y,1,0,0,0,-u*x,-u*y],[0,0,0,x,y,1,-v*x,-v*y]]);rhs.extend([u,v])
    H=np.r_[np.linalg.solve(np.array(rows),np.array(rhs)),1].reshape(3,3)
    def linear(a,b,z):
        mx=n.new('ShaderNodeMath');mx.operation='MULTIPLY';mx.inputs[1].default_value=a;l.new(xx,mx.inputs[0])
        my=n.new('ShaderNodeMath');my.operation='MULTIPLY';my.inputs[1].default_value=b;l.new(yy,my.inputs[0])
        add=n.new('ShaderNodeMath');add.operation='ADD';l.new(mx.outputs[0],add.inputs[0]);l.new(my.outputs[0],add.inputs[1])
        off=n.new('ShaderNodeMath');off.operation='ADD';off.inputs[1].default_value=z;l.new(add.outputs[0],off.inputs[0]);return off.outputs[0]
    denom=linear(*H[2]);uv=n.new('ShaderNodeCombineXYZ')
    for axis,row in [('X',H[0]),('Y',H[1])]:
        div=n.new('ShaderNodeMath');div.operation='DIVIDE';l.new(linear(*row),div.inputs[0]);l.new(denom,div.inputs[1]);l.new(div.outputs[0],uv.inputs[axis])
    photo=n.new('ShaderNodeTexImage');photo.image=bpy.data.images.load(str(Path('/data/hymanzzs/codex/lab_lighting_match_20261110/inputs/lab-clean-plate.png')));photo.extension='EXTEND'
    l.new(uv.outputs['Vector'],photo.inputs['Vector'])
    table_color=photo.outputs['Color']
    if lighting.get('neutralize_table_texture',False):
        # Remove the green illuminant baked into the reference photograph.
        # This is material albedo preparation, not a post-render video filter.
        bw=n.new('ShaderNodeRGBToBW');l.new(table_color,bw.inputs['Color'])
        gain=n.new('ShaderNodeMath');gain.operation='MULTIPLY';gain.inputs[1].default_value=lighting.get('table_albedo_gain',1.0);l.new(bw.outputs['Val'],gain.inputs[0]);table_color=gain.outputs[0]
    l.new(table_color,p.inputs['Base Color']);l.new(table_color,p.inputs['Emission Color']);p.inputs['Emission Strength'].default_value=.20
    curtain=make('Original dark curtain photograph on pleated cloth',(.003,.004,.003),0,.99)
    cn=curtain.node_tree.nodes;cl=curtain.node_tree.links;cp=cn['Principled BSDF']
    cp.inputs['Specular IOR Level'].default_value=.12
    ct=cn.new('ShaderNodeTexImage');ct.image=photo.image;ct.extension='EXTEND'
    uv=cn.new('ShaderNodeTexCoord');cl.new(uv.outputs['UV'],ct.inputs['Vector']);cl.new(ct.outputs['Color'],cp.inputs['Base Color'])
    floor=make('Estimated dark lab floor',(.022,.026,.025),0,.95)
    # Original room dimensions in the task's rigid table frame. No task transform changes.
    # W,D are the image-estimated physical robot table dimensions from layout.
    table=ns['mesh']('Original Agent table',[point([x,y,0]).tolist() for x,y in [(-W/2,-D/2),(W/2,-D/2),(W/2,D/2),(-W/2,D/2)]],[(0,1,2,3)],env)
    if args.view=='head':
        # The latest, taller cloth framing sees beyond the old room's front edge.
        # Continue the same projected backdrop only into that newly visible area.
        ob=ns['mesh']('Photographic backdrop continuation',[point([x,y,-.01]).tolist() for x,y in [(-8,-8),(8,-8),(8,8),(-8,8)]],[(0,1,2,3)],floor)
        ob.visible_diffuse=False;ob.visible_glossy=False;ob.visible_transmission=False;ob.visible_shadow=False
    # The same dark-curtain photograph is attached to pleated room cloth.
    # Extend side curtains behind the head rig to avoid exposed box-like ends.
    for side in ['back','left','right']:
        count=128;verts=[];uvs=[]
        for z in [-.10,2.50]:
            for j in range(count+1):
                t=j/count
                pleat=.014*math.sin(t*math.tau*17)+.005*math.sin(t*math.tau*31+.7)
                if side=='back':local=(-(W/2+.2)+(W+.4)*t,D/2+.03+pleat,z)
                else:local=((-W/2-.04 if side=='left' else W/2+.04)+pleat,-D/2-.8+(D+.83)*t,z)
                verts.append(point(local).tolist())
                uvs.append((.30+.41*t,.81+.18*(z+.1)/2.6))
        faces=[(j,j+1,count+2+j,count+1+j) for j in range(count)]
        ob=ns['mesh']('Original lab pleated curtain '+side,verts,faces,curtain,True)
        uv_layer=ob.data.uv_layers.new(name='Original curtain photograph')
        for polygon in ob.data.polygons:
            for loop_index in polygon.loop_indices:uv_layer.data[loop_index].uv=uvs[ob.data.loops[loop_index].vertex_index]
    audit=dict(layout,reference='robot-setup/agent original 81-frame study',style='lab',width_m=W,depth_m=D,physics_steps=0,source_states_unchanged=True,background='Same clean tablecloth photograph on a fixed table plane; separate estimated dark curtains; lowered physical camera',color_management='Standard / None',lighting_profile=lighting,head_exposure_ev=lighting.get('exposure_ev',0),wrist_exposure_ev=.8)
    for _ob in set(scene.objects)-_previous:_ob['matched_static_environment']=True
    return audit,frame,'Original selected Agent + imagegen + Blender appearance; saved case geometry and cameras; approximate room, not hardware calibration.'
