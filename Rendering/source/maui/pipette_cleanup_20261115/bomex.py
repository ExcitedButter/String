"""BOMEX low-form glass appearance, with explicit dimensions and no collider edit."""
import math,bpy,numpy as np
from mathutils import Matrix

def build(name='BOMEX250',height=.095,radius=.035):
    sz=height/.095;sr=radius/.035;N=160
    profile=[(0,0),(.0305,0),(.033, .001),(.0345,.0025),(.035,.0045),(.035,.089),(.0352,.0925),(.0358,.094),(.0355,.095),(.0344,.095),(.0335,.094),(.0335,.0045),(.0315,.0035),(0,.0035)]
    vertices=[];rings=[]
    for rr,zz in profile:
        if not rr:rings.append([len(vertices)]);vertices.append((0,0,zz*sz));continue
        ring=[]
        for j in range(N):
            t=j*math.tau/N
            # A genuine open pouring lip faces the approaching large tube.
            d=math.atan2(math.sin(t-math.pi),math.cos(t-math.pi));spout=.0055*max(0,1-(d/.24)**2)**2*max(0,min(1,(zz-.082)/.011))
            ring.append(len(vertices));vertices.append(((rr+spout)*sr*math.cos(t),(rr+spout)*sr*math.sin(t),zz*sz))
        rings.append(ring)
    faces=[]
    for a,b in zip(rings[:-1],rings[1:]):
        for j in range(N):
            if len(a)==1:faces.append((a[0],b[(j+1)%N],b[j]))
            elif len(b)==1:faces.append((a[j],a[(j+1)%N],b[0]))
            else:faces.append((a[j],a[(j+1)%N],b[(j+1)%N],b[j]))
    glass=bpy.data.materials.new(name+' clear borosilicate');glass.use_nodes=True
    p=glass.node_tree.nodes.get('Principled BSDF');p.inputs['Base Color'].default_value=(.965,.987,1,1);p.inputs['Roughness'].default_value=.055;p.inputs['Transmission Weight'].default_value=1.;p.inputs['IOR'].default_value=1.474
    ink=bpy.data.materials.new(name+' fired white graduations');ink.use_nodes=True;ip=ink.node_tree.nodes.get('Principled BSDF');ip.inputs['Base Color'].default_value=(.84,.87,.88,1);ip.inputs['Roughness'].default_value=.62
    root=bpy.data.objects.new(name+' body frame',None);bpy.context.scene.collection.objects.link(root)
    def mesh(label,v,f,ma):
        me=bpy.data.meshes.new(label);me.from_pydata(v,[],f);me.update();me.materials.append(ma);ob=bpy.data.objects.new(label,me);bpy.context.scene.collection.objects.link(ob);ob.parent=root;return ob
    body=mesh(name+' hollow glass with rolled lip',vertices,faces,glass)
    for polygon in body.data.polygons:polygon.use_smooth=True
    def point(x,z):
        t=x/.035;r=radius+.00006;return(r*math.sin(t),-r*math.cos(t),z*sz)
    def strip(label,x0,x1,z,width=.00032):
        q=24;v=[point(x,z+dz)for dz in[-width/2,width/2]for x in np.linspace(x0,x1,q)];f=[(j,j+1,q+j+1,q+j)for j in range(q-1)];return mesh(label,v,f,ink)
    def text(label,words,x,z,size,align='LEFT'):
        curve=bpy.data.curves.new(label,'FONT');curve.body=words;curve.size=size;curve.align_x=align;curve.resolution_u=8
        ob=bpy.data.objects.new(label,curve);bpy.context.scene.collection.objects.link(ob);ob.data.materials.append(ink)
        bpy.ops.object.select_all(action='DESELECT');ob.select_set(True);bpy.context.view_layer.objects.active=ob;bpy.ops.object.convert(target='MESH');ob=bpy.context.object
        for v in ob.data.vertices:v.co=point(x+v.co.x,z+v.co.y)
        ob.parent=root;return ob
    # Labels follow the product's dual 25 mL graduation pattern; approximate,
    # as printed on the real beaker, rather than a precision volumetric claim.
    for ml in range(25,201,25):
        z=.0035+(ml*1e-6)/(math.pi*.0335**2)
        strip(name+f' {ml} mL graduation',.002,.011 if ml%50 else .016,z)
        if ml%50==0:
            text(name+f' scale {ml}',str(ml)+(' ml'if ml==200 else''),.018,z-.0018,.0043)
            text(name+f' reverse scale {ml}',str(200-ml),-.0015,z-.0018,.0041,'RIGHT')
    text(name+' brand','BOMEX',-.025,.043,.0041)
    text(name+' capacity','250 ml',-.025,.0365,.0043)
    text(name+' approximation','APPROX.',.015,.058,.0025)
    # Small writing patch beneath the brand.
    for zz in [.015,.031]:strip(name+' writing patch',-.025,-.010,zz,.00024)
    for xx in[-.025,-.010]:
        v=[point(xx+dx,z)for dx in[-.00012,.00012]for z in[.015,.031]];mesh(name+' patch side',v,[(0,1,3,2)],ink)
    return root,dict(brand='BOMEX',nominal_capacity_ml=250,height_m=height,outer_body_diameter_m=2*radius,reference_height_m=.095,reference_outer_diameter_m=.070,glass_ior=1.474,open_top=True,spout=True,receiver_only=True,physics_collider_modified=False,dimensional_mode='nominal product dimensions'if abs(height-.095)<1e-6 and abs(radius-.035)<1e-6 else'appearance fitted to unchanged original receiving-vessel volume')
