"""Photo-informed surface finish on the EXACT original shoe mesh.

No new shoe objects, modifiers, vertex movement, or displacement are permitted.
"""
import hashlib
import numpy as np
import bpy

def smoothstep(a,b,x):
    t=np.clip((x-a)/(b-a),0,1);return t*t*(3-2*t)

def vertex_normals(v,f):
    fn=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
    n=np.zeros_like(v)
    for k in range(3):np.add.at(n,f[:,k],fn)
    return n/np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-15)

def polygon_distance(points,poly):
    inside=np.zeros(len(points),dtype=bool);distance=np.full(len(points),1e5)
    x,y=points.T
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        ab=b-a;t=np.clip(np.sum((points-a)*ab,axis=1)/max(float(ab@ab),1e-15),0,1)
        distance=np.minimum(distance,np.linalg.norm(points-a-t[:,None]*ab,axis=1))
        crosses=(a[1]>y)!=(b[1]>y)
        denom=b[1]-a[1]
        if abs(denom)>1e-15:inside^=crosses & (x<(b[0]-a[0])*(y-a[1])/denom+a[0])
    return np.where(inside,distance,-distance)

def catmull_closed(poly,steps=10):
    result=[]
    for i in range(len(poly)):
        p0,p1,p2,p3=[poly[k%len(poly)] for k in [i-1,i,i+1,i+2]]
        for t in np.linspace(0,1,steps,endpoint=False):
            result.append(.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t*t*t))
    return np.asarray(result)

def segment_mask(p,a,b,width):
    ab=b-a;t=np.clip(np.sum((p-a)*ab,axis=1)/float(ab@ab),0,1)
    dist=np.linalg.norm(p-a-t[:,None]*ab,axis=1)
    return 1-smoothstep(width*.7,width*1.3,dist)

def finish_previous_shoe(parts,pos,rot):
    """Material-only refinement of the previous cleaned pretty-render shoe."""
    def fingerprint():
        rows=[]
        for ob in parts:
            if ob.type=='MESH':
                v=np.array([p.co[:] for p in ob.data.vertices],dtype=np.float32)
                fs=[list(p.vertices[:]) for p in ob.data.polygons]
                rows.append(dict(name=ob.name,type=ob.type,vertices=len(v),vertex_sha256=hashlib.sha256(v.tobytes()).hexdigest(),faces=fs))
            else:
                rows.append(dict(name=ob.name,type=ob.type,bevel_depth=ob.data.bevel_depth,bevel_resolution=ob.data.bevel_resolution,splines=[dict(points=[p.co[:] for p in sp.points],cyclic=sp.use_cyclic_u) for sp in ob.data.splines]))
        import json
        return hashlib.sha256(json.dumps(rows,sort_keys=True).encode()).hexdigest(),rows
    before,rows=fingerprint();points=[]
    palette={
      'Black engineered mesh upper':([.041,.025,.050],.82,0),
      'Carbon rubber athletic outsole':([.085,.018,.23],.71,0),
      'Royal navy padded fabric collar':([.10,.016,.26],.85,0),
      'Navy court-shoe structural overlays':([.030,.020,.038],.76,0),
      'Soft graphite synthetic reinforcement':([.045,.033,.054],.72,0),
      'Muted cobalt athletic trim':([.067,.025,.13],.73,0),
      'Cool gray sculpted cushioning foam':([.095,.022,.24],.72,0),
      'Foam compression groove':([.028,.016,.045],.83,0),
      'Textile padded tongue':([.026,.016,.034],.86,0),
      'Graphite molded eyelets':([.065,.048,.075],.63,.12),
    }
    for name,(c,r,m) in palette.items():
        mat=bpy.data.materials.get(name)
        if mat:
            p=mat.node_tree.nodes['Principled BSDF'];p.inputs['Base Color'].default_value=(*c,1);p.inputs['Roughness'].default_value=r;p.inputs['Metallic'].default_value=m
            mat.diffuse_color=(*c,1)
            for n in mat.node_tree.nodes:
                if n.type=='BUMP':n.inputs['Distance'].default_value=.00012;n.inputs['Strength'].default_value=.20
    path=np.array([[-.113,.065],[-.088,.058],[-.061,.050],[-.033,.042],[-.008,.042],[.006,.048],[.021,.064],[.020,.050],[.013,.038],[.003,.033],[-.011,.033],[-.035,.039],[-.067,.049],[-.097,.059]])
    path[:,0]=-.09-path[:,0]
    width,height=1536,768
    gy,gz=np.meshgrid(np.linspace(-.151,.151,width),np.linspace(-.003,.117,height))
    dist=polygon_distance(np.c_[gy.ravel(),gz.ravel()],catmull_closed(path))
    texture_edge=smoothstep(-.00035,-.0001,dist).reshape(height,width);texture_face=smoothstep(.00005,.00035,dist).reshape(height,width)
    for ob in parts:
        if ob.type!='MESH':continue
        me=ob.data;v=np.array([p.co[:] for p in me.vertices]);world=v@np.asarray(rot).T+np.asarray(pos);points.extend(world.tolist())
        x,y,z=world.T
        if not any(word in ob.name for word in ['OriginalShoe','quarter support','midfoot support rib','toe rand']):continue
        base=np.array(me.materials[0].node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value[:3]);colors=np.tile(base,(len(v),1))
        cx=np.interp(y,[-.143,-.1,0,.1,.144],[.013,.015,.024,.023,.020])
        outside=smoothstep(.020,.030,np.abs(x-cx))
        d=polygon_distance(world[:,1:3],catmull_closed(path))
        edge=smoothstep(-.0008,-.0002,d)*outside;face=smoothstep(.0001,.0008,d)*outside
        colors=colors*(1-edge[:,None])+np.array([.075,.025,.17])*edge[:,None]
        colors=colors*(1-face[:,None])+np.array([.17,.135,.20])*face[:,None]
        # Texture coordinates and colours only: a crisp flat emblem on the
        # existing surface, independent of the mesh's coarse panel tessellation.
        uv=me.uv_layers.new(name='PhotoSurfaceUV')
        uvco=np.c_[(y+.151)/.302,(z+.003)/.120]
        uv.data.foreach_set('uv',np.asarray([uvco[loop.vertex_index] for loop in me.loops],dtype=np.float32).ravel())
        m=me.materials[0].copy();m.name='Photo surface | '+ob.name;me.materials[0]=m
        edge=texture_edge;face=texture_face
        rgb=np.broadcast_to(base,(height,width,3)).copy()
        rgb=rgb*(1-edge[:,:,None])+np.array([.075,.025,.17])*edge[:,:,None]
        rgb=rgb*(1-face[:,:,None])+np.array([.17,.135,.20])*face[:,:,None]
        im=bpy.data.images.new('Flat photo palette '+ob.name,width=width,height=height,alpha=True)
        im.colorspace_settings.name='Linear Rec.709';im.pixels.foreach_set(np.dstack([rgb,np.ones((height,width))]).astype(np.float32).ravel());im.pack()
        tx=m.node_tree.nodes.new('ShaderNodeTexImage');tx.image=im;tx.interpolation='Linear'
        tc=m.node_tree.nodes.new('ShaderNodeUVMap');tc.uv_map='PhotoSurfaceUV';m.node_tree.links.new(tc.outputs['UV'],tx.inputs['Vector']);m.node_tree.links.new(tx.outputs['Color'],m.node_tree.nodes['Principled BSDF'].inputs['Base Color'])
    after,after_rows=fingerprint();assert before==after
    for ob in parts:
        assert len(ob.modifiers)==0
        for m in ob.data.materials:
            if m.use_nodes:assert not m.node_tree.nodes['Material Output'].inputs['Displacement'].is_linked
    p=np.asarray(points)
    return dict(passed=True,baseline='Previous cleaned pretty-render shoe from render_pretty.py, not the raw scanned shoe',before_geometry_sha256=before,after_geometry_sha256=after,max_vertex_delta_m=0,all_mesh_and_curve_geometry_unchanged=True,shoe_parts=len(parts),mesh_vertices=sum(r.get('vertices',0) for r in rows),additional_shoe_parts=0,geometric_modifiers=0,displacement_connections=0,world_bbox_min=p.min(0).tolist(),world_bbox_max=p.max(0).tolist(),world_bbox_extent=np.ptp(p,axis=0).tolist())
