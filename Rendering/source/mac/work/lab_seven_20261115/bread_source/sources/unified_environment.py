"""A shared, straight-edged visual worktop. Saved task geometry is untouched.

The estimated background is registered to the same displayed table landmarks in
all six clips. This does not assert a measured common hardware calibration.
"""
import json, os, hashlib
from pathlib import Path
import bpy, numpy as np
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view


def build(scene, camera, K, T, spec, w, h):
    contract_path=Path(os.environ['COMMON_ENVIRONMENT'])
    config=json.loads(contract_path.read_text())
    for ob in list(scene.objects):
        if ob.get('unified_environment',False):
            bpy.data.objects.remove(ob,do_unlink=True)
        elif ob.get('matched_static_environment',False) and ob.type in ['MESH','CURVE']:
            ob.hide_render=True
    H=np.array(spec['display_transform_native_to_clip'],float)
    target=np.array(config['table_landmarks_normalized'],float)*[960,540]
    plane_z=float(spec['environment_surface_z'])
    def intersection(uv):
        q=np.linalg.inv(H)@np.r_[uv,1.];q=q[:2]/q[2]*w/1280
        ray=np.linalg.inv(K)@np.r_[q,1.];ray=T[:3,:3]@(ray*[1,-1,-1])
        t=(plane_z-T[2,3])/ray[2]
        assert t>0,(uv,t)
        return T[:3,3]+ray*t
    corners=np.array([intersection(x) for x in target])
    # Continue near edges beyond the image; the front of the estimated set is
    # never exposed as a floating slab or a dark hole under the task.
    extended=target.copy()
    for a,b in [(1,2),(0,3)]:
        extended[b]=target[a]+(target[b]-target[a])*(540*1.7-target[a,1])/(target[b,1]-target[a,1])
    vertices=np.array([intersection(x) for x in extended])
    def mesh(name,v,f,mat):
        me=bpy.data.meshes.new(name);me.from_pydata(v.tolist(),[],f);me.update()
        ob=bpy.data.objects.new(name,me);scene.collection.objects.link(ob)
        ob.data.materials.append(mat);ob['matched_static_environment']=True;ob['unified_environment']=True
        return ob
    def material(name,color,roughness):
        ma=bpy.data.materials.get(name) or bpy.data.materials.new(name);ma.use_nodes=True
        n=ma.node_tree.nodes;p=n.get('Principled BSDF');p.inputs['Base Color'].default_value=(*color,1)
        p.inputs['Roughness'].default_value=roughness;p.inputs['Specular IOR Level'].default_value=.10
        return ma
    ma=material('Shared neutral real-lab tabletop',(.65,.65,.65),.96)
    n=ma.node_tree.nodes;l=ma.node_tree.links
    for node in list(n):
        if node.type not in ['BSDF_PRINCIPLED','OUTPUT_MATERIAL']:n.remove(node)
    p=n.get('Principled BSDF');pos=n.new('ShaderNodeNewGeometry')
    # One reference photograph and the same four reference pixels for all cases.
    uv=np.array(config['photograph_landmarks_uv'],float)
    rows=[];rhs=[]
    for (x,y,_),(u,v) in zip(corners,uv):
        rows.extend([[x,y,1,0,0,0,-u*x,-u*y],[0,0,0,x,y,1,-v*x,-v*y]]);rhs.extend([u,v])
    P=np.r_[np.linalg.solve(np.array(rows),rhs),1].reshape(3,3)
    def linear(row):
        dot=n.new('ShaderNodeVectorMath');dot.operation='DOT_PRODUCT';dot.inputs[1].default_value=(row[0],row[1],0)
        l.new(pos.outputs['Position'],dot.inputs[0]);add=n.new('ShaderNodeMath');add.operation='ADD';add.inputs[1].default_value=float(row[2]);l.new(dot.outputs['Value'],add.inputs[0]);return add.outputs[0]
    denom=linear(P[2]);combine=n.new('ShaderNodeCombineXYZ')
    for axis,row in zip(['X','Y'],P[:2]):
        div=n.new('ShaderNodeMath');div.operation='DIVIDE';l.new(linear(row),div.inputs[0]);l.new(denom,div.inputs[1]);l.new(div.outputs[0],combine.inputs[axis])
    tex=n.new('ShaderNodeTexImage');tex.image=bpy.data.images.load(config['photograph'],check_existing=True);tex.extension='EXTEND';l.new(combine.outputs[0],tex.inputs['Vector'])
    gray=n.new('ShaderNodeRGBToBW');l.new(tex.outputs['Color'],gray.inputs[0])
    l.new(gray.outputs[0],p.inputs['Base Color']);l.new(gray.outputs[0],p.inputs['Emission Color']);p.inputs['Emission Strength'].default_value=.20
    mesh('Unified straight worktop',vertices,[(0,1,2,3)],ma)
    curtain=material('Shared straight black lab curtains',(.003,.0035,.0035),1.)
    for name,a,b in [('back',vertices[0],vertices[1]),('left',vertices[3],vertices[0]),('right',vertices[1],vertices[2])]:
        low=np.array([a,b]);low[:,2]-=.004;high=low.copy();high[:,2]+=2.5
        mesh('Unified flat curtain '+name,np.r_[low,high],[(0,1,3,2)],curtain)
    floor=material('Shared dark area outside worktop',(.008,.009,.009),1.)
    mesh('Unified room floor',np.array([[-10,-10,plane_z-.05],[10,-10,plane_z-.05],[10,10,plane_z-.05],[-10,10,plane_z-.05]]),[(0,1,2,3)],floor)
    bpy.context.view_layer.update()
    projected=[]
    for point in corners:
        ndc=world_to_camera_view(scene,camera,Vector(point));native=np.array([ndc.x*w,(1-ndc.y)*h])*1280/w
        q=H@np.r_[native,1.];projected.append(q[:2]/q[2])
    error=float(abs(np.array(projected)-target).max());assert error<.005,error
    return dict(contract_sha256=hashlib.sha256(contract_path.read_bytes()).hexdigest(),straight_curtains=True,pleated_geometry=False,shared_display_table_landmarks=target.tolist(),table_landmark_error_px=error,table_vertices_world=vertices.tolist(),task_geometry_modified=False,calibration='estimated visual environment registration')
