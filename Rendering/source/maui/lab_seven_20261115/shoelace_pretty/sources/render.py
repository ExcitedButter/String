"""Pretty appearance for frozen Native/String_World states. No simulator calls."""
import argparse, hashlib, json, math, os, socket, struct, time
from pathlib import Path
import numpy as np
import bpy
from mathutils import Matrix, Vector

P=argparse.ArgumentParser()
P.add_argument('--allocation',required=True)
P.add_argument('--out',default='preview')
P.add_argument('--device',choices=['CPU','GPU'],default='CPU')
P.add_argument('--threads',type=int,default=12)
P.add_argument('--uuid',default='CPU')
P.add_argument('--probe',action='store_true');P.add_argument('--frames',default='0,100,500,1000,1500,2000,2368');P.add_argument('--part',type=int,default=0);P.add_argument('--parts',type=int,default=1)
args=P.parse_args()
R=Path('/data/hymanzzs/codex/lab_seven_20261115/shoelace_pretty');R.mkdir(exist_ok=True)
E=Path('/data/hymanzzs/codex/tying_E10_pretty_20261031/export')
import fcntl
owner_lock=open(R/('worker-'+args.allocation+'.lock'),'a')
fcntl.flock(owner_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
meta=json.loads((E/'metadata.json').read_text())
assert (E/'complete.json').exists()
Z=np.load(E/'meshes.npz')
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='CYCLES'
s.cycles.samples=48
s.cycles.use_adaptive_sampling=True;s.cycles.adaptive_threshold=.01;s.cycles.adaptive_min_samples=16;s.cycles.use_denoising=True
s.cycles.denoising_use_gpu=True;s.cycles.seed=1719
s.cycles.max_bounces=8;s.cycles.diffuse_bounces=4;s.cycles.glossy_bounces=4
s.render.use_persistent_data=True;s.render.threads_mode='FIXED';s.render.threads=args.threads
s.render.resolution_x=1280;s.render.resolution_y=720;s.render.resolution_percentage=100
s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.render.image_settings.compression=15
s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast';s.view_settings.exposure=.20
s.world=bpy.data.worlds.new('Warm neutral studio');s.world.use_nodes=True
s.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.8,.79,.76,1)
s.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.45
s.cycles.device='CPU'
s.cycles.denoising_use_gpu=False
if args.device=='GPU':
    prefs=bpy.context.preferences.addons['cycles'].preferences
    assert os.environ.get('CUDA_VISIBLE_DEVICES')==args.uuid
    import subprocess
    actual=subprocess.check_output(['nvidia-smi','--id='+args.uuid,'--query-gpu=index,uuid,name','--format=csv,noheader'],text=True).strip()
    assert args.uuid in actual and 'H200' in actual,actual
    prefs.compute_device_type='CUDA';prefs.get_devices()
    devices=[x for x in prefs.devices if x.type=='CUDA']
    assert len(devices)==1,[(d.name,d.type,d.id) for d in prefs.devices]
    for d in prefs.devices:d.use=d.type=='CUDA'
    print('ASSIGNED_GPU',actual,[(d.name,d.type,d.id,d.use) for d in prefs.devices],flush=True)
    s.cycles.device='GPU';s.cycles.denoising_use_gpu=True

def mat(name,color,metal=0.,rough=.5):
    m=bpy.data.materials.new(name);m.use_nodes=True;p=m.node_tree.nodes['Principled BSDF']
    p.inputs['Base Color'].default_value=(*color,1);p.inputs['Metallic'].default_value=metal;p.inputs['Roughness'].default_value=rough
    return m

def micro(m,scale,depth,strength=.12):
    n=m.node_tree.nodes;l=m.node_tree.links;tc=n.new('ShaderNodeTexCoord');t=n.new('ShaderNodeTexNoise');t.inputs['Scale'].default_value=scale;t.inputs['Detail'].default_value=2
    l.new(tc.outputs['Generated'],t.inputs['Vector']);b=n.new('ShaderNodeBump');b.inputs['Distance'].default_value=depth;b.inputs['Strength'].default_value=strength
    l.new(t.outputs['Fac'],b.inputs['Height']);l.new(b.outputs['Normal'],n['Principled BSDF'].inputs['Normal'])

silver=mat('Satin silver robot shells',(.43,.46,.48),.42,.31)
micro(silver,1000,.000003)
rubber=mat('Dark elastomer contact pads',(.055,.06,.065),0,.80)
gold=mat('Purple textile strand A',(.26,.025,.34),0,.72)
purple=mat('Violet textile strand',(.26,.025,.34),0,.72)
for m in [gold,purple]:
    m.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.25
    m.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.23
shoe=mat('Original textured shoe',(.035,.04,.065),0,.72)
tex=shoe.node_tree.nodes.new('ShaderNodeTexImage');tex.image=bpy.data.images.load(str(E/'shoe_texture.png'));tex.interpolation='Linear'
shoe.node_tree.links.new(tex.outputs['Color'],shoe.node_tree.nodes['Principled BSDF'].inputs['Base Color'])
clean_upper=mat('Black engineered mesh upper',(.013,.019,.030),0,.76)
clean_upper.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.32
micro(clean_upper,240,.00012,.16)
clean_sole=mat('Carbon rubber athletic outsole',(.009,.013,.021),0,.84)
clean_lining=mat('Royal navy padded fabric collar',(.014,.029,.104),0,.85)
clean_lining.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.28
clean_trim=mat('Graphite molded eyelets',(.018,.022,.031),0,.65)
navy_panel=mat('Navy court-shoe structural overlays',(.018,.031,.075),0,.62)
graphite_panel=mat('Soft graphite synthetic reinforcement',(.045,.057,.074),0,.66)
blue_accent=mat('Muted cobalt athletic trim',(.035,.063,.18),0,.70)
foam=mat('Cool gray sculpted cushioning foam',(.23,.28,.36),0,.81)
foam_shadow=mat('Foam compression groove',(.075,.10,.15),0,.85)
tongue_mat=mat('Textile padded tongue',(.022,.028,.045),0,.84)
tongue_mat.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=.35
micro(tongue_mat,200,.0001,.14)

def mesh(name,v,f,m,uv=None):
    me=bpy.data.meshes.new(name);me.from_pydata(v,[],f);me.update();me.materials.append(m)
    for p in me.polygons:p.use_smooth=True
    if uv is not None:
        layer=me.uv_layers.new(name='Frozen material UV');layer.data.foreach_set('uv',np.asarray(uv,dtype=np.float32).ravel())
    ob=bpy.data.objects.new(name,me);s.collection.objects.link(ob);return ob

def build_previous_shoe(ob,index):
    """Clean athletic basketball sneaker; appearance only, frozen physics unchanged."""
    pos=np.load(E/'motion_positions.npy',mmap_mode='r')[0,index]
    rot=np.load(E/'motion_rotations.npy',mmap_mode='r')[0,index]
    transform=np.eye(4);transform[:3,:3]=rot;transform[:3,3]=pos;ob.matrix_world=Matrix(transform.tolist())
    py=np.array([-.143,-.130,-.106,-.083,-.059,-.036,-.012,.011,.035,.058,.082,.105,.129,.144])
    px=np.array([.013,.013,.015,.014,.015,.019,.023,.026,.027,.028,.026,.023,.021,.020])
    pw=np.array([.002,.030,.040,.045,.045,.044,.045,.047,.048,.048,.046,.040,.029,.002])
    pz=np.array([.031,.101,.104,.099,.079,.077,.078,.074,.071,.067,.061,.053,.044,.028])
    def center(y):return np.interp(y,py,px)
    def width(y):
        w=np.interp(y,py,pw)
        if y>.105:w=.040*np.sqrt(max(.001,1-((y-.105)/.040)**2))
        if y<-.118:w=.037*np.sqrt(max(.001,1-((y+.118)/.030)**2))
        return w
    def roof(x,y):
        u=np.clip((x-center(y))/width(y),-1,1)
        return .016+(np.interp(y,py,pz)-.016)*np.maximum(0,1-u*u)**.36
    def point(u,y,lift=.001):
        x=center(y)+u*width(y);return [x,y,roof(x,y)+lift]
    ys=np.linspace(py[0],py[-1],105);angles=np.linspace(0,np.pi,65)
    verts=[];faces=[]
    for y in ys:
        for t in angles:
            x=center(y)+width(y)*np.cos(t);verts.append([x,y,roof(x,y)])
    upper_vertices=np.asarray(verts)
    for i in range(len(ys)-1):
        for j in range(len(angles)-1):
            ids=[i*65+j,i*65+j+1,(i+1)*65+j+1,(i+1)*65+j]
            c=np.mean(upper_vertices[ids],axis=0)
            if ((c[0]-.016)/.029)**2+((c[1]+.094)/.038)**2<1 and c[2]>.041:continue
            faces.append(tuple(reversed(ids)))
    for i in range(len(ys)-1):faces.append((i*65,(i+1)*65,(i+1)*65+64,i*65+64))
    faces.extend([tuple(range(65)),tuple(reversed([104*65+j for j in range(65)]))])
    me=bpy.data.meshes.new('Rounded athletic mesh upper');me.from_pydata(((np.asarray(verts)-pos)@rot).tolist(),[],faces);me.update();me.materials.append(clean_upper);ob.data=me
    for f in me.polygons:f.use_smooth=True
    def child_mesh(label,world,faces,material):
        ch=mesh(label,((np.asarray(world)-pos)@rot).tolist(),faces,material);ch.parent=ob;ch.matrix_parent_inverse=Matrix.Identity(4);return ch
    def seam(label,world,radius,material,closed=False):
        cu=bpy.data.curves.new(label,'CURVE');cu.dimensions='3D';cu.resolution_u=2;cu.bevel_depth=radius;cu.bevel_resolution=3
        sp=cu.splines.new('POLY');sp.points.add(len(world)-1)
        for p,v in zip(sp.points,(np.asarray(world)-pos)@rot):p.co=(*v,1)
        sp.use_cyclic_u=closed;ch=bpy.data.objects.new(label,cu);s.collection.objects.link(ch);cu.materials.append(material);ch.parent=ob;return ch
    def strip(label,sections,material,lift=.0012):
        # A fitted fabric/TPU panel on the same smooth upper, never a floating decal.
        v=[];ny=len(sections);nx=13
        for y,a,b in sections:
            for u in np.linspace(a,b,nx):v.append(point(u,y,lift))
        fs=[(i*nx+j,(i+1)*nx+j,(i+1)*nx+j+1,i*nx+j+1) for i in range(ny-1) for j in range(nx-1)]
        ch=child_mesh(label,v,fs,material)
        return ch
    # Layered, cushioned athletic sole with a flared heel and curved toe bumper.
    outline=np.array([[center(y)-width(y),y] for y in ys]+[[center(y)+width(y),y] for y in ys[::-1]])
    c=outline.mean(0);n=len(outline)
    def sole_piece(label,levels,material):
        v=[]
        for z,scale in levels:v.extend(np.column_stack([c+(outline-c)*scale,np.full(n,z)]).tolist())
        fs=[(k*n+j,k*n+(j+1)%n,(k+1)*n+(j+1)%n,(k+1)*n+j) for k in range(len(levels)-1) for j in range(n)]
        fs.extend([tuple(reversed(range(n))),tuple((len(levels)-1)*n+j for j in range(n))]);child_mesh(label,v,fs,material)
    sole_piece('Dark rubber traction outsole',[(-.003,.975),(.000,1.04),(.0065,1.042),(.009,1.025)],clean_sole)
    sole_piece('Sculpted cool gray foam midsole',[(.0068,1.026),(.0095,1.046),(.021,1.026),(.027,.984)],foam)
    sole_piece('Navy upper-to-sole welt',[(.023,1.008),(.026,.99),(.029,.967)],navy_panel)
    for sign in [-1,1]:
        # Compressed heel cushioning line and small lateral rubber traction breaks.
        line=[]
        for y in np.linspace(-.126,.116,71):
            x=center(y)+sign*width(y)*1.035;line.append([x,y,.014+.002*np.sin((y+.14)*14)])
        seam('Midsole molded cushion groove',line,.00075,foam_shadow)
        for y in np.linspace(-.116,.109,15):
            x=center(y)+sign*width(y)*1.044
            seam('Outsole traction sipes',[[x,y-.001,.0005],[x,y+.001,.006]],.00042,foam_shadow)
        # Quarter panel: diagonal support wings and a heel counter are typical of court shoes.
        sections=[]
        for y in np.linspace(-.120,.049,46):
            a=.64+.12*np.sin((y+.12)/.169*np.pi);b=.97
            sections.append((y,sign*a,sign*b))
        strip('Navy synthetic quarter support',sections,navy_panel,.0013)
        seam('Quarter panel curved piping',[point(sign*(.64+.12*np.sin((y+.12)/.169*np.pi)),y,.0018) for y in np.linspace(-.120,.049,46)],.0007,blue_accent)
        for base in [-.071,-.037,-.003]:
            sections=[]
            for y in np.linspace(base-.019,base+.020,15):
                t=(y-(base-.019))/.039;a=.72-.29*t;b=a+.10
                sections.append((y,sign*a,sign*b))
            strip('Angled athletic midfoot support rib',sections,graphite_panel,.0031)
            seam('Support rib bound edge',[point(sign*(.72-.29*((y-(base-.019))/.039)),y,.0035) for y in np.linspace(base-.019,base+.020,15)],.0006,graphite_panel)
        # Eyelet reinforcement is a broad, shaped navy strip instead of a dress-shoe seam.
        sections=[(y,sign*.34,sign*(.65+.08*np.sin((y+.052)*30))) for y in np.linspace(-.053,.040,30)]
        strip('Navy lace eye-stay panel',sections,navy_panel,.0024)
        seam('Eye-stay edge stitch',[point(sign*.34,y,.0029) for y in np.linspace(-.050,.038,30)],.00048,blue_accent)
    # Rounded toe protection follows the perimeter; no straight formal toe-cap line.
    for sign in [-1,1]:
        strip('Curved athletic toe rand',[(y,sign*(.91-.52*((y-.053)/.086)**2),sign*.995) for y in np.linspace(.053,.137,29)],graphite_panel,.0016)
    # Perforated forefoot mesh reads as a breathable athletic toe instead of leather.
    vent_vertices=[];vent_faces=[]
    for row,y in enumerate(np.linspace(.049,.114,10)):
        for j in range(-3,4):
            x=center(y)+(j+(row%2)*.5)*.0076
            if abs(x-center(y))>width(y)*.67:continue
            offset=len(vent_vertices)
            for t in np.linspace(0,2*np.pi,9)[:-1]:
                xx=x+.00062*np.cos(t);yy=y+.00062*np.sin(t)
                vent_vertices.append([xx,yy,roof(xx,yy)+.00045])
            vent_faces.append(tuple(offset+i for i in range(8)))
    child_mesh('Breathable forefoot micro-perforations',vent_vertices,vent_faces,clean_sole)
    # Soft high collar, inner lining and footbed.
    phi=np.linspace(0,2*np.pi,129)[:-1];rim=[];inner=[]
    for t in phi:
        x=.016+.029*np.cos(t);y=-.094+.038*np.sin(t);rim.append([x,y,roof(x,y)+.003]);inner.append([.016+.024*np.cos(t),-.094+.030*np.sin(t),.030])
    child_mesh('Thick padded navy ankle lining',rim+inner,[(i,(i+1)%128,128+(i+1)%128,128+i) for i in range(128)],clean_lining)
    child_mesh('Dark cushioned insole',inner,[tuple(range(128))],clean_upper)
    seam('Round padded blue ankle collar',rim,.0042,clean_lining,True)
    # A raised foam tongue remains below the existing physical knot.
    ty=np.linspace(-.057,.039,37);tv=[];tf=[]
    for y in ty:
        half=.018*(.88+.12*np.sin(np.pi*(y+.057)/.096))
        for xoff in np.linspace(-half,half,17):
            x=center(y)+xoff;tv.append([x,y,roof(x,y)+.003+.003*np.exp(-((y+.052)/.014)**2)])
    for i in range(36):
        for j in range(16):tf.append((i*17+j,(i+1)*17+j,(i+1)*17+j+1,i*17+j+1))
    child_mesh('Padded woven basketball tongue',tv,tf,tongue_mat)
    for sign in [-1,1]:
        seam('Tongue bound edge',[[center(y)+sign*.018*(.88+.12*np.sin(np.pi*(y+.057)/.096)),y,roof(center(y)+sign*.018*(.88+.12*np.sin(np.pi*(y+.057)/.096)),y)+.0035] for y in ty],.00095,blue_accent)
    strip('Tongue woven label',[(y,-.19,.19) for y in np.linspace(-.056,-.043,9)],blue_accent,.008)
    # Four paired black eyelets; all actual laces come from frozen physical strands.
    for y in [-.034,-.013,.008,.029]:
        for sign in [-1,1]:
            x=center(y)+sign*.024;z=roof(x,y)+.0038
            ring=[[x+.0021*np.cos(t),y+.0021*np.sin(t),z] for t in np.linspace(0,2*np.pi,25)[:-1]]
            seam('Reinforced athletic lace eyelet',ring,.0007,clean_sole,True)
    # Short heel pull loop, behind the padded collar and inside the measured envelope.
    seam('Navy heel pull tab',[[.008,-.131,.079],[.008,-.133,.098],[.022,-.133,.098],[.022,-.131,.079]],.0022,navy_panel)

from restore_surface import finish_previous_shoe
shoe_audit=None;shoe_object=None;shoe_parts=[]
def repair_shoe(ob,index):
    global shoe_audit,shoe_object,shoe_parts
    before=set(bpy.data.objects);ob.name='OriginalShoe_PreviousPretty'
    build_previous_shoe(ob,index)
    shoe_parts=[ob]+sorted(set(bpy.data.objects)-before,key=lambda x:x.name)
    pos=np.load(E/'motion_positions.npy',mmap_mode='r')[0,index]
    rot=np.load(E/'motion_rotations.npy',mmap_mode='r')[0,index]
    shoe_audit=finish_previous_shoe(shoe_parts,pos,rot);shoe_object=ob
    (R/(args.out+'-geometry-invariant-'+args.allocation+'.json')).write_text(json.dumps(shoe_audit,indent=2)+'\n')

objects=[]
for g in meta['geoms']:
    name=g['name'];m=shoe if name=='shoe_original_visual' else rubber if 'pad' in name.lower() else silver
    if g['kind']!=7:raise RuntimeError(('Unexpected visible non-mesh',g))
    mid=g['mesh'];uv=Z[f'uv{mid}'] if f'uv{mid}' in Z else None
    if name=='shoe_original_visual' and uv is not None:
        # The source atlas is stored with image-row V; Blender uses bottom-up V.
        uv=uv.copy();uv[...,1]=1-uv[...,1]
    ob=mesh(str(g['id'])+'_'+name,Z[f'v{mid}'].tolist(),Z[f'f{mid}'].tolist(),m,uv)
    if name=='shoe_original_visual' and uv is None:
        # MuJoCo supplies object-generated coordinates when OBJ has no UV.
        tc=shoe.node_tree.nodes.new('ShaderNodeTexCoord');shoe.node_tree.links.new(tc.outputs['Generated'],tex.inputs['Vector'])
    if name=='shoe_original_visual':repair_shoe(ob,len(objects))
    objects.append(ob)

ropes=[]
for i in range(2):
    ob=mesh('Frozen physical strand '+str(i),Z[f'flex_rest{i}'].tolist(),Z[f'flex_faces{i}'].tolist(),[gold,purple][i])
    ropes.append(ob)

def cube(name,loc,size,m,bevel=0.):
    bpy.ops.mesh.primitive_cube_add(size=2,location=loc);ob=bpy.context.object;ob.name=name;ob.scale=np.array(size)/2
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);ob.data.materials.append(m)
    if bevel:
        b=ob.modifiers.new('Soft furniture edge','BEVEL');b.width=bevel;b.segments=3;ob.modifiers.new('Corner normals','WEIGHTED_NORMAL')
    return ob


from types import SimpleNamespace
from appearance_environment import build_environment
armmat=mat('Same YAM satin black housing',(.038,.043,.048),.55,.38)
def env_mesh(name,vertices,faces,material,smooth=False):
    return mesh(name,vertices,faces,material)
os.environ['LAB_LIGHTING_PROFILE']=str(R/'final-lighting.json')
environment,_,_=build_environment(dict(args=SimpleNamespace(look='lab',view='head',table_layout=str(R/'layout.json')),s=s,material=mat,arm=armmat,palm=silver,finger=silver,rope=mat('Unused environment rope',(.22,.0045,.006)),brass=mat('Unused brass',(.5,.3,.1)),mesh=env_mesh))
armdata=np.load(R/'arms-prefix.npz');armmeta=json.loads((R/'arms.json').read_text());armobjects=[]
for g in armmeta['geoms']:
    mid=g['mesh'];armobjects.append(mesh('YAM '+g['name'],armdata[f'v{mid}'].tolist(),armdata[f'f{mid}'].tolist(),armmat))
armposes=armdata['poses']
spec=json.loads((R/'camera-design.json').read_text());A=np.array(spec['lab_scene_transform'],float)
cd=bpy.data.cameras.new('Shared fixed robot head camera');cam=bpy.data.objects.new(cd.name,cd);s.collection.objects.link(cam);s.camera=cam
cam.matrix_world=Matrix(spec['fixed_lab_camera']);cd.clip_start=.001;cd.clip_end=100
K=np.asarray(spec['intrinsics'],float);fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2]
s.render.pixel_aspect_x=1;s.render.pixel_aspect_y=float(fx/fy);cd.sensor_fit='HORIZONTAL';cd.sensor_width=36;cd.lens=float(fx*36/1280);cd.shift_x=float((640-cx)/1280);cd.shift_y=float((cy-360)*(fx/fy)/1280)
positions=np.load(E/'motion_positions.npy',mmap_mode='r');rotations=np.load(E/'motion_rotations.npy',mmap_mode='r');laces=np.load(E/'motion_lace.npy',mmap_mode='r')
frames=list(range(900)) if args.frames=='all' else list(map(int,args.frames.split(',')));frames=frames[args.part::args.parts]
out=R/args.out;out.mkdir(exist_ok=True);start=time.time()
renderer_hash=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
camera_hash=hashlib.sha256((R/'camera-design.json').read_bytes()).hexdigest()
source_hashes={n:hashlib.sha256((E/n).read_bytes()).hexdigest() for n in ['metadata.json','motion_positions.npy','motion_rotations.npy','motion_lace.npy','meshes.npz']}
display_map=json.loads((R/'display-map.json').read_text())
for output_fi in frames:
    fi=int(display_map[output_fi])
    dst=out/f'frame-{output_fi:04d}.png';recpath=dst.with_suffix('.json')
    if dst.exists() and recpath.exists():
        previous=json.loads(recpath.read_text());assert previous['renderer_sha256']==renderer_hash and previous['camera_sha256']==camera_hash
        continue
    for j,ob in enumerate(objects):
        pose=np.eye(4);pose[:3,:3]=rotations[fi,j];pose[:3,3]=positions[fi,j];ob.matrix_world=Matrix((A@pose).tolist())
    lo=0
    for ob,count in zip(ropes,meta['flex_counts']):
        xyz=(laces[fi,lo:lo+count]@A[:3,:3].T+A[:3,3]).astype(np.float32)
        ob.data.vertices.foreach_set('co',xyz.ravel());ob.data.update();lo+=count
    for j,ob in enumerate(armobjects):ob.matrix_world=Matrix((A@armposes[fi,j]).tolist())
    s.cycles.seed=1719;s.render.filepath=str(dst);__import__('matched_camera').render(s,cam,output_fi if os.environ.get('PRETTY_MODE') else fi,bpy.ops.render.render)
    rec=dict(unique_frame=fi,source_provenance=meta['unique_provenance'][fi],renderer_sha256=renderer_hash,camera_sha256=camera_hash,source_hashes=source_hashes,full_arms='Previously accepted fitted arm poses; not recorded robot joint trajectories',physics_steps=0,resolution=[s.render.resolution_x,s.render.resolution_y],samples=s.cycles.samples,environment=environment,scene_transform=A.tolist())
    rec['output_frame']=output_fi;rec['lace_color']='uniform purple';recpath.write_text(json.dumps(rec));print('FRAME',fi,flush=True)
(out/('worker-complete-'+args.allocation+'.json')).write_text(json.dumps(dict(frames=frames,elapsed=time.time()-start,renderer_sha256=renderer_hash,camera_sha256=camera_hash),indent=2))
