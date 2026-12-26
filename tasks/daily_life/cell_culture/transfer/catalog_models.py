"""External shapes reconstructed from the photographed catalog items, in metres."""
import math

import numpy as np
import trimesh

WHITE = [.89,.88,.84,1.]
CLEAR = [.91,.95,.96,.19]
NAVY = [.12,.15,.32,1.]
PAPER = [.93,.91,.84,1.]
TIPS = {
    # Body/cover heights and unseen tip profiles are estimates from photographs.
    # The catalog supplies capacities and packaging, not mating dimensions.
    "30389225": (.034,.041,.00245,.011,[.85,.15,.17,1.]),
    "30389239": (.039,.049,.00315,.017,[.25,.66,.57,1.]),
    "30389212": (.064,.078,.00365,.024,[.27,.55,.79,1.]),
}


def decal(part, texture, vertices, uv=None, faces=None):
    part["decal"] = {"texture":texture,"vertices":np.asarray(vertices).tolist(),
                     "uv":uv if uv is not None else [[0,0],[1,0],[1,1],[0,1]],
                     "faces":faces if faces is not None else [[0,1,2],[0,2,3]]}


def band_mesh(rings, cap=True):
    rings = np.asarray(rings)
    n = rings.shape[1]
    faces = []
    for k in range(len(rings)-1):
        for i in range(n):
            a, b = k*n+i, k*n+(i+1)%n
            faces.extend([[a,b,b+n],[a,b+n,a+n]])
    if cap:
        last = (len(rings)-1)*n
        for i in range(1,n-1):
            faces.extend([[0,i+1,i],[last,last+i,last+i+1]])
    mesh = trimesh.Trimesh(rings.reshape(-1,3),faces,process=False)
    mesh.fix_normals()
    return mesh


def rectangle(width,depth):
    # Radiused injection-moulded corners, counterclockwise from the right.
    radius = min(.003,depth*.15,width*.15)
    points = []
    for k,(sx,sy) in enumerate([(1,1),(-1,1),(-1,-1),(1,-1)]):
        for a in np.linspace(k*math.pi/2,(k+1)*math.pi/2,5):
            points.append([sx*(width/2-radius)+radius*math.cos(a),
                           sy*(depth/2-radius)+radius*math.sin(a)])
    return np.asarray(points)


def shell(name,s,x,y,rows,color,owner):
    rings = []
    for w,d,z in rows:
        xy = rectangle(w,d) + [x,y]
        rings.append(np.c_[xy,np.full(len(xy),z)])
    s.add(name,band_mesh(rings),color,owner)


def rainin_box(s,name,obj,variant):
    x,y = obj["xy"]
    w,d,h = obj["size"]
    sku = obj["catalog"]
    belt,length,radius,exposed,color = TIPS[sku]
    # Follow the outer wall back down its inner surface; the base is open above.
    shell(name+"_bottom",s,x,y,[(w*.89,d*.87,0),(w*.91,d*.89,.0015),
          (w*.98,d*.98,belt),(w*.98-.003,d*.98-.003,belt),
          (w*.89-.003,d*.87-.003,.002)],WHITE,name)
    z0,z1 = .003,belt*.69
    def front(z):
        return y-d*(.87+.11*z/belt)/2-.0004
    decal(s.parts[-1],sku,[[x+q*w,front(z),z] for q,z in
          [(-.39,z0),(.39,z0),(.39,z1),(-.39,z1)]])
    plate_z = belt+.0007
    exposed = obj.get("tip_exposure_m",exposed)
    # Fill the rim up to the perforated insert. Leave its 96 bores open.
    for side in [-1,1]:
        fw,fd = (w-.108)/2,(d-.072)/2
        s.box(f"{name}_rim_x{side}",[x+side*(w-fw)/2,y,plate_z],[fw,d,.003],color,name)
        skirt = .006
        s.box(f"{name}_band_y{side}",[x,y+side*(d/2-.0007),belt-skirt/2],
              [w,.0015,skirt],color,name)
        s.box(f"{name}_band_x{side}",[x+side*(w/2-.0007),y,belt-skirt/2],
              [.0015,d-.003,skirt],color,name)
        s.box(f"{name}_rim_y{side}",[x,y+side*(d-fd)/2,plate_z],[.108,fd,.003],color,name)
    transform = np.eye(4)
    transform[:3,3] = [x,y,plate_z]
    s.perforated_plate(name+"_tray",.108,.072,12,8,radius*.92,.003,transform,color,name)
    rim_z = plate_z+exposed+obj.get("tip_seat_lift_m",0.)
    ratio = (length-exposed)/length
    profile = np.array([[.00020,0],[.00036,0],[radius*.55,length*.45],
        [radius*.85,length*ratio],[radius,length*ratio+.0015],[radius,length-.001],
        [radius*1.05,length-.001],[radius*1.05,length],[radius*.86,length],
        [radius*.86,length*ratio+.002],[radius*.46,length*.45],[.00020,0]])
    tip = trimesh.creation.revolve(profile,sections=24)
    empty = {tuple(pair) for pair in obj.get("empty_wells",[])}
    for i in range(12):
        for j in range(8):
            if (i,j) in empty:
                continue
            px,py = x+(i-5.5)*.009,y+(j-3.5)*.009
            mesh = tip.copy()
            mesh.apply_translation([px,py,rim_z-length])
            s.add(f"{name}_tip_{i}_{j}",mesh,[.89,.92,.94,.28],name)
            s.cylinder(f"{name}_filter_{i}_{j}",[px,py,rim_z-exposed*.75],
                       [px,py,rim_z-exposed*.42],radius*.81,[.93,.93,.90,1],name)
    if obj.get("lid_state") == "off_rack_location_unobserved":
        return
    opened = obj.get("lid_state")=="upright"
    lid = name+("_lid_open" if opened else "_lid")
    # Open lower side of a clear raised cover. The latch and hinge barrels are
    # part of this same body, so they follow its rotation.
    edge = .0014
    shell(lid,s,x,y,[(w*.945,d*.934,h),(w*.96,d*.95,h-.001),
        (w,d,belt+.001),(w-2*edge,d-2*edge,belt+.001),
        (w*.945-2*edge,d*.934-2*edge,h-edge)],CLEAR,name)
    pieces = [s.parts[-1]["mesh"]]
    for z,depth,width in [(belt-.005,.003,.031),(belt+.0004,.004,.038)]:
        latch = trimesh.creation.box(extents=[width,depth,.002])
        latch.apply_translation([x,y-d/2-.001,z])
        pieces.append(latch)
    for dx in [-.016,.016]:
        bar = trimesh.creation.box(extents=[.002,.003,.008])
        bar.apply_translation([x+dx,y-d/2-.001,belt-.002])
        pieces.append(bar)
    s.parts[-1]["mesh"] = trimesh.util.concatenate(pieces)
    if opened:
        pivot = [x,y+d/2,belt+.001]
        s.parts[-1]["mesh"].apply_transform(trimesh.transformations.rotation_matrix(-math.pi/2,[1,0,0],pivot))


def s1_filler(s,name,obj):
    x,y = obj["xy"]
    w,d,h = obj["size"]
    # Side silhouette traced in the manufacturer's 650 x 865 photo of 9521.
    # Image axes are horizontal and down. Keep product-photo and world vertices
    # paired, so the side view has the photographed display, motor and housing.
    levels = [(20,375,477),(24,285,488),(33,187,493),(55,187,499),
              (67,187,503),(74,187,492),(76,331,488),(83,346,473),
              (94,353,457),(105,357,452),(132,367,457),
              (170,379,469),(211,393,482),(264,410,500),(293,421,509)]
    scale = (h-.019)/275
    def point(u,v,offset=0):
        return [x+(u-455)*scale,y+offset,.019+(295-v)*scale]
    rings,vertices,uv,faces = [],[],[],[]
    for k,(v,left,right) in enumerate(levels):
        sides = [point(left,v,-d/2),point(right,v,-d/2),point(right,v,d/2),point(left,v,d/2)]
        rings.append(sides)
        for u in [left+.8,right-.8]:
            vertices.append(point(u,v,-d/2-.00008))
            uv.append([u/650,1-v/865])
        if k:
            i = 2*k
            faces.extend([[i-2,i,i+1],[i-2,i+1,i-1]])
    s.add("controller_housing",band_mesh(rings),[.08,.53,.66,.68],name)
    decal(s.parts[-1],"s1",vertices,uv,faces)
    for stem,px,z0,z1,r in [("collar",225,76,99,35),("nose",225,99,178,20)]:
        s.cylinder("controller_"+stem,point(px,z1),point(px,z0),r*scale,WHITE,name)
    for i,(u,v) in enumerate([(341,117),(352,155)]):
        s.box(f"controller_trigger_{i}",point(u,v),[.014,.019,.014],WHITE,name)
    # Worktop stand visible in both recordings, distinct from the handheld filler.
    cradle = trimesh.creation.annulus(r_min=.018,r_max=.026,height=.026,sections=64)
    cradle.apply_scale([1.32,.86,1])
    cradle.apply_translation([x+.002,y,.021])
    s.add("controller_stand_socket",cradle,WHITE,"controller_stand")
    base = trimesh.creation.cylinder(radius=1,height=.008,sections=64)
    base.apply_scale([.049,.036,1])
    base.apply_translation([x,y,.004])
    s.add("controller_stand_base",base,WHITE,"controller_stand")


def manual_pipette(s,name,obj,origin,axis,length):
    axis = np.asarray(axis,float)
    axis /= np.linalg.norm(axis)
    # Front is toward the viewer for the hangers, upward for the table pipette.
    side = np.cross([1.,0,0],axis)
    side /= np.linalg.norm(side)
    if side[2] < -.5:
        side *= -1
    across = np.cross(side,axis)
    def p(t,dx=0,dy=0):
        return np.asarray(origin)+axis*t*length+across*dx+side*dy
    def turned(label,sections,color):
        profile = [[0,sections[0][0]*length]]+[[r,t*length] for t,r in sections]+[[0,sections[-1][0]*length]]
        mesh = trimesh.creation.revolve(np.asarray(profile),sections=40)
        mesh.apply_transform(trimesh.geometry.align_vectors([0,0,1],axis))
        mesh.apply_translation(origin)
        s.add(name+"_"+label,mesh,color,name)
    nominal = obj.get("range_ul")
    nozzle = {20:.0014,200:.0018,1000:.0032}.get(nominal,.00185)
    turned("shaft",[(0,nozzle),(.07,nozzle*1.5),(.33,.0049)], [.74,.73,.70,1])
    measured = obj.get("rigid_shape")
    if measured:
        step = measured["outlet_collar_offset_m"]/length
        sleeve = [(step-.006,.0031),(step,.0041),(.33,.0055),(.40,.0066)]
    else:
        sleeve = [(.045,nozzle*1.5),(.27,.0041),(.33,.0055),(.40,.0066)]
    turned("ejector_sleeve",sleeve, [.84,.83,.80,1])
    turned("grip",[(.32,.0066),(.36,.010),(.45,.012),(.72,.014),(.81,.014),(.88,.011)],NAVY)
    shell = trimesh.creation.uv_sphere(radius=1,count=[24,32])
    shell.apply_scale([.008,.009,length*.237])
    rotation = np.eye(4)
    rotation[:3,:3] = np.column_stack([across,side,axis])
    shell.apply_transform(rotation)
    shell.apply_translation(p(.627,0,.008))
    s.add(name+"_rear_shell",shell,WHITE,name)
    panel_pts = [p(t,a,.0168) for t,a in [(.47,-.0031),(.78,-.0031),(.78,.0031),(.47,.0031)]]
    decal(s.parts[-1],"xls_side",panel_pts)
    # The manual shows a finger hook, offset ejector and independent volume lock.
    s.cylinder(name+"_hook",p(.86,0,.002),p(.86,0,.028),.0042,WHITE,name)
    s.cylinder(name+"_hook_end",p(.86,0,.028),p(.81,0,.033),.0042,WHITE,name,radius_top=.003)
    s.cylinder(name+"_ejector_bar",p(.79,0,.024),p(.82,0,.024),.0061,NAVY,name)
    turned("volume_lock",[(.87,.010),(.90,.0115),(.914,.0105)],NAVY)
    if measured:
        cone = 1.-measured["button_stem_offset_m"]/length
        radius = measured["rim_diameter_m"]/2.
        turned("plunger_stem",[(.89,.0027),(cone,.0027)], [.67,.67,.65,1])
        turned("button",[(cone,.0042),(cone+.005,.0048),(.986,radius*.74),
                         (.993,radius),(1.,radius*.95)],NAVY)
        turned("button_face",[(.9998,radius*.84),(1.0001,radius*.84)],WHITE)
    else:
        turned("plunger_stem",[(.90,.004),(.973,.0046)], [.67,.67,.65,1])
        turned("button",[(.964,.006),(.974,.009),(.992,.0105),(1,.009)],WHITE)
    if nominal:
        t = 1.0002
        # Keep the complete photographed circular face, including its range.
        angles = np.linspace(0,2*np.pi,48,endpoint=False)
        disk = np.r_[[[0.,0.]],np.c_[np.cos(angles),np.sin(angles)]]
        verts = [p(t,dx*.0088,dy*.0088) for dx,dy in disk]
        faces = [[0,i+1,(i+1)%48+1] for i in range(48)]
        decal(s.parts[-1],"sl"+str(nominal),verts,(.5+.5*disk).tolist(),faces)
    turned("collar",[(.31,.0052),(.33,.0068),(.365,.0073)],WHITE)


def nunc_pipette(s,name,obj):
    x,y = obj["xy"]
    w,length,h = obj["size"]
    r = w*.5
    z = h*.50
    def pt(t):
        return np.array([x,y+(t-.5)*length,z])
    profile = np.array([[.0007,0],[.0011,0],[r,.089*length],[r,.91*length],
        [.0045,.94*length],[.0045,length],[.0037,length],[.0037,.94*length],
        [r-.0007,.91*length],[r-.0007,.089*length],[.0007,0]])
    body = trimesh.creation.revolve(profile,sections=40)
    body.apply_transform(trimesh.geometry.align_vectors([0,0,1],[0,1,0]))
    body.apply_translation(pt(0))
    s.add(name+"_barrel",body,CLEAR,name)
    s.cylinder(name+"_plug",pt(.955),pt(.979),.0036,WHITE,name)
    s.cylinder(name+"_band",pt(.902),pt(.921),r+.0001,[.75,.095,.08,1],name)
    marks = []
    for i in range(126):
        mesh = trimesh.creation.box(extents=[.004 if i%5==0 else .0018,.00027,.00015])
        mesh.apply_translation(pt(.10+.79*i/125)+[0,0,r])
        marks.append(mesh)
    s.add(name+"_graduations",trimesh.util.concatenate(marks),[.24,.22,.21,1],name)


def nunc_wrap(s,name,obj):
    x,y = obj["xy"]
    w,d,h = obj["size"]
    z = obj.get("base_z",0)
    s.box(name,[x,y,z+h/2],[w,d,h],PAPER,name)
    decal(s.parts[-1],"nunc_wrapper",[[x-w/2,y-d/2,z+h+.00002],[x+w/2,y-d/2,z+h+.00002],
                                     [x+w/2,y+d/2,z+h+.00002],[x-w/2,y+d/2,z+h+.00002]])
