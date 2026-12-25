"""Task-specific surface geometry; no dynamics or contact response."""
import math

import numpy as np
import trimesh
from hood_door import door_frames
import catalog_models as catalog


WHITE = [0.88, 0.89, 0.87, 1]
NAVY = [0.06, 0.08, 0.20, 1]
GLASS = [0.70, 0.83, 0.85, 0.20]
LIQUID = [0.85, 0.59, 0.10, 0.55]


def landmarks(objects):
    points = {}
    for name, obj in objects.items():
        x, y = obj["xy"]
        w, d, h = obj["size"]
        if name == "rack":
            for side, dx in [("left", -w / 2), ("right", w / 2), ("mid", 0)]:
                points[f"{name}.top_{side}"] = [x + dx, y - d / 2, h]
                points[f"{name}.bottom_{side}"] = [x + dx, y - d / 2, 0]
        elif name.startswith("flask_"):
            points[f"{name}.cap"] = [x, y, h]
            points[f"{name}.base"] = [x, y - d / 2, 0]
            points[f"{name}.shoulder"] = [x, y, h * 0.78]
        elif name == "serological_wrapper":
            points[name+".near"] = [x,y-d/2,h+obj.get("base_z",0)]
        elif name.startswith("tipbox_") and obj.get("catalog"):
            belt = catalog.TIPS[obj["catalog"]][0]
            z = belt+.001 if obj.get("lid_state") == "upright" else h
            points[name+".top_left"] = [x-.47*w,y+.47*d,z]
            points[name+".top_right"] = [x+.47*w,y+.47*d,z]
            points[name+".base"] = [x,y-.45*d,0.]
            for label,sign in [("left",-1),("right",1)]:
                points[name+".belt_"+label] = [x+sign*.49*w,y-.49*d,belt]
                points[name+".foot_"+label] = [x+sign*.445*w,y-.435*d,0.]
        elif name.startswith("tipbox_"):
            points[f"{name}.top_left"] = [x - w / 2, y - d / 2, h]
            points[f"{name}.top_right"] = [x + w / 2, y - d / 2, h]
            points[f"{name}.base"] = [x, y - d / 2, 0]
        elif name == "controller":
            if obj.get("catalog"):
                scale = (h-.019)/275
                for label,u,v in [("nose",225,178),("rear",494,65),("heel",474,289)]:
                    points[name+"."+label] = [x+(u-455)*scale,y-d/2,.019+(295-v)*scale]
            points[f"{name}.base"] = [x, y - d / 3, 0.01]
            points[f"{name}.top"] = [x - (.065 if obj.get("catalog") else .015), y, h]
        elif name.startswith("wall_pipette_"):
            z = obj["base_z"]
            points[f"{name}.top"] = [x, y, z + h]
            points[f"{name}.bottom"] = [x, y, z]
        elif name == "table_pipette":
            axis = np.array([-.07, -1., 0.])
            axis /= np.linalg.norm(axis)
            tip = np.array([x + .012, y + .12, .018])
            points[f"{name}.tip"] = tip.tolist()
            points[f"{name}.button"] = (tip + axis * d).tolist()
        elif name == "marker":
            points[f"{name}.start"] = [x - .03, y - .06, .009]
            points[f"{name}.end"] = [x + .03, y + .06, .009]
    for key, point in points.items():
        obj = objects[key.split(".")[0]]
        angle = obj.get("yaw_rad", 0.)
        center = np.r_[obj["xy"], 0.]
        rotation = trimesh.transformations.rotation_matrix(angle, [0, 0, 1])[:3, :3]
        points[key] = (rotation @ (np.array(point) - center) + center).tolist()
    return points


class SceneBuilder:
    def __init__(self):
        self.parts = []

    def add(self, name, mesh, rgba, object_id=None):
        if not np.isfinite(mesh.vertices).all() or not len(mesh.faces):
            raise ValueError(f"Invalid geometry: {name}")
        mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            name=name, baseColorFactor=np.array(rgba), metallicFactor=0,
            roughnessFactor=0.28 if rgba[3] < 1 else 0.48,
            alphaMode="BLEND" if rgba[3] < 1 else "OPAQUE", doubleSided=True))
        self.parts.append({"name": name, "object_id": object_id or name,
                           "mesh": mesh, "rgba": rgba})

    def box(self, name, center, size, rgba, object_id=None, yaw=0):
        mesh = trimesh.creation.box(extents=size)
        if yaw:
            mesh.apply_transform(trimesh.transformations.rotation_matrix(yaw, [0, 0, 1]))
        mesh.apply_translation(center)
        self.add(name, mesh, rgba, object_id)

    def cylinder(self, name, start, end, radius, rgba, object_id=None, radius_top=None):
        a, b = np.array(start), np.array(end)
        length = np.linalg.norm(b - a)
        if radius_top is None:
            mesh = trimesh.creation.cylinder(radius=radius, height=length, sections=32)
        else:
            mesh = trimesh.creation.revolve(np.array([
                [0, -length / 2], [radius, -length / 2],
                [radius_top, length / 2], [0, length / 2]]), sections=32)
        mesh.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], (b - a) / length))
        mesh.apply_translation((a + b) / 2)
        self.add(name, mesh, rgba, object_id)

    def ring(self, name, center, r_outer, r_inner, height, rgba, object_id):
        mesh = trimesh.creation.annulus(r_min=r_inner, r_max=r_outer, height=height, sections=32)
        mesh.apply_translation(center)
        self.add(name, mesh, rgba, object_id)

    def perforated_plate(self, name, width, height, nx, ny, hole_radius, thickness,
                         transform, rgba, object_id):
        """Actual through-holes in a rectangular plate, including their walls."""
        verts, faces = [], []
        cx, cy = width / nx, height / ny
        angles = np.linspace(0, 2 * np.pi, 32, endpoint=False)
        # Include cell corner rays so the assembled outer boundary is rectangular.
        corner = math.atan2(cy, cx)
        angles = np.unique(np.r_[angles, corner, np.pi - corner, np.pi + corner, 2 * np.pi - corner])
        n = len(angles)
        for i in range(nx):
            for j in range(ny):
                center = np.array([(i + .5) * cx - width / 2, (j + .5) * cy - height / 2])
                direction = np.c_[np.cos(angles), np.sin(angles)]
                distance = np.minimum(cx / 2 / np.maximum(abs(direction[:, 0]), 1e-9),
                                      cy / 2 / np.maximum(abs(direction[:, 1]), 1e-9))
                inner = center + direction * hole_radius
                outer = center + direction * distance[:, None]
                start = len(verts)
                for z, ring in [(-thickness / 2, inner), (-thickness / 2, outer),
                                (thickness / 2, inner), (thickness / 2, outer)]:
                    verts.extend(np.c_[ring, np.full(n, z)].tolist())
                for k in range(n):
                    q = (k + 1) % n
                    for a, b, c, d in [(k, q, n + q, n + k),
                                       (2*n+k, 3*n+k, 3*n+q, 2*n+q),
                                       (k, 2*n+k, 2*n+q, q),
                                       (n+k, n+q, 3*n+q, 3*n+k)]:
                        faces.extend([[start+a, start+b, start+c], [start+a, start+c, start+d]])
        mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
        mesh.apply_transform(transform)
        self.add(name, mesh, rgba, object_id)

    def flask(self, name, obj):
        x, y = obj["xy"]
        w, d, h = obj["size"]
        # A hollow bottle body with shoulders and an open neck. Rear and inner
        # surfaces are shape-prior completions, not measured transparent surfaces.
        angles = np.linspace(0,2*np.pi,40,endpoint=False)
        neck_radius = obj.get("neck_radius_m",w*.15)
        def section(rx,ry,power,z):
            # Rounded rectangular footprint transitions into a circular neck.
            cs, sn = np.cos(angles), np.sin(angles)
            return np.c_[x+rx*np.sign(cs)*abs(cs)**power,
                         y+ry*np.sign(sn)*abs(sn)**power,np.full(len(angles),z)]
        profiles = [(w*.45,d*.45,.43,0), (w/2,d/2,.43,h*.035),
                    (w/2,d/2,.43,h*.65), (w*.45,d*.47,.55,h*.71),
                    (neck_radius,neck_radius,1,h*.82), (neck_radius,neck_radius,1,h*.94)]
        # One continuous wall returns around the neck rim and down the inner
        # side, retaining the access opening after removing the cap.
        rings = [section(*p) for p in profiles]
        for rx,ry,power,z in reversed(profiles):
            rings.append(section(rx-.0008, ry-.0008, power, max(z,.001)))
        n = len(angles)
        faces = []
        for k in range(len(rings)-1):
            for i in range(n):
                j = (i+1)%n
                a,b,c,dv = k*n+i,k*n+j,(k+1)*n+j,(k+1)*n+i
                faces.extend([[a,b,c],[a,c,dv]])
        for i in range(1,n-1):
            last = (len(rings)-1)*n
            faces.extend([[0,i+1,i],[last,last+i,last+i+1]])
        self.add(f"{name}_shell",trimesh.Trimesh(vertices=np.vstack(rings),faces=faces),obj["rgba"],name)
        if obj.get("show_liquid",True):
            liquid = trimesh.creation.cylinder(radius=1,height=h*.24,sections=n)
            for i,vertex in enumerate(liquid.vertices):
                vx,vy,vz = vertex
                liquid.vertices[i] = [x + np.sign(vx)*abs(vx)**.43*(w/2-.0015),
                                      y + np.sign(vy)*abs(vy)**.43*(d/2-.0015), vz+h*.13]
            self.add(f"{name}_liquid_visual",liquid,[.83,.52,.10,.6],name)
        if obj.get("cap_state")!="off":
            self.cylinder(f"{name}_cap",[x,y,h*.87],[x,y,h+.002],obj.get("cap_radius_m",w*.182),WHITE,name)
        for z in np.linspace(h * .1, h * .58, 5):
            self.box(f"{name}_graduation_{z:.4f}", [x - w * .22, y - d / 2 - .0004, z],
                     [w * .18, .0006, .0012], [0.9, 0.85, 0.59, 1], name)

    def pipette(self, name, origin, axis, length, rgba):
        origin, axis = np.array(origin), np.array(axis, dtype=float)
        axis /= np.linalg.norm(axis)
        def p(t):
            return origin + axis * length * t
        self.cylinder(f"{name}_shaft", p(.01), p(.35), .0028, WHITE, name, radius_top=.0051)
        self.cylinder(f"{name}_body", p(.35), p(.86), .0085, rgba, name, radius_top=.0155)
        self.cylinder(f"{name}_collar", p(.84), p(.91), .017, WHITE, name)
        self.cylinder(f"{name}_plunger_stem", p(.91), p(.97), .003, rgba, name)
        self.cylinder(f"{name}_button", p(.97), p(1.0), .009, rgba, name)
        side = np.cross(axis,[1.,0,0])
        side /= np.linalg.norm(side)
        # White rear shell and a continuous bent finger rest around the grip.
        self.cylinder(f"{name}_rear_shell",p(.43)+side*.006,p(.86)+side*.009,
                      .005,WHITE,name,radius_top=.009)
        bend = p(.88)+side*.026
        self.cylinder(f"{name}_hook_root",p(.88)+side*.005,bend,.0045,WHITE,name)
        self.cylinder(f"{name}_hook_return",bend,p(.83)+side*.031,.0045,WHITE,name,radius_top=.0032)
        panel = trimesh.creation.box(extents=[.006,.001,.018])
        panel.apply_transform(trimesh.geometry.align_vectors([0,0,1],axis))
        panel.apply_translation(p(.69)-side*.0133)
        self.add(f"{name}_volume_window",panel,[.49,.52,.53,1],name)


def hinged_door(s, hood):
    d = hood["door"]
    span = d.get("leaf_width",2*hood["half_width"]+.014)
    for key,frame in zip(("upper","lower"),door_frames(hood)):
        owner = "door_"+key
        first = len(s.parts)
        length = d[key+"_length"]
        thick = d["panel_thickness"]
        offset = d["hinge_offset"]
        s.box(owner+"_glass",[0,offset,-length/2],[span,thick,length-.002],
              [.94,.96,.95,.08],owner)
        silver = [.62,.63,.61,1.]
        for side in [-1,1]:
            x = side*d.get("hinge_span",span-.050)/2
            s.cylinder(owner+f"_barrel_{side}",[x-.014,0,0],[x+.014,0,0],.0034,silver,owner)
            s.box(owner+f"_hinge_leaf_{side}",[x,.001,-.009],[.029,.0025,.014],silver,owner)
        if key == "lower":
            hx = hood["handle_x"]-hood["center_x"]
            z = -d["handle_from_middle"]
            width = hood["handle_width"]
            for sign in [-1,1]:
                x = hx+sign*width/2
                s.cylinder(f"sash_handle_foot_{sign}",[x,offset-.002,z],[x,offset-.010,z],.006,silver,owner)
                s.cylinder(f"sash_handle_bend_{sign}",[x,offset-.008,z],[x-sign*.011,offset-.024,z],.0045,silver,owner)
            s.cylinder("sash_handle",[hx-width/2+.010,offset-.024,z],[hx+width/2-.010,offset-.024,z],
                       .0045,silver,owner)
        for part in s.parts[first:]:
            part["mesh"].apply_transform(frame)


def build_scene(objects, variant="clip2", show_slide=False, hood=None):
    s = SceneBuilder()
    # For older per-clip exports the original hood dimensions remain available.
    if hood:
        cx, half = hood["center_x"], hood["half_width"]
        front, back = hood["front_y"], hood["back_y"]
    else:
        cx, half, front, back = 0., .424, -.02, .666
    mid, depth = (front + back) / 2, back - front
    height = (hood or {}).get("height",.77)
    s.box("worktop", [cx, mid, -.015], [2*half+.04, depth, .03], [.46,.47,.48,1], "hood")
    s.box("back_wall", [cx, back+.009, (height-.01)/2], [2*half+.046,.018,height+.01], [.64,.65,.61,1], "hood")
    if hood and "door" in hood:
        setback = hood["door"]["head_pivot_setback"]
        s.box("hood_ceiling", [cx,mid+setback/2,height+.005],[2*half+.04,depth-setback,.010],WHITE,"hood")
        s.box("interior_lamp", [cx,front+setback+.025,height-.004],[2*half*.77,.019,.008],WHITE,"hood")
    left_hanger, right_hanger = objects["wall_pipette_left"], objects["wall_pipette_right"]
    hanger_x = (left_hanger["xy"][0] + right_hanger["xy"][0])/2
    hanger_z = left_hanger["base_z"]+.80*left_hanger["size"][2]
    s.box("empty_pipette_holder", [hanger_x,back-.012,hanger_z], [.043,.024,.031], WHITE, "hood")
    s.cylinder("holder_screw",[hanger_x,back-.024,hanger_z],[hanger_x,back-.026,hanger_z],
               .004,[.47,.47,.45,1],"hood")
    for sign in [-1, 1]:
        wall_x = cx + sign * (half+.020)
        side_height = height if hood and "door" in hood else .665
        s.box(f"side_wall_{sign}", [wall_x, mid, (side_height-.005)/2], [.009,depth,side_height+.005], [.86,.88,.87,.13], "hood")
        if hood and "door" in hood:
            vertices = s.parts[-1]["mesh"].vertices
            vertices[(vertices[:,1]<mid)&(vertices[:,2]>height/2),1] += setback
            post_x = cx+sign*(half+.019)
            post = trimesh.creation.box(extents=[.033,.019,math.hypot(setback,height)])
            post.apply_transform(trimesh.geometry.align_vectors([0,0,1],[0,setback,height]))
            post.apply_translation([post_x,front+setback/2,height/2])
            s.add(f"front_frame_{sign}",post,WHITE,"hood")
        s.box(f"side_rail_{sign}", [cx + sign*(half+.009),mid,.008], [.018,depth,.016], WHITE, "hood")
        for i in range(35):
            s.box(f"vent_{sign}_{i}", [cx + sign*(half+.009), front + (i+.5)*depth/35, .0162],
                  [.009,.002,.0004], [.48,.44,.40,1], "hood")
    s.box("front_lip", [cx,front,-.010], [2*half+.04,.006,.020], [.68,.70,.69,1], "hood")
    if hood and "door" in hood:
        hinged_door(s,hood)
    elif hood:
        z = hood["opening"]
        h = hood["handle_height_above_edge"]+.075
        s.box("sash_glass", [cx,front,z+h/2], [2*half+.024,.005,h], [.94,.97,.96,.08], "sash")
        s.box("sash_lower_edge", [cx,front,z+.0015], [2*half+.024,.006,.003], [.75,.79,.72,.42], "sash")
        hx, hz = hood["handle_x"], z+hood["handle_height_above_edge"]
        span = hood["handle_width"]
        silver = [.63,.61,.59,1]
        for sign in [-1,1]:
            x = hx + sign * span/2
            s.cylinder(f"sash_handle_foot_{sign}", [x,front-.003,hz], [x,front-.010,hz], .0075, silver, "sash")
            s.cylinder(f"sash_handle_bend_{sign}", [x,front-.008,hz], [x-sign*.012,front-.027,hz], .005, silver, "sash")
        s.cylinder("sash_handle", [hx-span/2+.011,front-.027,hz], [hx+span/2-.011,front-.027,hz],
                   .0055, silver, "sash")
    for name, obj in objects.items():
        x, y = obj["xy"]
        w, d, h = obj["size"]
        rgba = obj["rgba"]
        if name == "serological_wrapper":
            catalog.nunc_wrap(s,name,obj)
        elif name == "serological_pipette":
            catalog.nunc_pipette(s,name,obj)
        elif name.startswith("tipbox_") and obj.get("catalog"):
            catalog.rainin_box(s,name,obj,variant)
        elif name == "controller" and obj.get("catalog"):
            catalog.s1_filler(s,name,obj)
        elif name == "rack":
            # Four-way rack candidate: 32 holes on each broad side, four large
            # wells on the upward narrow face and twelve on the opposite face.
            for yy, label in [(y - d / 2, "front"), (y + d / 2, "rear")]:
                transform = trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])
                transform[:3, 3] = [x, yy, h / 2]
                if obj.get("catalog"):
                    # Manufacturer product photograph shows two 4 x 4 groups
                    # separated by a central web, and open short ends.
                    gap = .009*w/.174
                    block = (w-gap)/2
                    for k,sign in enumerate([-1,1]):
                        tf = transform.copy()
                        tf[0,3] += sign*(block+gap)/2
                        s.perforated_plate(f"rack_{label}_wells_{k}",block,h,4,4,
                                           .0058 if label=="front" else .0041,.002,tf,rgba,name)
                    s.box(f"rack_{label}_web",[x,yy,h/2],[gap,.002,h],rgba,name)
                else:
                    s.perforated_plate(f"rack_{label}_32_wells", w, h, 8, 4,
                                       .0058 if label == "front" else .0041, .002,
                                       transform, rgba, name)
            for zz, label, nx, ny, r in [(h - .001, "top", 4, 1, .015),
                                          (.001, "bottom", 6, 2, .00875)]:
                transform = np.eye(4)
                transform[:3, 3] = [x, y, zz]
                s.perforated_plate(f"rack_{label}_wells", w, d, nx, ny, r, .002,
                                   transform, rgba, name)
            for dx in [-w / 2, w / 2]:
                if obj.get("catalog"):
                    for sign in [-1,1]:
                        s.box(f"rack_end_post_{dx}_{sign}",[x+dx*.98,y+sign*(d/2-.002),h/2],[.003,.004,h],rgba,name)
                        s.box(f"rack_end_lip_{dx}_{sign}",[x+dx*.98,y,h/2+sign*(h/2-.002)],[.003,d,.004],rgba,name)
                    continue
                s.box(f"rack_end_{dx}", [x + dx, y, h / 2], [.003, d, h], rgba, name)
        elif name.startswith("flask_"):
            s.flask(name, obj)
        elif name.startswith("tipbox_"):
            s.box(f"{name}_bottom", [x, y, .003], [w, d, .006], WHITE, name)
            for dx in [-w / 2, w / 2]:
                s.box(f"{name}_side_{dx}", [x + dx, y, h / 2], [.002, d, h], GLASS, name)
            for dy in [-d / 2, d / 2]:
                s.box(f"{name}_edge_{dy}", [x, y + dy, h / 2], [w, .002, h], GLASS, name)
            spacing = .009
            plate = np.eye(4)
            plate[:3,3] = [x,y,h-.008]
            s.perforated_plate(f"{name}_tray",12*spacing,8*spacing,12,8,.0023,.002,plate,rgba,name)
            # Each tip has an open top, a tapered wall and a distal aperture.
            # Racks on video have unknown identity; 9 mm pitch is a nominal prior.
            profile = [[.00022,0],[.00036,0],[.0020,.032],[.0026,.035],
                       [.0026,.0392],[.0022,.0392],[.0017,.032],[.00022,0]]
            blank = trimesh.creation.revolve(np.asarray(profile), sections=16)
            for i in range(12):
                for j in range(8):
                    tip = blank.copy()
                    tip.apply_translation([x + (i-5.5)*spacing,y + (j-3.5)*spacing,h-.0412])
                    s.add(f"{name}_tip_{i}_{j}",tip,[.86,.89,.87,.38],name)
            if obj.get("lid_state") != "off_rack_location_unobserved":
                open_lid = name == "tipbox_red" and variant == "clip1"
                lid_name = name + ("_lid_open" if open_lid else "_lid")
                s.box(lid_name, [x, y, h + .003], [w + .003, d + .003, .004], [*rgba[:3], .42], name)
                if open_lid:
                    hinge = [x,y+d/2,h+.003]
                    s.parts[-1]["mesh"].apply_transform(trimesh.transformations.rotation_matrix(-math.pi/2,[1,0,0],hinge))
        elif name == "controller":
            s.cylinder("controller_stand_base", [x,y-.005,.001], [x,y-.005,.007], .048, WHITE, "controller_stand")
            cradle = trimesh.creation.annulus(r_min=.018, r_max=.024, height=.028, sections=48)
            cradle.apply_scale([1.12,.90,1])
            cradle.apply_translation([x,y,.021])
            s.add("controller_stand_socket", cradle, WHITE, "controller_stand")
            # Side silhouette of the translucent S1 family, with two triggers
            # and a downward-facing nose. Hidden internals are illustrative.
            a = np.array([x-.041,y,h-.011])
            b = np.array([x+.030,y,h-.038])
            s.cylinder("controller_grip", [x+.004,y,.010], [x+.012,y,h-.035], .0145, rgba, name, radius_top=.018)
            s.cylinder("controller_pump_shell", a,b,.015,rgba,name,radius_top=.021)
            s.cylinder("controller_motor_visible", a+[.006,0,-.001],b-[.003,0,0],.007,[.32,.40,.39,1],name)
            s.cylinder("controller_nose_collar",a-[0,0,.002],a-[.002,0,.013],.013,WHITE,name)
            s.cylinder("controller_nose",a-[.002,0,.013],a-[.006,0,.042],.008,WHITE,name,radius_top=.006)
            for k in range(2):
                s.box(f"controller_trigger_{k}", [x-.008,y-.004,h-.056-k*.018],
                      [.016,.019,.012], WHITE, name)
        elif name.startswith("wall_pipette_"):
            if obj.get("catalog"):
                catalog.manual_pipette(s,name,obj,[x,y,obj["base_z"]],[0,0,1],h)
            else:
                s.pipette(name, [x, y, obj["base_z"]], [0, 0, 1], h, rgba)
            s.box(f"{name}_holder", [x, y + .009, obj["base_z"] + h * .8], [.04, .027, .025], WHITE, name)
        elif name == "table_pipette":
            if obj.get("catalog"):
                catalog.manual_pipette(s,name,obj,[x+.012,y+.12,.018],[-.07,-1,0],d)
            else:
                s.pipette(name, [x + .012, y + .12, .018], [-.07, -1, 0], d, rgba)
        elif name == "marker":
            s.cylinder(name, [x - .03, y - .06, .009], [x + .03, y + .06, .009], .006, WHITE, name)
            s.cylinder("marker_cap", [x - .03, y - .06, .009], [x - .015, y - .03, .009], .007, NAVY, name)
            s.cylinder("marker_tail",[x+.025,y+.050,.009],[x+.03,y+.06,.009],.0065,NAVY,name)
            for i in range(2 if variant=="clip1" else 1):
                s.box(f"wrapper_{i}", [x-.016-.012*i,y-.018-.040*i,.001],
                      [.085,.035,.001],[.91,.90,.84,1],"wrappers",yaw=1.07+(obj.get("yaw_rad") or 0))
        elif name == "counting_slide" and show_slide:
            # The base, spacer and cover form two independent chamber voids.
            # Interior depth/shape are proxies. Only the two port centers and
            # the external silhouette can be estimated from the image.
            offset = obj.get("port_offset_m",.021)
            hole_panel = w-2*offset
            base_h=.00084 if obj.get("catalog_half_moon") else .4*h
            gap=.00010 if obj.get("catalog_half_moon") else .28*h
            cover_h=h-base_h-gap
            cover_z=h-cover_h/2
            spacer_z=base_h+gap/2
            s.box(name, [x,y,base_h/2],[w,d,base_h],rgba,name)
            s.box("slide_cover_center",[x,y,cover_z],[w-2*hole_panel,d,cover_h],rgba,name)
            for side in [-1,1]:
                panel = np.eye(4)
                panel[:3,3] = [x+side*offset,y,cover_z]
                s.perforated_plate(f"slide_port_{side}",hole_panel,d,1,1,.0027,cover_h,panel,rgba,name)
                if obj.get("catalog_half_moon"):
                    mesh=s.parts[-1]["mesh"]
                    local=mesh.vertices[:,:2]-panel[:2,3]
                    inner=np.isclose(np.linalg.norm(local,axis=1),.0027,atol=1e-9)
                    # Flatten the inward arc into a straight lip. The opposite
                    # arc stays circular on the exposed side of the loading area.
                    mesh.vertices[inner,0]=panel[0,3]+side*np.maximum(side*local[inner,0],0.)
                s.box(f"slide_spacer_end_{side}",[x+side*(w/2-.001),y,spacer_z],
                      [.002,d,gap],rgba,name)
                s.box(f"slide_spacer_rail_{side}",[x,y+side*(d/2-.002),spacer_z],
                      [w-.004,.004,gap],rgba,name)
            s.box("slide_spacer_divider",[x,y,spacer_z],[.002,d-.008,gap],rgba,name)
        elif name == "source_tube":
            r = w/2
            wall = .00065
            profile = [[0,0],[r*.57,0],[r*.91,h*.24],[r,h*.92],[r*1.13,h*.94],
                       [r*1.13,h],[r-wall,h],[r-wall,.25*h],[r*.48,.0015],[0,.0015],[0,0]]
            shell = trimesh.creation.revolve(np.asarray(profile),sections=48)
            shell.apply_translation([x,y,0])
            s.add(name,shell,rgba,name)
        elif name == "small_vial":
            s.cylinder(name,[x,y,.001],[x,y,h-.006],w/2,GLASS,name)
            s.cylinder(name+"_cap",[x,y,h-.006],[x,y,h],w*.57,[.1,.3,.75,1],name)
        elif name.startswith("bottle_cap_"):
            # A single hollow mesh has an open skirt and a closed top. The
            # origin of the editable control is the geometric center.
            r=w/2
            wall=obj["wall_m"]
            profile=[[0,h/2-wall],[r-wall,h/2-wall],[r-wall,-h/2],
                     [r,-h/2],[r,h/2-.001],[r-.001,h/2],[0,h/2],[0,h/2-wall]]
            shell=trimesh.creation.revolve(np.asarray(profile),sections=48)
            shell.apply_translation([x,y,obj["base_z"]])
            s.add(name,shell,rgba,name)
        elif name.startswith("loose_cap"):
            s.ring(name,[x,y,h/2],w/2,w/2-.0012,h,rgba,name)
            s.cylinder(name+"_base",[x,y,0],[x,y,.001],w/2,rgba,name)
        elif name == "clear_sleeve":
            # Translucent tall packaging behind the controller. Taper, folds
            # and wall thickness are visible-shape approximations.
            rings = []
            angles = np.linspace(0,2*np.pi,30,endpoint=False)
            for t,ratio in [(0,.72),(.04,.84),(.67,.94),(.89,1.),(.94,.95),(1.,1.)]:
                cs,sn = np.cos(angles),np.sin(angles)
                rings.append(np.c_[x-.018*t+ratio*w/2*np.sign(cs)*abs(cs)**.55,
                                   y+ratio*d/2*sn*(1+.14*np.cos(5*angles)),
                                   t*h+.0015*np.sin(3*angles)])
            faces = []
            n = len(angles)
            for k in range(len(rings)-1):
                for i in range(n):
                    j = (i+1)%n
                    a,b,c,e = k*n+i,k*n+j,(k+1)*n+j,(k+1)*n+i
                    faces.extend([[a,b,c],[a,c,e]])
            s.add(name,trimesh.Trimesh(vertices=np.vstack(rings),faces=faces),rgba,name)
    if variant == "clip1":
        s.cylinder("small_vial", [-.19, .23, .001], [-.19, .23, .04], .006, GLASS, "small_vial")
        s.cylinder("small_vial_cap", [-.19, .23, .04], [-.19, .23, .046], .007, [.1, .3, .75, 1], "small_vial")
    for part in s.parts:
        owner = "controller" if part["object_id"] == "controller_stand" else part["object_id"]
        obj = objects.get(owner)
        if obj and obj.get("yaw_rad"):
            transform = trimesh.transformations.rotation_matrix(
                obj["yaw_rad"], [0, 0, 1], point=[*obj["xy"], 0])
            part["mesh"].apply_transform(transform)
            if "decal" in part:
                patch = part["decal"]
                patch["vertices"] = trimesh.transform_points(patch["vertices"],transform).tolist()
    return s.parts
