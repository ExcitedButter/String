"""Offline nominal UFACTORY ROS 2 Gripper Lite model. No controller interface."""
from pathlib import Path
import hashlib, json, math, xml.etree.ElementTree as ET
import numpy as np

HERE = Path(__file__).resolve().parent
UP = HERE / 'upstream'
NS = '{http://ros.org/wiki/xacro}'

def require(test, message):
    if not test:
        raise ValueError(message)

def read_file(path):
    return json.loads(path.read_text())

def vec(s):
    v=np.array([float(i) for i in s.split()])
    require(v.shape==(3,) and np.isfinite(v).all(), 'Invalid 3-vector')
    return v

def stl(path):
    data=path.read_bytes()
    n=int.from_bytes(data[80:84],'little')
    require(n>0 and len(data)==84+50*n,'Invalid binary STL')
    faces=np.frombuffer(data,dtype=[('n','<3f4'),('tri','<9f4'),('attr','<u2')],offset=84)
    v=faces['tri'].astype(float).reshape(-1,3)*1000
    require(np.isfinite(v).all(),'Nonfinite vertex')
    return v

def model():
    manifest=read_file(UP/'sources.json')
    for name,entry in manifest.items():
        raw=(UP/name).read_bytes()
        blob=b'blob '+str(len(raw)).encode()+b'\0'+raw
        require(hashlib.sha1(blob).hexdigest()==entry['git_blob_sha1'],'Source changed: '+name)
    xml=ET.parse(UP/'uflite_gripper.urdf.xacro').getroot().find(NS+'macro')
    elements={j.find('child').get('link'):j for j in xml.iter('joint')}
    parts=[]
    for link in xml.findall('link'):
        name=link.attrib['name']
        if name.endswith('link_tcp'):
            tcp=vec(elements[name].find('origin').attrib['xyz'])*1000
            continue
        inertia=link.find('inertial')
        mass=float(inertia.find('mass').get('value'))*1000
        center=vec(inertia.find('origin').get('xyz'))*1000
        mesh=link.find(NS+'common_link_collision')
        require(mesh.get('origin_rpy')=='0 0 0' and mesh.get('origin_xyz')=='0 0 0','Unexpected mesh transform')
        fname=mesh.get('mesh_filename').split('/')[-1].replace('${name_suffix}','')+'.stl'
        v=stl(UP/fname)
        joint=elements[name]
        delta=np.zeros(3)
        if joint.get('type')=='prismatic':
            o=joint.find('origin')
            require(o.get('rpy')=='0 0 0' and float(joint.find('limit').get('lower'))==0,'New reference frame')
            off=vec(o.get('xyz'))*1000
            center+=off
            v+=off
            delta=vec(joint.find('axis').get('xyz'))*float(joint.find('limit').get('upper'))*1000
        else:
            require(fname=='shell.stl' and joint.get('type')=='fixed','Unexpected link')
        parts.append((fname,mass,center,v,delta))
    require(len(parts)==3 and np.allclose(parts[1][4],-parts[2][4]),'Unexpected gripper configuration')
    return parts,tcp

def bounds(vertices):
    """Full occupied extent along each model axis, before clearance allowances."""
    a=np.asarray(vertices,dtype=float)
    require(a.ndim==2 and a.shape[1]==3 and len(a)>0 and np.isfinite(a).all(),'Invalid geometry')
    lo,hi=a.min(axis=0),a.max(axis=0)
    return dict(min_mm=lo.round(6).tolist(),max_mm=hi.round(6).tolist(),
        size_mm=(hi-lo).round(5).tolist(),radial_extent_mm=round(float(np.linalg.norm(a[:,:2],axis=1).max()),6))

def evaluate():
    parts,tcp=model()
    m=math.fsum(p[1] for p in parts)
    com=lambda u:sum(p[1]*(p[2]+u*p[4]) for p in parts)/m
    require(np.allclose(com(0),com(1)),'COM varies with opening')
    # Each vertex is affine in the opening coordinate. Extrema of each axis
    # and of the radius over this straight segment occur at an endpoint.
    swept=np.vstack([p[3]+u*p[4] for p in parts for u in (0,1)])
    geom=bounds(swept)
    capture=read_file(HERE/'audit/left-passive.json')
    rows=capture['rows']
    require(capture['ip']=='192.0.2.13' and capture['port']==30002 and
            capture['hardware_commands'] is False and capture['settings_changed'] is False and len(rows)>0,'Wrong sample')
    keys=('firmware','state','cmd_num','error_code','warn_code','tcp_payload_kg','tcp_center_of_mass_raw',
          'tcp_offset_mm_rad','collision_tool_type','collision_sensitivity','self_collision_detection')
    require(all(r[k]==rows[0][k] for r in rows for k in keys),'Inconsistent controller snapshot')
    status={k:rows[0][k] for k in keys}
    status.update(received_at=capture['finished_at'],frames=len(rows),arm='left',ip=capture['ip'])
    return dict(scope='offline_reference_only',deployment_approved=False,hardware_commands=False,
        measured_assembly=dict(mass_kg=None,com_mm=None,tcp_mm=None,collision_shape=None,matched_to_reference=False),
        reported_settings_only=status,official_specs=dict(lite6_max_payload_g=600,lg1000_online_g=290,lg1000_hardware_pdf_g=350),
        nominal_ros2=dict(variant='humble / STL / G1',frame='uflite_gripper_link (identity attachment to link_eef)',
          mass_g=round(m,6),com_mm=com(0).round(6).tolist(),tcp_mm=tcp.round(6).tolist(),
          whole_travel_mesh_extent=geom,coverage='STL only. No cable, modified fingers, external adapter, workpiece or safety margin.',
          parts=[dict(mesh=n,mass_g=round(w,6),center_at_zero_mm=c.round(5).tolist(),motion_mm=d.round(5).tolist(),
                      triangles=len(v)//3) for n,w,c,v,d in parts]),
        sdk_geometry_types={'7':'Lite Gripper','21':'Cylinder','22':'Cuboid'},
        official_sources=read_file(HERE/'references.json'),upstream_files=read_file(UP/'sources.json'))

if __name__=='__main__':
    out=evaluate()
    print(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False))
