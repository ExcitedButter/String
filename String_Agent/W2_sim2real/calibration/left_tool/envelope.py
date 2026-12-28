"""Offline geometry for the W2 left tool. No SDK, sockets or controller payloads."""
from itertools import product
import math
import numpy as np

def check(ok, message):
    if not ok:
        raise ValueError(message)

def vector(v):
    check(isinstance(v,(list,tuple)) and len(v)==3 and
          all(type(x) in (int,float) and math.isfinite(x) for x in v),'Need three finite millimetre coordinates')
    return np.asarray(v,dtype=float)

def vertices(box):
    lo,hi=vector(box['min_mm']),vector(box['max_mm'])
    check(np.all(hi>lo),'Each maximum must exceed the minimum')
    return np.array(list(product(*zip(lo,hi))))

def shapes(points):
    pts=np.asarray(points,dtype=float)
    check(pts.ndim==2 and pts.shape[1]==3 and len(pts)>0 and np.isfinite(pts).all(),'Invalid points')
    lo,hi=pts.min(0),pts.max(0)
    check(np.all(hi>lo),'Not a 3D region')
    # The cylinder axis lies on flange Z. Preserve actual intervals separately.
    # Do not infer what point a particular firmware treats as its offset anchor.
    radius=float(np.hypot(pts[:,0],pts[:,1]).max())
    return {'cuboid':dict(min_mm=lo.tolist(),max_mm=hi.tolist(),lengths_mm=(hi-lo).tolist(),
                          geometric_center_mm=((hi+lo)/2).tolist()),
            'z_axis_cylinder':dict(radius_mm=radius,z_interval_mm=[float(lo[2]),float(hi[2])],
                                   height_mm=float(hi[2]-lo[2])),
            'controller_offset':None,'clearance_verified':False}

def custom(request,assembly_id):
    check(request.get('side')=='left' and request.get('frame')=='flange' and
          request.get('unit')=='mm','Wrong side, frame or unit')
    if not request.get('components'): return None
    check(isinstance(assembly_id,str) and assembly_id.strip() and request.get('assembly_id')==assembly_id,
          'Assembly identity mismatch')
    check(request.get('full_travel_including_accessories') is True and
          isinstance(request.get('measurement_source'),str) and request['measurement_source'].strip(),
          'Missing full travel or measurement source')
    seen=set()
    pts=[]
    for b in request['components']:
        name=b.get('part')
        check(isinstance(name,str) and name.strip() and name.strip() not in seen,'Missing or duplicate part')
        seen.add(name.strip())
        pts.append(vertices(b))
    return np.vstack(pts)

def analyze(points,poses,phases):
    """Maximum chord from the same vertex at the start, over sampled rigid poses."""
    p=np.asarray(points,float)
    geometry=shapes(p)
    t=np.asarray(poses,float)
    check(t.ndim==3 and len(t)>0 and t.shape[1:]==(4,4) and np.isfinite(t).all()
          and np.allclose(t[:,3,:],[0,0,0,1]) and np.allclose(np.linalg.det(t[:,:3,:3]),1)
          and np.allclose(t[:,:3,:3].transpose(0,2,1)@t[:,:3,:3],np.eye(3)),'Invalid pose')
    # Initial flange coordinate frame. No camera transform or scene collision test.
    relative=np.linalg.inv(t[0])@t
    initial_axis=np.array([0.,0.,0.])
    max_delta=[];flange_delta=[]
    lo,hi=np.full(3,np.inf),np.full(3,-np.inf)
    for g in relative:
        x=p@g[:3,:3].T+g[:3,3]
        lo=np.minimum(lo,x.min(axis=0))
        hi=np.maximum(hi,x.max(axis=0))
        delta=x-p
        max_delta.append(math.sqrt(float(np.einsum('ij,ij->i',delta,delta).max())))
        flange_delta.append(float(np.linalg.norm(g[:3,3]-initial_axis)))
    peak_by_phase={}
    first=0
    for item in phases:
        k=item['step']
        check(type(k) is int and first<=k<len(t),'Invalid phase interval')
        peak_by_phase[item['phase']]=dict(samples=k-first+1,max_vertex_shift_mm=max(max_delta[first:k+1]),
                                      max_flange_shift_mm=max(flange_delta[first:k+1]))
        first=k+1
    check(first==len(t),'Incomplete simulation')
    return dict(local_shape=geometry,sim_samples=len(t),phase_peaks_from_initial=peak_by_phase,
        sampled_extent_in_initial_frame_mm=dict(min=lo.tolist(),max=hi.tolist()),peak_shift_mm=max(max_delta),
        duration_or_inter_sample_safety_verified=False)
