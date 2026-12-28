"""Run with the existing VKL OpenCV environment. No device access or image re-encoding."""
import sys,pathlib,struct,json,math
from pathlib import Path
import numpy as np
from itertools import product
import cv2 as cv
sys.path.insert(0,str(Path(sys.argv[1]).resolve()))
from vkl_pairs import bearing,pose,pairs
p=json.loads(Path(sys.argv[2]).read_text())
meta={c['topic'][-1]:c['variants'][0]['metadata'] for c in p['channels'] if c['messages']}
candidates={'b':[[698,148],[23,384]],'d':[[514,70],[1244,217]]}
def inspect_group(cam,xy):
    # Ray consistency only, in native image angles. Never convert to target coordinates.
    a,b=meta['a'],meta[cam]
    ra,ta=pose(a,'bodyFrame')
    rb,tb=pose(b,'bodyFrame')
    rel=tb-ta
    out=dict(pixels_A_pair=xy,by_model={})
    probes=np.array([[0]*4]+list(product((-2,2),repeat=4)))+np.ravel(xy)
    for model in ('kb4','ds'):
        x=bearing(a['models'][model],probes[:,:2],model)@ra.T
        y=bearing(b['models'][model],probes[:,2:],model)@rb.T
        def gap(a,b):
            n=np.cross(a,rel)
            return np.degrees(np.arcsin(np.clip(np.abs(np.sum(n*b,axis=1))/np.linalg.norm(n,axis=1),0,1)))
        err=np.maximum(gap(x,y),gap(y,x))
        dot=np.sum(x*y,axis=1)
        ray_distance=(x@rel-dot*(y@rel))/(1-dot**2)
        if not np.all(np.isfinite(ray_distance)) or min(ray_distance)<=0: raise ValueError('degenerate rays')
        out['by_model'][model]=dict(angle_deg=float(np.degrees(np.arccos(dot[0]))),epipolar_residual_deg=float(err[0]),
            relative_depth_span_pct_across_16_pixel_trials=float(np.ptp(ray_distance[1:])/ray_distance[0]*100))
    return out
out=dict(recording_sha256=p['sha256'],manual_review_seq=137075,associations={cam:inspect_group(cam,xy) for cam,xy in candidates.items()},
    observations=[],source='Archived camera JPEGs, no new device access',metric_envelope_mm=None,robot_target=None,
    warnings=['Manual point identity unverified. Camera frame and translation scale not independently validated.',
              'A-side distance to candidate <=25 px. Mutual SIFT, ratio <0.75. Three views of a static setup are correlated.',
              '16 stress cases perturb all four pixel coordinates by +/-2 px. Span is relative to nominal ray depth, not an error bound.',
              'No evidence of complete tooling through its full travel. No mapping from image side to arm IP.'])
sift=cv.SIFT_create(nfeatures=3200,contrastThreshold=.025)
for seq in (137057,137075,137093):
    fs={}
    for cam in 'abd':
        raw=(Path(sys.argv[3])/f'{seq}{cam}.jpg').read_bytes()
        im=cv.imdecode(np.frombuffer(raw,np.uint8),cv.IMREAD_GRAYSCALE|cv.IMREAD_IGNORE_ORIENTATION)
        if im.shape!=(800,1280):raise ValueError('frame size')
        fs[cam]=sift.detectAndCompute(im,None)
    for cam,xy in candidates.items():
        pts=pairs(fs['a'],fs[cam])
        out['observations'].append(dict(seq=seq,pair='a-'+cam,all_mutual_matches=len(pts),
            near_A_tip_matched=int(sum(np.linalg.norm(pts[:,:2]-xy[0],axis=1)<=25)) if len(pts) else 0))
print(json.dumps(out,indent=2,allow_nan=False))
