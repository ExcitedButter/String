"""Check camera-internal geometry on corresponding image features. No robot transform."""
from pathlib import Path
import cv2 as cv, numpy as np
import json, sys, struct, math
from itertools import combinations
cv.setNumThreads(1)
cv.setRNGSeed(455)
def rot(q):
    x,y,z,w=(q[k] for k in "xyzw")
    if abs(math.hypot(x,y,z,w)-1)>1e-5:raise ValueError("invalid sensor orientation")
    m=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+2*w*m+2*m@m

def pose(data,kind):
    item=data['camera_internal_extrinsic'][kind]
    return rot(item['orientation']),np.array([item['position'][k] for k in 'xyz'])

def unit(x):
    return x/np.linalg.norm(x,axis=1)[:,None]

def bearing(k,uv,kind):
    p=k['pinhole']
    xy=(uv-np.array([p['cx'],p['cy']]))/[p['fx'],p['fy']]
    r2=np.sum(xy**2,axis=1)
    if kind=='kb4':
        r=np.sqrt(r2)
        theta=r.copy()
        for _ in range(12):
            fac=[k['k%d'%i]*theta**(2*i) for i in range(1,5)]
            derivative=1+sum((3+2*i)*v for i,v in enumerate(fac))
            if np.any(derivative<=0):raise ValueError('ambiguous radial inverse')
            residual=theta*(1+sum(fac))-r
            theta-=residual/derivative
        if np.max(np.abs(residual))>1e-9:raise ValueError('inverse failed')
        return np.column_stack([xy*(np.sin(theta)/np.maximum(r,1e-14))[:,None],np.cos(theta)])
    a,b=k['alpha'],k['xi']
    mz=(1-a*a*r2)/(a*np.sqrt(1-(2*a-1)*r2)+1-a)
    f=(mz*b+np.sqrt(mz*mz+(1-b*b)*r2))/(mz*mz+r2)
    return np.column_stack([xy*f[:,None],f*mz-b])

def pairs(a,b):
    bf=cv.BFMatcher(cv.NORM_L2)
    def one(x,y):
        return {(m.queryIdx,m.trainIdx) for m,n in bf.knnMatch(x,y,k=2) if m.distance<.75*n.distance}
    match=one(a[1],b[1])&{(j,i) for i,j in one(b[1],a[1])}
    return np.array(sorted({(*a[0][i].pt,*b[0][j].pt) for i,j in match}))

def compare(a,b,ma,mb):
    cross=pairs(a,b)
    out=dict(matches=len(cross))
    if len(cross)<4:return out
    ra,ta=pose(ma,'bodyFrame')
    rb,tb=pose(mb,'bodyFrame')
    for model in ['kb4','ds']:
        x=bearing(ma['models'][model],cross[:,:2],model)@ra.T
        y=bearing(mb['models'][model],cross[:,2:],model)@rb.T
        def angle(x,y):
            norm=unit(np.cross(x,tb-ta))
            return np.degrees(np.arcsin(np.clip(abs(np.sum(y*norm,axis=1)),0,1)))
        err=np.maximum(angle(x,y),angle(y,x))
        out[model]=dict(median_deg=float(np.median(err)),under_0p25_deg=int((err<.25).sum()),
                        p90_deg=float(np.percentile(err,90)))
    return out

def main():
    p=json.loads(Path(sys.argv[1]).read_text())
    meta={c['topic'][-1]:c['variants'][0]['metadata'] for c in p['channels'] if c['messages']}
    delta=[]
    for item in meta.values():
        rb,tb=pose(item,'bodyFrame')
        ri,ti=pose(item,'imuFrame')
        delta.append((ri@rb.T,ti-ri@rb.T@tb))
    dr=[np.linalg.norm(cv.Rodrigues(a[0]@b[0].T)[0]) for a,b in combinations(delta,2)]
    dt=[np.linalg.norm(a[1]-b[1]) for a,b in combinations(delta,2)]
    results=dict(recording_sha256=p['sha256'],assumption='Camera frame to body and IMU respectively. Source position units unverified.',
        max_pairwise_body_imu_rotation_diff_deg=max(math.degrees(np.linalg.norm(a[0]-b[0],ord='fro')/math.sqrt(2)) for a,b in combinations(delta,2)),
        max_pairwise_body_imu_translation_diff_source_units=max(dt),pairs={},
        method='Mutual SIFT matches with ratio <0.75 on raw grayscale, deduplicated by pixel pair. No geometry filter. Larger of the two angular distances to the other viewing plane. No observed correspondences are surveyed.',
        scope='Scene consistency only. No arm registration or 3D target. Repeated views of a static scene are correlated.',
        deployment_approved=False,hardware_commands=False,selected_model=None,robot_target=None)
    sift=cv.SIFT_create(nfeatures=3200,contrastThreshold=.025)
    for idx in (137057,137075,137093):
        feats={}
        for cam in 'abd':
            tag,n=struct.unpack('>cI',sys.stdin.buffer.read(5))
            assert tag.decode()==cam and n<=6000000
            frame=cv.imdecode(np.frombuffer(sys.stdin.buffer.read(n),np.uint8),cv.IMREAD_GRAYSCALE|cv.IMREAD_IGNORE_ORIENTATION)
            assert frame.shape==(800,1280)
            feats[cam]=sift.detectAndCompute(frame,None)
        for a,b in [('a','b'),('a','d')]:
            results['pairs'].setdefault(a+'-'+b,{})[idx]=compare(feats[a],feats[b],meta[a],meta[b])
    print(json.dumps(results,allow_nan=False,indent=2))
if __name__=='__main__':main()
