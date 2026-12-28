"""Pixel evidence only. No world frame, actuator target or live video input."""
import os
os.environ["OPENCV_IO_MAX_IMAGE_PIXELS"] = "1024000"
import cv2 as cv
import numpy as np
import json
import math
import sys
from pathlib import Path

# Fixed camera, native unrectified images. Search in the table regions reviewed
# in this station's footage. Red objects elsewhere (bag, trolley) are irrelevant.
WINDOWS = {'a': (580,290,835,435), 'b': (105,460,304,710), 'd': (1070,560,1279,800)}
LEVELS = (105,130,155)


def rack_box(frame, cam):
    x,y,r,b = WINDOWS[cam]
    blue,green,red = frame[y:b,x:r].astype(np.int16).transpose(2,0,1)
    mask = ((red>140)&(red-green>64)&(red-blue>64)).astype('uint8')
    close = cv.morphologyEx(mask,cv.MORPH_CLOSE,np.ones((5,5),np.uint8))
    stats = cv.connectedComponentsWithStats(close)[2][1:]
    candidates=[]
    for u,v,w,h,area in stats:
        if (4200 <= area <= 16000 and area/(w*h) > .32 and
            ((cam=='a' and 135<=w<=200 and 46<=h<=100)
             or (cam!='a' and 85<=w<=150 and 135<=h<=220))):
            candidates.append([int(x+u),int(y+v),int(w),int(h)])
    return candidates[0] if len(candidates)==1 else None


def loops(frame, box):
    # Bright closed contours on the main rack face. These can be holes, caps,
    # reflections or rims. Do not infer tube count or physical scale.
    x,y,w,h=box
    origin=(x-4,y-5)
    b,g,r=frame[y-5:y+round(.69*h),x-4:x+w+1].transpose(2,0,1)
    found=[]
    for level in LEVELS:
        bw=((np.minimum(g,b)>level)&(r>130)).astype('uint8')
        contours,hier=cv.findContours(bw,cv.RETR_CCOMP,cv.CHAIN_APPROX_SIMPLE)
        if hier is None: continue
        for c,link in zip(contours,hier[0]):
            if link[3]<0: continue
            u,v,d,e=cv.boundingRect(c)
            if 5<=d<=14 and 3<=e<=10 and d>=e and cv.contourArea(c)>=7:
                found.append([origin[0]+u+(d-1)/2,origin[1]+v+(e-1)/2,d,e,level])
    return found


def recurring(rows):
    # Require multiple contrast settings per frame, then repeated frames.
    # Missing/ambiguous observations remain in the denominator.
    groups=[]
    for i,observations in enumerate(rows):
        for x,y,w,h,k in observations:
            dist=[math.hypot(x-g[0][0],y-g[0][1]) for g in groups]
            if dist and min(dist)<=2.0:
                group=groups[dist.index(min(dist))]
            else:
                group=[]
                groups.append(group)
            group.append((x,y,w,h,k,i))
    ret=[]
    for group in groups:
        good={i for i in range(len(rows)) if len({p[4] for p in group if p[5]==i})>=2}
        if len(good)<max(3,.7*len(rows)): continue
        obs=np.array([p[:4] for p in group if p[5] in good])
        x,y,w,h=np.median(obs,axis=0).tolist()
        ret.append(dict(image_center_px=[x,y],inner_bbox_px=[w,h],repeat_frames=len(good)))
    return sorted(ret,key=lambda t:t['image_center_px'])


def review(root):
    views={}
    contours=[]
    for cam in WINDOWS:
        files=sorted((root/cam).glob('*.jpg'))
        boxes=[]
        for path in files:
            frame=cv.imread(str(path),cv.IMREAD_COLOR|cv.IMREAD_IGNORE_ORIENTATION)
            if frame is None or frame.shape!=(800,1280,3): raise ValueError('bad native frame')
            box=rack_box(frame,cam)
            if box is not None: boxes.append(box)
            if cam=='a': contours.append(loops(frame,box) if box else [])
        if not files: raise ValueError('empty camera stream')
        views[cam]=dict(total=len(files),detections=len(boxes),
                        median_xywh_px=np.median(boxes,axis=0).tolist() if boxes else None,
                        origin_span_px=np.ptp(np.array(boxes)[:,:2],axis=0).tolist() if boxes else None)
    return dict(rack_regions=views,main_view_loops=recurring(contours),pixel_frame='S0/cama',
                scope='Fixed-station appearance only. No tube identity, depth or inter-camera correspondences.')

if __name__=='__main__':
    cv.setNumThreads(1)
    print(json.dumps(review(Path(sys.argv[1])),allow_nan=False))
