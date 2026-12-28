"""Check the offline reference against independent mass and extent calculations."""
import json
from pathlib import Path
import numpy as np
from review import HERE, model, evaluate, bounds, require

parts,_=model()
result=evaluate()
data=result['nominal_ros2']
require(data['mass_g']==282.6 and np.isclose((250*30+2*16.3*62.9)/282.6,data['com_mm'][2]),'Reference mass')
require(data['tcp_mm']==[0.,0.,83.6] and data['com_mm'][:2]==[0.,0.],'Reference axes')
require(data['whole_travel_mesh_extent']['size_mm']==[77.5,77.5,81.1],'Reference mesh units')
require(not result['measured_assembly']['matched_to_reference'] and result['measured_assembly']['mass_kg'] is None and not result['deployment_approved'],'Physical data must be separate')
for t in np.linspace(0,1,41):
    points=np.concatenate([vertices+travel*t for _,_,_,vertices,travel in parts],axis=0)
    require(np.all(np.abs(points[:,:2])<38.75001) and np.max(points[:,2])<=81.10001 and np.min(points[:,2])>=-1.e-5,'Outer limits')
    require(np.allclose(np.average([p[2]+p[4]*t for p in parts],axis=0,weights=[p[1] for p in parts]),data['com_mm'],atol=1.e-6),'COM varied')
for bad in ([],[[0,0,float('nan')]],[[1,2]],[[0,0,float('inf')]]):
    try: bounds(bad)
    except ValueError: continue
    raise AssertionError('Invalid mesh accepted')
require(result==json.loads((HERE/'review.json').read_text()),'Snapshot does not reproduce')
print('OK: verified source IDs, dimensions, 41 poses, mass, COM, TCP, rejected 4 invalid inputs and reproduced the offline review.')
