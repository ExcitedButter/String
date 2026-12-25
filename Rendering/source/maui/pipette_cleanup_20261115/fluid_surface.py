"""Deterministic render-only surface of saved MPM parcels, not new dynamics."""
from pathlib import Path
import hashlib,json,time,os,math
import numpy as np,h5py
from scipy.ndimage import gaussian_filter
from skimage.measure import marching_cubes

def _surface(x,vol,pitch):
    total=float(vol.astype(np.float64).sum())
    lo=np.floor(x.min(0)/pitch)*pitch-4*pitch;hi=np.ceil(x.max(0)/pitch)*pitch+4*pitch;dims=np.rint((hi-lo)/pitch).astype(int)+1
    if int(np.prod(dims))>=40000000:
        pitch=math.ceil(pitch*(int(np.prod(dims))/36000000)**(1/3)/.00025)*.00025
        lo=np.floor(x.min(0)/pitch)*pitch-4*pitch;hi=np.ceil(x.max(0)/pitch)*pitch+4*pitch;dims=np.rint((hi-lo)/pitch).astype(int)+1
    assert int(np.prod(dims))<50000000,dims
    grid=np.zeros(tuple(dims),np.float32)
    # Cloud-in-cell splatting preserves the sum of parcel reference volumes.
    c=(x.astype(np.float64)-lo)/pitch;base=np.floor(c).astype(np.int32);f=c-base
    for dx in [0,1]:
        for dy in [0,1]:
            for dz in [0,1]:
                q=base+[dx,dy,dz];weight=vol*(f[:,0]if dx else 1-f[:,0])*(f[:,1]if dy else 1-f[:,1])*(f[:,2]if dz else 1-f[:,2])/pitch**3
                np.add.at(grid,(q[:,0],q[:,1],q[:,2]),weight.astype(np.float32))
    field=gaussian_filter(grid,.7,mode='constant');density_volume=float(field.astype(np.float64).sum()*pitch**3);assert abs(density_volume-total)<max(1e-11,total*2e-5)
    positive=field[field>max(float(field.max())*1e-8,np.finfo(np.float32).tiny)];occupied=max(1,min(len(positive)-1,int(total/pitch**3)));iso=float(np.partition(positive,len(positive)-occupied)[len(positive)-occupied]);low=float(field.max())*1e-8;high=float(field.max())*.999;best=None
    # Match displayed enclosed volume without moving or inventing parcels.
    # This is a spatial surface representation, not a fluid solver step.
    for iteration in range(6):
        vertices,faces,_,_=marching_cubes(field,level=max(low,min(high,iso)),spacing=(pitch,)*3,allow_degenerate=False);tri=vertices.astype(np.float64)[faces];mv=abs(float(np.einsum('ij,ij->i',tri[:,0],np.cross(tri[:,1],tri[:,2])).sum()/6));error=abs(mv-total)/total
        if best is None or error<best[0]:best=(error,vertices,faces,mv,iso)
        if error<.015:break
        if mv>total:low=max(low,iso)
        else:high=min(high,iso)
        iso=(low+high)/2
    error,vertices,faces,mv,iso=best;vertices=vertices+lo
    return vertices,faces,mv,density_volume,iso,pitch

def _components(x,pitch):
    # Gaussian support is four1mm voxels. Separate8mm occupied bins only when
    # their density supports cannot interact; every parcel remains represented.
    keys,inv=np.unique(np.floor(x/(8*pitch)).astype(np.int64),axis=0,return_inverse=True)
    parent=np.arange(len(keys));lookup={tuple(k):i for i,k in enumerate(keys)}
    def find(i):
        while parent[i]!=i:parent[i]=parent[parent[i]];i=int(parent[i])
        return i
    for i,k in enumerate(keys):
        for dx in [-1,0,1]:
            for dy in [-1,0,1]:
                for dz in [-1,0,1]:
                    j=lookup.get(tuple(k+[dx,dy,dz]))
                    if j is not None and j<i:
                        a,b=find(i),find(j)
                        if a!=b:parent[a]=b
    roots=np.array([find(i)for i in range(len(keys))]);labels=roots[inv]
    return [np.flatnonzero(labels==r)for r in np.unique(labels)]

class SavedWater:
    def __init__(self,root):
        self.root=Path(root);self.info=json.loads((self.root/'scene/scene.json').read_text());self.z=np.load(self.root/'scene/scene.npz');self.h=h5py.File(Path(self.info['source_run'])/'fluid_frames.h5','r');self.cache=self.root/'water-surfaces';self.cache.mkdir(exist_ok=True)
        self.recipe=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    def frame(self,fi):
        p=self.cache/f'frame-{fi:04d}.npz';meta=p.with_suffix('.json')
        if p.exists()and meta.exists():
            j=json.loads(meta.read_text());assert j['recipe_sha256']==self.recipe and j['source_fluid_sha256']==self.info['source_files']['fluid_frames.h5']['sha256'];z=np.load(p);return z['vertices'],z['faces'],j
        start=time.time();t,offset,count=self.h['frames'][fi];offset,count=int(offset),int(count);x=self.h['positions'][offset:offset+count];vol=self.h['volumes'][offset:offset+count]
        assert abs(t-self.z['time_s'][fi])<1e-7 and np.all(np.isfinite(x))and np.all(vol>0)
        shax=hashlib.sha256(x.tobytes()).hexdigest();shav=hashlib.sha256(vol.tobytes()).hexdigest();total=float(vol.astype(np.float64).sum());pitch=.001
        dims=np.ceil((x.max(0)-x.min(0))/pitch).astype(np.int64)+10
        ids=[np.arange(len(x))]if int(np.prod(dims))<40000000 else _components(x,pitch)
        vertices=[];faces=[];offset=0;mv=0.;density_volume=0.;components=[]
        for group in ids:
            v,f,volume,integral,iso,used_pitch=_surface(x[group],vol[group],pitch)
            vertices.append(v);faces.append(f+offset);offset+=len(v);mv+=volume;density_volume+=integral
            components.append(dict(particles=len(group),voxel_pitch_m=used_pitch,isovalue=float(iso),reference_volume_m3=float(vol[group].astype(np.float64).sum())))
        vertices=np.vstack(vertices);faces=np.vstack(faces);error=abs(mv-total)/total
        assert sum(c['particles']for c in components)==count
        U=self.z['world_to_table'];vertices=(vertices@U[:3,:3].T+U[:3,3]).astype(np.float32);faces=faces.astype(np.int32)
        tmp=p.with_suffix('.partial.npz');np.savez_compressed(tmp,vertices=vertices,faces=faces);tmp.replace(p)
        j=dict(frame=int(fi),time_s=float(t),source_fluid_sha256=self.info['source_files']['fluid_frames.h5']['sha256'],source_positions_sha256=shax,source_reference_volumes_sha256=shav,particle_count=count,source_reference_volume_m3=total,density_integral_m3=density_volume,display_mesh_volume_m3=mv,display_volume_relative_error=error,voxel_pitch_m=pitch,gaussian_sigma_voxels=.7,components=components,all_solver_parcels_represented=True,isovalue=None,vertices=len(vertices),faces=len(faces),recipe_sha256=self.recipe,source_particle_positions_modified=False,physics_steps=0,elapsed_s=time.time()-start)
        meta.write_text(json.dumps(j,indent=2));return vertices,faces,j

if __name__=='__main__':
    import sys
    water=SavedWater(sys.argv[1])
    for fi in map(int,sys.argv[2].split(',')):
        _,_,report=water.frame(fi);print(json.dumps(report),flush=True)
