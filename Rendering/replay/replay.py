"""Deterministic visual replay: read cached surfaces, never advance dynamics."""
from pathlib import Path
import json,os,ctypes,hashlib
import numpy as np

def load_json(p):return json.loads(Path(p).read_text())
class Replay:
    def __init__(self,folder):
        import mujoco
        self.mj=mujoco;self.root=Path(folder).resolve()
        if (self.root/'replay/manifest.json').exists():self.root=self.root/'replay'
        self.manifest=load_json(self.root/'manifest.json');self.frames=load_json(self.root/self.manifest['frame_index']);self.model=mujoco.MjModel.from_xml_path(str(self.root/self.manifest['model']));self.data=mujoco.MjData(self.model);mujoco.mj_forward(self.model,self.data)
        assert self.model.nq==self.model.nv==self.model.nflex==0
        self.objects=self.manifest['objects'];self.poses={o['id']:np.load(self.root/o['pose_file'],mmap_mode='r')for o in self.objects};self.cached={};self.last_uploaded={};self.index=0;self.skins={o['id']:mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_SKIN,o['skin_name'])for o in self.objects}
    def array(self,path):
        if path not in self.cached:
            if len(self.cached)>300:self.cached.clear()
            z=np.load(self.root/path);self.cached[path]={k:z[k]for k in z.files}
        return self.cached[path]
    def update(self,scene,index,context):
        from OpenGL import GL
        self.index=index;frame=self.frames[index];available=frame['objects'];mins=[];maxs=[]; verts=scene.skinvert.reshape(-1,3); normals=scene.skinnormal.reshape(-1,3)
        for ob in self.objects:
            sid=self.skins[ob['id']];base=int(self.model.skin_vertadr[sid]);n=int(self.model.skin_vertnum[sid]);key=ob['capture_key']
            if key not in available:
                verts[base:base+n]=0;continue
            row=available[key];z=self.array(row['file']);v=z['v'];f=z['f'];T=self.poses[ob['id']][index];world=v@T[:3,:3].T+T[:3,3];normal_matrix=np.linalg.inv(T[:3,:3]);norm=z['n']@normal_matrix;norm/=np.maximum(np.linalg.norm(norm,axis=1,keepdims=True),1e-12)
            verts[base:base+len(v)]=world;verts[base+len(v):base+n]=world[0];normals[base:base+len(v)]=norm;normals[base+len(v):base+n]=0
            if ob['dynamic']:mins.append(world.min(0));maxs.append(world.max(0))
            # Variable-topology surfaces use their exact face indices; only
            # unused capacity is padded with zero-area triangles.
            if self.last_uploaded.get(sid)!=row['file']:
                padded=np.zeros((2*ob['max_faces'],3),np.uint32);padded[:len(f)]=f;padded[len(f):2*len(f)]=f[:,::-1]
                GL.glBindBuffer(GL.GL_ELEMENT_ARRAY_BUFFER,int(context.skinfaceVBO[sid]));GL.glBufferData(GL.GL_ELEMENT_ARRAY_BUFFER,padded.nbytes,padded,GL.GL_DYNAMIC_DRAW);GL.glBindBuffer(GL.GL_ELEMENT_ARRAY_BUFFER,0);self.last_uploaded[sid]=row['file']
            scene.skinfacenum[sid]=2*len(f)
        return (np.min(mins,0),np.max(maxs,0)) if mins else (np.array([-.25,0,0]),np.array([.25,.6,.4]))
    def camera(self,scene,index,kind,width,height,azimuth=12,elevation=0,distance=1.0):
        T=np.array(self.frames[index]['camera_to_world'] if kind=='original' else self.frames[0]['camera_to_world'])
        if kind=='custom':
            angle=np.deg2rad(azimuth);R=np.array([[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1]])
            forward=-T[:3,2];target=T[:3,3]+forward*(-T[2,3]/forward[2]) if abs(forward[2])>.01 else T[:3,3]+forward*.7
            T[:3,3]=target+R@(T[:3,3]-target)*distance;T[:3,:3]=R@T[:3,:3]
            if elevation:
                axis=T[:3,0];x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]]);a=np.deg2rad(elevation);Q=np.eye(3)+np.sin(a)*K+(1-np.cos(a))*(K@K);T[:3,:3]=Q@T[:3,:3]
        pos=T[:3,3];forward=-T[:3,2];up=T[:3,1]
        fr=self.frames[index] if kind=='original' else self.frames[0];rw,rh=fr.get('resolution',[640,360]);shift=fr.get('camera_shift',[0,0]);pa=fr.get('pixel_aspect',[1,1]);sensor=fr.get('camera_sensor_mm',36)
        fx=fr['camera_lens_mm']*rw/sensor;fy=fx*pa[0]/pa[1];cx=rw/2-shift[0]*rw;cy=rh/2+shift[1]*rw*fy/fx
        fx*=width/rw;fy*=height/rh;cx*=width/rw;cy*=height/rh;near=.002
        for c in scene.camera:
            c.pos[:]=pos;c.forward[:]=forward;c.up[:]=up;c.frustum_near=near;c.frustum_far=50;c.frustum_bottom=-(height-cy)*near/fy;c.frustum_top=cy*near/fy;c.frustum_center=(width/2-cx)*near/fx;c.frustum_width=width*near/fx;c.orthographic=0
    def render(self,output,camera='original',width=640,height=360,indices=None,azimuth=12,elevation=0,distance=1.0):
        import imageio_ffmpeg
        output=Path(output);output.parent.mkdir(parents=True,exist_ok=True);ids=list(range(len(self.frames)))if indices is None else list(indices)
        # Disable multisample readback: some EGL drivers silently leave the
        # destination untouched when resolving skinned offscreen scenes.
        self.model.vis.quality.offsamples=0
        viewer=self.mj.Renderer(self.model,height,width);cam=self.mj.MjvCamera();cam.azimuth=35;cam.elevation=-35;cam.distance=1.5;cam.lookat[:]=[0,.3,.1]
        writer=imageio_ffmpeg.write_frames(str(output),(width,height),fps=30,codec='libx264',macro_block_size=1,output_params=['-crf','20','-pix_fmt','yuv420p']);writer.send(None)
        stats=[]
        try:
            for i in ids:
                viewer._gl_context.make_current()
                viewer.update_scene(self.data,camera=cam);lo,hi=self.update(viewer.scene,i,viewer._mjr_context)
                self.camera(viewer.scene,i,camera,width,height,azimuth,elevation,distance)
                frame=np.full((height,width,3),123,np.uint8)
                for attempt in range(3):
                    viewer.render(out=frame)
                    if not np.all(frame==123) and frame.std()>.5:break
                else:raise RuntimeError(f'Offscreen readback failed at frame {i}')
                writer.send(frame);stats.append(dict(index=i,mean=float(frame.mean()),std=float(frame.std()),nonzero_fraction=float(np.mean(frame>0))))
        finally:writer.close();viewer.close()
        receipt=dict(case=self.manifest['case'],frames=len(ids),fps=30,dynamics_steps=0,camera=camera,output=str(output),renderer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),frame_stats=stats);output.with_suffix('.render.json').write_text(json.dumps(receipt));return {k:v for k,v in receipt.items()if k!='frame_stats'}
if __name__=='__main__':
    import argparse
    home=Path(__file__).resolve().parent;default_root=home.parents[1]/'tasks'
    p=argparse.ArgumentParser();p.add_argument('case');p.add_argument('--root',default=str(default_root));p.add_argument('--output',required=True);p.add_argument('--camera',choices=['original','custom'],default='original');p.add_argument('--width',type=int,default=640);p.add_argument('--height',type=int,default=360);p.add_argument('--frames');p.add_argument('--azimuth',type=float,default=12);p.add_argument('--elevation',type=float,default=0);p.add_argument('--distance',type=float,default=1.0);a=p.parse_args();ids=list(map(int,a.frames.split(',')))if a.frames else None
    print(json.dumps(Replay(Path(a.root)/('B13' if a.case=='pipette' and (Path(a.root)/'B13').is_dir() else a.case)).render(a.output,camera=a.camera,width=a.width,height=a.height,indices=ids,azimuth=a.azimuth,elevation=a.elevation,distance=a.distance),indent=2))
