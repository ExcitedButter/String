"""Render imported surface trajectories in MuJoCo without advancing dynamics."""
import argparse
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import sys

_agent = Path(__file__).resolve().parents[3] / "String_Agent"
if (_agent / "harness/io.py").is_file():
    sys.path.insert(0, str(_agent))
from harness.io import read_json, verify_record


def numbers(value):
    return ' '.join(format(float(x),'.9g') for x in np.asarray(value).ravel())


class OfflineReplay:
    def __init__(self,manifest_path):
        import mujoco
        self.manifest=read_json(manifest_path)
        if (self.manifest.get('schema_version')!=1 or self.manifest.get('robot_feedback') is not False or
                self.manifest.get('dynamics_enabled_in_replay') is not False):
            raise ValueError('Expected an explicitly non-dynamic offline replay bundle')
        self.arrays={}
        for name,record in self.manifest['arrays'].items():
            verify_record(record)
            self.arrays[name]=np.load(record['path'],mmap_mode='r',allow_pickle=False)
        vertices=self.arrays['vertices']; faces=self.arrays['faces']; times=self.arrays['times']; tags=self.arrays['face_body']
        if (vertices.ndim!=3 or vertices.shape[2]!=3 or len(vertices)!=len(times) or
                faces.ndim!=2 or faces.shape[1]!=3 or len(faces)!=len(tags) or
                not np.issubdtype(faces.dtype,np.integer) or not np.issubdtype(tags.dtype,np.integer) or
                faces.size==0 or faces.min()<0 or faces.max()>=vertices.shape[1] or
                tags.min()<0 or tags.max()>=len(self.manifest['bodies']) or
                not np.isfinite(times).all() or np.any(np.diff(times)<=0)):
            raise ValueError('Invalid replay shapes, indices or time axis')
        root=ET.Element('mujoco',model='offline_surface_replay')
        option=ET.SubElement(root,'option',gravity='0 0 0')
        ET.SubElement(option,'flag',contact='disable')
        first=np.asarray(vertices[0],dtype=float)
        center=(first.min(axis=0)+first.max(axis=0))/2
        extent=max(float(np.linalg.norm(first.max(axis=0)-first.min(axis=0))),.1)
        ET.SubElement(root,'statistic',center=numbers(center),extent=str(extent))
        asset=ET.SubElement(root,'asset'); world=ET.SubElement(root,'worldbody')
        ET.SubElement(world,'body',name='replay_anchor')
        ET.SubElement(world,'light',pos=numbers(center+[0,0,extent]),dir='0 0 -1')
        for plane in self.manifest.get('planes',[]):
            ET.SubElement(world,'geom',type='plane',pos=numbers(plane['point']),zaxis=numbers(plane['normal']),
                size=numbers([extent,extent,.01]),rgba='.65 .65 .65 1',contype='0',conaffinity='0')
        for sphere in self.manifest.get('spheres',[]):
            ET.SubElement(world,'geom',type='sphere',pos=numbers(sphere['center']),
                size=str(sphere['radius']),rgba='.65 .65 .65 .2',contype='0',conaffinity='0')
        self.surfaces=[]
        for i,body in enumerate(self.manifest['bodies']):
            global_faces=faces[tags==i]
            if not len(global_faces): continue
            ids=np.unique(global_faces)
            local_faces=np.searchsorted(ids,global_faces)
            role=self.manifest['roles'][body['name']]
            color=role.get('rgba',[.85,.12,.1,1] if body['kind']=='deformable' else [.2,.4,.85,1])
            if len(color)!=4 or not np.isfinite(color).all(): raise ValueError('Invalid replay color')
            skin=ET.SubElement(asset,'skin',name='surface_'+str(i),vertex=numbers(first[ids]),
                face=' '.join(str(int(x)) for x in local_faces.ravel()),rgba=numbers(color))
            ET.SubElement(skin,'bone',body='replay_anchor',bindpos='0 0 0',bindquat='1 0 0 0',
                vertid=' '.join(str(k) for k in range(len(ids))),vertweight=' '.join(['1']*len(ids)))
            self.surfaces.append((ids,local_faces))
        self.model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
        self.data=mujoco.MjData(self.model)
        mujoco.mj_forward(self.model,self.data)
        if self.model.nq or self.model.nv or self.model.nflex:
            raise ValueError('Replay must have no object or robot dynamic degrees of freedom')
        self.center,self.extent=center,extent

    def update_scene(self,scene,index):
        """Call after mjv_updateScene/Renderer.update_scene, before drawing."""
        if not 0<=index<len(self.arrays['times']): raise IndexError(index)
        value=np.asarray(self.arrays['vertices'][index],dtype=float)
        if not np.isfinite(value).all(): raise ValueError('Nonfinite replay frame')
        positions=scene.skinvert.reshape(-1,3); normals=scene.skinnormal.reshape(-1,3)
        for skin,(ids,faces) in enumerate(self.surfaces):
            current=value[ids]
            cross=np.cross(current[faces[:,1]]-current[faces[:,0]],current[faces[:,2]]-current[faces[:,0]])
            smooth=np.zeros_like(current)
            for slot in range(3): np.add.at(smooth,faces[:,slot],cross)
            length=np.linalg.norm(smooth,axis=1)
            smooth/=np.maximum(length[:,None],1e-15)
            start=int(self.model.skin_vertadr[skin]); stop=start+len(ids)
            positions[start:stop]=current; normals[start:stop]=smooth

    def render_video(self,output,*,fps=25,width=480,height=360,cameras=None):
        import mujoco
        output=Path(output).resolve()
        source_root=Path(__file__).resolve().parents[3]
        if source_root==output or source_root in output.parents: raise ValueError('Write replay outside the harness')
        if output.exists(): raise ValueError('Use a new replay output path')
        if not np.isfinite(fps) or fps<=0 or min(width,height)<=0 or width%2 or height%2:
            raise ValueError('Positive finite FPS and positive even image dimensions required')
        camera_kind='presentation_views' if cameras is None else 'explicit_presentation_views'
        cameras=cameras or [dict(azimuth=90,elevation=-20),dict(azimuth=0,elevation=-20),dict(azimuth=90,elevation=-90)]
        output.parent.mkdir(parents=True,exist_ok=True)
        times=self.arrays['times']; sample=np.arange(times[0],times[-1]+.5/fps,1/fps)
        indices=np.searchsorted(times,sample,side='right')-1
        indices=np.clip(indices,0,len(times)-1)
        error_path=output.with_suffix('.ffmpeg.txt')
        process=None
        with error_path.open('wb') as err:
            try:
                process=subprocess.Popen(['ffmpeg','-nostdin','-v','error','-f','rawvideo','-pix_fmt','rgb24',
                    '-s',str(width*len(cameras))+'x'+str(height),'-r',str(fps),'-i','-',
                    '-c:v','libx264','-pix_fmt','yuv420p',str(output)],stdin=subprocess.PIPE,stderr=err)
                with mujoco.Renderer(self.model,height=height,width=width) as renderer:
                    for index in indices:
                        panels=[]
                        for settings in cameras:
                            camera=mujoco.MjvCamera(); camera.lookat[:]=settings.get('lookat',self.center)
                            camera.distance=settings.get('distance',self.extent*1.4)
                            camera.azimuth=settings['azimuth']; camera.elevation=settings['elevation']
                            renderer.update_scene(self.data,camera=camera)
                            self.update_scene(renderer.scene,int(index))
                            panels.append(renderer.render())
                        process.stdin.write(np.concatenate(panels,axis=1).tobytes())
                process.stdin.close()
                if process.wait(timeout=60)!=0: raise RuntimeError('Replay encoding failed; see '+str(error_path))
            finally:
                if process is not None and process.poll() is None: process.kill(); process.wait()
        return {'path':str(output),'frames':len(indices),'fps':fps,'dynamics_enabled':False,
                'cameras':camera_kind}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest'); parser.add_argument('output')
    parser.add_argument('--fps',type=float,default=25); parser.add_argument('--cameras')
    args=parser.parse_args()
    replay=OfflineReplay(args.manifest)
    result=replay.render_video(args.output,fps=args.fps,cameras=read_json(args.cameras) if args.cameras else None)
    print(result)


if __name__=='__main__': main()
