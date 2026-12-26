"""Read the G1 performance pack from its folder or from the original ZIP without extracting it."""
from pathlib import Path
import argparse,hashlib,io,json,zipfile
import numpy as np
class Takes:
    def __init__(self,path):
        path=Path(path)
        self.zip=None
        if path.is_file():
            self.zip=zipfile.ZipFile(path)
            self.root=zipfile.Path(self.zip,'O01-G1-Eight/')
        else:self.root=path
        self.catalogue=self.read('index.json')
        self.takes={v['id']:v for v in self.catalogue['takes']}
    def read(self,name):
        return json.loads((self.root/name).read_bytes())
    def arrays(self,name,keys=()):
        with np.load(io.BytesIO((self.root/name).read_bytes()),allow_pickle=False)as f:
            return {k:f[k]for k in (keys or f.files)}
    def segment(self,name,replay=False):
        entry=self.takes[name]
        if replay and len(entry['clips'])<2:raise ValueError('No separate replay for '+name)
        clip=entry['clips'][int(replay)]
        z=self.arrays('motion/'+entry['source']+'.npz',['time','qpos','net']+(['actor']if entry['opponent']else []))
        view=self.arrays('views/'+clip['key']+'.npz')
        idx=view['ticks'];t=z['time'][idx]-z['time'][idx[0]]
        out={k:w[idx]for k,w in z.items()if k!='time'}
        out.update(camera=view['camera'],time=t,video_ticks=np.arange(0,len(idx)-1,int(view['step'])))
        out['joint_position_rad']=out['qpos'][:,7:78]
        return out
    def check(self):
        files=0
        for line in (self.root/'SHA256SUMS').read_text(encoding='utf8').splitlines():
            digest,file=line.split('  ',1)
            assert hashlib.sha256((self.root/file).read_bytes()).hexdigest()==digest,file
            files+=1
        print('SHA-256 OK',files,'files')
        dyn=self.arrays('control/shot.npz')
        assert len(dyn['target_rad'])==1180 and dyn['joint_names'].tolist()==self.catalogue['joint_names']
        assert dyn['joint_position_rad'].shape==(1181,71)
        u=np.repeat(dyn['target_rad'],8,axis=0)
        pd=(u-dyn['native_angle_rad'])*dyn['kp']-dyn['native_speed_rad_s']*dyn['kd']
        err=float(abs(np.clip(pd,*dyn['limits_Nm'].T)-dyn['applied_Nm']).max())
        assert err<1.e-8
        print('Verified native PD torques',dyn['applied_Nm'].shape,'max error',err,'Nm')
        total=0
        for key,v in self.takes.items():
            count=0
            for i,seg in enumerate(v['clips']):
                data=self.segment(key,i!=0)
                assert all(np.isfinite(a).all()for a in data.values())
                q=data['qpos'];rate=seg['speed'];ticks=data['video_ticks']
                assert q.shape==(round(seg['frames']*rate*10)+1,157)
                assert data['net'].shape==(len(q),36,3) and data['camera'].shape==(len(q),7)
                assert np.max(abs(np.diff(data['time'])-.002))<1.e-9
                assert len(ticks)==seg['frames'] and np.allclose(data['time'][ticks],rate*np.arange(len(ticks))/50)
                if 'actor'in data:assert data['actor'].shape==(len(q),52,7)
                if 'control_start' in seg:
                    cut=seg['control_start']
                    assert np.array_equal(q[cut:,7:78],dyn['joint_position_rad'][:len(q)-cut])
                count+=seg['frames']
            print('%-10s'%key,'%3d'%count,'frames',format(count/50,'.2f')+' s')
            total+=count
        assert total==2275 and len(self.takes)==8
        print('OK',total,'frames / 45.50 s')
    def report(self,name,t,replay,joint):
        entry=self.takes[name];clip=entry['clips'][int(replay)]
        view=self.segment(name,replay)
        a=int(round(t*500))
        if not 0<=a<len(view['qpos']):raise ValueError('Time is outside the physical segment')
        q=view['qpos'][a];names=self.catalogue['joint_names']
        result=dict(take=name,source_time_s=a/500,video_time_s=a/(500*clip['speed'])+(entry['time']if replay else 0),
          base_xyz_m=q[:3].tolist(),basketball_xyz_m=q[150:153].tolist(),angles='sampled joint positions')
        if joint:
            index=names.index(joint)
            result.update(joint=joint,position_rad=float(q[index+7]))
            if 'control_start'in clip:
                dyn=self.arrays('control/shot.npz')
                tick=a-clip['control_start']
                if 0<=tick<len(dyn['target_rad']):
                    assert dyn['joint_position_rad'][tick,index]==q[index+7]
                    result.update(source_harness_task='O01.olympics.chain',source_harness_tick=3470+tick,
                      target_rad=float(dyn['target_rad'][tick,index]),native_torque_Nm=float(dyn['applied_Nm'][tick*8,index]))
        else:result['joint_position_rad']=dict(zip(names,q[7:78].tolist()))
        return result
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pack',type=Path,default=Path(__file__).resolve().parent)
    p.add_argument('--verify',action='store_true')
    p.add_argument('--take');p.add_argument('--detail',action='store_true')
    p.add_argument('--time',type=float,default=0.,help='Physical seconds from start of the selected take or replay range')
    p.add_argument('--joint')
    args=p.parse_args()
    data=Takes(args.pack)
    if args.verify:data.check()
    if args.take:print(json.dumps(data.report(args.take,args.time,args.detail,args.joint),indent=2,ensure_ascii=False))
    if not(args.verify or args.take):print('\n'.join(key+'  '+v['title'] for key,v in data.takes.items()))
