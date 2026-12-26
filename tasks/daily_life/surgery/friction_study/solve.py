"""Matched release of a dry test fixture. No frame of cable motion is prescribed."""
from pathlib import Path
import json,os,sys,time,argparse,hashlib,math
import numpy as np
from prepare import sha,field

CASES={'both':(.69,.244),'cord':(.69,0.),'insert':(0.,.244),'neither':(0.,0.),
       'half_cord':(.345,.244),'half_insert':(.69,.122),'half':(.345,.122),
       'cord_mid_only':(.345,0.),'insert_mid_only':(0.,.122)}

def init(root,build,checkpoint=None):
    settings=json.loads((root/'fixture.json').read_text())
    assert sha(root/'exterior.npz')==settings['exterior_sha256']
    assert sha(root/'input.npz')==settings['input_sha256']
    sys.path[:0]=[str(build),str(Path(__file__).parent.parent)]
    os.environ['P12']=str(root)
    os.environ.setdefault('X',str(root))
    from filament_contact import __file__ as lib
    import bench
    info=json.loads((build/'build.json').read_text())
    assert sha(Path(lib))==info['binary'] and sha(Path(bench.__file__))==settings['bench_sha256']
    assert sha(Path(os.environ['SX'])/'string_spec.py')==info['original']['string_spec.py']
    with np.load(root/'input.npz') as z:
        a={k:z[k]for k in z.files}
    assert field(a['p'])==settings['drive_sha256'] and a['p'].shape==(132,3,13)
    params=settings['settings']
    b=bench.Bench(60,params['iterations'],True,True,spool=settings['spool'],material=settings['material'])
    s=b.s
    # A continuation restores the full velocity and friction history too.
    # The default remains the exact F15283 fixture checkpoint.
    restart,points=(a['restart'],a['q0']) if checkpoint is None else checkpoint
    s.restart(restart);s.material(a['materials'])
    for i,m in enumerate(settings['guides'].values()):
        assert m['finger']=='tongue_'+'LRH'[i//2]+str(i%2)
        assert s.moving_surface(i//2,1 if i%2==0 else -1,a['v'+str(i)],a['t_'+str(i)],[m['inputs']])==i
    for k,v in params.items():
        if getattr(s,k)!=v:setattr(s,k,v)
        assert getattr(s,k)==v
    assert s.strand_mu==.69 and s.pad_mu==.244
    assert s.refine==s.refine_floor==3 and s.iterations==24 and s.dt==1/1440
    np.testing.assert_array_equal(s.save(),restart)
    np.testing.assert_array_equal(s.positions(),points)
    g=b.mesh['grid']
    return s,a,g[:,6:8,0,2]+bench.NR,b.mesh,settings,info

def span(q,ids):
    return (q[...,ids[1],0]-q[...,ids[0],0]).mean(axis=-1)

def solve(root,build,dest,name,depth,count):
    tic=time.monotonic()
    s,a,edges,mesh,settings,info=init(root,build)
    ref=json.loads((root/'reference.json').read_text())
    dest.mkdir(parents=True,exist_ok=True)
    suffix=name+(''if depth==3 else '_d'+str(depth))
    final=dest/(suffix+'.npz')
    if final.exists():raise FileExistsError(final)
    print('Case',name,CASES[name],'after 240 nominal samples, command count',count,flush=True)
    # A commanded withdrawal is not evidence of physical separation.
    # Trace individual support points for additional resolution checks.
    s.trace_jaws=depth!=3
    jaw_rows=[]
    start_tick=s.ticks
    fields={k:[]for k in ('q','rigid','diag','tensions','loads','guide','span','line93','line138','pairs')}
    checked=[];maxerrors=[0.,0.,0.];equality=[]
    for i,command in enumerate(a['p'][:count]):
        if i==4:
            common=field(s.save())
            s.strand_mu,s.pad_mu=CASES[name]
            s.refine=depth;s.refine_floor=depth
            assert common==field(s.save())
        raw,q,p,t=s.sample_advance(command,60)
        assert q.shape==(60,988,3)and np.isfinite(raw).all() and np.isfinite(q).all()
        if s.trace_jaws:
            jaw=s.jaw_samples()
            assert jaw.shape[1]==16 and np.isfinite(jaw).all()
            jaw[:,0]+=i*60
            jaw_rows.append(jaw)
        pairs=s.pair_samples()
        assert pairs.shape[1]==19 and np.isfinite(pairs).all()
        vectors=[np.linalg.norm(pairs[:,13:16],axis=-1),np.linalg.norm(pairs[:,16:19],axis=-1)]
        maxerrors[0]=max(maxerrors[0],float(np.max(abs(vectors[0]-pairs[:,4]),initial=0)))
        maxerrors[1]=max(maxerrors[1],float(np.max(abs(vectors[1]-pairs[:,5]),initial=0)))
        assert max(maxerrors[:2])<1.e-8
        # Reproduce the two independent built-in normal-load sums for each
        # nominal sample. Include the arc in the insert group, if present.
        for kind,mu in [(1,s.pad_mu),(2,s.strand_mu)]:
            rows=pairs[pairs[:,1]==kind]
            assert (rows[:,6]==mu).all()
            normal=np.bincount(rows[:,0].astype(int),weights=rows[:,4],minlength=60)
            maxerrors[2]=max(maxerrors[2],float(np.max(abs(raw[:,-6+kind]-normal))))
            assert maxerrors[2]<1.e-9
            if mu==0:assert rows[:,5].max(initial=0)<1.e-9
        pairs[:,0]+=60*i
        record=dict(q=q[-1],rigid=s.rigid(),diag=raw[:,-16:].astype('f4'),
                    loads=raw[:,:-16].reshape(60,3,3,14).astype('f4'),tensions=t[-1].astype('f4'),
                    guide=s.surface_reactions().copy(),span=span(q,edges),line93=q[:,93],line138=q[:,138],pairs=pairs)
        assert np.max(abs(command-p[-1]))<1.e-9 and record['diag'][:,2].min()>0
        np.testing.assert_array_equal(record['q'],s.positions())
        for key,value in record.items():fields[key].append(value)
        if i>=60 and (i in (60,71,83,95,107,119,131)):
            v=record['loads'][:,:,:,:3].max(axis=0)
            print("Residual at frame",i+1,"max normal",v[:,:,:2].max(),"paired",v[:,:,2].max(),
                 "active",np.argwhere(v[:,:,:2].max(axis=2)>1.e-7).tolist(),
                 "guide",record['guide'][:,0].max(),flush=True)
        if i<4 or (name=='both' and depth==3):
            for key,hashes in ref['frames'].items():
                if hashes[i]!=field(record[key]):raise ValueError(('reference mismatch',i,key,record[key].dtype))
            checked.append(i)
        if i%12==11 or i in [0,3,4,7,27,59,count-1]:
            print('F',i+1,'span %.6f mm'%record['span'][-1],'pairs',len(pairs),
                  'ticks',s.ticks-start_tick,'wall %.1f s'%(time.monotonic()-tic),flush=True)
    assert s.ticks-start_tick==60*(4*8+(count-4)*(2**depth))
    state=s.save()
    packed={k:(np.concatenate(v,axis=0)if k=='pairs'else np.stack(v))for k,v in fields.items()}
    packed.update(restart=state,p=a['p'][:count],edges=edges)
    if count==132 and name=='both'and depth==3:
        for k,h in ref['fields'].items():assert field(packed[k])==h,k
    if jaw_rows:packed['jaw_rows']=np.concatenate(jaw_rows,axis=0)
    if count>=61 and depth==3:
        assert packed['loads'][60:,:,:,:,:2].max()<1.e-7
        assert abs(packed['guide'][60:]).max()<1.e-7
    records=packed['pairs']
    assert len(checked)>3
    meta=dict(case=name,source_frame=settings['source_frame'],input_sha256=settings['input_sha256'],
              drive=field(packed['p']),build_sha256=info['binary'],nominal_steps=count*60,
              elapsed_solver_steps=s.ticks-start_tick,common_sha256=common,reference_frames_checked=len(checked),
              mu_cord=CASES[name][0],mu_insert=CASES[name][1],refine=depth,errors=maxerrors,
              arc_insert_observations=int(np.sum(records[:,2]<0)),min_volume=float(packed['diag'][:,:,2].min()),
              max_volume=float(packed['diag'][:,:,3].max()),peak_cone_excess_mN=float(np.max(records[:,5]-records[:,4]*records[:,6])),
              unloaded_width_mm=float(span(mesh['points'],edges-210)),initial_width_mm=float(span(a['q0'],edges)),
              end_width_mm=float(packed['span'][-1,-1]))
    tmp=dest/('.'+suffix+'-'+str(os.getpid())+'.npz')
    np.savez_compressed(tmp,**packed,meta=json.dumps(meta))
    with np.load(tmp) as store:
        for key,v in packed.items():np.testing.assert_array_equal(store[key],v)
    tmp.replace(final)
    print('FINISHED',suffix,sha(final),meta,flush=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for k in ['inputs','build','dest']:parser.add_argument(k,type=Path)
    parser.add_argument('name',choices=CASES)
    parser.add_argument('--depth',type=int,choices=[2,3,4,5,6],default=3)
    parser.add_argument('--count',type=int,default=132)
    a=parser.parse_args()
    assert 5<=a.count<=132
    solve(a.inputs.resolve(),a.build.resolve(),a.dest.resolve(),a.name,a.depth,a.count)
