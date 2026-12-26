"""Audit surgery branch states and derive display curves. One step is a recorded
nominal sample. No averaging over internal solver substeps is inferred."""
from pathlib import Path
import csv,io,json,hashlib
import numpy as np
from prepare import field,sha
from solve import CASES,span
N=132
HZ=1440
M=60
NOMINAL=N*M
SPLIT=4*M
CLEAR=60*M
CORNERS=('both','cord','insert','neither')
RUNS=('both','half_cord','insert','half_insert','half','insert_mid_only','cord','cord_mid_only','neither')
assert set(RUNS)==set(CASES)
COLUMNS=['gap_mm','normal_cord_mN','shear_cord_mN','normal_insert_mN','shear_insert_mN',
         'left_pair_mN','right_pair_mN','helper_pair_mN','any_jaw_face_max_mN']
# Mechanical support is an outcome, never inferred from a timed command.
EPS=1.e-7
def support(loads,guide,jaws=None):
    assert np.isfinite(loads).all() and np.isfinite(guide).all()
    samples=loads.reshape(-1,3,3,14)
    normals=samples[:,:,:,:2].max(axis=3)
    opposed=samples[:,:,:,2]
    assert np.min(normals)>=-1.e-7 and np.min(opposed)>=-1.e-7
    assert np.all(opposed<=np.min(samples[:,:,:,:2],axis=3)+EPS+1e-6*np.abs(opposed))
    # Verify sparse point logs independently against all nine aggregate channels.
    if jaws is not None:
        assert jaws.ndim==2 and jaws.shape[1]==16 and np.isfinite(jaws).all()
        assert ((jaws[:,0]>=0)&(jaws[:,0]<NOMINAL)).all() and np.all(np.diff(jaws[:,0])>=0)
        assert np.isin(jaws[:,1:3],[0,1,2]).all()
        labels=(jaws[:,0]*9+jaws[:,1]*3+jaws[:,2]).astype(int)
        for j in range(4):
            by_point=np.bincount(labels,weights=jaws[:,4+j],minlength=NOMINAL*9)
            np.testing.assert_array_equal(by_point.reshape(-1,3,3).astype('f4'),samples[:,:,:,j])
        assert np.all(jaws[jaws[:,6]>EPS,8]>0)
    window=normals[CLEAR:]
    peak=normals.max(axis=(1,2))
    paired=opposed.max(axis=(1,2))
    guide_peak=guide[60:,:,0]
    # Guides aggregate all accepted substeps per frame. Pad readings are at
    # nominal endpoints. They are intentionally reported as separate clocks.
    active=np.flatnonzero(peak>EPS)
    active_pair=np.flatnonzero(paired>EPS)
    active_guide=np.flatnonzero(guide[:, :,0].max(axis=1)>EPS)
    free=int((peak[CLEAR:]<=EPS).sum())
    clear=bool(free==NOMINAL-CLEAR and guide_peak.max()<=EPS)
    last=bool(peak[-1]<=EPS and guide_peak[-1].max()<=EPS)
    n=int((paired[CLEAR:]>EPS).sum())
    witnessed=[]
    for j,arm in enumerate('LRH'):
        for h,kind in enumerate(('cord','insert','arc')):
            events=np.flatnonzero(window[:,j,h]>EPS)
            if not events.size:continue
            detail=dict(arm=arm,kind=kind,first_step_end=int(CLEAR+1+events[0]),last_step_end=int(CLEAR+1+events[-1]),
                        samples=int(events.size),peak_face_mN=float(window[:,j,h].max()),end_face_mN=float(window[-1,j,h]),
                        peak_opposed_mN=float(opposed[CLEAR:,j,h].max()),end_opposed_mN=float(opposed[-1,j,h]))
            if jaws is not None:
                contacts=jaws[(jaws[:,0]>=CLEAR)&(jaws[:,1]==j)&(jaws[:,2]==h)&(jaws[:,4:6].max(axis=1)>EPS)]
                detail['material_ids']=np.unique(contacts[:,3]).astype(int).tolist()
                detail['last_points']=contacts[contacts[:,0]==NOMINAL-1,3:7].tolist()
            witnessed.append(detail)
    guides=[]
    for j in np.flatnonzero(guide_peak.max(axis=0)>EPS):
        v=guide_peak[:,j]
        active_frames=np.flatnonzero(v>EPS)
        guides.append(dict(arm='LRH'[j//2],surface=int(j),frames=int(active_frames.size),
                           first_frame=int(61+active_frames[0]),last_frame=int(61+active_frames[-1]),
                           peak_mN=float(v.max()),last_frame_peak_mN=float(v[-1])))
    status='clear' if clear else 'late_clear' if last else 'opposed' if paired[-1]>EPS else 'contact'
    return dict(
        late_support_status=status,fully_unloaded=clear,terminal_clear=last,criterion_mN=EPS,
        last_jaw_sample_end=int(active[-1]+1),last_paired_sample_end=int(active_pair[-1]+1),
        last_guide_frame=int(active_guide[-1]+1) if active_guide.size else 0,
        clear_samples=free,observation_samples=NOMINAL-CLEAR,
        clear_guide_frames=int((guide_peak.max(axis=1)<=EPS).sum()),
        peak_jaw_clear_mN=float(window.max()),peak_guides_clear_mN=float(guide_peak.max()),
        peak_paired_clear_mN=float(paired[CLEAR:].max()),terminal_face_mN=float(peak[-1]),
        terminal_paired_mN=float(paired[-1]),terminal_guide_frame_peak_mN=float(guide_peak[-1].max()),
        late_paired_samples=n,late_pad_contacts=witnessed,late_guide_contacts=guides)
def resolution_csv(reports):
    out=io.StringIO()
    headers=['run','case','refine','solver_hz_after_hold','mu_cord','mu_insert','late_support_status','fully_unloaded',
             'clear_samples','clear_guide_frames','last_jaw_sample_end','last_paired_sample_end','last_guide_frame',
             'peak_jaw_clear_mN','peak_paired_clear_mN','peak_guides_clear_mN','terminal_face_mN','terminal_paired_mN',
             'terminal_guide_frame_peak_mN','end_width_mm','unloaded_retained_fraction','last_second_range_mm']
    w=csv.DictWriter(out,fieldnames=headers,lineterminator='\n',extrasaction='ignore')
    w.writeheader()
    for key,r in sorted(reports.items(),key=lambda item:(RUNS.index(item[1]['case']),item[1]['refine'])):
        w.writerow(dict(r,run=key,solver_hz_after_hold=HZ*2**r['refine']))
    return out.getvalue().encode()

def stage(f):
    return 'origin' if f==0 else 'hold' if f<=4 else 'open' if f<=28 else 'withdraw' if f<=60 else 'clear'
def check_points(sites,q):
    err=0.
    for at,p in [(2,7),(3,10)]:
        rows=sites[sites[:,at]>=0]
        if not len(rows):continue
        x=rows[:,at];idx=x.astype(int).clip(0,208)
        assert x.min()>=0 and x.max()<=209
        step=rows[:,0].astype(int)//M
        prediction=q[step,idx]+(q[step,idx+1]-q[step,idx])*(x-idx)[:,None]
        err=max(err,float(np.max(abs(prediction-rows[:,p:p+3]))))
    assert err<1.e-9
    return err
def load(root):
    source=root/'input'
    settings=json.loads((source/'fixture.json').read_text())
    reference=json.loads((source/'reference.json').read_text())
    assert settings['material']['patch']>0 # Separate coefficient for opposing insert surfaces.
    assert sha(source/'input.npz')==settings['input_sha256']
    with np.load(source/'input.npz',allow_pickle=False)as z:
        initial={k:z[k]for k in ['p','p0','loads0','q0','t0']}
    assert field(initial['p'])==settings['drive_sha256']
    return settings,reference,initial
def audit(path,fixture,ref,initial):
    with np.load(path,allow_pickle=False)as z:
        meta=json.loads(str(z['meta']))
        key=meta['case'];depth=meta['refine'];coef=CASES[key]
        assert depth in [2,3,4,5,6] and path.stem==key+('' if depth==3 else '_d'+str(depth))
        assert meta['input_sha256']==fixture['input_sha256']
        assert tuple(meta['mu_'+c]for c in ['cord','insert'])==coef
        assert meta['nominal_steps']==NOMINAL
        assert meta['elapsed_solver_steps']==SPLIT*8+(NOMINAL-SPLIT)*2**depth
        assert max(meta['errors'])<1.e-8 and meta['peak_cone_excess_mN']<1.e-8
        assert meta['drive']==fixture['drive_sha256']==field(z['p'])
        assert meta['min_volume']>0
        q,pairs,loads,diag,guide,edges,tens=[z[k]for k in ['q','pairs','loads','diag','guide','edges','tensions']]
        assert q.shape==(N,988,3) and diag.shape==(N,M,16)
        assert loads.shape==(N,M,3,3,14) and guide.shape==(N,6,8)
        assert np.array_equal(edges,[[356,380],[692,716]])
        assert np.all(np.isfinite(q)) and np.isfinite(pairs).all() and np.isfinite(z['span']).all()
        assert np.array_equal(span(q,edges),z['span'][:,-1])
        assert span(initial['q0'],edges)==meta['initial_width_mm']
        evidence=support(loads,guide,z['jaw_rows'] if 'jaw_rows' in z.files else None)
        if depth==3:
            assert evidence['fully_unloaded'] and np.max(abs(guide[60:]))<EPS
        assert (np.diff(pairs[:,0])>=0).all() and pairs[:,0].min()==0 and pairs[:,0].max()<=NOMINAL-1
        assert np.isin(pairs[:,1],[1.,2.]).all() and (pairs[:,4]>0).all()
        assert int(np.sum(pairs[:,2]<0))==meta['arc_insert_observations']
        assert np.max(pairs[:,5]-pairs[:,4]*pairs[:,6])<1.e-8
        assert np.max(abs(np.linalg.norm(pairs[:,13:16],axis=1)-pairs[:,4]))<1.e-8
        assert np.max(abs(np.linalg.norm(pairs[:,16:19],axis=1)-pairs[:,5]))<1.e-8
        normal=loads[:,:,:,:,:2].max((2,3,4)).reshape(-1)
        assert float(normal[CLEAR:].max())==evidence["peak_jaw_clear_mN"]
        assert np.min(loads[:4,:,:,0,2])>0
        assert np.isfinite(tens).all()
        free=np.flatnonzero(normal>1.e-7)
        assert SPLIT<=free[-1] and int(free[-1]+1)==evidence['last_jaw_sample_end']
        assert meta['reference_frames_checked']==(N if key=='both' and depth==3 else 4)
        for field_id,series in ref['frames'].items():
            v=z[field_id]
            for i in range(4):assert field(v[i])==series[i]
            if depth==3 and key=='both':assert field(v)==ref['fields'][field_id]
        if depth==3 and key=='both':assert field(z['restart'])==ref['fields']['restart']
        tracks=[z['span'].reshape(-1)]
        for k,mu in [(2,coef[0]),(1,coef[1])]:
            rows=pairs[pairs[:,1]==k]
            ids=rows[:,0].astype(int)
            assert np.all(rows[:,6]==np.where(ids<SPLIT,CASES['both'][2-k],mu))
            if not mu:assert rows[ids>=SPLIT,5].max(initial=0.)<1.e-8
            tracks.extend([np.bincount(ids,weights=rows[:,i],minlength=NOMINAL)for i in [4,5]])
            np.testing.assert_array_equal(tracks[-2].astype('f4'),diag[:,:,10+k].ravel())
        tracks.extend([loads[:,:,j,0,2].reshape(-1)for j in range(3)])
        tracks.append(normal)
        samples=np.stack(tracks,axis=-1)
        assert samples.shape==(NOMINAL,len(COLUMNS)) and np.isfinite(samples).all()
        assert np.min(samples[:,0])>0 and np.min(samples[:,1:])>=-1.e-9
        seed=np.array([meta['initial_width_mm'],np.nan,np.nan,np.nan,np.nan,*initial['loads0'][:,0,2],initial['loads0'][:,:,:2].max()])
        values=np.concatenate((seed[None,:],samples),axis=0)
        assert meta['end_width_mm']==samples[-1,0]
        x=samples[:,0];rest=meta['unloaded_width_mm'];g0=seed[0]
        end=values[::M]
        exposed=pairs[pairs[:,0]%M==M-1].copy()
        precision=check_points(exposed,q)
        baselines=field(np.column_stack((samples[:SPLIT],)).astype('<f8'))
        probes=field(pairs[pairs[:,0]<SPLIT])
        assert end.shape==(N+1,len(COLUMNS))
        summary=dict(meta,**evidence,archive_sha256=sha(path),common_curves=baselines,common_contacts=probes,
             unloaded_retained_fraction=float((rest-x[-1])/(rest-g0)) if evidence['fully_unloaded'] else None,
             peak_width_mm=float(x.max()),peak_step_end=int(x.argmax()+1),width_at_retraction_mm=float(end[60,0]),
             last_second_range_mm=float(np.ptp(x[-HZ:])),
             last_second_start_to_end_mm=float(x[-1]-x[-HZ-1]),clear_mean_width_mm=float(x[CLEAR:].mean()),
             exposed_contact_count=len(exposed),endpoint_contact_count=len(pairs),marker_error_mm=precision,
             mean_clear_shear_cord_mN=float(samples[CLEAR:,2].mean()),mean_clear_shear_insert_mN=float(samples[CLEAR:,4].mean()),
             peak_clear_shear_cord_mN=float(samples[CLEAR:,2].max()),peak_clear_shear_insert_mN=float(samples[CLEAR:,4].max()),
             arc_tip_final_mm=q[-1,-1].tolist(),cord_tail_final_mm=q[-1,209].tolist())
        return summary,values,exposed,np.r_[initial['q0'][None],q]
def verify_common(reports):
    for key in ('input_sha256','drive','source_frame','common_sha256','common_curves','common_contacts','unloaded_width_mm','initial_width_mm'):
        assert len(set(v[key]for v in reports.values()))==1,key
    for v in reports.values():
        assert v['fully_unloaded']==(v['clear_samples']==4320 and v['clear_guide_frames']==72)
        if v['refine']==3:assert v['fully_unloaded']
        assert (v['unloaded_retained_fraction'] is None)==(not v['fully_unloaded'])
    assert {v['mu_cord'] for v in reports.values()}.issubset({0,.345,.69})
    assert {v['mu_insert']for v in reports.values()}.issubset({0,.122,.244})
def clock(reports):
    bydepth={}
    for d in (2,3,4,5,6):
        keys={v['case']:v for v in reports.values()if v['refine']==d}
        if not keys:continue
        allgaps={k:r['end_width_mm']for k,r in keys.items()}
        v={k:r['end_width_mm']for k,r in keys.items()if r['fully_unloaded']}
        effects={}
        for col,base,swap in [('remove_cord','both','insert'),('remove_insert','both','cord'),
                               ('remove_both','both','neither'),('remove_cord_without_insert','cord','neither'),
                               ('remove_insert_without_cord','insert','neither')]:
            if base in v and swap in v:effects[col]=v[swap]-v[base]
        if set(CORNERS).issubset(v):
            effects['interaction']=v['both']-v['insert']-v['cord']+v['neither']
        bydepth[str(d)]={'solver_hz_after_hold':HZ*2**d,'end_width_mm':allgaps,'unloaded_end_width_mm':v,'effect_mm':effects}
    return bydepth
def normalise(v):
    return ''if not np.isfinite(v)else '%.12g'%v
def frame_csv(curves):
    buf=io.StringIO();writer=csv.writer(buf,lineterminator='\n')
    writer.writerow(['run','source_frame','mu_cord_selected','mu_insert_selected','local_frame','time_s','phase','step_end',*COLUMNS])
    for k,values in curves.items():
        for f,rec in enumerate(values[::M]):
            writer.writerow([k,15283,*CASES[k.split('_d')[0]],f,normalise(f/24),stage(f),f*M,*map(normalise,rec)])
    return buf.getvalue().encode()

def verify_all(report, expected):
    if not expected or set(report) != set(expected):
        missing = sorted(set(expected) - set(report))
        extra = sorted(set(report) - set(expected))
        raise ValueError(f"Expected exactly the reference runs. Missing {missing}, extra {extra}")
    for key, fields in expected.items():
        for name, value in fields.items():
            if report[key][name] != value:
                raise ValueError((key, name, report[key][name], value))


def compare(root, require_all=False):
    if not __debug__:
        raise ValueError("Run without PYTHONOPTIMIZE to enable numerical checks")
    if root.resolve().is_relative_to(Path(__file__).resolve().parents[4]):
        raise ValueError("Choose an external work directory")
    core = load(root)
    report, curves = {}, {}
    for path in sorted((root / "runs").glob("[a-z]*.npz")):
        summary, values, *_ = audit(path, *core)
        report[path.stem] = summary
        curves[path.stem] = values
        retained = summary["unloaded_retained_fraction"]
        label = "still supported" if retained is None else f"{retained:.1%} retained"
        print(path.stem, f"{summary['end_width_mm']:.6f} mm", label)
    if not report:
        raise ValueError("No completed runs")
    verify_common(report)
    if require_all:
        verify_all(report, json.loads((Path(__file__).resolve().parents[1] / "expected.json").read_text()))
    (root / "comparison.csv").write_bytes(resolution_csv(report))
    (root / "curves.csv").write_bytes(frame_csv(curves))
    print(json.dumps(clock(report), indent=2))


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="External surgery directory with full runs")
    parser.add_argument("--require-all", action="store_true",
                        help="Require every archived case, refinement and field to match")
    args = parser.parse_args()
    compare(args.root, args.require_all)
