"""Replay the exact frame lineage of the user-identified 153.7s original. No dynamics."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json,hashlib,time,sys,gc
import numpy as np,mujoco
B=Path('/nfs/turbo/coe-zmao/hymanzzs/box_general_20261015/research');S=B/'end_to_end_adhesion25659';R=Path('/scratch/zmao_root/zmao0/hymanzzs/box_reference_correction_20261115');R.mkdir(exist_ok=True)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
digest=lambda a:hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()
assert sha(S/'robot_full_original_speed_clean.mp4')=='383f2c810dddd4144ca600e552a54fdd8c766d011cbc82f5b34823c76f8cc449'
fmap=json.loads((S/'frame_map.json').read_text())['frames'];indices=np.rint(np.linspace(0,len(fmap)-1,1632)).astype(int);records=[fmap[int(i)]for i in indices]
assert len(indices)==len(set(indices)) and indices[0]==0 and indices[-1]==4610
arrays={};meshes={};catalog=[];catalog_ids={};source_files={};models={};state_hashes=[];receipts=[];allposes=[];variants=[];native_t=[];base_centers=[]
current=None;last_archive=None;archive=None;traj=None
for outfi,row in enumerate(records):
    if row.get('run'):run=Path(row['run']);statepath=Path(row['source']);si=row.get('state_index')
    else:
        clean=Path(row.get('rendered_suffix')or row['reused_render']);review=json.loads((clean/'review.json').read_text());t=row['native_s'];sched=[x for x in review['physics_schedule']if x['start_s']<=t+1e-9];run=Path(sched[-1]['run']);statepath=run/'actual_trajectory.npz';si=None
        if str(clean/'review.json')not in source_files:source_files[str(clean/'review.json')]=sha(clean/'review.json')
    if current!=run:
        if current is not None:del d,m;gc.collect()
        mp=run/'native_model.mjb';mp=mp if mp.exists()else run/'model.mjb';m=mujoco.MjModel.from_binary_path(str(mp));d=mujoco.MjData(m)
        models[str(run)]=dict(file=str(mp),sha256=sha(mp),nq=m.nq,ngeom=m.ngeom)
        ids=sorted([i for i in range(m.ngeom)if int(m.geom_group[i])!=1 and int(m.geom_bodyid[i])!=0 and m.geom_rgba[i,3]>.01],key=lambda i:m.geom(i).name or f'geom{i}')
        parts=[]
        for i in ids:
            name=m.geom(i).name or f'geom{i}';body=m.body(int(m.geom_bodyid[i])).name
            role='silver_hand'if body.startswith('sharpa_')else'black_arm'if body.startswith('yam_')else'object'
            mesh=None
            if int(m.geom_type[i])==7:
                mid=int(m.geom_dataid[i]);va,vc,fa,fc=m.mesh_vertadr[mid],m.mesh_vertnum[mid],m.mesh_faceadr[mid],m.mesh_facenum[mid];v=m.mesh_vert[va:va+vc].copy();f=m.mesh_face[fa:fa+fc].copy();key=digest(v)+digest(f)
                if key not in meshes:
                    mesh=len(meshes);meshes[key]=mesh;arrays[f'verts_{mesh}']=v;arrays[f'faces_{mesh}']=f
                else:mesh=meshes[key]
            parts.append(dict(id=i,name=name,body=body,type=int(m.geom_type[i]),mesh=mesh,size=m.geom_size[i].tolist(),rgba=m.geom_rgba[i].tolist(),role=role))
        sig=hashlib.sha256(json.dumps(parts,sort_keys=True).encode()).hexdigest()
        if sig not in catalog_ids:catalog_ids[sig]=len(catalog);catalog.append(dict(parts=parts,geometry_sha256=sig))
        variant=catalog_ids[sig]
        if catalog:assert [p['name']for p in parts]==[p['name']for p in catalog[0]['parts']],'geometry topology changed: implement by-name union'
        print('MODEL',outfi,run.name,'variant',variant,'parts',len(parts),file=sys.stderr,flush=True)
        traj=None;current=run;last_archive=None
    if str(statepath)not in source_files:source_files[str(statepath)]=sha(statepath)
    if '/native_archive/'in str(statepath):
        if last_archive!=statepath:
            with np.load(statepath)as z:archive={k:z[k].copy()for k in['loaded_sim_s','loaded_qpos','loaded_qvel']}
            last_archive=statepath
        ix=int(si);q=archive['loaded_qpos'][ix];v=archive['loaded_qvel'][ix];t=float(archive['loaded_sim_s'][ix])
    elif statepath.name=='actual_trajectory.npz':
        if traj is None:
            with np.load(statepath)as z:traj={k:z[k].copy()for k in['time','qpos','qvel']}
        ix=int(si)if si is not None else int(np.argmin(abs(traj['time']-row['native_s'])));q=traj['qpos'][ix];v=traj['qvel'][ix];t=float(traj['time'][ix])
    else:
        with np.load(statepath)as z:mujoco.mj_setState(m,d,z['integration'],mujoco.mjtState.mjSTATE_INTEGRATION)
        q=d.qpos.copy();v=d.qvel.copy();t=float(d.time);ix=si
    assert abs(t-row['native_s'])<1e-8,(outfi,t,row['native_s'])
    d.qpos[:]=q;mujoco.mj_kinematics(m,d);pos=np.repeat(np.eye(4)[None],len(ids),axis=0)
    for j,i in enumerate(ids):pos[j,:3,:3]=d.geom_xmat[i].reshape(3,3);pos[j,:3,3]=d.geom_xpos[i]
    allposes.append(pos.astype(np.float32));variants.append(variant);native_t.append(t);h=digest(q)+digest(v);state_hashes.append(h)
    base_centers.append(d.xpos[m.body('base').id].copy())
    receipts.append(dict(output_frame=outfi,original_video_frame=int(indices[outfi]),original_native_s=t,run=str(run),state_file=str(statepath),state_index=ix,qpos_sha256=digest(q),qvel_sha256=digest(v),geometry_variant=variant))
poses=np.array(allposes);arrays.update(poses=poses,variants=np.array(variants),time_s=np.array(native_t),source_indices=indices,base_centers=np.array(base_centers));np.savez_compressed(R/'scene.npz',**arrays)
meta=dict(source=str(S),reference_video_sha256=sha(S/'robot_full_original_speed_clean.mp4'),source_duration_s=153.7,source_frames=4611,frames=1632,fps=30,playback_duration_s=54.4,retime_factor=153.7/54.4,parts=catalog[0]['parts'],geometry_variants=catalog,poses_sha256=digest(poses),source_state_hashes=state_hashes,source_files=source_files,source_models=models,physics_steps=0,complete_execution=True,original_source_unchanged=True,original_historical_model_variants_preserved=True,source_assistance_events_preserved=True,provenance_scope='Exact user-selected source lineage, including its recorded manual/model migrations and adhesive-assisted finish; no new dynamics or task-success claim')
(R/'scene.json').write_text(json.dumps(meta,indent=2));(R/'source-receipts.json').write_text(json.dumps(receipts,indent=2))
for n in ['frame_map.json','source_lineage.json','manual_events.json','review.json']:(R/('original-'+n)).write_bytes((S/n).read_bytes())
print(json.dumps(dict(frames=len(indices),parts=len(parts),geometry_variants=len(catalog),meshes=len(meshes),base_first=base_centers[0].tolist(),base_last=base_centers[-1].tolist(),roles={k:sum(p['role']==k for p in parts)for k in['object','black_arm','silver_hand']},bytes=(R/'scene.npz').stat().st_size)),file=sys.stderr)
