"""Offline prescribed-motion worker for the independent CUDA contact solver.

No MuJoCo state injection, force feedback, automatic backend change or GPU
allocation. Invoke through harness.sh run; outputs stay in H4D_RUN_DIR.
"""
import copy
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import numpy as np
from harness.io import atomic_json, digest, file_record, read_json, verify_record
from String_World.harness.adapters.offline_motion import bake_surface

MODE = "offline_prescribed_motion"
CLAIM = "prescribed_motion_softbody"


def path(base, value):
    return (Path(base) / value).resolve(strict=True)


def integer(value, name):
    if type(value) is not int or value <= 0:
        raise ValueError(name + " must be a positive integer")
    return value


def describe(binary, scene, destination, timeout_s=120):
    with destination.with_suffix('.stdout.txt').open('wb') as out, destination.with_suffix('.stderr.txt').open('wb') as err:
        subprocess.run([str(binary),str(scene),str(destination)],stdout=out,stderr=err,
                       check=True,timeout=timeout_s)
    value=read_json(destination)
    if value.get('schema_version')!=1 or value.get('backend')!='al_contact':
        raise ValueError('Unsupported native description schema')
    vertices=np.asarray(value['reference_vertices_m'],dtype=float)
    if vertices.shape!=(value['n_vertices'],3) or not np.isfinite(vertices).all():
        raise ValueError('Invalid native reference vertices')
    return value


def assets(value):
    """The native parser has resolved these paths; never guess asset directories."""
    found=[]
    if isinstance(value,dict):
        for key,item in value.items():
            if key=='file' and isinstance(item,str): found.append(item)
            else: found.extend(assets(item))
    elif isinstance(value,list):
        for item in value: found.extend(assets(item))
    return found


def physics_definition(config, shape_records):
    """Actual native material/contact/numerical definition; controls are separate."""
    physical=copy.deepcopy(config)
    physical.pop('logging',None)
    physical['simulation']={k:physical['simulation'][k] for k in ('dt','gravity')}
    for kind in ('bodies','colliders'):
        for body in physical.get(kind,[]):
            body.pop('motion',None); body.pop('dirichlet',None); body.pop('initial_velocity',None)
            body['file']={'sha256':shape_records[body['name']]['sha256']}
            if kind=='colliders':
                # The native parser uses flat placement keys. Baked world-space
                # meshes have identity placement; freeze source scale separately.
                body['file']['reference_scale']=shape_records[body['name']].get('reference_scale',[1,1,1])
                for key in ('translation','rotation','scale','move_to_origin'):
                    body.pop(key,None)
    return {'backend':'al_contact','native_config':physical}


def prepare(request, root):
    if request.get('execution_mode')!=MODE:
        raise ValueError('Declare offline_prescribed_motion; no live coupling supported')
    model_path=Path(request['object_model_manifest']).resolve(strict=True)
    motion_path=Path(request['motion_manifest']).resolve(strict=True)
    model,motion=read_json(model_path),read_json(motion_path)
    if (model.get('backend')!='al_contact' or model.get('length_unit')!='m' or
            motion.get('length_unit')!='m' or not model.get('world_frame') or
            model['world_frame']!=motion.get('world_frame')):
        raise ValueError('Both manifests must declare the same SI world frame')
    solver=Path(request['solver_binary']).resolve(strict=True)
    describer=Path(request['describe_binary']).resolve(strict=True)
    scene_path=path(model_path.parent,model['solver_scene_path'])
    reference=path(model_path.parent,model['reference_mesh_path'])
    files=[file_record(p) for p in (model_path,motion_path,solver,describer,scene_path,reference)]
    destination=root/'prepared'; destination.mkdir()
    native=describe(describer,scene_path,destination/'native_scene.json')
    config=native['resolved_config']
    files.extend(file_record(p) for p in sorted(set(assets(config))))
    bodies=[b for b in native['bodies'] if b['kind']=='deformable']
    if len(bodies)!=1:
        raise ValueError('First adapter supports one deformable object, with any number of triangle colliders')
    object_body=bodies[0]
    shape_records={b['name']:file_record(b['file']) for kind in ('bodies','colliders') for b in config.get(kind,[])}
    for collider in config.get('colliders',[]):
        shape_records[collider['name']]['reference_scale']=collider.get('scale',[1,1,1])
    binding=model.get('roles',{})
    if any(not isinstance(binding.get(b['name']),dict) or not binding[b['name']].get('entity') for b in native['bodies']):
        raise ValueError('Declare entity roles for every object and collider')
    dt=float(config['simulation']['dt'])
    origin=float(motion['time_origin_s']); sample_dt=float(motion['sample_dt_s'])
    window=request['evaluation_window_s']
    if (len(window)!=2 or not all(type(t) in (float,int) and math.isfinite(t) for t in window) or
            not math.isfinite(origin) or not math.isfinite(sample_dt) or sample_dt<=0 or
            not origin<=window[0]<window[1]):
        raise ValueError('Invalid evaluation window or motion clock')
    steps=int(round((window[1]-origin)/dt)); substeps=int(round(sample_dt/dt))
    if (steps<1 or substeps<1 or not math.isclose(steps*dt,window[1]-origin,abs_tol=1e-8) or
            not math.isclose(substeps*dt,sample_dt,abs_tol=1e-8)):
        raise ValueError('Endpoint and uniform motion samples must align to solver steps')
    # Keyframes include t0 and the endpoint. Native interpolation is linear in
    # world vertex positions (chord approximation for rigid rotations).
    frames=int(math.ceil(steps/substeps))+1
    stride=integer(request.get('output_stride',1),'output_stride')
    if steps%stride: raise ValueError('Output stride must retain the simulation endpoint')
    if config['simulation'].get('restart'):
        raise ValueError('Cold x/v restart cannot be claimed as an exact warm-contact continuation')
    boundary=request.get('boundary_mode','contact_only')
    spec=read_json(root/'spec.json')
    if boundary=='contact_only':
        if any(b.get('dirichlet') for b in config['bodies']):
            raise ValueError('Contact-only manipulation cannot prescribe object vertices')
    elif boundary=='ideal_gripper_fit':
        if spec['phase'] not in {'physics_fit','physics_validation','infrastructure'}:
            raise ValueError('Ideal object boundary is restricted to fitting/validation or synthetic infrastructure tests')
    else: raise ValueError('Unknown object boundary mode')
    actor_list=motion['actors']
    if len({a['name'] for a in actor_list})!=len(actor_list): raise ValueError('Duplicate actor names')
    actors={a['name']:a for a in actor_list}
    collider_names={c['name'] for c in config.get('colliders',[])}
    if not set(actors)<=collider_names: raise ValueError('Motion actor is not a native triangle collider')
    if any(c.get('motion') and c['motion'].get('type')!='none' and c['name'] not in actors for c in config.get('colliders',[])):
        raise ValueError('Every moving collider must bind the current motion manifest')
    if any(s.get('radius_keyframes') for s in config.get('spheres',[])):
        raise ValueError('Animated analytic spheres are outside the first offline adapter')
    estimated=int(2*(steps//stride+1)*native['n_vertices']*12) # native frames + bundled trajectory at peak
    estimated+=sum(frames*len(b['vertex_ids'])*24 for b in native['bodies'] if b['name'] in actors)
    if estimated>integer(request.get('max_array_bytes',512*1024**2),'max_array_bytes'):
        raise ValueError('Projected arrays exceed the declared storage budget; shorten the prefix or sample less often')
    rest=np.asarray(native['reference_vertices_m'],dtype=float)
    for b in native['bodies']:
        if b['name'] not in actors: continue
        actor=copy.deepcopy(actors[b['name']]); actor['path']=str(path(motion_path.parent,actor['path']))
        files.append(file_record(actor['path']))
        stem='actor_'+str(native['bodies'].index(b))
        first=bake_surface(rest[b['vertex_ids']],actor,destination/(stem+'.npy'),frames)
        local_ids={v:i for i,v in enumerate(b['vertex_ids'])}
        faces=[f for f,k in zip(native['surface_faces'],native['surface_face_body']) if native['bodies'][k]['name']==b['name']]
        mesh=destination/(stem+'.obj')
        with mesh.open('w') as out:
            for v in first: out.write('v %.17g %.17g %.17g\n'%tuple(v))
            for f in faces: out.write('f %d %d %d\n'%tuple(local_ids[v]+1 for v in f))
        collider=next(c for c in config['colliders'] if c['name']==b['name'])
        collider['file']=str(mesh)
        collider.update(translation=[0,0,0],rotation=[0,0,0],scale=[1,1,1],move_to_origin=False)
        collider['motion']={'type':'keyframes','file':str(destination/(stem+'.npy')),'substeps':substeps}
    config['simulation'].update(frames=steps,output_dir=str(root/'solver'),save_npy=True,
        save_bgeo=False,save_every=stride,checkpoint_every=0,restart=None,abort_after_capped_steps=1)
    config['logging'].update(stats_csv='stats.csv')
    atomic_json(destination/'scene.json',config)
    expected=physics_definition(config,shape_records)
    selected=config['bodies'][0]
    discretization={'representation':'al_contact_'+selected['type'],'collision_representation':'native_surface_triangles',
        'node_count':len(object_body['vertex_ids']),'element_count':object_body['element_count'],
        'mesh_path':str(reference),'solver_mesh':shape_records[selected['name']],
        'numerics':{'backend':'al_contact','solver_sha256':file_record(solver)['sha256'],
                    'dt_s':dt,'contact':config['contact'],'newton':config['newton'],'linear_solver':config['linear_solver']}}
    atomic_json(root/'effective_parameters.json',expected)
    atomic_json(root/'effective_discretization.json',discretization)
    atomic_json(root/'input_manifest.json',{'files':files,'estimated_array_bytes':estimated})
    if os.environ.get('H4D_PHYSICS_LOCK'):
        from harness.physics_gate import record_physics_usage
        record_physics_usage(expected,'initial',discretization)
    return {'request':request,'config':config,'native':native,'roles':binding,'world_frame':model['world_frame'],
        'files':files,'parameters':expected,
        'discretization':discretization,'shape_records':shape_records,'solver':solver,'scene':destination/'scene.json',
        'steps':steps,'dt':dt,'origin':origin,'stride':stride,'window':window,'boundary':boundary}


class StatsReader:
    """Consume only complete, newly appended CSV rows; never rescan old steps."""
    def __init__(self):
        self.offset=0; self.pending=b''; self.columns=None; self.count=0; self.time_ms_sum=0.; self.timed_steps=0
        self.extrema={}
    def read(self, filename):
        if not filename.exists(): return []
        if filename.stat().st_size<self.offset: raise ValueError('Solver statistics were truncated')
        with filename.open('rb') as stream: stream.seek(self.offset); chunk=stream.read(); self.offset=stream.tell()
        lines=(self.pending+chunk).split(b'\n'); self.pending=lines.pop(); added=[]
        for line in lines:
            if not line.strip(): continue
            row=next(csv.reader([line.decode('utf-8')]))
            if self.columns is None:
                self.columns=row
                if not {'frame','hit_cap','prescribed_hits'}<=set(row): raise ValueError('Unknown solver statistics schema')
                continue
            if len(row)!=len(self.columns): raise ValueError('Corrupt solver statistics row')
            value={key:float(x) for key,x in zip(self.columns,row)}
            if not all(math.isfinite(v) for v in value.values()): raise ValueError('Nonfinite solver statistics')
            if value['frame']!=self.count: raise ValueError('Missing, duplicated or regressed solver step')
            for key in ('outer_iters','inner_newton','pcg_iters_total','ls_halvings','alpha_min',
                        'beta_final','mu','stall_adaptations','candidates','hits','pairs_pt','pairs_ee',
                        'pairs_ph','inversion_limited','bc_partial_iters','hit_cap','prescribed_hits','time_ms'):
                if key not in value: continue
                old=self.extrema.get(key)
                better=old is None or (value[key]<old['value'] if key=='alpha_min' else value[key]>old['value'])
                if better: self.extrema[key]={'value':value[key],'frame':int(value['frame'])}
            self.count+=1
            if 'time_ms' in value: self.time_ms_sum+=value['time_ms']; self.timed_steps+=1
            added.append(value)
        return added


def execute(prepared, root):
    reader=StatsReader(); stats=root/'solver'/'stats.csv'
    start=time.monotonic(); last_advance=start
    timeout=float(prepared['request'].get('wall_timeout_s',600))
    stall=float(prepared['request'].get('stall_timeout_s',120))
    if min(timeout,stall)<=0 or not math.isfinite(timeout+stall): raise ValueError('Invalid worker timeout')
    process=None
    with (root/'solver.stdout.txt').open('wb') as out,(root/'solver.stderr.txt').open('wb') as err:
        try:
            # Inherit the runner process group so outer timeout/cancellation kills
            # the worker AND solver. Do not create an orphan solver process group.
            env=os.environ.copy()
            for key in ('H4D_AL_CONTACT_DIR','H4D_AL_CONTACT_STRIDE','H4D_AL_CONTACT_FIRST','H4D_AL_MAX_CONTACTS','H4D_AL_CONTACT_BYTES'):
                env.pop(key,None)
            contact_stride=prepared['request'].get('contact_stride')
            if contact_stride is not None:
                integer(contact_stride,'contact_stride')
                contacts=root/'contacts'; contacts.mkdir()
                env.update(H4D_AL_CONTACT_DIR=str(contacts),H4D_AL_CONTACT_STRIDE=str(contact_stride),
                    H4D_AL_CONTACT_FIRST=str(max(1,int(math.ceil((prepared['window'][0]-prepared['origin'])/prepared['dt'])))),
                    H4D_AL_CONTACT_BYTES=str(integer(prepared['request'].get('max_contact_bytes',64*1024**2),'max_contact_bytes')),
                    H4D_AL_MAX_CONTACTS=str(integer(prepared['request'].get('max_contacts_per_frame',4096),'max_contacts_per_frame')))
            process=subprocess.Popen([str(prepared['solver']),str(prepared['scene'])],stdout=out,stderr=err,env=env)
            while True:
                added=reader.read(stats)
                if added:
                    last_advance=time.monotonic()
                    atomic_json(root/'progress.json',{'step':reader.count,'total_steps':prepared['steps'],
                        'simulated_until_s':prepared['origin']+reader.count*prepared['dt']})
                    if any(v['hit_cap']!=0 or v['prescribed_hits']!=0 for v in added):
                        raise ValueError('Native solve hit a cap or prescribed geometry collided with prescribed geometry')
                code=process.poll()
                if code is not None: break
                if time.monotonic()-start>timeout: raise TimeoutError('Solver wall timeout')
                if time.monotonic()-last_advance>stall: raise TimeoutError('Solver numerical progress stalled')
                time.sleep(.1)
            # A final flush may arrive after the last poll.
            final=reader.read(stats)
            if any(v['hit_cap']!=0 or v['prescribed_hits']!=0 for v in final): raise ValueError('Native solve failed numerical guards')
            if code!=0: raise RuntimeError('Solver exited with code '+str(code))
            if reader.count!=prepared['steps'] or reader.pending.strip(): raise ValueError('Incomplete final solver statistics')
            atomic_json(root/'progress.json',{'step':reader.count,'total_steps':prepared['steps']})
        finally:
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                    try: process.wait(timeout=2)
                    except subprocess.TimeoutExpired: process.kill(); process.wait()
                else: process.wait()
            atomic_json(root/'diagnostics.json',{'backend':'al_contact','steps_observed':reader.count,
                'statistics':{key:{**value,'time_s':prepared['origin']+(value['frame']+1)*prepared['dt'],
                                  'reduction':'minimum' if key=='alpha_min' else 'maximum'}
                              for key,value in reader.extrema.items()},
                'semantics':{'alpha_min':'CCD/inversion/accepted outer-step fraction; dimensionless',
                    'beta_final':'native outer-loop remaining fraction; not a force or PCG residual',
                    'mu':'native AL penalty in the time-scaled incremental objective; not Coulomb friction',
                    'pcg_iters_total':'linear solver iterations summed over Newton steps, not a residual'},
                'stats_ref':str(stats),'pcg_residual':'unavailable_in_current_csv'})
    return {'wall_s':time.monotonic()-start,'steps':reader.count,
            'native_step_ms_mean':reader.time_ms_sum/reader.timed_steps if reader.timed_steps else None}


def contact_packet(raw, native, roles, world_frame, identity, time_s):
    """Evaluate sampled native incremental-potential gradients, not raw lambda.

    Normal and lagged-friction contributions remain separate. Nodal pair
    decomposition preserves each side's force and full spatial moments.
    """
    if (raw.get('schema_version')!=1 or raw.get('status')!='complete' or
            raw.get('force_derivation')!='negative_incremental_potential_gradient_divided_by_dt_squared'):
        return {'status':'unavailable','reason':raw.get('reason','Unsupported native observation semantics')}
    dt=float(raw['dt_s']); mu=float(raw['mu_scaled'])
    if not math.isfinite(dt+mu) or dt<=0 or mu<=0: raise ValueError('Invalid native force scaling')
    owners={v:roles[b['name']]['entity'] for b in native['bodies'] for v in b['vertex_ids']}
    regions={entity:set() for entity in owners.values()}
    for v,entity in owners.items(): regions[entity].add('vertex:'+str(v))
    contacts=[]
    def vec(value,shape=(3,)):
        a=np.asarray(value,dtype=float)
        if a.shape!=shape or not np.isfinite(a).all(): raise ValueError('Invalid native contact array')
        return a
    for component in ('normal','friction'):
        for row in raw[component]:
            kind=row['kind']; ids=row['vertex_ids']; count=4 if kind in (0,1) else 1
            positions=vec(row['positions_m'][:count],(count,3))
            if component=='normal':
                gradients=vec(row['distance_gradients'],(4,3))[:count]
                direction=gradients[:2].sum(axis=0) if kind==1 else gradients[0]
                size=np.linalg.norm(direction)
                if size==0: continue  # Native degenerate/inert constraint, zero gradient.
                direction=direction/size
                weights=gradients@direction
                if not np.allclose(gradients,weights[:,None]*direction,rtol=1e-7,atol=1e-9):
                    return {'status':'unavailable','reason':'Non-collinear native distance gradients'}
                gap=float(row['gap_m']); multiplier=float(row['lambda_scaled']); coefficient=float(row['coefficient_scaled'])
                folded=gap-max(gap-multiplier/mu,0)-multiplier/mu
                scalar=(float(row['gradient_scalar_scaled']) if
                        raw.get('evaluation_stage')=='last_subproblem_before_multiplier_update' else coefficient*folded)
                base=-scalar*direction/(dt*dt)
            else:
                weights=vec(row['weights'],(4,))[:count]
                previous=vec(row['previous_positions_m'][:count],(count,3))
                basis=vec(row['basis'],(2,3)); u=basis@np.sum(weights[:,None]*(positions-previous),axis=0)
                direction=np.cross(basis[0],basis[1])
                y=float(np.linalg.norm(u)); eps=float(raw['eps_displacement_m'])
                if eps<=0 or not math.isfinite(eps): raise ValueError('Invalid friction regularization')
                scale=float(row['friction_scale_scaled'])
                base=-scale*(1/y if y>=eps else (2*eps-y)/(eps*eps))*(basis.T@u)/(dt*dt)
            if not np.isfinite(base).all(): raise ValueError('Nonfinite derived native load')
            a_slots=list(range(2 if kind==1 else 1)); b_slots=list(range(len(a_slots),count))
            wa=weights[a_slots]; wb=-weights[b_slots]
            if np.any(wa<-1e-9) or np.any(wb<-1e-9):
                return {'status':'unavailable','reason':'Unsupported native signed closest-point weights'}
            wa=np.maximum(wa,0); wb=np.maximum(wb,0)
            if not b_slots:
                name=('plane:' if kind==2 else 'sphere:')+str(ids[1])
                entity=roles.get(name,{}).get('entity','al:'+name)
                regions.setdefault(entity,set()).add(name)
                if kind!=2:
                    return {'status':'unavailable','reason':'Analytic sphere load location is not validated'}
                plane=native['resolved_config']['planes'][ids[1]]
                n=vec(plane['normal']); n=n/np.linalg.norm(n); p=vec(plane['point'])
                point=positions[0]-np.dot(positions[0]-p,n)*n
                b_items=[(entity,name,point,1.)]
            else:
                if not math.isclose(float(wa.sum()),float(wb.sum()),rel_tol=1e-7,abs_tol=1e-9):
                    return {'status':'unavailable','reason':'Unbalanced native constraint weights'}
                b_items=[(owners[ids[j]],'vertex:'+str(ids[j]),positions[j],float(wb[k])) for k,j in enumerate(b_slots)]
            total=float(wa.sum())
            if total==0: continue
            for ai,i in enumerate(a_slots):
                for entity,region,point,bweight in b_items:
                    factor=float(wa[ai])*bweight/total
                    if factor==0: continue
                    force=-factor*base
                    contacts.append({'component':component,'native_kind':kind,'native_pair_index':row['pair_index'],
                        'primitive_vertex_ids':ids,'side_a':{'entity':owners[ids[i]],'material_region':'vertex:'+str(ids[i])},
                        'side_b':{'entity':entity,'material_region':region},'position_world_m':point.tolist(),
                        'position_on_a_world_m':positions[i].tolist(),'position_on_b_world_m':point.tolist(),
                        'normal_on_a_world':direction.tolist(),
                        'force_on_b_world_N':force.tolist(),'couple_on_b_world_Nm':[0,0,0],
                        'normal_load_N':float(np.linalg.norm(force)) if component=='normal' else 0.})
    return {'schema_version':2,'backend':'al_contact','coverage':'all_contacts','identity':identity,
        'world_frame':world_frame,'force_time_s':time_s,'contact_geometry_time_s':time_s,
        'entities':sorted(regions),'material_regions':{k:sorted(v) for k,v in regions.items()},'contacts':contacts,
        'evaluation_stage':raw.get('evaluation_stage','accepted_state_model_gradient'),
        'semantics':'Represented normal/lagged-friction nodal load contributions with explicit native evaluation stage; '
                    'not measured forces, a pressure field, or proof of robot dynamic feasibility'}


def bundle_contacts(prepared,root):
    """Optional bounded sampling; the full packet stays outside Main's context."""
    stride=prepared['request'].get('contact_stride')
    if stride is None: return {'status':'unavailable','reason':'contact_stride not requested'}
    from String_World.harness.measurements.loads import contact_distribution
    directory=root/'contacts'; samples=[]; missing=[]
    budget=integer(prepared['request'].get('max_contact_bytes',64*1024**2),'max_contact_bytes')
    used=0
    for frame in range(max(1,int(math.ceil((prepared['window'][0]-prepared['origin'])/prepared['dt']))),prepared['steps']+1):
        if frame%stride: continue
        path=directory/('contact_'+str(frame)+'.json')
        if not path.exists():
            missing.append({'frame':frame,'reason':'Requested native observation missing'})
            continue
        used+=path.stat().st_size
        if used>budget:
            missing.append({'frame':frame,'reason':'Contact readback budget exceeded; remaining frames not read'})
            break
        raw=read_json(path)
        packet=contact_packet(raw,prepared['native'],prepared['roles'],prepared['world_frame'],
            {'parameters':digest(prepared['parameters']),'discretization':digest(prepared['discretization'])},
            prepared['origin']+frame*prepared['dt'])
        if packet.get('status')=='unavailable':
            missing.append({'frame':frame,'reason':packet['reason'],'native_ref':str(path)})
            continue
        packet['provenance']={'native_observation':file_record(path),
                              'force_derivation':raw['force_derivation']}
        target=directory/('packet_'+str(frame)+'.json'); atomic_json(target,packet,compact=True)
        loads=[contact_distribution(packet,e) for e in packet['entities']]
        summary=[{'entity':v['entity'],'force_world_N':v['resultant_force_query_N'],
                  'normal_load_N':v['normal_load_distribution']['normal_load_N']} for v in loads]
        samples.append({'time_s':packet['force_time_s'],'packet':file_record(target),'loads':summary})
    # Small extrema with direct packet references, never all samples in Main's result.
    peak={}
    for sample in samples:
        for load in sample['loads']:
            if load['entity'] not in peak or load['normal_load_N']>peak[load['entity']]['normal_load_N']:
                peak[load['entity']]={**load,'time_s':sample['time_s'],'packet':sample['packet']}
    atomic_json(directory/'index.json',{'samples':samples,'unavailable_samples':missing},compact=True)
    if not samples: return {'status':'unavailable','reason':'No complete native force samples',
                            'missing_samples':missing[:5],'index':file_record(directory/'index.json')}
    peaks=sorted(peak.values(),key=lambda v:v['normal_load_N'],reverse=True)
    return {'status':'partial' if missing else 'computed','sample_count':len(samples),'missing_sample_count':len(missing),
            'peak_normal_loads':peaks[:5],
            'omitted_entities':max(0,len(peaks)-5),
            'index':file_record(directory/'index.json'),'pressure':'unavailable','stress':'unavailable'}


def audit_and_bundle(prepared, root):
    directory=root/'solver'
    actual=read_json(directory/'resolved_config.json')
    actual_parameters=physics_definition(actual,prepared['shape_records'])
    if digest(actual_parameters)!=digest(prepared['parameters']): raise ValueError('Resolved effective physics changed')
    native=prepared['native']; n=native['n_vertices']
    faces=np.load(directory/'surface_faces.npy',allow_pickle=False)
    if not np.array_equal(faces,np.asarray(native['surface_faces'])): raise ValueError('Native surface topology changed')
    if faces.ndim!=2 or faces.shape[1]!=3 or faces.size==0 or faces.min()<0 or faces.max()>=n:
        raise ValueError('Invalid replay surface indices')
    frames=list(range(0,prepared['steps']+1,prepared['stride']))
    trajectory=root/'trajectory'; trajectory.mkdir()
    states=np.lib.format.open_memmap(trajectory/'vertices.npy',mode='w+',dtype=np.float32,shape=(len(frames),n,3))
    for k,frame in enumerate(frames):
        value=np.load(directory/('x_'+str(frame)+'.npy'),mmap_mode='r',allow_pickle=False)
        if value.shape!=(n,3) or not np.isfinite(value).all(): raise ValueError('Missing or invalid native trajectory frame')
        states[k]=value
    states.flush(); del states
    np.save(trajectory/'faces.npy',faces,allow_pickle=False)
    np.save(trajectory/'times.npy',prepared['origin']+np.asarray(frames)*prepared['dt'],allow_pickle=False)
    np.save(trajectory/'face_body.npy',np.asarray(native['surface_face_body'],dtype=np.int32),allow_pickle=False)
    for record in prepared['files']: verify_record(record)
    manifest={'schema_version':1,'backend':'al_contact','execution_mode':MODE,'claim_scope':CLAIM,
        'robot_feedback':False,'dynamics_enabled_in_replay':False,'world_frame':prepared['world_frame'],
        'evaluation_window_s':prepared['window'],'simulated_window_s':[prepared['origin'],prepared['window'][1]],
        'initialization':'full_prefix_from_scene_initial_state','interpolation':'native_linear_world_vertex_keyframes',
        'bodies':native['bodies'],'roles':prepared['roles'],'planes':actual.get('planes',[]),
        'spheres':actual.get('spheres',[]),
        'arrays':{key:file_record(trajectory/file) for key,file in
                  [('vertices','vertices.npy'),('faces','faces.npy'),('times','times.npy'),('face_body','face_body.npy')]}}
    atomic_json(root/'replay_manifest.json',manifest)
    if os.environ.get('H4D_PHYSICS_LOCK'):
        from harness.physics_gate import record_physics_usage
        record_physics_usage(actual_parameters,'final',prepared['discretization'])
    # Only remove duplicates after the complete validated replay bundle is durable.
    if not prepared['request'].get('keep_native_frames',False):
        for frame in frames: (directory/('x_'+str(frame)+'.npy')).unlink()
    return manifest


def run(request):
    root=Path(os.environ['H4D_RUN_DIR']).resolve()
    if not (root/'spec.json').is_file(): raise ValueError('Invoke worker through harness.sh run')
    started=time.monotonic()
    atomic_json(root/'progress.json',{'step':0,'stage':'preparing'})
    try:
        prepared=prepare(request,root)
        runtime=execute(prepared,root)
        manifest=audit_and_bundle(prepared,root)
        contact_summary=bundle_contacts(prepared,root)
        diagnostics=read_json(root/'diagnostics.json'); diagnostics['contact_loads']=contact_summary
        atomic_json(root/'diagnostics.json',diagnostics)
        result={'status':'PASS','backend':'al_contact','execution_mode':MODE,'claim_scope':CLAIM,
            'robot_feedback':False,'boundary_mode':prepared['boundary'],'numerical_trajectory_valid':True,
            'task_success':'not_assessed','initialization':manifest['initialization'],
            'effective_parameters_digest':digest(prepared['parameters']),
            'discretization_digest':digest(prepared['discretization']),
            'runtime':dict(runtime,total_wall_s=time.monotonic()-started,
                           simulated_duration_s=prepared['steps']*prepared['dt']),
            'replay_manifest':file_record(root/'replay_manifest.json'),
            'diagnostics':file_record(root/'diagnostics.json'),
            'diagnostic_summary':{'contact_loads':contact_summary,'statistics':diagnostics['statistics']},
            'unavailable':['robot_force_feedback','pressure','stress','exact_warm_restart']+
                          ([] if contact_summary['status'] in {'computed','partial'} else ['native_contact_force_packets'])}
        atomic_json(root/'result.json',result)
        return result
    except Exception as exc:
        atomic_json(root/'result.json',{'status':'FAIL','claim_scope':CLAIM,'robot_feedback':False,
            'error_type':type(exc).__name__,'message':str(exc),
            'diagnostics':file_record(root/'diagnostics.json') if (root/'diagnostics.json').exists() else None,
            'diagnostic_summary':read_json(root/'diagnostics.json') if (root/'diagnostics.json').exists()
                                 else {'status':'unavailable','reason':'Preparation failed before native statistics'}})
        raise


def main():
    try: run(read_json(sys.argv[1])); return 0
    except Exception as exc:
        print(type(exc).__name__+': '+str(exc),file=sys.stderr); return 1


if __name__=='__main__': raise SystemExit(main())
