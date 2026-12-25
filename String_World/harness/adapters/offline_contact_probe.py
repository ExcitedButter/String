"""Generate an isolated synthetic support/move/release scene and runner spec.

No old object data and no automatic GPU allocation. Run the emitted experiment
through harness.sh run after selecting an available CUDA device.
"""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "String_Agent"), str(ROOT)]
import numpy as np
from harness.io import atomic_json


def create(directory,build,python=None):
    directory=Path(directory).resolve(); build=Path(build).resolve()
    directory.mkdir(parents=True,exist_ok=False)
    cloth=directory/'cloth.obj'; pad=directory/'pad.obj'
    cloth.write_text('v -.015 -.01 .05\nv .015 -.01 .05\nv 0 .02 .05\nf 1 2 3\n')
    pad.write_text('v -.1 -.1 .04\nv .1 -.1 .04\nv 0 .1 .04\nf 1 2 3\n')
    dt=.005; duration=.5
    transforms=np.tile(np.eye(4),(101,1,1))
    times=np.arange(101)*dt
    transforms[:,0,3]=np.clip((times-.15)/.15,0,1)*.25
    np.save(directory/'pad_motion.npy',transforms,allow_pickle=False)
    scene={'simulation':{'dt':dt,'frames':100,'gravity':[0,0,-9.81]},
        'materials':{'cloth':{'model':'cloth_stvk','E':10000,'nu':.3,'density':500,'thickness':.001}},
        'bodies':[{'name':'object','type':'cloth','file':str(cloth),'material':'cloth','friction':.4,'self_collision':False}],
        'colliders':[{'name':'pad','type':'tri','file':str(pad),'friction':.4}],
        'planes':[{'point':[0,0,0],'normal':[0,0,1],'friction':.4}],
        'logging':{'timing':False,'debug_check_penetration':True}}
    atomic_json(directory/'scene.json',scene)
    atomic_json(directory/'object.json',{'backend':'al_contact','length_unit':'m','world_frame':'world_z_up',
        'solver_scene_path':str(directory/'scene.json'),'reference_mesh_path':str(cloth),
        'roles':{'object':{'entity':'synthetic_cloth','rgba':[.85,.1,.1,1]},
                 'pad':{'entity':'synthetic_support','rgba':[.15,.35,.85,1]}}})
    atomic_json(directory/'motion.json',{'schema_version':1,'length_unit':'m','world_frame':'world_z_up',
        'time_origin_s':0,'sample_dt_s':dt,'actors':[{'name':'pad','representation':'rigid_transforms',
        'path':str(directory/'pad_motion.npy')}],'source':{'kind':'synthetic_prescribed_support'}})
    request={'execution_mode':'offline_prescribed_motion','object_model_manifest':str(directory/'object.json'),
        'motion_manifest':str(directory/'motion.json'),'solver_binary':str(build/'cs_run'),
        'describe_binary':str(build/'h4d_al_describe'),'evaluation_window_s':[0,duration],
        'output_stride':1,'wall_timeout_s':180,'stall_timeout_s':60}
    atomic_json(directory/'request.json',request)
    repository=Path(__file__).resolve().parents[3]
    files=[directory/name for name in ('scene.json','object.json','motion.json','pad_motion.npy','cloth.obj','pad.obj','request.json')]
    files+=[repository/'String_World/harness/adapters/al_contact.py',repository/'String_World/harness/adapters/offline_motion.py',build/'cs_run',build/'h4d_al_describe']
    spec={'question':'Does the free synthetic cloth settle on a moving support and release onto the table?',
        'phase':'infrastructure','task_revision':1,'identity':{'model':'synthetic_support_release'},
        'argv':[python or sys.executable,'-B','-m','String_World.harness.adapters.al_contact',str(directory/'request.json')],
        'cwd':str(repository),'files':[{'path':str(p)} for p in files],
        'expected_outputs':[{'path':'result.json','format':'json','required_values':{'status':'PASS',
            'claim_scope':'prescribed_motion_softbody','robot_feedback':False}},
            {'path':'replay_manifest.json','format':'json','required_keys':['arrays','bodies']},
            {'path':'trajectory/vertices.npy','format':'npy'}],
        'progress_file':'progress.json','min_progress_step':100,'wall_timeout_s':240,'stall_timeout_s':120}
    atomic_json(directory/'experiment.json',spec)
    return spec


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('--out',required=True)
    parser.add_argument('--build',required=True); parser.add_argument('--python')
    args=parser.parse_args(); create(args.out,args.build,args.python)
    print(str(Path(args.out).resolve()/'experiment.json'))
