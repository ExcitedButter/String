"""Offline analysis of saved .13 data. Run from W2_sim2real/calibration/left_tool."""
import json,hashlib,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
W=HERE.parents[1]
sys.path[:0]=[str(HERE),str(W/'real_robot'),str(W.parent),str(W/'calibration/ufactory_reference')]
from envelope import custom,analyze,check
from review import model as reference_model
from left_compare import project,fit
from load_history import evaluate as history_review
from harness.sim2real.tool_review import review_tool

def read(p):
    return json.loads(p.read_text())

def archived(folder,name):
    folder=W/'real_robot'/'runs'/folder
    f=folder/name
    sha=hashlib.sha256(f.read_bytes()).hexdigest()
    run=read(folder/'run.json')
    check(run['status']=='completed' and any(Path(x['path']).name==name and x['sha256']==sha for x in run['outputs']),
          'Source run failed or digest changed')
    return read(f),sha

def collect():
    agent,agent_sha=archived('left-policy-archive','agent.json')
    raw,math_sha=archived('left-math-archive','math.json')
    model=fit(raw)
    check(agent['ip']=='192.0.2.13' and agent['source']=='left_arm_passive_30002' and agent['simulation_tests_passed']
          and not agent['physical_actions'] and all(agent[k] is False for k in ('deployment_approved','motion_sent','settings_changed','execution_tested')),
          'Source outside offline scope')
    records=agent['before']+agent['after']
    base=records[0]
    check(len(records)==16 and all(all(row[k]==base[k] for k in ('tcp_offset_mm_rad','world_offset_mm_rad','joints_rad','state',
        'error_code','warn_code','cmd_num','collision_sensitivity','self_collision_detection','collision_tool_type','tcp_payload_kg','tcp_center_of_mass_raw')) for row in records)
        and base['tcp_offset_mm_rad']==[0]*6 and base['world_offset_mm_rad']==model['world_offset_mm_rad'] and base['firmware']==model['firmware'],
        'Frames inconsistent')
    nominal=agent['simulation']['nominal']
    check(nominal['complete'] and len(nominal['history'])==nominal['steps'] and
          nominal['history'][0]['delta_deg']==[0]*6,'Invalid agent trace')
    poses=[project(model, np.asarray(base['joints_rad'])+np.radians(s['delta_deg'])) for s in nominal['history']]
    verify=np.linalg.norm(poses[0][:3,3]-np.array(base['controller_tcp_m'])*1000)
    parts,_=reference_model()
    reference=np.unique(np.vstack([v+u*delta for _,_,_,v,delta in parts for u in [0,1]]),axis=0)
    tools=read(W/'calibration/inputs/tools.json')['left']
    fixture=review_tool(tools,base)
    candidate=custom(read(HERE/'components.json'),fixture['assembly_id'])
    summary={k:{a:case[a] for a in ('complete','end_sim_s','stop_reason','steps')} for k,case in agent['simulation'].items()}
    status={k:base[k] for k in ['state','mode','firmware','error_code','warn_code','cmd_num','collision_sensitivity',
                              'self_collision_detection','collision_tool_type','tcp_payload_kg','tcp_center_of_mass_raw']}
    inputs=['components.json','../inputs/tools.json','views.json']
    return dict(scope='Simulation from saved left-arm samples. No world registration, clearance, hardware actuation or load inference.',
        sdk_shape_reference={'21':'Z cylinder','22':'axis aligned cuboid'},deployment_approved=False,motion_sent=False,settings_changed=False,
        recorded_time=[agent['started_at'],agent['finished_at']],frames_before_after=[len(agent['before']),len(agent['after'])],
        observed_settings=status,policy_at_capture=agent['decision'],test_cases=summary,controller_position_residual_mm=float(verify),
        raw_agent_sha256=agent_sha,raw_math_sha256=math_sha,inputs_sha256={f:hashlib.sha256((HERE/f).read_bytes()).hexdigest() for f in inputs},
        image_review=read(HERE/'views.json'),actual_tool_evidence=fixture,
        payload_history=history_review(W/'real_robot'/'runs',model),
        proposed_custom_shape_for_review=None if candidate is None else analyze(candidate,poses,nominal['transitions']),
        official_ros2_mesh_simulation_only=analyze(reference,poses,nominal['transitions']),
        limitations=['Both travel endpoints suffice for each linear reference joint at any single sampled flange pose.',
        'Displacement is from the first pose for a fixed opening, maximizing over vertex and opening. No commanded jaw changes.',
        'No clearance margin, controller offset mapping, fixture verification, continuous collision or mass dynamics test.'])

if __name__=='__main__':
    print(json.dumps(collect(),indent=2,ensure_ascii=False,allow_nan=False))
