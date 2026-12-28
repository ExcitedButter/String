"""Feedback policy for a local simulated Lite 6. No I/O or hardware backend."""
import math
import numpy as np
from scipy.spatial.transform import Rotation

DEG=math.pi/180
DT=.02
STALE=.100  # synthetic fault-injection threshold, not a safety reaction rating


def watch(report):
    """Explain the decision on a physical observation. No device dispatch."""
    issues=[]
    if report.get('mode')!=0:issues.append('mode')
    if report.get('state')!=2:issues.append('controller_not_ready')
    if any(report.get(k)!=0 for k in ('error_code','warn_code','cmd_num')):issues.append('controller_event')
    if report.get('motor_enable_mask')!=63 or report.get('motor_brake_mask')!=63:issues.append('motor_state')
    if report.get('tcp_payload_kg',0)<=0:issues.append('mounted_tool_load_unverified')
    if not report.get('collision_sensitivity'):issues.append('collision_detection_off')
    if not report.get('self_collision_detection'):issues.append('self_collision_detection_off')
    if not report.get('collision_tool_type'):issues.append('tool_shape_unverified')
    return dict(decision='BLOCKED' if issues else 'OBSERVE_ONLY',issues=issues,command_emitted=False)


class SimPolicy:
    def __init__(self, model, q0, project):
        self.q0=np.array(q0,dtype=float)
        self.model=model
        self.fk=project
        home=project(model,self.q0)
        wrist=self.q0.copy()
        wrist[5]+=.5*DEG
        lift=home.copy()
        lift[2,3]+=1.0
        self.goals=[('wrist',project(model,wrist)),('return_wrist',home),
                    ('user_z',lift),('return_z',home)]
        self.index=0
        self.started=0
        self.settled=0
        self.transitions=[]
        self.stop_reason=None

    def observe(self,q,velocity,step,age=0.,fault=False):
        zero=np.zeros(6)
        if self.stop_reason or self.index==len(self.goals):
            return zero
        if fault:self.stop_reason='fault'
        elif not 0<=age<STALE:self.stop_reason='stale'
        elif not np.isfinite(np.r_[q,velocity]).all():self.stop_reason='invalid_feedback'
        elif np.max(abs(q-self.q0))>DEG:self.stop_reason='simulation_envelope'
        elif step-self.started>=200:self.stop_reason='phase_timeout'
        if self.stop_reason:return zero
        name,goal=self.goals[self.index]
        here=self.fk(self.model,q)
        dp=goal[:3,3]-here[:3,3]
        dr=Rotation.from_matrix(goal[:3,:3]@here[:3,:3].T).as_rotvec()
        # A local screw-axis model maps joint increments to the flange error.
        # Position uses mm. Rotation is scaled to compare errors numerically.
        jac=np.zeros((6,6))
        for i in range(6):
            diff=q.copy()
            diff[i]+=1e-6
            offset=self.fk(self.model,diff)
            jac[:3,i]=(offset[:3,3]-here[:3,3])/1e-6
            jac[3:,i]=100*Rotation.from_matrix(offset[:3,:3]@here[:3,:3].T).as_rotvec()/1e-6
        mm=np.linalg.norm(dp)
        deg=np.linalg.norm(dr)/DEG
        at_goal=mm<.003 and deg<.003 and max(abs(velocity))<.02*DEG
        self.settled=self.settled+1 if at_goal else 0
        if self.settled>=5:
            self.transitions.append(dict(phase=name,step=step,elapsed_sim_s=round(step*DT,3),
                                         residual_mm=float(mm),residual_deg=float(deg)))
            self.index+=1
            self.started=step+1
            self.settled=0
            return zero
        delta=np.linalg.solve(jac.T@jac+np.eye(6)*.05,jac.T@np.r_[dp,dr*100])
        v=6*delta
        return v/max(1.,np.max(np.abs(v))/(1.25*DEG))


def simulate(model,q0,project,test='nominal',recv_times=()):
    """Integrate a synthetic first-order velocity response; no real dynamics or contact."""
    if test not in ('nominal','perturb','stale','fault','frozen','recorded_gaps'):
        raise ValueError('Unknown test')
    if test=='recorded_gaps' and len(recv_times)<2:
        raise ValueError('Missing receive times')
    policy=SimPolicy(model,q0,project)
    q=policy.q0.copy()
    v=np.zeros(6)
    log=[]
    observed=q.copy()
    observed_v=v.copy()
    prev=-1
    for k in range(820):
        if test=='perturb' and k==12:
            q[3]+=.075*DEG
        age=0.
        if test=='recorded_gaps':
            while prev+1<len(recv_times) and recv_times[prev+1]<=k*DT:
                prev+=1
                observed=q.copy()
                observed_v=v.copy()
            age=k*DT-recv_times[prev] if prev>=0 else STALE
        else:
            observed=q.copy()
            observed_v=v.copy()
            if test=='stale' and k==12:age=.14
        u=policy.observe(observed,observed_v,k,age,test=='fault' and k==12)
        log.append(dict(sim_s=round(k*DT,3),delta_deg=np.round((q-policy.q0)/DEG,7).tolist(),
                        feedback_age_ms=round(age*1000,4)))
        if policy.stop_reason or policy.index==len(policy.goals):
            if any(u) or any(policy.observe(q,v,k+1)):
                raise ValueError('Unexpected post-terminal simulation output')
            break
        if test!='frozen':
            v+=.35*(u-v)
            q+=v*DT
    return dict(test=test,complete=policy.index==len(policy.goals),stop_reason=policy.stop_reason,
                transitions=policy.transitions,steps=len(log),end_sim_s=log[-1]['sim_s'],
                largest_joint_excursion_deg=float(np.max(np.abs([x['delta_deg'] for x in log]))),
                final_max_joint_error_deg=float(max(abs(q-policy.q0))/DEG),
                history=log)
