"""Read-only checks, not an actuator driver. Query three separate small changes at the observed pose."""
from pathlib import Path
import os,sys,math,time
from importlib.metadata import version
import numpy as np
from scipy.spatial.transform import Rotation
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here))
from left_diagnostics import LEFT,STATION,stable,direct,now,read_json,atomic_json
from xarm.core.comm import SocketPort
from xarm.core.config.x_config import XCONF
from xarm.core.wrapper import UxbusCmdTcp
from xarm.x3.report import ReportDataStructure

def require(ok,reason):
    if not ok:raise ValueError(reason)

def compare(x,y):
    delta=(Rotation.from_euler('xyz',x[3:]).inv()*Rotation.from_euler('xyz',y[3:])).magnitude()
    return {'mm':math.dist(x[:3],y[:3]),'deg':math.degrees(delta)}

def review(dst):
    out={'ip':LEFT['ip'],'started':now(),'motion_sent':False,'settings_changed_by_script':False,
         'deployment_approved':False,'hardware_execution_tested':False,'queries':[],'samples':[],'completed':False,
         'scope':'Static solver/limit queries for isolated points. No trajectory, collision, timing or physical clearance test.'}
    require(not dst.exists(),'Choose fresh evidence file')
    try:
        cfg=read_json(STATION/'environment/robot-station.json')
        p=read_json(STATION/'calibration/inputs/left_studio_profile.json')
        direct.validate(cfg)
        require(cfg['left']==LEFT and p['ip']==LEFT['ip'] and version('xarm-python-sdk')=='1.18.18' and
                direct.PORT==30002 and XCONF.SocketConf.TCP_CONTROL_PORT==502,'Identity or version mismatch')
        out['before']=direct.listen(LEFT,10,ReportDataStructure)
        b=stable(out['before'])
        require(np.allclose([b['tcp_payload_kg'],*b['tcp_center_of_mass_raw']],p['load_kg_and_center_mm'],rtol=0,atol=1e-5)
                and np.allclose(b['tcp_offset_mm_rad'],p['tcp_mm_rad'],rtol=0,atol=1e-5),'Tool profile changed')
        port=SocketPort(LEFT['ip'],502,heartbeat=False,forbid_uds=True)
        try:
            require(port.connected,'Socket unavailable')
            cmd=UxbusCmdTcp(port)
            def ask(method,n,*args):
                require(method.__name__ in ('get_joint_pos','get_state','get_err_code','get_cmdnum','get_fk','get_ik','is_tcp_limit','is_joint_limit'),'Unlisted method')
                t=time.monotonic()
                x=list(method(*args))
                out['queries'].append(dict(name=method.__name__,ms=round((time.monotonic()-t)*1000,2),code=x[0]))
                require(len(x)==n+1 and x[0]==0 and all(map(math.isfinite,x)),'Failed query '+method.__name__)
                return x[1:]
            def guard():
                require(ask(cmd.get_state,1)==[b['state']] and ask(cmd.get_err_code,2)==[0,0] and
                        ask(cmd.get_cmdnum,1)==[0] and ask(cmd.get_joint_pos,7)[:6]==b['joints_rad'],'New state')
            guard()
            q=b['joints_rad']+[0.]
            base=ask(cmd.get_fk,6,q)
            actual=[*(np.asarray(b['controller_tcp_m'])*1000),*b['controller_tcp_rpy_rad']]
            out['reference_difference']=compare(base,actual)
            require(out['reference_difference']['mm']<.01 and out['reference_difference']['deg']<.01,'Reported pose mismatch')
            for kind in ('J6_deg','user_Z_mm','user_Yaw_deg'):
                for amount in (.025,.05,.075,.1):
                    if kind=='J6_deg':
                        z=q.copy(); z[5]+=math.radians(amount)
                        require(ask(cmd.is_joint_limit,1,z)==[0],'Joint limit reported')
                        goal=ask(cmd.get_fk,6,z)
                    else:
                        goal=base.copy()
                        if kind=='user_Z_mm': goal[2]+=amount
                        else: goal[5]+=math.radians(amount)
                    sol=ask(cmd.get_ik,7,goal)[:6]+[0.]
                    err=compare(ask(cmd.get_fk,6,sol),goal)
                    jl=ask(cmd.is_joint_limit,1,sol)[0]
                    tl=ask(cmd.is_tcp_limit,1,goal)[0]
                    dq=max(abs(math.degrees(i-j)) for i,j in zip(q,sol))
                    out['samples'].append(dict(case=kind,offset=amount,round_trip=err,joint_limit=jl,tcp_limit=tl,max_joint_delta_deg=dq))
                    require(jl==tl==0 and err['mm']<.01 and err['deg']<.01 and dq<1,'Review numerical result')
                guard()
        finally:port.close()
        out['after']=direct.listen(LEFT,10,ReportDataStructure)
        stable(out['before']+out['after'])
        out['completed']=True
    except Exception as e:
        out['failure']=str(e)
        raise
    finally:
        out['finished']=now()
        atomic_json(dst,out)
        print('completed',out['completed'],'calls',len(out['queries']),'points',len(out['samples']),'reason',out.get('failure'),flush=True)
if __name__=='__main__':
    review(Path(sys.argv[1]))
