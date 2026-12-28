"""Receive only. Log the actual Real/Sim flag and each joint without opening a command channel."""
from pathlib import Path
import os,sys,json,math,time,socket
from datetime import datetime
from importlib.metadata import version
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root.parent))
from harness.sim2real import direct
from xarm.x3.report import ReportDataStructure
dev={'ip':'192.0.2.13','mac':'02:00:00:00:00:13'}
def verify(cond,note):
    if not cond:raise RuntimeError(note)
def observe(target,n):
    verify(1<=n<=600 and not target.exists(),'New path and bounded sample required')
    cfg=json.loads((root/'environment/robot-station.json').read_text())
    direct.validate(cfg)
    verify(cfg['left']==dev and direct.PORT==30002 and version('xarm-python-sdk')=='1.18.18','Device/version changed')
    direct.verify_neighbor(dev)
    decoder=ReportDataStructure.create(30002,is_radian=True)
    verify(type(decoder)._is_simulation_robot.offset==314,'Unexpected report layout')
    start=datetime.now().astimezone().isoformat()
    rows=[]
    with target.open('x') as out, socket.create_connection((dev['ip'],30002),timeout=3) as s,s.makefile('rb') as stream:
        verify(s.getpeername()[:2]==(dev['ip'],30002),'Peer mismatch')
        for _ in range(n):
            head=stream.read(4)
            verify(len(head)==4 and int.from_bytes(head,'big')==574,'Unexpected frame')
            packet=head+stream.read(570)
            verify(len(packet)==574 and packet[314] in (0,1),'Invalid frame')
            decoder.update(packet)
            verify(decoder.version=='v2.7.1' and decoder.robot_type==9 and decoder.robot_axis==6 and decoder.is_simulation_robot==bool(packet[314]),'Robot identity or flag mismatch')
            q=list(decoder.actual_joint_angle[:6])
            verify(len(q)==6 and all(map(math.isfinite,q)),'Invalid joint vector')
            row=dict(timestamp=datetime.now().astimezone().isoformat(timespec='milliseconds'),received_ns=time.monotonic_ns(),
                     mode_flag=int(packet[314]),sim=decoder.is_simulation_robot,state=decoder.state,mode=decoder.mode,
                     cmd=decoder.cmd_num,error=decoder.error_code,warn=decoder.warn_code,tool=decoder.collision_tool_type,
                     detection=bool(decoder.is_collision_detection),sensitivity=decoder.collision_sens,
                     joints_deg=[round(math.degrees(y),5) for y in q])
            out.write(json.dumps(row,allow_nan=False)+'\n');out.flush()
            rows.append(row)
    print('samples',len(rows),'ended',rows[-1]['timestamp'],'modes',sorted(set(a['mode_flag'] for a in rows)),
          'states',sorted(set(a['state'] for a in rows)),'last',rows[-1])
if __name__=='__main__':observe(Path(sys.argv[1]),int(sys.argv[2]))
