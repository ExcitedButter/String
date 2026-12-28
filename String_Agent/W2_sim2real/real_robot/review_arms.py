"""Summarize completed passive runs. Offline, no control API."""
from pathlib import Path
from datetime import datetime
import json, sys, hashlib, math

def source(folder,name,port):
    raw=(folder/name).read_bytes()
    digest=hashlib.sha256(raw).hexdigest()
    run=json.loads((folder/'run.json').read_bytes())
    doc=json.loads(raw)
    if (run['status']!='completed' or run['identity']['hardware_commands'] is not False
        or not any(Path(x['path']).name==name and x['sha256']==digest for x in run['outputs'])
        or doc['port']!=port or doc['hardware_commands'] is not False or doc['deployment_approved'] is not False):
        raise ValueError("不是完整的只读采集记录")
    return doc,digest

def unique(vals):
    out=[]
    for val in vals:
        if val not in out:out.append(val)
    return out

def summarize(fast,rich):
    m,h1=source(fast,'monitor.json',30003)
    r,h2=source(rich,'arms.json',30002)
    if not (datetime.fromisoformat(m['finished_at']) <= datetime.fromisoformat(r['started_at'])):
        raise ValueError("请依次提供高速、详细反馈两次采集")
    result=dict(hardware_commands=False,deployment_approved=False,settings_changed=False,
                fast_utc=[m['started_at'],m['finished_at']],detail_utc=[r['started_at'],r['finished_at']],
                fast_sha256=h1,detail_sha256=h2,arms={},scope='Separate receive windows. No physical test or safety clearance.')
    for side in ('left','right'):
        f=m['arms'][side]
        rows=r['arms'][side]
        if len(rows)!=r['reports_per_arm'] or not rows or any(x['axes']!=6 or x['robot_type']!=9 for x in rows):
            raise ValueError("双臂报告不完整")
        def axis_range(key):
            vectors=[row['diagnostics'].get(key) for row in rows]
            if not all(isinstance(v,list) and len(v)==6 and all(math.isfinite(i) for i in v) for v in vectors):
                return None
            return [[round(min(a),6),round(max(a),6)] for a in zip(*vectors)]
        props=('state','mode','cmd_num','error_code','warn_code','self_collision_detection','collision_sensitivity',
               'tcp_payload_kg','tcp_offset_mm_rad','tcp_center_of_mass_raw','collision_tool_type',
               'motor_enable_mask','motor_brake_mask','firmware')
        dkeys=('servo_status_codes','tgpio_status_codes','cgpio_module_error_code','is_reduced_mode','is_fence_mode')
        detail={key:unique(x[key] for x in rows) for key in props}
        detail.update({key:unique(x['diagnostics'].get(key) for x in rows) for key in dkeys})
        result["arms"][side]=dict(rich_frames=len(rows),observed_values=detail,
              changed_from_monitor_start=[key for key in props if any(x[key]!=f['startup_rich'][key] for x in rows)],
              joint_spans_deg=[round(math.degrees(max(a)-min(a)),7) for a in zip(*(r['joints_rad'] for r in rows))],
              axis_ranges={key:axis_range(key) for key in ('joint_temperatures_c','joint_voltages_v','joint_currents_a','target_joint_speed_rad_s')},
              fast={key:f[key] for key in ('elapsed_s','reports','reports_per_s','gap_max_ms','gap_p95_ms','gaps_over_100ms','mode_state_queue')})
    return result

def render(out):
    def local(s):return datetime.fromisoformat(s).astimezone().strftime('%Y-%m-%d %H:%M:%S %Z')
    def timerange(key):return ' 至 '.join(local(t) for t in out[key])
    L=['# Lite 6 双臂只读复查','',f"高速反馈采集于 {timerange('fast_utc')}。",f"详细反馈采集于 {timerange('detail_utc')}。两次采集分开进行，未发送动作或更改设置。",'',
       '| 检查项 | 左臂 .13 | 右臂 .14 |','|---|---:|---:|']
    def row(title,fn):L.append('| '+title+' | '+' | '.join(str(fn(out['arms'][s])) for s in ('left','right'))+' |')
    for title,key in [('高速帧数','reports'),('Mac 最长完整收包间隔（毫秒）','gap_max_ms'),('完整收包间隔超过 100 毫秒的次数','gaps_over_100ms')]:
        row(title,lambda a:a['fast'][key])
    row('详细帧数',lambda a:a['rich_frames'])
    for title,key in [('状态码','state'),('队列长度','cmd_num'),('控制器错误码','error_code'),('警告码','warn_code'),
                      ('自碰撞检测','self_collision_detection'),('碰撞灵敏度','collision_sensitivity'),('配置负载（kg）','tcp_payload_kg')]:
        row(title,lambda a:'、'.join(('开' if x else '关') if type(x)==bool else str(x) for x in a['observed_values'][key]))
    row('单关节最大角度变化（度）',lambda a:max(a['joint_spans_deg']))
    row('伺服状态码',lambda a:'均为零' if a['observed_values']['servo_status_codes']==[[[0,0]]*6] else '缺失或变化，查看原始记录')
    L+=['','状态 5 表示设置发生变化后控制器未就绪，单凭该码查不出具体改动。状态 2 表示控制器就绪，仍需核实夹具、现场空间和控制权。自碰撞开关与碰撞灵敏度是两个独立设置。','','## 每个关节的报告范围','',
        '| 关节 | 温度（°C） | 电压（V） | 电流（A） | 目标速度（rad/s） |','|---|---:|---:|---:|---:|']
    def fmt(x):
        if x is None:return '无数据'
        return ' 至 '.join(f'{v:g}' if v else '0' for v in unique(x))
    for side,name in [('left','左'),('right','右')]:
        ar=out['arms'][side]['axis_ranges']
        for i in range(6):L.append(f'| {name} J{i+1} | '+' | '.join(fmt(v[i] if v else None) for v in ar.values())+' |')
    L+=['','电流正负与方向有关。静态电流不能直接换算成夹具重量。目标速度来自控制器设定值。收包间隔为 Mac 本地两次读到完整报告的时间差，不能确定单向延迟，也不能验证急停反应时间。','','## 试动前的核对顺序','',
        '1. 在 Studio 只读核对两臂各自的安装方向、碰撞保护和 TCP 负载。查看左臂变为状态 5 前是否有配置变化。保留现有配置，避免直接复位或恢复初始位。','2. 核实与原装夹具、白色指尖和连接件对应的总质量和重心。当前为定制安装，勿启动要求水平安装且会自行运动的自动负载辨识。','3. 在现场人员核实控制权、急停和运动空间后，由现场操作员按厂家调试流程逐臂验证。只读复查本身不能批准运动。','',
        '参见 [状态码说明](https://docs.ufactory.cc/zhHans/user_manual/ufactoryStudio/10.motion_mode_and_state.html)、[负载与保护](https://docs.ufactory.cc/zhHans/user_manual/ufactoryStudio/7.settings.html)和[反馈字段](https://docs.supportarticle.ufactory.cc/support_articles/developer/firmware/data-description-of-tcp-port.html)。','']
    return '\n'.join(L)

if __name__=='__main__':
    fast,rich,dest=map(Path,sys.argv[1:])
    report=summarize(fast,rich)
    text=render(report)
    dest.mkdir(mode=0o700,parents=True,exist_ok=False)
    (dest/'review.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    (dest/'复查结果.md').write_text(text)
    print(text.split('## 每个关节')[0])
    print('完整结果已保存至',dest)
