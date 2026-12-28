"""Local optical review. Display the archived JPEG as is, with a separate overlay."""
import base64, hashlib, json, sys
from datetime import datetime,timezone,timedelta
from pathlib import Path

def make(folder):
    report=json.loads((folder/'review.json').read_bytes())
    scene=report['scene']
    raw=(folder/'overview.jpg').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=scene['frame_sha256'] or report['hardware_commands'] is not False:
        raise ValueError('unverified frame')
    jpeg=base64.b64encode(raw).decode()
    markers=notes=''
    for i,row in enumerate(scene['main_view_loops'],1):
        x,y=row['image_center_px']
        w,h=row['inner_bbox_px']
        markers+=f'<g transform="translate({x},{y})"><circle r="8" stroke="#76ffe4" stroke-width=".65" fill="none"/><path stroke="#76ffe4" stroke-width=".55" d="M0 8v9"/><circle cy="20" r="4" fill="#76ffe4"/><text y="21.5" font-size="4.5" text-anchor="middle" font-weight="700" fill="#09261f">{i}</text></g>'
        notes+=f'<span><b>{i}</b> {row["repeat_frames"]} / {scene["counts"]["S0/cama"]} 帧 · 内孔约 {w:g} × {h:g} 像素</span>'
    def arm(s,title):
        a=report['arms'][s]
        r=a['last']
        status={2:'就绪',5:'设置变更后未就绪'}.get(r['state'],'待核对')
        return f"""<article><small>{title} · {a['frames']} 帧</small>
        <h3>{status}</h3><p>状态 {r['state']}　模式 {r['mode']}　错误 {r['error_code']}</p>
        <p>设置负载 {r['tcp_payload_kg']:.3f} kg　TCP Z 偏移 {r['tcp_offset_mm_rad'][2]:.1f} mm</p>
        <p>工具外形代码 {r['collision_tool_type']}　碰撞灵敏度 {r['collision_sensitivity']}</p></article>"""
    scope=report.get("scope","dual")
    if scope not in ("left","dual") or report['decision']!='HOLD':
        raise ValueError("Unsupported review scope")
    single=scope=='left'
    name="左臂" if single else "双臂"
    cards=arm('left','左臂 · .13')
    if single:
        message="未确认哪支管身可以夹持，也没有相机到左臂基座的实测标定。还需核对白色夹指与邻管的间隙，以及实际夹持反馈。"
        note="检查只使用左臂状态，工作区内的其他设备仍需避让。"
        if "left.missing_tool_monitor" in report["issues"]:
            cards+='<article><small>左侧夹具</small><h3>缺少夹持反馈</h3><p>本批状态报文无法确认夹指间距、夹紧力或是否夹住物体。</p><p>报告接收最大间隔 {:.0f} ms</p></article>'.format(report['arms']['left']['max_report_gap_ms'])
    else:
        cards+=arm('right','右臂 · .14')
        message="尚未把单支管的位置标定到两个机械臂基座。两侧的夹持反馈与邻管间隙仍需核实。"
        note="历史双臂复核。"
    label=datetime.fromtimestamp(scene['log_time_ns']/1e9,timezone(timedelta(hours=-8))).strftime('%Y-%m-%d %H:%M:%S')
    ts=datetime.fromisoformat(report['started_at']).astimezone(timezone(timedelta(hours=-8))).strftime('%H:%M:%S')
    return f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src data:; style-src 'unsafe-inline'">
    <title>W2 · {name}与空练习管</title>
    <style>
    *{{box-sizing:border-box}}body{{background:#f0f4f3;color:#152e2b;font:16px/1.6 system-ui,sans-serif;margin:0}}
    main{{max-width:920px;margin:auto;padding:32px 18px}}header,.legend{{display:flex;justify-content:space-between;align-items:center;gap:14px;flex-wrap:wrap}}
    small{{color:#40635d;letter-spacing:.05em;font-weight:600}}h1,h3{{margin:4px 0}}h1{{font-size:clamp(24px,4vw,34px)}}h3{{font-size:21px}}p{{margin:.4em 0}}
    .hold{{background:#ffe9bc;color:#704014;padding:6px 14px;font:bold 15px system-ui;border-radius:7px}}
    section,article{{background:white;border-radius:14px;padding:18px;margin-top:16px;border:1px solid #dee5e3}}input{{accent-color:#166955}}
    label{{cursor:pointer;margin-right:12px}}svg{{background:#182522;display:block;width:100%;margin:16px 0;border-radius:8px}}
    .wide,#wide:checked~.zoom,#labels:not(:checked)~svg .markers{{display:none}}#wide:checked~.wide{{display:block}}
    .legend b{{background:#76ffe4;border-radius:50%;padding:2px 8px;margin-right:4px}}.legend,p{{font-size:15px}}.dual{{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,305px),1fr));gap:12px}}footer{{color:#465b57;margin-top:18px;font-size:14px}}a{{color:#165e52}}
    </style><main><header><div><small>W2　/　{name}抓取复核　·　录像回放</small><h1>橙色管架上的环形轮廓</h1></div>
    <div class="hold">HOLD　未执行抓取</div></header>
    <p>编号只标记重复出现的图像特征。管口、管盖和架孔都可能形成小环，尚未确定抓取目标。</p>
    <section>
    <input type="radio" name="scale" id="zoom" checked><label for="zoom">管架放大</label>
    <input type="radio" name="scale" id="wide"><label for="wide">工作台全景</label>
    <input type="checkbox" id="labels" checked><label for="labels">显示标记</label>
    <svg class="zoom" viewBox="602 306 229 109" role="img" aria-label="固定相机 A 的管架区域"><defs><image id="raw" width="1280" height="800" href="data:image/jpeg;base64,{jpeg}"/></defs><use href="#raw"/><g class="markers">{markers}</g></svg>
    <svg class="wide" viewBox="0 0 1280 800" role="img" aria-label="工作台全景"><use href="#raw"/><g class="markers"><rect x="602" y="306" width="229" height="109" stroke="#76ffe4" stroke-width="3" fill="none"/>{markers}</g></svg>
    <div class="legend">{notes}</div>
    <p>主视角 A · {label} PST · 原帧 {scene['frame_seq']}。四路合计 {sum(scene['counts'].values())} 帧，{scene['matched_keys']} 组序号与相机时间戳一致。相机与手臂未同步。</p></section>
    <div class="dual">{cards}</div>
    <section><h3>为什么这次停在观察</h3><p>{message}</p>
    <p>{note}未生成抓点或下发动作，没有后台自动重试。</p></section>
    <footer>{name}数据采于 {ts} PST 起的独立观测。此页使用本地录像，不能控制机器人。状态码释义见
    <a href="https://docs.supportarticle.ufactory.cc/zhHans/support_articles/developer/robot-state-and-mode-explanation.html">UFACTORY 官方说明</a>。</footer></main></html>"""

if __name__=='__main__':
    Path(sys.argv[2]).write_text(make(Path(sys.argv[1])),encoding='utf8')
