#!/bin/bash
# 双臂只读监看。保留此文件与当前项目的相对位置。
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
export SW_OUT="$(cd -P "$HERE/real_robot/runs/.." && pwd)"
export H4D_PYTHON="$HERE/environment/python-env/bin/python"
export PYTHONNOUSERSITE=1
cd "$HERE/../.."
if [[ ! -x "$H4D_PYTHON" || ! -r "$HERE/environment/robot-station.json" || ! -r String_Agent/harness/sim2real/monitor.py ]]; then
    echo "缺少桌面的 string、站点清单或当前项目里的 Python 环境。未连接设备。"
    exit 1
fi
exec "$H4D_PYTHON" -I -B -u - "$HERE/environment/robot-station.json" <<'PY'
import datetime, json, os, pathlib, signal, subprocess, sys, time, uuid
from pathlib import Path

root = Path(os.environ["SW_OUT"]) / "probe" / ("monitor-" + datetime.datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6])
args = ["/bin/bash", "String_Agent/harness.sh", "sim2real-read", sys.argv[1], str(root), "--monitor-seconds", "15"]
env = dict(os.environ)
env.pop("PYTHONPATH", None)
proc = subprocess.Popen(args, env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
tty = sys.stdout.isatty()
def row(data, key, label):
    record = data.get("arms", {}).get(key, {})
    if "received" not in record:
        return f"{label}   等待报告"
    age = max(0, time.monotonic() - record["received"]) * 1000
    status = "结束" if not data.get("running") else "间隔偏长" if age > 100 else "已收数据"
    state = {2: "待机", 4: "停止", 5: "状态变更，未就绪"}.get(record["state"], "需核对")
    summary = (f"{label}   {state} ({record['state']})   队列 {record['queue']:2d}   共 {record['reports']:4d} 帧   "
               f"距收包 {age:6.0f} ms   {status}")
    t = record.get("startup")
    if not t:
        return summary+"\n       无初始工具参数"
    collision = "开" if t["self_collision_detection"] else "关"
    offset = "全零" if not any(t["tcp_offset_mm_rad"]) else "非零，需核对"
    return (summary+f"\n       初始配置   负载 {t['tcp_payload_kg']:.3f} kg   TCP 偏移{offset}   "
            f"自碰撞检测{collision}   碰撞灵敏度 {t['collision_sensitivity']}")
def stop():
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)
def interrupt(*args):
    raise KeyboardInterrupt
signal.signal(signal.SIGTERM, interrupt)
signal.signal(signal.SIGHUP, interrupt)
try:
    print("Lite6  双臂只读监看    正在核对两臂身份…")
    while proc.poll() is None:
        try:
            data = json.loads((root / "live.json").read_text())
        except FileNotFoundError:
            time.sleep(0.1)
            continue
        screen = ["Lite6  双臂只读监看    15 秒    不发送动作",
                  row(data, "left", "左臂"), row(data, "right", "右臂"),
                  "超过 100 ms 提示间隔偏长。只表示 Mac 收包时间，不能用于判断运动安全。"]
        print(("\033[2J\033[H" if tty else "")+"\n".join(screen))
        time.sleep(0.1 if tty else 1)
    details = proc.stdout.read()
    if proc.returncode:
        print("监看未完成。请查看本次记录。", root, details[-900:])
        sys.exit(1)
    result = json.loads((root / "monitor.json").read_text())
    print("\n本次监看已结束，连接已关闭。")
    for key, name in [("left","左臂"),("right","右臂")]:
        s = result["arms"][key]
        print(f"{name}   {s['reports_per_s']:.1f} 帧/秒   最长间隔 {s['gap_max_ms']:.0f} ms   超过 100 ms 共 {s['gaps_over_100ms']} 次")
    print("记录保存在", root / "monitor.json")
except KeyboardInterrupt:
    print("已结束本机监看。")
finally:
    stop()
PY
