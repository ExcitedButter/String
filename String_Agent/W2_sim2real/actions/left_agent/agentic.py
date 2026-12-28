"""Read-only entry point. Runs through STRING's experiment runner."""
from pathlib import Path
from datetime import datetime
import argparse
import sys
import os

HERE = Path(__file__).resolve().parent
W = HERE.parents[1]
sys.path[:0] = [str(HERE), str(W.parent)]
from harness.io import read_json, atomic_json, now
from harness.runner import run_experiment, inspect_run
from harness.sim2real import direct
import checks
import rehearsal

FLAGS = dict(
    motion_sent=False, settings_changed=False, deployment_approved=False, execution_tested=False
)
LABELS = {
    "velocity": "静态检查期间有非零目标速度",
    "motor": "电机或制动状态异常",
    "controller": "控制器型号、固件或反馈格式不符",
    "queue": "控制器指令队列非空",
    "gripper_model": "末端外形模型不符",
    "mount": "安装方向或坐标系变化",
    "servo": "伺服或控制器诊断异常",
    "speed_range": "速度或加速度范围不符",
    "clock": "反馈时间戳异常",
    "return_origin": "去程终点未保持",
    "pending": "存在结果未知的上一条请求，需现场核查",
    "mode": "当前模式与位置动作不匹配",
    "reduced": "控制器未确认缩减模式",
    "rich_gap": "详细反馈出现空档",
    "wired_link": "未确认直连的以太网接口",
    "fast_gap": "快速反馈出现空档",
    "not_ready": "控制器未就绪",
    "batched_or_late": "反馈延迟或成批到达",
    "kinematics": "本机与控制器位姿计算不一致",
    "short_window": "独立反馈不足",
    "alarm": "报警或警告",
    "pose": "超出测试姿态范围",
    "start_window": "J6 起点与测试区间不符",
    "pose_changed": "静态检查期间姿态改变",
    "fast_changed": "快速反馈显示队列、模式、状态或姿态改变",
    "invalid_report": "反馈数据无效",
    "payload": "负载配置与记录不符",
    "tcp": "TCP 偏移改变",
    "collision": "碰撞保护不符合本次检查要求",
}


def worker(mode, seconds):
    root = Path(os.environ["H4D_RUN_DIR"])
    os.environ["HOME"] = str(root)
    out = dict(started_at=now(), mode=mode, completed=False, decision="HOLD", **FLAGS)
    try:
        out["simulation"] = rehearsal.suite()
        if mode == "observe":
            summary, raw, _ = checks.observe(seconds)
            out.update(observation=summary, decision=summary["decision"])
            atomic_json(root / "observations.json", raw, compact=True)
        else:
            out["decision"] = "SIMULATION_ONLY"
        out["completed"] = True
    except (Exception, KeyboardInterrupt) as exc:
        out.update(error=f"{type(exc).__name__}: {exc}", decision="HOLD")
        raise
    finally:
        out["finished_at"] = now()
        atomic_json(root / "agent.json", out)


def launch(mode, seconds):
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    if mode == "simulate" and os.environ.get("SW_OUT"):
        folder = Path(os.environ["SW_OUT"]).expanduser().resolve()
        if folder.is_relative_to(W.parent.parent):
            raise ValueError("SW_OUT must be outside the checkout")
        folder.mkdir(parents=True, exist_ok=True)
    else:
        folder = (W / "real_robot/runs").resolve(strict=True)
    root = folder / ("left-supervisor-" + stamp)
    files = [
        HERE / (n + ".py")
        for n in (
            "agentic",
            "supervisor",
            "checks",
            "stream",
            "rehearsal",
            "offset_review",
            "policy",
        )
    ]
    files += [
        HERE.parent / "dual_agent/dual_replay.py",
        Path(direct.__file__),
        Path(checks.model.arm_model.__file__),
        W / "real_robot/left_compare.py",
        W / "real_robot/left_trace.py",
    ]
    expected = [
        dict(
            path="agent.json",
            format="json",
            required_keys=["decision", "simulation"],
            required_values=dict(completed=True, **FLAGS),
        )
    ]
    inputs = []
    if mode == "observe":
        inputs = [checks.ARM, checks.MATH, checks.DEVICES, checks.PROFILE]
        expected.append(
            dict(path="observations.json", format="json", required_keys=["before", "after", "fast"])
        )
    spec = dict(
        phase="infrastructure",
        task_revision=2,
        question="Which state does the left J6 supervisor select?",
        identity=dict(workflow="left-supervisor", mode=mode, **FLAGS),
        cwd=str(W.parent),
        wall_timeout_s=seconds + 50,
        argv=[
            sys.executable,
            "-I",
            "-B",
            str(Path(__file__).resolve()),
            mode,
            "--seconds",
            str(seconds),
            "--worker",
        ],
        files=[dict(path=str(f), role="code") for f in files]
        + [dict(path=str(f), role="input") for f in inputs],
        expected_outputs=expected,
    )
    print("左臂 .13 ｜只读观察与仿真" if inputs else "离线仿真 ｜不连接设备", flush=True)
    print("记录目录", root, flush=True)
    run_experiment(spec, root)
    receipt = inspect_run(root)
    if receipt["status"] != "completed":
        reason = (
            read_json(root / "agent.json").get("error")
            if (root / "agent.json").exists()
            else "查看 stderr.log"
        )
        print("HOLD · 记录未完成", reason, flush=True)
        return 1
    data = read_json(root / "agent.json")
    print("离线自检", len(data["simulation"]), "项符合预期。实机动作 0")
    if inputs:
        a = data["observation"]
        s = a["last"]
        print(
            "状态",
            s["state"],
            "模式",
            s["mode"],
            "报警",
            s["error_code"],
            s["warn_code"],
            "队列",
            s["cmd_num"],
        )
        print("快报", a["fast"]["frame_count"], "帧，最长间隔", round(a["fast"]["gap_max_ms"], 1), "毫秒")
        print(
            "负载",
            round(s["tcp_payload_kg"], 4),
            "kg，TCP Z",
            round(s["tcp_offset_mm_rad"][2], 3),
            "mm",
        )
        print("策略", a["decision"])
        for i in a["issues"]:
            print(" ·", LABELS.get(i, i))
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(allow_abbrev=False)
    p.add_argument("mode", nargs="?", choices=("simulate", "observe"), default="simulate")
    p.add_argument("--seconds", type=int, default=8, choices=range(3, 61), metavar="3..60")
    p.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    a = p.parse_args()
    if a.worker:
        worker(a.mode, a.seconds)
    else:
        raise SystemExit(launch(a.mode, a.seconds))
