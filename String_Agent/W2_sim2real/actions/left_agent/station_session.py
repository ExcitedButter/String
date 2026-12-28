"""Foreground operator session. No import from the observation or replay entry point.

One narrow .13 joint test, using the SDK's native position planner. No servo stream,
no arbitrary target, no mode/state changes, no enable/reset, no retries. The operator
and the physical safeguards own stopping. Exiting Python cannot stop a sent command.
"""
from contextlib import closing, contextmanager
from dataclasses import asdict
import fcntl
from importlib.metadata import version
import math
import os
from pathlib import Path
import secrets
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import checks
from harness.io import atomic_json, now
from stream import LEFT, live_frames
from supervisor import Verify, Window, SPEED, ACC, vector, reasons
import left_compare as lc

RUNS = (checks.R / "runs").resolve()
PENDING = RUNS / ".left-j6-pending.json"


class Refused(Exception):
    pass


def require(ok, reason):
    if not ok:
        raise Refused(reason)


def local_terminal():
    return (
        sys.platform == "darwin"
        and os.geteuid() != 0
        and sys.stdin.isatty()
        and sys.stdout.isatty()
        and os.tcgetpgrp(0) == os.getpgrp()
        and os.stat("/dev/console").st_uid == os.geteuid()
        and not any(
            k in os.environ
            for k in ("SSH_CLIENT", "SSH_TTY", "SSH_CONNECTION", "CI", "H4D_RUN_DIR", "TMUX", "STY")
        )
    )


def confirm(leg):
    require(local_terminal(), "local_terminal_required")
    leg.validate()
    code = secrets.token_hex(3).upper()
    name = "去程" if leg.name == "out" else "返回本轮起点"
    phrase = "LEFT " + name + " " + code
    print(
        "真机 .13 ｜",
        name,
        " J6 %.5f° → %.5f°" % (math.degrees(leg.start[-1]), math.degrees(leg.goal[-1])),
    )
    print("本程序请求 0.1°/s，1°/s²。每段均重新校验，通信异常可能无法确认实际停止。")
    print("仅限已完成现场风险评估、确认该段轨迹和夹具扫掠空间的操作员。")
    print("须独占控制，停止其他任务，夹具空载，无人进入工作区，实体急停可用。")
    print("程序不能急停。退出或断网不能撤销已发送的动作。")
    start = time.monotonic()
    reply = input("以上均已确认且要在真机执行这一段，请在 30 秒内输入 " + phrase + " ，其他输入取消\n> ")
    require(reply == phrase and time.monotonic() - start <= 30, "cancelled")
    return time.monotonic_ns() + 15_000_000_000


@contextmanager
def channel():
    # Do not construct XArmAPI here. Its connection handshake can clear warnings.
    from xarm.core.comm import SocketPort
    from xarm.core.config.x_config import XCONF
    from xarm.core.wrapper import UxbusCmdTcp

    require(
        version("xarm-python-sdk") == "1.18.18" and XCONF.SocketConf.TCP_CONTROL_PORT == 502, "sdk"
    )
    require(checks.wired(), "wired_link")
    checks.direct.verify_neighbor(checks.settings()["left"])
    with closing(SocketPort(LEFT["ip"], 502, heartbeat=False, forbid_uds=True)) as port:
        require(port.connected and port.com.getpeername() == (LEFT["ip"], 502), "command_peer")
        cmd = UxbusCmdTcp(port)
        cmd.set_timeout(0.25)
        yield cmd


def query(fn, n, *args):
    start = time.monotonic_ns()
    values = vector(fn(*args), n + 1)
    require(
        fn.__self__.state_is_ready is True and fn.__self__.has_err_warn is False,
        "controller_status",
    )
    require(time.monotonic_ns() - start < 50_000_000 and values[0] == 0, "query_failed_or_slow")
    return values[1:]


def reduced_limits(cmd, leg):
    """Read the hardware settings. Never set or relax any constraint."""
    start = time.monotonic_ns()
    reply = cmd.get_reduced_states(79)
    require(
        time.monotonic_ns() - start < 50_000_000
        and len(reply) == 8
        and cmd.state_is_ready is True
        and cmd.has_err_warn is False,
        "reduced_query",
    )
    status, active, bounds, tcp, joint, ranges, fence, rebound = reply
    require(vector([status, active], 2) == (0, 1), "reduced_disabled")
    vector(bounds, 6)
    limits = vector(ranges, 14)
    vector([tcp, joint, fence, rebound], 4)
    # Local commissioning ceilings. These are not certified stopping ratings.
    require(0 < tcp <= 100 and SPEED <= joint <= math.radians(10), "reduced_speed")
    for i, (a, b) in enumerate(zip(leg.start, leg.goal, strict=True)):
        require(limits[2 * i] < min(a, b) and max(a, b) < limits[2 * i + 1], "reduced_range")
    return dict(tcp_max_mm_s=tcp, joint_max_rad_s=joint, joint_ranges_rad=list(limits[:12]))


def limits(cmd, leg, r):
    leg.validate()
    pose = lc.xyzr([*(v * 1000 for v in r["controller_tcp_m"]), *r["controller_tcp_rpy_rad"]])
    for i in range(5):
        q = list(leg.start) + [0.0]
        q[5] += (leg.goal[5] - q[5]) * i / 4
        require(query(cmd.is_joint_limit, 1, q) == (0,), "joint_limit")
        tcp = query(cmd.get_fk, 6, q)
        require(query(cmd.is_tcp_limit, 1, list(tcp)) == (0,), "tcp_limit")
        delta = lc.err(lc.xyzr(tcp), pose)
        require(delta["mm"] < 0.05 and delta["deg"] < 0.11, "unexpected_sweep")
        if i == 0:
            require(delta["mm"] < 0.01 and delta["deg"] < 0.01, "controller_pose")


def check_now(cmd, leg):
    require(query(cmd.get_reduced_mode, 1) == (1,), "reduced")
    require(query(cmd.get_err_code, 2) == (0, 0), "alarm")
    require(query(cmd.get_cmdnum, 1) == (0,), "queue")
    require(query(cmd.get_state, 1) == (2,), "not_ready")
    q = query(cmd.get_joint_pos, 7)
    require(q[:6] == leg.start, "changed_joints")


def dispatch(cmd, leg, frame, deadline, record, save):
    """Last gate precedes a single absolute planner request. Persist uncertainty first."""
    leg.validate()
    require(not reasons(frame) and tuple(frame["joints_rad"]) == leg.start, "changed_pose")
    require(local_terminal() and not PENDING.exists(), "operator_or_interlock")
    mark = dict(time=now(), stage=leg.name, leg=asdict(leg), status="UNKNOWN")
    atomic_json(PENDING, mark)
    record.update(status="UNKNOWN", attempted_at=now())
    save()
    try:
        require(reduced_limits(cmd, leg) == record["reduced"], "reduced_change")
        check_now(cmd, leg)
        require(local_terminal(), "terminal_changed")
        frame["_check_backlog"]()
        sent = time.monotonic_ns()
        require(sent < deadline and 0 <= sent - frame["received_ns"] < 100_000_000, "expired")
    except BaseException:
        record.update(status="NOT_SENT")
        save()
        PENDING.unlink()
        raise
    # radians, rad/s, rad/s². Seven SDK slots, Lite 6 has only six axes.
    # Do not retry, including on a read timeout, loss of focus or interruption.
    reply = cmd.move_joint([*leg.goal, 0.0], SPEED, ACC, 0.0)
    record["reply"] = list(reply)
    require(cmd.state_is_ready is True and cmd.has_err_warn is False, "uncertain_ack")
    require(vector(reply, 1) == (0,) and time.monotonic_ns() - sent < 100_000_000, "uncertain_ack")
    return sent


def execute(leg, previous, deadline, record, save):
    """Nothing in the read-only or offline path can call this routine."""
    with channel() as cmd:
        with closing(live_frames(checks.settings(), 10, strict=True)) as frames:
            window = Window(previous)
            for sample in frames:
                window.see(sample)
                require(not window.blocks, "changed_during_preflight")
                if (
                    window.batches >= 7
                    and sample["received_ns"] - window.first["received_ns"] >= 1_000_000_000
                ):
                    break
            fresh, issues = window.decide()
            require(
                not issues and fresh == leg and checks.consistency(sample)["match"], "stale_plan"
            )
            record["reduced"] = reduced_limits(cmd, leg)
            limits(cmd, leg, sample)
            require(checks.wired(), "wired_link")
            # If slow checks left data in the socket buffer, reject it.
            prior = time.monotonic_ns()
            require(prior - sample["received_ns"] < 120_000_000, "slow_preflight")
            final = next(frames)
            window.see(final)
            require(
                window.decide() == (leg, []) and final["received_ns"] > prior, "last_sample_changed"
            )
            sent = dispatch(cmd, leg, final, deadline, record, save)
            verify = Verify(leg, sent)
            for r in frames:
                state = verify.see(r)
                record["feedback"].append(
                    dict(
                        received_ns=r["received_ns"],
                        state=r["state"],
                        mode=r["mode"],
                        joints_rad=r["joints_rad"],
                        decision=state,
                        issue=verify.issue,
                    )
                )
                if state != "VERIFY":
                    break
            require(verify.state == "VERIFIED", "unverified_motion")
            require(checks.consistency(r)["match"], "post_pose")
            r["_check_backlog"]()
            require(0 <= time.monotonic_ns() - r["received_ns"] < 100_000_000, "stale_verification")
            record.update(status="VERIFIED", verified_at=now())
            save()
            PENDING.unlink()


def session(root):
    audit = dict(start=now(), ip=LEFT["ip"], status="HOLD", legs=[])

    def save():
        atomic_json(root / "session.json", audit)

    previous = None
    try:
        require(local_terminal(), "local_terminal_required")
        require(not PENDING.exists(), "unresolved_previous_request")
        for phase in ("out", "return"):
            record = dict(phase=phase, status="NOT_SENT", feedback=[])
            audit["legs"].append(record)
            review, raw, leg = checks.observe(4, previous)
            atomic_json(root / (phase + ".json"), raw, compact=True)
            record["observation"] = review
            save()
            require(
                review["decision"] == "AWAIT_LOCAL_OPERATOR"
                and leg is not None
                and leg.name == phase
                and not review["issues"],
                " ".join(review["issues"]) or "bad_plan",
            )
            record["leg"] = asdict(leg)
            deadline = confirm(leg)
            # Authorization is bound to this exact pose and this leg, never reused.
            again, raw2, rechecked = checks.observe(3, previous)
            atomic_json(root / (phase + "-recheck.json"), raw2, compact=True)
            record["recheck"] = again
            require(
                again["decision"] == "AWAIT_LOCAL_OPERATOR"
                and not again["issues"]
                and rechecked == leg,
                "observation_changed",
            )
            execute(leg, previous, deadline, record, save)
            require(record["status"] == "VERIFIED", "no_verification")
            print("已连续核对到位", phase)
            previous = leg
        audit["status"] = "COMPLETE"
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        audit["reason"] = f"{type(exc).__name__} {exc}"
        audit["status"] = "UNKNOWN" if PENDING.exists() else "HOLD"
        print(audit["status"], audit["reason"], "不重试，不自动返回。")
        if PENDING.exists():
            print("动作结果未知。保持工作区无人，现场按设备安全流程处理。")
        return 2
    finally:
        audit["finish"] = now()
        save()


def main():
    if sys.argv[1:] != ["--onsite-j6"] or not sys.flags.isolated or not local_terminal():
        print("未进入现场执行会话。常规检查请使用 左臂Agent.command。")
        return 2
    os.umask(0o077)
    os.environ["HOME"] = str(RUNS)
    with (RUNS / ".left-j6.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        root = RUNS / ("left-onsite-" + str(time.time_ns()))
        root.mkdir(mode=0o700)
        print("现场记录", root)
        return session(root)


if __name__ == "__main__":
    raise SystemExit(main())
