"""Non-actuating, fixed UFACTORY queries. No motion, mode or fault-reset API."""
from concurrent.futures import ThreadPoolExecutor
from importlib.metadata import version
import math
import os
from pathlib import Path
import sys

from ..io import atomic_json, now, read_json
from . import ROOT, direct


class KinematicsBlocked(ValueError):
    """A diagnostic response arrived, but kinematic results would be unreliable."""


def query(cmd, result, reports):
    """Standard readiness probe. Keep the state 2 requirement."""
    _query(cmd, result, reports, static=False)


def static_math(cmd, reports):
    """Perform the two fixed endpoint calculations without claiming readiness."""
    result = dict(queries=[], motion_sent=False, deployment_approved=False, execution_tested=False)
    if not reports:
        raise KinematicsBlocked("Missing reports")
    for r in reports:
        diag = r.get("diagnostics", {})
        codes = diag.get("servo_status_codes", [])
        if (r["mode"] != 0 or r["state"] not in (2, 5) or r["motor_brake_mask"] != 63
                or r["joints_rad"] != reports[0]["joints_rad"]
                or len(codes) != 6 or any(list(pair) != [0, 0] for pair in codes)
                or diag.get("target_joint_speed_rad_s") != [0] * 6 or diag.get("target_tcp_speed") != 0):
            raise KinematicsBlocked("Need stationary, consistent, fault-free position-mode reports")
    result["observed_state"] = reports[0]["state"]
    _query(cmd, result, reports, static=True)
    return result


def _query(cmd, result, reports, *, static):
    """Only call the SDK getters and solvers below. Do not open a full control session."""
    from scipy.spatial.transform import Rotation

    def read(method, size, *args, diagnostic=False):
        response = method(*args)
        # The SDK returns a valid status payload with code 1 or 2 for a
        # pending fault or warning. Never continue to solvers on these codes.
        codes = (0, 1, 2) if diagnostic else (0,)
        if (len(response) != size + 1 or response[0] not in codes
                or not all(math.isfinite(x) for x in response[1:])):
            raise ValueError(f"{method.__name__} returned {response!r}")
        result["queries"].append(dict(method=method.__name__, sdk_code=response[0]))
        return list(response[1:])

    def limited(method, target):
        flag, = read(method, 1, target)
        if flag not in (0, 1):
            raise ValueError("Invalid limit flag")
        return bool(flag)

    def difference(a, b):
        ra, rb = (Rotation.from_euler("xyz", p[3:]) for p in (a, b))
        return dict(mm=math.dist(a[:3], b[:3]), deg=math.degrees((ra.inv() * rb).magnitude()))

    def check_state():
        state, = read(cmd.get_state, 1, diagnostic=True)
        error, warning = read(cmd.get_err_code, 2, diagnostic=True)
        queue, = read(cmd.get_cmdnum, 1, diagnostic=True)
        snapshot = dict(state=state, error_code=error, warn_code=warning, cmd_num=queue)
        result.setdefault("command_channel", []).append(snapshot)
        if state == 5 and not static:
            result["state_label"] = "MODE_CHANGED"
        if (state not in ((2, 5) if static else (2,)) or error or warning or queue
                or any(q["sdk_code"] for q in result["queries"])
                or any(r[k] != v for k, v in snapshot.items() for r in reports)
                or any(r["mode"] != reports[0]["mode"] or r["motor_enable_mask"] != 63 for r in reports)):
            raise KinematicsBlocked(f"Controller status or changing reports: {snapshot}")

    check_state()
    joints = read(cmd.get_joint_states, 7, 1)[:6] + [0.0]
    if static and any(abs(x-y) > math.radians(.1) for x, y in zip(joints[:6], reports[0]["joints_rad"], strict=True)):
        raise KinematicsBlocked("Current and reported joints disagree by more than 0.1 degrees")
    pose = read(cmd.get_tcp_pose, 6)
    base = read(cmd.get_fk, 6, joints)
    result.update(measured_rad=joints[:6], reported_mm_rad=pose, fk_mm_rad=base,
                  fk_vs_report=difference(base, pose))
    wrist = joints.copy()
    wrist[5] += math.radians(0.5)
    shifted = base.copy()
    shifted[2] += 1.0
    cases = result["cases"] = {}
    for label, target in (("j6_plus_0.5_deg", read(cmd.get_fk, 6, wrist)), ("fk_z_plus_1_mm", shifted)):
        ik = read(cmd.get_ik, 7, target)[:6] + [0.0]
        solved = read(cmd.get_fk, 6, ik)
        cases[label] = dict(tcp_limit=limited(cmd.is_tcp_limit, target),
                            joint_limit=limited(cmd.is_joint_limit, ik),
                            max_ik_delta_deg=max(math.degrees(abs(x-y)) for x, y in zip(ik, joints)),
                            round_trip=difference(target, solved))
    cases["j6_plus_0.5_deg"]["requested_joint_limit"] = limited(cmd.is_joint_limit, wrist)
    check_state()


def probe_arm(device):
    from xarm.core.comm import SocketPort
    from xarm.core.config.x_config import XCONF
    from xarm.core.wrapper import UxbusCmdTcp
    from xarm.x3.report import ReportDataStructure

    result = dict(ip=device["ip"], stage="before", queries=[], status="incomplete")
    try:
        before = direct.listen(device, 10, ReportDataStructure)
        result["before"] = before[-1]
        result["stage"] = "queries"
        port = SocketPort(device["ip"], XCONF.SocketConf.TCP_CONTROL_PORT, heartbeat=False, forbid_uds=True)
        try:
            if not port.connected:
                raise ConnectionError("SDK command channel unavailable")
            query(UxbusCmdTcp(port), result, before)
        finally:
            port.close()
        result["stage"] = "after"
        after = direct.listen(device, 10, ReportDataStructure)
        result["after"] = after[-1]
        result["max_joint_spread_deg"] = max(math.degrees(max(axis)-min(axis)) for axis in
                                              zip(*(r["joints_rad"] for r in before + after)))
        fields = ("mode", "state", "cmd_num", "error_code", "warn_code", "motor_enable_mask",
                  "motor_brake_mask", "self_collision_detection", "collision_sensitivity")
        if any(r[k] != before[0][k] for r in before + after for k in fields):
            raise ValueError("Controller status changed across report windows")
        result.update(stage="done", status="queried")
    except KinematicsBlocked as error:
        result.update(stage="status", status="blocked", error=str(error))
    except Exception as error:
        result["error"] = f"{type(error).__name__}: {error}"
    return result


def probe(devices):
    direct.validate(devices)
    sdk = version("xarm-python-sdk")
    if sdk != "1.18.18":
        raise ValueError("This diagnostic uses xarm-python-sdk 1.18.18")
    started = now()
    with ThreadPoolExecutor(max_workers=2) as pool:
        arms = dict(zip(direct.SIDES, pool.map(probe_arm, (devices[s] for s in direct.SIDES))))
    return dict(started_at=started, finished_at=now(), arms=arms, sdk=sdk,
                diagnostic_replies=all(a["status"] in {"queried", "blocked"} for a in arms.values()),
                queries_completed=all(a["status"] == "queried" for a in arms.values()),
                motion_sent=False, deployment_approved=False,
                scope="Controller calculations only. No ownership, path clearance or execution test.")


def submit_probe(args):
    from ..runner import run_experiment
    root = args.directory.resolve()
    if root.exists() or root.is_relative_to(ROOT):
        raise ValueError("Select a new external run directory")
    path = args.devices.resolve(strict=True)
    direct.validate(read_json(path))
    here = Path(__file__).resolve()
    spec = dict(phase="infrastructure", question="Can each controller answer state and kinematic queries?",
                identity=dict(workflow="sim2real-check", motion_sent=False), task_revision=1,
                cwd=str(here.parents[2]), wall_timeout_s=45,
                argv=[sys.executable, "-B", "-m", "harness.sim2real.probe", str(path)],
                files=[dict(path=str(p), role="code") for p in (here, here.with_name("direct.py"))] +
                      [dict(path=str(path), role="devices")],
                expected_outputs=[dict(path="check.json", format="json", required_keys=["arms", "queries_completed"],
                                       required_values=dict(motion_sent=False, deployment_approved=False,
                                                            diagnostic_replies=True))])
    run = run_experiment(spec, root)
    summary = dict(status=run["status"], directory=str(root))
    if (root / "check.json").exists():
        result = read_json(root / "check.json")
        if run["status"] == "completed" and not result["queries_completed"]:
            summary["status"] = "blocked"
        summary["arms"] = {s: {k: a[k] for k in ("stage", "status", "error", "cases") if k in a}
                           for s, a in result["arms"].items()}
    elif run["status"] != "completed":
        summary["stderr"] = (root / "stderr.log").read_text()[-900:]
    return summary, int(summary["status"] != "completed")


if __name__ == "__main__":
    root = Path(os.environ["H4D_RUN_DIR"])
    os.environ["HOME"] = str(root)
    atomic_json(root / "check.json", probe(read_json(Path(sys.argv[1]))))
