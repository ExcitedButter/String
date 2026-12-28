"""Read two UFACTORY report streams on macOS. No connection to the command port."""
from concurrent.futures import ThreadPoolExecutor
import ipaddress
import math
import os
from pathlib import Path
import re
import socket
import subprocess
import time

from ..io import atomic_json, now, read_json
from . import ROOT

PORT = 30002
SIDES = ("left", "right")


def validate(cfg):
    if set(cfg) != {"host", "camera", *SIDES}:
        raise ValueError("Specify exactly the computer, camera, left and right arms")
    for item in cfg.values():
        addr = ipaddress.IPv4Address(item["ip"])
        if not addr.is_private or addr.is_loopback or addr.is_link_local or addr.is_unspecified:
            raise ValueError("Use literal private LAN addresses")
        if not re.fullmatch(r"(?:[0-9a-f]{2}:){5}[0-9a-f]{2}", item["mac"]):
            raise ValueError("Use a six-octet lowercase MAC address")
    for key in ("ip", "mac"):
        if len({dev[key] for dev in cfg.values()}) != 4:
            raise ValueError("Device identities must be distinct")


def verify_neighbor(item):
    address = item["ip"]
    # A ping refreshes the local neighbor cache. ICMP replies are optional.
    subprocess.run(["/sbin/ping", "-c", "1", "-W", "1200", address], timeout=4,
                   capture_output=True, check=False)
    arp = subprocess.run(["/usr/sbin/arp", "-n", address], timeout=3, check=True,
                         text=True, capture_output=True).stdout
    matches = re.findall(r" at ((?:[0-9a-fA-F]{1,2}:){5}[0-9a-fA-F]{1,2}) on ", arp)
    if len(matches) != 1 or ":".join(x.zfill(2) for x in matches[0].lower().split(":")) != item["mac"]:
        raise ValueError(f"Local network identity mismatch for {address}")


def decode(packet, decoder):
    if len(packet) < 317 or len(packet) > 2048 or len(packet) != int.from_bytes(packet[:4], "big"):
        raise ValueError("Incomplete or unsupported rich report")
    decoder.update(packet)
    if decoder.robot_axis != 6 or decoder.robot_type != 9 or decoder.mode > 11 or decoder.state > 9:
        raise ValueError("Unexpected robot type, axis count or state")
    if packet[314] != 0 or packet[315] not in (0, 1):
        raise ValueError("Expected a physical arm and a known self-collision flag")
    pose = decoder.actual_tcp_pose
    q = decoder.actual_joint_angle[:6]
    payload = decoder.tcp_payload
    if len(payload) != 4 or not all(math.isfinite(v) for v in payload) or payload[0] < 0:
        raise ValueError("Invalid TCP payload")
    if not all(math.isfinite(x) for x in [*pose, *q, *decoder.world_offset, *decoder.tcp_offset]):
        raise ValueError("Nonfinite telemetry")
    # Older firmware ends the packet earlier. Do not promote padding or
    # fields retained from a longer packet to measurements.
    extra = {"report_bytes": len(packet)}
    for key in ("servo_status_codes", "tgpio_status_codes", "tgpio_reset_enable",
                "gravity_direction", "collision_tool_params", "target_tcp_speed",
                "cgpio_module_status", "cgpio_module_error_code", "cgpio_alarm_code",
                "is_reduced_mode", "is_fence_mode", "is_collision_rebound"):
        field = getattr(type(decoder), "_" + key, None)
        if field is not None and field.offset + field.size <= len(packet):
            value = getattr(decoder, key)
            if key in ("gravity_direction","collision_tool_params") and not all(map(math.isfinite, value)):
                raise ValueError("Invalid installation or tool geometry report")
            if key == "target_tcp_speed" and not math.isfinite(value):
                raise ValueError("Nonfinite target speed")
            extra[key] = value[:6] if key == "servo_status_codes" else value
    # The rich stream reserves a seventh slot on a six-axis Lite6.
    # Use the raw field lengths so a short frame cannot reuse a stale value.
    # Voltage is in hundredths of a volt on the wire (big-endian uint16).
    for field_name, output_name, divisor in (
            ("temperatures", "joint_temperatures_c", 1),
            ("target_joint_speed", "target_joint_speed_rad_s", 1),
            ("joint_voltages", "joint_voltages_v", 100),
            ("joint_currents", "joint_currents_a", 1)):
        field = getattr(type(decoder), "_" + field_name, None)
        if field is None or field.offset + field.size > len(packet):
            continue
        values = list(getattr(decoder, field_name))[:6]
        if len(values) != 6 or not all(math.isfinite(x) for x in values):
            raise ValueError("Invalid joint telemetry for " + field_name)
        extra[output_name] = [v / divisor for v in values] if divisor != 1 else values
    if len(packet) >= 495:
        bits = {"is_reduced_mode": bool(packet[494] & 1), "is_fence_mode": bool(packet[494] & 2)}
        extra["config_mode_bits"] = bits
        if len(packet) >= 574:
            extra["mode_flags_agree"] = (packet[495] in (0,1) and packet[572] in (0,1)
                                         and all(extra.get(k) == v for k,v in bits.items()))
            if not extra["mode_flags_agree"]:
                # Never display an inconsistent mode as reliably off or on.
                extra["extended_mode_bytes"] = [packet[495], packet[572]]
                extra.update(dict.fromkeys(bits))
        else:
            extra.update(bits)
    # Do not start a monitor, change serial settings, or query the tool.
    # The SDK decodes the complete optional device block only at 587 bytes.
    version = re.fullmatch(r"v?(\d+)\.(\d+)\.(\d+)", decoder.version)
    if (len(packet) >= 587 and hasattr(type(decoder), "_monitor_device_current")
            and version and tuple(map(int, version.groups())) >= (2,7,100)):
        extra["tool_monitor_raw"] = {
            key: getattr(decoder, "monitor_device_" + key)
            for key in ("type", "state", "pos", "speed", "current")}
    return dict(axes=6, robot_type=decoder.robot_type, firmware=decoder.version,
                state=decoder.state, mode=decoder.mode, cmd_num=decoder.cmd_num,
                error_code=decoder.error_code, warn_code=decoder.warn_code,
                motor_enable_mask=decoder.motor_enable_status, motor_brake_mask=decoder.motor_brake_status,
                self_collision_detection=decoder.is_collision_detection,
                collision_sensitivity=decoder.collision_sens, joints_rad=q,
                tcp_payload_kg=payload[0], tcp_center_of_mass_raw=payload[1:],
                collision_tool_type=decoder.collision_tool_type,
                controller_tcp_m=[x*.001 for x in pose[:3]], controller_tcp_rpy_rad=pose[3:],
                world_offset_mm_rad=decoder.world_offset, tcp_offset_mm_rad=decoder.tcp_offset,
                diagnostics=extra)


def listen(device, count, report_class):
    verify_neighbor(device)
    rows = []
    decoder = report_class.create(PORT, is_radian=True)
    with socket.create_connection((device["ip"], PORT), timeout=4) as conn, conn.makefile("rb") as stream:
        for _ in range(count):
            head = stream.read(4)
            size = int.from_bytes(head, "big")
            if len(head) != 4 or not 317 <= size <= 2048:
                raise ValueError("Invalid report size")
            raw = head + stream.read(size - 4)
            stamp = time.monotonic_ns()
            rows.append(dict(received_ns=stamp, **decode(raw, decoder)))
    return rows


def capture(devices, count):
    from xarm.x3.report import ReportDataStructure
    validate(devices)
    if not 1 <= count <= 500:
        raise ValueError("Request 1 to 500 reports per arm")
    started = now()
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {s: pool.submit(listen, devices[s], count, ReportDataStructure) for s in SIDES}
        arms = {s: job.result() for s, job in jobs.items()}
    return dict(started_at=started, finished_at=now(), arms=arms, reports_per_arm=count,
                hardware_commands=False, deployment_approved=False, port=PORT,
                clock="Mac monotonic receive times. Separate arm clocks, no synchronized source time.",
                frame="Controller-specific Cartesian frames. No world registration applied.")


def submit_capture(args):
    import sys
    from ..runner import run_experiment
    root = args.directory.resolve()
    if root.exists() or root.is_relative_to(ROOT):
        raise ValueError("Select a new external run directory")
    path = args.devices.resolve(strict=True)
    validate(read_json(path))
    if getattr(args, "monitor_seconds", None) is not None:
        from .monitor import submit_monitor
        return submit_monitor(path, root, args.monitor_seconds)
    if not 1 <= args.samples <= 500:
        raise ValueError("Request 1 to 500 reports per arm")
    here = Path(__file__).resolve()
    spec = dict(phase="infrastructure", question="What state does each physical arm report?",
                identity=dict(workflow="sim2real-read", hardware_commands=False), task_revision=1,
                cwd=str(here.parents[2]), wall_timeout_s=35 + args.samples * 0.3,
                argv=[sys.executable, "-B", "-m", "harness.sim2real.direct", str(path), str(args.samples)],
                files=[dict(path=str(here), role="code"), dict(path=str(path), role="devices")],
                expected_outputs=[dict(path="arms.json", format="json", required_keys=["arms", "clock"],
                                       required_values={"hardware_commands": False,
                                                        "deployment_approved": False,
                                                        "reports_per_arm": args.samples})])
    run = run_experiment(spec, root)
    if run["status"] != "completed":
        return dict(status=run["status"], directory=str(root), stderr=(root / "stderr.log").read_text()[-900:]), 1
    result = read_json(root / "arms.json")
    return dict(status="completed", directory=str(root), hardware_commands=False,
                latest={s: result["arms"][s][-1] for s in SIDES}), 0


if __name__ == "__main__":
    import sys
    root = Path(os.environ["H4D_RUN_DIR"])
    # The vendor logger creates a directory on import. Keep it in this run.
    os.environ["HOME"] = str(root)
    atomic_json(root / "arms.json", capture(read_json(sys.argv[1]), int(sys.argv[2])))
