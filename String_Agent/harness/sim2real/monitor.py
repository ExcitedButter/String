"""Passive Lite6 telemetry. No writes to either arm, no control channel."""
from concurrent.futures import ThreadPoolExecutor
import math
import os
from pathlib import Path
import socket
import sys
from threading import Event
import time

from ..io import atomic_json, now, read_json
from .direct import SIDES, listen, validate

FAST_PORT = 30003
FRAME_BYTES = 135  # Full 30003 report observed on the target firmware
DISPLAY_GAP_MS = 100


def check_duration(seconds):
    if type(seconds) is not int or not 1 <= seconds <= 120:
        raise ValueError("Set --monitor-seconds to an integer from 1 to 120")


def unpack(buffer, decoder):
    """Keep incomplete TCP frames between reads. Account for coalesced frames."""
    count = 0
    latest = None
    states = set()
    while len(buffer) >= 4:
        if int.from_bytes(buffer[:4], "big") != FRAME_BYTES:
            raise ValueError("Unsupported fast report length")
        if len(buffer) < FRAME_BYTES:
            break
        decoder.update(bytes(buffer[:FRAME_BYTES]))
        del buffer[:FRAME_BYTES]
        joints = decoder.actual_joint_angle[:6]
        if (decoder.mode > 11 or decoder.state > 9 or len(joints) != 6
                or not all(math.isfinite(q) for q in joints)):
            raise ValueError("Invalid fast report")
        states.add((decoder.mode, decoder.state, decoder.cmd_num))
        latest = dict(mode=decoder.mode, state=decoder.state, queue=decoder.cmd_num,
                      joints_rad=joints)
        count += 1
    return count, latest, states


def observe(device, seconds, publish, report_class, cancel):
    # Validate the controller type and physical-device flag via a rich report.
    rich = listen(device, 1, report_class)[0]
    startup = {k: rich[k] for k in ("received_ns", "tcp_payload_kg", "tcp_center_of_mass_raw",
                                    "tcp_offset_mm_rad", "collision_tool_type", "collision_sensitivity",
                                    "self_collision_detection", "warn_code", "error_code")}
    decoder = report_class.create(FAST_PORT, is_radian=True)
    buffer = bytearray()
    states = set()
    stamps = []
    count = 0
    max_batch = 0
    with socket.create_connection((device["ip"], FAST_PORT), timeout=4) as conn:
        start = time.monotonic()
        end = start + seconds
        while not cancel.is_set() and (remaining := end - time.monotonic()) > 0:
            conn.settimeout(min(2.0, remaining))
            try:
                data = conn.recv(16384)
            except socket.timeout:
                if time.monotonic() >= end:
                    break
                raise
            stamp = time.monotonic()
            if not data:
                raise ConnectionError("Fast report stream ended")
            buffer.extend(data)
            n, sample, seen = unpack(buffer, decoder)
            if n:
                stamps.append(stamp)
                states.update(seen)
                count += n
                max_batch = max(n, max_batch)
                publish(dict(received=stamp, reports=count, startup=startup, **sample))
    elapsed = time.monotonic() - start
    if len(stamps) < 2:
        raise RuntimeError("Insufficient independent reads")
    gaps = sorted((b - a) * 1000 for a, b in zip(stamps, stamps[1:]))
    return dict(startup_rich=rich, reports=count, reads_with_reports=len(stamps),
                largest_batch=max_batch, reports_per_s=round(count / elapsed, 2),
                elapsed_s=round(elapsed, 4), mode_state_queue=sorted(states),
                first_ms=round((stamps[0] - start) * 1000, 2),
                tail_ms=round(max(0, end - stamps[-1]) * 1000, 2),
                gap_p95_ms=round(gaps[math.ceil(0.95 * len(gaps)) - 1], 2),
                gap_max_ms=round(gaps[-1], 2),
                gaps_over_100ms=sum(g > DISPLAY_GAP_MS for g in gaps))


def snapshot(samples, running, clock):
    result = {}
    for side in SIDES:
        sample = samples.get(side)
        if sample is None:
            result[side] = dict(status="waiting" if running else "ended")
            continue
        gap = max(0, clock - sample["received"]) * 1000
        status = "stale" if gap > DISPLAY_GAP_MS else "receiving"
        result[side] = dict(**sample, age_ms=round(gap, 2), status=status if running else "ended")
    return dict(at=now(), monotonic_s=clock, running=running, arms=result, hardware_commands=False,
                deployment_approved=False)


def monitor(devices, root, seconds):
    check_duration(seconds)
    validate(devices)
    from xarm.x3.report import ReportDataStructure
    latest = {}
    cancel = Event()
    started_at = now()
    live = root / "live.json"
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {s: pool.submit(observe, devices[s], seconds,
                               lambda sample, key=s: latest.update({key: sample}), ReportDataStructure, cancel)
                for s in SIDES}
        try:
            while not all(job.done() for job in jobs.values()):
                for job in jobs.values():
                    if job.done() and job.exception():
                        job.result()
                atomic_json(live, snapshot(latest.copy(), True, time.monotonic()))
                time.sleep(0.1)
            arms = {s: job.result() for s, job in jobs.items()}
        finally:
            cancel.set()
            atomic_json(live, snapshot(latest.copy(), False, time.monotonic()))
    return dict(started_at=started_at, finished_at=now(), seconds_per_arm=seconds, arms=arms,
                port=FAST_PORT, hardware_commands=False, deployment_approved=False,
                clock="Mac receive times. Gaps between reads with complete reports. "
                      "No synchronized source time, end-to-end latency or servo timing.")


def submit_monitor(path, root, seconds):
    from ..runner import run_experiment
    check_duration(seconds)
    here = Path(__file__).resolve()
    spec = dict(phase="infrastructure", question="How continuously do both arms report to this Mac?",
                identity=dict(workflow="sim2real-monitor", hardware_commands=False), task_revision=1,
                cwd=str(here.parents[2]), wall_timeout_s=seconds + 35,
                argv=[sys.executable, "-B", "-m", "harness.sim2real.monitor", str(path), str(seconds)],
                files=[dict(path=str(here), role="code"), dict(path=str(here.with_name("direct.py")), role="code"),
                       dict(path=str(path), role="devices")],
                expected_outputs=[dict(path="monitor.json", format="json", required_keys=["arms", "clock"],
                                       required_values=dict(hardware_commands=False, deployment_approved=False,
                                                            seconds_per_arm=seconds)),
                                  dict(path="live.json", format="json",
                                       required_values=dict(running=False, hardware_commands=False))])
    run = run_experiment(spec, root)
    if run["status"] != "completed":
        return dict(status=run["status"], directory=str(root), stderr=(root / "stderr.log").read_text()[-900:]), 1
    data = read_json(root / "monitor.json")
    summary = {s: {k: v for k, v in row.items() if k != "startup_rich"} for s, row in data["arms"].items()}
    return dict(status="completed", directory=str(root), hardware_commands=False, arms=summary), 0


if __name__ == "__main__":
    root = Path(os.environ["H4D_RUN_DIR"])
    os.environ["HOME"] = str(root)
    atomic_json(root / "monitor.json", monitor(read_json(sys.argv[1]), root, int(sys.argv[2])))
