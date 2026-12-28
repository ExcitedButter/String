"""Passive Lite 6 rich reports for this station's left arm, with Mac arrival times."""
from importlib.metadata import version
import math
import socket
import select
import time

from harness.sim2real import direct

_ADDRESS = ("192.0.2.13", 30002)
_MAC = "02:00:00:00:00:13"
LEFT = {"ip": _ADDRESS[0], "mac": _MAC}
_FRAME_SIZE = 574
_IDLE_NS = 2_000_000_000


def _decode_batch(buffer, decoder):
    """Keep incomplete TCP fragments. Reject a malformed batch before yielding it."""
    rows = []
    while len(buffer) >= 4:
        if int.from_bytes(buffer[:4], "big") != _FRAME_SIZE:
            raise ValueError("Unexpected left rich report length")
        if len(buffer) < _FRAME_SIZE:
            break
        row = direct.decode(bytes(buffer[:_FRAME_SIZE]), decoder)
        del buffer[:_FRAME_SIZE]
        if row["firmware"] != "v2.7.1" or row["diagnostics"].get("mode_flags_agree") is not True:
            raise ValueError("Unexpected firmware or inconsistent controller mode flags")
        # The SDK parser is in radians. These are range endpoints, not setpoints.
        for name in ("joint_min_speed", "joint_max_speed", "joint_min_acc", "joint_max_acc"):
            value = getattr(decoder, name, None)
            if type(value) not in (float, int) or not math.isfinite(value):
                raise ValueError("Missing or invalid left report field " + name)
            row["diagnostics"][name] = value
        rows.append(row)
    return rows


def require_empty(conn):
    ready, _, failed = select.select([conn], [], [conn], 0)
    if ready or failed:
        raise ConnectionError("Report backlog or closed connection")


def live_frames(config, seconds, *, strict=False):
    """Read through the first complete batch at or after the requested duration.

    Use contextlib.closing if breaking early. Only the first frame in a batch
    carries the gap since the preceding complete batch (or socket opening).
    Arrivals include any reader delays and are not controller timestamps.
    """
    if type(seconds) not in (int, float) or not 0 < seconds <= 120:
        raise ValueError("Left observation duration must be in (0, 120] seconds")
    direct.validate(config)
    expected = {"ip": _ADDRESS[0], "mac": _MAC}
    if (
        config["left"] != expected
        or direct.PORT != _ADDRESS[1]
        or version("xarm-python-sdk") != "1.18.18"
    ):
        raise ValueError("Left device, port or SDK mismatch")
    from xarm.x3.report import ReportDataStructure

    decoder = ReportDataStructure.create(_ADDRESS[1], is_radian=True)
    direct.verify_neighbor(expected)
    with socket.create_connection(_ADDRESS, timeout=4) as conn:
        last = time.monotonic_ns()
        if conn.getpeername() != _ADDRESS:
            raise ConnectionError("Unexpected report peer")
        end = last + round(seconds * 1e9)
        buffer = bytearray()
        batch = 0
        idle_ns = 350_000_000 if strict else _IDLE_NS
        while True:
            if strict and batch and not buffer:
                require_empty(conn)
            # A drip of partial packets must not reset the full-frame timeout.
            remaining = last + idle_ns - time.monotonic_ns()
            if remaining <= 0:
                raise TimeoutError("Left rich report deadline exceeded")
            conn.settimeout(remaining / 1e9)
            data = conn.recv(16384)
            stamp = time.monotonic_ns()
            if not data:
                raise ConnectionError("Left rich report stream ended early")
            if stamp - last >= idle_ns:
                raise TimeoutError("Late left rich report")
            buffer.extend(data)
            rows = _decode_batch(buffer, decoder)
            if not rows:
                continue
            if strict:
                if len(rows) != 1 or buffer:
                    raise ConnectionError("Coalesced rich reports")
                require_empty(conn)
            batch += 1
            for row in rows:
                gap_ms = (stamp - last) / 1e6
                last = stamp
                item = dict(row, received_ns=stamp, batch=batch, gap_ms=gap_ms)
                if strict:
                    item["_check_backlog"] = lambda: require_empty(conn)
                yield item
            if stamp >= end:
                return
