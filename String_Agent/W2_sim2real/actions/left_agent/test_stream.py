"""Offline tests. Only the SDK report parser sees the synthetic wire data."""
import struct
import unittest
from unittest.mock import patch

import stream


def report(state_mode=2):
    buf = bytearray(574)
    buf[:4] = len(buf).to_bytes(4, "big")
    buf[4] = state_mode
    buf[87:89] = bytes([63, 63])
    buf[145:147] = bytes([9, 6])
    buf[151:157] = b"v2.7.1"
    struct.pack_into("<4f", buf, 205, 0.25, 4.0, 0.125, 2.0)
    return buf


class FakeReceiver:
    """Deliberately no send or write methods."""

    peer = ("192.0.2.13", 30002)
    closed = False
    stamp = 0

    def __init__(self, chunks):
        self.chunks = iter(chunks)
        self.timeouts = []

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.closed = True

    def getpeername(self):
        return self.peer

    def settimeout(self, value):
        self.timeouts.append(value)

    def recv(self, size):
        ms, data = next(self.chunks)
        self.stamp = ms * 1_000_000
        if isinstance(data, Exception):
            raise data
        return bytes(data)


class TestStream(unittest.TestCase):
    def setUp(self):
        self.cfg = {
            "left": stream.LEFT.copy(),
            "host": {"ip": "192.0.2.11", "mac": "02:00:00:00:00:11"},
            "camera": {"ip": "192.0.2.12", "mac": "02:00:00:00:00:12"},
            "right": {"ip": "192.0.2.14", "mac": "02:00:00:00:00:14"},
        }
        self.identity = self.enterContext(patch.object(stream.direct, "verify_neighbor"))
        self.connect = self.enterContext(patch.object(stream.socket, "create_connection"))
        self.clock = self.enterContext(patch.object(stream, "time"))

    def test_deny_buffered_data_in_operator_session(self):
        for data in (report() * 2, report() + report()[:10]):
            self.conn = FakeReceiver([(100, data)])
            self.connect.return_value = self.conn
            self.clock.monotonic_ns.side_effect = lambda: self.conn.stamp
            with self.assertRaises(ConnectionError):
                next(stream.live_frames(self.cfg, 2, strict=True))
            self.assertTrue(self.conn.closed)
        with patch.object(stream.select, "select", return_value=([self.conn], [], [])):
            with self.assertRaises(ConnectionError):
                stream.require_empty(self.conn)

    def feed(self, *events):
        self.conn = FakeReceiver(events)
        self.connect.return_value = self.conn
        self.clock.monotonic_ns.side_effect = lambda: self.conn.stamp
        return stream.live_frames(self.cfg, 0.05)

    def test_fragmented_and_merged(self):
        a, b, c = report(), report(18), report(5)
        c[89] = 9
        rows = list(self.feed((4, a[:2]), (10, a[2:] + b + c[:6]), (54, c[6:])))
        self.assertEqual([r["received_ns"] for r in rows], [10000000, 10000000, 54000000])
        self.assertEqual([r["batch"] for r in rows], [1, 1, 2])
        self.assertEqual([r["gap_ms"] for r in rows], [10.0, 0.0, 44.0])
        self.assertEqual([r["mode"] for r in rows], [0, 1, 0])
        self.assertEqual([r["error_code"] for r in rows], [0, 0, 9])
        self.assertEqual(rows[-1]["state"], 5)
        self.assertEqual(rows[-1]["diagnostics"]["report_bytes"], 574)
        self.assertEqual(
            [
                rows[-1]["diagnostics"][k]
                for k in ("joint_min_speed", "joint_max_speed", "joint_min_acc", "joint_max_acc")
            ],
            [0.125, 2.0, 0.25, 4.0],
        )
        self.identity.assert_called_once_with(stream.LEFT)
        self.connect.assert_called_once_with(("192.0.2.13", 30002), timeout=4)
        self.assertTrue(self.conn.closed)

    def test_partial_data_cannot_mask_timeout(self):
        with self.assertRaises(TimeoutError):
            list(self.feed((1000, report()[:12]), (2001, report()[12:])))
        self.assertEqual(self.conn.timeouts, [2.0, 1.0])
        self.assertTrue(self.conn.closed)

    def test_disconnect_and_socket_timeout(self):
        for data, error in [(b"", ConnectionError), (TimeoutError(), TimeoutError)]:
            with self.assertRaises(error):
                list(self.feed((20, report()), (40, data)))
            self.assertTrue(self.conn.closed)

    def test_invalid_or_missing_range_fields(self):
        for offset in (205, 209, 213, 217):
            buf = report()
            struct.pack_into("<f", buf, offset, float("inf"))
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                next(self.feed((50, buf)))
            self.assertTrue(self.conn.closed)
        row = {"firmware": "v2.7.1", "diagnostics": {"mode_flags_agree": True}}
        with patch.object(stream.direct, "decode", return_value=row), self.assertRaises(ValueError):
            stream._decode_batch(report(), object())

    def test_bad_frames_reject_whole_batch(self):
        for offset, wrong in [
            (3, 0),
            (4, 255),
            (145, 8),
            (146, 7),
            (152, 51),
            (314, 1),
            (315, 2),
            (494, 1),
            (572, 3),
            (7, None),
        ]:
            bad = report()
            if wrong is None:
                struct.pack_into("<f", bad, 7, float("nan"))
            else:
                bad[offset] = wrong
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                next(self.feed((50, report() + bad)))
            self.assertTrue(self.conn.closed)

    def test_invalid_config_or_duration_never_connect(self):
        for s in [False, True, float("nan"), float("inf"), -2, "1", 0, 121]:
            with self.assertRaises(ValueError):
                next(stream.live_frames(self.cfg, s))
        for key in ["ip", "mac"]:
            self.cfg["left"][key] = self.cfg["right"][key]
            with self.assertRaises(ValueError):
                next(self.feed())
            self.cfg["left"] = stream.LEFT.copy()
        with patch.object(stream, "version", return_value="1.18.17"), self.assertRaises(ValueError):
            next(self.feed())
        with patch.object(stream.direct, "PORT", 502), self.assertRaises(ValueError):
            next(self.feed())
        self.identity.assert_not_called()
        self.connect.assert_not_called()

    def test_wrong_neighbor_or_peer(self):
        self.identity.side_effect = ValueError("Unrecognized MAC")
        with self.assertRaises(ValueError):
            next(self.feed())
        self.connect.assert_not_called()
        self.identity.side_effect = None
        rows = self.feed()
        self.conn.peer = ("192.0.2.14", 30002)
        with self.assertRaises(ConnectionError):
            next(rows)
        self.assertTrue(self.conn.closed)

    def test_early_close(self):
        rows = self.feed((10, report() + report()))
        next(rows)
        rows.close()
        self.assertTrue(self.conn.closed)


if __name__ == "__main__":
    unittest.main()
