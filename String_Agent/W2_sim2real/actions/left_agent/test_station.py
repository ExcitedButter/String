"""No hardware tests. Fake both transport paths and all interactivity."""
import contextlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import station_session as station
import supervisor as s
from test_supervisor import frame, window, at
from rehearsal import suite


class FakePlanner:
    state_is_ready = True
    has_err_warn = False

    def __init__(self, leg):
        self.leg = leg
        self.log = []
        self.ack = [0]
        self.ready_after_send = True

    max_joint = s.SPEED * 2
    ranges = [-6, 6] * 7

    def get_reduced_states(self, length):
        if length != 79:
            raise AssertionError("expected full reduced settings")
        return [0, 1, [500, -500] * 3, 50, self.max_joint, self.ranges, 0, 1]

    def get_reduced_mode(self):
        return [0, 1]

    def get_err_code(self):
        return [0, 0, 0]

    def get_state(self):
        return [0, 2]

    def get_cmdnum(self):
        return [0, 0]

    def get_joint_pos(self):
        return [0, *self.leg.start, 0.0]

    def get_fk(self, q):
        return [0] + [0.0] * 6

    def is_joint_limit(self, q):
        return [0, 0]

    def is_tcp_limit(self, tcp):
        return [0, 0]

    def move_joint(self, q, v, a, t):
        self.log.append((q, v, a, t))
        self.state_is_ready = self.ready_after_send
        if isinstance(self.ack, Exception):
            raise self.ack
        return self.ack


class Safety(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(station, "PENDING", self.root / "uncertain.json"))
        self.enterContext(patch.object(station, "local_terminal", return_value=True))
        self.enterContext(patch.object(station.checks, "wired", return_value=True))
        self.enterContext(patch.object(station.checks, "settings", return_value={}))
        self.enterContext(patch.object(station.checks, "consistency", return_value={"match": True}))
        self.clock = self.enterContext(patch.object(station, "time"))
        self.now = 0
        self.clock.monotonic_ns.side_effect = lambda: self.now
        self.step = window().decide()[0]
        self.cmd = FakePlanner(self.step)
        self.enterContext(
            patch.object(station, "channel", side_effect=lambda: contextlib.nullcontext(self.cmd))
        )
        self.frames = self.enterContext(patch.object(station, "live_frames", side_effect=self.feed))
        self.stop_after = 22
        self.inject = None
        self.session_obs = self.enterContext(
            patch.object(
                station.checks,
                "observe",
                return_value=(dict(issues=[], decision="AWAIT_LOCAL_OPERATOR"), {}, self.step),
            )
        )
        self.allow = self.enterContext(
            patch.object(station, "confirm", return_value=20_000_000_000)
        )
        self.enterContext(contextlib.redirect_stdout(__import__("io").StringIO()))
        # Make all tests fail if a future refactor tries real I/O.
        self.enterContext(patch("socket.socket", side_effect=AssertionError("real socket")))
        self.enterContext(patch("subprocess.Popen", side_effect=AssertionError("external process")))

    def feed(self, *args, **kwargs):
        if not kwargs["strict"]:
            raise AssertionError("strict required")
        for i in range(1, self.stop_after):
            r = at(i, self.cmd.leg, 0.0)
            if i > 8:
                r = at(i, self.cmd.leg, min((i - 8) / 5, 1.0), i < 14)
            r.update(
                controller_tcp_m=[0.0] * 3,
                controller_tcp_rpy_rad=[0.0] * 3,
                _check_backlog=lambda: None,
            )
            if self.inject is not None:
                self.inject(i, r)
            self.now = r["received_ns"]
            yield r

    def attempt(self):
        record = {"feedback": []}
        station.execute(self.step, None, 20_000_000_000, record, lambda: None)
        return record

    def test_reduced_speed_exceeded(self):
        self.cmd.max_joint = 1
        self.assertRaises(station.Refused, self.attempt)
        self.assertFalse(self.cmd.log)

    def test_reduced_range_exceeded(self):
        self.cmd.ranges = [-6, 6] * 5 + [-0.8, self.step.start[5]] + [-6, 6]
        self.assertRaises(station.Refused, self.attempt)
        self.assertFalse(self.cmd.log)

    def test_buffered_report_before_send(self):
        def delayed():
            raise ConnectionError("backlog")

        def inject(i, r):
            if i == 8:
                r["_check_backlog"] = delayed

        self.inject = inject
        self.assertRaises(ConnectionError, self.attempt)
        self.assertFalse(self.cmd.log)
        self.assertFalse(station.PENDING.exists())

    def test_single_request_and_evidence(self):
        self.assertEqual(self.attempt()["status"], "VERIFIED")
        self.assertEqual(self.cmd.log, [([*self.step.goal, 0.0], s.SPEED, s.ACC, 0.0)])
        self.assertFalse(station.PENDING.exists())

    def test_ambiguous_ack_latches_even_on_restart(self):
        self.cmd.ack = TimeoutError()
        self.assertEqual(station.session(self.root), 2)
        self.assertTrue(station.PENDING.exists())
        self.assertEqual(station.session(self.root), 2)
        self.assertEqual(len(self.cmd.log), 1)
        self.assertEqual(self.allow.call_count, 1)
        self.assertEqual(json.loads((self.root / "session.json").read_text())["status"], "UNKNOWN")

    def test_ack_is_not_completion(self):
        self.stop_after = 10
        self.assertRaises(station.Refused, self.attempt)
        self.assertTrue(station.PENDING.exists())

    def test_rejected_before_send(self):
        self.cmd.state_is_ready = False
        self.assertRaises(station.Refused, self.attempt)
        self.assertFalse(self.cmd.log)
        self.assertFalse(station.PENDING.exists())

    def test_changed_after_consent(self):
        self.session_obs.side_effect = [
            self.session_obs.return_value,
            ({"decision": "HOLD", "issues": ["mode"]}, {}, None),
        ]
        self.assertEqual(station.session(self.root), 2)
        self.allow.assert_called_once()
        self.frames.assert_not_called()
        self.assertFalse(self.cmd.log)

    def test_pause_or_late_warning(self):
        def fault(i, r):
            if i == 8:
                r["warn_code"] = 1

        self.inject = fault
        self.assertRaises(station.Refused, self.attempt)
        self.assertFalse(self.cmd.log)

    def test_not_ready_ack_keeps_lock(self):
        self.cmd.ready_after_send = False
        self.assertRaises(station.Refused, self.attempt)
        self.assertTrue(station.PENDING.exists())

    def test_expired_approval(self):
        self.allow.return_value = 1
        self.assertEqual(station.session(self.root), 2)
        self.assertFalse(self.cmd.log)
        self.assertFalse(station.PENDING.exists())

    def test_confirmation_refused(self):
        self.allow.side_effect = KeyboardInterrupt
        self.assertEqual(station.session(self.root), 2)
        self.frames.assert_not_called()
        self.assertFalse(self.cmd.log)

    def test_unconfirmed_return(self):
        self.allow.side_effect = [20_000_000_000, station.Refused("no")]
        back = window(previous=self.step, delta=0.1).decide()[0]
        review = self.session_obs.return_value
        self.session_obs.side_effect = [review, review, (review[0], {}, back)]
        self.assertEqual(station.session(self.root), 2)
        self.assertEqual(self.allow.call_count, 2)
        self.assertEqual(len(self.cmd.log), 1)

    def test_two_phases_two_confirmations(self):
        back = window(previous=self.step, delta=0.1).decide()[0]

        def review(seconds, previous=None):
            self.cmd.leg = back if previous else self.step
            return dict(issues=[], decision="AWAIT_LOCAL_OPERATOR"), {}, self.cmd.leg

        self.session_obs.side_effect = review
        self.assertEqual(station.session(self.root), 0)
        self.assertEqual(self.allow.call_count, 2)
        self.assertEqual(
            [row[0][:6] for row in self.cmd.log], [list(self.step.goal), list(self.step.start)]
        )

    def test_aborted_feedback(self):
        def fault(i, r):
            if i == 10:
                raise ConnectionError("test")

        self.inject = fault
        self.assertEqual(station.session(self.root), 2)
        self.assertEqual(len(self.cmd.log), 1)
        self.assertTrue(station.PENDING.exists())

    def test_batch_reuse_and_jumps(self):
        v = s.Verify(self.step, frame(6)["received_ns"])
        v.see(frame(7))
        self.assertEqual(v.see(dict(frame(8), batch=7)), "UNKNOWN")
        v = s.Verify(self.step, frame(6)["received_ns"])
        for i in range(7, 12):
            v.see(frame(i))
        self.assertEqual(v.see(at(12, self.step, 1)), "UNKNOWN")

    def test_synthetic_fault_cases(self):
        results = suite()
        self.assertEqual(len(results), 8)
        self.assertEqual([k for k, v in results.items() if v["state"] == "COMPLETE"], ["normal"])


if __name__ == "__main__":
    unittest.main()
