"""Synthetic policy tests. No station files, device APIs or network access."""
from dataclasses import replace
from math import radians
import unittest

import supervisor as s


def frame(i):
    """Nominal stationary frame. A distinct batch arrives every 200 ms."""
    if type(i) is not int or i < 1:
        raise ValueError("one-based batch")
    return dict(
        batch=i,
        received_ns=200_000_000 * i,
        gap_ms=200.0,
        firmware="v2.7.1",
        axes=6,
        robot_type=9,
        mode=0,
        state=2,
        cmd_num=0,
        error_code=0,
        warn_code=0,
        motor_enable_mask=63,
        motor_brake_mask=63,
        collision_tool_type=1,
        collision_sensitivity=3,
        self_collision_detection=True,
        tcp_payload_kg=0.277,
        tcp_center_of_mass_raw=[0.0, 0.0, 30.0],
        tcp_offset_mm_rad=[0.0, 0.0, 83.6, 0.0, 0.0, 0.0],
        world_offset_mm_rad=list(s.WORLD),
        joints_rad=list(map(radians, s.REFERENCE_DEG)),
        diagnostics=dict(
            report_bytes=574,
            gravity_direction=list(s.GRAVITY),
            mode_flags_agree=True,
            is_reduced_mode=True,
            config_mode_bits={"is_reduced_mode": True},
            servo_status_codes=[[0, 0] for _ in range(6)],
            cgpio_module_error_code=0,
            joint_min_speed=0.0001,
            joint_max_speed=0.5,
            joint_min_acc=0.001,
            joint_max_acc=1.0,
            target_joint_speed_rad_s=[0.0] * 6,
        ),
    )


def window(n=6, previous=None, delta=0.0):
    w = s.Window(previous)
    for i in range(1, n + 1):
        r = frame(i)
        r["joints_rad"][-1] += radians(delta)
        w.see(r)
    return w


def at(i, leg, fraction, moving=False):
    r = frame(i)
    r["joints_rad"] = [a + (b - a) * fraction for a, b in zip(leg.start, leg.goal)]
    if moving:
        r.update(state=1, cmd_num=1)
        r["diagnostics"]["target_joint_speed_rad_s"][-1] = (
            s.SPEED if leg.name == "out" else -s.SPEED
        )
    return r


class Preconditions(unittest.TestCase):
    def test_required_fields(self):
        self.assertEqual(s.reasons(frame(1)), [])
        for section in (None, "diagnostics"):
            for key in frame(1)[section] if section else frame(1):
                with self.subTest(section=section, key=key):
                    r = frame(1)
                    del (r[section] if section else r)[key]
                    self.assertTrue(s.reasons(r))

    def test_bad_reports(self):
        for key, value in [
            ("axes", 7),
            ("robot_type", 8),
            ("firmware", "v2.7.2"),
            ("mode", 1),
            ("state", 5),
            ("error_code", 1),
            ("warn_code", 1),
            ("cmd_num", 1),
            ("motor_enable_mask", 62),
            ("motor_brake_mask", 31),
            ("mode", False),
            ("self_collision_detection", 1),
            ("collision_sensitivity", 2),
            ("collision_sensitivity", 6),
            ("collision_tool_type", 0),
            ("tcp_payload_kg", 0),
            ("tcp_center_of_mass_raw", [0, 0, 0]),
            ("tcp_offset_mm_rad", [0] * 6),
            ("world_offset_mm_rad", [0] * 6),
            ("joints_rad", [0] * 6),
            ("joints_rad", [0] * 5),
            ("joints_rad", [float("nan")] * 6),
            ("received_ns", True),
            ("batch", 0),
            ("gap_ms", -1),
            ("gap_ms", s.RICH_MS),
            ("report_bytes", 573),
            ("gravity_direction", [0] * 3),
            ("is_reduced_mode", False),
            ("mode_flags_agree", False),
            ("config_mode_bits", {"is_reduced_mode": False}),
            ("servo_status_codes", [[0, 1]] * 6),
            ("cgpio_module_error_code", 1),
            ("joint_min_speed", 0),
            ("joint_max_speed", s.SPEED / 2),
            ("joint_min_acc", 2 * s.ACC),
            ("joint_max_acc", float("inf")),
            ("target_joint_speed_rad_s", [0.001] * 6),
        ]:
            with self.subTest(key=key, value=value):
                r = frame(1)
                (r if key in r else r["diagnostics"])[key] = value
                self.assertTrue(s.reasons(r))

    def test_limits(self):
        r = frame(1)
        r["gap_ms"] = s.RICH_MS - 0.001
        r["diagnostics"].update(
            joint_min_speed=s.SPEED,
            joint_max_speed=s.SPEED,
            joint_min_acc=s.ACC,
            joint_max_acc=s.ACC,
        )
        self.assertFalse(s.reasons(r))
        r.update(state=1, cmd_num=1)
        self.assertTrue(s.reasons(r))
        self.assertFalse(s.reasons(r, moving=True))
        r["cmd_num"] = 2
        self.assertIn("queue", s.reasons(r, moving=True))


class Decisions(unittest.TestCase):
    def test_minimum_duration_and_batches(self):
        for n in (0, 1, 5):
            self.assertEqual(window(n).decide(), (None, ["short_window"]))
        w = window(5)
        r = frame(6)
        r["received_ns"] -= 1
        w.see(r)
        self.assertEqual(w.decide(), (None, ["short_window"]))
        self.assertEqual(window().decide()[1], [])

    def test_rejection_latches(self):
        for change, issue in [
            ({"mode": 1}, "mode"),
            ({"warn_code": 1}, "alarm"),
            ({"batch": 5}, "batched_or_late"),
            ({"batch": 7}, "batched_or_late"),
            ({"received_ns": 1_000_000_000}, "batched_or_late"),
            ({"received_ns": 1_350_000_000}, "batched_or_late"),
            ({"received_ns": -1}, "clock"),
            ({"joints_rad": None}, "invalid_report"),
        ]:
            with self.subTest(change=change):
                w = window(5)
                w.see(dict(frame(6), **change))
                for i in range(7, 17):
                    w.see(frame(i))
                leg, failures = w.decide()
                self.assertIsNone(leg)
                self.assertIn(issue, failures)

    def test_drift_and_start_window(self):
        w = window()
        r = frame(7)
        r["joints_rad"][2] += radians(0.003)
        w.see(r)
        self.assertIn("pose_changed", w.decide()[1])
        self.assertIn("start_window", window(delta=0.021).decide()[1])

    def test_legs_and_envelope(self):
        leg = window().decide()[0]
        self.assertEqual(leg.name, "out")
        self.assertAlmostEqual(leg.goal[-1] - leg.start[-1], s.STEP)
        self.assertEqual(leg.start[:5], leg.goal[:5])
        for bad in [
            replace(leg, name="return"),
            replace(leg, goal=leg.start),
            replace(leg, goal=(0.0,) + leg.goal[1:]),
            replace(leg, goal=leg.goal[:5] + (leg.goal[5] + 0.0001,)),
            replace(leg, start=leg.start[:5]),
            replace(leg, start=leg.start[:5] + (float("nan"),)),
        ]:
            with self.assertRaises(ValueError):
                bad.validate()
        self.assertIn("return_origin", window(previous=leg, delta=0.07).decide()[1])
        self.assertIn("step_envelope", window(previous=leg, delta=0.105).decide()[1])
        back = window(previous=leg, delta=0.099).decide()[0]
        self.assertEqual(back.name, "return")
        self.assertEqual(back.goal, leg.start)
        self.assertEqual(window(previous=back).decide(), (None, ["terminal"]))


class Verification(unittest.TestCase):
    def setUp(self):
        self.leg = window().decide()[0]
        self.sent = frame(6)["received_ns"]
        self.v = s.Verify(self.leg, self.sent)

    def test_roundtrip(self):
        back = window(previous=self.leg, delta=0.1).decide()[0]
        for leg in [self.leg, back]:
            v = s.Verify(leg, self.sent)
            for i in range(7, 12):
                self.assertEqual(v.see(at(i, leg, (i - 6) / 5, True)), "VERIFY")
            for i in [12, 13]:
                self.assertEqual(v.see(at(i, leg, 1)), "VERIFY")
            self.assertEqual(v.see(at(14, leg, 1)), "VERIFIED")
            self.assertEqual(v.stop("late"), "VERIFIED")

    def test_need_consecutive_settled_reports(self):
        for i in range(7, 12):
            self.v.see(at(i, self.leg, (i - 6) / 5, True))
        for i in [12, 13, 14, 15, 16]:
            self.assertEqual(self.v.see(at(i, self.leg, 1, i == 14)), "VERIFY")
        self.assertEqual(self.v.see(at(17, self.leg, 1)), "VERIFIED")

    def test_gap_and_deadline(self):
        for dt in (0, -1, int(s.RICH_MS * 1e6)):
            v = s.Verify(self.leg, self.sent)
            self.assertEqual(v.see(dict(frame(7), received_ns=self.sent + dt)), "UNKNOWN")
            self.assertEqual(v.issue, "deadline_or_gap")
        for i in range(7, 32):
            self.assertEqual(self.v.see(frame(i)), "VERIFY")
        self.assertEqual(self.v.see(frame(32)), "UNKNOWN")
        self.assertEqual(self.v.issue, "deadline_or_gap")

    def test_fault_and_drift_are_terminal(self):
        other = frame(7)
        other["joints_rad"][2] += 2 * s.TOL
        for bad, issue in [
            (other, "other_axis"),
            (dict(frame(7), mode=1), "mode"),
            (dict(frame(7), error_code=1), "alarm"),
            (at(7, self.leg, -0.2), "unexpected_progress"),
            (at(7, self.leg, 1.2), "unexpected_progress"),
        ]:
            with self.subTest(issue=issue):
                v = s.Verify(self.leg, self.sent)
                self.assertEqual(v.see(bad), "UNKNOWN")
                self.assertEqual(v.issue, issue)
                for i in range(8, 15):
                    self.assertEqual(v.see(at(i, self.leg, 1)), "UNKNOWN")
                self.assertEqual(v.issue, issue)

    def test_reversal(self):
        for i in [7, 8, 9]:
            self.v.see(at(i, self.leg, (i - 6) / 5, True))
        self.assertEqual(self.v.see(at(10, self.leg, 0.3, True)), "UNKNOWN")
        self.assertEqual(self.v.issue, "unexpected_progress")


if __name__ == "__main__":
    unittest.main()
