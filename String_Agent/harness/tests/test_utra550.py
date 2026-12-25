"""Synthetic observations only. Requires NumPy and the shared harness."""
import json
from pathlib import Path
import unittest

import numpy as np
from harness.queries import query
from harness.robot_arm.utra550 import forward_kinematics, utra550_motion
from harness.reference_alignment import reference_alignment

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def sample(k):
    return json.loads((EXAMPLES / (k + ".json")).read_text())


class RobotArmTests(unittest.TestCase):
    def test_pose_at_zero_and_translated_mount(self):
        q = np.zeros((2, 6))
        q[1, 0] = np.pi/2
        base = np.eye(4)
        base[:3, 3] = [3, 4, 5]
        links = forward_kinematics(q, base)
        self.assertEqual(links.shape, (2, 7, 4, 4))
        np.testing.assert_allclose(links[:, 6, :3, 3], [[3, 3.826, 5.6345], [3.174, 4, 5.6345]])
        np.testing.assert_allclose(links[0, 6, :3, 2], [0, -1, 0], atol=1.e-10)
        mount = np.eye(4)
        mount[2, 3] = .01
        check = utra550_motion([0, 1], q, base, mount, reference_gripper=links[:, 6])
        self.assertAlmostEqual(check["comparison"]["position_mm"]["max"], 10.)
        self.assertAlmostEqual(check["comparison"]["rotation_deg"]["max"], 0.)

    def test_replays_reject_wrap_and_detect_elbow_and_driver(self):
        q = np.zeros((3, 6))
        q[:, 0] = np.deg2rad([354., -354., -354.])
        q[:, 2] = np.deg2rad([153., 152., 152.])
        args = ([0, .05, .15], q, np.eye(4), np.eye(4))
        r = utra550_motion(*args, jaw_rad=[0., .2, .3])
        self.assertEqual(r["speed_deg_s"][0]["exceedances"], 1)
        self.assertEqual(r["travel_deg"][2]["first_exceedance_at"], 0)
        self.assertEqual(r["jaw"]["driver_speed_rad_s"]["first_exceedance_at"], 1)
        cut = utra550_motion(*args, cut_before=[1])
        self.assertEqual(cut["intervals_checked"], 1)
        self.assertEqual(cut["speed_deg_s"][0]["exceedances"], 0)
        self.assertEqual(cut["travel_deg"][2]["exceedances"], 1)
        blank = utra550_motion(*args, cut_before=[1, 2])
        self.assertIsNone(blank["speed_deg_s"][0]["peak_abs"])
        self.assertIsNone(blank["max_interval_s"])

    def test_pose_coverage_and_rotation(self):
        request = sample("utra550_motion")
        r = query("utra550_motion", request)
        self.assertEqual(r["comparison"]["missing"], 2)
        self.assertAlmostEqual(r["comparison"]["position_mm"]["max"], 0)
        self.assertAlmostEqual(r["comparison"]["rotation_deg"]["max"], 0)
        ref = request["arguments"]["reference_gripper"]
        ref[0] = np.asarray(ref[0]) @ np.diag([-1., -1., 1., 1.])
        self.assertAlmostEqual(utra550_motion(**request["arguments"])["comparison"]["rotation_deg"]["max"], 180.)
        ref[0] = None
        self.assertIsNone(utra550_motion(**request["arguments"])["comparison"]["rotation_deg"])

    def test_invalid_samples(self):
        d = sample("utra550_motion")["arguments"]
        for k, v in (("time_s", [0, 0, .1]), ("time_s", [0, .1, np.nan]),
                     ("world_from_base", np.diag([-1, 1, 1, 1])),
                     ("flange_from_gripper", np.diag([1, 1, 1.1, 1])),
                     ("jaw_rad", [0, 1]), ("cut_before", [1, 1]),
                     ("cut_before", [1.5]), ("cut_before", [3]),
                     ("joints_rad", np.zeros((3, 5))), ("reference_gripper", [None]*2),
                     ("reference_gripper", [np.eye(3), None, None])):
            with self.subTest(field=k), self.assertRaises(ValueError):
                utra550_motion(**{**d, k: v})

    def test_pixels_occlusion_and_lost_order(self):
        d = sample("reference_alignment")["arguments"]
        r = reference_alignment(**d)
        jaw = r["landmarks"]["jaw"]
        self.assertEqual(jaw["paired"], 3)
        self.assertEqual(jaw["unobserved"], 1)
        self.assertEqual(jaw["missing_projection"], 1)
        self.assertEqual(jaw["paired_intervals"], 1)
        self.assertAlmostEqual(jaw["velocity_error_px_s"]["max"], 25.)
        self.assertAlmostEqual(r["events"]["timing"][0]["delta_s"], .043)
        d["projected_events"][1]["frame"] = 2
        d["observed_events"].append({"id": "lift-1", "frame": 4})
        result = reference_alignment(**d)
        self.assertEqual(result["events"]["lost_strict_order"], [["turn-1", "hold-1"]])
        self.assertEqual(result["events"]["missing"], ["lift-1"])

    def test_pauses_and_direction_use_paired_elapsed_time(self):
        t = [0., .1, .25, .5, .65, .85, 1.]
        a = [[[0, 0]], [[2, 0]], [[2, 0]], [[4, 0]], None, [[0, 0]], [[0, 3]]]
        b = [[[0, 0]], [[0, 0]], [[2, 0]], [[0, 0]], [[9, 0]], [[0, 0]], [[3, 0]]]
        m = reference_alignment(t, ['tip'], a, b, motion_threshold_px_s=5.)['landmarks']['tip']['motion']
        self.assertAlmostEqual(m['compared_s'], .65)
        self.assertAlmostEqual(m['stopped_while_observed_moving']['duration_s'], .1)
        self.assertAlmostEqual(m['moving_while_observed_stopped']['duration_s'], .15)
        self.assertEqual(m['both_moving']['intervals'], 2)
        self.assertEqual(m['over_90_deg']['intervals'], 1)
        self.assertEqual(m['over_90_deg']['first_end_frame'], 3)
        self.assertAlmostEqual(m['direction_error_deg']['max'], 180.)
        self.assertAlmostEqual(m['direction_error_deg']['p50'], 135.)
        empty = reference_alignment(t, ['tip'], [None]*len(t), b, motion_threshold_px_s=1.)
        motion = empty['landmarks']['tip']['motion']
        self.assertIsNone(motion['direction_error_deg'])
        self.assertEqual(motion['compared_s'], 0.)

    def test_threshold_boundary_and_invalid_options(self):
        args = ([0., .5], ['tip'], [[[0., 0.]], [[1., 0.]]], [[[0., 0.]], [[2., 0.]]])
        m = reference_alignment(*args, motion_threshold_px_s=2.)['landmarks']['tip']['motion']
        self.assertEqual(m['moving_while_observed_stopped']['intervals'], 1)
        self.assertNotIn('motion', reference_alignment(*args)['landmarks']['tip'])
        for invalid in (-1, True, 'slow', [1], np.nan):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                reference_alignment(*args, motion_threshold_px_s=invalid)
        for invalid in (np.array(3), [None, np.array(1)]):
            with self.assertRaises(ValueError):
                reference_alignment(args[0], args[1], invalid, args[3])
        with self.assertRaises(ValueError):
            reference_alignment(*args, observed_events={}, projected_events=[])

    def test_pixels_input_integrity_and_no_evidence(self):
        d = sample("reference_alignment")["arguments"]
        for k, v in (("projected_px", [None]), ("time_s", [1, 1, 2, 3, 4]),
                     ("observed_px", [[[0, np.nan], None]]*5), ("landmarks", ["a", "a"]),
                     ("projected_events", [{"id": "a", "frame": 5}]),
                     ("projected_events", [{"id": "x", "frame": 1}]*2)):
            with self.subTest(field=k), self.assertRaises(ValueError):
                reference_alignment(**{**d, k: v})
        d["observed_px"] = [None]*5
        self.assertIsNone(reference_alignment(**d)["landmarks"]["jaw"]["position_error_px"])


if __name__ == "__main__":
    unittest.main()
