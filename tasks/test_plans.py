"""Small rigid-body regression cases for the optional CPU plan review."""
from importlib.util import find_spec
import unittest


@unittest.skipUnless(find_spec("numpy") and find_spec("scipy"), "numeric checks require numpy and scipy")
class Plans(unittest.TestCase):
    def test_sensor_deadline_includes_all_steps_and_one_observation(self):
        from types import SimpleNamespace
        from tasks.tactile import timing

        model = SimpleNamespace(opt=SimpleNamespace(timestep=.001))
        rec = SimpleNamespace(m=model, t=[0, .002], every=2,
                              step_ns=[600000, 800000, 700000, 700001], sample_ns=[600000, 600000])
        data = timing(rec)
        self.assertEqual(data["sample_hz"], 500)
        self.assertEqual(data["combined"]["over_budget"], 1)
        self.assertEqual(data["control_and_step"]["over_budget"], 0)
        self.assertEqual(data["combined"]["p99_ms"], 2.000001)
        self.assertLess(data["rtf"], 1)
        rec.step_ns.pop()
        with self.assertRaises(ValueError):
            timing(rec)

    def test_shortened_card_table_uses_its_front_edge(self):
        from tasks.check_plans import card_surface

        centre, radii, top = card_surface('{"args":{"ye":24,"dz":0.25}}')
        self.assertAlmostEqual(centre[1] - radii[1], 24.)
        self.assertAlmostEqual(centre[1] + radii[1], 68.1)
        self.assertAlmostEqual(top, .25)
        with self.assertRaises(ValueError):
            card_surface('{"args":{"ye":100,"dz":0}}')

    def test_frozen_string_solver_without_retuning(self):
        from tasks.daily_life.harp.check_solver import evaluate, frozen_solver

        row = evaluate("A4", frozen_solver())
        self.assertTrue(row["passed"])
        self.assertLess(row["stability_ratio"], 1.)
        self.assertAlmostEqual(row["rms_um"], .3393744083, places=5)
        self.assertAlmostEqual(row["control_rms_um"], .6641980441, places=5)

    def test_joint_extrema_and_clock(self):
        import numpy as np
        from tasks.check_plans import joint_report

        q = np.array([[0., 0.], [1., .5], [.8, -1.125]])
        result = joint_report(q, .25, -np.ones(2), np.ones(2))
        self.assertEqual(result["min_margin_rad"], -.125)
        self.assertEqual(result["max_rate_rad_s"], 6.5)
        self.assertEqual(result["out_of_bounds_frames"], 1)
        with self.assertRaises(ValueError):
            joint_report(q, 0., -np.ones(2), np.ones(2))
        q[0, 0] = np.nan
        with self.assertRaises(ValueError):
            joint_report(q, .25, -np.ones(2), np.ones(2))

    def test_forward_kinematics_residuals_are_sign_invariant(self):
        import numpy as np
        from tasks.check_plans import pose_errors

        poses = np.zeros((3, 2, 7))
        poses[:, :, 6] = 1.
        expected = poses.copy()
        expected[:, :, 6] = -1.
        self.assertEqual(pose_errors(poses, expected)["max_rotation_rad"], 0.)
        expected[1, 1, 3:] = [1., 0., 0., 0.]
        expected[2, 0, 2] = .125
        result = pose_errors(poses, expected)
        self.assertAlmostEqual(result["max_position_mm"], 1.25)
        self.assertAlmostEqual(result["max_rotation_rad"], np.pi)
        self.assertEqual(result["position_frame"], 2)
        self.assertEqual(result["rotation_frame"], 1)
        with self.assertRaises(ValueError):
            pose_errors(poses, expected[:, :1])

    def test_table_checks_only_the_finite_footprint(self):
        import numpy as np
        from String_World.harness.measurements.rigid_clearance import bounds, fixture

        points = np.array([[2., 0., -.3], [0., 0., .5], [0., 1., .4], [0., 0., 1.]])
        poses = np.tile(np.eye(3), (3, 1, 1))
        origin = np.array([[0., 0., 0.], [-2., 0., .1], [3., 0., -3.]])
        lo, hi = bounds(points, poses, origin)
        np.testing.assert_allclose(lo[:, 2], [-.3, -.2, -3.3])
        report = fixture([points], ["finger"], poses[:, None], origin[:, None],
                         lo[:, None], hi[:, None], (0., 0.), (1., 1.), 0.)
        self.assertEqual(report["frames_below"], 1)
        self.assertEqual(report["worst"]["frame"], 1)
        self.assertAlmostEqual(report["max_depth_mm"], 2.)

    @unittest.skipUnless(find_spec("fcl"), "needs python-fcl")
    def test_cross_arm_checks_continue_after_a_hit(self):
        import numpy as np
        from String_World.harness.measurements.rigid_clearance import bounds, bvh, paired_gap

        v = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        f = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]])
        objects = [bvh(v, f), bvh(v, f)]
        rotations = np.tile(np.eye(3), (4, 2, 1, 1))
        origins = np.zeros((4, 2, 3))
        origins[:, 1, 0] = [3., .2, 1.1, .4]
        low, high = bounds(v, rotations.reshape(8, 3, 3), origins.reshape(8, 3))
        args = (objects, ["a", "b"], np.array([0]), np.array([1]))
        for frames, hits, gap in ((1, 0, 20.), (4, 2, 0.)):
            result = paired_gap(*args, rotations[:frames], origins[:frames],
                                low.reshape(4, 2, 3)[:frames], high.reshape(4, 2, 3)[:frames])
            self.assertEqual(result["contact_frames"], hits)
            self.assertAlmostEqual(result["closest"]["gap_mm"], gap)
