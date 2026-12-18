"""Fast unit tests for the 72-decision whole-body variant and its ablations."""

import json
from io import StringIO
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

import body_control as body
import drive_control as control
import drive_coach as coach
import lift_control as lift
import contact_choice as foot
from shot_flight import Flight


class Control(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.recipe = json.loads(control.PARAMETERS.read_text())
        cls.tables = {k: np.asarray(v) for k, v in json.loads(control.GAINS.read_text()).items()}
        cls.plan = np.zeros((4450, 71))
        cls.plan[3510:, :15] = cls.tables["recovery"]
        cls.plan[3509, :15] = cls.plan[3510, :15]

    def stabilizer(self):
        return body.Stabilizer(
            self.plan,
            self.recipe["timing"],
            self.tables["reference"],
            self.tables["gains"],
            self.tables["limits"],
            self.recipe["stabilizer"],
        )

    def test_delayed_clock(self):
        windows = [
            coach.arm_window(3250, 3317),
            coach.arm_window(3317, 3374),
            foot.window(),
            *self.stabilizer().windows,
        ]
        self.assertEqual(len(windows) + 9, sum(control.SENSORS.values()))
        self.assertEqual(windows[-1]["end"], 4410)
        for i, w in enumerate(windows):
            self.assertEqual(w["at"] - max(w["frames"]), 5)
            self.assertEqual(w["at"] - w["request"], 3)
            self.assertLess(max(w["frames"]), w["request"])
            self.assertEqual(len(w["frames"]), 4 if i < 2 else 1)
            if i:
                self.assertLessEqual(windows[i - 1]["end"], w["at"])
        for kind, pair in [
            ("drive-control", [True, True]),
            ("drive-control-arm", [True, False]),
            ("drive-control-fixed", [False, False]),
        ]:
            self.assertEqual([control.active(kind, k) for k in ("ball", "body")], pair)
        with self.assertRaises(ValueError):
            control.active("drive-control", "truth")
        with self.assertRaises(ValueError):
            control.active("wrong", "ball")

    def test_disabled_sensors_cannot_change_targets(self):
        actor = control.Controller.__new__(control.Controller)
        actor.plan = np.arange(4450 * 71, dtype=float).reshape(-1, 71)
        actor.variant = "drive-control-fixed"
        actor.windows = [coach.arm_window(3250, 3317), foot.window()]
        actor.report = []
        with self.assertRaises(ValueError):
            actor(3428, None)
        # A disabled sensor must not dereference its observation or call a predictor.
        y = actor(3250, None)
        np.testing.assert_array_equal(y, actor.plan[3250:3317, 43:50])
        y[:] = 0
        self.assertTrue(actor.plan[3250:3317, 43:50].all())
        actor.variant = "drive-control-arm"
        np.testing.assert_array_equal(actor(3428, None), actor.plan[3428:3510, :15])
        self.assertEqual([r["feedback"] for r in actor.report], [False, False])
        with self.assertRaises(ValueError):
            actor(3428, None)

    def test_gains_and_quaternion_sign(self):
        s = self.stabilizer()
        self.assertEqual(s.gains.shape, (60, 15, 57))
        self.assertTrue(np.isfinite(s.gains).all())
        y0 = s.reference[0]
        y = y0.copy()
        y[3:7] *= -1
        np.testing.assert_allclose(body.features(y, y0), 0.0, atol=1e-14)
        y[3:7] = (
            Rotation.from_quat(y0[[4, 5, 6, 3]]) * Rotation.from_rotvec([0.008, 0.0, 0.0])
        ).as_quat()[[3, 0, 1, 2]]
        np.testing.assert_allclose(body.features(y, y0)[3:6], [0.008, 0, 0], rtol=0, atol=1e-12)

    def test_reference_is_fixed_point(self):
        s = self.stabilizer()
        for i, w in enumerate(s.windows):
            np.testing.assert_allclose(
                s(w["at"], s.reference[i : i + 1]),
                self.plan[w["at"] : w["end"], :15],
                rtol=0,
                atol=1.0e-12,
            )

    def test_stance_saturation_and_rejoin(self):
        s = self.stabilizer()
        rows = []
        for i, w in enumerate(s.windows):
            observed = s.reference[i : i + 1].copy()
            observed[0, 1] += 0.025 * (-1) ** i
            rows.extend(s(w["at"], observed))
        self.assertEqual(len(rows), 900)
        x = np.asarray(rows)
        y = self.plan[3510:4410, :15]
        correction = abs(x - y)
        self.assertGreater(correction.max(), 1.0e-4)
        self.assertLessEqual(correction.max(), self.recipe["stabilizer"]["cap"] + 1e-12)
        self.assertLessEqual(
            abs(np.diff(np.vstack([x, self.plan[4410, :15]]), axis=0)).max(), 0.01990 + 1e-12
        )
        self.assertTrue(np.all((x >= s.ranges[0]) & (x <= s.ranges[1])))
        np.testing.assert_allclose(x[-1], y[-1], rtol=0, atol=1e-12)

    def test_measurement_validation(self):
        s = self.stabilizer()
        with self.assertRaises(ValueError):
            s(3511, s.reference[:1])
        for y in [np.zeros((1, 43)), np.full((1, 43), np.nan), s.reference[0], s.reference[:2]]:
            with self.assertRaises(ValueError):
                s(3510, y)
            with self.assertRaises(ValueError):
                foot.estimate(None, y)
        with self.assertRaises(ValueError):
            lift.choose(None, [], np.zeros((4, 7)))
        with self.assertRaises(ValueError):
            coach.Coach.choose(SimpleNamespace(pred=None), {"at": 3317, "end": 3374}, np.zeros((4, 7)))
        self.assertFalse(s.reports)

    def test_cushion_masks_and_limits(self):
        m = SimpleNamespace(actuator_ctrlrange=self.tables["limits"])
        options = foot.variants(np.zeros_like(self.plan), m, self.recipe["cushioning"])
        self.assertEqual(options.shape, (20, 82, 15))
        self.assertGreater(abs(options).max(), 0.0001)
        np.testing.assert_array_equal(options[:, [0, -1]], 0.0)
        np.testing.assert_array_equal(np.delete(options, [4, 5, 10, 11], axis=2), 0.0)
        self.assertLessEqual(abs(np.diff(options, axis=1)).max(), 0.020)
        for args in [
            [3, 3430, 3434, 3450, 0.02],
            [4, 3427, 3434, 3450, 0.02],
            [4, 3430, 3434, 3450, np.inf],
        ]:
            with self.assertRaises(ValueError):
                foot.cushion([args])

    def test_lift_and_shot_rate_envelope(self):
        bank = np.stack([lift.pulses(c) for c in self.recipe["lift_candidates"]])
        self.assertEqual(bank.shape, (13, 67, 7))
        np.testing.assert_array_equal(bank[0], 0.0)
        np.testing.assert_array_equal(bank[:, [0, -1]], 0.0)
        for args in [
            [7, 3251, 3252, 3260, 0.01],
            [1, 3252, 3251, 3260, 0.02],
            [1, 3250, 3251, 3260, np.nan],
        ]:
            with self.assertRaises(ValueError):
                lift.pulses([args])
        bounds = np.array([[-0.03] * 7, [0.03] * 7])
        out = coach.shifted(np.zeros((67, 7)), bounds, 50 * bank)
        self.assertLessEqual(abs(out).max(), 0.03 + 1.0e-12)
        self.assertLessEqual(abs(np.diff(out, axis=1)).max(), 0.01978 + 1.0e-12)
        np.testing.assert_array_equal(out[:, [0, -1]], 0.0)

    def test_isolated_flight_crossing_and_miss(self):
        scene = StringIO(
            '<mujoco><option timestep=".00025"/><worldbody><body name="basketball"><freejoint/><geom type="sphere" size=".12" mass=".6"/></body></worldbody></mujoco>'
        )
        f = Flight(scene)
        u = np.zeros((2, 9))
        u[:, 0] = 2.4
        u[:, 2] = [3.23, 0.91]
        y = f(u)
        self.assertAlmostEqual(y[0, 0], 0.0)
        self.assertAlmostEqual(y[0, 1], 0.0)
        self.assertAlmostEqual(y[0, 4], np.sqrt(2 * (3.23 - 3.041) / 9.81), delta=0.00025)
        self.assertGreater(min(y[0, 2:4]), 0.0)
        np.testing.assert_array_equal(y[1], [9, 9, -1, -1, 0])
        self.assertEqual(coach.advise(y, np.zeros(2), np.zeros((2, 3))).argmin(), 0)
        with self.assertRaises(ValueError):
            f(np.full((1, 9), np.nan))
        with self.assertRaises(ValueError):
            f(np.zeros((1, 10)))


if __name__ == "__main__":
    unittest.main()
