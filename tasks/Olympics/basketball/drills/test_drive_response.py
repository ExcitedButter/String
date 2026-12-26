"""Regression tests for the optional delayed predictor and its fixed baseline."""

import copy
import unittest
import json
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np

from drive_response import displacement, place_ball, RESPONSE, Fixed
from drive_predictor import check_schedule, update_estimate, filters, observe, DT
from calibrate_response import end_features
from drive_net import net_scene, ORIGINAL, RAMP


class DriveResponse(unittest.TestCase):
    def test_net_only_changes_impedance(self):
        xml = (
            '<mujoco><worldbody><geom name="leather" solimp="0.65 0.88 0.008" />'
            + "".join(
                f'<geom name="net_{i:02d}_{j}" type="capsule" solref="0.004 0.85" solimp="{ORIGINAL}" />'
                for i in range(12)
                for j in range(3)
            )
            + "</worldbody></mujoco>"
        )
        out = net_scene(xml)
        self.assertEqual(out.count('solimp="' + RAMP + '"'), 36)
        self.assertEqual(out.replace(RAMP, ORIGINAL), xml)
        for bad in (
            out,
            xml.replace("net_01_0", "cord"),
            xml.replace("net_11_1", "net_11_0"),
            xml.replace("capsule", "box"),
        ):
            with self.assertRaises(ValueError):
                net_scene(bad)

    def test_batch_calibration_matches_simulated_observables(self):
        values = np.random.default_rng(7311).normal(size=(6, 313))
        values[:, 154:158] /= np.linalg.norm(values[:, 154:158], axis=1, keepdims=True)
        sample = np.stack([observe(x[1:158], x[158:]) for x in values])
        np.testing.assert_allclose(end_features(values), sample, rtol=0, atol=2e-15)

    @classmethod
    def setUpClass(cls):
        cls.recipe = json.loads(RESPONSE.read_text())

    def test_seed_scope(self):
        d = displacement(7)
        np.testing.assert_allclose(
            d, [0.12509546660466697, 0.3972138009695755, 0.2756856902451935], rtol=0, atol=1.0e-14
        )
        for invalid in (True, 1.2, -1, 2**32, None):
            with self.assertRaises(ValueError):
                displacement(invalid)

    def test_perturbation_only_moves_ball(self):
        q = np.arange(157, dtype=float) * 0.01
        xml = (
            '<mujoco><keyframe><key qvel="10" ctrl="20" qpos="'
            + " ".join(map(str, q))
            + '"/></keyframe></mujoco>'
        )
        offset = displacement(301)
        tree = ET.fromstring(place_ball(xml, offset))
        key = tree.find("keyframe/key")
        after = np.fromstring(key.get("qpos"), sep=" ")
        self.assertEqual(key.get("qvel"), "10")
        self.assertEqual(key.get("ctrl"), "20")
        np.testing.assert_array_equal(after[:-7], q[:-7])
        np.testing.assert_array_equal(after[-4:], q[-4:])
        np.testing.assert_allclose(after[-7:-4] - q[-7:-4], 0.001 * offset, rtol=0.0, atol=1e-15)
        for bad in ([0.51, 0, 0], [1.0], [np.nan, 0, 0]):
            with self.assertRaises(ValueError):
                place_ball(xml, bad)

    def test_schedule_excludes_recent_samples(self):
        rows = self.recipe["strokes"]
        check_schedule(rows)
        for r in rows:
            self.assertEqual((r["start"] - r["frames"][-1]) * DT, 0.010)
        for key, value in (
            ("frames", [96, 97, 98, 99]),
            ("end", 105),
            ("forecast_end", 2500),
            ("pulse", [[0.1]]),
            ("goal", [np.nan] * 80),
        ):
            damaged = copy.deepcopy(rows)
            damaged[0][key] = value
            with self.assertRaises(ValueError):
                check_schedule(damaged)
        with self.assertRaises(ValueError):
            check_schedule(rows[:-1])

    def test_damped_gain_has_the_expected_dimension(self):
        for row in self.recipe["strokes"]:
            W, K = filters(row, self.recipe["settings"])
            self.assertEqual(W.shape, (80, 80))
            self.assertEqual(K.shape, (7 * len(row["knots"]), 80))
            self.assertTrue(np.isfinite(K).all())
            error = np.linspace(-0.0001, 0.0001, 80)
            residual = W @ error
            adjusted = residual - W @ np.asarray(row["pulse"]) @ K @ residual
            self.assertLess(np.linalg.norm(adjusted), np.linalg.norm(residual))

    def test_private_ball_estimate_and_rate(self):
        q = np.zeros(157)
        q[-4] = 1
        v = np.zeros(155)
        d = SimpleNamespace(qpos=q, qvel=v)
        z = np.tile(q[-7:], (4, 1))
        y = z.copy()
        y[:, 0] = 0.00008 + np.arange(4) * DT * 0.03
        phi = np.arange(4) * DT * 2.5
        y[:, 3] = np.cos(0.5 * phi)
        y[:, 6] = np.sin(0.5 * phi)
        z.flags.writeable = y.flags.writeable = False
        update_estimate(d, z, y)
        a = observe(d.qpos, d.qvel)
        np.testing.assert_allclose(
            a[:9], [y[-1, 0], 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 2.5], atol=1.0e-12
        )
        np.testing.assert_array_equal(q[:-7], 0.0)
        np.testing.assert_array_equal(v[:-6], 0.0)
        self.assertFalse(y.flags.writeable)

    def test_frozen_targets_are_independent_of_observation(self):
        u = np.zeros((4450, 71))
        u[:, 43:50] = np.arange(7)
        fixed = Fixed(SimpleNamespace(u=u, windows=[dict(at=103, end=202)]))
        with self.assertRaises(ValueError):
            fixed(102, None)
        r = fixed(103, np.full((4, 7), 11.0))
        np.testing.assert_array_equal(r, u[103:202, 43:50])
        r[:] = 0.0
        self.assertEqual(u[120, 49], 6.0)
        with self.assertRaises(ValueError):
            fixed(103, None)


if __name__ == "__main__":
    unittest.main()
