"""Portable action programs. No task-specific motions or previous trials."""

import json
import tempfile
from pathlib import Path
import unittest

import numpy as np

from harness.humanoid.actions import compile_keys, sample, _servo
from harness.humanoid.program import load_task, read_targets
from test_humanoid import fixture


class Actions(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        _, self.joints, _ = fixture(self.root)
        self.program = dict(
            task_id="example",
            dt_s=0.002,
            joints=["right_arm", "left_leg"],
            time_s=[0.0, 0.008, 0.016, 0.02],
            angles_rad=[[0, 0], [0.2, -0.1], [0, 0], [0, 0]],
        )
        self.home = np.array([0.0, 0.1, -0.05, 0.0])
        self.limits = [[-0.5, 0.5]] * 4

    def expand(self, **changes):
        return sample(self.program | changes, self.joints, self.home, self.limits, 0.001)

    def test_key_order_and_held_home_actuators(self):
        u = self.expand()
        self.assertEqual(u.shape, (10, 4))
        np.testing.assert_array_equal(u[4], [-0.1, 0.1, -0.05, 0.2])
        np.testing.assert_array_equal(u[2], [-0.05, 0.1, -0.05, 0.1])
        np.testing.assert_array_equal(u[8:], np.tile(self.home, (2, 1)))

    def test_rejects_extra_channels_and_non_actuators(self):
        for bad in (
            {"ball": 0.0},
            {"root": 0.0},
            {"qpos": [1.0]},
            {"joints": ["left_arm", "left_arm"]},
            {"joints": ["free", "left_arm"]},
            {"joints": []},
            {"joints": "left_arm"},
            {"joints": None},
            {"task_id": ""},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.expand(**bad)

    def test_initial_terminal_nonfinite_and_grid(self):
        for args in (
            dict(angles_rad=[[0, 0]] * 3 + [[0.6, 0]]),
            dict(angles_rad=[[np.nan, 0]] * 4),
            dict(angles_rad=[[0, 0, 0]] * 4),
            dict(angles_rad=[[True, False]] * 4),
            dict(dt_s=0.0015),
            dict(dt_s=0),
            dict(dt_s=True),
            dict(time_s=[0.0, 0.007, 0.016, 0.02]),
        ):
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.expand(**args)

    def test_key_input_is_bound_and_existing_work_is_preserved(self):
        keys = self.root / "keys.json"
        keys.write_text(json.dumps(self.program))
        inputs = self.root / "rig.json", self.root / "scene.xml", keys, self.root / "motion"
        out = compile_keys(*inputs)
        self.assertEqual((out["axes"], out["samples"], out["stride"]), (4, 10, 2))
        _, records = load_task(out["manifest"])
        self.assertTrue(any(Path(r["path"]) == keys for r in records))
        u, _ = read_targets(inputs[-1] / "actions.npz", self.joints)
        np.testing.assert_array_equal(u[4], [-0.1, 0.0, 0.0, 0.2])
        with self.assertRaises(ValueError):
            compile_keys(*inputs)
        keys.write_text("{}")
        with self.assertRaises((ValueError, RuntimeError)):
            load_task(out["manifest"])

    def test_proportional_and_damping_terms_and_clipping(self):
        before = _servo(0.1, 0.09, -0.4, 50.0, 2.0, -2.0, 1.2)
        self.assertAlmostEqual(before["proportional_Nm"], 0.5)
        self.assertAlmostEqual(before["damping_Nm"], 0.8)
        self.assertAlmostEqual(before["torque_Nm"], 1.2)
        self.assertTrue(before["saturated"])
        self.assertEqual(_servo(-0.4, 0.0, 1.0, 50.0, 2.0, -2.0, 1.2)["torque_Nm"], -2.0)
        self.assertFalse(_servo(0.1, 0.1, 0.2, 50.0, 2.0, -2.0, 1.2)["saturated"])
