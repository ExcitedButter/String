"""Causal object feedback contract. These synthetic checks do not grade any task."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from harness.humanoid import feedback as fb


def arm(at, measurements):
    """Read a single position, change only the ordered arm group."""
    if at != 5 or measurements.flags.writeable:
        raise ValueError("Unexpected time or mutable measurement")
    return np.tile([measurements[-1, 0], -0.04], (3, 1))


class FeedbackContract(unittest.TestCase):
    def setUp(self):
        self.info = dict(
            samples=12,
            nq=9,
            nv=8,
            axes=3,
            dt_control_s=0.002,
            groups={"forearm": ["wrist", "elbow"], "leg": ["knee"]},
            joints=["elbow", "knee", "wrist"],
            control_range_rad=[[-0.3, 0.3], [-0.1, 0.1], [-0.2, 0.2]],
        )
        self.window = dict(request=3, at=5, end=8, group="forearm", frames=[0, 2])
        self.row = fb._windows([self.window], self.info)[0]
        self.poses = np.array([[0.02, 0, 0, 1, 0, 0, 0], [0.05, 0, 0, 1, 0, 0, 0]])

    def test_named_group_order_and_immutable_observation(self):
        self.assertTrue(fb.DRIVER.is_file())
        self.assertEqual(self.row["channels"], [2, 0])
        values = fb._commands(arm, self.row, self.poses.tolist(), self.info)
        np.testing.assert_array_equal(values, np.tile([0.05, -0.04], (3, 1)))

    def test_no_future_samples_repeated_windows_or_overlapping_requests(self):
        for change in (
            {"request": 5},
            {"frames": []},
            {"frames": [0, 4]},
            {"frames": [0, 2, 2]},
            {"frames": [False, 2]},
            {"frames": [2, 1]},
            {"frames": [-1]},
            {"at": 4.0},
            {"end": 5},
            {"end": 13},
            {"group": "root"},
            {"channels": [1]},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                fb._windows([dict(self.window, **change)], self.info)
        for bad in (
            [],
            [self.window, self.window],
            [self.window, dict(self.window, request=7, at=9, end=10)],
        ):
            with self.assertRaises(ValueError):
                fb._windows(bad, self.info)
        good = dict(self.window, request=8, at=9, end=12, frames=[3, 7, 8], group="leg")
        self.assertEqual(fb._windows([self.window, good], self.info)[1]["channels"], [1])

    def test_invalid_observations_do_not_reach_callback(self):
        def fail(*args):
            self.fail("Invalid measurements reached the policy")

        for bad in (self.poses[:, :6], self.poses[:1], np.zeros((2, 7)), np.full((2, 7), np.nan)):
            with self.assertRaises(ValueError):
                fb._commands(fail, self.row, bad, self.info)

    def test_commands_reject_unbounded_or_misrouted_actions(self):
        for bad in (
            np.zeros((2, 2)),
            np.zeros((3, 3)),
            np.full((3, 2), np.inf),
            np.full((3, 2), np.nan),
            np.tile([0.21, 0.1], (3, 1)),
            np.tile([0.05, -0.31], (3, 1)),
        ):
            with self.assertRaises(ValueError):
                fb._commands(lambda *args: bad, self.row, self.poses, self.info)


class CausalRecord(unittest.TestCase):
    """Only the preceding physics gate is stubbed. Reconstruct and compare all bytes here."""

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        folder, trial = root / "synth", root / "trial"
        folder.mkdir()
        trial.mkdir()
        self.folder, self.trial = folder, trial
        cfg = FeedbackContract()
        cfg.setUp()
        info, row = cfg.info, cfg.row
        width = 1 + info["nq"] + info["nv"] + info["axes"]
        states = np.zeros((13, width), "<f8")
        states[:, 0] = np.arange(13) * 0.002
        states[row["frames"], 3:10] = cfg.poses
        plan = np.zeros((12, 3), "<f8")
        plan[:, 1] = 0.02
        u = plan.copy()
        u[5:8, 2] = 0.05
        u[5:8, 0] = -0.04
        (folder / "plan.bin").write_bytes(plan.tobytes())
        (folder / "issued.bin").write_bytes(u.tobytes())
        (folder / "actions.npz").write_bytes(b"stub")
        (trial / "targets.bin").write_bytes(u.tobytes())
        (trial / "states.bin").write_bytes(states.tobytes())
        self.design = dict(model=info, windows=[row], sensor_offset=2, plan=fb._digest(plan.tobytes()))
        self.obs = [dict(at=5, pose=cfg.poses.tolist())]
        self.capture = dict(
            target_sha256=fb._digest(u.tobytes()),
            state_sha256=fb._digest(states.tobytes()),
            external_forces=False,
            steps=96,
            times=[dict(at=5, request=3, last_sample=2)],
        )
        self.export()
        self.spec = dict(files=[dict(path=str(p.resolve())) for p in folder.iterdir()])
        (trial / "spec.json").write_text(json.dumps(self.spec))
        check = patch.object(fb, "verify_run", return_value=dict(task_id="test", numerics=dict(steps=96)))
        self.addCleanup(check.stop)
        check.start()

    def export(self):
        for key, item in [("design", self.design), ("observations", self.obs), ("capture", self.capture)]:
            (self.folder / (key + ".json")).write_text(json.dumps(item))

    def test_replay_preserves_untouched_axes(self):
        result = fb.validate(self.folder, self.trial, arm)
        self.assertTrue(result["causal_policy_match"])
        self.assertEqual(result["changed_axes"], ["elbow", "wrist"])
        self.assertAlmostEqual(result["min_age_s"], 0.006)

    def test_reject_modified_sample(self):
        self.obs[0]["pose"][1][0] += 1.0e-14
        self.export()
        with self.assertRaisesRegex(ValueError, "measurement"):
            fb.validate(self.folder, self.trial, arm)

    def test_reject_different_policy(self):
        with self.assertRaisesRegex(ValueError, "decision"):
            fb.validate(self.folder, self.trial, lambda t, x: arm(t, x) + 1.0e-9)

    def test_reject_changed_request_time(self):
        self.capture["times"][0]["request"] += 1
        self.export()
        with self.assertRaisesRegex(ValueError, "measurement"):
            fb.validate(self.folder, self.trial, arm)

    def test_reject_changed_group(self):
        self.design["windows"][0]["channels"] = [1, 2]
        self.export()
        with self.assertRaisesRegex(ValueError, "indices"):
            fb.validate(self.folder, self.trial, arm)

    def test_reject_missing_binding(self):
        self.spec["files"].pop()
        (self.trial / "spec.json").write_text(json.dumps(self.spec))
        with self.assertRaisesRegex(ValueError, "bound"):
            fb.validate(self.folder, self.trial, arm)

    def test_reject_issued_bytes(self):
        (self.folder / "issued.bin").write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "bound"):
            fb.validate(self.folder, self.trial, arm)

    def test_reject_external_force(self):
        self.capture["external_forces"] = True
        self.export()
        with self.assertRaisesRegex(ValueError, "bound"):
            fb.validate(self.folder, self.trial, arm)


if __name__ == "__main__":
    unittest.main()
