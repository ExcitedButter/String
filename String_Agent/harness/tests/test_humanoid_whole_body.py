"""Input scope, timing and command checks for multigroup feedback."""

import unittest
from pathlib import Path
import numpy as np
from harness.humanoid.feedback import whole_body as fb


class BodySchedule(unittest.TestCase):
    def setUp(self):
        self.info = dict(
            root_joint="pelvis",
            samples=100,
            axes=4,
            nq=18,
            nv=16,
            groups={"torso": ["belt"], "arm": ["hand"], "legs": ["knee", "ankle"]},
            joints=["ankle", "belt", "hand", "knee"],
            control_range_rad=[[-1.0, 1.0]] * 4,
        )
        self.ball = dict(request=4, at=6, end=18, frames=[0, 1, 3], sensor="ball", groups=["arm"])
        self.body = dict(request=15, at=18, end=26, frames=[13], sensor="body", groups=["legs", "torso"])

    def compile(self, rows):
        return fb.windows(rows, self.info, "ball", (0, 0), 11, [(8, 7), (9, 8), (10, 9), (7, 6)])

    def test_columns_follow_declared_joint_order(self):
        obj, body = self.compile([self.ball, self.body])
        self.assertTrue(Path(fb.DRIVER).is_file())
        self.assertEqual(obj["columns"], list(range(12, 19)))
        self.assertEqual(body["channels"], [3, 0, 1])
        self.assertEqual(body["columns"], [*range(1, 11), *range(19, 28)])
        self.assertTrue(set(body["columns"]).isdisjoint(obj["columns"]))
        self.assertTrue(set(body["columns"]).isdisjoint([11, 28, *range(35, 39)]))
        # It is valid to measure the next response while executing the
        # previous command batch. No two windows can write the same tick.
        self.assertLess(body["request"], obj["end"])
        self.assertEqual(body["at"], obj["end"])

    def test_bad_requests(self):
        for change in (
            dict(groups=["arm", "arm"]),
            dict(groups=[]),
            dict(groups=["root"]),
            dict(sensor="pelvis"),
            dict(request=4),
            dict(request=18),
            dict(at=17),
            dict(frames=[7, 9, 16]),
            dict(frames=[True]),
            dict(frames=[-2]),
            dict(frames=[]),
            dict(frames=[13, 13]),
            dict(end=101),
            dict(qpos=[0.0]),
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.compile([self.ball, dict(self.body, **change)])

    def test_controller_sees_only_requested_values(self):
        row = self.compile([self.body])[0]

        def action(at, y):
            self.assertEqual(at, 18)
            self.assertFalse(y.flags.writeable)
            return np.tile(y[0, [7, 8, 9]], (8, 1))

        packet = np.zeros((1, 19))
        packet[0, 3] = 1.0
        packet[0, 7:10] = [0.5, -0.5, 0.125]
        out = fb.decision(action, row, packet, self.info)
        np.testing.assert_array_equal(out, np.tile([0.5, -0.5, 0.125], (8, 1)))
        for corrupted in [packet[:, :18], packet * 0.0, np.full_like(packet, np.nan)]:
            with self.assertRaises(ValueError):
                fb.decision(action, row, corrupted, self.info)
        for wrong in [np.ones((8, 2)), np.ones((8, 3)) * 1.001, np.ones((9, 3)), np.full((8, 3), np.nan)]:
            with self.assertRaises(ValueError):
                fb.decision(lambda at, y: wrong, row, packet, self.info)


if __name__ == "__main__":
    unittest.main()
