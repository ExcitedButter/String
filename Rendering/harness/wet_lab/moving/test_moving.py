"""Check a cached plate with synthetic, rigid triangles and no external assets."""
import ctypes as ct
import os
from pathlib import Path
import sys
import unittest

import numpy as np

if __package__ and "." in __package__:
    from ..stage import Layer, address
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from stage import Layer, address


def square(half_width, color=(0.8, 0.02, 0.01), metal=0.0):
    s = half_width
    points = [[-s, -s, 0], [s, -s, 0], [s, s, 0], [-s, s, 0]]
    return (points, np.array([[0, 1, 2], [0, 2, 3]]),
            [[0, 0, 1]] * 6, [0, 0], [[*color, 0.35, metal, 0, 0]])


@unittest.skipUnless(os.getenv("MOVING_LIB"), "Set MOVING_LIB to the shared library")
class MovingTest(unittest.TestCase):
    def setUp(self):
        self.layer = Layer(os.environ["MOVING_LIB"], 1)
        self.addCleanup(self.layer.close)
        self.lib = self.layer.lib
        self.lib.moving_reset.restype = None
        self.addCleanup(self.lib.moving_reset)
        self.cam = np.array([[0, 0, 1], [-.16, .16, -1],
                             [.005, 0, 0], [0, -.005, 0]], dtype="f4")
        self.limits = np.array([[-1, -1, -.1], [1, 1, .1]], dtype="f4")
        self.plate = np.full((65, 65, 3), 137, "u1")

    def build(self, mask=2, blocker=False):
        self.layer.add(square(1), np.eye(4), 3, "table")
        pose = np.eye(4)
        pose[2, 3] = .045
        self.actor = self.layer.add(square(.025), pose, mask, "actor")
        if blocker:
            pose[2, 3] = .4
            self.layer.add(square(.3), pose, 3, "occluder")
        self.layer.commit()

    def prepare(self, clip=.001, scale=1):
        return self.lib.moving_prepare(65, 65, address(self.cam), ct.c_float(clip),
                                       ct.c_float(scale), address(self.limits))

    def paint(self, aa=4, size=None, gain=1.0):
        image = self.plate.copy()
        status = self.lib.moving_paint(65, 65, address(image),
                                       ct.c_size_t(image.nbytes if size is None else size),
                                       aa, ct.c_float(gain))
        return status, image

    def test_transform_and_shadow(self):
        self.build()
        self.assertEqual(self.prepare(), 65 * 65)
        status, a = self.paint()
        self.assertEqual(status, 0)
        self.assertGreater(a[32, 32, 0], a[32, 32, 1])
        # A shadow changes a neutral patch outside the projected red square.
        self.assertTrue(np.any((a[:, 40:, 0] < 137) & (a[:, 40:, 0] == a[:, 40:, 1])))
        np.testing.assert_array_equal(a[:10], self.plate[:10])
        np.testing.assert_array_equal(self.paint()[1], a)
        self.layer.coords[self.actor, 0, 3] = .09
        self.layer.update([self.actor])
        b = self.paint()[1]
        self.assertGreater(b[32, 51, 0], b[32, 51, 1])
        np.testing.assert_array_equal(b[32, 32], self.plate[32, 32])
        self.layer.mask[self.actor] = 0
        self.layer.update([self.actor])
        np.testing.assert_array_equal(self.paint()[1], self.plate)

    def test_static_foreground(self):
        self.build(blocker=True)
        self.assertEqual(self.prepare(), 0)
        np.testing.assert_array_equal(self.paint()[1], self.plate)

    def test_clip_and_reset(self):
        self.build()
        self.assertEqual(self.prepare(clip=2), 0)
        np.testing.assert_array_equal(self.paint()[1], self.plate)
        self.lib.moving_reset()
        self.assertLess(self.paint()[0], 0)

    def test_wrong_layer(self):
        self.build(mask=1)
        self.assertLess(self.prepare(), 0)

    def test_guards(self):
        self.build()
        self.assertGreater(self.prepare(), 0)
        for opts in (dict(aa=3), dict(size=1), dict(gain=float("nan"))):
            status, image = self.paint(**opts)
            self.assertLess(status, 0)
            np.testing.assert_array_equal(image, self.plate)
        self.assertLess(self.prepare(scale=0), 0)
        self.assertLess(self.paint()[0], 0)
        self.cam[2] = 0
        self.assertLess(self.prepare(), 0)


if __name__ == "__main__":
    unittest.main()
