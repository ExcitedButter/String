"""Exercise the native layer without production assets or a Blender installation."""
import os
from pathlib import Path
import unittest
import numpy as np

if __package__:
    from .stage import Layer
else:
    from stage import Layer


def triangle(y):
    return (np.array([[-1, -.1, 0], [1, -.1, 0], [0, .1, 0]]) + [0, y, 0],
            np.array([[0, 1, 2]]), np.array([[0, 0, 1]] * 3), [0],
            [[1., 0., 0., .4, 0., 0., 0.]])


@unittest.skipUnless(os.getenv("OPTICS_LIB"), "Set OPTICS_LIB to the compiled shared library")
class Visibility(unittest.TestCase):
    def setUp(self):
        self.layer = Layer(Path(os.environ["OPTICS_LIB"]), 1)
        self.addCleanup(self.layer.close)
        self.cam = np.array([[0, 0, 1], [0, -.3, -1], [.02, 0, 0], [0, .3, 0]]), .0001
        for j in range(3):
            self.layer.add(triangle((j - 1) * .3), np.eye(4), j+1, str(j))

    def test_replace(self):
        self.layer.commit()
        image = np.full((3, 2, 3), 21, 'u1')
        plate = np.full_like(image, 77)
        self.layer.draw(image[:, :1], self.cam, plate=plate[:, :1])
        self.assertTrue(np.all(image[0, 0] == 77))
        self.assertGreater(image[1, 0, 0], image[1, 0, 1])
        self.assertTrue(np.all(image[2, 0] == 21))
        self.assertTrue(np.all(image[:, 1] == 21))
        self.layer.mask[1] = 0
        self.layer.update([1])
        image.fill(21)
        self.layer.draw(image, self.cam, region=(0, 1, 2, 2))
        self.assertTrue(np.all(image == 21))

    def test_occlusion(self):
        pose = np.eye(4)
        pose[2, 3] = .25
        self.layer.add(triangle(0), pose, 3, "foreground")
        self.layer.commit()
        a = np.full((3, 1, 3), 42, 'u1')
        self.layer.draw(a, self.cam)
        self.assertTrue(np.all(a[1] == 42))
        a.fill(42)
        self.layer.draw(a, self.cam, full=2)
        self.assertTrue(np.all(a[0] == 0))
        self.assertTrue(np.all(a[1:] == 42))

    def test_indices(self):
        bad = list(triangle(0))
        bad[1] = [[0, 1, 3]]
        with self.assertRaises(ValueError):
            self.layer.add(bad, np.eye(4), 1, "invalid")
        self.layer.commit()
        with self.assertRaises(ValueError):
            self.layer.update([-1])
        with self.assertRaises(ValueError):
            self.layer.draw(np.zeros((4, 3, 4), 'u1'), self.cam)

    def test_lifecycle(self):
        self.layer.commit()
        with self.assertRaises(RuntimeError):
            self.layer.commit()
        self.layer.close()
        self.layer.close()
        with self.assertRaises(RuntimeError):
            self.layer.update([0])


if __name__ == '__main__':
    unittest.main()
