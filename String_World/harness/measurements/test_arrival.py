import unittest

import numpy as np

from String_World.harness.measurements.arrival import arrival
from String_World.sensors.audio.binaural import ear_filter


class Arrival(unittest.TestCase):
    def test_ears_and_mirror(self):
        source = np.zeros(4800)
        source[960:1200] = np.random.default_rng(943).normal(size=240)
        for cosine in (-.93, -.32, 0., .67, .99):
            direction = [cosine, np.sqrt(1 - cosine**2), 0]
            left, t0 = ear_filter(source, direction, 2., [-1, 0, 0], 48000)
            right, t1 = ear_filter(source, direction, 2., [1, 0, 0], 48000)
            pair = np.column_stack([left, right])
            cue = arrival(pair, 48000, .02)
            mirrored = arrival(-3 * pair[:, ::-1], 48000, .02)
            self.assertAlmostEqual(cue["delay_ms"], (t0 - t1)*1e3, delta=.001)
            self.assertAlmostEqual(cue["delay_ms"], -mirrored["delay_ms"], places=8)
            self.assertAlmostEqual(cue["level_db"], -mirrored["level_db"], places=8)
            self.assertLess(cue["residual"], .0001)

    def test_incoherent_and_invalid_inputs(self):
        pair = np.random.default_rng(32).normal(size=(4800, 2))
        self.assertGreater(arrival(pair, 48000, .02)["residual"], .3)
        for y, rate, seconds in [
            (pair[:, 0], 48000, .02), (pair, 24000, .02), (pair, 48000, .099),
            (pair * [0., 1.], 48000, .02), (pair * np.nan, 48000, .02)
        ]:
            with self.assertRaises(ValueError):
                arrival(y, rate, seconds)


if __name__ == "__main__":
    unittest.main()
