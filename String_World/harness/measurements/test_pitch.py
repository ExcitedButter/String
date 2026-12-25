import unittest

import numpy as np

from String_World.harness.measurements.pitch import band_peak_hz


class Pitch(unittest.TestCase):
    def test_detuned_decaying_mode_near_a4(self):
        time = np.arange(48000) / 48000
        signal = np.exp(-2*time)*np.sin(2*np.pi*440.73*time)
        estimate = band_peak_hz(signal, 48000, 440)
        self.assertLess(abs(estimate-440.73), .0002)

    def test_no_peak_and_invalid_frequency(self):
        for values, note in ((np.zeros(1000), 440), (np.full(1000, np.nan), 220), (np.arange(10), 24000)):
            with self.assertRaises(ValueError):
                band_peak_hz(values, 48000, note)


if __name__ == "__main__":
    unittest.main()
