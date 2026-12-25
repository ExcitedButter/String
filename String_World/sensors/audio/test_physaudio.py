"""Impact spectrum checks against quadrature on the original time-domain pulse."""
from importlib.util import find_spec
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from String_World.sensors.audio import physaudio


class ImpactTests(unittest.TestCase):
    @unittest.skipUnless(find_spec("skfem"), "needs scikit-fem")
    def test_rebuild_modes_from_empty_caches(self):
        p, t = physaudio.box_tets((.01, .02, .03), n=2)
        modes = []
        for _ in range(2):
            with tempfile.TemporaryDirectory() as root, patch.object(physaudio, "CACHE", root):
                def evaluate():
                    return physaudio.fem_modes(p, t, "rubber", n_modes=6, fmax=1e9)

                modes.append(evaluate())
                self.assertEqual(len(list(Path(root).iterdir())), 1)
                self.assertEqual(len(modes[-1]["f"]), 6)
                for key, value in evaluate().items():
                    np.testing.assert_array_equal(value, modes[-1][key])
        for key in modes[0]:
            np.testing.assert_array_equal(modes[0][key], modes[1][key])

    @unittest.skipUnless(find_spec("pyroomacoustics"), "needs pyroomacoustics")
    def test_room_streams_are_independent_of_other_source_cells(self):
        import pyroomacoustics as pra

        before = pra.constants.get("num_threads")
        point = [-.5, 1., .5]
        first = physaudio.Room(48000)
        second = physaudio.Room(48000)
        reference = first.rir(point)
        second.rir([1., .4, .6])
        np.testing.assert_array_equal(reference, second.rir(point))
        self.assertIs(first.rir(point), reference)
        other = physaudio.Room(48000, seed=17).rir(point)
        self.assertFalse(np.array_equal(reference, other))
        self.assertEqual(pra.constants.get("num_threads"), before)

    def test_half_sine_at_and_around_both_removable_poles(self):
        tau = .0015
        x = np.r_[0., np.pi + np.array([0., 1e-15, -1e-12, 1e-9, -3e-7, 1e-5, -1e-4]), 5., 15.]
        x = np.r_[x, -x]
        nodes, weights = np.polynomial.legendre.leggauss(64)
        u = (nodes+1)*.5
        expected = np.exp(-1j*x[:, None]*u) @ (np.pi/4 * weights * np.sin(np.pi*u))
        measured = physaudio.pulse_spectrum(x / tau, tau)
        np.testing.assert_allclose(measured, expected, rtol=2e-11, atol=1e-13)
        self.assertAlmostEqual(physaudio.pulse_spectrum(np.pi/tau, tau), -1j*np.pi/4)
        self.assertEqual(physaudio.pulse_spectrum(0., tau), 1.)

    def test_a_sampled_impact_preserves_impulse_and_half_wave_bin(self):
        sample_rate, frames = 48000, 65536
        duration, impulse = 32/sample_rate, .2
        samples = physaudio.impact(impulse, duration, 0., sample_rate, frames, [lambda w: np.ones_like(w)])
        spectrum = np.fft.rfft(samples) / sample_rate
        self.assertAlmostEqual(spectrum[0], impulse)
        self.assertAlmostEqual(spectrum[frames//64], -1j * impulse * np.pi/4)
