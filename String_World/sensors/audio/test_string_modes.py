"""Independent checks of the discrete string reference. Run from the repository root."""
import json
import math
from pathlib import Path
import unittest

import numpy as np

from String_World.sensors.audio.string_modes import displacement


class StringReferenceTests(unittest.TestCase):
    def setUp(self):
        self.p = dict(nodes=3, pluck_node=1, amplitude_m=0.001, dx_m=0.1,
                      tension_N=1.5, mu_kg_per_m=0.01, EI_Nm2=0.00008, sigma0=0.0, sigma1=0.0)

    def test_undamped_single_mass(self):
        t = np.linspace(0, 0.12, 23)
        # The only free mass has two identical neighbours at zero displacement.
        w = math.sqrt((1.5 * 200 + 0.00008 * 200 ** 2) / 0.01)
        result = displacement(self.p, t)
        np.testing.assert_allclose(result[:, 1], 0.001 * np.cos(w * t), atol=1e-16)
        self.assertFalse(result[:, [0, -1]].any())

    def test_damped_motion_matches_direct_matrix_exponential(self):
        from scipy.linalg import expm

        p = dict(self.p, nodes=10, pluck_node=4, sigma0=2.3, sigma1=0.003)
        eye = np.eye(8)
        d = (2 * eye - np.eye(8, k=1) - np.eye(8, k=-1)) / 0.1 ** 2
        k = (1.5 * d + 0.00008 * d @ d) / 0.01
        c = 2 * (2.3 * eye + 0.003 * d)
        op = np.block([[np.zeros_like(eye), eye], [-k, -c]])
        x = np.r_[np.array([0.25, 0.5, 0.75, 1, 0.8, 0.6, 0.4, 0.2]) * 0.001, np.zeros(8)]
        times = [0, 0.001, 0.007, 0.020]
        expected = np.array([(expm(t * op) @ x)[:8] for t in times])
        np.testing.assert_allclose(displacement(p, times)[:, 1:-1], expected, rtol=0, atol=2e-16)

    def test_all_harp_strings_start_at_their_prescribed_peak(self):
        file = Path(__file__).resolve().parents[2] / "solvers/FEM/asset/harp/harp_layout.json"
        rows = json.loads(file.read_text())["strings"]
        self.assertEqual(len(rows), 47)
        for row in rows:
            n = row["n_nodes"]
            j = round(row["pluck_frac"] * (n - 1))
            p = dict(row, nodes=n, pluck_node=j, amplitude_m=0.001, dx_m=row["length_cm"] / 100 / (n - 1))
            q = displacement(p, [0.0, 0.002, 0.020])
            self.assertTrue(np.isfinite(q).all())
            self.assertAlmostEqual(q[0, j], 0.001, places=14)
            self.assertFalse(q[:, [0, -1]].any())

    def test_invalid_inputs(self):
        for changes in (dict(pluck_node=0), dict(dx_m=0), dict(sigma0=1e8), dict(sigma1=np.nan)):
            with self.assertRaises(ValueError):
                displacement(dict(self.p, **changes), [0])
        with self.assertRaises(ValueError):
            displacement(self.p, [-0.1])


if __name__ == "__main__":
    unittest.main()
