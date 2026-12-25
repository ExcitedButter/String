"""Analytic tests for the particle-section measurements."""

import sys
import unittest
from importlib.util import find_spec
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from String_World.harness.measurements.bonds import bond_strain


class NeighbourFit(unittest.TestCase):
    def setUp(self):
        d = np.eye(3)
        self.bonds = np.concatenate([d, -d])[None]
        self.options = {"break_ratio": 1.5, "min_bonds": 5, "ridge_m2": 1e-12}

    def test_affine_stretch_and_orientation(self):
        result = bond_strain(self.bonds, self.bonds * [1.2, -1.1, 0.8], **self.options)
        self.assertAlmostEqual(result["min_stretch"][0], 0.8)
        self.assertAlmostEqual(result["max_stretch"][0], 1.2)
        self.assertAlmostEqual(result["jacobian"][0], -1.2 * 1.1 * 0.8)
        self.assertEqual(result["fraction_separated"][0], 0)

    def test_exact_cutoff_and_missing_fit(self):
        x = self.bonds.copy()
        x[:, 0] *= 1.5
        one = bond_strain(self.bonds, x, **self.options)
        self.assertTrue(one["valid"][0])
        self.assertAlmostEqual(one["fraction_separated"][0], 1 / 6)
        self.assertAlmostEqual(one["max_stretch"][0], 1.0)
        x[:, 1] *= 2
        two = bond_strain(self.bonds, x, **self.options)
        self.assertFalse(two["valid"][0])
        self.assertAlmostEqual(two["fraction_separated"][0], 1 / 3)
        self.assertTrue(np.isnan(two["jacobian"][0]))
        for invalid in (self.bonds * 0, self.bonds * np.nan, self.bonds[:, :2]):
            with self.assertRaises(ValueError):
                bond_strain(invalid, invalid, **self.options)


@unittest.skipUnless(find_spec("scipy"), "section velocity smoothing")
class Swirl(unittest.TestCase):
    def test_rotation_and_sparse_centre(self):
        from String_World.harness.measurements.vorticity import section_curl

        cells = np.indices((5, 5)).reshape(2, -1).T
        cells = cells[np.any(cells != 2, axis=1)]
        # Rigid rotation with angular velocity 3/s about +y.
        velocity = np.stack([cells[:, 1], -cells[:, 0]], axis=1) * 0.006
        n, u, w = section_curl(
            cells, velocity, (5, 5), 0.002, min_count=1, sigma_cells=0.0
        )
        self.assertEqual(n[2, 2], 0)
        self.assertTrue(np.isnan(u[2, 2]).all())
        self.assertAlmostEqual(w[2, 2], 6.0)
        self.assertTrue(np.isnan(w[1, 2]))
        self.assertTrue(np.isnan(w[0]).all())

    def test_smoothed_translation_and_invalid_cells(self):
        from String_World.harness.measurements.vorticity import section_curl

        cells = np.indices((5, 5)).reshape(2, -1).T
        velocity = np.ones((len(cells), 2))
        options = {"shape": (5, 5), "cell_m": 0.002, "min_count": 1, "sigma_cells": 0.7}
        _, u, w = section_curl(cells, velocity, **options)
        np.testing.assert_allclose(u, 1.0)
        np.testing.assert_allclose(w[1:-1, 1:-1], 0.0, atol=1e-10)
        for invalid in (-cells, cells + 1, cells.astype(float)):
            with self.assertRaises(ValueError):
                section_curl(invalid, velocity, **options)
