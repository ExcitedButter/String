"""Checks for end measurements with and without a reference configuration."""
import json
from pathlib import Path
import unittest

import numpy as np

from harness.queries import query, resolve_query
from harness.manipulation.tail_length import lace_tail_lengths


def ends(a, b, radius, **options):
    return lace_tail_lengths(a, b, radius, **options)["tails"]


class TailLengths(unittest.TestCase):
    def setUp(self):
        resource = Path(__file__).resolve().parents[1] / "examples" / "lace_tail_lengths.json"
        self.example = json.loads(resource.read_text())
        self.a = np.array([[-2., 0, 0], [2., 0, 0]])
        self.b = np.array([[0, -3., 0], [0, 3., 0]])

    def test_harness_and_grip_on_different_sides(self):
        self.assertEqual(resolve_query("lace_tail_lengths")["interface"], "cli_query")
        data = query("lace_tail_lengths", self.example)
        self.assertEqual(data["provenance"], self.example["provenance"])
        self.assertEqual(data["status"], "measured")
        a, b = data["tails"]
        self.assertAlmostEqual(a["material_index"], 1.1)
        self.assertAlmostEqual(a["distance_to_tip_m"], .018)
        self.assertAlmostEqual(a["rest_distance_to_tip_m"], .0162)
        self.assertAlmostEqual(a["grip_margin_m"], -.002)
        self.assertAlmostEqual(a["rest_grip_margin_m"], -.0018)
        self.assertAlmostEqual(b["distance_to_tip_m"], .026)
        self.assertAlmostEqual(b["rest_grip_margin_m"], .006)
        json.dumps(data, allow_nan=False)

    def test_interiors_only(self):
        # No pair of samples lies within the threshold.
        a, b = ends(self.a, self.b, .25)
        self.assertAlmostEqual(a["distance_to_tip_m"], 1.75)
        self.assertAlmostEqual(b["distance_to_tip_m"], 2.75)
        for name in ("grip_margin_m", "rest_grip_margin_m", "rest_distance_to_tip_m"):
            self.assertIsNone(a[name])

    def test_cap_and_truncated_exit(self):
        # The exit from the sphere around the short tail is at x=2.8.
        tip = [[0, -.6, 0], [2, -.6, 0]]
        a, b = ends([[1, 0, 0], [5, 0, 0]], tip, 1.)
        self.assertAlmostEqual(a["distance_to_tip_m"], 2.2)
        self.assertEqual(b["distance_to_tip_m"], 0.)
        self.assertEqual(b["material_index"], 1.)

    def test_parallel_and_collinear(self):
        for offset in (0., .6, 1.):
            other = [[-1, offset, 0], [0, offset, 0]]
            a, b = ends(self.a, other, 1.)
            self.assertAlmostEqual(a["distance_to_tip_m"], 2. - np.sqrt(1. - offset**2))
            self.assertEqual(b["distance_to_tip_m"], 0.)
            self.assertEqual(a, ends(self.a, other[::-1], 1.)[0])

    def test_tangent_and_miss(self):
        a, b = ends(self.a, self.b + [0, 0, 1], 1.)
        self.assertAlmostEqual(a["distance_to_tip_m"], 2.)
        self.assertAlmostEqual(b["distance_to_tip_m"], 3.)
        tails = ends(self.a, self.b + [0, 0, 1.000001], 1., tip_grip_starts=[0, 0],
                     rest_lengths_m=[[4.], [6.]])
        self.assertTrue(all(v is None for tail in tails for v in tail.values()))
        json.dumps(tails, allow_nan=False)

    def test_last_regions_are_independent(self):
        # The other strand visits +1 first, -1 last.
        other = [[1, -1, 0], [1, 2, 0], [-1, 2, 0], [-1, -1, 0]]
        a, b = ends(self.a, other, .5, rest_lengths_m=[[8], [3, 2, 1]])
        self.assertAlmostEqual(a["material_index"], .875)
        self.assertAlmostEqual(b["material_index"], 2. + 2.5 / 3)
        self.assertAlmostEqual(a["rest_distance_to_tip_m"], 1.)
        self.assertAlmostEqual(b["rest_distance_to_tip_m"], 1. / 6)

    def test_tangencies_survive_rigid_transforms(self):
        rng = np.random.default_rng(78091)
        cases = [(self.b + [0., 0., 1.], [.5, .5]),
                 (self.a + [0., 0., 1.], [1., 1.]),
                 (np.array([[-1., 0., 1.], [-1., 0., 3.]]), [.25, 0.])]
        for b, indices in cases:
            for _ in range(24):
                shift = rng.normal(size=3)
                rot = np.linalg.qr(rng.normal(size=(3, 3)))[0]
                out = ends(self.a @ rot + shift, b @ rot + shift, 1.)
                for tail, expected in zip(out, indices):
                    self.assertAlmostEqual(tail["material_index"], expected, places=12)

    def test_change_of_basis_and_tip_order(self):
        xyz = np.array([[.6, 0, .8], [0, 1, 0], [-.8, 0, .6]])
        a, b = ends(self.a, self.b + [1., 0, .3], .5)
        for scale in (.00001, 1., 1.e5):
            shift = np.array([5., -3., 2.])
            x = scale * (self.a @ xyz + shift)
            y = scale * ((self.b + [1., 0, .3]) @ xyz + shift)
            p, q = ends(y, x, .5 * scale)
            for before, after in [(a, q), (b, p)]:
                self.assertAlmostEqual(before["material_index"], after["material_index"])
                self.assertAlmostEqual(before["distance_to_tip_m"], after["distance_to_tip_m"] / scale)
            self.assertAlmostEqual(ends(x[::-1], y, .5 * scale)[0]["distance_to_tip_m"] / scale, 2.6)

    def test_grip_at_shared_vertex(self):
        a, b = ends([[-3, 0, 0], [1, 0, 0], [3, 0, 0]], self.b, 1.,
                    tip_grip_starts=np.array([1, 1]))
        self.assertEqual(a["material_index"], 1.)
        self.assertEqual(a["grip_margin_m"], 0.)
        self.assertEqual(b["grip_margin_m"], 2.)

    def test_many_edges_and_fixed_material_coordinates(self):
        a, b = ends(np.linspace(*self.a, 601), np.linspace(*self.b, 801), .5,
                    rest_lengths_m=[np.full(600, 8./600), np.full(800, 6./800)])
        self.assertAlmostEqual(a["distance_to_tip_m"], 1.5)
        self.assertAlmostEqual(a["rest_distance_to_tip_m"], 3.)
        self.assertAlmostEqual(b["distance_to_tip_m"], 2.5)

    def test_a_distant_edge_cannot_fill_a_local_gap(self):
        long_tail = np.vstack([[-1.e9, 0., 0.], self.a])
        a, b = ends(long_tail, self.b + [0., 0., 1.000001], 1.)
        self.assertIsNone(a["material_index"])
        self.assertIsNone(b["material_index"])

    def test_bad_input(self):
        for r in (-1, 0., np.inf, np.nan, True, None, [1.], "1"):
            with self.assertRaises(ValueError):
                ends(self.a, self.b, r)
        for bad in ([[1, 2, 3]], [[2, 3, 1]]*2, [[0, 0, 0], [1, np.nan, 2]], self.a[:, :2]):
            with self.assertRaises(ValueError):
                ends(bad, self.b, .5)
        for bad in ([1], [1, 2], [True, 0], [1, 1.], [-1, 0], [0, None], 1):
            with self.assertRaises(ValueError):
                ends(self.a, self.b, .5, tip_grip_starts=bad)
        for bad in ([[1]], [[1], [0]], [[-1], [1]], [[1, 1], [2]], [[1], [np.inf]]):
            with self.assertRaises(ValueError):
                ends(self.a, self.b, .5, rest_lengths_m=bad)
