"""Exercise the geometry, not the outcome of a particular solver run."""
import json
from pathlib import Path
import unittest

import numpy as np

from harness.queries import query, resolve_query
from harness.manipulation.aperture import lace_threading


SQUARE = [[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]]
SPAN = [[0, 3]]


def section(path, loop=SQUARE):
    return lace_threading(loop, path, SPAN)["cuts"][0]


class PassageTests(unittest.TestCase):
    def setUp(self):
        f = Path(__file__).resolve().parents[1] / "examples" / "lace_threading.json"
        self.example = json.loads(f.read_text())

    def test_cli_example(self):
        self.assertEqual(resolve_query("lace_threading")["interface"], "cli_query")
        r = query("lace_threading", self.example)
        self.assertTrue(r["agreement"])
        self.assertEqual([s["signed_passages"] for s in r["cuts"]], [2, 2])
        self.assertEqual(r["neck_searches"][0]["cut_index"], 1)
        first, last = r["cuts"][0]["hits"]
        self.assertAlmostEqual(last["distance_to_tip_m"], .015)
        self.assertAlmostEqual(first["material_index"], .5)
        self.assertEqual(r["tip_grip_start"], 4)
        self.assertAlmostEqual(r["tip_grip_length_m"], .030)
        for cut in r["cuts"]:
            self.assertAlmostEqual(cut["grip_margin_m"], -.015)
        self.assertEqual(r["provenance"], self.example["provenance"])
        json.dumps(r, allow_nan=False)

    def test_tip_grip_on_bent_tail(self):
        # The grip starts after a right angle. Measure along the centreline.
        path = [[.2, .1, -2.], [.2, .1, 1.], [4.2, .1, 1.], [4.2, .1, 8.]]
        for i, margin, length in [(0, -2., 14.), (1, 1., 11.), (2, 5., 7.), (3, 12., 0.)]:
            with self.subTest(index=i):
                r = lace_threading(SQUARE, path, SPAN, tip_grip_start=np.int64(i))
                self.assertAlmostEqual(r["cuts"][0]["grip_margin_m"], margin)
                self.assertAlmostEqual(r["tip_grip_length_m"], length)
                json.dumps(r, allow_nan=False)

    def test_grip_starts_exactly_at_crossing(self):
        path = [[.2, -.15, -1.], [.2, -.15, 0.], [.2, -.15, 1.]]
        r = lace_threading(SQUARE, path, SPAN, tip_grip_start=1)
        self.assertEqual(r["cuts"][0]["grip_margin_m"], 0.)

    def test_grip_uses_last_hit_after_return(self):
        path = [[0., 0., -1.], [0., 0., 1.], [.2, .1, 1.], [.2, .1, -1.]]
        r = lace_threading(SQUARE, path, SPAN, tip_grip_start=2)
        self.assertEqual(r["cuts"][0]["signed_passages"], 0)
        self.assertAlmostEqual(r["cuts"][0]["grip_margin_m"], -1.)

    def test_unresolved_and_absent_crossings_do_not_give_grip_margins(self):
        for x, status in [(0., "unresolved"), (4., "measured")]:
            r = lace_threading(SQUARE, [[x, 0., 0.], [x, 0., 1.]], SPAN, tip_grip_start=1)
            self.assertEqual(r["status"], status)
            self.assertIsNone(r["cuts"][0]["grip_margin_m"])

    def test_grip_on_neck_search_and_default_shape(self):
        a = self.example["arguments"].copy()
        i = a.pop("tip_grip_start")
        plain = lace_threading(**a, neck_band_m=.005)
        measured = lace_threading(**a, neck_band_m=.005, tip_grip_start=i)
        self.assertEqual(measured.pop("tip_grip_start"), i)
        length = measured.pop("tip_grip_length_m")
        for row in measured["cuts"]:
            margin = row.pop("grip_margin_m")
            if row["hits"]:
                self.assertAlmostEqual(margin, row["hits"][-1]["distance_to_tip_m"] - length)
            else:
                self.assertIsNone(margin)
        self.assertEqual(measured, plain)

    def test_grip_start_must_be_a_valid_material_sample(self):
        for value in (-1, 2, .5, 1., True, np.bool_(False), "1", np.array(0), [], {}):
            with self.subTest(index=value), self.assertRaises(ValueError):
                lace_threading(SQUARE, [[0., 0., -1.], [0., 0., 1.]], SPAN,
                               tip_grip_start=value)

    def test_direction_and_internal_fan_center(self):
        path = [[0., 0., -2.], [0., 0., 1.]]
        for ring, line, count in ((SQUARE, path, 1), (SQUARE, path[::-1], -1),
                                  (SQUARE[::-1], path, -1), (SQUARE[::-1], path[::-1], 1)):
            r = section(line, ring)
            self.assertEqual(r["signed_passages"], count)
            self.assertEqual(len(r["hits"]), 1)

    def test_shared_vertex_is_counted_once(self):
        r = section([[.2, -.15, -1.], [.2, -.15, 0.], [.2, -.15, 1.]])
        self.assertEqual(r["hits"], [dict(sign=1, material_index=1., distance_to_tip_m=1.)])

    def test_closed_input(self):
        r = lace_threading(SQUARE + SQUARE[:1], [[0., 0., -1.], [0., 0., 1.]], [[0, 4]])
        self.assertEqual(r["cuts"][0]["closing_chord_m"], 0.)
        self.assertEqual(r["cuts"][0]["signed_passages"], 1)
        self.assertIsNone(r["agreement"])

    def test_path_can_return(self):
        r = section([[0., 0., -1.], [0., 0., 1.], [.2, .1, 1.], [.2, .1, -1.]])
        self.assertEqual(r["signed_passages"], 0)
        self.assertEqual([e["sign"] for e in r["hits"]], [1, -1])

    def test_rigid_change_of_frame(self):
        a = self.example["arguments"]
        before = lace_threading(**a)
        r = np.array([[.8, 0, .6], [.6, 0, -.8], [0, 1., 0]])
        for key in ("loop_m", "through_m"):
            a[key] = np.asarray(a[key]) @ r.T + [.08, -.035, .204]
        after = lace_threading(**a)
        for x, y in zip(before["cuts"], after["cuts"]):
            self.assertEqual(x["signed_passages"], y["signed_passages"])
            np.testing.assert_allclose([v["material_index"] for v in x["hits"]],
                                       [v["material_index"] for v in y["hits"]])

    def test_ambiguous_passage_is_not_zero(self):
        r = lace_threading(SQUARE, [[0., 0., 0.], [0., 0., 1.]], [[0, 3], [1, 3]])
        self.assertEqual(r["status"], "unresolved")
        self.assertIsNone(r["agreement"])
        for p in ([[0., 0., 0.], [0., 0., 1.]],
                  [[-.1, 0., 0.], [.1, 0., 0.]],
                  [[-.5, .1, 1.], [-.5, .1, 0.], [-.5, .1, 1.]],
                  [[-1., 0., -1.], [-1., 0., 1.]],
                  [[1., .6, 0.], [1., .6, 1.]]):
            cut = section(p)
            self.assertIsNone(cut["signed_passages"])
            self.assertFalse(cut["hits"])
            self.assertTrue(cut["unresolved"])

    def test_closure_dependence(self):
        # A sample just outside the small triangle still crosses the square.
        r = lace_threading(SQUARE, [[-.7, .4, -1.], [-.7, .4, 1.]], [[0, 2], [0, 3]])
        self.assertFalse(r["agreement"])
        self.assertEqual([s["signed_passages"] for s in r["cuts"]], [0, 1])

    def test_full_strand_prevents_false_negative(self):
        for i in (1, 30, 150):
            z = np.arange(154) - i - .5
            path = np.stack([np.zeros_like(z), np.zeros_like(z), z], axis=1)
            m = section(path)
            self.assertAlmostEqual(m["hits"][0]["material_index"], i + .5)
            self.assertEqual(m["signed_passages"], 1)
        self.assertEqual(section(path[151:])["signed_passages"], 0)

    def test_no_overlap_or_zero_area(self):
        p = [[0., 0., -1.], [0., 0., 1.]]
        self.assertEqual(section(np.asarray(p) + [3., 0., 0.])["hits"], [])
        degenerate = [[x, 0., 0.] for x in range(4)]
        self.assertIsNone(section(p, degenerate)["signed_passages"])

    def test_independent_sides_and_shared_cut(self):
        arc = [[-1., 3., 0.], [-.3, .1, 0.], [-.9, -.3, 0.],
               [0., -1.4, 0.], [.95, -.5, 0.], [1.5, .7, 0.], [.2, .1, 0.]]
        line = [[.05, -.45, -1.], [.05, -.45, 1.]]
        r = lace_threading(arc, line, [[1, 5]], neck_searches=[[3, 1, 3], [3, 2, 3]])
        self.assertEqual([c["span"] for c in r["cuts"]], [[1, 5], [1, 6]])
        self.assertTrue(r["agreement"])
        for choice in r["neck_searches"]:
            self.assertEqual(choice["cut_index"], 1)
            self.assertEqual(choice["span"], [1, 6])
            self.assertAlmostEqual(choice["minimum_chord_m"], .5)
            self.assertGreater(choice["margin_m"], .6)
        self.assertEqual(r["cuts"][1]["signed_passages"], 1)

    def test_equal_or_noisy_chords_are_unresolved(self):
        shape = [[-1., 1., 0.], [-1., -1., 0.], [0., -1.7, 0.],
                 [1., -1., 0.], [1., 1., 0.]]
        path = [[.1, .2, -1.], [.1, .2, 1.]]
        for change, tol in [(0., 0.), (.0001, .0002)]:
            shape[4][0] = 1. + change
            r = lace_threading(shape, path, [[0, 4]], neck_searches=[[2, 1, 2]], tolerance_m=tol)
            self.assertEqual(r["status"], "unresolved")
            self.assertIsNone(r["agreement"])
            self.assertEqual(r["cuts"][0]["signed_passages"], 1)
            hit = r["neck_searches"][0]
            self.assertIsNone(hit["span"])
            self.assertIsNone(hit["cut_index"])
            self.assertAlmostEqual(hit["margin_m"], change)
            self.assertTrue(hit["unresolved"])

    def test_only_candidate_and_default_output(self):
        a = self.example["arguments"].copy()
        a.pop("neck_searches")
        self.assertNotIn("neck_searches", lace_threading(**a))
        r = lace_threading(**a, neck_searches=[[3, 2, 2]])
        self.assertEqual(r["neck_searches"][0]["span"], [1, 5])
        self.assertIsNone(r["neck_searches"][0]["margin_m"])
        self.assertEqual(len(r["cuts"]), 2)
        json.dumps(r, allow_nan=False)

    def test_neck_bounds_and_sample_types(self):
        path = [[.2, .1, -1.], [.2, .1, 1.]]
        for item in (3, [1, 1, 1], [[1, 1]], [[1, 0, 1]], [[1, 1, 2]],
                     [[2, 1, 2]], [[2, True, 1]], [[1., 1, 1]], [[1, 2, 1]],
                     [[2, -1, 1]], [[1, 1, 2, 3]], np.array(0), {}):
            with self.subTest(searches=item):
                with self.assertRaises(ValueError):
                    lace_threading(SQUARE, path, SPAN, neck_searches=item)

    def test_nearest_pair_matches_brute_force(self):
        rng = np.random.default_rng(173)
        through = [[10., .1, 0.], [10., .1, 1.]]
        for n in range(2, 26):
            v = rng.normal(size=(2*n + 1, 3))
            r = lace_threading(v, through, [[0, 2*n]], neck_searches=[[n, 1, n]])
            found = r["neck_searches"][0]
            choices = sorted((np.linalg.norm(v[a] - v[b]), a, b)
                             for a in range(n) for b in range(n+1, 2*n+1))
            self.assertEqual(found["span"], list(choices[0][1:]))
            self.assertAlmostEqual(found["margin_m"], choices[1][0] - choices[0][0])

    def test_near_minimum_can_change_the_count(self):
        loop = [[-1., 1., 0.], [-1., -1., 0.], [0., -1.7, 0.],
                [1., -1., 0.], [1.0001, 1., 0.]]
        path = [[.1, .2, -1.], [.1, .2, 1.]]
        args = dict(loop_m=loop, through_m=path, spans=[[0, 4]], neck_searches=[[2, 1, 2]])
        narrow = lace_threading(**args, neck_band_m=.00005)
        self.assertEqual(narrow["neck_searches"][0]["nearby_cut_indices"], [1])
        self.assertIsNone(narrow["neck_searches"][0]["agreement"])
        wide = lace_threading(**args, neck_band_m=.0001)
        row = wide["neck_searches"][0]
        self.assertEqual(row["nearby_cut_indices"], [0, 1])
        self.assertEqual(row["cut_index"], 1)
        self.assertFalse(row["agreement"])
        self.assertEqual([r["signed_passages"] for r in wide["cuts"]], [1, 0])
        self.assertNotIn("agreement", lace_threading(**args)["neck_searches"][0])

    def test_interpolated_cut_and_sample_tie(self):
        loop = np.array([[-1., -.2, 0.], [1., -.2, 0.], [1., 2., 1.],
                         [0., 1., .5], [0., -1., .5]])
        path = np.array([[.1, .2, -1.], [.1, .2, 1.]])
        for scale in (1., .001):
            result = lace_threading(loop * scale, path * scale, [[0, 4]],
                                    neck_searches=[[2, 1, 2]], neck_band_m=0.)
            row = result["neck_searches"][0]
            self.assertIsNone(row["cut_index"])
            self.assertEqual(result["status"], "unresolved")
            self.assertTrue(row["agreement"])
            cut = result["cuts"][row["segment_cut_index"]]
            np.testing.assert_allclose(cut["span"], [.5, 3.6])
            self.assertAlmostEqual(cut["closing_chord_m"], .5 * scale)
            self.assertEqual(cut["signed_passages"], 1)
            json.dumps(result, allow_nan=False)

    def test_parallel_windows_and_single_sample(self):
        loop = [[-1., 1., 0.], [-1., -1., 0.], [0., -1.7, 0.],
                [1., -1., 0.], [1., 1., 0.]]
        result = lace_threading(loop, [[.1, .2, -1.], [.1, .2, 1.]], [[0, 4]],
                                neck_searches=[[2, 1, 2], [2, 2, 2]], neck_band_m=0.)
        parallel, fixed = result["neck_searches"]
        self.assertEqual(parallel["segment_cut_index"], 0)
        self.assertFalse(parallel["agreement"])
        self.assertEqual(fixed["nearby_cut_indices"], [0])
        self.assertEqual(fixed["segment_cut_index"], 0)
        self.assertEqual(len(result["cuts"]), 2)

    def test_closest_point_can_be_inside_only_one_segment(self):
        loop = [[0., 0., 0.], [0., 2., 0.], [1., 3., 0.],
                [1., 1.5, 0.], [2., 0., 0.]]
        for order, expected in ((loop, [.75, 3]), (loop[::-1], [1, 3.25])):
            result = lace_threading(order, [[4., 4., 0.], [5., 6., 3.]],
                                    [[0, 4]], neck_searches=[[2, 1, 2]], neck_band_m=0.)
            choice = result["neck_searches"][0]
            cut = result["cuts"][choice["segment_cut_index"]]
            np.testing.assert_allclose(cut["span"], expected)
            self.assertAlmostEqual(cut["closing_chord_m"], 1.)

    def test_collapsed_alternative_is_unresolved(self):
        loop = [[-1., 1., 0.], [0., 0., 0.], [0., -1., 0.],
                [0., 0., 0.], [1., 1., 0.]]
        result = lace_threading(loop, [[2., 2., 0.], [2., 2., 1.]], [[0, 4]],
                                neck_searches=[[2, 1, 2]], neck_band_m=.1)
        self.assertEqual(result["status"], "unresolved")
        self.assertIsNone(result["neck_searches"][0]["agreement"])
        self.assertEqual(result["cuts"][1]["unresolved"], "collapsed loop")

    def test_neck_band_validation(self):
        args = self.example["arguments"]
        for width in (-.01, True, "one", [], np.inf, np.nan):
            with self.assertRaises(ValueError):
                lace_threading(**args, neck_band_m=width)
        args.pop("neck_searches")
        with self.assertRaises(ValueError):
            lace_threading(**args, neck_band_m=.001)

    def test_reject_invalid_inputs(self):
        path = [[0., 0., -1.], [0., 0., 1.]]
        for spans in ([], [0, 3], [[-1, 2]], [[0, 4]], [[1, 2]], [[2, 1]],
                      [[0, 3.5]], [[0., 3.]], [[0, 3], [0, 3]]):
            with self.assertRaises(ValueError):
                lace_threading(SQUARE, path, spans)
        for tol in (-1., float("nan"), [0.]):
            with self.assertRaises(ValueError):
                lace_threading(SQUARE, path, SPAN, tolerance_m=tol)
        with self.assertRaises(ValueError):
            section(path + path[-1:])
        with self.assertRaises(ValueError):
            section([[0., 0., np.nan], path[-1]])
