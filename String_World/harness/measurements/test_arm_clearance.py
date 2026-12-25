"""Regression cases for self contact and edge-only bench penetration."""

from importlib.util import find_spec
import unittest

import numpy as np

from String_World.harness.measurements.arm_clearance import (
    clipped_height,
    nonadjacent_pairs,
    self_contacts,
    triangle_fixture,
)
from String_World.harness.measurements.rigid_clearance import bvh


class ArmTests(unittest.TestCase):
    def test_fixed_links_and_branched_chains(self):
        # 0 --hinge-- 1 --fixed-- 2 --hinge-- 3 and 1 --hinge-- 4
        parent = [-1, 0, 1, 2, 1]
        movable = [False, True, False, True, True]
        pairs = nonadjacent_pairs(range(5), [0] * 5, parent, range(5), movable)
        np.testing.assert_array_equal(pairs, [[0, 3], [0, 4], [3, 4]])
        pair = nonadjacent_pairs(range(5), [0, 0, 0, 0, 1], parent, range(5), movable)
        np.testing.assert_array_equal(pair, [[0, 3]])
        with self.assertRaises(ValueError):
            nonadjacent_pairs([1], [0], [1, 0], [0, 1], [True, False])
        with self.assertRaises(ValueError):
            nonadjacent_pairs([4], [0], [0], [1], [True])

    def test_footprint_clipping(self):
        lower = np.array([-1.0, -1.0])
        upper = -lower
        # z = 3x - y. All four fixture corners lie inside this triangle.
        covering = np.array([[-6.0, -4.0, -14.0], [6.0, -4.0, 22.0], [0.0, 6.0, -6.0]])
        self.assertAlmostEqual(clipped_height(covering, lower, upper), -4.0)
        self.assertEqual(clipped_height(covering + 10, lower, upper), np.inf)
        vertical = np.array([[0.0, -2.0, -1.0], [0.0, 2.0, 1.0], [0.0, 2.0, 3.0]])
        self.assertAlmostEqual(clipped_height(vertical, lower, upper), -0.5)
        vertical[:, 0] = 1.0
        self.assertAlmostEqual(clipped_height(vertical[::-1], lower, upper), -0.5)

    def test_intersection_without_a_vertex_in_the_table(self):
        v = np.array([[-2.0, 0.0, -0.2], [2.0, 0.0, 0.1], [0.0, 2.0, 0.2]])
        r = np.tile(np.eye(3), (3, 1, 1, 1))
        o = np.array([[[0.0, 0.0, 0.0]], [[2.0, 0.0, 0.0]], [[0.0, 0.0, 1.0]]])
        report = triangle_fixture(
            [v],
            [np.array([[0, 1, 2]])],
            ["link"],
            r,
            o,
            v.min(axis=0) + o,
            v.max(axis=0) + o,
            (0.0, 0.0),
            (0.75, 0.75),
            0.0,
        )
        self.assertEqual(report["frames_below"], 2)
        self.assertEqual(report["missed_by_vertices"], [0])
        self.assertEqual(report["vertex_frames_below"], 1)
        self.assertAlmostEqual(report["max_depth_mm"], 2.0)
        self.assertEqual(report["worst"]["frame"], 1)

    @unittest.skipUnless(find_spec("fcl"), "needs python-fcl")
    def test_self_intersections_do_not_hide_a_second_pair(self):
        v = np.array(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        )
        f = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]])
        r = np.tile(np.eye(3), (3, 3, 1, 1))
        o = np.zeros((3, 3, 3))
        o[:, :, 0] = [[0.0, 0.2, -0.4], [0.0, 2.0, -0.5], [0.0, 1.1, -3.0]]
        contacts = self_contacts(
            [bvh(v, f) for _ in range(3)],
            list("abc"),
            np.array([[0, 1], [0, 2]]),
            r,
            o,
            o,
            o + 1,
            {("a", "c")},
        )
        self.assertEqual(contacts["contact_frames"], 2)
        self.assertEqual(contacts["narrow_phase_tests"], 3)
        self.assertEqual(contacts["frames_with_other_pairs"], 1)
        self.assertEqual([row["frames"] for row in contacts["contacts"]], [1, 2])
