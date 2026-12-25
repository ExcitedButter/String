"""Exercise load direction, material identity, support and rest time."""
import json
from pathlib import Path
import unittest

import numpy as np

from harness.queries import query, resolve_query
from harness.manipulation.release import lace_release


def trace():
    return json.loads((Path(__file__).resolve().parents[1] / "examples" / "lace_release.json").read_text())


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.request = trace()
        self.args = self.request["arguments"]

    def test_material_order_after_swap(self):
        self.assertEqual(resolve_query("lace_release")["interface"], "cli_query")
        r = query("lace_release", self.request)
        self.assertEqual([side["pulses"] for side in r["sides"]], [2, 1])
        self.assertEqual(r["sides"][0]["instantaneous"]["outward_samples"], 2)
        self.assertAlmostEqual(r["loop_separation_m"]["final"], .032)
        self.assertAlmostEqual(r["net_knot_displacement_m"], .001)
        self.assertAlmostEqual(r["free_interval"]["duration_s"], .1)
        self.assertEqual(r["free_interval"]["max_center_drift_m"], 0)
        self.assertEqual(r["loaded_grip_frames"], [])
        self.assertEqual(r["provenance"], self.request["provenance"])

    def test_side_changes_during_test(self):
        self.args["ends_m"][3][0] = [.04, 0, 0]
        r = lace_release(**self.args)["sides"][0]
        self.assertEqual(r["release_direction"]["inward_frames"], [])
        self.assertEqual(r["instantaneous"]["inward_frames"], [3])

    def test_inward_vertical_and_ambiguous(self):
        self.args["forces_N"][1][0] = [.02, 0, 0]
        self.args["forces_N"][2][1] = [0, 0, .02]
        self.args["ends_m"][3][0] = self.args["knot_m"][3]
        a, b = lace_release(**self.args)["sides"]
        self.assertEqual(a["release_direction"]["inward_frames"], [1])
        self.assertEqual(b["instantaneous"]["unresolved_frames"], [2])
        self.assertEqual(a["instantaneous"]["unresolved_frames"], [3])
        self.assertEqual(a["release_direction"]["outward_samples"], 1)

    def test_gripped_load_and_missing_free_period(self):
        self.args["temporary_grips"] = [1, 2, 0, 0, 0, 1]
        r = lace_release(**self.args)
        self.assertEqual(r["loaded_grip_frames"], [1])
        self.assertEqual(r["active_grip_frames"], [0, 1, 5])
        self.assertIsNone(r["free_interval"])

    def test_unloaded_control(self):
        self.args["forces_N"] = np.zeros((6, 2, 3))
        r = lace_release(**self.args)
        self.assertEqual([s["pulses"] for s in r["sides"]], [0, 0])
        self.assertAlmostEqual(r["free_interval"]["duration_s"], .5)
        self.assertAlmostEqual(r["free_interval"]["max_center_drift_m"], .001)
        np.testing.assert_allclose(r["final_loop_motion_relative_to_knot_m"], [.004, .004])

    def test_rigid_frame_and_units(self):
        q = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0.]])
        baseline = lace_release(**self.args)
        for key in ("ends_m", "knot_m", "loop_marks_m"):
            self.args[key] = np.asarray(self.args[key]) @ q + [.1, .2, .3]
        for key in ("support_normal", "forces_N"):
            self.args[key] = self.args[key] @ q
        r = lace_release(**self.args)
        self.assertEqual(baseline["sides"], r["sides"])
        self.assertAlmostEqual(r["loop_separation_m"]["minimum"], baseline["loop_separation_m"]["minimum"])
        self.assertEqual(r["sides"][0]["peak_force_N"], .02)

    def test_oblique_plane_near_vertical(self):
        self.args["support_normal"] = [1, 2, 3]
        self.args["forces_N"][1][0] = [.1, .2, .3]
        s = lace_release(**self.args)["sides"][0]
        self.assertEqual(s["instantaneous"]["unresolved_frames"], [1])

    def test_bad_input(self):
        for key, value in (("time_s", [0, 0]), ("temporary_grips", [0] * 5 + [.4]),
                           ("support_normal", [0, 0, 0]), ("forces_N", [[0, 0, 0]]),
                           ("knot_m", [[np.nan, 0, 0]] * 6), ("load_tolerance_N", -1)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                lace_release(**{**self.args, key: value})
