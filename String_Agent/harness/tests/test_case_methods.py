"""Exercise reusable diagnostics without importing any past task solution."""
import importlib
import json
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np

from harness.queries import query, resolve_query
from harness.humanoid.contact_timing import contact_timing
from harness.manipulation.shoelace import grasp_drift, lace_crossings
from harness.manipulation.garment import relax_garment


ROOT = Path(__file__).resolve().parents[2]
VIEW = np.eye(3)


def request(name):
    return json.loads((ROOT / "harness/examples" / (name + ".json")).read_text())


class CaseMethods(unittest.TestCase):
    def test_case_directory_and_queries(self):
        cases = json.loads((ROOT / "harness/config/cases.json").read_text())["cases"]
        routed = [case for case in cases if "guide" in case]
        self.assertEqual({r["category"] for r in routed}, {"soft_body", "humanoid", "robot_arm"})
        for case in routed:
            with self.subTest(case=case["id"]):
                guide, section = case["guide"].split("#")
                self.assertIn("## " + section, (ROOT / guide).read_text().lower())
                name = case["queries"][0]
                self.assertEqual(resolve_query(name)["interface"], "cli_query")
                sample = json.loads((ROOT / case["example"]).read_text())
                out = query(name, sample)
                self.assertEqual(out["provenance"], sample["provenance"])
                self.assertEqual(out["query"], name)
                json.dumps(out, allow_nan=False)

    def test_guard_cuffs_and_preserve_clearance(self):
        args = request("garment")["arguments"]
        report = relax_garment(**args)
        v = np.asarray(report["vertices_m"])
        pins = args["protected"]
        np.testing.assert_array_equal(v[pins], np.asarray(args["vertices_m"])[pins])
        self.assertAlmostEqual(report["max_shift_m"], 0.0003)
        self.assertLess(report["laplacian_rms_after_m"], report["laplacian_rms_before_m"])
        self.assertGreaterEqual(report["edge_ratio_range"][0], .92 - 1e-12)
        self.assertLessEqual(report["edge_ratio_range"][1], 1.08 + 1e-12)
        self.assertEqual(args["vertices_m"][4][-1], .003)

    def test_layer_pairs_share_the_stricter_guard(self):
        args = request("garment")["arguments"]
        v = np.asarray(args["vertices_m"])
        t = np.asarray(args["triangles"])
        args.update(vertices_m=np.vstack([v, v + [0, 0, .001]]),
                    triangles=np.vstack([t, t + len(v)]), weights=[1] * 18,
                    clearance_m=[.003] * 18, pairs=[[i, i+len(v)] for i in range(len(v))])
        report = relax_garment(**args)
        self.assertLess(report["pair_offset_error_m"], 1e-14)
        self.assertEqual(report["protected_shift_m"], 0)
        self.assertGreater(report["max_shift_m"], 0)
        args["pairs"].append([4, 5])
        with self.assertRaises(ValueError):
            relax_garment(**args)

    def test_bad_mesh_inputs(self):
        for invalid in (dict(protected=[-1]), dict(triangles=[[1, 1, 2]]), dict(weights=[1]),
                        dict(max_shift_m=-1), dict(max_edge_change=1), dict(iterations=0),
                        dict(clearance_m=None), dict(guard_rings=1.1)):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                relax_garment(**{**request("garment")["arguments"], **invalid})

    def test_crossing_order_and_view_rotation(self):
        args = request("shoelace")["arguments"]
        a = lace_crossings(**args)["crossings"]
        self.assertEqual([r["toward_viewer"] for r in a], ["second", "first"])
        np.testing.assert_allclose([r["first_index"] for r in a], [.25, .75], atol=1e-14, rtol=0)
        r = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]])
        b = lace_crossings(np.asarray(args["first_m"]) @ r.T, np.asarray(args["second_m"]) @ r.T, r)
        self.assertEqual(a, b["crossings"])

    def test_shared_vertex_once_depth_ambiguity_and_invalid_input(self):
        x = [[-1, 0, 0], [0, 0, 0], [1, 0, 0]]
        y = [[0, -1, .0001], [0, 0, .0001], [0, 1, .0001]]
        hits = lace_crossings(x, y, VIEW, depth_tolerance_m=.0001)["crossings"]
        self.assertEqual(len(hits), 1)
        self.assertEqual(hits[0]["toward_viewer"], "unresolved")
        self.assertEqual(len(lace_crossings(x[:2], y[:2], VIEW)["crossings"]), 1)
        self.assertFalse(lace_crossings(x, x, VIEW)["crossings"])
        with self.assertRaises(ValueError):
            lace_crossings(x, y, -VIEW)
        with self.assertRaises(ValueError):
            lace_crossings(x, [y[0], y[0]], VIEW)

    def test_changing_nearest_point_masks_material_drift(self):
        r = grasp_drift(**request("grasp")["arguments"])
        self.assertEqual(r["nearest_distance_m"], [0, 0])
        self.assertEqual(r["nearest_index"], [1, 0])
        self.assertAlmostEqual(r["max_marked_distance_m"], .01)
        self.assertEqual(r["worst_frame"], 1)

    def test_hand_timing_aggregates_pads_at_one_tick(self):
        r = contact_timing(**request("basketball")["arguments"])["events"]
        self.assertEqual([e["contact"] for e in r], ["right", "floor", "left"])
        self.assertEqual(r[0]["peak_s"], .02)
        self.assertEqual(r[0]["peak_N"], 29)
        self.assertAlmostEqual(r[0]["normal_Ns"], 52 * .002)
        self.assertEqual(len(contact_timing([[0, "hand", 1], [2, "hand", 2]], .005, .009)["events"]), 2)
        for rows in ([[1, "pad", 1], [0, "pad", 1]], [[1, "pad", -1]], [[1, "ball", float("nan")]]):
            with self.assertRaises(ValueError):
                contact_timing(rows, .001, .01)

    def test_previous_imports_and_command_still_work(self):
        for old, new in (("humanoid", "harness.humanoid"), ("mechanics", "String_World.harness.measurements"),
                         ("backends", "String_World.harness.adapters"), ("evolution", "String_World.harness.self_evolution")):
            self.assertIs(importlib.import_module("h4d." + old), importlib.import_module(new))
        outputs = [subprocess.check_output([sys.executable, "-B", "-m", name, "cases", "shoelace"],
                                           cwd=ROOT) for name in ("h4d", "harness")]
        self.assertEqual(outputs[0], outputs[1])
        self.assertEqual(json.loads(outputs[0])[0]["category"], "soft_body")
