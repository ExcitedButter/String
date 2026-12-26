"""Focused tests for the drive compiler and possession boundary.

Run from this directory with python -B -m unittest test_drive.
The full integration test is basketball.sh drive, then drive hold.
"""

import json
from pathlib import Path
import subprocess
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from drive import home, CFG
from drive_motion import release
from score_drive import split, shooting_window, contacts, reception, landing_window

HERE = Path(__file__).resolve().parent


class Drive(unittest.TestCase):
    def test_gather_can_start_with_either_hand(self):
        before = [dict(type="right", begin_s=4.31), dict(type="floor", begin_s=4.61)]
        for left, right in ((4.88425, 4.887), (4.886, 4.88425), (4.88425, 4.88425)):
            events = before + sorted(
                [dict(type="left", begin_s=left), dict(type="right", begin_s=right)],
                key=lambda e: e["begin_s"],
            )
            meet, taps = reception(events)
            self.assertEqual(meet, [left, right])
            self.assertEqual(taps, before)
        self.assertEqual(reception(before), ([], []))
        self.assertEqual(reception(before + [dict(type="left", begin_s=4.88)]), ([], []))

    def test_landing_rounds_release_to_physics_tick(self):
        dt = 0.00025
        time = np.arange(35600) * dt
        k = 26831
        release = (k - 1) * dt + dt
        self.assertGreater(release, time[k])
        force = np.zeros((len(time), 2))
        force[k + 720 : k + 2400] = 100.0
        force[k + 2400] = 2000.0
        landed = landing_window(force, time, release)
        self.assertEqual(landed["contact80_s"], time[k + 720])
        self.assertEqual(landed["foot_max_N"], [100.0, 100.0])
        self.assertAlmostEqual(landed["impulse_Ns"], (2400 - 720) * 200.0 * dt)
        with self.assertRaises(ValueError):
            landing_window(force, time, time[-1])
        with self.assertRaises(ValueError):
            landing_window(force, time, release + dt / 2)

    def test_position_change_only_at_setup(self):
        xml = '<mujoco><keyframe><key name="home" /></keyframe></mujoco>'
        q = np.arange(157, dtype=float)
        v = np.linspace(-1.0, 1.0, 155)
        u = np.arange(71, dtype=float)
        updated = home(xml, q, v, [0.25, -0.125], u)
        key = ET.fromstring(updated).find("keyframe/key")
        p = np.fromstring(key.get("qpos"), sep=" ")
        expected = q.copy()
        expected[[0, 1, -7, -6]] += [0.25, -0.125, 0.25, -0.125]
        np.testing.assert_array_equal(p, expected)
        np.testing.assert_array_equal(q, np.arange(157))
        np.testing.assert_array_equal(np.fromstring(key.get("qvel"), sep=" "), v)
        np.testing.assert_array_equal(np.fromstring(key.get("ctrl"), sep=" "), u)
        for offset in ((0.44, 0.39), [np.nan, 0.0], [0.1]):
            with self.assertRaises(ValueError):
                home(xml, q, v, offset, u)

    def test_release_corrections_are_bound(self):
        spec = json.loads(CFG.read_text())
        edits = spec["release"]
        names = [x["joint"] for x in edits]
        self.assertEqual(len(set(names)), len(names))
        x = np.zeros((945, len(names)))
        y = release(x, names, edits)
        self.assertEqual(np.count_nonzero(y), 4786)
        self.assertFalse(y[:423].any())
        self.assertFalse(y[678:].any())
        self.assertFalse(x.any())
        for bad in (
            edits[:-1],
            edits + edits[:1],
            [dict(edits[0], tick=30), *edits[1:]],
            [dict(edits[0], delta_rad=[np.nan]), *edits[1:]],
        ):
            with self.assertRaises(ValueError):
                release(x, names, bad)

    def test_split_contacts(self):
        f = split(
            [
                (0, "leather", "net_04", 10.0, 0.0),
                (1, "rim_10", "leather", 0.7, 0.0),
                (2, "leather", "glass", 4.0, 0.0),
                (3, "leather", "left_knee", 5.0, 0.0),
                (4, "left_middle_MP", "right_hand_MC", 2.0, 0.0),
                (5, "floor", "leather", 150.0, 0.0),
                (5, "leather", "floor", 240.0, 0.0),
            ],
            6,
        )
        for i, key in enumerate(("net", "rim", "glass", "body", "self", "floor")):
            self.assertEqual(np.flatnonzero(f[key]).tolist(), [i])
        self.assertEqual(f["floor"][5], 390.0)
        self.assertEqual(len(contacts(f)), 1)
        for k, n in ((-1, 1.0), (0, np.nan), (1, -0.01), (2, 2.0)):
            with self.assertRaises(ValueError):
                split([(k, "floor", "leather", n, 0.0)], 2)

    def test_post_basket_touch_is_separate(self):
        events = [
            dict(type=side, begin_s=start)
            for side, start in [
                ("floor", 0.2),
                ("left", 0.5),
                ("right", 0.502),
                ("net", 1.7),
                ("floor", 2.2),
                ("floor", 2.9),
                ("right", 3.0),
            ]
        ]
        shot, later = shooting_window(events, 0.5)
        self.assertEqual(shot, events[1:5])
        self.assertEqual(later, events[-1:])
        # Retain the first floor in the scoring window if the ball is dropped.
        shot, later = shooting_window(events[:3] + [events[4]], 0.5)
        self.assertEqual([row["type"] for row in shot], ["left", "right", "floor"])
        self.assertFalse(later)

    def test_bad_variant_rejected_before_simulation(self):
        for extra in (["stable"], ["hold", "hold"], ["--hold"], ["scheduled"]):
            r = subprocess.run(
                ["bash", str(HERE.parent / "basketball.sh"), "drive", *extra], capture_output=True
            )
            self.assertEqual(r.returncode, 2)
            self.assertIn(b"drive [hold]", r.stderr)


if __name__ == "__main__":
    unittest.main()
