"""Regression tests for the two different O01 edits, including the slow inserts."""
import unittest
from unittest.mock import patch

from court import TASKS, control_model, opponent, poses, scene, schedule
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from Rendering.harness.replay.basketball import frame_info, player_segments
from verify import verify


class BasketballTest(unittest.TestCase):
    def test_film_records(self):
        report = verify()
        self.assertEqual((report["main_frames"], report["special_frames"]), (2307, 608))

    def test_camera_rewinds(self):
        for key, split, tick, step in (
            ("A5", 106, 261, 4), ("A6", 79, 984, 2),
            ("A7", 84, 1298, 2), ("A8", 160, 2318, 2),
        ):
            ticks = [t for _, t in schedule(key)]
            self.assertGreater(ticks[split - 1], ticks[split])
            self.assertEqual(ticks[split:split + 2], [tick, tick + step])
        segment = TASKS["A6"]["segments"][1]
        with patch.dict(segment, step=10), self.assertRaisesRegex(ValueError, "source tick"):
            list(poses("A6"))

    def test_change_home_is_the_only_xml_difference(self):
        change, chain = scene("A3"), scene("A4")
        self.assertNotEqual(change, chain)
        self.assertEqual(change.split(b"<keyframe>")[0], chain.split(b"<keyframe>")[0])
        self.assertNotIn(b"<keyframe>", control_model())

    def test_two_player_cut(self):
        samples = list(poses("Special"))
        info = frame_info("Special", 360, samples[360])
        self.assertEqual((info["source"], info["tick"], info["film_s"]), ("sideline", 0, 7.2))
        self.assertEqual(len(info["joint_position_rad"]), 71)
        self.assertEqual(len(next(opponent())), 52 * 7)
        self.assertEqual(len({name for chain, _ in player_segments() for name in chain}), 52)


if __name__ == "__main__":
    unittest.main()
