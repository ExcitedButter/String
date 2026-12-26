"""Control cases for the independent checks on archived and solved sensor data."""
from importlib.util import find_spec
import json
from pathlib import Path
import sys
import tempfile
import unittest

TASKS = Path(__file__).resolve().parent / "daily_life"
sys.path.insert(0, str(TASKS.parents[1]))


@unittest.skipUnless(find_spec("numpy"), "numerical signal checks")
class SensorChecks(unittest.TestCase):
    def test_archived_pluck_direction_and_duration_for_all_47_notes(self):
        from tasks.daily_life.harp.make_pluck import scene
        cases = sorted((TASKS / "harp/configs").glob("av_pluck_*.json"))
        self.assertEqual(len(cases), 47)
        for case in cases:
            note = case.stem.removeprefix("av_pluck_")
            tag, trial = scene(note)
            self.assertEqual(tag, case.stem)
            original = json.loads(case.read_text())
            for cfg in (trial, original):
                cfg["simulation"].pop("output_dir")
            self.assertEqual(trial, original, note)
        for note in ("B2", "D1"):
            self.assertEqual(scene(note)[1]["simulation"]["frames"], 1637)
            self.assertEqual(scene(note, direction="0.8,0.6,0")[1]["simulation"]["frames"], 1654)
        with self.assertRaises(ValueError):
            scene("A4", direction="0,0,0")

    def test_sample_errors_do_not_trim_or_overflow(self):
        import numpy as np
        from tasks.check_audio import sample_errors
        a = np.array([[-32768, 0], [0, 1]], dtype=np.int16)
        b = np.array([[32767, 0], [0, 1]], dtype=np.int16)
        error = sample_errors(a, b)
        self.assertEqual(error["peak_error_lsb"], 65535)
        self.assertEqual(error["different_samples"], 1)
        self.assertNotIn("peak_error_lsb", sample_errors(a[:1], b))

    def test_swapped_channels_fail_even_with_correct_times(self):
        from tasks.check_audio import locate, read_sound
        folder = TASKS / "clutter/out"
        clip = json.loads((folder / "labels.json").read_text())["clips"][0]
        samples = read_sound(folder / clip["file"], 2)
        self.assertTrue(locate("clutter", clip, samples)["passed"])
        swapped = locate("clutter", clip, samples[:, ::-1])
        self.assertFalse(swapped["passed"])
        self.assertFalse(swapped["lateral_match"])

    def test_keep_terminal_cue_separate_from_route(self):
        from tasks.check_audio import locate, read_sound
        folder = TASKS / "tabledrop/out"
        clips = json.loads((folder / "labels.json").read_text())["clips"]
        clip = next(c for c in clips if c["file"] == "drop_back_s2.wav")
        measured = locate("tabledrop", clip, read_sound(folder / clip["file"], 2))
        self.assertLess(measured["max_error_ms"], .05)
        self.assertFalse(measured["lateral_match"])
        self.assertFalse(measured["passed"])

    def test_reject_reusing_source_as_new_measurement(self):
        from tasks.check_audio import audit
        from tasks.daily_life.harp.tactile.compare import compare
        with self.assertRaisesRegex(ValueError, "independently"):
            audit("selfdrop", TASKS)
        with self.assertRaisesRegex(ValueError, "independently"):
            compare("harp_play", TASKS / "harp/tactile/out/harp_play_tacmap.npz")

    def test_shakebox_requires_equal_gain_even_when_audio_matches(self):
        import shutil
        from tasks.check_audio import audit
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            folder = root / "shakebox/out_phys"
            folder.mkdir(parents=True)
            for path in (TASKS / "shakebox/out_phys").glob("shake_*"):
                if path.suffix in (".json", ".wav"):
                    shutil.copyfile(path, folder / path.name)
            self.assertTrue(audit("shakebox", root, True)["passed"])
            report = folder / "shake_fixed_sound.json"
            data = json.loads(report.read_text())
            data["gain"] *= 2
            report.write_text(json.dumps(data))
            check = audit("shakebox", root, True)
            self.assertEqual(check["identical"], 2)
            self.assertTrue(check["event_records_equal"])
            self.assertFalse(check["matched_gain_and_noise"])
            self.assertFalse(check["passed"])
        with self.assertRaisesRegex(ValueError, "optional"):
            audit("harp", physical=True)

    def test_contact_mask_and_changed_measurements(self):
        import numpy as np
        from unittest.mock import patch
        from tasks.daily_life.harp.tactile import compare
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "out").mkdir()
            reference = root / "out/test_tacmap.npz"
            trial = root / "trial.npz"
            fields = dict(time_s=[.0, .002], nodes_in_contact=[[0], [1]],
                          depth_mm=[[.1], [0.]], force_normal_N=[[0.], [1.]],
                          force_point_m=[[[np.nan]*3], [[1., 2., 3.]]])
            np.savez(reference, **fields)
            with patch.object(compare, "HERE", root):
                np.savez(trial, **fields)
                report = compare.compare("test", trial)
                self.assertEqual(report["changed"], [])
                self.assertEqual((report["depth_only"], report["force_only"]), (1, 1))
                fields["force_normal_N"][1][0] = 2.
                np.savez(trial, **fields)
                self.assertEqual(compare.compare("test", trial)["changed"], ["force_normal_N"])
                fields["force_point_m"][0][0][0] = 0.
                np.savez(trial, **fields)
                with self.assertRaisesRegex(ValueError, "force_point_m"):
                    compare.compare("test", trial)


if __name__ == "__main__":
    unittest.main()
