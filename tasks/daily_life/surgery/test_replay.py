"""Read the capture back and check the handoff to the friction experiment."""
import json
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from friction_study.prepare import read_arrays, sha
from inspect_replay import HERE, ROOT, load, output_folder, points_at, unpack


class Replay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.meta, cls.raw, cls.data = load()
        cls.seed = read_arrays(HERE / "input" / "input.json")

    def test_clock_and_chapter_boundaries(self):
        m = self.meta
        chapters = [x[0] for x in m["chapters"]]
        self.assertEqual(chapters, sorted(chapters))
        self.assertEqual((len(chapters), chapters[0], chapters[-1]), (133, 0, 15283))
        self.assertEqual(m["frames"] * m["ticks"], 917040)
        for key in ("stage", "detail"):
            c = self.data[key].reshape(m["frames"], 18)
            self.assertTrue(np.isfinite(c).all())
            self.assertTrue((c[:, 12:14] > 0).all())

    def test_geometry_and_seed(self):
        m = self.meta
        info = json.loads((HERE / "input/fixture.json").read_text())
        self.assertEqual(sha(HERE / "bench.py"), info["bench_sha256"])
        self.assertEqual(len(read_arrays(HERE / "input/exterior.json")) + len(self.seed), 23)
        self.assertEqual(info["source_frame"], m["frames"] - 1)
        self.assertEqual(self.seed["p"].shape, (132, 3, 13))
        points = points_at(m, self.data, info["source_frame"])
        self.assertEqual(points.shape, (988, 3))
        np.testing.assert_allclose(points, self.seed["q0"], atol=.5/m["qscale"], rtol=0)
        last = self.data["xf"].reshape(m["frames"], 3, 64)[-1, :, :13]
        np.testing.assert_array_equal(last, self.seed["p0"].astype(np.float32))

    def test_samples(self):
        metrics = self.data["telemetry"].reshape(-1, 12)
        self.assertTrue(np.isfinite(metrics).all())
        np.testing.assert_allclose(metrics[-1, :3], [25.426228, 25.142662, 16.678959],
                                   atol=2e-6, rtol=0)
        np.testing.assert_allclose(metrics[-1, -2:], [.342524, 3.958802], atol=1e-6, rtol=0)

    def test_invalid_streams_and_paths(self):
        self.assertEqual(unpack([[3], 7, -8], 5), [0, 0, 0, 7, -8])
        for bad in ([[100]], [[3, 4]], [True], [32768], [-32769], []):
            with self.assertRaises(ValueError):
                unpack(bad, 1)
        for f in (-1, self.meta["frames"]):
            with self.assertRaises(ValueError):
                points_at(self.meta, self.data, f)
        with self.assertRaises(ValueError):
            output_folder(ROOT / "tasks/daily_life" / "surgery" / "results")


if __name__ == "__main__":
    unittest.main()
