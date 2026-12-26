"""Deterministic offline tests. Only generated test patterns are used."""
import ctypes
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from composite import Composite, FRAME, HEIGHT, WIDTH
from lighting import PANELS, SURFACES
from movie import check_space, hud, produce, psnr, reduction, sha


class CameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scratch = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.scratch.cleanup)
        cls.so = Path(cls.scratch.name) / "finish.so"
        subprocess.run(["g++", "-std=c++17", "-shared", "-O2", "-fPIC",
                        "-Wall", "-Wextra", "-Werror", str(Path(__file__).with_name("finish.cpp")),
                        "-o", str(cls.so)], check=True)

    def blank(self, level=197):
        size = WIDTH*HEIGHT
        return bytearray([level])*size + bytearray([128])*(size//2)

    def test_hud_and_seam(self):
        source = bytearray(range(256))*(FRAME//256)
        self.assertEqual(len(source), FRAME)
        original = hud(source)
        self.assertEqual(len(original), (WIDTH*136 + 4*944)*3//2)
        with Composite(self.so) as comp:
            self.assertEqual(hud(comp.apply(source)), original)

    def test_no_bleed_or_history(self):
        frame = self.blank()
        variant = frame.copy()
        for y in range(60, 1004):
            variant[y*WIDTH+1180:(y+1)*WIDTH] = bytes([24])*740
        with Composite(self.so) as comp:
            first = comp.apply(frame.copy())
            second = comp.apply(variant)
            self.assertEqual(comp.apply(frame.copy()), first)
            a, b = reduction(first), reduction(second)
            self.assertEqual(a[0].tobytes(), b[0].tobytes())
            self.assertLess(psnr(a[1], b[1]), 20)

    def test_shoulder_and_glints(self):
        frame = self.blank()
        x, y = 1500, 508
        k = y*WIDTH+x
        flat = self.blank(218)
        frame[k] = 218
        with Composite(self.so) as comp:
            comp.apply(frame)
            comp.apply(flat)
        self.assertLess(flat[k], 200)
        self.assertGreater(frame[k], flat[k]+12)
        self.assertGreater(frame[WIDTH*HEIGHT+y//2*(WIDTH//2)+x//2], 128)
        self.assertLess(frame[WIDTH*HEIGHT*5//4+y//2*(WIDTH//2)+x//2], 128)

    def test_shadow_variant(self):
        with Composite(self.so) as normal, Composite(self.so, True) as low:
            a = normal.apply(self.blank(118))
            b = low.apply(self.blank(118))
            self.assertGreater(b[500*WIDTH+500], a[500*WIDTH+500])

    def test_reject_invalid_calls(self):
        with Composite(self.so) as comp:
            with self.assertRaises(ValueError):
                comp.apply(bytearray(4))
            raw = (ctypes.c_ubyte*FRAME)()
            for offset in (1, 1200, -2):
                self.assertEqual(comp.lib.finish(comp.lenses[0], raw, WIDTH, HEIGHT, offset, 0), -1)
            self.assertFalse(comp.lib.make_lens(1175, 944, 0, 0))
        with self.assertRaises(ValueError):
            comp.apply(self.blank())

    def test_short_film(self):
        root = Path(self.scratch.name)
        src, dst = root/"source.mp4", root/"candidate.mp4"
        release = root/"source.release.json"
        # Moving vertical stripes in both cameras and a patterned overlay.
        command = ["ffmpeg", "-v", "error", "-nostdin", "-threads", "1", "-filter_threads", "1",
                   "-f", "rawvideo", "-s", "1920x1080", "-pix_fmt", "yuv420p", "-r", "24", "-i", "-",
                   "-vf", "setsar=1", "-c:v", "libx264", "-threads:v", "1", "-crf", "16",
                   "-colorspace", "bt709", "-color_range", "tv", "-color_primaries", "bt709",
                   "-color_trc", "bt709", "-video_track_timescale", "24000", str(src)]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as writer:
            for n in range(6):
                frame = self.blank()
                stripe = bytes([140])*48 + bytes([210])*48
                row = (stripe[4*n:]+stripe[:4*n])*20
                frame[:WIDTH*HEIGHT] = row*HEIGHT
                writer.stdin.write(frame)
            writer.stdin.close()
            self.assertEqual(writer.wait(), 0)
        original = dict(sha256=sha(src), cues=[[0, "start"]], poster_ms=90)
        release.write_text(json.dumps(original))
        produce(src, release, dst, self.so, False, 18, 10_000_000, 320_000_000)
        self.assertEqual(sha(src), original["sha256"])
        self.assertEqual(json.loads(dst.with_suffix(".release.json").read_text()),
                         original | {"sha256": sha(dst)})
        self.assertEqual(json.loads(dst.with_suffix(".checks.json").read_text())["decoded_frames"], 6)

    def test_reject_in_place_and_low_space(self):
        folder = Path(self.scratch.name)
        with self.assertRaises(ValueError):
            produce(None, None, folder/"latest.mp4", self.so, False, 18, 1000, 1000)
        with self.assertRaises(OSError):
            check_space(folder, 1, 0)


class RigTests(unittest.TestCase):
    def test_materials(self):
        for surface in SURFACES.values():
            for x in (*surface.rgb, surface.roughness, surface.metal, surface.transmission,
                      surface.coat, surface.anisotropy):
                self.assertTrue(0 <= x <= 1)
            self.assertLessEqual(surface.transmission+surface.metal, 1)
        self.assertGreater(SURFACES["brushed"].roughness, SURFACES["polished"].roughness)
        self.assertGreater(SURFACES["glass"].ior, 1.)

    def test_rig(self):
        self.assertEqual(len({p.name for p in PANELS}), len(PANELS))
        for p in PANELS:
            self.assertGreater(min(p.width, p.height, p.watts), 0)
            self.assertNotEqual(p.position, p.aim)
        self.assertTrue(any(p.height/p.width >= 8 for p in PANELS))


if __name__ == "__main__":
    unittest.main()
