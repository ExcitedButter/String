"""Physical and interface regressions independent of the machine's speed."""
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from realtime import HERE, MODES, World, checked, outside, output_dir, preset
from benchmark import quantile, time_run


class Integration(unittest.TestCase):
    def test_rates_and_spatial_resolution(self):
        for name in ("fast", "balanced", "fine"):
            cfg = preset(name)
            with World(cfg) as w:
                self.assertEqual(len(w.field("gas_velocity")), cfg["gas"]["grid"]**3)
                self.assertEqual(len(w.field("water_position")), 24*cfg["liquid"]["scale"]**3)
                self.assertEqual(len(w.field("soft_position")), cfg["soft"]["nodes"]**2)
                self.assertAlmostEqual(w.step()["time_s"], 1/cfg["hz"])

    def test_quiescent_and_forced_gas(self):
        with World(modes=("gas",)) as w:
            for _ in range(12):
                self.assertEqual(w.step(wind=0)["gas_max_m_s"], 0)
            for _ in range(50):
                state = w.step(wind=3)
                self.assertLess(state["div_after_s_inv"], state["div_before_s_inv"])
            self.assertGreater(state["gas_max_m_s"], .5)
            self.assertLess(state["div_after_s_inv"], .3*state["div_before_s_inv"])
            self.assertNotIn("ball_z", state)

    def test_liquid_column(self):
        with World(modes=("liquid",)) as w:
            first = w.state()
            points = w.field("water_position")
            self.assertAlmostEqual(first["water_mass_kg"], .36*.27*.18*1000)
            for _ in range(w.hz):
                s = w.step()
            self.assertLess(s["water_z"], first["water_z"]-.02)
            self.assertLess(s["water_x"], first["water_x"]-.05)
            self.assertLess(s["peak_cfl"], .4)
            self.assertLess(s["peak_compression"], .15)
            self.assertEqual(first["water_mass_kg"], s["water_mass_kg"])
            new = w.field("water_position")
            self.assertEqual(len(points), len(new))
            for x, y, z in new:
                self.assertTrue(.14 <= x <= .86 and .365 <= y <= .635 and 0 <= z <= 1)

    def test_rigid_free_flight_friction_and_bounce(self):
        with World(modes=("rigid",)) as w:
            for _ in range(6):
                s = w.step()
            self.assertAlmostEqual(s["ball_z"], .76-4.905*.1**2, delta=.002)
            self.assertAlmostEqual(s["ball_vz"], -.981, delta=.004)
            vertical = []
            for _ in range(60):
                s = w.step()
                vertical.append(s["ball_vz"])
                self.assertAlmostEqual(sum(s["q"+i]**2 for i in "wxyz"), 1, places=11)
                self.assertGreaterEqual(s["ball_z"], .085)
            self.assertGreater(max(vertical), 1.)
            self.assertNotEqual(s["ball_wy"], 3)

    def test_coupled_cloth_rope_and_volume(self):
        for geo in ("cloth", "rope", "solid"):
            with self.subTest(geometry=geo):
                cfg = preset()
                cfg["soft"]["geometry"] = geo
                with World(cfg) as w:
                    for _ in range(w.hz):
                        s = w.step()
                    self.assertGreater(s["soft_contacts"], 0)
                    self.assertGreater(s["water_contacts"], 0)
                    self.assertLess(s["pin_error_m"], 1e-12)
                    self.assertLess(s["peak_strain"], .15)
                    self.assertGreater(s["min_volume_ratio"], .8)
                    self.assertGreater(s["peak_strain"], .0001)
                    self.assertLess(s["peak_compression"], .15)

    def test_air_load_and_control_channels(self):
        with World(modes=("gas", "soft")) as a, World(modes=("soft",)) as b:
            for _ in range(50):
                self.assertLess(a.step()["pin_error_m"], 1e-12)
                b.step()
            self.assertGreater(a.state()["soft_x"]-b.state()["soft_x"], .01)
        with World() as a, World() as b:
            for _ in range(6):
                s = a.step(tank_accel=2, force=(0, 0, 1), pin=(.025, 0, 0))
                base = b.step()
            self.assertAlmostEqual(s["pin_x"], .025)
            self.assertGreater(s["ball_z"], base["ball_z"])
            self.assertGreater(s["water_x"], base["water_x"])

    def test_clock_no_shortcuts(self):
        with World() as a, World() as b:
            for _ in range(30):
                a.step()
                b.step()
            self.assertEqual(a.state(), b.state())
            self.assertEqual(a.state()["time_s"], .5)
        row = time_run(preset(), MODES, .5)
        self.assertEqual(row["frames"], 30)
        self.assertEqual(row["simulated_s"], .5)
        self.assertGreater(row["rtf"], 0)
        self.assertLessEqual(row["p99_ms"], row["max_ms"])
        self.assertEqual(quantile(list(range(1, 101)), .99), 99)

    def test_impact_audio(self):
        with World(modes=("rigid", "audio")) as w:
            self.assertEqual(set(w.state()).intersection({"solid_x", "soft_x"}), set())
            first = None
            for i in range(w.hz):
                state = w.step()
                block = w.audio()
                self.assertTrue(block.readonly)
                self.assertEqual(len(block), 800)
                self.assertEqual(state["audio_samples"], (i+1)*800)
                if first is None and state["audio_rms"] > 1e-6:
                    first = i
                    self.assertGreater(state["wall_contacts"], 0)
                self.assertAlmostEqual(sum(x*x for x in block)/len(block), state["audio_rms"]**2)
            self.assertTrue(18 <= first <= 26)
            self.assertEqual(state["audio_samples"], 48000)
            self.assertTrue(0 < state["audio_peak"] <= 1)
        with World(modes=("rigid",)) as w, self.assertRaises(ValueError):
            w.audio()

    def test_separate_elastic_solid(self):
        with World(modes=("soft", "solid")) as w:
            rest = w.field("solid_position")
            self.assertEqual(len(rest), 108)
            self.assertEqual(len(w.field("soft_position")), 169)
            for _ in range(30):
                state = w.step()
            self.assertNotEqual(rest, w.field("solid_position"))
            self.assertTrue(.9 < state["solid_min_volume_ratio"] <= 1.)
            self.assertLess(state["solid_pin_error_m"], 1e-12)
            self.assertGreater(state["solid_peak_strain"], 0.)

    def test_reject_invalid_inputs(self):
        for section, field, bad in [
            ("liquid", "scale", 8), ("liquid", "hz", 60), ("soft", "nodes", 0),
            ("soft", "geometry", "surface"), ("gas", "grid", 3.2),
            ("gas", "hz", 59), ("solid", "nodes", 2), ("audio", "modes", 9),
            ("audio", "sample_rate_hz", 48001), ("rigid", "mass_kg", math.nan)
        ]:
            cfg = preset()
            cfg[section][field] = bad
            with self.assertRaises(ValueError):
                checked(cfg, MODES)
        for modes in ((), ("wrong",), ("audio",), ("gas", "gas")):
            with self.assertRaises(ValueError):
                checked(preset(), modes)
        with self.assertRaises(ValueError):
            outside(HERE)
        with World() as w:
            for invalid in (dict(wind=float("inf")), dict(pin=[0, 1]), dict(force=[50, 0, 0])):
                with self.assertRaises(ValueError):
                    w.step(**invalid)
            self.assertEqual(w.state()["time_s"], 0)
        with self.assertRaises(RuntimeError):
            w.step()

    def test_momentum_and_volume(self):
        root = output_dir()
        root.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=root) as temp:
            exe = Path(temp)/"numerics"
            subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall",
                            "-Wextra", "-Werror", str(HERE/"tests"/"numerics.cpp"),
                            "-o", str(exe)], check=True, env=dict(os.environ, TMPDIR=temp))
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
