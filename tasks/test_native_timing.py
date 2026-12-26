"""Native timing must run the canonical task and change only its sampling."""
from contextlib import redirect_stderr, redirect_stdout
import copy
import importlib.util
from io import StringIO
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tasks import audit, realtime, run


class NativeTiming(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.base = Path(folder.name).resolve()
        env = patch.dict(os.environ, SW_OUT=str(self.base), SW_PY=sys.executable)
        env.start()
        self.addCleanup(env.stop)

    def plan(self, *argv):
        out = StringIO()
        with redirect_stdout(out):
            run.main([*argv, "--plan"])
        return json.loads(out.getvalue())

    def test_reference_plans_are_identical(self):
        variants = dict(water_pour="robot", snowball="simulation", bread="tear",
                        shuffle="simulation", harp="performance", paper_plane="coupled")
        self.assertEqual(set(realtime.SCENES), set(variants))
        for task, variant in variants.items():
            with self.subTest(task=task):
                original = self.plan(task, "--variant", variant)
                timed = self.plan(task, "--realtime")
                metadata = timed.pop("realtime")
                self.assertFalse(metadata["sampling_changed"])
                self.assertEqual(timed, original)
                if metadata["per_cell"] is not None:
                    explicit = self.plan(task, "--realtime", "--per-cell", str(metadata["per_cell"]))
                    self.assertEqual(explicit, dict(original, realtime=metadata))

    def test_only_native_sampling_is_accepted(self):
        bad = [["water_pour", "--per-cell", "1"], ["--realtime", "box"],
               ["--realtime", "harp", "--variant", "performance", "--per-cell", "1"],
               ["--realtime", "water_pour", "--variant", "trajectory"],
               ["--realtime", "water_pour", "--wall-tick", "8730"],
               ["--realtime", "paper_plane", "--variant", "shell"],
               ["--realtime", "bread", "--variant", "knife"]]
        for task, invalid in {"bread": [1], "shuffle": [1], "paper_plane": [1],
                              "snowball": [-1, 0, 4], "water_pour": [0, 1.5, 3]}.items():
            bad.extend([task, "--realtime", "--per-cell", str(x)] for x in invalid)
        for argv in bad:
            with self.subTest(argv=argv), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                run.parse(argv)

    def test_public_entry_and_water_command(self):
        entry = run.ROOT / "String_World/solvers/realtime/benchmark.py"
        process = subprocess.run([sys.executable, "-B", entry, "water_pour", "--per-cell", "1", "--plan"],
                                 cwd=self.base, capture_output=True, check=True, text=True)
        timed = json.loads(process.stdout)
        self.assertEqual(timed, self.plan("water_pour", "--realtime", "--per-cell", "1"))
        reference = self.plan("water_pour", "--realtime")
        self.assertEqual(timed["commands"][:-2], reference["commands"][:-4])
        self.assertEqual(timed["expected"], reference["expected"][:-2])
        self.assertIn("cell_culture/pour/run/samples.json", timed["expected"])
        simulate, check = timed["commands"][-2:]
        self.assertEqual(simulate, reference["commands"][-4] + ["--per-cell", "1"])
        self.assertEqual(check, reference["commands"][-3] + ["--per-cell", "1"])
        moved = list(check)
        moved[-3] = "/moved/run/comparison.json"
        self.assertEqual(audit.sampling_command(check), audit.sampling_command(moved))
        self.assertNotEqual(audit.sampling_command(check), audit.sampling_command(moved[:-2] + ["--per-cell=2"]))
        # Capture the actual shell invocation without importing Warp or using CUDA.
        probe = self.base / "python probe"
        probe.write_text('#!/bin/bash\nprintf "%s\\0" "$@"\n')
        probe.chmod(0o700)
        output = self.base / "water solve"
        env = dict(os.environ, SW_PY=str(probe), RUN=str(output))
        process = subprocess.run(simulate, cwd=run.ROOT, env=env, capture_output=True, check=True)
        recipe = json.loads((run.ROOT / "tasks/daily_life/cell_culture/pour/configs/pour.json").read_text())["run"]
        self.assertEqual(process.stdout.decode().split("\0")[:-1],
                         [str(run.ROOT / recipe["script"]), "--out", str(output), *recipe["args"],
                          "--quarter-ticks", "8521", "8865", "--per-cell", "1"])

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "requires the numerical task environment")
    def test_snow_preserves_the_entire_solver_command(self):
        from String_World.harness.mpm.trajectory import sampling
        original = json.loads((run.ROOT / "tasks/daily_life/snowball/scene.json").read_text())
        self.assertEqual(original["args"][original["args"].index("--per-cell") + 1], "3")
        for density in (1, 2, 3):
            expected = copy.deepcopy(original)
            expected["args"][expected["args"].index("--per-cell") + 1] = str(density)
            self.assertEqual(sampling(original, density), expected)
        self.assertEqual(sampling(original, None), original)
        for spec, density in ((dict(original, scene="tear"), 1), (original, 0), (original, 4)):
            with self.assertRaises(ValueError):
                sampling(spec, density)

    @unittest.skipUnless(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"),
                         "the water observations require NumPy and SciPy")
    def test_water_volume_and_surface_tension(self):
        from tasks.daily_life.cell_culture.pour.check import check_sampling, HERE, REFERENCE, timing
        check_sampling(REFERENCE, 2)
        measured = timing(HERE / "out/run", REFERENCE["summary"], REFERENCE["dt"], REFERENCE["n_particles"])
        self.assertEqual(measured["simulated_s"], 22)
        self.assertEqual(measured["intervals_over_budget"], measured["source_intervals"])
        self.assertAlmostEqual(1 / measured["rtf"], 105.33, places=2)
        sparse = dict(copy.deepcopy(REFERENCE), spacing=.00125, n_particles=20020, volume_ml=39.1015625)
        check_sampling(sparse, 1)
        for key, value in (("n_particles", 20021), ("spacing", .000625), ("volume_ml", 39.146)):
            with self.assertRaises(ValueError):
                check_sampling(dict(sparse, **{key: value}), 1)
        for key in ("gamma", "gamma_eff", "flat_energy_factor"):
            with self.assertRaises(ValueError):
                check_sampling(dict(sparse, surface_tension=dict(sparse["surface_tension"], **{key: 0})), 1)

    def test_distinct_clocks_and_incomplete_timing(self):
        data = dict(particles=20020, timing=dict(simulated_s=22, synchronized_compute_s=220,
                    intervals_over_budget=660, source_intervals=660))
        (self.base / "comparison.json").write_text(json.dumps(data))
        report = realtime.report("water_pour", self.base)
        self.assertEqual((report["rtf"], report["over_interval_budget"]), (.1, 660))
        self.assertFalse(report["meets_average_rate"])
        timing = dict(simulated_s=1., step_time_s=.5, over_step_budget=3, steps=500)
        (self.base / "timing.json").write_text(json.dumps(timing))
        for scene in ("harp", "shuffle", "paper_plane"):
            report = realtime.report(scene, self.base)
            self.assertTrue(report["meets_average_rate"])
            self.assertEqual(report["over_step_budget"], 3)
        (self.base / "logs").mkdir()
        log = self.base / "logs/01.log"
        for task, tag in (("bread", "tear"), ("snowball", "snow")):
            header = f"[{tag}] 5000 particles, grid 192^3, dt 4.89e-05, 682 substeps, 30 frames\n"
            for count, cost in ((29, 2.), (30, 0.)):
                log.write_text(header + f"[done] {count} frames in {cost}s -> run\n")
                with self.assertRaises(ValueError):
                    realtime.report(task, self.base)
            log.write_text(header + "[done] 30 frames in 2.0s -> run\n")
            self.assertEqual(realtime.report(task, self.base)["rtf"], .5)

    def test_failed_physical_verdict_does_not_erase_a_complete_timing(self):
        args = run.parse(["snowball", "--realtime", "--per-cell", "1"])
        log = ("[snow] 21000 particles, grid 192^3, 682 substeps, 1977 frames\n"
               "[done] 1977 frames in 2000.0s -> run\nsnowball: FAIL")
        stage = [sys.executable, "-B", "-c", f"print({log!r})\nraise SystemExit(1)"]
        folder = self.base / "failed"
        with redirect_stdout(StringIO()), self.assertRaisesRegex(ValueError, "Stage 1"):
            run.execute(args, folder, dict(os.environ), {"commands": [stage]})
        saved = json.loads((folder / "receipt.json").read_text())
        self.assertEqual(saved["status"], "failed")
        self.assertEqual(saved["timing"]["frames"], 1977)
        self.assertFalse(saved["timing"]["meets_average_rate"])

    def test_audit_does_not_count_changed_sampling_as_a_reference(self):
        args = run.parse(["snowball", "--realtime", "--per-cell", "1", "--prepare"])
        engine = run.runtime(self.base.parent, args.task, args.variant)
        commands, expected = run.plan(args, engine.environment(self.base), self.base)
        (self.base / "logs").mkdir()
        (self.base / "logs/01.log").write_text("checked\n")
        flags = json.loads((run.ROOT / "tasks/daily_life/snowball/scene.json").read_text())["args"]
        flags[flags.index("--per-cell") + 1] = "1"
        (self.base / "inputs.json").write_text(json.dumps(dict(per_cell=1, solver_args=flags)))
        data = dict(task=args.task, variant=args.variant, status="prepared", preparation=True,
                    profile=engine.profile, build=engine.build, commands=commands, realtime=args.benchmark,
                    steps=[dict(log="logs/01.log", status="done", returncode=0)], expected=expected,
                    outputs=run.inspect_outputs(args, self.base, expected), elapsed_seconds=1.,
                    sources={s: run.digest(run.ROOT / s) for s in ("tasks/run.py", "tasks/runtime.py")})
        result = audit.verify(self.base, data)
        self.assertTrue(result["sampling_changed"])
        self.assertEqual(result["realtime"], args.benchmark)
        self.assertNotIn("timing", result)
        for status in ("prepared", "completed"):
            entry = dict(result, task=args.task, variant=args.variant, status=status)
            coverage = audit.summarize([entry])["coverage"]
            self.assertIn("snowball/simulation", coverage["inputs"]["missing"])
            self.assertIn("snowball/simulation", coverage["all"]["missing"])
        for changed in (dict(data, timing={}), dict(data, realtime=realtime.settings("snowball")),
                        dict(data, realtime=None)):
            with self.assertRaises(ValueError):
                audit.verify(self.base, changed)
        flags[flags.index("--n-grid") + 1] = "64"
        (self.base / "inputs.json").write_text(json.dumps(dict(per_cell=1, solver_args=flags)))
        with self.assertRaisesRegex(ValueError, "solver arguments"):
            audit.verify_benchmark(self.base, data)

    def test_water_audit_checks_every_observation_and_timing(self):
        data = dict(particles=20020, per_cell=1, saved_frames=661,
                    timing=dict(simulated_s=22, synchronized_compute_s=220,
                                intervals_over_budget=660, source_intervals=660),
                    boundaries=dict(states=920, particle_samples=920 * 20020))
        (self.base / "comparison.json").write_text(json.dumps(data))
        folder = self.base / "cell_culture/pour/run"
        folder.mkdir(parents=True)
        (folder / "run.json").write_text(json.dumps(dict(n_particles=20020, dx=.00125, spacing=.00125)))
        ticks = [dict(frame=t // 4, quarter=t % 4) for t in range(8521, 8866) if t % 4]
        (folder / "samples.json").write_text(json.dumps(ticks))
        receipt = dict(task="water_pour", preparation=False, realtime=realtime.settings("water_pour", per_cell=1),
                       timing=realtime.report("water_pour", self.base))
        audit.verify_benchmark(self.base, receipt)
        with self.assertRaisesRegex(ValueError, "timing"):
            audit.verify_benchmark(self.base, dict(receipt, timing=dict(receipt["timing"], rtf=1)))
        ticks[1] = ticks[0]
        (folder / "samples.json").write_text(json.dumps(ticks))
        with self.assertRaisesRegex(ValueError, "observation"):
            audit.verify_benchmark(self.base, receipt)


@unittest.skipUnless(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"),
                     "the offline measurements require NumPy and SciPy")
class SamplingMeasurements(unittest.TestCase):
    def test_occupancy_uses_every_particle_in_each_lattice(self):
        import numpy as np
        from tasks.compare_sampling import FillCurve
        for n in (2, 16):
            cup = FillCurve(n, 1., 1., .1)
            points = np.zeros((n, 3))
            points[:, 2] = 1.5
            cup.observe(4, points)
            points[:n//2, 2] = .5
            cup.observe(5, points)
            self.assertEqual(cup.report()["counts"], [(4, 0), (5, n//2)])
            with self.assertRaises(ValueError):
                cup.observe(6, points[:-1])

    def test_a_dropped_pick_can_end_near_the_target(self):
        from tasks.compare_sampling import displacement
        path = [[0, 0, .1], [0, 0, .112], [0, 0, .1], [0, -.005, .1], [0, 0, .1]]
        result = displacement(path, 2)
        self.assertAlmostEqual(result["peak_lift_mm"], 12)
        self.assertAlmostEqual(result["net_lift_mm"], 0)
        self.assertAlmostEqual(result["carry_y_mm"], 0)
        self.assertAlmostEqual(result["max_abs_carry_y_mm"], 5)
        with self.assertRaises(ValueError):
            displacement(path, 4)
        path[-1][0] = float("nan")
        with self.assertRaises(ValueError):
            displacement(path, 2)


if __name__ == "__main__":
    unittest.main()
