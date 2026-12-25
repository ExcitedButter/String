"""Run actual candidates through the finite supervisor and independent reference."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
import wave

import numpy as np

from String_World.harness.__main__ import main
from String_World.harness.self_evolution import benchmark, film, writer
from harness.io import read_json
from harness.physics_gate import authorize


class SolverEvolutionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="solver study ")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.work = self.root / "run one"

    def execute(self, *args, expected=0):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = main(["evolve-solver", str(self.work), *map(str, args)])
        self.assertEqual(code, expected, err.getvalue())
        return json.loads(err.getvalue().strip().splitlines()[-1] if expected == 2 else out.getvalue())

    def test_film_iterations_and_fresh_reference(self):
        result = self.execute()
        self.assertEqual(result["trials"], 5)
        self.assertEqual(result["status"], "passed")
        expected = [385.221936, 82.019671, 3.332727, 1.474719, 0.696196]
        for i, reference in enumerate(expected, 1):
            folder = self.work / f"round-{i:02d}"
            row = read_json(folder / "score.json")
            self.assertAlmostEqual(row["rms_um"], reference, places=5)
            self.assertEqual(row["pairs"], 1220)
            self.assertEqual(row["passed"], i == 5)
            self.assertEqual(row["substeps"], [1, 504, 504, 1008, 2016][i - 1])
            self.assertTrue((folder / "change.diff").read_text())
            run = read_json(folder / "run/run.json")
            self.assertEqual(run["physics_gate"]["phase"], "solver_regression")
            self.assertEqual(run["status"], "completed")
        self.assertTrue(self.execute("--verify")["verified"])
        self.assertGreater(result["best"]["control_rms_um"], 1)
        self.assertEqual(Path(result["solver"]).read_text(), writer.source("velocity_first", 2016))
        self.assertIsNone(result["report"])
        self.assertFalse((self.work / "report.html").exists())
        self.assertEqual(read_json(self.work / "summary.json")["trials"], 5)
        self.execute("--resume", expected=2)

    def test_film_chains_repair_both_failures_and_produce_audio(self):
        first = self.execute("--film", "--step")
        self.assertEqual(first["status"], "paused")
        self.assertEqual(first["best"]["fail"], "ends")
        self.assertIsNone(first["audio"])
        self.assertIn("substeps(case)", (self.work / "NEXT.md").read_text())
        self.assertTrue(self.execute("--verify")["verified"])
        result = self.execute("--resume")
        self.assertEqual((result["status"], result["trials"]), ("passed", 3))
        for i, failure in enumerate(("ends", "step", "none"), 1):
            folder = self.work / f"round-{i:02d}"
            row = read_json(folder / "score.json")
            self.assertEqual(row["fail"], failure)
            self.assertEqual([c["failure"] for c in row["check"]], [failure]*4)
            self.assertTrue(row["improved"])
            for j, case in enumerate(row["check"]):
                k = [1250, 1600, 2000, 2500][j]
                n = 16 + 4*j
                count = k if i == 3 else 1
                self.assertEqual(case["substeps"], count)
                self.assertAlmostEqual(case["step"], (k/count)*np.cos(np.pi/(2*n)))
                drift = (k/2)**2 * np.sin(np.pi/n) if i == 1 else 0.
                self.assertAlmostEqual(case["ends"], drift)
                if i == 3:
                    self.assertLess(case["defect"], 1e-9)
                    self.assertLess(case["operator_residual"], 1e-10)
                    self.assertLess(case["worst_loss"], 1e-10)
                    self.assertLess(case["body_residual"], 1e-10)
                    self.assertTrue(0 < case["modeEnergyRatio"] < 1)
        with wave.open(result["audio"]) as sound:
            self.assertEqual((sound.getnchannels(), sound.getframerate()), (1, 48000))
            pcm = np.frombuffer(sound.readframes(sound.getnframes()), "<i2").reshape(4, 28800)
        self.assertFalse(pcm[:, 24000:].any())
        peaks = 2*np.abs(np.fft.rfft(pcm[:, :24000])).argmax(axis=1)
        np.testing.assert_allclose(peaks, [220, 440, 660, 880], atol=2)
        self.assertTrue(self.execute("--verify")["verified"])
        spec = read_json(self.work / "round-03/run/spec.json")
        with self.assertRaises(ValueError):
            authorize(dict(spec, argv=["other-worker"]))
        for name in ("response.wav", "round-03/change.diff", "solver.py"):
            path = self.work / name
            original = path.read_bytes()
            path.write_bytes(original + b" ")
            self.execute("--verify", expected=2)
            path.write_bytes(original)
        self.assertTrue(self.execute("--verify")["verified"])

    def test_preserving_energy_without_motion_does_not_pass_the_chain_check(self):
        code, _ = film.propose([])
        candidate = self.root / "stationary.py"
        code = code.replace("return 1", 'return case["count"]')
        candidate.write_text(code.replace("    delta =", "    return x, v\n    delta ="))
        result = self.execute("--film", "--candidate", candidate)
        self.assertEqual(result["best"]["fail"], "operator")
        self.assertIsNone(result["solver"])
        self.assertFalse((self.work / "response.wav").exists())
        for case in result["best"]["check"]:
            self.assertEqual(case["defect"], 0)
            self.assertGreater(case["operator_residual"], .01)
        self.assertTrue(self.execute("--verify")["verified"])
        self.assertEqual(self.execute("--resume")["status"], "passed")

    def test_rejects_conflicting_experiment_inputs(self):
        for opt in (("--note", "A4"), ("--target-um", 2), ("--require-control",)):
            self.execute("--film", *opt, expected=2)
            self.assertFalse(self.work.exists())
        self.execute("--step")
        self.execute("--film", "--resume", expected=2)

    def test_second_pluck_changes_the_stopping_point(self):
        result = self.execute("--require-control")
        self.assertEqual(result["trials"], 6)
        self.assertLess(result["best"]["score_um"], 1)
        self.assertGreater(result["best"]["control_rms_um"], result["best"]["rms_um"])

    def test_threshold_variation_step_resume_and_budget(self):
        result = self.execute("--target-um", 4, "--step")
        self.assertEqual(result["status"], "paused")
        self.assertTrue((self.work / "NEXT.md").is_file())
        self.assertFalse((self.work / "solver.py").exists())
        self.assertEqual(self.execute("--resume", "--max-rounds", 2, expected=1)["trials"], 2)
        self.execute("--resume", "--target-um", 10, expected=2)
        self.assertEqual(self.execute("--resume")["trials"], 3)

    def test_writer_consumes_feedback_and_supplies_the_next_solver(self):
        self.execute("--step")
        supplied = self.root / "local-writer"
        supplied.write_text(
            "#!/usr/bin/env python3\nimport sys\ntext = sys.stdin.read()\n"
            "assert '385.22' in text and 'def solve(problem)' in text\n"
            f"print({writer.source('velocity_first', 2016)!r})\n"
        )
        supplied.chmod(0o700)
        result = self.execute("--resume", "--writer", supplied, "--reason", "Check a finer step")
        self.assertEqual(result["trials"], 2)
        self.assertEqual(result["best"]["author"], "writer")
        self.assertTrue(self.execute("--verify")["verified"])

    def test_rejected_and_failed_candidates_do_not_replace_the_best(self):
        self.execute("--step")
        bad = self.root / "candidate.py"
        bad.write_text(writer.source("backward_euler", 1))
        result = self.execute("--resume", "--candidate", bad)
        self.assertFalse(read_json(self.work / "round-02/score.json")["improved"])
        self.assertEqual(result["best"]["folder"], "round-01")
        bad.write_text("def solve(problem):\n    raise ValueError('bad change')\n")
        result = self.execute("--resume", "--candidate", bad, expected=1)
        self.assertIn("bad change", read_json(self.work / "round-03/score.json")["error"])
        self.assertFalse((self.work / "solver.py").exists())
        self.assertEqual(result["best"]["folder"], "round-01")
        self.assertTrue(self.execute("--verify")["verified"])

    def test_receipts_bind_both_inputs_and_outputs(self):
        self.execute("--step")
        folder = self.work / "round-01"
        spec = read_json(folder / "run/spec.json")
        with self.assertRaises(ValueError):
            authorize(dict(spec, argv=["other-command"]))
        for filename in ("solver.py", "problem.json", "run/traces.npy"):
            path = folder / filename
            before = path.read_bytes()
            path.write_bytes(before + b" ")
            self.execute("--verify", expected=2)
            path.write_bytes(before)
        self.assertTrue(self.execute("--verify")["verified"])
        score = folder / "score.json"
        score.write_text(json.dumps(dict(read_json(score), rms_um=0)))
        self.execute("--verify", expected=2)

    def test_invalid_traces_cannot_pass(self):
        p = benchmark.problem("C4")
        exact = benchmark.reference(p)
        self.assertAlmostEqual(benchmark.metrics(exact, exact)["rms_um"], 0)
        for position, value in [((0, 0, 1), 42), ((1, 1, 0), 1.0), ((0, 2, 3), np.inf)]:
            bad = exact.copy()
            bad[position] = value
            with self.assertRaises(ValueError):
                benchmark.metrics(bad, exact)

    def test_rejects_bad_inputs_before_running(self):
        for args in (("--target-um", "nan"), ("--target-um", 0), ("--note", "missing"), ("--pluck-node", 0)):
            self.execute(*args, expected=2)
            self.assertFalse(self.work.exists())
        self.work = Path(__file__).resolve().parents[1] / "forbidden-study"
        self.execute(expected=2)
        self.assertFalse(self.work.exists())
