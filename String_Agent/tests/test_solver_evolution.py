"""Run actual candidates through the finite supervisor and independent reference."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from h4d.__main__ import main
from h4d.evolution import benchmark, writer
from h4d.io import read_json
from h4d.physics_gate import authorize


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
        self.assertIn("Round 5", Path(result["report"]).read_text())
        self.execute("--resume", expected=2)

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
