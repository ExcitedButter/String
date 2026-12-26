"""Offline receipt checks use a temporary recording with no external assets."""
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tasks import audit, run


class ReceiptTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name).resolve()
        self.receipt = self.folder / "receipt.json"
        (self.folder / "logs").mkdir()
        (self.folder / "frames.json").write_text('{"frames":900,"fps":30,"dynamics_steps":0}')
        args = run.parse(["box"])
        args.replay_root = self.folder / "replays"
        engine = run.runtime(self.folder.parent, args.task, args.variant)
        cmd, expected = run.plan(args, engine.environment(self.folder), self.folder)
        steps = []
        for i in range(1, len(cmd) + 1):
            name = f"logs/{i:02}.log"
            log = self.folder / name
            log.write_text(f"checked stage {i}\n")
            steps.append(dict(log=name, log_sha256=run.digest(log), status="done", returncode=0))
        self.data = dict(task=args.task, variant=args.variant, status="completed", preparation=False,
                         profile=engine.profile, build=engine.build, commands=cmd, steps=steps,
                         expected=expected, outputs=run.inspect_outputs(args, self.folder, expected),
                         sources={s: run.digest(run.ROOT / s) for s in ("tasks/run.py", "tasks/runtime.py")},
                         elapsed_seconds=1.)
        self.save()

    def save(self, **changes):
        self.receipt.write_text(json.dumps({**self.data, **changes}))

    def test_water_capture_clock_is_bounded_and_paired(self):
        self.assertIsNone(audit.wall_tick([["simulate"]]))
        for t in ["8521", "8730", "8864"]:
            self.assertEqual(audit.wall_tick([["--wall-tick", t], ["--tick", t]]), int(t))
        for t in ["8520", "8865", "08730", "8730.0", "abc", "../../", 8730]:
            with self.assertRaises(ValueError):
                audit.wall_tick([["--wall-tick", t], ["--tick", t]])
        for commands in ([["--wall-tick"]], [["--tick", "8730"]],
                         [["--wall-tick", "8730"], ["--tick", "8731"]],
                         [["--wall-tick", "8730"]]*2 + [["--tick", "8730"]]):
            with self.assertRaises(ValueError):
                audit.wall_tick(commands)

    def test_water_window_receipt_matches_the_solver_and_measurement(self):
        args = run.parse(["water_pour", "--variant", "robot", "--wall-tick", "8730"])
        args.replay_root = self.folder / "replays"
        runtime = run.runtime(self.folder.parent, args.task, args.variant)
        commands, expected = run.plan(args, runtime.environment(self.folder), self.folder)
        steps = []
        for i in range(1, len(commands)+1):
            log = self.folder / f"logs/{i:02}.log"
            log.write_text("ok")
            steps.append(dict(log=str(log.relative_to(self.folder)), log_sha256=run.digest(log),
                              status="done", returncode=0))
        for name in expected:
            path = self.folder / name
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_text("{}")
        window = dict(first_tick=8730, first_step=3492002, last_step=3492401)
        meta = self.folder / "cell_culture/pour/run/run.json"
        meta.write_text(json.dumps({"wall_window": window}))
        for tick, status in [(8730, "completed"), (8731, "invalid")]:
            (self.folder / "wall.json").write_text(json.dumps(
                {**window, "first_tick": tick, "solver_steps_in_window": 399}))
            self.save(task=args.task, variant=args.variant, profile=runtime.profile, build=runtime.build,
                      commands=commands, steps=steps, expected=expected,
                      outputs=run.inspect_outputs(args, self.folder, expected))
            self.assertEqual(audit.inspect(self.receipt, True)["status"], status)

    def test_require_coverage(self):
        with redirect_stdout(StringIO()):
            self.assertEqual(audit.main([str(self.folder)]), 0)
            self.assertEqual(audit.main([str(self.folder), "--require", "defaults"]), 1)
        e = audit.inspect(self.receipt, True)
        self.assertEqual(e["kind"], "recording")
        self.assertEqual(e["status"], "completed")
        also = dict(status="prepared", task="snowball", variant="simulation")
        coverage = audit.summarize([e, also])["coverage"]
        self.assertEqual(coverage["defaults"]["covered"], 1)
        self.assertEqual(coverage["shots"]["covered"], 0)
        self.assertEqual(coverage["inputs"]["covered"], 2)

    def test_detects_change_and_rejects_missing_and_external_data(self):
        self.save(expected=["../../secret"])
        self.assertEqual(audit.inspect(self.receipt, False)["status"], "invalid")
        self.save(steps=self.data["steps"][:-1])
        self.assertEqual(audit.inspect(self.receipt, False)["status"], "invalid")
        self.save()
        (self.folder / "frames.json").write_text('{"frames":900,"fps":30,"dynamics_steps":0}\n')
        self.assertIn("SHA-256", audit.inspect(self.receipt, False)["error"])
        (self.folder / "logs/02.log").write_text("changed")
        self.assertIn("log changed", audit.inspect(self.receipt, False)["error"])

    def test_public_tracks_cannot_count_as_full_records(self):
        self.assertEqual(set(audit.PRODUCTION), run.FILM)
        entries = [dict(status="completed", task=t, variant=v, production_records=False)
                   for t in run.FILM for v in ("film", "trajectory")]
        result = audit.summarize(entries)["coverage"]
        self.assertEqual(result["references"]["covered"], 6)
        self.assertEqual(result["trajectories"]["covered"], 6)
        self.assertEqual(result["full-trajectories"]["covered"], 0)
        self.assertEqual(result["archive"]["covered"], 0)
        for e in entries:
            e["production_records"] = True
        self.assertEqual(audit.summarize(entries)["coverage"]["full-trajectories"]["covered"], 6)
        self.assertEqual(audit.summarize(entries)["coverage"]["archive"]["covered"], 12)
        path = self.folder / "trajectory.json"
        info = dict(solver_steps=0, shot_frames=341, tracked_particles=64, particle_samples=64*341)
        path.write_text(json.dumps(info))
        receipt = dict(task="snowball", variant="trajectory", commands=[["read"]], preparation=False)
        self.assertFalse(audit.archive_level(self.folder, receipt))
        receipt["commands"][0] += ["--records-root", "local"]
        with self.assertRaisesRegex(ValueError, "production measurement"):
            audit.archive_level(self.folder, receipt)
        path.write_text(json.dumps({**info, **audit.PRODUCTION["snowball"]}))
        self.assertTrue(audit.archive_level(self.folder, receipt))

    def test_separate_source_drift_and_run_status(self):
        self.data["sources"]["tasks/run.py"] = "old"
        self.save()
        self.assertEqual(audit.inspect(self.receipt, False)["source_drift"], ["tasks/run.py"])
        self.assertEqual(audit.inspect(self.receipt, True)["status"], "invalid")
        for status in ("running", "failed"):
            self.save(status=status)
            self.assertEqual(audit.inspect(self.receipt, True)["status"], status)

    def test_pluck_gate_checks_events_and_spectra(self):
        score = json.loads((run.ROOT / "tasks/daily_life/harp/arpeggio.json").read_text())["notes"]
        rows = [dict(hand=hand, note=note["note"], t=note["t_pluck"], force_N=1, target_mm=2)
                for hand in ("left", "right") for note in score[hand]]
        spectra = {r["note"]: dict(f0=294., peak=1., T60=4., fmax=2., amp_mm=1., cents=0.) for r in rows}
        run.check_performance("notes_analysis.json", rows)
        run.check_performance("analysis.json", spectra)
        with self.assertRaises(ValueError):
            run.check_performance("notes_analysis.json", rows[:-1])
        spectra["D4"]["cents"] = float("-inf")
        with self.assertRaises(ValueError):
            run.check_performance("analysis.json", spectra)


if __name__ == "__main__":
    unittest.main()
