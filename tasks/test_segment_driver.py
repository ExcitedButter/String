"""Exercise the FEM worker lifecycle without CUDA or model files."""
from io import StringIO
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from String_World.harness.fem.segment_driver import SegmentDriver, batch
from String_World.harness.fem.profile import report


class DriverTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        stub = self.root / "cs_segments"
        stub.write_text(f"#!{sys.executable}\n" + """
import os, sys, time
for path in sys.stdin:
    action = os.path.basename(path.strip())
    if action == "wait": time.sleep(60)
    if action == "stop": sys.exit(2)
    print(os.getpid(), action)
    print("STRING_SEGMENT_EXIT", int(action == "bad"), flush=True)
""")
        stub.chmod(0o700)
        self.driver = SegmentDriver(self.root / "cs_run", self.root)
        self.addCleanup(self.driver.close)

    def test_reuse_and_failure_recovery(self):
        logs = [StringIO() for _ in range(4)]
        for i, name in enumerate(("one", "two with spaces", "bad", "new")):
            self.assertEqual(self.driver.run(self.root / name, logs[i], 5), int(name == "bad"))
            self.assertIn(name, logs[i].getvalue())
            self.assertNotIn("STRING_SEGMENT_EXIT", logs[i].getvalue())
        pids = [log.getvalue().split()[0] for log in logs]
        self.assertEqual(pids[:3], [pids[0]] * 3)
        self.assertNotEqual(pids[2], pids[3])

    def test_timeout_termination_and_protocol(self):
        with self.assertRaises(ValueError):
            self.driver.run("invalid\nline", StringIO())
        with self.assertRaises(subprocess.TimeoutExpired):
            self.driver.run("wait", StringIO(), .1)
        self.assertIsNone(self.driver.process)
        with self.assertRaisesRegex(RuntimeError, "exited without completing"):
            self.driver.run("stop", StringIO(), 2)
        self.assertIsNone(self.driver.process)

    def test_batch_checks_config_paths_and_uses_distinct_logs(self):
        for key in ("a", "b"):
            cfg = {"simulation": {"output_dir": str(self.root / "fem" / key)}}
            (self.root / (key + ".json")).write_text(json.dumps(cfg))
        args = self.root, Path("."), Path("out"), 2, self.root / "cs_run"
        batch(*args)
        messages = [(self.root / "out" / (key + ".sim.log")).read_text() for key in ("a", "b")]
        self.assertEqual(messages[0].split()[0], messages[1].split()[0])
        self.assertIn("b.json", messages[1])
        (self.root / "b.json").write_text((self.root / "a.json").read_text())
        with self.assertRaisesRegex(ValueError, "duplicate"):
            batch(*args)


class TimingTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.sim = self.root / "runs" / "branch" / "sim"
        self.sim.mkdir(parents=True)
        receipt = dict(task="fixture", variant="branch", build="test", elapsed_seconds=5,
                       steps=[dict(returncode=0)], profile="fem", preparation=False, status="completed")
        (self.root / "receipt.json").write_text(json.dumps(receipt))

    def segment(self, index, start, end, rows):
        cfg = dict(simulation=dict(dt=.002, restart=dict(step=start), frames=end))
        (self.sim.parent / f"seg_{index:03}.json").write_text(json.dumps(cfg))
        path = self.sim / f"stats_seg{index:03}.csv"
        path.write_text("frame,time_ms,gpu_mem_mb,max_penetration,hit_cap,prescribed_hits,"
                        "inversion_limited,stall_adaptations\n" + rows)
        return path

    def test_existing_checkpoint_is_not_recounted(self):
        self.segment(0, 60, 62, "60,2,12,0,0,0,0,0\n61,7,13,0,1,0,0,0\n")
        self.segment(1, 62, 63, "62,3,10,0,0,0,1,0\n")
        data = report(self.root)
        self.assertEqual(data["combined"]["steps"], 3)
        self.assertAlmostEqual(data["combined"]["rtf"], .5)
        self.assertEqual(data["combined"]["over_step_budget"], 2)
        self.assertEqual(data["combined"]["step_counts"]["inversion_limited"], 1)
        self.assertEqual(data["combined"]["p99_ms"], 7)
        self.assertIsNone(data["sequences"][0]["peak_logged_penetration_m"])

    def test_reject_incomplete_timers_and_overlapping_restarts(self):
        self.segment(0, 0, 1, "0,3,0,0,0,0,0,0\n")
        fragment = self.segment(1, 0, 1, "0,3,0,0,0,0,0,0\n")
        with self.assertRaisesRegex(ValueError, "Inconsistent"):
            report(self.root)
        fragment.unlink()
        with self.assertRaisesRegex(ValueError, "disagree"):
            report(self.root)

    def test_reject_non_finite_cost_and_missing_frame(self):
        for bad in ("0,nan", "1,2", "0,0"):
            self.segment(0, 0, 1, bad + ",0,0,0,0,0,0\n")
            with self.assertRaisesRegex(ValueError, "invalid step"):
                report(self.root)


if __name__ == "__main__":
    unittest.main()
