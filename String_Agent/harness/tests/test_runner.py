import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from harness.io import atomic_json, encoded, file_record, read_json, verify_record
from harness.runner import run_experiment, inspect_run, same_process


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="h4d-runner-")
        self.root = Path(self.temporary.name)
        self.script = self.root / "worker.py"
        self.run_dir = self.root / "run"

    def tearDown(self):
        self.temporary.cleanup()

    def spec(self, body, **extra):
        self.script.write_text("import os, json, time\nfrom pathlib import Path\np=Path(os.environ['H4D_RUN_DIR'])\n" + body)
        return {"question": "Does the finite worker produce valid artifacts?", "phase": "infrastructure", "argv": [sys.executable, "-B", str(self.script)],
                "cwd": str(self.root), "task_revision": 1, "identity": {"model": "fixture"},
                "files": [{"path": str(self.script), "role": "worker_code"}],
                "expected_outputs": [{"path": "result.json", "format": "json", "required_keys": ["answer"]}], **extra}

    def inspect_records(self, records):
        atomic_json(self.run_dir / "run.json", {"status": "completed", "outputs": records})
        return inspect_run(self.run_dir)

    def test_success_logs_hashes_and_numeric_progress(self):
        spec = self.spec("print('visible stdout', flush=True)\n(p/'progress.json').write_text('{\"step\": 5}')\n(p/'result.json').write_text('{\"answer\": 42}')\n",
                         progress_file="progress.json", min_progress_step=5)
        result = run_experiment(spec, self.run_dir, poll_s=.02)
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["returncode"], 0)
        self.assertEqual(result["progress"]["step"], 5)
        self.assertTrue(result["outputs"][0]["sha256"])
        self.assertIn("visible stdout", (self.run_dir / "stdout.log").read_text())
        with self.assertRaises(ValueError):
            run_experiment(spec, self.run_dir)

    def test_nonzero_exit_preserves_partial_output_without_success(self):
        result = run_experiment(self.spec("(p/'result.json').write_text('{\"answer\": 42}')\nraise SystemExit(7)\n"), self.run_dir, .02)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["returncode"], 7)
        self.assertEqual(len(result["outputs"]), 1)

    def test_silent_zero_exit_without_output_is_failure(self):
        result = run_experiment(self.spec("pass\n"), self.run_dir, .02)
        self.assertEqual(result["status"], "invalid_output_or_identity")
        self.assertTrue(result["errors"])

    def test_corrupt_output_and_missing_progress_rejected(self):
        result = run_experiment(self.spec("(p/'result.json').write_text('{\"answer\": NaN}')\n", progress_file="progress.json"), self.run_dir, .02)
        self.assertEqual(result["status"], "invalid_output_or_identity")
        self.assertEqual(len(result["errors"]), 2)

    def test_repeated_logs_do_not_mask_numerical_stall(self):
        body = "(p/'progress.json').write_text('{\"step\": 1}')\nwhile True:\n print('alive but not progressing', flush=True)\n time.sleep(.02)\n"
        result = run_experiment(self.spec(body, progress_file="progress.json", stall_timeout_s=.25), self.run_dir, .02)
        self.assertEqual(result["status"], "stalled")
        self.assertFalse(same_process(result["child"]))

    def test_wall_timeout_and_missing_launcher(self):
        result = run_experiment(self.spec("time.sleep(30)\n", wall_timeout_s=.15), self.run_dir, .02)
        self.assertEqual(result["status"], "timeout")
        spec = self.spec("pass\n")
        spec["argv"] = [str(self.root / "nonexistent")]
        failed = run_experiment(spec, self.root / "run2", .02)
        self.assertEqual(failed["status"], "execution_error")

    def test_inputs_changing_during_run_invalidate_identity(self):
        body = "Path(__file__).write_text('# changed')\n(p/'result.json').write_text('{\"answer\": 42}')\n"
        result = run_experiment(self.spec(body), self.run_dir, .02)
        self.assertEqual(result["status"], "invalid_output_or_identity")
        self.assertTrue(any("Artifact changed" in error for error in result["errors"]))

    def test_duplicate_input_records_preserve_manifest_roles_and_reverify_after_run(self):
        spec = self.spec("(p/'result.json').write_text('{\"answer\": 42}')\n")
        spec["files"].append({"path": str(self.script), "role": "frozen_dependency"})
        with patch("harness.runner.verify_record", wraps=verify_record) as verify:
            result = run_experiment(spec, self.run_dir, .02)
        self.assertEqual(result["status"], "completed")
        self.assertEqual(verify.call_count, 2)
        self.assertEqual([record["role"] for record in result["files"]],
                         ["worker_code", "frozen_dependency"])
        self.assertEqual(result["files"], read_json(self.run_dir / "run.json")["files"])
        self.assertEqual((self.run_dir / "run.json").read_bytes(),
                         encoded(result) + b"\n")
        # A new run boundary must observe worker modifications even with duplicates.
        spec = self.spec("Path(__file__).write_text('# changed')\n(p/'result.json').write_text('{\"answer\": 42}')\n")
        spec["files"].append({"path": str(self.script), "role": "frozen_dependency"})
        result = run_experiment(spec, self.root / "run2", .02)
        self.assertEqual(result["status"], "invalid_output_or_identity")
        self.assertEqual(len(result["errors"]), 2)

    def test_each_inspection_reverifies_duplicate_records_and_preserves_corrupt_errors(self):
        self.script.write_bytes(b"original")
        record = file_record(self.script)
        records = [record, {**record, "role": "different_role"}, record]
        with patch("harness.runner.verify_record", wraps=verify_record) as verify:
            self.assertEqual(self.inspect_records(records)["status"], "completed")
            self.assertEqual(self.inspect_records(records)["status"], "completed")
        self.assertEqual(verify.call_count, 6)
        self.script.write_bytes(b"corrupt!")
        with patch("harness.runner.verify_record", wraps=verify_record) as verify:
            errors = self.inspect_records(records)["inspection_errors"]
        self.assertEqual(verify.call_count, 3)
        self.assertEqual(errors, ["Artifact changed: " + str(self.script)] * 3)

    def test_conflicting_and_malformed_identities_are_not_hidden_by_first_record(self):
        self.script.write_bytes(b"original")
        record = file_record(self.script)
        records = [record, {**record, "sha256": "0" * 64}, record,
                   {**record, "bytes": record["bytes"] + 1},
                   {**record, "sha256": [record["sha256"]]},
                   {**record, "bytes": str(record["bytes"])}]
        with patch("harness.runner.verify_record", wraps=verify_record) as verify:
            errors = self.inspect_records(records)["inspection_errors"]
        self.assertEqual(verify.call_count, 6)
        self.assertEqual(errors, ["Artifact changed: " + str(self.script)] * 4)
        missing_key = dict(record)
        del missing_key["sha256"]
        with self.assertRaises(KeyError):
            self.inspect_records([record, missing_key])
        with self.assertRaises(TypeError):
            self.inspect_records([record, 1])
        self.script.unlink()
        errors = self.inspect_records([record, record])["inspection_errors"]
        self.assertEqual(len(errors), 2)
        self.assertEqual(errors[0], errors[1])

    def test_same_size_rewrite_with_restored_mtime_is_detected_between_duplicates(self):
        self.script.write_bytes(b"original")
        record = file_record(self.script)
        original = self.script.stat()
        calls = 0

        def verify_then_mutate(item):
            nonlocal calls
            calls += 1
            verify_record(item)
            if calls == 1:
                self.script.write_bytes(b"corrupt!")
                os.utime(self.script, ns=(original.st_atime_ns, original.st_mtime_ns))

        with patch("harness.runner.verify_record", side_effect=verify_then_mutate):
            errors = self.inspect_records([record, record])["inspection_errors"]
        self.assertEqual(calls, 2)
        self.assertEqual(errors, ["Artifact changed: " + str(self.script)])

    def test_change_immediately_after_hash_is_detected_by_next_duplicate(self):
        self.script.write_bytes(b"original")
        record = file_record(self.script)
        calls = 0

        def verify_then_mutate(item):
            nonlocal calls
            calls += 1
            verify_record(item)
            if calls == 1:
                self.script.write_bytes(b"corrupt!")

        with patch("harness.runner.verify_record", side_effect=verify_then_mutate):
            errors = self.inspect_records([record, record, record])["inspection_errors"]
        self.assertEqual(calls, 3)
        self.assertEqual(errors, ["Artifact changed: " + str(self.script)] * 2)

    def test_inspection_keeps_duplicate_errors_and_does_not_mutate_receipt(self):
        self.script.write_bytes(b"original")
        record = file_record(self.script)
        self.run_dir.mkdir()
        receipt = {"status": "completed", "outputs": [record, {**record, "role": "other"}]}
        atomic_json(self.run_dir / "run.json", receipt)
        self.script.write_bytes(b"corrupt!")
        inspected = inspect_run(self.run_dir)
        self.assertEqual(inspected["status"], "artifact_integrity_failed")
        self.assertEqual(inspected["recorded_status"], "completed")
        self.assertEqual(len(inspected["inspection_errors"]), 2)
        self.assertEqual(read_json(self.run_dir / "run.json"), receipt)

    def test_inspection_does_not_guess_exit_or_mutate_receipt(self):
        result = run_experiment(self.spec("(p/'result.json').write_text('{\"answer\": 42}')\n"), self.run_dir, .02)
        result["status"] = "running"
        result["supervisor"]["start_ticks"] = "-1"
        atomic_json(self.run_dir / "run.json", result)
        self.assertEqual(inspect_run(self.run_dir)["status"], "interrupted_unknown_exit")
        self.assertEqual(read_json(self.run_dir / "run.json")["status"], "running")

    def test_shell_text_is_not_executed_and_paths_are_scoped(self):
        spec = self.spec("(p/'result.json').write_text(json.dumps({'answer': __import__('sys').argv[1]}))\n")
        spec["argv"].append("$(touch should_not_exist); `false`")
        self.assertEqual(run_experiment(spec, self.run_dir, .02)["status"], "completed")
        self.assertFalse((self.root / "should_not_exist").exists())
        spec["expected_outputs"][0]["path"] = "../escape.json"
        with self.assertRaises(ValueError):
            run_experiment(spec, self.root / "run2")

    def test_semantic_result_failure_and_post_run_corruption(self):
        spec = self.spec("(p/'result.json').write_text('{\"answer\": false}')\n")
        spec["expected_outputs"][0]["required_values"] = {"answer": True}
        self.assertEqual(run_experiment(spec, self.run_dir, .02)["status"], "invalid_output_or_identity")
        spec = self.spec("(p/'result.json').write_text('{\"answer\": 42}')\n")
        run_experiment(spec, self.root / "run2", .02)
        (self.root / "run2" / "result.json").write_text("corrupted after completion")
        self.assertEqual(inspect_run(self.root / "run2")["status"], "artifact_integrity_failed")

    def test_symlink_to_old_output_and_wrong_npz_type_rejected(self):
        external = self.root / "old.json"
        external.write_text('{"answer": 42}')
        result = run_experiment(self.spec("(p/'result.json').symlink_to(p.parent/'old.json')\n"), self.run_dir, .02)
        self.assertEqual(result["status"], "invalid_output_or_identity")
        body = "import numpy as np\nwith (p/'result.json').open('wb') as f:\n np.save(f, [1, 2])\n"
        spec = self.spec(body)
        spec["expected_outputs"][0]["format"] = "npz"
        result = run_experiment(spec, self.root / "run2", .02)
        self.assertEqual(result["status"], "invalid_output_or_identity")


if __name__ == "__main__":
    unittest.main()
