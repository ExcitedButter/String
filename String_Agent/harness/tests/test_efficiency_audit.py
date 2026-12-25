"""Audit plumbing and reading interface; fixtures do not establish LLM behavior."""
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("efficiency_audit", ROOT / "harness/subagents/efficiency_audit.py")
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class EfficiencyAuditTests(unittest.TestCase):
    def test_worker_failure_retains_bounded_reason_and_redacts_secrets(self):
        message = {"type":"turn.failed", "error":{"message":"Usage limit"}}
        buffers = {"stdout":bytearray(json.dumps(message).encode()), "stderr":bytearray()}
        self.assertIn("Usage limit",audit.worker_failure(buffers,1))
        buffers = {"stdout":bytearray(), "stderr":bytearray(b"Bearer secret123 sk-abcdef")}
        reason = audit.worker_failure(buffers,1)
        self.assertNotIn("secret123",reason)
        self.assertNotIn("abcdef",reason)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="h4d-audit-")
        self.task = Path(self.temp.name) / "task"
        (self.task / "runtime/main").mkdir(parents=True)
        self.receipt = self.task / "runtime/main/receipt.json"
        self.receipt.write_text(json.dumps({"thread_id": "main-thread", "goal_status": "active",
                                           "model": "test-model", "reasoning_effort": "xhigh",
                                           "status": "running", "task_complete": False}))
        self.active = self.task / "runtime/active_main.json"
        self.active.write_text(json.dumps({"process_receipt": str(self.receipt)}))
        self.checkpoint = self.task / "runtime/research_resume_checkpoint.json"
        self.checkpoint.write_text('{"task_revision": 1, "stage": "robot_transfer"}')
        self.calls = []

    def tearDown(self):
        self.temp.cleanup()

    def launch(self, executable, snap):
        self.calls.append(snap)
        return {"status": "no_action", "scope": str(self.task), "findings": [], "unknown": ["GPU_compute_time"]}, {
            "wall_s": .01, "returncode": 0, "real_agent": False, "output_bytes": 100,
        }

    def invoke(self, now=10000, **kwargs):
        return audit.once(self.task, now=now, launch=self.launch, **kwargs)

    def test_cadence_no_catchup_and_readonly_sources(self):
        before = {p: p.read_bytes() for p in (self.active, self.receipt, self.checkpoint)}
        self.assertEqual(self.invoke()["status"], "completed")
        self.assertEqual(self.invoke(10001)["status"], "not_due")
        # Unchanged initial pointers do not prove there is no new code/log evidence.
        self.assertEqual(self.invoke(11800)["status"], "completed")
        self.assertEqual(len(self.calls), 2)
        for path, data in before.items():
            self.assertEqual(path.read_bytes(), data)
        # One fresh call after many missed slots; never a backlog of LLM calls.
        self.receipt.write_text(self.receipt.read_text().replace('"running"', '"waiting"'))
        self.assertEqual(self.invoke(20000)["status"], "completed")
        self.assertEqual(len(self.calls), 3)

    def test_same_revision_new_progress_is_observed(self):
        self.invoke()
        self.receipt.write_text(self.receipt.read_text().replace('"running"', '"waiting"'))
        self.assertEqual(self.invoke(11800)["status"], "completed")
        self.assertEqual(self.calls[-1]["identity"]["task_revision"], 1)
        self.assertEqual(self.calls[-1]["main"]["status"], "waiting")

    def test_physical_cadence_is_independent_and_sources_are_unchanged(self):
        before = {p: p.read_bytes() for p in (self.active, self.receipt, self.checkpoint)}
        self.assertEqual(self.invoke()["status"], "completed")
        self.assertEqual(self.invoke(kind="physical")["status"], "completed")
        self.assertEqual(self.invoke(10001, kind="physical")["status"], "not_due")
        self.assertEqual(len(self.calls), 2)
        self.assertNotIn("audit_kind", self.calls[0])
        self.assertEqual(self.calls[1]["audit_kind"], "physical")
        for kind in ("efficiency", "physical"):
            latest = self.task / "runtime" / (kind + "_audit") / "latest.json"
            self.assertEqual(json.loads(latest.read_text())["status"], "completed")
        for path, data in before.items():
            self.assertEqual(path.read_bytes(), data)

    def test_physical_lock_pause_and_failed_cycle_preserve_previous_report(self):
        runtime = self.task / "runtime/physical_audit"
        runtime.mkdir()
        with (runtime / "audit.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.assertEqual(self.invoke(kind="physical")["status"], "inflight")
        self.assertEqual(self.invoke(kind="physical", goal_status="paused")["status"], "inactive_goal")
        self.assertEqual(self.calls, [])
        self.invoke(kind="physical")
        latest = runtime / "latest.json"
        before = latest.read_bytes()
        def fail(*args):
            raise TimeoutError("physical reviewer timed out")
        result = audit.once(self.task, now=11800, kind="physical", launch=fail)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(latest.read_bytes(), before)
        self.assertEqual(self.invoke(11801, kind="physical")["status"], "not_due")
        self.assertEqual(json.loads((runtime / "state.json").read_text())["status"], "failed")

    def test_physical_pointers_include_reference_and_declared_raw_files_only(self):
        raw = self.task.parent / "raw capture"
        raw.mkdir()
        video = raw / "rgb.mp4"
        video.write_bytes(b"fixture video, not decoded")
        metadata = raw / "meta.json"
        metadata.write_text('{"fps": 30}')
        unrelated = raw / "previous_answer.json"
        unrelated.write_text('{"fitted": true}')
        (self.task / "inputs.json").write_text(json.dumps({"datasets": [
            {"root": str(raw), "videos": [{"path": str(video)}], "metadata": str(metadata)},
        ]}))
        reference = self.task / "reference.npz"
        self.checkpoint.write_text(json.dumps({"task_revision": 1, "stage": "robot_transfer",
                                              "reference": {"path": str(reference), "window_s": [2, 4]}}))
        snap = audit.snapshot(self.task, 10000, kind="physical")
        self.assertEqual(snap["checkpoint"]["reference"]["path"], str(reference))
        self.assertIn("reference_conformance", snap["unknown"])
        self.assertLessEqual(len(audit.encoded(snap)), audit.MAX_INITIAL_SNAPSHOT_BYTES)
        reader = audit.Reader(self.task, snap["read_scope"]["explicit_current_paths"])
        self.assertTrue(reader.allowed(video))
        self.assertTrue(reader.allowed(metadata))
        self.assertFalse(reader.allowed(unrelated))
        self.assertNotIn(str(raw), snap["read_scope"]["explicit_current_paths"])
        report = {"status": "findings", "scope": str(self.task), "unknown": [],
                  "findings": [{"source": [{"path": str(metadata), "quote": '"fps": 30'}],
                                "evidence": "Recorded timing needs alignment", "confidence": "suspected",
                                "recommendation": "Check current event timing"}]}
        audit.validate_report(report, snap)
        report["findings"][0]["source"] = [{"path": str(unrelated), "quote": '"fitted": true'}]
        with self.assertRaisesRegex(ValueError, "unsupported_finding_source"):
            audit.validate_report(report, snap)
        efficiency = audit.snapshot(self.task, 10000)
        self.assertFalse(audit.Reader(self.task, efficiency["read_scope"]["explicit_current_paths"]).allowed(video))

    def test_unknown_role_rejected_before_writing(self):
        with self.assertRaisesRegex(ValueError, "unsupported_audit_kind"):
            self.invoke(kind="../other")
        self.assertFalse((self.task / "runtime/efficiency_audit").exists())
        self.assertFalse((self.task / "runtime/physical_audit").exists())

    def test_inflight_lock_and_inactive_goal_no_agent(self):
        runtime = self.task / "runtime/efficiency_audit"
        runtime.mkdir()
        with (runtime / "audit.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.assertEqual(self.invoke()["status"], "inflight")
        for state in ("paused", "complete", "budget_limited", "blocked"):
            self.assertEqual(self.invoke(goal_status=state)["status"], "inactive_goal")
        self.assertEqual(self.calls, [])

    def test_independent_reviewer_can_inspect_main_quota_without_changing_it(self):
        original=self.receipt.read_bytes()
        result=self.invoke(goal_status="usage_limited")
        self.assertEqual(result["status"],"completed")
        self.assertEqual(self.calls[-1]["identity"]["goal_status"],"usage_limited")
        self.assertEqual(self.receipt.read_bytes(),original)

    def test_bad_json_unknown_and_cross_task_not_read(self):
        sibling = self.task.parent / "other-answer.json"
        sibling.write_text('{"model": "secret"}')
        self.active.write_text(json.dumps({"process_receipt": str(sibling)}))
        self.checkpoint.write_text("bad json")
        snap = audit.snapshot(self.task, 10000)
        self.assertEqual(snap["identity"]["model"], "unknown")
        self.assertEqual(snap["identity"]["goal_status"], "unknown")
        self.assertNotIn("secret", audit.encoded(snap).decode())
        self.assertEqual(self.invoke()["status"], "inactive_goal")
        self.assertEqual(self.calls, [])

    def test_initial_pointer_bounds_are_separate_from_reviewer_reads(self):
        huge = self.task / "runtime/huge.jsonl"
        huge.write_bytes(b"x" * (audit.MAX_INITIAL_READ_BYTES * 3))
        self.active.write_text(json.dumps({"process_receipt": str(self.receipt), "stream": str(huge)}))
        reader = audit.Reader(self.task)
        self.assertIsNone(reader.read(huge))
        self.assertEqual(len(reader.read(huge, tail=True, cap=8192)), 8192)
        for _ in range(40):
            reader.read(huge, tail=True, cap=8192)
        self.assertLessEqual(reader.bytes_read, audit.MAX_INITIAL_READ_BYTES)
        snap = audit.snapshot(self.task, 10000)
        self.assertLessEqual(len(audit.encoded(snap)), audit.MAX_INITIAL_SNAPSHOT_BYTES)
        self.assertLessEqual(snap["read_cost"]["bytes_read"], audit.MAX_INITIAL_READ_BYTES)
        self.assertEqual(snap["stream_tail"]["scope"], "bounded_tail_only_not_full_window")
        self.assertIn("initial_pointers_only", snap["context_use"])
        self.assertEqual(snap["read_scope"]["task_directory"], str(self.task))

    def test_failure_preserves_old_report_and_does_not_busy_retry(self):
        self.invoke()
        latest = self.task / "runtime/efficiency_audit/latest.json"
        before = latest.read_bytes()
        self.receipt.write_text(self.receipt.read_text().replace('"running"', '"waiting"'))
        def fail(*args):
            raise TimeoutError("only worker timed out")
        result = audit.once(self.task, now=11800, launch=fail)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(latest.read_bytes(), before)
        self.assertEqual(self.invoke(11801)["status"], "not_due")
        self.assertEqual(json.loads((latest.parent / "state.json").read_text())["status"], "failed")

    def test_invalid_report_not_promoted(self):
        def invalid(*args):
            return {"status": "findings", "scope": str(self.task), "findings": [{"source": [{"path": "/invented", "quote": "invented"}], "confidence": "confirmed",
                    "evidence": "invented", "recommendation": "delete"}], "unknown": []}, {}
        result = audit.once(self.task, now=10000, launch=invalid)
        self.assertEqual(result["status"], "failed")
        self.assertFalse((self.task / "runtime/efficiency_audit/latest.json").exists())

    def test_corrupt_state_does_not_break_main(self):
        runtime = self.task / "runtime/efficiency_audit"
        runtime.mkdir()
        for value in ([], {"last_attempt_epoch": "bad"}, {"last_attempt_epoch": True}, {"last_attempt_epoch": float("nan")}):
            (runtime / "state.json").write_text(json.dumps(value))
            self.assertEqual(self.invoke()["status"], "failed")
            self.assertEqual(self.invoke(10001)["status"], "not_due")
        self.assertEqual(self.calls, [])

    def test_worker_flags_isolated_current_cwd_and_explicit_sol_reader(self):
        snap = audit.snapshot(self.task, 10000)
        temp = self.task / "runtime/efficiency_audit/worker-test"
        command = audit.worker_command("codex", snap, temp)
        self.assertNotIn("resume", command)
        self.assertIn("--ephemeral", command)
        self.assertIn("--no-daemon", command)
        self.assertEqual(command[command.index("--model") + 1], "gpt-6.1-sol")
        self.assertIn("--dangerously-bypass-approvals-and-sandbox",command)
        self.assertNotIn("--sandbox",command)
        self.assertEqual(command[command.index("--cd") + 1], str(self.task))
        for feature in ("multi_agent", "multi_agent_v2", "goals", "plugins"):
            self.assertIn(feature, command)
            self.assertEqual(command[command.index(feature) - 1], "--disable")
        for feature in ("shell_tool", "unified_exec", "code_mode_host"):
            self.assertEqual(command[command.index(feature) - 1], "--enable")
        self.assertIn('model_reasoning_effort="xhigh"', command)
        self.assertIn('service_tier="ultrafast"', command)
        self.assertIn("mcp_servers={}", command)
        self.assertTrue(any(v.startswith("sqlite_home=") for v in command))
        self.assertEqual(audit.TIMEOUT_S, 1200)

    def test_initial_source_excerpt_is_not_a_reviewer_source_whitelist(self):
        studies = []
        for index in range(12):
            study = self.task / f"research/study{index}"
            study.mkdir(parents=True)
            (study / "progress.json").write_text('{"step": 10, "wall_s": 5}')
            (study / "full_grasp.py").write_text("for i in range(100):\n records.append(row)\n atomic_json(out,records)\n")
            studies.append({"study": str(study)})
        self.checkpoint.write_text(json.dumps({"active_runs": studies}))
        snap = audit.snapshot(self.task, 10000)
        self.assertLessEqual(len(snap["studies"]), 8)
        self.assertTrue(any("records.append" in line for line in snap["source_snippets"][0]["lines"]))
        self.assertLessEqual(len(audit.encoded(snap)), audit.MAX_INITIAL_SNAPSHOT_BYTES)

    def test_report_multiple_sources_new_reads_and_no_fixed_findings_or_size_cap(self):
        snap = audit.snapshot(self.task, 10000)
        source = self.task / "runtime/new_source.py"
        source.write_text("records.append(row)\natomic_json(out, records)\n")
        log = self.task / "runtime/new_large.log"
        log.write_text("x" * (audit.MAX_INITIAL_READ_BYTES * 2) + "wall_s=100\nstep=10\n")
        report = {"status": "findings", "scope": str(self.task), "unknown": ["GPU_compute_time"],
                  "findings": [{"source": [{"path": str(source), "quote": "records.append(row)"},
                                            {"path": str(log), "quote": "wall_s=100\nstep=10"}],
                                "evidence": "Measured cost " * 250, "confidence": "suspected",
                                "recommendation": "Trace the consumers of cumulative serialization"} for _ in range(5)]}
        self.assertGreater(len(audit.encoded(report)), 4096)
        self.assertEqual(audit.validate_report(report, snap), report)
        report["findings"][0]["source"][0]["quote"] = "invented source evidence"
        with self.assertRaisesRegex(ValueError, "quote_not_observed"):
            audit.validate_report(report, snap)

    def test_report_rejects_empty_evidence_wrong_scope_and_neighbor_sources(self):
        snap = audit.snapshot(self.task, 10000)
        neighbor = self.task.parent / "other-task"
        neighbor.mkdir()
        source = neighbor / "answer.py"
        source.write_text("records.append(row)")
        report = {"status": "findings", "scope": str(self.task), "unknown": [],
                  "findings": [{"source": [{"path": str(source), "quote": "records.append(row)"}],
                                "evidence": "Cost remains uncertain", "confidence": "suspected", "recommendation": "Review"}]}
        with self.assertRaisesRegex(ValueError, "unsupported_finding_source"):
            audit.validate_report(report, snap)
        report["findings"][0]["source"][0]["path"] = str(self.checkpoint)
        report["findings"][0]["evidence"] = ""
        with self.assertRaisesRegex(ValueError, "finding_types"):
            audit.validate_report(report, snap)
        report["scope"] = "neighbor task"
        with self.assertRaisesRegex(ValueError, "report_scope"):
            audit.validate_report(report, snap)

    def test_worker_command_execution_event_is_supported_by_real_subprocess_interface(self):
        # A deterministic CLI fixture exercises Popen/stdin/events/report plumbing;
        # the separate live Sol run is required to establish actual Agent behavior.
        runtime = self.task / "runtime/efficiency_audit"
        runtime.mkdir()
        executable = runtime / "fixture-codex"
        executable.write_text("#!" + sys.executable + "\n" + '''
import json, os, sys
from pathlib import Path
args = sys.argv[1:]
prompt = sys.stdin.read()
assert "independently" in prompt and "no tool calls allowed" not in prompt
if '"audit_kind":"physical"' in prompt:
 assert "Act as a physical reviewer" in prompt
 assert "actual task progress and feasibility of subsequent actions" in prompt
 assert "Always propose a minimal diagnostic experiment first" not in prompt
 assert "Always check retention, penetration, stability and release together" not in prompt
else:
 assert "Look for costly repeated work" in prompt
assert args[args.index("--model") + 1] == "gpt-6.1-sol"
assert 'service_tier="ultrafast"' in args
assert "--dangerously-bypass-approvals-and-sandbox" in args
assert all(Path(os.environ[key]) == Path(args[args.index("--output-last-message") + 1]).parent for key in ("TMPDIR", "TMP", "TEMP"))
task = args[args.index("--cd") + 1]
print(json.dumps({"type":"item.completed", "item":{"type":"command_execution", "command":"cat runtime/research_resume_checkpoint.json", "exit_code":0}}))
Path(args[args.index("--output-last-message") + 1]).write_text(json.dumps({"status":"no_action", "scope":task, "findings":[], "unknown":["CPU time"]}))
print(json.dumps({"type":"turn.completed", "usage":{"input_tokens":1, "output_tokens":1}}))
''')
        executable.chmod(0o700)
        snap = dict(audit.snapshot(self.task, 10000), audit_runtime=str(runtime))
        parent_temp = {key: "/slurm_tmp/fixture-job/private" for key in ("TMPDIR", "TMP", "TEMP")}
        for kind in ("efficiency", "physical"):
            snap = dict(audit.snapshot(self.task, 10000, kind=kind), audit_runtime=str(runtime))
            with self.subTest(kind=kind), patch.dict(os.environ, parent_temp):
                report, cost = audit.run_worker(str(executable), snap, timeout_s=5)
                self.assertEqual({key: os.environ[key] for key in parent_temp}, parent_temp)
                self.assertEqual(report["status"], "no_action")
                self.assertEqual(cost["read_tool_calls"], 1)
                self.assertEqual(cost["review_model"], "gpt-6.1-sol")
                self.assertEqual(cost["review_service_tier"], "ultrafast")

    def test_worker_timeout_preserves_actual_stderr(self):
        runtime = self.task / "runtime/efficiency_audit"
        runtime.mkdir()
        executable = runtime / "fixture-timeout"
        executable.write_text("#!" + sys.executable + "\nimport sys, time\nsys.stdin.read()\nprint('reader backend unavailable',file=sys.stderr,flush=True)\ntime.sleep(5)\n")
        executable.chmod(0o700)
        snap = dict(audit.snapshot(self.task, 10000), audit_runtime=str(runtime))
        with self.assertRaises(TimeoutError):
            audit.run_worker(str(executable), snap, timeout_s=.2)
        diagnostic = json.loads((runtime / "last_worker_failure.json").read_text())
        self.assertIn("reader backend unavailable", diagnostic["stderr_tail"])
        self.assertIn("reader backend unavailable", diagnostic["worker_failure"])

    def test_scratch_alias_accepts_only_exact_task_component(self):
        target = Path(self.temp.name) / "scratch-target"
        target.mkdir()
        alias = Path(self.temp.name) / "scratch-alias"
        alias.symlink_to(target, target_is_directory=True)
        same = alias / self.task.name / "run.json"
        same.parent.mkdir()
        same.write_text("{}")
        original_resolve = Path.resolve
        def resolve(path, *args, **kwargs):
            if str(path) == "/scratch":
                return target
            return original_resolve(path, *args, **kwargs)
        with patch.object(Path, "resolve", resolve):
            reader = audit.Reader(self.task, (same.parent,))
            self.assertTrue(reader.allowed(same))
            self.assertFalse(reader.allowed(target / "other-task/run.json"))
            self.assertFalse(audit.Reader(self.task).allowed(same))


if __name__ == "__main__":
    unittest.main()
