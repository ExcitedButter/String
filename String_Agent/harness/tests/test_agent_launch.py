"""Launcher plumbing with a fake executable, not a real Agent/LLM test."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from harness.workspace import Workspace


ROOT = Path(__file__).resolve().parents[2]


class AgentLaunchTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="h4d-agent-launch-")
        self.root = Path(self.temporary.name)
        self.task = self.root / "task with spaces"
        self.task.mkdir()
        self.capture = self.root / "capture.json"
        self.fake = self.root / "fake-codex"
        self.fake.write_text(
            "#!" + sys.executable + "\n"
            "import json, os, sys\nfrom pathlib import Path\n"
            "Path(os.environ['H4D_TEST_CAPTURE']).write_text(json.dumps({\n"
            " 'argv': sys.argv[1:], 'stdin': sys.stdin.read(),\n"
            " 'pythonpath': os.environ.get('PYTHONPATH'),\n"
            " 'home': os.environ.get('HOME'), 'codex_home': os.environ.get('CODEX_HOME')}))\n"
            "raise SystemExit(int(os.environ.get('H4D_TEST_EXIT', '0')))\n"
        )
        self.fake.chmod(0o700)
        self.interpreter_calls = self.root / "interpreter-calls.jsonl"
        self.interpreter = self.root / "python-wrapper"
        self.interpreter.write_text(
            "#!" + sys.executable + "\n"
            "import json, os, sys\n"
            "with open(os.environ['H4D_TEST_INTERPRETER_CALLS'], 'a') as stream:\n"
            " stream.write(json.dumps(sys.argv[1:]) + '\\n')\n"
            "os.execv(sys.executable, [sys.executable, *sys.argv[1:]])\n"
        )
        self.interpreter.chmod(0o700)
        self.workspace = Workspace(self.task / "research")
        self.claim = {"object_id": "synthetic", "mode": "reconstruction_4d",
                      "aspect": "geometry", "time_window_s": [0, 1]}

    def tearDown(self):
        self.temporary.cleanup()

    def launch(self, *flags, exit_code=0, goal="Continue this task"):
        env = os.environ.copy()
        env.update(H4D_CODEX=str(self.fake), H4D_PYTHON=str(self.interpreter),
                   H4D_TEST_CAPTURE=str(self.capture), H4D_TEST_EXIT=str(exit_code),
                   H4D_TEST_INTERPRETER_CALLS=str(self.interpreter_calls),
                   PYTHONPATH="existing-compatibility-path")
        result = subprocess.run(
            ["bash", str(ROOT / "harness/start_codex.sh"), str(self.task),
             "--prompt", goal, "--", *flags],
            cwd=ROOT, env=env, capture_output=True, text=True,
        )
        return result, json.loads(self.capture.read_text()) if self.capture.exists() else None

    def init(self):
        self.workspace.init({"object_id": "synthetic", "mode": "reconstruction_4d",
                             "objective": "Inspect synthetic evidence", "deliverable_claims": []})

    def test_flags_goal_environment_and_missing_workspace(self):
        goal = "literal $(false) `false` user goal"
        result, captured = self.launch("--json", "--ephemeral", "-c", "custom='a b'", goal=goal)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(captured["argv"], ["exec", "--cd", str(self.task), "--json",
                                            "--ephemeral", "-c", "custom='a b'", "-"])
        self.assertEqual(captured["stdin"], goal + "\n")
        self.assertEqual(captured["pythonpath"], "existing-compatibility-path")
        self.assertEqual(captured["home"], os.environ.get("HOME"))
        self.assertEqual(captured["codex_home"], os.environ.get("CODEX_HOME"))
        self.assertFalse(self.workspace.path.exists())
        self.assertFalse(self.interpreter_calls.exists())

    def test_history_changes_are_not_injected_and_state_is_not_modified(self):
        self.init()
        artifact = self.root / "candidate.json"
        artifact.write_text('{"shape": "fixture"}')
        candidate = self.workspace.register_candidate({
            "id": "fixture", "question": "Is the current reference adequate?",
            "mode": "reconstruction_4d", "task_revision": 1,
            "identity": {"model": "m", "inputs": "i", "code": "c", "config": "k"},
            "artifacts": [{"path": str(artifact)}],
        })
        self.workspace.adopt("fixture", "working")
        before = self.workspace.path.read_bytes()
        result, first = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.workspace.path.read_bytes(), before)
        evidence = self.root / "failure.json"
        evidence.write_text('{"cause": "unknown"}')
        self.workspace.register_report({
            "id": "new-report-same-revision", "candidate_id": "fixture", "task_revision": 1,
            "artifact_digest": candidate["artifact_digest"], "claim": self.claim,
            "status": "FAIL", "checked": ["geometry"], "unknown": ["cause"],
            "evidence": [{"path": str(evidence)}],
        })
        before = self.workspace.path.read_bytes()
        result, second = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(first["stdin"], "Continue this task\n")
        self.assertEqual(second["stdin"], first["stdin"])
        self.assertEqual(self.workspace.read()["revision"], 1)
        self.assertEqual(self.workspace.path.read_bytes(), before)
        self.assertFalse(self.interpreter_calls.exists())

    def test_cli_failure_status_is_preserved(self):
        result, captured = self.launch(exit_code=17)
        self.assertEqual(result.returncode, 17, result.stderr)
        self.assertIsNotNone(captured)

    def test_broken_history_or_interpreter_does_not_prevent_agent_start(self):
        self.interpreter.write_text("#!/usr/bin/env bash\nexit 23\n")
        self.workspace.root.mkdir()
        self.workspace.path.write_bytes(b'{"invalid_state":')
        before = self.workspace.path.read_bytes()
        goal = "Inspect current raw inputs; choose a new approach.\nDo not inherit an old plan.\n"
        result, captured = self.launch(goal=goal)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(captured["stdin"], goal + "\n")
        self.assertEqual(self.workspace.path.read_bytes(), before)
        self.assertFalse(self.interpreter_calls.exists())

    def test_bad_launcher_arguments_do_not_start_agent(self):
        result = subprocess.run(["bash", str(ROOT / "harness/start_codex.sh"), str(self.task)],
                                cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertFalse(self.capture.exists())

    def test_missing_task_directory_does_not_start_agent(self):
        self.task.rmdir()
        result, captured = self.launch()
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIsNone(captured)
        self.assertFalse(self.task.exists())


if __name__ == "__main__":
    unittest.main()
