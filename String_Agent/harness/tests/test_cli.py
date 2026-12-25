import json
from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from harness.__main__ import main
from harness.io import atomic_json, read_json

ROOT = Path(__file__).resolve().parents[2]


class CLITests(unittest.TestCase):
    def test_shell_and_python_share_command_help(self):
        for args in [("--help",), ("new", "--help"), ("humanoid", "--help")]:
            with self.subTest(args=args):
                shell = subprocess.run(
                    ["bash", ROOT / "harness.sh", *args], cwd=ROOT,
                    env=dict(os.environ, H4D_PYTHON=sys.executable),
                    text=True, capture_output=True, check=True,
                )
                module = self.call(*args)
                self.assertEqual(module.returncode, 0, module.stderr)
                self.assertEqual(shell.stdout, module.stdout)

    def call(self, *args):
        return subprocess.run([sys.executable, "-B", "-m", "h4d", *map(str, args)], cwd=ROOT,
                              text=True, capture_output=True)

    def test_analytic_query_artifact(self):
        with tempfile.TemporaryDirectory(prefix="h4d-cli-") as folder:
            output = Path(folder) / "query.json"
            result = self.call("--out", output, "query", "contact_distribution", ROOT / "harness/examples/contact_request.json")
            self.assertEqual(result.returncode, 0, result.stderr)
            data = read_json(output)
            self.assertEqual(data["resultant_force_query_N"], [0, 0, 10])
            self.assertEqual(data["pressure"]["status"], "unavailable")

    def test_unavailable_and_nonfinite_exit_codes(self):
        with tempfile.TemporaryDirectory(prefix="h4d-cli-") as folder:
            source = Path(folder) / "request.json"
            atomic_json(source, {"provenance": {"source": "fixture"}, "arguments": {"representation": "fixed_radius"}})
            result = self.call("query", "thickness_compression", source)
            self.assertEqual(result.returncode, 3)
            self.assertEqual(json.loads(result.stdout)["status"], "unavailable")
            source.write_text('{"provenance": {"source": NaN}, "arguments": {}}')
            result = self.call("query", "thickness_compression", source)
            self.assertEqual(result.returncode, 2)
            self.assertEqual(json.loads(result.stderr)["status"], "error")

    def test_init_steer_and_read_via_cli(self):
        with tempfile.TemporaryDirectory(prefix="h4d-cli-") as folder:
            self.assertEqual(self.call("init", folder, ROOT / "harness/examples/task.json").returncode, 0)
            self.assertEqual(self.call("steer", folder, ROOT / "harness/examples/steering.json").returncode, 0)
            result = self.call("state", folder)
            self.assertEqual(result.returncode, 0)
            state = json.loads(result.stdout)
            self.assertEqual(state["revision"], 2)
            self.assertIsNone(state["final_candidate"])

    def test_case_and_capability_registry_consumers(self):
        cases = read_json(ROOT / "harness/config/cases.json")["cases"]
        all_cases = self.call("cases")
        self.assertEqual(all_cases.returncode, 0, all_cases.stderr)
        self.assertEqual(json.loads(all_cases.stdout), cases)
        matching = self.call("cases", "FORCE", "grasp")
        self.assertEqual(matching.returncode, 0, matching.stderr)
        self.assertEqual([case["id"] for case in json.loads(matching.stdout)], ["opposed_loads"])
        missing = self.call("cases", "force", "no-such-case-term")
        self.assertEqual(missing.returncode, 0, missing.stderr)
        self.assertEqual(json.loads(missing.stdout), [])
        with tempfile.TemporaryDirectory(prefix="h4d-cli-registry-") as folder:
            output = Path(folder) / "cases.json"
            result = self.call("--out", output, "cases", "nearest spatial point")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual([case["id"] for case in read_json(output)], ["material_correspondence"])
            result = self.call("--out", output, "capabilities")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(read_json(output), read_json(ROOT / "harness/config/capabilities.json"))

    def test_cases_search_serializes_each_case_once_and_skips_empty_search(self):
        cases = read_json(ROOT / "harness/config/cases.json")["cases"]
        for terms, expected_count in ((["generalized", "prior", "constants"], len(cases)), ([], 0)):
            with self.subTest(terms=terms), patch("harness.__main__.read_json", return_value={"cases": cases}), \
                    patch("harness.__main__.json.dumps", wraps=json.dumps) as serialize, redirect_stdout(io.StringIO()):
                self.assertEqual(main(["cases", *terms]), 0)
            case_serializations = sum(any(call.args[0] is case for case in cases)
                                      for call in serialize.call_args_list)
            self.assertEqual(case_serializations, expected_count)

    def test_shell_runner_preserves_extra_pythonpath_outside_repository(self):
        with tempfile.TemporaryDirectory(prefix="h4d-cli-shell-") as folder:
            root = Path(folder)
            extra = root / "extra modules"
            extra.mkdir()
            module = extra / "preserved_path.py"
            module.write_text("ANSWER = 'extra path preserved'\n")
            worker = root / "worker.py"
            worker.write_text("import os\nfrom pathlib import Path\nimport preserved_path\n"
                              "from harness.io import atomic_json\n"
                              "atomic_json(Path(os.environ['H4D_RUN_DIR'])/'result.json', "
                              "{'answer': preserved_path.ANSWER})\n")
            spec = root / "spec.json"
            atomic_json(spec, {"question": "Does the shell preserve an existing compatibility path?",
                "phase": "infrastructure", "argv": [sys.executable, "-B", str(worker)], "cwd": str(root),
                "task_revision": 1, "identity": {"model": "fixture"},
                "files": [{"path": str(worker)}, {"path": str(module)}],
                "expected_outputs": [{"path": "result.json", "format": "json",
                                      "required_values": {"answer": "extra path preserved"}}]})
            environment = {**os.environ, "PYTHONPATH": str(extra), "H4D_PYTHON": sys.executable}
            receipt = root / "receipt.json"
            result = subprocess.run(["bash", str(ROOT / "harness.sh"), "--out", str(receipt),
                                     "run", str(spec), str(root / "run")], cwd=root, env=environment,
                                    text=True, capture_output=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(read_json(receipt)["status"], "completed")
            self.assertEqual(read_json(root / "run/result.json"), {"answer": "extra path preserved"})


if __name__ == "__main__":
    unittest.main()
