import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from harness.context import compare_experiments, decision_context
from harness.io import atomic_json, file_record, read_json
from test_physics_gate import GateFixture
from harness.workspace import Workspace

ROOT = Path(__file__).resolve().parents[2]


class ContextTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="h4d-context-")
        self.root = Path(self.tmp.name)
        self.ws = Workspace(self.root / "research")
        self.claim = dict(object_id="fixture", mode="reconstruction_4d", aspect="geometry", time_window_s=[1, 2])
        self.ws.init(dict(object_id="fixture", mode="reconstruction_4d", objective="Inspect geometry",
                          deliverable_claims=[self.claim]))

    def tearDown(self):
        self.tmp.cleanup()

    def candidate(self, cid, parent=None, **extra):
        artifact = self.root / (cid + ".json")
        atomic_json(artifact, {"fixture": cid})
        return self.ws.register_candidate(dict(id=cid, question="Does the geometry explain slip?",
            mode="reconstruction_4d", task_revision=self.ws.read()["revision"], parent=parent,
            identity=dict(model="m", inputs="i", code="c", config="k"), artifacts=[dict(path=str(artifact))], **extra))

    def report(self, c, rid, status="FAIL"):
        evidence = self.root / (rid + ".json")
        atomic_json(evidence, {"fixture_check": rid})
        return self.ws.register_report(dict(id=rid, candidate_id=c["id"], task_revision=self.ws.read()["revision"],
            artifact_digest=c["artifact_digest"], claim=self.claim, status=status,
            checked=["slip after contact moved"], unknown=["physical cause"], evidence=[dict(path=str(evidence))]))

    def steer(self):
        self.ws.steer(dict(kind="preference", user_quote="Continue", interpretation="Continue current task", scope=self.claim))

    def test_selected_lineage_excludes_unrelated_sibling_and_events(self):
        p = self.candidate("parent")
        c = self.candidate("child", "parent")
        s = self.candidate("sibling", "parent")
        for candidate in (p, c, s):
            self.report(candidate, "r-" + candidate["id"])
        state = self.ws.read()
        state["reports"]["r-sibling"]["claim"]["time_window_s"] = [8, 9]
        atomic_json(self.ws.path, state)
        for eid, window in (("near", [1.5, 2.5]), ("far", [5, 6])):
            self.ws.register_event(dict(id=eid, time_window_s=window, participants=["index"],
                material_regions=["tip"], relations=["contact"], source="raw frame", epistemic="inferred"))
        before = self.ws.path.read_bytes()
        context = decision_context(self.ws.root, "diagnose", "child", terms=["slip", "geometry"])
        self.assertEqual([c["id"] for c in context["candidates"]], ["child", "parent"])
        self.assertEqual({r["id"] for r in context["reports"]}, {"r-child", "r-parent"})
        self.assertEqual([e["id"] for e in context["events"]], ["near"])
        self.assertEqual(context["events"][0]["validity"], "unverified")
        self.assertEqual(context["cases"][0]["id"], "contact_migration")
        self.assertEqual(context["cases"][0]["applicability_status"], "unknown")
        self.assertTrue(all(not q["executable"] for q in context["cases"][0]["queries"]))
        self.assertEqual(before, self.ws.path.read_bytes())

    def test_related_failures_are_bounded_and_not_experiment_equivalence(self):
        self.candidate("parent")
        c = self.candidate("current", "parent")
        self.report(c, "current-fail")
        for i in range(4):
            self.report(self.candidate("sibling%d" % i, "parent"), "sibling-fail%d" % i)
        before = self.ws.path.read_bytes()
        context = decision_context(self.ws.root, "diagnose", "current", limit=3)
        self.assertEqual(context["reports"][0]["id"], "current-fail")
        related = [r for r in context["reports"] if r.get("relation")]
        self.assertEqual(len(related), 2)
        self.assertEqual(context["omitted"]["related_failures"], 2)
        self.assertTrue(all(r["physical_comparability"] == "unknown" and r["candidate_ref"] for r in related))
        self.assertEqual([r["id"] for r in decision_context(self.ws.root, "diagnose", "current", limit=1)["reports"]],
                         ["current-fail"])
        self.assertEqual(before, self.ws.path.read_bytes())

    def test_related_failures_require_model_and_current_physics_binding(self):
        c = self.candidate("current")
        s = self.candidate("sibling")
        self.report(c, "current-fail")
        self.report(s, "sibling-fail")
        state = self.ws.read()
        state["candidates"]["sibling"]["identity"]["model"] = "different"
        atomic_json(self.ws.path, state)
        self.assertEqual(len(decision_context(self.ws.root, "diagnose", "current")["reports"]), 1)
        for cid in ("current", "sibling"):
            state["candidates"][cid].update(mode="manipulation", physics_version=cid, discretization_digest="d")
            state["candidates"][cid]["identity"]["model"] = "same"
            state["reports"][cid + "-fail"]["claim"]["mode"] = "manipulation"
        atomic_json(self.ws.path, state)
        self.assertEqual(len(decision_context(self.ws.root, "diagnose", "current")["reports"]), 1)

    def test_bounded_diagnosis_keeps_a_case_with_selected_and_sibling_failures(self):
        self.candidate("parent")
        c = self.candidate("current", "parent")
        self.report(c, "current-fail")
        for i in range(2):
            self.report(self.candidate("sibling%d" % i, "parent"), "sibling-fail%d" % i)
        state = self.ws.read()
        for report in state["reports"].values():
            report["checked"] = ["long explicit coverage " * 100] * 5
        atomic_json(self.ws.path, state)
        context = decision_context(self.ws.root, "diagnose", "current", terms=["slip", "grasp"])
        self.assertEqual(context["reports"][0]["id"], "current-fail")
        self.assertTrue(context["cases"])
        self.assertTrue(any(r.get("relation") for r in context["reports"]))

    def test_hash_budget_preflight_does_not_hash_doomed_partial_batch(self):
        c = self.candidate("c")
        self.report(c, "r")
        state = self.ws.read()
        state["candidates"]["c"].update(mode="manipulation", physics_version="p", discretization_digest="d")
        state["reports"]["r"]["claim"]["mode"] = "manipulation"
        a, b = self.root / "a", self.root / "b"
        a.write_bytes(b"a" * 16); b.write_bytes(b"b" * 16)
        state["frozen_physics"] = dict(version="p", task_revision=1, discretization_digest="d",
                                      files=[file_record(a), file_record(a), file_record(b)])
        atomic_json(self.ws.path, state)
        context = decision_context(self.ws.root, "verify", "c", verify_bytes=24)
        self.assertEqual(context["cost"]["hashed_bytes"], 0)
        self.assertEqual(context["reports"][0]["validity"], "unverified")

    def test_new_report_same_revision_changes_key_and_result(self):
        c = self.candidate("c")
        first = decision_context(self.ws.root, "diagnose", "c")
        self.report(c, "new")
        second = decision_context(self.ws.root, "diagnose", "c")
        self.assertEqual(first["task_revision"], second["task_revision"])
        self.assertNotEqual(first["evidence_key"], second["evidence_key"])
        self.assertEqual(second["reports"][0]["id"], "new")

    def test_unlinked_failure_stays_related_with_unknown_comparability_and_no_block(self):
        c = self.candidate("c")
        self.report(c, "failed")
        comparison = decision_context(self.ws.root, "plan", "c")["comparisons"][0]
        self.assertEqual(comparison["kind"], "Related Failure")
        self.assertIn("comparability unknown", comparison["reason"])
        self.assertNotIn("blocked", comparison)

    def test_new_report_with_lower_id_is_selected_when_limit_is_full(self):
        c = self.candidate("c")
        self.report(c, "zzz-old")
        before = decision_context(self.ws.root, "verify", "c", limit=1)
        self.report(c, "aaa-new")
        after = decision_context(self.ws.root, "verify", "c", limit=1)
        self.assertEqual(after["reports"][0]["id"], "aaa-new")
        self.assertNotEqual(before["evidence_key"], after["evidence_key"])

    def test_old_pass_historical_but_current_revalidation_allowed(self):
        c = self.candidate("c")
        self.report(c, "old", "PASS")
        self.steer()
        self.report(c, "new", "PASS")
        context = decision_context(self.ws.root, "verify", "c")
        self.assertEqual(context["candidates"][0]["validity"], "historical_only")
        self.assertEqual({r["id"]: r["validity"] for r in context["reports"]},
                         {"old": "historical_only", "new": "current_valid"})
        self.assertEqual(context["uncovered_claims"], [])
        self.ws.adopt("c", "final", ["new"])

    def test_corruption_and_wrong_frozen_version_never_current_valid(self):
        c = self.candidate("c")
        r = self.report(c, "r", "PASS")
        Path(r["evidence"][0]["path"]).write_text("corrupt")
        self.assertEqual(decision_context(self.ws.root, "verify", "c")["reports"][0]["validity"], "unavailable")
        state = self.ws.read()
        state["candidates"]["c"].update(mode="manipulation", physics_version="wrong", discretization_digest="d")
        state["reports"]["r"]["claim"]["mode"] = "manipulation"
        state["frozen_physics"] = dict(version="actual", task_revision=1, discretization_digest="d", files=c["artifacts"])
        atomic_json(self.ws.path, state)
        context = decision_context(self.ws.root, "verify", "c")
        self.assertNotEqual(context["reports"][0]["validity"], "current_valid")

    def test_missing_frozen_file_and_hash_budget_preserve_uncertainty(self):
        c = self.candidate("c")
        self.report(c, "r", "PASS")
        context = decision_context(self.ws.root, "verify", "c", verify_bytes=0)
        self.assertEqual(context["cost"]["hashed_files"], 0)
        self.assertEqual(context["reports"][0]["validity"], "unverified")
        state = self.ws.read()
        state["candidates"]["c"].update(mode="manipulation", physics_version="p", discretization_digest="d")
        state["reports"]["r"]["claim"]["mode"] = "manipulation"
        state["frozen_physics"] = dict(version="p", task_revision=1, discretization_digest="d",
            files=[dict(path=str(self.root / "missing"), sha256="missing", bytes=10)])
        atomic_json(self.ws.path, state)
        self.assertEqual(decision_context(self.ws.root, "verify", "c")["reports"][0]["validity"], "unavailable")

    def test_mismatched_adoption_report_is_not_current(self):
        c, s = self.candidate("c"), self.candidate("sibling")
        self.report(s, "r", "PASS")
        state = self.ws.read()
        state["adoptions"].append(dict(candidate_id="c", task_revision=1, reports=["r"], claims=[self.claim], level="accepted"))
        atomic_json(self.ws.path, state)
        self.assertNotEqual(decision_context(self.ws.root)["adoptions"][0]["validity"], "current_valid")

    def test_byte_and_item_bounds_apply_to_actual_stdout_and_out(self):
        c = self.candidate("c")
        for i in range(9):
            self.report(c, "r%d" % i)
        args = [sys.executable, "-B", "-m", "h4d", "context", str(self.ws.root),
                "--candidate", "c", "--purpose", "diagnose", "--terms", "slip", "--max-bytes", "2048", "--limit", "2"]
        run = subprocess.run(args, cwd=ROOT, capture_output=True)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertLessEqual(len(run.stdout), 2048)
        output = self.root / "context.json"
        run = subprocess.run(args[:4] + ["--out", str(output)] + args[4:], cwd=ROOT, capture_output=True)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertLessEqual(output.stat().st_size, 2048)
        self.assertGreater(read_json(output)["omitted"]["reports"], 0)

    def test_same_file_verified_once_and_no_workspace_writes_or_process_spawn(self):
        c = self.candidate("c")
        self.report(c, "r")
        before = self.ws.path.read_bytes()
        from harness.io import verify_record
        with patch("harness.context.verify_record", wraps=verify_record) as verify, \
                patch("subprocess.Popen", side_effect=AssertionError("Context must not spawn")):
            context = decision_context(self.ws.root, "diagnose", "c")
        self.assertEqual(verify.call_count, 2)
        self.assertEqual(context["cost"]["hashed_files"], 2)
        self.assertEqual(before, self.ws.path.read_bytes())

    def test_missing_case_and_unimplemented_case_queries(self):
        self.candidate("c")
        self.assertEqual(decision_context(self.ws.root, "diagnose", "c", ["no-case-has-this"])["cases"], [])
        case = decision_context(self.ws.root, "diagnose", "c", ["material", "force"])["cases"][0]
        tool = next(q for q in case["queries"] if q["name"] == "material_tracking")
        self.assertEqual(tool["status"], "unavailable")

    def test_actual_agent_quoted_symptom_phrase_retrieves_related_case(self):
        self.candidate("c")
        context = decision_context(self.ws.root, "diagnose", "c",
                                   ["slip contact migration friction material thickness normal load"])
        self.assertEqual(context["cases"][0]["id"], "contact_migration")
        self.assertEqual(context["cases"][0]["applicability_status"], "unknown")
        self.assertIn("slip", context["cases"][0]["matched_terms"])

    def test_truncated_pass_is_not_claimed_as_returned_coverage(self):
        c = self.candidate("c")
        r = self.report(c, "r", "PASS")
        state = self.ws.read()
        state["reports"][r["id"]]["checked"] = ["huge coverage " * 1000]
        atomic_json(self.ws.path, state)
        context = decision_context(self.ws.root, "verify", "c", max_bytes=2048)
        if context["reports"]:
            self.assertTrue(context["reports"][0]["summary_only"])
        self.assertTrue(context["uncovered_claims"] == [self.claim] or isinstance(context["uncovered_claims"], str))

    def test_large_context_preserves_selected_outcome_before_secondary_metadata(self):
        c = self.candidate("c")
        self.report(c, "selected-fail")
        state = self.ws.read()
        state["reports"]["selected-fail"]["checked"] = ["actual coverage " * 500] * 5
        state["task"]["constraints"] = {"long": "secondary task detail " * 100}
        atomic_json(self.ws.path, state)
        context = decision_context(self.ws.root, "diagnose", "c", max_bytes=8192)
        self.assertEqual(context["reports"][0]["id"], "selected-fail")
        self.assertTrue(context["reports"][0]["summary_only"])
        self.assertIn("#/reports/selected-fail", context["reports"][0]["ref"])

    def test_compaction_keeps_short_failure_reason_after_two_success_checks(self):
        c = self.candidate("c")
        self.report(c, "selected-fail")
        state = self.ws.read()
        checks = ["Endpoint still elevated", "No robot collision", "DIP exceeds joint lower limit"]
        state["reports"]["selected-fail"]["checked"] = checks
        state["task"]["constraints"] = {"long": "secondary detail " * 350}
        atomic_json(self.ws.path, state)
        context = decision_context(self.ws.root, "diagnose", "c",
                                   terms=["force", "material", "slip", "geometry", "time"])
        self.assertEqual(context["reports"][0]["checked"], checks)
        self.assertFalse(context["reports"][0].get("summary_only", False))
        self.assertGreater(context["omitted"]["cases"], 0)

    def test_large_candidate_description_cannot_evict_selected_report_first(self):
        c = self.candidate("c")
        self.report(c, "selected-fail")
        state = self.ws.read()
        state["candidates"]["c"]["question"] = "Large candidate description " * 1000
        atomic_json(self.ws.path, state)
        for purpose in ("resume", "diagnose", "plan", "verify"):
            context = decision_context(self.ws.root, purpose, "c")
            self.assertEqual(context["reports"][0]["id"], "selected-fail")

    def test_absolute_cli_selects_own_package_without_changing_caller_cwd(self):
        shadow = self.root / "h4d"
        shadow.mkdir()
        (shadow / "__init__.py").write_text("")
        (shadow / "__main__.py").write_text("raise RuntimeError('old shadowed package')\n")
        env = dict(os.environ, H4D_PYTHON=sys.executable)
        run = subprocess.run(["bash", str(ROOT / "harness.sh"), "context", "research"],
                             cwd=self.root, env=env, capture_output=True)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(json.loads(run.stdout)["state_ref"], str(self.ws.path))

    def test_linked_runner_metadata_cost_progress_and_identity_are_read_only(self):
        from harness.runner import run_experiment
        script = self.root / "worker.py"
        script.write_text("import os\nfrom pathlib import Path\nPath(os.environ['H4D_RUN_DIR']).joinpath('out.txt').write_text('fixture')\n")
        runroot = self.root / "runs" / "one"
        spec = dict(question="Infrastructure only", phase="infrastructure", task_revision=1,
            identity=dict(model="m", inputs="i", code="c", config="k"), cwd=str(self.root),
            argv=[sys.executable, "-B", str(script)], files=[dict(path=str(script))], expected_outputs=[dict(path="out.txt")])
        receipt = run_experiment(spec, runroot)
        self.candidate("c", run_directory=str(runroot))
        before = (runroot / "run.json").read_bytes()
        result = decision_context(self.ws.root, "plan", "c")
        self.assertEqual(result["runs"][0]["elapsed_s"], receipt["elapsed_s"])
        self.assertEqual(result["runs"][0]["output_bytes"], 7)
        self.assertEqual(result["comparisons"][0]["kind"], "Unknown")
        self.assertEqual(before, (runroot / "run.json").read_bytes())

    def recorded_run(self):
        """Real finite CPU worker; the metadata is a synthetic comparison fixture."""
        from harness.runner import run_experiment
        script = self.root / "complete-worker.py"
        script.write_text(
            "import os\nfrom pathlib import Path\n"
            "root=Path(os.environ['H4D_RUN_DIR'])\n"
            "(root/'out.txt').write_text('fixture')\n"
            "(root/'progress.json').write_text('{\"step\": 5}')\n"
        )
        identity = {key: "fixture-v1" for key in
                    ("model", "inputs", "code", "config", "initial_state", "controller",
                     "parameters", "numerics", "backend", "environment")}
        identity["seed"] = 0
        spec = dict(question="Finite infrastructure fixture", phase="infrastructure", task_revision=1,
                    identity=identity, cwd=str(self.root), argv=[sys.executable, "-B", str(script)],
                    files=[dict(path=str(script))], expected_outputs=[dict(path="out.txt")],
                    progress_file="progress.json")
        runroot = self.root / "runs" / "complete"
        receipt = run_experiment(spec, runroot, poll_s=.02)
        self.assertEqual(receipt["status"], "completed")
        candidate = self.ws.register_candidate(dict(id="complete", question=spec["question"],
            mode="reconstruction_4d", task_revision=1, identity=identity, run_directory=str(runroot),
            artifacts=[dict(path=str(runroot / "out.txt"))]))
        return candidate, spec, receipt, runroot

    def test_actual_runner_manifest_matches_proposed_paths_and_changed_controller(self):
        candidate, spec, _, runroot = self.recorded_run()
        before = {path: path.read_bytes() for path in
                  (self.ws.path, runroot / "spec.json", runroot / "run.json")}
        self.assertNotIn("sha256", spec["files"][0])
        result = decision_context(self.ws.root, "plan", candidate["id"], experiment=spec)
        self.assertEqual(result["comparisons"][0]["kind"], "Identical Experiment")
        revised = copy.deepcopy(spec)
        revised["identity"]["controller"] = "fixture-v2"
        result = decision_context(self.ws.root, "plan", candidate["id"], experiment=revised)
        self.assertEqual(result["comparisons"][0]["kind"], "Comparable Experiment")
        self.assertEqual(result["comparisons"][0]["identity_differences"]["controller"],
                         dict(proposed="fixture-v2", previous="fixture-v1"))
        self.assertNotIn("blocked", result["comparisons"][0])
        self.assertEqual(before, {path: path.read_bytes() for path in before})

    def test_running_receipt_reads_latest_progress_without_spawning_or_mutating(self):
        from harness.runner import process_identity
        candidate, _, receipt, runroot = self.recorded_run()
        # The worker has exited. Use this test's real PID identity to exercise
        # liveness reads without starting an ongoing simulation/background job.
        receipt.update(status="running", progress={"step": 0}, supervisor=process_identity(os.getpid()), child=None)
        atomic_json(runroot / "run.json", receipt)
        before = {path: path.read_bytes() for path in
                  (self.ws.path, runroot / "spec.json", runroot / "run.json", runroot / "progress.json")}
        with patch("subprocess.Popen", side_effect=AssertionError("Retrieval must not launch work")):
            result = decision_context(self.ws.root, "resume", candidate["id"])
        item = result["runs"][0]
        self.assertEqual(item["status"], "running")
        self.assertTrue(item["live_supervisor"])
        self.assertIsNone(item["live_child"])
        self.assertEqual(item["progress"], {"step": 5})
        self.assertEqual(item["validity"], "unverified")
        self.assertEqual(before, {path: path.read_bytes() for path in before})

    def test_proposed_physics_context_never_opens_another_task_gate(self):
        candidate, spec, _, _ = self.recorded_run()
        proposed = dict(spec, phase="physics_validation", workspace=str(self.root / "other-task"))
        with patch("harness.physics_gate.authorize", side_effect=AssertionError("Cross-task read")):
            context = decision_context(self.ws.root, "plan", candidate["id"], experiment=proposed)
        self.assertEqual(context["comparisons"][0]["kind"], "Unknown")

    def test_mismatched_run_spec_or_candidate_identity_is_not_comparable(self):
        candidate, spec, _, runroot = self.recorded_run()
        bad_spec = copy.deepcopy(spec)
        bad_spec["identity"]["controller"] = "different-spec"
        atomic_json(runroot / "spec.json", bad_spec)
        result = decision_context(self.ws.root, "plan", candidate["id"], experiment=spec)
        self.assertEqual(result["comparisons"][0]["kind"], "Unknown")
        atomic_json(runroot / "spec.json", spec)
        state = self.ws.read()
        state["candidates"][candidate["id"]]["identity"]["controller"] = "different-candidate"
        atomic_json(self.ws.path, state)
        result = decision_context(self.ws.root, "plan", candidate["id"], experiment=spec)
        self.assertEqual(result["comparisons"][0]["kind"], "Unknown")

    def test_candidate_mano_plan_without_run_is_available_but_not_validated_execution(self):
        plan = self.root / "plan.json"
        atomic_json(plan, dict(metrics={"slip_m": .01}, source_window_s=[1, 2],
                              task_success_definition="synthetic condition"))
        self.candidate("unlinked", mano_plan=file_record(plan))
        before = self.ws.path.read_bytes()
        result = decision_context(self.ws.root, "plan", "unlinked")
        self.assertEqual(result["runs"], [])
        self.assertEqual(result["mano_plan"]["ref"], str(plan))
        self.assertEqual(result["mano_plan"]["metrics"], {"slip_m": .01})
        self.assertEqual(result["mano_plan"]["validity"], "unverified")
        self.assertEqual(result["comparisons"][0]["kind"], "Unknown")
        self.assertEqual(before, self.ws.path.read_bytes())
        plan.write_text("corrupted definition")
        result = decision_context(self.ws.root, "resume", "unlinked")
        self.assertEqual(result["mano_plan"]["validity"], "unavailable")
        self.assertNotIn("metrics", result["mano_plan"])


class ExperimentComparisonTests(unittest.TestCase):
    def spec(self):
        fields = ("model", "inputs", "code", "config", "initial_state", "controller", "parameters", "numerics", "backend", "environment")
        return dict(identity={**{k: "version1" for k in fields}, "seed": 0}, argv=["worker"], cwd="/fixture",
                    phase="physics_fit", files=[dict(path="/fixture/config", role="input", sha256="hash", bytes=10)])

    def test_complete_identity_and_changes_and_unknown_old_records(self):
        a = self.spec()
        self.assertEqual(compare_experiments(a, a)["kind"], "Identical Experiment")
        b = copy.deepcopy(a)
        b["identity"]["controller"] = "version2"
        result = compare_experiments(a, b)
        self.assertEqual(result["kind"], "Comparable Experiment")
        self.assertIn("controller", result["identity_differences"])
        b["identity"].pop("initial_state")
        self.assertEqual(compare_experiments(a, b)["kind"], "Unknown")
        for bad in (None, "unknown", "unavailable", ""):
            b = copy.deepcopy(a)
            b["identity"]["parameters"] = bad
            self.assertEqual(compare_experiments(b, b)["kind"], "Unknown")

    def test_same_content_at_swapped_paths_is_not_identical_and_replication_not_blocked(self):
        a, b = self.spec(), self.spec()
        b["files"][0]["path"] = "/different/config"
        result = compare_experiments(a, b)
        self.assertNotEqual(result["kind"], "Identical Experiment")
        self.assertNotIn("blocked", result)
        self.assertNotIn("blocked", compare_experiments(a, a))

    def test_execution_or_unknown_scientific_fields_cannot_be_ignored(self):
        for key, value in (("execution_mode", "offline_prescribed_motion"),
                           ("object_state_overwrite", True), ("future_controller_field", "new")):
            a, b = self.spec(), self.spec()
            b[key] = value
            result = compare_experiments(a, b)
            self.assertNotEqual(result["kind"], "Identical Experiment")
            self.assertIn(key, result["different_fields"])


class FrozenContextComparisonTests(GateFixture, unittest.TestCase):
    """Actual runner/gates with synthetic contract workers, not object dynamics."""

    def test_frozen_and_mano_inputs_compare_identically_without_generated_locks(self):
        from harness.runner import run_experiment
        self.ready()
        for phase in ("physics_validation", "mano_replay"):
            with self.subTest(phase=phase):
                spec = self.spec(phase)
                spec["identity"] = ExperimentComparisonTests().spec()["identity"]
                root = self.root / "runs" / phase
                receipt = run_experiment(spec, root, poll_s=.02)
                self.assertEqual(receipt["status"], "completed", receipt["errors"])
                cid = phase + "-comparison"
                self.ws.register_candidate(dict(id=cid, question="Compare frozen inputs", task_revision=1,
                    mode="mano_replay" if phase == "mano_replay" else "physics_fit", identity=spec["identity"],
                    run_directory=str(root), physics_version=spec["physics_version"],
                    discretization_digest=spec["discretization_digest"], artifacts=[dict(path=str(root / "result.json"))]))
                before = {p: p.read_bytes() for p in (self.ws.path, root / "spec.json", root / "run.json")}
                context = decision_context(self.ws.root, "plan", cid, experiment=spec)
                self.assertEqual(context["comparisons"][0]["kind"], "Identical Experiment")
                unique_inputs = {(r["path"], r["sha256"], r["bytes"]) for r in receipt["files"]}
                unique_inputs |= {(r["path"], r["sha256"], r["bytes"])
                                  for r in self.ws.read()["candidates"][cid]["artifacts"]}
                exact_budget = sum(size for _, _, size in unique_inputs)
                bounded = decision_context(self.ws.root, "plan", cid, experiment=spec, verify_bytes=exact_budget)
                self.assertEqual(bounded["comparisons"][0]["kind"], "Identical Experiment")
                self.assertEqual(bounded["cost"]["hashed_bytes"], exact_budget)
                self.assertGreater(len(receipt["files"]), len(spec["files"]))
                changed = copy.deepcopy(spec)
                changed["identity"]["controller"] = "revised-controller"
                comparison = decision_context(self.ws.root, "plan", cid, experiment=changed)["comparisons"][0]
                self.assertEqual(comparison["kind"], "Comparable Experiment")
                self.assertNotIn("blocked", comparison)
                for field in ("physics_version", "discretization_digest"):
                    bad = dict(spec, **{field: "wrong-binding"})
                    self.assertEqual(decision_context(self.ws.root, "plan", cid, experiment=bad)["comparisons"][0]["kind"], "Unknown")
                incomplete = copy.deepcopy(spec)
                incomplete["identity"].pop("seed")
                self.assertEqual(decision_context(self.ws.root, "plan", cid, experiment=incomplete)["comparisons"][0]["kind"], "Unknown")
                self.assertEqual(before, {p: p.read_bytes() for p in before})
                broken = copy.deepcopy(receipt)
                broken["files"].pop(1)
                atomic_json(root / "run.json", broken)
                self.assertEqual(decision_context(self.ws.root, "plan", cid, experiment=spec)["comparisons"][0]["kind"], "Unknown")
                atomic_json(root / "run.json", receipt)
                lock = root / ("mano_lock.json" if phase == "mano_replay" else "physics_lock.json")
                lock.write_text("corrupt lock")
                self.assertEqual(decision_context(self.ws.root, "plan", cid, experiment=spec)["comparisons"][0]["kind"], "Unknown")


if __name__ == "__main__":
    unittest.main()
