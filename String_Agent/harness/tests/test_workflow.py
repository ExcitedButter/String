import copy
from pathlib import Path
import tempfile
import unittest
from harness.workspace import Workspace
from harness.io import atomic_json, read_json, digest


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="h4d-workflow-")
        self.root = Path(self.temporary.name)
        self.workspace = Workspace(self.root / "task")
        self.scope = {"object_id": "synthetic_object", "mode": "reconstruction_4d", "aspect": "interaction_geometry",
                      "time_window_s": [0, 10]}
        self.task = {"objective": "Reconstruct the full interaction", "mode": "reconstruction_4d",
                     "object_id": "synthetic_object", "deliverable_claims": [self.scope],
                     "constraints": {"attachments": "not_authorized"}}
        self.workspace.init(self.task)
        self.artifact = self.root / "trajectory.json"
        atomic_json(self.artifact, {"time_s": [0, 10], "fixture": True})

    def tearDown(self):
        self.temporary.cleanup()

    def candidate(self, name="c1", parent=None):
        return self.workspace.register_candidate({"id": name, "question": "Does geometry preserve passage?",
                    "mode": "reconstruction_4d", "identity": dict(model="fixture", code="fixture", inputs="fixture", config="fixture"),
                    "artifacts": [{"path": str(self.artifact)}], "task_revision": self.workspace.read()["revision"], "parent": parent})

    def report(self, candidate, name="r1", scope=None, revision=None):
        evidence = self.root / (name + ".json")
        atomic_json(evidence, {"fixture_raw_measurement": [0, 1]})
        return self.workspace.register_report({"id": name, "candidate_id": candidate["id"],
                   "artifact_digest": candidate["artifact_digest"], "task_revision": revision or self.workspace.read()["revision"],
                   "claim": scope or self.scope, "status": "PASS", "checked": ["fixture full window"], "unknown": [],
                   "evidence": [{"path": str(evidence), "role": "fixture_measurement"}]})

    def decision(self, kind, **extra):
        return {"kind": kind, "user_quote": "Continue, but I only accept this short segment.", "interpretation": "scope-limited decision",
                "scope": {**self.scope, "time_window_s": [0, 1]}, **extra}

    def test_local_acceptance_does_not_complete_global_task(self):
        candidate = self.candidate()
        self.workspace.steer(self.decision("local_acceptance"))
        report = self.report(candidate, scope={**self.scope, "time_window_s": [0, 1]})
        self.workspace.adopt("c1", "accepted", [report["id"]])
        with self.assertRaises(ValueError):
            self.workspace.adopt("c1", "final", [report["id"]])
        state = self.workspace.read()
        self.assertEqual(state["task"]["objective"], self.task["objective"])
        self.assertIsNone(state["final_candidate"])

    def test_branch_stop_does_not_stop_goal(self):
        self.workspace.steer(self.decision("branch_stop", branch_id="large_torque_trial"))
        state = self.workspace.read()
        self.assertEqual(state["task"]["objective"], self.task["objective"])
        self.assertEqual(state["decisions"][0]["branch_id"], "large_torque_trial")
        with self.assertRaises(ValueError):
            self.workspace.steer(self.decision("branch_stop"))

    def test_steering_invalidates_adoption_without_discarding_local_history(self):
        candidate = self.candidate()
        report = self.report(candidate)
        self.workspace.adopt("c1", "final", ["r1"])
        self.workspace.steer(self.decision("factual_correction", interpretation="Index/middle form passage; not all fingers grasp"))
        state = self.workspace.read()
        self.assertIsNone(state["final_candidate"])
        self.assertEqual(len(state["adoptions"]), 1)
        with self.assertRaises(ValueError):
            self.workspace.adopt("c1", "accepted", ["r1"])
        self.report(candidate, "r2")
        self.workspace.adopt("c1", "final", ["r2"])

    def test_more_force_is_not_implicit_attachment_permission(self):
        self.workspace.steer(self.decision("constraint_change", user_quote="Allow more torque during this segment.",
                                          task_patch={"constraints": {"attachments": "not_authorized", "higher_torque_scope": [0, 1]}}))
        self.assertEqual(self.workspace.read()["task"]["constraints"]["attachments"], "not_authorized")
        with self.assertRaises(ValueError):
            self.workspace.steer(self.decision("local_acceptance", task_patch={"objective": "done"}))

    def test_artifact_postprocessing_cannot_reuse_old_validation(self):
        candidate = self.candidate()
        self.report(candidate)
        atomic_json(self.artifact, {"postprocessed": True})
        with self.assertRaises(ValueError):
            self.workspace.adopt("c1", "accepted", ["r1"])

    def test_geometric_candidate_cannot_inherit_physical_claim(self):
        candidate = self.candidate()
        with self.assertRaises(ValueError):
            self.report(candidate, scope={**self.scope, "mode": "manipulation"})

    def test_data_used_for_development_is_not_independent_holdout(self):
        self.workspace.assign_data_role("event2", "heldout", "reserved before fitting")
        self.workspace.assign_data_role("event2", "development", "used to select the friction model")
        with self.assertRaises(ValueError):
            self.workspace.assign_data_role("event2", "heldout", "want to call it heldout again")

    def test_overlapping_events_and_epistemic_scope(self):
        for i, epistemic in enumerate(["observed", "inferred"]):
            self.workspace.register_event({"id": "e"+str(i), "time_window_s": [1, 2], "participants": ["left_index"],
                                          "material_regions": ["uncertain_region"], "relations": ["passage"],
                                          "source": "raw camera 0", "epistemic": epistemic})
        self.assertEqual(len(self.workspace.read()["events"]), 2)

    def test_stale_candidate_and_invalid_supersession_are_rejected(self):
        candidate = self.candidate()
        self.workspace.steer(self.decision("preference"))
        candidate["id"] = "stale"
        with self.assertRaises(ValueError):
            self.workspace.register_candidate(candidate)
        before = digest(self.workspace.read())
        with self.assertRaises(ValueError):
            self.workspace.steer(self.decision("preference", supersedes=["unknown"]))
        self.assertEqual(before, digest(self.workspace.read()))


if __name__ == "__main__":
    unittest.main()
