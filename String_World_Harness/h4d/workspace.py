"""Versioned task, scoped steering, immutable candidate/evidence identities.

This ledger does not schedule research or set the platform goal's status.
Only the main agent should mutate it; that ownership is a prompt convention.
"""
import copy
from pathlib import Path
from .io import atomic_json, digest, encoded, file_record, lock, now, read_json, verify_record

MODES = {"reconstruction_4d", "physics_fit", "mano_replay", "manipulation", "interaction_transfer"}
STEERING = {"goal_change", "factual_correction", "constraint_change", "local_acceptance",
            "branch_stop", "preference"}
VERDICTS = {"PASS", "FAIL", "INCOMPLETE", "NOT_APPLICABLE"}


def validate_scope(scope):
    if not isinstance(scope, dict) or not scope.get("object_id") or not scope.get("aspect"):
        raise ValueError("Scope requires object_id, mode, aspect and time_window_s (or null)")
    if scope.get("mode") not in MODES or "time_window_s" not in scope:
        raise ValueError("Invalid mode or absent time scope")
    window = scope["time_window_s"]
    if window is not None and (not isinstance(window, list) or len(window) != 2 or
                               window[0] > window[1]):
        raise ValueError("time_window_s must be [start, end] or null")


def validate_task(task):
    if not task.get("objective") or task.get("mode") not in MODES or not task.get("object_id"):
        raise ValueError("Task requires objective, mode and object_id")
    for claim in task.get("deliverable_claims", []):
        validate_scope(claim)
    if "deliverable_claims" not in task:
        raise ValueError("Declare deliverable_claims, possibly [] while defining the task")
    if "pipeline" in task:
        from .transfer_gate import validate_pipeline
        validate_pipeline(task["pipeline"])


class Workspace:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self.path = self.root / "state.json"

    def init(self, task):
        validate_task(task)
        with lock(self.root / ".state.lock"):
            if self.path.exists():
                raise ValueError("Workspace exists; use steering to revise it")
            state = {"schema_version": 1, "revision": 1, "task": task,
                     "created_at": now(), "decisions": [], "candidates": {}, "reports": {},
                     "adoptions": [], "working_candidate": None, "final_candidate": None,
                     "events": [], "data_roles": {}}
            atomic_json(self.path, state)
            return state

    def read(self):
        return read_json(self.path)

    def fit_policy(self, spec):
        from .physics_gate import register_policy
        return self._update(lambda state: register_policy(state, spec))

    def freeze_physics(self, spec):
        from .physics_gate import freeze
        from .transfer_gate import authorize_transfer

        def action(state):
            if state.get("frozen_physics") or spec.get("task_revision") != state["revision"]:
                return freeze(state, spec)
            candidate = state["candidates"][spec["candidate_id"]]
            gate = authorize_transfer(dict(candidate, phase="physics_fit"), self, state)
            return freeze(state, spec, observation_gate=gate)
        return self._update(action)

    def reopen_physics(self, reason):
        from .physics_gate import reopen
        return self._update(lambda state: reopen(state, reason))

    def _update(self, action):
        with lock(self.root / ".state.lock"):
            state = self.read()
            result = action(state)
            atomic_json(self.path, state)
            return result

    def steer(self, decision):
        """Record an interpreted user decision; never infer semantics from text."""
        decision = copy.deepcopy(decision)
        if decision.get("kind") not in STEERING or not decision.get("user_quote"):
            raise ValueError("Steering needs a kind and the original user quote")
        if not decision.get("interpretation"):
            raise ValueError("Record the main agent's interpretation separately")
        validate_scope(decision["scope"])
        if decision["kind"] == "branch_stop" and not decision.get("branch_id"):
            raise ValueError("branch_stop needs a branch_id; it is not a global stop")
        if decision["kind"] == "local_acceptance" and decision["scope"]["time_window_s"] is None:
            raise ValueError("Local acceptance needs an explicit time window")
        patch = decision.get("task_patch", {})
        allowed = {"objective", "mode", "object_id", "deliverable_claims", "constraints", "pipeline"}
        if set(patch) - allowed:
            raise ValueError("Unsupported task patch")
        if decision["kind"] not in {"goal_change", "constraint_change", "factual_correction"} and patch:
            raise ValueError("This decision must not silently rewrite the task")
        if "objective" in patch and decision["kind"] != "goal_change":
            raise ValueError("Changing the global objective requires explicit goal_change")

        def action(state):
            known = {x["id"] for x in state["decisions"]}
            if set(decision.get("supersedes", [])) - known:
                raise ValueError("Unknown superseded decision")
            state["revision"] += 1
            decision.update(id="d%04d" % state["revision"], revision=state["revision"], at=now())
            state["task"].update(patch)
            validate_task(state["task"])
            state["decisions"].append(decision)
            # Historical local acceptance survives with its old scope and revision.
            # A final pointer, however, must be rechecked against the revised task.
            state["final_candidate"] = None
            return decision
        return self._update(action)

    def register_candidate(self, spec):
        spec = copy.deepcopy(spec)
        for key in ("id", "question", "mode", "identity", "artifacts", "task_revision"):
            if key not in spec:
                raise ValueError("Candidate missing " + key)
        if spec["mode"] not in MODES or not spec["question"]:
            raise ValueError("Candidate needs mode and scientific question")
        # Model, inputs, code, config and initial state can be file hashes or named
        # immutable version IDs; the caller must state missing pieces explicitly.
        for key in ("model", "inputs", "code", "config"):
            if not spec["identity"].get(key):
                raise ValueError("Candidate identity missing " + key)
        spec["artifacts"] = [file_record(x["path"], x.get("role", "candidate"))
                             for x in spec["artifacts"]]
        if not spec["artifacts"]:
            raise ValueError("No candidate artifacts")
        spec["artifact_digest"] = digest(spec["artifacts"])
        spec["created_at"] = now()

        def action(state):
            if spec["id"] in state["candidates"]:
                raise ValueError("Candidate IDs are immutable")
            if spec["task_revision"] != state["revision"]:
                raise ValueError("Candidate created for stale task revision")
            if spec.get("parent") is not None and spec["parent"] not in state["candidates"]:
                raise ValueError("Unknown parent")
            state["candidates"][spec["id"]] = spec
            return spec
        return self._update(action)

    def register_report(self, report):
        report = copy.deepcopy(report)
        for key in ("id", "candidate_id", "task_revision", "artifact_digest", "claim", "status",
                    "checked", "unknown", "evidence"):
            if key not in report:
                raise ValueError("Report missing " + key)
        validate_scope(report["claim"])
        if report["status"] not in VERDICTS or not report["checked"]:
            raise ValueError("Report requires scoped status and actual coverage")
        report["evidence"] = [file_record(x["path"], x.get("role", "raw_evidence"))
                              for x in report["evidence"]]
        if not report["evidence"]:
            raise ValueError("Reports need referenced artifacts, not only prose")
        report["recorded_at"] = now()

        def action(state):
            if report["id"] in state["reports"]:
                raise ValueError("Report IDs are immutable")
            candidate = state["candidates"][report["candidate_id"]]
            if report["artifact_digest"] != candidate["artifact_digest"]:
                raise ValueError("Report concerns a different artifact")
            if report["claim"]["mode"] != candidate["mode"]:
                raise ValueError("A geometric candidate cannot inherit a dynamics claim")
            if report["task_revision"] > state["revision"]:
                raise ValueError("Report has an unknown future task revision")
            for record in candidate["artifacts"]:
                verify_record(record)
            state["reports"][report["id"]] = report
            return report
        return self._update(action)

    def adopt(self, candidate_id, level, report_ids=None):
        if level not in {"working", "accepted", "final"}:
            raise ValueError("level must be working, accepted or final")
        report_ids = report_ids or []

        def action(state):
            candidate = state["candidates"][candidate_id]
            if candidate["task_revision"] != state["revision"] and candidate["mode"] == "physics_fit":
                raise ValueError("Fit adoption requires a current task revision")
            if candidate["mode"] == "physics_fit":
                from .transfer_gate import authorize_transfer
                authorize_transfer(dict(candidate, phase="physics_fit"), self, state)
            if candidate["mode"] in {"mano_replay", "manipulation", "interaction_transfer"}:
                frozen = state.get("frozen_physics")
                exploring = candidate.get("physics_candidate_id") is not None
                if exploring:
                    if level != "working":
                        raise ValueError("Exploratory physics cannot support accepted/final adoption; freeze and validate the selected model")
                    from .physics_gate import authorize
                    authorize(dict(candidate, phase=candidate["mode"], workspace=str(self.root)))
                elif (not frozen or frozen["task_revision"] != state["revision"] or
                        candidate.get("physics_version") != frozen["version"] or
                        not frozen.get("discretization_digest") or
                        candidate.get("discretization_digest") != frozen["discretization_digest"]):
                    raise ValueError("Interaction adoption requires the current frozen physics version and mesh")
                for record in (frozen or {}).get("files", []):
                    verify_record(record)
                if level in {"accepted", "final"}:
                    from .transfer_gate import authorize_transfer
                    gate = authorize_transfer(dict(candidate, phase=candidate["mode"]), self, state)
                    if candidate["mode"] == "mano_replay":
                        from .mano import accepted_result
                        files = accepted_result(candidate.get("mano_result"), gate["mano"])
                        if files[0]["sha256"] not in {r["sha256"] for r in candidate["artifacts"]}:
                            raise ValueError("Accepted MANO result must belong to the evaluated candidate")
            for record in candidate["artifacts"]:
                verify_record(record)
            claims = []
            for rid in report_ids:
                report = state["reports"][rid]
                if (report["candidate_id"] != candidate_id or report["status"] != "PASS" or
                        report["task_revision"] != state["revision"] or
                        report["artifact_digest"] != candidate["artifact_digest"]):
                    raise ValueError("Stale, failed, or mismatched adoption evidence")
                for record in report["evidence"]:
                    verify_record(record)
                claims.append(report["claim"])
            if level in {"accepted", "final"} and not claims:
                raise ValueError("Scoped accepted/final adoption requires current PASS evidence")
            if level == "final":
                required = state["task"]["deliverable_claims"]
                if not required or not {digest(c) for c in required} <= {digest(c) for c in claims}:
                    raise ValueError("Final adoption lacks declared deliverable scopes")
                state["final_candidate"] = candidate_id
            if level == "working":
                state["working_candidate"] = candidate_id
            receipt = {"at": now(), "task_revision": state["revision"], "candidate_id": candidate_id,
                       "level": level, "reports": report_ids, "claims": claims}
            state["adoptions"].append(receipt)
            return receipt
        return self._update(action)

    def register_event(self, event):
        if event.get("log_version") == "pure_physical_event/v1":
            self.register_events([event], self.read()["revision"])
            return next(e for e in self.read()["events"] if e["id"] == event["id"])
        event = copy.deepcopy(event)
        for key in ("id", "time_window_s", "participants", "material_regions", "relations", "source"):
            if key not in event:
                raise ValueError("Event missing " + key)
        if event.get("epistemic") not in {"observed", "user_confirmed", "inferred", "model_predicted"}:
            raise ValueError("Event must distinguish observations from inferences")
        window = event["time_window_s"]
        if len(window) != 2 or window[0] > window[1]:
            raise ValueError("Invalid event time window")

        def action(state):
            if event["id"] in {x["id"] for x in state["events"]}:
                raise ValueError("Event IDs are immutable; supersede explicitly")
            event["task_revision"] = state["revision"]
            state["events"].append(event)  # Events may overlap; no fake state partition.
            return event
        return self._update(action)

    def register_events(self, events, expected_revision, allow_existing=False):
        """Register a checked pure-log batch atomically; never adopts a result."""
        from .event_log import validate_pure_event
        if isinstance(expected_revision, bool) or not isinstance(expected_revision, int):
            raise ValueError("Expected task revision must be an integer")
        events = copy.deepcopy(events)
        if not isinstance(events, list):
            raise ValueError("Events must be a list")
        verified = {}
        for event in events:
            validate_pure_event(event, verified=verified)
        ids = [event["id"] for event in events]
        if len(ids) != len(set(ids)):
            raise ValueError("Duplicate Event IDs in batch")

        def action(state):
            if state["revision"] != expected_revision:
                raise ValueError("Event extraction concerns a stale task revision")
            known = {e["id"]: e for e in state["events"]}
            additions, results = [], []
            for event in events:
                if event["object_id"] != state["task"]["object_id"]:
                    raise ValueError("Event concerns a different object")
                event["task_revision"] = expected_revision
                if event["id"] in known:
                    if not allow_existing or encoded(known[event["id"]]) != encoded(event):
                        raise ValueError("Event IDs are immutable; conflicting or duplicate Event")
                    results.append({"id": event["id"], "status": "already_registered"})
                else:
                    additions.append(event)
                    results.append({"id": event["id"], "status": "registered"})
            state["events"].extend(additions)
            return {"task_revision": expected_revision, "events": results}
        return self._update(action)

    def assign_data_role(self, event_id, role, reason):
        if role not in {"train", "development", "heldout"} or not reason:
            raise ValueError("Data role and reason required")

        def action(state):
            old = state["data_roles"].get(event_id)
            if old and old["role"] in {"train", "development"} and role == "heldout":
                raise ValueError("Used development evidence cannot become independent heldout")
            item = {"role": role, "reason": reason, "at": now(), "previous": old}
            state["data_roles"][event_id] = item
            return item
        return self._update(action)
