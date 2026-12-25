"""Bounded, read-only decision evidence from the existing task ledger.

This is retrieval, not an acceptance gate, scheduler or persistent cache.
"""
import json
import hashlib
from pathlib import Path
import re

from .io import digest, read_json, verify_record
from .workspace import Workspace

from .resources import CONFIG
PURPOSES = ("resume", "diagnose", "plan", "verify")
IDENTITY_FIELDS = {"model", "inputs", "code", "config", "initial_state", "controller", "seed",
                   "parameters", "numerics", "backend", "environment"}


def _complete_identity(spec):
    identity = spec.get("identity", {})
    return IDENTITY_FIELDS <= identity.keys() and all(
        identity[k] not in (None, "", "unknown", "unavailable") for k in IDENTITY_FIELDS)


def _gate_files(gate):
    from .physics_gate import bound_physics
    return ((bound_physics(gate) or {}).get("files", []) +
            gate.get("transfer_prerequisites", {}).get("files", []))


def _recorded_inputs(spec, receipt, root):
    """Normalize runner inputs; generated locks are represented by their full gate.

    Unknown/missing manifest entries are not silently discarded. Paths and roles
    remain part of identity, even when two files have identical contents.
    """
    gate = receipt.get("physics_gate")
    if not isinstance(gate, dict) or gate.get("phase") != spec.get("phase"):
        return None
    manifest = receipt.get("files", [])
    expected = []
    for declared in spec.get("files", []):
        matches = [r for r in manifest if r.get("path") == str(Path(declared["path"]).resolve())
                   and r.get("role", "input") == declared.get("role", "input")]
        if not matches or any(r != matches[0] for r in matches):
            return None
        if any(k in declared and declared[k] != matches[0].get(k) for k in ("sha256", "bytes")):
            return None
        expected.append(matches[0])
    expected += _gate_files(gate)
    key = lambda r: (r.get("path"), r.get("role", "input"), r.get("sha256"), r.get("bytes"))
    expected_keys = {key(r) for r in expected}
    if not expected_keys <= {key(r) for r in manifest}:
        return None
    locks = {}
    from .physics_gate import bound_physics
    if bound_physics(gate):
        locks[(str(root / "physics_lock.json"), "physics_lock")] = bound_physics(gate)
    mano = gate.get("transfer_prerequisites", {}).get("mano")
    if mano is not None:
        locks[(str(root / "mano_lock.json"), "mano_lock")] = mano
    for record in manifest:
        if key(record) in expected_keys:
            continue
        definition = locks.get((record.get("path"), record.get("role")))
        if definition is None:
            return None
        payload = (json.dumps(definition, indent=2, sort_keys=True, ensure_ascii=False,
                              allow_nan=False) + "\n").encode("utf-8")
        if record.get("bytes") != len(payload) or record.get("sha256") != hashlib.sha256(payload).hexdigest():
            return None
    return dict(spec, files=expected, physical_gate=gate)


def decision_context(workspace, purpose="resume", candidate_id=None, terms=(),
                     limit=5, max_bytes=16384, verify_bytes=64 * 1024 * 1024,
                     experiment=None):
    if purpose not in PURPOSES or not 1 <= limit <= 50 or max_bytes < 2048 or verify_bytes < 0:
        raise ValueError("Invalid context purpose or bounds (max_bytes >= 2048)")
    ws = Workspace(workspace)
    result = {"status": "ok", "purpose": purpose, "state_ref": str(ws.path),
              "validity_scope": "File integrity and declared bindings only; not scientific acceptance. "
              "Use existing adopt/freeze/stage gates before reuse or adoption.",
              "candidates": [], "reports": [], "events": [], "adoptions": [], "runs": [],
              "cases": [], "comparisons": [], "decisions": [], "omitted": {},
              "cost": {"json_reads": 0, "json_bytes": 0, "hashed_files": 0, "hashed_bytes": 0}}
    cost = result["cost"]

    def load(path):
        path = Path(path)
        cost["json_reads"] += 1
        cost["json_bytes"] += path.stat().st_size
        return read_json(path)

    if not ws.path.exists():
        result.update(status="unavailable", reason="Workspace not initialized; audit task inputs first.")
        return result
    state = load(ws.path)
    if isinstance(experiment, (str, Path)):
        experiment = load(experiment)
    task = state["task"]
    revision = state["revision"]
    result.update(task_revision=revision, task={k: task.get(k) for k in
                  ("objective", "object_id", "mode", "deliverable_claims", "pipeline", "constraints")},
                  working_candidate=state.get("working_candidate"), final_candidate=state.get("final_candidate"))
    candidates = state["candidates"]
    selected = candidate_id or state.get("working_candidate") or state.get("final_candidate")
    if candidate_id and candidate_id not in candidates:
        raise ValueError("Unknown candidate: " + candidate_id)
    ids = []
    if selected:
        current = selected
        while current is not None and current in candidates and current not in ids:
            ids.append(current)
            current = candidates[current].get("parent")
    else:
        ids = sorted(candidates, key=lambda cid: (candidates[cid].get("created_at", ""), cid), reverse=True)
    result["omitted"]["candidates"] = max(0, len(ids) - limit)
    ids = ids[:limit]
    superseded = {did for d in state.get("decisions", []) for did in d.get("supersedes", [])}
    decisions = [d for d in reversed(state.get("decisions", [])) if d["id"] not in superseded
                 and d["scope"]["object_id"] == task["object_id"]]
    result["decisions"] = decisions[:limit]
    result["omitted"]["decisions"] = max(0, len(decisions) - limit)
    reports = sorted((r for r in state["reports"].values() if r["candidate_id"] in ids),
                     key=lambda r: (r["candidate_id"] == selected, r.get("recorded_at", ""), r["id"]), reverse=True)
    available_reports = len(reports)
    relations = {}
    if purpose == "diagnose" and selected:
        c = candidates[selected]
        related = []
        for r in state["reports"].values():
            other = candidates[r["candidate_id"]]
            if r["status"] != "FAIL" or r["candidate_id"] in ids or other["mode"] != c["mode"]:
                continue
            if any(not c["identity"].get(k) or c["identity"][k] in ("unknown", "unavailable") or
                   c["identity"][k] != other["identity"].get(k) for k in ("model",)):
                continue
            if c["mode"] in {"mano_replay", "manipulation", "interaction_transfer"} and any(
                    not c.get(k) or c[k] != other.get(k) for k in ("physics_version", "discretization_digest")):
                continue
            parent = c.get("parent")
            shared_parent = parent in candidates and parent == other.get("parent")
            inputs = c["identity"].get("inputs")
            shared_inputs = inputs not in (None, "", "unknown", "unavailable") and inputs == other["identity"].get("inputs")
            window = r["claim"].get("time_window_s")
            overlaps = any(window and p["claim"].get("time_window_s") and
                           p["claim"]["object_id"] == r["claim"]["object_id"] == task["object_id"] and
                           p["claim"]["mode"] == r["claim"]["mode"] == c["mode"] and
                           p["claim"]["time_window_s"][0] <= window[1] and
                           window[0] <= p["claim"]["time_window_s"][1]
                           for p in reports if p["candidate_id"] == selected)
            if (shared_parent or shared_inputs) and overlaps:
                related.append(r)
                relations[r["id"]] = ("shared_parent" if shared_parent else "declared_inputs") + "+model+claim_overlap; diagnostic relation only"
        related.sort(key=lambda r: (r.get("recorded_at", ""), r["id"]), reverse=True)
        reserved = min(2, max(0, limit - 1), len(related))
        available_reports += len(related)
        primary = reports[:max(1, limit - reserved)]
        reports = primary[:1] + related[:reserved] + primary[1:]
        result["omitted"]["related_failures"] = len(related) - reserved
    # Bound selection before touching any artifacts. Every omitted item stays referenced in State.
    result["omitted"]["reports"] = max(0, available_reports - min(len(reports), limit))
    reports = reports[:limit]
    verified = {}

    def integrity(records):
        if not records:
            return "unverified", "No bound files"
        pending = {(r.get("path"), r.get("sha256"), r.get("bytes")) for r in records} - verified.keys()
        if any(type(size) is not int or size < 0 for _, _, size in pending):
            return "unverified", "Incomplete file identity"
        if cost["hashed_bytes"] + sum(size for _, _, size in pending) > verify_bytes:
            return "unverified", "Verification byte budget; whole batch left unchecked"
        for record in records:
            key = (record.get("path"), record.get("sha256"), record.get("bytes"))
            if key not in verified:
                try:
                    # Size check prevents a changed large file from bypassing the hash budget.
                    if Path(record["path"]).stat().st_size != record["bytes"]:
                        raise ValueError("Artifact size changed: " + record["path"])
                    cost["hashed_files"] += 1
                    cost["hashed_bytes"] += record["bytes"]
                    verify_record(record)
                    verified[key] = ("current_valid", None)
                except (ValueError, OSError, KeyError, TypeError) as exc:
                    verified[key] = ("unavailable", str(exc))
            status, reason = verified[key]
            if status != "current_valid":
                return status, reason
        return "current_valid", None

    frozen = state.get("frozen_physics")

    def bindings(candidate):
        if digest(candidate.get("artifacts", [])) != candidate.get("artifact_digest"):
            return "unavailable", "Candidate artifact digest mismatch"
        if candidate.get("mode") in {"mano_replay", "manipulation", "interaction_transfer"}:
            if candidate.get("physics_candidate_id") is not None:
                from .physics_gate import candidate_physics
                from .transfer_gate import joint_robot
                if frozen or not joint_robot(task.get("pipeline", {})) or candidate.get("task_revision") != revision:
                    return "historical_only", "Exploratory physics is no longer the active research scope"
                try:
                    definition = candidate_physics(state, candidate["physics_candidate_id"], verify_files=False,
                                                   read_definition=load)
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    return "unavailable", str(exc)
                if (candidate.get("physics_version") != definition["version"] or
                        candidate.get("discretization_digest") != definition["discretization_digest"] or
                        any(candidate.get("prerequisites", {}).get(k) != v
                            for k, v in definition["observation_receipts"].items())):
                    return "historical_only", "Exploratory physics or observation identity differs"
                status, reason = integrity(definition["files"])
                return (integrity(candidate.get("artifacts", [])) if status == "current_valid" else (status, reason))
            if (not frozen or frozen.get("task_revision") != revision or
                    candidate.get("physics_version") != frozen.get("version") or
                    not frozen.get("discretization_digest") or
                    candidate.get("discretization_digest") != frozen["discretization_digest"]):
                return "historical_only", "Frozen physics/mesh binding is not current"
            status, reason = integrity(frozen["files"])
            if status != "current_valid":
                return status, reason
        return integrity(candidate.get("artifacts", []))

    def ref(section, identity):
        # JSON Pointer escaping, for identifiers containing '/' or '~'.
        return str(ws.path) + "#/" + section + "/" + identity.replace("~", "~0").replace("/", "~1")

    def files(records):
        return [{k: r.get(k) for k in ("path", "role", "sha256", "bytes")} for r in records[:limit]]

    for cid in ids:
        c = candidates[cid]
        status, reason = (bindings(c) if c["task_revision"] == revision else
                          ("historical_only", "Candidate registered in an older revision"))
        result["candidates"].append({"id": cid, "parent": c.get("parent"), "mode": c["mode"],
            "question": c["question"], "task_revision": c["task_revision"], "validity": status,
            "reason": reason, "identity": c["identity"], "artifact_digest": c["artifact_digest"],
            "artifacts": files(c["artifacts"]), "ref": ref("candidates", cid)})
    report_status = {}
    for r in reports:
        c = candidates[r["candidate_id"]]
        if (r.get("artifact_digest") != c.get("artifact_digest") or
                r["claim"].get("mode") != c["mode"] or
                r["claim"].get("object_id") != task["object_id"]):
            status, reason = "unavailable", "Report scope or artifact identity mismatch"
        elif r["task_revision"] != revision:
            status, reason = "historical_only", "Report is not for the current task revision"
        elif c["mode"] == "physics_fit" and c["task_revision"] != revision:
            status, reason = "historical_only", "Fit candidate is not current"
        else:
            status, reason = bindings(c)
            if status == "current_valid":
                status, reason = integrity(r["evidence"])
        report_status[r["id"]] = status
        result["reports"].append({k: r[k] for k in
            ("id", "candidate_id", "task_revision", "claim", "status", "checked", "unknown")})
        result["reports"][-1].update(validity=status, reason=reason, evidence=files(r["evidence"]),
                                     ref=ref("reports", r["id"]))
        if r["id"] in relations:
            result["reports"][-1].update(relation=relations[r["id"]],
                                          candidate_ref=ref("candidates", r["candidate_id"]),
                                          physical_comparability="unknown")
    windows = [r["claim"].get("time_window_s") for r in reports if r["claim"].get("time_window_s")]
    event_ids = {eid for cid in ids for eid in candidates[cid].get("event_ids", [])}
    # Pure logs have explicit candidate event_ids; equal timestamps from another
    # attempt must not create an implicit association.
    events = [e for e in state.get("events", []) if e["id"] in event_ids or
              (e.get("log_version") != "pure_physical_event/v1" and
               any(e["time_window_s"][0] <= w[1] and w[0] <= e["time_window_s"][1] for w in windows))]
    result["omitted"]["events"] = max(0, len(events) - limit)
    for e in events[:limit]:
        if e.get("log_version") == "pure_physical_event/v1":
            position = next(i for i, item in enumerate(state["events"]) if item["id"] == e["id"])
            item = {k: e[k] for k in ("id", "object_id", "run_id", "log_version", "time_window_s",
                                      "relative_time_window_s", "participants", "task_revision")}
            item.update(summary_only=True, ref=str(ws.path) + "#/events/" + str(position),
                        channel_names=list(e["physics"]["channels"]),
                        sample_indices_inclusive=e["physics"]["sample_indices_inclusive"],
                        epistemic=e["provenance"]["epistemic"])
        else:
            item = e
        result["events"].append({**item, "validity": "historical_only" if e["task_revision"] != revision
                                 else "unverified", "match_basis": "explicit_id" if e["id"] in event_ids
                                 else "time_overlap_only", "data_role": state.get("data_roles", {}).get(e["id"], "unknown")})
    adoptions = [a for a in reversed(state["adoptions"]) if a["candidate_id"] in ids]
    result["omitted"]["adoptions"] = max(0, len(adoptions) - limit)
    for a in adoptions[:limit]:
        status = "historical_only" if a["task_revision"] != revision else "unverified"
        if a["task_revision"] == revision and a["reports"] and all(
                report_status.get(rid) == "current_valid" and state["reports"][rid]["status"] == "PASS"
                and state["reports"][rid]["candidate_id"] == a["candidate_id"]
                for rid in a["reports"]) and a["claims"] == [state["reports"][rid]["claim"] for rid in a["reports"]]:
            status = "current_valid"
        result["adoptions"].append({**a, "validity": status, "note": "Scoped historical receipt; full gate not rerun"})
    if purpose in {"resume", "plan", "verify"}:
        policy = state.get("physics_policy")
        if policy:
            result["physics_policy"] = {k: policy.get(k) for k in ("sha256", "task_revision", "metrics", "rationale")}
            result["physics_policy"].update(currently_enforced=True, ref=str(ws.path) + "#/physics_policy")
        if frozen:
            status, reason = (integrity(frozen["files"]) if frozen["task_revision"] == revision else
                              ("historical_only", "Frozen version is from an older revision"))
            result["physics"] = {k: frozen.get(k) for k in
                ("version", "task_revision", "discretization_digest", "candidate_id", "limitations")}
            result["physics"].update(validity=status, reason=reason, ref=str(ws.path) + "#/frozen_physics")
    run_specs = {}
    run_ids = list(ids)
    if purpose == "plan" and experiment:
        # Compare other attempts only when their recorded model/input identities
        # are explicitly shared. Do not search directories or match prose.
        identity = experiment.get("identity", {})
        others = [cid for cid, c in candidates.items() if cid not in ids and c.get("run_directory")
                  and all(identity.get(k) and c["identity"].get(k) == identity[k] for k in ("model", "inputs"))]
        others.sort(key=lambda cid: (candidates[cid].get("created_at", ""), cid), reverse=True)
        run_ids += others[:limit]
        result["omitted"]["comparison_runs"] = max(0, len(others) - limit)
    for cid in run_ids:
        c = candidates[cid]
        if not c.get("run_directory"):
            continue
        root = Path(c["run_directory"]).resolve()
        if ws.root.parent not in root.parents:
            result["runs"].append({"candidate_id": cid, "validity": "unavailable", "reason": "Run outside this task"})
            continue
        try:
            receipt, spec = load(root / "run.json"), load(root / "spec.json")
            # spec.files may only contain paths; the runner receipt binds their
            # actual bytes. A mismatched receipt is not a comparable experiment.
            if (c.get("identity") == receipt.get("identity") == spec.get("identity") and receipt.get("argv") == spec.get("argv")
                    and receipt.get("cwd") == str(Path(spec.get("cwd", ".")).resolve())):
                recorded = _recorded_inputs(spec, receipt, root)
                if recorded is not None and purpose == "plan" and _complete_identity(spec):
                    if integrity(receipt.get("files", []))[0] != "current_valid":
                        recorded = dict(recorded, files=[])
                if recorded is not None:
                    run_specs[cid] = recorded
            item = {k: receipt.get(k, "unknown") for k in
                    ("status", "elapsed_s", "returncode", "progress", "progress_error", "errors")}
            item.update(candidate_id=cid, ref=str(root / "run.json"), validity="unverified",
                        note="Run metadata, not a PASS claim", output_bytes=sum(r["bytes"] for r in receipt.get("outputs", [])))
            if receipt.get("diagnostics") and purpose in {"diagnose", "resume"}:
                item["diagnostics"] = receipt["diagnostics"][:1]
            if receipt["status"] == "running":
                from .runner import same_process, contained
                item.update(live_supervisor=same_process(receipt.get("supervisor")),
                            live_child=same_process(receipt.get("child")))
                if spec.get("progress_file"):
                    try:
                        item["progress"] = load(contained(root, spec["progress_file"]))
                    except (ValueError, OSError) as exc:
                        item["progress_error"] = str(exc)
            result["runs"].append(item)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            result["runs"].append({"candidate_id": cid, "validity": "unavailable", "reason": str(exc)})
    plan = ((candidates.get(selected, {}).get("mano_plan") or run_specs.get(selected, {}).get("mano_plan"))
            if selected else None)
    if plan:
        status, reason = integrity([plan])
        result["mano_plan"] = {"validity": status, "reason": reason, "ref": plan.get("path"),
            "note": "Full MANO/target/physics gate must still run"}
        if status == "current_valid":
            definition = load(plan["path"])
            result["mano_plan"].update({k: definition.get(k) for k in
                ("metrics", "task_checks", "task_success_definition", "source_window_s")})
            result["mano_plan"]["validity"] = "unverified"  # Definition integrity alone does not validate bindings.
    if purpose == "diagnose":
        registry = load(CONFIG / "cases.json")
        capabilities = load(CONFIG / "capabilities.json")["capabilities"]
        from .queries import resolve_query
        # A quoted symptom phrase is common in actual Agent calls. Keyword
        # overlap ranks hints; it does not establish applicability or causality.
        def keywords(text):
            return set(re.findall(r"\w+(?:-\w+)*", text.casefold()))

        search = sorted({word for term in terms for word in keywords(term)})
        if not search:
            result["case_note"] = "No explicit symptom terms: no automatic causal classification. Use --terms."
        def matching_terms(case):
            text = " ".join([case["id"].replace("_", " "), *case["tags"], case["symptom"],
                             *case["hypotheses"], case["applicability"], case["counterexample"]]).lower()
            vocabulary = keywords(text)
            return [term for term in search if term in vocabulary]

        ranked = [(matching_terms(c), c) for c in registry["cases"]]
        ranked = sorted((pair for pair in ranked if pair[0]), key=lambda pair: len(pair[0]), reverse=True)
        matches = [case for _, case in ranked]
        result["omitted"]["cases"] = max(0, len(matches) - limit)
        runtime_path = ws.root.parent / "runtime.json"
        backend = load(runtime_path).get("backend") if runtime_path.exists() else None
        for case in matches[:limit]:
            result["cases"].append({**case, "validity": "unverified", "applicability_status": "unknown",
                "matched_terms": matching_terms(case),
                "note": "Keyword-related hypothesis only: check applicability and counterexample against evidence first",
                "queries": [resolve_query(q, backend=backend, capabilities=capabilities) for q in case["queries"]],
                "ref": str(CONFIG / "cases.json") + "#" + case["id"]})
    if purpose == "plan":
        if experiment:
            # Proposed specs commonly list paths, while run receipts contain
            # hashes. Bind only the selected proposed inputs within the budget.
            from .io import file_record
            manifest = []
            gate = None
            records = experiment.get("files", []) if _complete_identity(experiment) else []
            try:
                if records:
                    from .physics_gate import authorize
                    if (experiment.get("phase") != "infrastructure" and
                            Path(experiment.get("workspace", "")).resolve() != ws.root):
                        raise ValueError("Proposed physics experiment belongs to a different workspace")
                    gate = authorize(experiment, verify_files=False)
                    records = records + _gate_files(gate)
            except (OSError, ValueError, KeyError, TypeError):
                records = []
            cached = {(p, size): sha for (p, sha, size), (status, _) in verified.items()
                      if status == "current_valid"}
            for record in records:
                try:
                    path = Path(record["path"]).resolve(strict=True)
                    size = path.stat().st_size
                    if "sha256" in record and "bytes" in record:
                        status, _ = integrity([record])
                        if status != "current_valid":
                            manifest = []
                            break
                        manifest.append(record)
                    elif "sha256" in record or "bytes" in record:
                        manifest = []  # Partial declared identity is not a raw path.
                        break
                    elif (str(path), size) in cached:
                        manifest.append(dict(path=str(path), bytes=size, sha256=cached[(str(path), size)],
                                             role=record.get("role", "input")))
                    else:
                        if cost["hashed_bytes"] + size > verify_bytes:
                            manifest = []
                            break
                        cost["hashed_files"] += 1
                        cost["hashed_bytes"] += size
                        bound = file_record(path, record.get("role", "input"))
                        manifest.append(bound)
                        cached[(bound["path"], bound["bytes"])] = bound["sha256"]
                        verified[(bound["path"], bound["sha256"], bound["bytes"])] = ("current_valid", None)
                except (OSError, ValueError, KeyError, TypeError):
                    manifest = []
                    break
            experiment = dict(experiment, files=manifest, physical_gate=gate)
        target = experiment or (run_specs.get(selected) if selected else None)
        for cid in run_ids:
            c = candidates[cid]
            other = run_specs.get(cid)
            comparison = compare_experiments(target, other)
            if comparison["kind"] == "Unknown" and any(r["candidate_id"] == cid and r["status"] == "FAIL"
                                                       for r in state["reports"].values()):
                comparison.update(kind="Related Failure", reason="Related candidate failure; physical comparability unknown")
            result["comparisons"].append({"candidate_id": cid, **comparison})
        result["planning_note"] = "No experiment is blocked. Replication, controls and revised validation remain legitimate. "
        result["planning_note"] += "Only explicitly linked run specs are compared; unlinked history is unknown."
    if purpose == "verify":
        passed = [r["claim"] for r in result["reports"] if r["candidate_id"] == selected and
                  r["status"] == "PASS" and r["validity"] == "current_valid"]
        result["uncovered_claims"] = [c for c in task["deliverable_claims"] if c not in passed]
        result["formal_gate"] = "Not evaluated by context; adopt/freeze/runner retain complete checks"
    # Key includes newly added selected reports and their integrity, not revision alone.
    result["evidence_key"] = digest({k: v for k, v in result.items() if k != "cost"})
    if len(json.dumps(result, ensure_ascii=False, indent=2).encode("utf-8")) + 1 > max_bytes:
        # Retain a bounded excerpt and original pointer rather than hiding the
        # selected outcome. A partial PASS is never returned as full coverage.
        for report in result["reports"]:
            for field in ("checked", "unknown"):
                values = report[field]
                if not isinstance(values, list):
                    continue
                excerpt, remaining = [], 1024
                for value in values[:5]:
                    if isinstance(value, str):
                        width = min(512, remaining)
                        if width <= 0:
                            break
                        excerpt.append(value[:width] + ("… [excerpt]" if len(value) > width else ""))
                        remaining -= min(len(value), width)
                    else:
                        excerpt.append(value)
                if excerpt != values:
                    report[field] = excerpt
                    report["summary_only"] = True
                    report.setdefault("omitted_detail", {})[field] = "Read report ref for full original list/text"
        if purpose == "verify":
            passed = [r["claim"] for r in result["reports"] if r["candidate_id"] == selected and
                      r["status"] == "PASS" and r["validity"] == "current_valid" and not r.get("summary_only")]
            result["uncovered_claims"] = [c for c in task["deliverable_claims"] if c not in passed]
    while len(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False).encode("utf-8")) + 1 > max_bytes:
        nonempty = [k for k in ("cases", "comparisons", "events", "runs", "adoptions", "reports", "candidates", "decisions") if result[k]]
        if nonempty:
            # Discard secondary context before the selected failure/verification.
            secondary = [k for k in ("decisions", "events", "adoptions", "runs") if result[k]]
            extra = [k for k in ("cases", "candidates", "reports", "comparisons") if len(result[k]) > 1]
            last = [k for k in ("comparisons", "candidates", "cases", "reports") if result[k]]
            # Keep observed events ahead of additional diagnostic hypotheses.
            key = "cases" if len(result["cases"]) > 1 else (secondary or extra or last or nonempty)[0]
            result[key].pop()
            result["omitted"][key] = result["omitted"].get(key, 0) + 1
            if key == "reports" and purpose == "verify" and isinstance(result.get("uncovered_claims"), list):
                remaining = [r["claim"] for r in result["reports"] if r["candidate_id"] == selected and
                             r["status"] == "PASS" and r["validity"] == "current_valid" and not r.get("summary_only")]
                result["uncovered_claims"] = [c for c in task["deliverable_claims"] if c not in remaining]
        else:
            # An oversized task/metric definition stays available by reference.
            for key in ("task", "physics_policy", "mano_plan", "physics", "uncovered_claims"):
                if key in result and not isinstance(result[key], str):
                    result[key] = "Omitted for byte limit; read state_ref or selected original file"
                    break
            else:
                raise ValueError("Context byte limit too small for retrieval metadata")
    return result


def compare_experiments(left, right):
    """Only complete, explicitly declared identities can establish equivalence.

    Actual file verification and scientific reuse are separate trust boundaries.
    """
    required = IDENTITY_FIELDS
    if not left or not right:
        return {"kind": "Unknown", "reason": "No linked experiment specification"}
    a, b = left.get("identity", {}), right.get("identity", {})
    missing = sorted(required - a.keys() | required - b.keys())
    if missing or any(a.get(k) in (None, "", "unknown", "unavailable") or
                      b.get(k) in (None, "", "unknown", "unavailable") for k in required):
        return {"kind": "Unknown", "reason": "Incomplete physical input identity", "missing": missing}
    # Unknown execution fields may change physics too. Compare them rather than
    # assuming an allowlist captured every actor/controller/solver declaration.
    operational = {"question", "expected_outputs", "progress_file", "min_progress_step",
                   "wall_timeout_s", "stall_timeout_s", "workspace", "task_revision", "files"}
    keys = (left.keys() | right.keys()) - operational
    differences = [key for key in keys if left.get(key) != right.get(key)]
    files_a = sorted({(r.get("path"), r.get("role", "input"), r.get("sha256"), r.get("bytes"))
                      for r in left.get("files", [])}, key=str)
    files_b = sorted({(r.get("path"), r.get("role", "input"), r.get("sha256"), r.get("bytes"))
                      for r in right.get("files", [])}, key=str)
    if not files_a or not files_b or any(path is None or sha is None or size is None
                                        for path, _, sha, size in files_a + files_b):
        return {"kind": "Unknown", "reason": "Experiment files lack recorded content identities"}
    if files_a != files_b:
        differences.append("files")
    # Every identity field (including solver/environment when recorded) must match.
    shared = [k for k in a.keys() & b.keys() if a[k] == b[k]]
    return {"kind": "Identical Experiment" if not differences else "Comparable Experiment" if
            {"model", "inputs", "initial_state"} <= set(shared) else "Unknown",
            "shared_identity_fields": sorted(shared), "different_fields": differences,
            "identity_differences": {k: {"proposed": a.get(k, "unknown"), "previous": b.get(k, "unknown")}
                                     for k in a.keys() | b.keys() if a.get(k) != b.get(k)},
            "reuse": "Not authorized: verify current files, environment and formal gates first",
            "intervention": "unknown unless explicitly recorded; differences do not prove causality"}
