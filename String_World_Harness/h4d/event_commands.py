"""Offline Event selection I/O. No model calls, simulation or task adoption."""
from pathlib import Path

from .event_log import (materialize_events, prepare_model_input, validate_observation,
                        validate_proposal)
from .io import atomic_json, digest, encoded, file_record, lock, read_json, verify_record
from .workspace import Workspace


def prepare_input(observation_path, directory):
    packet = read_json(observation_path)
    validate_observation(packet, verify_sources=False)
    for source in packet["provenance"]["sources"]:
        source["path"] = str(Path(source["path"]).resolve())
    checked = validate_observation(packet)
    view = prepare_model_input(packet)
    root = Path(directory).resolve()
    root.mkdir(parents=True, exist_ok=False)
    atomic_json(root / "observation.json", packet)
    atomic_json(root / "model_input.json", view)
    manifest = {"object_id": packet["object_id"], "run_id": packet["run_id"],
                "observation_sha256": digest(packet), "validation": checked,
                "files": [file_record(root / "observation.json", "observation"),
                          file_record(root / "model_input.json", "model_input")],
                "status": "awaiting_proposal"}
    atomic_json(root / "input_manifest.json", manifest)
    return {"status": "awaiting_proposal", "directory": str(root),
            "model_input": str(root / "model_input.json"),
            "observation_sha256": digest(packet)}


def _save_immutable(path, value):
    if path.exists():
        if encoded(read_json(path)) != encoded(value):
            raise ValueError("Existing selection/output conflicts: " + str(path))
    else:
        atomic_json(path, value)


def log_proposal(directory, proposal_path, workspace=None, task_revision=None):
    if (workspace is None) != (task_revision is None):
        raise ValueError("Supply workspace and task_revision together")
    root = Path(directory).resolve()
    manifest = read_json(root / "input_manifest.json")
    for record in manifest["files"]:
        verify_record(record)
    packet = read_json(root / "observation.json")
    if digest(packet) != manifest["observation_sha256"]:
        raise ValueError("Prepared observation identity changed")
    proposal = read_json(proposal_path)
    checked = validate_proposal(packet, proposal)
    events = materialize_events(packet, proposal)
    ws = Workspace(workspace) if workspace is not None else None
    if ws is not None:
        current = ws.read()
        if current["revision"] != task_revision or current["task"]["object_id"] != packet["object_id"]:
            raise ValueError("Workspace object/revision does not match Event extraction")
    with lock(root / ".event-log.lock"):
        previous = read_json(root / "receipt.json") if (root / "receipt.json").exists() else None
        if previous and previous.get("workspace") is not None and (
                str(ws.root) if ws else None, task_revision) != (
                    previous["workspace"], previous["task_revision"]):
            raise ValueError("Extraction already registered in another workspace/revision")
        _save_immutable(root / "selection.json", proposal)
        records = []
        for event in events:
            path = root / "events" / (event["id"] + ".json")
            _save_immutable(path, event)
            records.append(file_record(path, "pure_physical_event"))
        registration = ws.register_events(events, task_revision, allow_existing=True) if ws else None
        receipt = {"status": "reviewed_no_events" if not events else
                   "registered" if ws else "materialized",
                   "object_id": packet["object_id"], "run_id": packet["run_id"],
                   "observation_sha256": digest(packet), "proposal_sha256": digest(proposal),
                   "event_ids": [e["id"] for e in events], "event_count": len(events),
                   "selection": file_record(root / "selection.json", "proposal"),
                   "validation": checked, "events": records,
                   "workspace": str(ws.root) if ws else None, "task_revision": task_revision,
                   "registration": registration,
                   "limits": "References and file identity checked; selection meaning requires review. "
                             "No simulation, Schema induction or success adoption occurred."}
        atomic_json(root / "receipt.json", receipt)
        from .experience_report import write_experience_report
        write_experience_report(root)
        return receipt
