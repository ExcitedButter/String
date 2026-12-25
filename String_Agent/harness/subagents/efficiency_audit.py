#!/usr/bin/env python3
"""Independent read-only reviewer, invoked by the task watcher.

Only this wrapper writes audit files in task/runtime/<kind>_audit. The
ephemeral Codex worker can inspect current task code/logs using reading tools;
the initial snapshot is a starting pointer, never its only permitted evidence.
It has no Goal and is not a native collaboration child.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import selectors
import signal
import subprocess
import tempfile
import time


ROOT = Path(__file__).resolve().parents[2]
CADENCE_S = 1800
TIMEOUT_S = 1200
REVIEW_MODEL = "gpt-6.1-sol"
REVIEW_REASONING_EFFORT = "xhigh"
REVIEW_SERVICE_TIER = "ultrafast"
REVIEW_ROLES = {"efficiency": "efficiency_auditor", "physical": "physical_auditor"}
# These limits keep launcher context small; they do not limit reviewer reads.
MAX_INITIAL_READ_BYTES = 256 * 1024
MAX_INITIAL_FILE_BYTES = 128 * 1024
MAX_INITIAL_SNAPSHOT_BYTES = 16 * 1024
MAX_INITIAL_STUDIES = 8
MAX_STATE_BYTES = 128 * 1024
# Protect the wrapper from a runaway process log, not the Agent's context/read budget.
MAX_WORKER_STREAM_BYTES = 64 * 1024 * 1024
RUN_KEYS = (
    "status", "returncode", "exit_code", "phase", "step", "steps", "steps_completed",
    "integration_steps", "new_steps_completed", "new_dynamics_steps", "wall_s", "elapsed_s",
    "loop_wall_s", "actual_dynamics_wall_s", "compute_wall_s", "dynamics_wall_s",
    "started_at", "finished_at", "updated_at", "backend", "model", "task_revision",
    "candidate_id", "dt_s", "time_s", "native_time_s", "cost_estimate_s", "wall_budget_s",
    "output", "run_directory", "errors", "failure", "question", "scope", "limitations",
)


def encoded(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode()


def clipped(value, depth=0):
    """Bound nested free-form fields without inventing unknown measurements."""
    if depth > 3:
        return "[truncated]"
    if isinstance(value, str):
        return value[:700]
    if isinstance(value, dict):
        return {str(k)[:100]: clipped(v, depth + 1) for k, v in list(value.items())[:14]}
    if isinstance(value, list):
        return [clipped(v, depth + 1) for v in value[:8]]
    return value if value is None or isinstance(value, (bool, int, float)) else "unknown"


class Reader:
    """Lightweight initial context collector; the reviewer reads independently."""
    def __init__(self, task, explicit_paths=()):
        self.task = task.resolve()
        self.explicit_paths = {Path(p).resolve() for p in explicit_paths}
        self.bytes_read = 0
        self.records = []

    def allowed(self, path):
        try:
            path = Path(path).resolve()
        except (TypeError, ValueError, OSError):
            return False
        return path.is_relative_to(self.task) or any(
            path == ref or (ref.is_dir() and path.is_relative_to(ref))
            for ref in self.explicit_paths
        ) or path.is_relative_to(ROOT)

    def add_references(self, value):
        for path in paths(value):
            resolved = path.resolve()
            # External output directories must still identify this task. An
            # explicit launcher/source file may live outside its outputs.
            scratch = any(path.is_relative_to(Path(root)) or resolved.is_relative_to(Path(root).resolve())
                          for root in ("/scratch", "/data", "/gpfs/accounts"))
            if self.task.name in resolved.parts and (scratch or resolved.suffix in (".py", ".sh")):
                self.explicit_paths.add(resolved)

    def read(self, path, tail=False, cap=None):
        path = Path(path)
        row = {"path": str(path), "status": "unavailable"}
        self.records.append(row)
        if not self.allowed(path):
            row["reason"] = "outside_current_task_scope"
            return None
        try:
            stat = path.stat()
            row.update(size_bytes=stat.st_size, mtime_epoch=stat.st_mtime)
            limit = min(cap or MAX_INITIAL_FILE_BYTES, MAX_INITIAL_FILE_BYTES,
                        MAX_INITIAL_READ_BYTES - self.bytes_read)
            if not path.is_file() or limit <= 0 or (stat.st_size > limit and not tail):
                row["reason"] = "bounded_read_limit"
                return None
            with path.open("rb") as stream:
                if tail:
                    stream.seek(max(0, stat.st_size - limit))
                data = stream.read(limit)
            self.bytes_read += len(data)
            row.update(status="observed_unverified", bytes_read=len(data),
                       read_sha256=hashlib.sha256(data).hexdigest(),
                       coverage="bounded_tail" if tail else "complete_file")
            return data.decode("utf-8", errors="replace")
        except OSError as error:
            row["reason"] = type(error).__name__
            return None

    def json(self, path):
        text = self.read(path)
        if text is None:
            return {}
        try:
            value = json.loads(text)
            if not isinstance(value, dict):
                raise ValueError("object required")
            return value
        except (ValueError, RecursionError):
            self.records[-1].update(status="unavailable", reason="invalid_json")
            return {}


def paths(value):
    """References only; never recursively list the task/history filesystem."""
    if isinstance(value, str) and value.startswith("/"):
        yield Path(value)
    elif isinstance(value, dict):
        for item in value.values():
            yield from paths(item)
    elif isinstance(value, list):
        for item in value:
            yield from paths(item)


def hot_lines(text, kind="efficiency"):
    lines = text.splitlines()
    pattern = re.compile(
        r"contact|force|actuator|ctrl|friction|reference|draw_step|feedback"
        if kind == "physical" else
        r"atomic_json|json\.dump|write_text|fsync|records\.append|telemetry|mj_forward|verify_record|for .*range\("
    )
    chosen = set()
    # Prioritize writes inside loops over one-time identity assertions. Source
    # excerpts remain line-numbered so the Main can inspect omitted context.
    matches = [i for i, line in enumerate(lines) if pattern.search(line)]
    matches.sort(key=lambda i: (not bool(re.search(r"telemetry|records\.append|json\.dump|fsync", lines[i])),
                                not bool(re.search(r"atomic_json", lines[i])), i))
    for index in matches:
        proposed = chosen | set(range(max(0, index - 2), min(len(lines), index + 3)))
        if sum(len(lines[i][:300].encode()) + 12 for i in proposed) <= 4000:
            chosen = proposed
    result = []
    size = 0
    for index in sorted(chosen):
        row = f"{index + 1}: {lines[index][:300]}"
        if size + len(row.encode()) > 4200:
            break
        result.append(row)
        size += len(row.encode()) + 1
    return result


def snapshot(task, now, goal_status=None, goal_id=None, kind="efficiency"):
    reader = Reader(task)
    active = reader.json(task / "runtime/active_main.json")
    reader.add_references(active)
    receipt_path = active.get("process_receipt")
    receipt = reader.json(receipt_path) if receipt_path and reader.allowed(receipt_path) else {}
    checkpoint = reader.json(task / "runtime/research_resume_checkpoint.json")
    reader.add_references(checkpoint)
    reader.add_references(receipt)
    for name in ("task.json", "inputs.json", "runtime.json"):
        if (task / name).is_file():
            data = reader.json(task / name)
            reader.add_references(data)
            if kind == "physical" and name == "inputs.json":
                # Admit explicitly registered raw files, never their parent tree
                # or arbitrary paths from logs/checkpoints in another task.
                datasets = data.get("datasets", [])
                for dataset in datasets if isinstance(datasets, list) else ():
                    if isinstance(dataset, dict):
                        for field in ("videos", "metadata", "native_timestamps", "edit_manifest"):
                            reader.explicit_paths.update(p.resolve() for p in paths(dataset.get(field)))
    identity = {
        "task_directory": str(task), "thread_id": receipt.get("thread_id", "unknown"),
        "goal_id": goal_id or receipt.get("goal_id", "unknown"),
        "goal_status": goal_status or receipt.get("goal_status", "unknown"),
        "goal_observed_at_epoch": now,
        "model": receipt.get("model", "unknown"),
        "reasoning_effort": receipt.get("reasoning_effort", "unknown"),
        "service_tier": receipt.get("service_tier", "unknown"),
        "task_revision": checkpoint.get("task_revision", "unknown"),
    }
    main = {k: clipped(receipt[k]) for k in (
        "status", "started_at", "last_turn_finished_at", "current_turn", "completed_turns",
        "last_tool_calls", "last_cli_exit", "batch_wait_started_at", "waiting_batch",
        "pid", "supervisor_pid", "host", "task_complete",
    ) if k in receipt}
    cp = {k: clipped(checkpoint[k]) for k in (
        "stage", "active_work", "active_jobs", "active_runs", "next_action", "next_step",
        "last_goal_turn_classification", "latest_execution_decision", "execution_optimization",
        "resource_wait", "full_goal_complete", "overall_complete",
    ) if k in checkpoint}
    if kind == "physical":
        cp.update({k: clipped(checkpoint[k]) for k in (
            "reference", "interaction_constraints", "task_checks",
        ) if k in checkpoint})
    study_paths = []
    active_paths = set()
    for key in ("active_work", "active_jobs", "active_runs"):
        active_paths.update(str(p if not p.suffix else p.parent) for p in paths(checkpoint.get(key)))
    for key in (
        "active_work", "active_jobs", "active_runs", "latest_completed_run", "latest_completed_native",
        "latest_completed_work", "latest_execution", "latest_review", "latest_plan",
        "recent_completed_diagnostic_reviews", "completed_diagnostics_this_turn",
    ):
        for ref in paths(checkpoint.get(key)):
            if not reader.allowed(ref):
                continue
            directory = ref.parent if ref.suffix else ref
            if str(directory) not in active_paths:
                known = [directory / name for name in ("run.json", "progress.json", "summary.json", "result.json", "review.json", "plan.json")]
                if not any(p.is_file() and p.stat().st_mtime >= now - CADENCE_S for p in known):
                    continue
            if directory not in study_paths:
                study_paths.append(directory)
        if len(study_paths) >= MAX_INITIAL_STUDIES:
            break
    studies = []
    snippets = []
    for study in study_paths[:MAX_INITIAL_STUDIES]:
        rows = {}
        for name in ("run.json", "progress.json", "summary.json", "result.json", "review.json", "plan.json"):
            source = study / name
            if not source.is_file():
                continue
            # Old completed studies are not read; running/explicit active paths
            # remain relevant when their last heartbeat predates the window.
            is_active = str(study) in active_paths
            if not is_active and source.stat().st_mtime < now - CADENCE_S:
                continue
            data = reader.json(source)
            keys = RUN_KEYS + (("metrics", "checks", "reference", "reference_window_s",
                               "control_changes", "next_decision", "hypotheses", "finding")
                              if kind == "physical" else ())
            rows[name] = {k: clipped(data[k]) for k in keys if k in data}
        if rows:
            studies.append({"path": str(study), "observations": rows})
        if len(snippets) < 2:
            for name in ("full_grasp.py", "launch.py", "run.py", "main.py"):
                source = study / name
                if source.is_file():
                    content = reader.read(source, cap=32 * 1024)
                    if content:
                        snippets.append({"path": str(source), "lines": hot_lines(content, kind)})
                    break
    log = {"status": "unavailable", "scope": "bounded_tail_only_not_full_window"}
    stream_path = active.get("stream")
    if stream_path:
        text = reader.read(stream_path, tail=True, cap=8192)
        if text is not None:
            types = Counter()
            messages = []
            for line in text.splitlines():
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(event, dict):
                    continue
                types[str(event.get("type", "unknown"))] += 1
                item = event.get("item", {})
                if isinstance(item, dict) and item.get("type") == "agent_message":
                    messages.append(str(item.get("text", ""))[:600])
            log.update(status="observed_unverified", event_counts_in_tail=dict(types), messages=messages[-2:])
    result = {
        "identity": identity, "window": {"start_epoch": now - CADENCE_S, "end_epoch": now},
        "read_scope": {"task_directory": str(task), "shared_code_directory": str(ROOT),
                       "explicit_current_paths": sorted(str(p) for p in reader.explicit_paths)},
        "context_use": "initial_pointers_only; reviewer may read more current-task code/logs independently",
        "main": main, "checkpoint": cp, "studies": studies, "source_snippets": snippets,
        "stream_tail": log, "sources": reader.records,
        "unknown": ["full_window_LLM_time", "CPU_GPU_kernel_time", "disk_wait_time", "causal_speedup"],
        "read_cost": {"bytes_read": reader.bytes_read, "files_read": sum("bytes_read" in r for r in reader.records)},
    }
    if kind == "physical":
        result["audit_kind"] = kind
        result["unknown"] = ["failure_cause", "reference_conformance", "grip_retention",
                             "next_operation_feasibility"]
    # Bound launcher context only; original paths remain available to reviewer tools.
    result["studies"].sort(key=lambda row: not any(
        name in row["observations"] for name in ("progress.json", "run.json", "summary.json")
    ))
    if len(encoded(result)) > MAX_INITIAL_SNAPSHOT_BYTES:
        result["source_snippets"] = result["source_snippets"][:1]
    while len(encoded(result)) > MAX_INITIAL_SNAPSHOT_BYTES and len(result["studies"]) > 1:
        result["studies"].pop()
    while len(encoded(result)) > MAX_INITIAL_SNAPSHOT_BYTES and len(result["sources"]) > 4:
        result["sources"].pop()
    if len(encoded(result)) > MAX_INITIAL_SNAPSHOT_BYTES:
        result["checkpoint"] = {"stage": checkpoint.get("stage", "unknown")}
        result["stream_tail"] = {"status": "omitted_size_limit"}
    if len(encoded(result)) > MAX_INITIAL_SNAPSHOT_BYTES:
        result["source_snippets"] = result["source_snippets"][:1]
    if len(encoded(result)) > MAX_INITIAL_SNAPSHOT_BYTES:
        result["studies"] = []
    return result


def fingerprint(value):
    value = dict(value)
    value.pop("window", None)
    value.pop("read_cost", None)
    value["identity"] = {k: v for k, v in value["identity"].items() if k != "goal_observed_at_epoch"}
    value["sources"] = [{k: v for k, v in r.items() if k not in ("mtime_epoch", "bytes_read")} for r in value["sources"]]
    return hashlib.sha256(encoded(value)).hexdigest()


REPORT_SCHEMA = {
    "type": "object", "additionalProperties": False,
    "properties": {
        "status": {"type": "string", "enum": ["findings", "no_action", "insufficient_evidence"]},
        "scope": {"type": "string"},
        "findings": {"type": "array", "items": {
            "type": "object", "additionalProperties": False,
            "properties": {
                "source": {"type": "array", "minItems": 1, "items": {
                    "type": "object", "additionalProperties": False,
                    "properties": {"path": {"type": "string"}, "quote": {"type": "string"}},
                    "required": ["path", "quote"],
                }},
                **{k: {"type": "string"} for k in ("evidence", "confidence", "recommendation")},
            },
            "required": ["source", "evidence", "confidence", "recommendation"],
        }},
        "unknown": {"type": "array", "items": {"type": "string"}},
    }, "required": ["status", "scope", "findings", "unknown"],
}


def contains_quotes(path, quotes):
    """Validate all citations from a file in one streaming pass, with no read cap."""
    needles = {quote.encode() for quote in quotes}
    width = max(map(len, needles)) - 1
    overlap = b""
    with path.open("rb") as stream:
        while chunk := stream.read(64 * 1024):
            data = overlap + chunk
            needles = {needle for needle in needles if needle not in data}
            if not needles:
                return True
            overlap = data[-width:] if width else b""
    return False


def validate_report(report, snap):
    if not isinstance(report, dict) or set(report) != {"status", "scope", "findings", "unknown"}:
        raise ValueError("report_fields")
    if report["status"] not in ("findings", "no_action", "insufficient_evidence"):
        raise ValueError("report_status")
    task = Path(snap["identity"]["task_directory"])
    if not isinstance(report["scope"], str) or str(task) not in report["scope"]:
        raise ValueError("report_scope")
    if not isinstance(report["findings"], list):
        raise ValueError("findings_type")
    if (report["status"] == "findings") != bool(report["findings"]):
        raise ValueError("report_status_findings_mismatch")
    reader = Reader(task, snap.get("read_scope", {}).get("explicit_current_paths", ()))
    cited_quotes = {}
    for finding in report["findings"]:
        if not isinstance(finding, dict) or set(finding) != {"source", "evidence", "confidence", "recommendation"}:
            raise ValueError("finding_fields")
        if not all(isinstance(finding[k], str) and finding[k].strip()
                   for k in ("evidence", "confidence", "recommendation")):
            raise ValueError("finding_types")
        if finding["confidence"] not in ("confirmed", "suspected"):
            raise ValueError("finding_confidence")
        if not isinstance(finding["source"], list) or not finding["source"]:
            raise ValueError("finding_source")
        for citation in finding["source"]:
            if not isinstance(citation, dict) or set(citation) != {"path", "quote"}:
                raise ValueError("citation_fields")
            if not all(isinstance(v, str) and v.strip() for v in citation.values()):
                raise ValueError("citation_types")
            path = Path(citation["path"])
            if not path.is_absolute() or not reader.allowed(path) or not path.is_file():
                raise ValueError("unsupported_finding_source")
            cited_quotes.setdefault(path.resolve(), set()).add(citation["quote"])
    for path, quotes in cited_quotes.items():
        if not contains_quotes(path, quotes):
            raise ValueError("finding_quote_not_observed")
    if not isinstance(report["unknown"], list) or not all(isinstance(v, str) and v.strip() for v in report["unknown"]):
        raise ValueError("unknown_fields")
    return report


def worker_command(codex, snap, temp):
    ident = snap["identity"]
    command = [codex, "--no-daemon", "exec", "--ephemeral", "--ignore-user-config", "--ignore-rules",
               "--skip-git-repo-check", "--dangerously-bypass-approvals-and-sandbox",
               "--cd", ident["task_directory"],
               "--model", REVIEW_MODEL, "-c", "model_reasoning_effort=" + json.dumps(REVIEW_REASONING_EFFORT),
               "-c", "service_tier=" + json.dumps(REVIEW_SERVICE_TIER),
               "--json", "--output-schema", str(temp / "schema.json"),
               "--output-last-message", str(temp / "report.json"),
               "-c", 'approval_policy="never"', "-c", 'web_search="disabled"',
               "-c", "mcp_servers={}", "-c", 'instructions=""',
               "-c", "project_doc_max_bytes=0",
               "-c", "sqlite_home=" + json.dumps(str(temp / "sqlite")),
               "-c", "log_dir=" + json.dumps(str(temp / "logs"))]
    for feature in ("shell_tool", "unified_exec", "code_mode_host"):
        command += ["--enable", feature]
    for feature in ("multi_agent", "multi_agent_v2", "goals", "plugins", "apps"):
        command += ["--disable", feature]
    return command + ["-"]


def worker_failure(buffers, code):
    """Keep bounded error evidence; never persist full prompts or credentials."""
    messages = []
    for line in buffers["stdout"].decode(errors="replace").splitlines():
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if isinstance(event, dict) and event.get("type") in ("error", "turn.failed"):
            detail = event.get("message", event.get("error", ""))
            if isinstance(detail, dict):
                detail = detail.get("message", "")
            if isinstance(detail, str):
                messages.append(detail[:500])
    if not messages:
        messages = [buffers["stderr"].decode(errors="replace")[-500:]]
    detail = " | ".join(messages[-2:])
    detail = re.sub(r"(?i)(bearer\s+|sk-)[A-Za-z0-9._-]+", "[redacted]", detail)
    return "audit_worker_exit_" + str(code) + ": " + detail[:500]


def run_worker(codex, snap, timeout_s=TIMEOUT_S):
    try:
        import tomllib
    except ImportError:
        try:
            import tomli as tomllib
        except ImportError as error:
            raise ValueError("audit_requires_python311_or_tomli") from error
    role_name = REVIEW_ROLES[snap.get("audit_kind", "efficiency")]
    role = tomllib.loads((ROOT / ".codex/agents" / (role_name + ".toml")).read_text())
    # Temporary directory is within audit runtime, never HOME or task root;
    # removed after this invocation. Read-only research scope is a role contract,
    # not an OS sandbox guarantee on this Slurm installation.
    with tempfile.TemporaryDirectory(prefix="worker-", dir=snap["audit_runtime"]) as directory:
        temp = Path(directory)
        (temp / "schema.json").write_bytes(encoded(REPORT_SCHEMA))
        agent_snapshot = {k: v for k, v in snap.items() if k != "audit_runtime"}
        prompt = role["developer_instructions"] + (
            "\nUse the following pointers to start an independent read-only review. "
            "Inspect current task code, progress, logs and explicitly referenced outputs or launchers as needed. "
            "Return a JSON report following the supplied schema.\n"
        ) + encoded(agent_snapshot).decode()
        # Keep worker caches and temporary files in this run. An inherited TMPDIR
        # can refer to an inaccessible job directory after a session handoff.
        worker_env = os.environ.copy()
        worker_env.update(TMPDIR=str(temp), TMP=str(temp), TEMP=str(temp))
        process = subprocess.Popen(worker_command(codex, snap, temp), stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True,
                                   env=worker_env)
        started = time.monotonic()
        buffers = {"stdout": bytearray(), "stderr": bytearray()}
        selector = selectors.DefaultSelector()
        try:
            process.stdin.write(prompt.encode())
            process.stdin.close()
            for name in buffers:
                stream = getattr(process, name)
                os.set_blocking(stream.fileno(), False)
                selector.register(stream, selectors.EVENT_READ, name)
            while selector.get_map():
                if time.monotonic() - started > timeout_s:
                    raise TimeoutError("audit_worker_timeout")
                for key, _ in selector.select(timeout=min(.2, timeout_s)):
                    chunk = os.read(key.fileobj.fileno(), 8192)
                    if not chunk:
                        selector.unregister(key.fileobj)
                        continue
                    buffers[key.data].extend(chunk)
                    if sum(map(len, buffers.values())) > MAX_WORKER_STREAM_BYTES:
                        raise ValueError("audit_worker_output_limit")
            code = process.wait(timeout=max(.1, timeout_s - (time.monotonic() - started)))
            if code:
                raise ValueError(worker_failure(buffers, code))
            result_path = temp / "report.json"
            if not result_path.exists():
                raise ValueError("audit_worker_report_missing")
            # once() validates all citations in a single pass before promotion.
            report = json.loads(result_path.read_text())
            if not isinstance(report, dict) or report.get("status") not in ("findings", "no_action", "insufficient_evidence"):
                raise ValueError("audit_worker_invalid_report")
            token_usage = "unknown"
            read_tool_calls = 0
            for line in buffers["stdout"].decode(errors="replace").splitlines():
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                item = event.get("item", {}) if isinstance(event, dict) else {}
                if isinstance(event, dict) and event.get("type") == "turn.completed":
                    usage = event.get("usage")
                    if isinstance(usage, dict):
                        token_usage = {key: value for key, value in usage.items()
                                       if isinstance(value, (int, float)) and "token" in key}
                if isinstance(item, dict) and item.get("type") == "command_execution" and event.get("type") == "item.completed" and item.get("exit_code") == 0:
                    read_tool_calls += 1
                if isinstance(item, dict) and item.get("type") == "file_change":
                    raise ValueError("audit_worker_attempted_file_change")
            if not read_tool_calls and report["status"] != "insufficient_evidence":
                raise ValueError("audit_worker_no_read_evidence")
            return report, {"wall_s": time.monotonic() - started, "returncode": code,
                            "output_bytes": sum(map(len, buffers.values())), "real_agent": True,
                            "review_model": REVIEW_MODEL, "review_reasoning_effort": REVIEW_REASONING_EFFORT,
                            "review_service_tier": REVIEW_SERVICE_TIER,
                            "read_only_enforcement": "role_instructions",
                            "read_tool_calls": read_tool_calls, "token_usage": token_usage}
        except (OSError, ValueError, TimeoutError, subprocess.SubprocessError) as error:
            # Keep actual API/stderr evidence when ephemeral files are removed.
            diagnostic = {"failure": str(error), "worker_failure": worker_failure(buffers, process.poll()),
                          "stderr_tail": re.sub(r"(?i)(bearer\s+|sk-)[A-Za-z0-9._-]+", "[redacted]",
                                                buffers["stderr"].decode(errors="replace")[-8192:]),
                          "output_bytes": sum(map(len, buffers.values()))}
            atomic(Path(snap["audit_runtime"]) / "last_worker_failure.json", diagnostic)
            raise
        finally:
            selector.close()
            if process.poll() is None:
                # Only our fresh isolated worker group, never Main/scientific jobs.
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            for name in buffers:
                getattr(process, name).close()


def atomic(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_bytes(encoded(value) + b"\n")
    temporary.replace(path)


def once(task, codex="codex", now=None, goal_status=None, goal_id=None, launch=run_worker,
         kind="efficiency"):
    if kind not in REVIEW_ROLES:
        raise ValueError("unsupported_audit_kind")
    now = time.time() if now is None else now
    task = Path(task).resolve()
    runtime = task / "runtime" / (kind + "_audit")
    runtime.mkdir(parents=True, exist_ok=True)
    if goal_status is not None and goal_status not in ("active", "usage_limited"):
        return {"status": "inactive_goal", "goal_status": goal_status}
    with (runtime / "audit.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return {"status": "inflight"}
        state_path = runtime / "state.json"
        corrupt = False
        try:
            if state_path.stat().st_size > MAX_STATE_BYTES:
                raise ValueError("audit_state_oversize")
            state = json.loads(state_path.read_text())
        except FileNotFoundError:
            state = {}
        except (OSError, ValueError):
            state, corrupt = {}, True
        if not isinstance(state, dict):
            state, corrupt = {}, True
        last_attempt = state.get("last_attempt_epoch")
        if last_attempt is not None and not (type(last_attempt) in (int, float) and math.isfinite(last_attempt)):
            corrupt = True
        if corrupt:
            failed = {"status": "failed", "failure": "audit_state_corrupt", "last_attempt_epoch": now,
                      "next_due_epoch": now + CADENCE_S}
            atomic(state_path, failed)
            return failed
        if type(last_attempt) in (int, float) and math.isfinite(last_attempt) and now - last_attempt < CADENCE_S:
            return {"status": "not_due", "next_due_epoch": last_attempt + CADENCE_S}
        started = time.monotonic()
        snap = snapshot(task, now, goal_status, goal_id, kind)
        identity = snap["identity"]
        if identity["goal_status"] not in ("active", "usage_limited"):
            return {"status": "inactive_goal", "goal_status": identity["goal_status"]}
        if snap["main"].get("task_complete") is True or snap["checkpoint"].get("full_goal_complete") is True or snap["checkpoint"].get("overall_complete") is True:
            return {"status": "task_complete"}
        digest = fingerprint(snap)
        base = {"last_attempt_epoch": now, "next_due_epoch": now + CADENCE_S,
                "snapshot_fingerprint": digest, "identity": identity,
                "audit_started_at": datetime.fromtimestamp(now, timezone.utc).isoformat()}
        atomic(runtime / "snapshot.json", snap)
        atomic(state_path, dict(base, status="running"))
        try:
            # Parent-only path, removed before snapshot serialization to Agent.
            worker_snap = dict(snap, audit_runtime=str(runtime))
            report, cost = launch(codex, worker_snap)
            validate_report(report, snap)
            latest = {"status": "completed", "identity": identity, "snapshot_fingerprint": digest,
                      "audited_at": base["audit_started_at"], "window": snap["window"],
                      "validity": "observed_unverified_readonly_review; citations_checked_against_current_files",
                      "snapshot_path": str(runtime / "snapshot.json"), "report": report,
                      "cost": dict(cost, wrapper_overhead_s=time.monotonic() - started - cost.get("wall_s", 0),
                                   source_bytes_read=snap["read_cost"]["bytes_read"],
                                   snapshot_bytes=len(encoded(snap)))}
            atomic(runtime / "latest.json", latest)
            atomic(state_path, dict(base, status="completed", real_agent=bool(cost.get("real_agent"))))
            return {"status": "completed", "report": str(runtime / "latest.json"), "cost": latest["cost"]}
        except (OSError, ValueError, TimeoutError, subprocess.SubprocessError) as error:
            # Failed audit never promotes old latest.json as fresh and never retries
            # this slot. Main continues. The caller checks state before consuming.
            failed = dict(base, status="failed", failure=str(error)[:300])
            atomic(state_path, failed)
            return {"status": "failed", "failure": failed["failure"], "next_due_epoch": now + CADENCE_S}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True, type=Path)
    parser.add_argument("--once", required=True, action="store_true")
    parser.add_argument("--codex", default="codex")
    parser.add_argument("--kind", choices=tuple(REVIEW_ROLES), default="efficiency")
    parser.add_argument("--goal-id")
    parser.add_argument("--goal-status", choices=("active", "paused", "complete", "usage_limited", "budget_limited", "blocked"))
    args = parser.parse_args()
    if not args.task.is_dir():
        parser.error("task directory does not exist")
    result = once(args.task, args.codex, goal_status=args.goal_status, goal_id=args.goal_id,
                  kind=args.kind)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["status"] != "failed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
