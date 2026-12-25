"""Finite experiments with durable diagnostics and a frozen-physics entry gate.

No shell interpretation, automatic retries, Slurm submissions, or implicit GPU
allocation. The main agent chooses those explicitly after inspecting resources.
"""
import os
import json
from pathlib import Path
import signal
import socket
import subprocess
import time
from .io import atomic_json, file_record, lock, now, read_json, verify_record
from .physics_gate import authorize, check_current, verify_usage


def process_identity(pid):
    try:
        # comm may contain spaces or parentheses: only split after the final ')'.
        raw = Path("/proc/%d/stat" % pid).read_text()
        tail = raw[raw.rfind(")") + 2:].split()
        return {"host": socket.gethostname(), "pid": pid, "start_ticks": tail[19],
                "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                "process_state": tail[0]}
    except (OSError, IndexError):
        return None


def same_process(identity):
    if not identity or identity["host"] != socket.gethostname():
        return None
    current = process_identity(identity["pid"])
    if not current or current["process_state"] == "Z":
        return False
    return all(current[key] == identity[key] for key in ("host", "pid", "start_ticks", "boot_id"))


def contained(root, relative):
    path = (root / relative).resolve()
    if Path(relative).is_absolute() or root not in path.parents:
        raise ValueError("Output/progress paths must stay inside the new run directory")
    return path


def _stop(process):
    """Terminate only the process group we created, and always reap the child."""
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        except ProcessLookupError:
            process.wait()
    # Even when the leader exits, a forgotten worker in its group may remain.
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def inspect_run(root):
    root = Path(root).resolve()
    receipt = read_json(root / "run.json")
    if receipt["status"] != "running":
        integrity_errors = []
        for record in receipt.get("outputs", []):
            try:
                verify_record(record)
            except (ValueError, OSError) as exc:
                integrity_errors.append(str(exc))
        if integrity_errors:
            receipt["recorded_status"] = receipt["status"]
            receipt["status"] = "artifact_integrity_failed"
            receipt["inspection_errors"] = integrity_errors
        return receipt
    supervisor = same_process(receipt.get("supervisor"))
    child = same_process(receipt.get("child"))
    receipt["live_supervisor"] = supervisor
    receipt["live_child"] = child
    receipt["status"] = ("remote_state_unknown" if supervisor is None else
                         "running" if supervisor else
                         "orphan_running" if child else "interrupted_unknown_exit")
    receipt["inspection_note"] = "Read-only; liveness is not progress. Never infer success from output existence."
    return receipt


def run_experiment(spec, root, poll_s=0.1):
    for key in ("question", "argv", "cwd", "task_revision", "identity", "expected_outputs"):
        if key not in spec:
            raise ValueError("Experiment missing " + key)
    if not spec["question"] or not isinstance(spec["argv"], list) or not spec["argv"] or not all(
            isinstance(x, str) for x in spec["argv"]):
        raise ValueError("Scientific question and nonempty argv array required")
    if not spec["expected_outputs"]:
        raise ValueError("Declare at least one substantive output")
    for key in ("wall_timeout_s", "stall_timeout_s"):
        if key in spec and (not isinstance(spec[key], (int, float)) or spec[key] <= 0):
            raise ValueError(key + " must be positive")
    if "stall_timeout_s" in spec and not spec.get("progress_file"):
        raise ValueError("Stall detection needs a numerical progress file, not stdout activity")
    if not Path(spec["cwd"]).is_dir():
        raise ValueError("Missing working directory")
    gate = authorize(spec)
    root = Path(root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    outputs = [(item, contained(root, item["path"])) for item in spec["expected_outputs"]]
    if len({p for _, p in outputs}) != len(outputs):
        raise ValueError("Duplicate output paths")
    progress = contained(root, spec["progress_file"]) if spec.get("progress_file") else None
    manifest = [file_record(x["path"], x.get("role", "input")) for x in spec.get("files", [])]
    if not manifest:
        raise ValueError("Bind actual input/code/config files in files[]")
    from .physics_gate import bound_physics
    physics = bound_physics(gate)
    if physics:
        manifest += physics["files"]
    if gate.get("transfer_prerequisites"):
        manifest += gate["transfer_prerequisites"]["files"]
    with lock(root / ".run.lock"):
        if (root / "run.json").exists() or any(p.exists() for _, p in outputs):
            raise ValueError("Run directory contains an earlier attempt; use a new directory")
        if progress is not None and progress.exists():
            raise ValueError("Stale progress file")
        for name in ("physics_lock.json", "physics_usage.json", "mano_lock.json", "mano_usage.json", "mano_result.json"):
            if (root / name).exists():
                raise ValueError("Stale physics receipt: " + name)
        atomic_json(root / "spec.json", spec)
        receipt = {"schema_version": 1, "status": "running", "started_at": now(),
                   "question": spec["question"], "task_revision": spec["task_revision"],
                   "identity": spec["identity"], "files": manifest, "argv": spec["argv"],
                   "cwd": str(Path(spec["cwd"]).resolve()), "supervisor": process_identity(os.getpid()),
                   "child": None, "returncode": None, "outputs": [], "errors": [],
                   "progress": None, "progress_error": None, "physics_gate": gate,
                   "environment": {k: os.environ[k] for k in ("SLURM_JOB_ID", "CUDA_VISIBLE_DEVICES")
                                   if k in os.environ}}
        atomic_json(root / "run.json", receipt, compact=True)
        started = time.monotonic()
        last_advance = started
        last_step = None
        last_write = 0.0
        child = None
        interrupted = False
        try:
            with (root / "stdout.log").open("wb") as out, (root / "stderr.log").open("wb") as err:
                env = os.environ.copy()
                env["H4D_RUN_DIR"] = str(root)
                env.pop("H4D_PHYSICS_LOCK", None)
                env.pop("H4D_MANO_LOCK", None)
                if physics:
                    atomic_json(root / "physics_lock.json", physics)
                    manifest.append(file_record(root / "physics_lock.json", "physics_lock"))
                    env["H4D_PHYSICS_LOCK"] = str(root / "physics_lock.json")
                mano = gate.get("transfer_prerequisites", {}).get("mano")
                if mano is not None:
                    atomic_json(root / "mano_lock.json", mano)
                    manifest.append(file_record(root / "mano_lock.json", "mano_lock"))
                    env["H4D_MANO_LOCK"] = str(root / "mano_lock.json")
                check_current(spec, gate)
                # Output directory is passed through one documented variable;
                # arbitrary argv strings are never expanded by a shell.
                child = subprocess.Popen(spec["argv"], cwd=spec["cwd"], env=env,
                                         stdout=out, stderr=err, start_new_session=True)
                receipt["child"] = process_identity(child.pid)
                atomic_json(root / "run.json", receipt, compact=True)
                while child.poll() is None:
                    current = time.monotonic()
                    if progress is not None and progress.exists():
                        try:
                            item = read_json(progress)
                            step = item["step"]
                            if not isinstance(step, (int, float)) or isinstance(step, bool) or step < 0:
                                raise ValueError("Progress step must be a finite nonnegative number")
                            if last_step is not None and step < last_step:
                                raise ValueError("Progress went backwards; use a new attempt for restart")
                            if last_step is None or step > last_step:
                                last_advance, last_step = current, step
                            receipt["progress"], receipt["progress_error"] = item, None
                        except (ValueError, KeyError, TypeError, OSError) as exc:
                            receipt["progress_error"] = str(exc)
                    if "wall_timeout_s" in spec and current - started > spec["wall_timeout_s"]:
                        receipt["status"] = "timeout"
                        break
                    if "stall_timeout_s" in spec and current - last_advance > spec["stall_timeout_s"]:
                        receipt["status"] = "stalled"
                        break
                    if current - last_write > 1:
                        check_current(spec, gate)
                        receipt.update(elapsed_s=current - started, heartbeat_at=now(),
                                       seconds_without_progress=current - last_advance)
                        atomic_json(root / "run.json", receipt, compact=True)
                        last_write = current
                    time.sleep(poll_s)
                if receipt["status"] != "running":
                    _stop(child)
                else:
                    child.wait()
                receipt["returncode"] = child.returncode
                _stop(child)  # Remove forgotten background children in this group.
                out.flush()
                err.flush()
                os.fsync(out.fileno())
                os.fsync(err.fileno())
        except (KeyboardInterrupt, SystemExit):
            interrupted = True
            receipt["status"] = "interrupted"
            if child is not None:
                _stop(child)
                receipt["returncode"] = child.returncode
        except Exception as exc:
            receipt["status"] = "execution_error"
            receipt["errors"].append(type(exc).__name__ + ": " + str(exc))
            if child is not None:
                _stop(child)
                receipt["returncode"] = child.returncode
        if receipt["status"] == "running":
            receipt["status"] = "completed" if receipt["returncode"] == 0 else "failed"
        # Salvage and diagnose outputs even after nonzero exit; never promote them.
        for contract, path in outputs:
            try:
                if root not in path.resolve().parents:
                    raise ValueError("Output escaped run directory through a symlink")
                record = file_record(path, contract.get("role", "result"))
                if record["bytes"] < contract.get("min_bytes", 1):
                    raise ValueError("Empty or undersized output")
                kind = contract.get("format", "file")
                if kind == "json":
                    value = read_json(path)
                    # A failed worker may still provide useful bounded evidence.
                    # Return it before contract validation, without accepting the
                    # output or changing the run's failure status.
                    if isinstance(value, dict) and "diagnostic_summary" in value:
                        summary = value["diagnostic_summary"]
                        item = {"source": record, "scope": "Unverified worker diagnostics; not task acceptance"}
                        if len(json.dumps(summary, ensure_ascii=False, allow_nan=False).encode()) <= 8192:
                            item["summary"] = summary
                        else:
                            item["note"] = "Summary exceeds 8192 bytes; read the bound result selectively"
                        receipt.setdefault("diagnostics", []).append(item)
                    if contract.get("required_keys") and (not isinstance(value, dict) or
                            not set(contract["required_keys"]) <= set(value)):
                        raise ValueError("Missing required JSON fields")
                    for key, expected in contract.get("required_values", {}).items():
                        if not isinstance(value, dict) or key not in value or value[key] != expected:
                            raise ValueError("Required JSON value mismatch: " + key)
                elif kind in {"npy", "npz"}:
                    import numpy as np
                    loaded = np.load(path, allow_pickle=False)
                    try:
                        arrays = [loaded[k] for k in loaded.files] if kind == "npz" else [loaded]
                        if not arrays or any(a.size == 0 or (np.issubdtype(a.dtype, np.number) and
                                                           not np.isfinite(a).all()) for a in arrays):
                            raise ValueError("Empty/nonfinite numeric output")
                    finally:
                        if hasattr(loaded, "close"):
                            loaded.close()
                elif kind != "file":
                    raise ValueError("Unknown output validator: " + kind)
                receipt["outputs"].append(record)
            except Exception as exc:
                receipt["errors"].append(str(path) + ": " + str(exc))
        for record in manifest:
            try:
                verify_record(record)
            except (ValueError, OSError) as exc:
                receipt["errors"].append(str(exc))
        try:
            check_current(spec, gate)
            usage = verify_usage(root, gate)
            if usage:
                receipt["outputs"].append(usage)
            from .mano import verify_outputs
            receipt["outputs"].extend(verify_outputs(root, gate))
        except (ValueError, OSError, KeyError, TypeError) as exc:
            receipt["errors"].append("Physics gate: " + str(exc))
        if progress is not None:
            try:
                item = read_json(progress)
                step = item["step"]
                if (not isinstance(step, (int, float)) or isinstance(step, bool) or step < 0 or
                        (last_step is not None and step < last_step)):
                    raise ValueError("Invalid or regressed final numerical progress")
                if step < spec.get("min_progress_step", 0):
                    raise ValueError("Exited before declared minimum numerical progress")
                receipt["progress"] = item
            except (OSError, ValueError, KeyError, TypeError) as exc:
                receipt["errors"].append("Final progress: " + str(exc))
        if receipt["status"] == "completed" and receipt["errors"]:
            receipt["status"] = "invalid_output_or_identity"
        receipt.update(finished_at=now(), elapsed_s=time.monotonic() - started,
                       stdout=file_record(root / "stdout.log", "stdout"),
                       stderr=file_record(root / "stderr.log", "stderr"))
        atomic_json(root / "run.json", receipt, compact=True)
        if interrupted:
            raise KeyboardInterrupt
        return receipt
