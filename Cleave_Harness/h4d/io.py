"""Finite JSON, atomic receipts, file identities. No global configuration writes."""
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile


def now():
    return datetime.now(timezone.utc).isoformat()


def finite(value):
    if isinstance(value, float):
        return math.isfinite(value)
    if isinstance(value, dict):
        return all(isinstance(k, str) and finite(v) for k, v in value.items())
    if isinstance(value, (list, tuple)):
        return all(finite(v) for v in value)
    return value is None or isinstance(value, (str, int, bool))


def encoded(value):
    if not finite(value):
        raise ValueError("JSON must contain finite, plain values and string keys")
    return json.dumps(value, sort_keys=True, ensure_ascii=False, allow_nan=False,
                      separators=(",", ":")).encode("utf-8")


def digest(value):
    return hashlib.sha256(encoded(value)).hexdigest()


def read_json(path):
    def invalid(token):
        raise ValueError("Nonfinite JSON constant: " + token)
    with Path(path).open(encoding="utf-8") as stream:
        value = json.load(stream, parse_constant=invalid)
    if not finite(value):
        raise ValueError("Invalid JSON")
    return value


def atomic_json(path, value, *, compact=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if compact:
        payload = encoded(value) + b"\n"
    else:
        if not finite(value):
            raise ValueError("JSON must contain finite, plain values and string keys")
        try:
            payload = (json.dumps(value, indent=2, sort_keys=True, ensure_ascii=False,
                                  allow_nan=False) + "\n").encode("utf-8")
        except UnicodeEncodeError:
            # Preserve the canonical encoder's public error and fail before mkstemp.
            encoded(value)
            raise
    fd, temporary = tempfile.mkstemp(prefix="." + path.name + ".", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        directory = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


@contextmanager
def lock(path):
    """Advisory flock; kernel releases on death. Never delete a locked inode."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            fcntl.flock(stream, fcntl.LOCK_UN)


def file_record(path, role="evidence"):
    path = Path(path).resolve(strict=True)
    if not path.is_file():
        raise ValueError("A regular file is required: " + str(path))
    h = hashlib.sha256()
    before = path.stat()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    after = path.stat()
    if (before.st_size, before.st_mtime_ns, before.st_ino) != (
            after.st_size, after.st_mtime_ns, after.st_ino):
        raise ValueError("File changed while hashing: " + str(path))
    return {"path": str(path), "sha256": h.hexdigest(), "bytes": after.st_size, "role": role}


def verify_record(record):
    current = file_record(record["path"], record.get("role", "evidence"))
    if current["sha256"] != record["sha256"] or current["bytes"] != record["bytes"]:
        raise ValueError("Artifact changed: " + record["path"])


def unavailable(query, reason, required=None):
    return {"schema_version": 1, "query": query, "status": "unavailable", "value": None,
            "reason": reason, "required": required or []}
