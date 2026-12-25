"""Explicit same-clock prefix/non-regression comparisons for declared fields."""
import numpy as np
from String_World.harness.measurements.common import array
from .io import digest


def compare_prefix(baseline, candidate, end_time_s, fields, identity_exceptions=None):
    if not fields:
        raise ValueError("Declare fields and their physical-unit tolerances")
    if not baseline.get("identity") or not candidate.get("identity"):
        raise ValueError("Model/controller/timebase identity required")
    identity_exceptions = identity_exceptions or {}
    if any(not reason for reason in identity_exceptions.values()):
        raise ValueError("Explain each intentional identity change")
    a, b = array(baseline["time_s"]), array(candidate["time_s"])
    if a.ndim != 1 or b.ndim != 1 or np.any(np.diff(a) <= 0) or np.any(np.diff(b) <= 0):
        raise ValueError("Strictly increasing native timestamps required")
    ia, ib = a <= end_time_s, b <= end_time_s
    errors, metrics = [], {}
    changes = {key: [baseline["identity"].get(key), candidate["identity"].get(key)]
               for key in set(baseline["identity"]) | set(candidate["identity"])
               if baseline["identity"].get(key) != candidate["identity"].get(key)}
    if set(changes) - set(identity_exceptions):
        errors.append("Undeclared model/controller/input identity changes")
    if not ia.any() or not ib.any() or not np.array_equal(a[ia], b[ib]):
        errors.append("Empty or mismatched time coverage; no implicit retiming/resampling")
    for field, spec in fields.items():
        if not spec.get("unit") or spec.get("atol", -1) < 0:
            raise ValueError("Each field needs a unit and nonnegative atol")
        if field not in baseline.get("fields", {}) or field not in candidate.get("fields", {}):
            errors.append("Missing field: " + field)
            continue
        x, y = array(baseline["fields"][field]), array(candidate["fields"][field])
        if x.ndim < 1 or y.ndim < 1 or len(x) != len(a) or len(y) != len(b):
            raise ValueError("Field has inconsistent timestamp count: " + field)
        x, y = x[ia], y[ib]
        if x.shape != y.shape or not x.size:
            errors.append("Missing or mismatched field shape: " + field)
            continue
        delta = np.abs(x-y)
        max_error = float(np.max(delta))
        metrics[field] = {"max_absolute_error": max_error, "unit": spec["unit"], "atol": spec["atol"]}
        if max_error > spec["atol"]:
            errors.append("Prefix changed: " + field)
    return {"status": "PASS" if not errors else "FAIL", "query": "compare_prefix", "errors": errors,
            "through_time_s": end_time_s, "sample_count": int(ia.sum()), "metrics": metrics,
            "identity_changes": changes, "identity_exceptions": identity_exceptions,
            "baseline_sha256": digest(baseline), "candidate_sha256": digest(candidate),
            "scope": "Declared fields at provided samples only; unrecorded material/controller/continuous geometry not certified"}
