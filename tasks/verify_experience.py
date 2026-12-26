"""Check all recorded numerical references, including when Python runs with -O."""
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "String_Agent"))
from harness.schema_store import load_schema_collection

STATISTICS = {
    "first": lambda x: x[0],
    "last": lambda x: x[-1],
    "delta": lambda x: x[-1] - x[0],
    "min": min,
    "max": max,
    "mean": lambda x: sum(x) / len(x),
}


def measure(physics, ref):
    start, end = physics["sample_indices_inclusive"]
    left, right = ref["start_index"], ref["end_index"]
    key = ref["channel"]
    label = f"{ref['event_id']}/{key} [{left}, {right}]"
    if not start <= left <= right <= end:
        raise ValueError(f"{label} outside the recorded range")
    series = physics["channels"][key]["values"]
    values = series[left - start:right - start + 1]
    if len(values) != right - left + 1 or any(v is None or not math.isfinite(v) for v in values):
        raise ValueError(f"Missing or invalid samples in {label}")
    estimate = STATISTICS[ref["statistic"]](values)
    if not math.isclose(estimate, ref["value"], rel_tol=1e-9, abs_tol=1e-9):
        raise ValueError(f"{label} expected {ref['value']}, found {estimate}")


def verify(folder):
    index = json.loads((folder / "event-index.json").read_text())
    events = {}
    for key, item in index.items():
        path = (folder / item["path"]).resolve()
        if not path.is_relative_to(folder) or not path.is_file():
            raise ValueError(f"Missing or external event {key}")
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != item["sha256"]:
            raise ValueError(f"Changed event {key}")
        event = json.loads(data)
        if event["id"] != key:
            raise ValueError(f"Invalid event ID in {path}")
        events[key] = event
    checks = 0
    for schema in load_schema_collection(folder / "schemas")["schemas"]:
        for evidence in schema["evidence"]:
            for ref in evidence["numeric_refs"]:
                measure(events[ref["event_id"]]["physics"], ref)
                checks += 1
    return checks


def main():
    owners = {p.parent.name for p in ROOT.glob("daily_life/*/experience") if p.is_dir()}
    expected = set(json.loads((ROOT / "downloads.json").read_text())["cases"])
    if owners != expected or not owners:
        raise ValueError(f"Experience and replay inventories differ {sorted(owners ^ expected)}")
    total = sum(verify(ROOT / "daily_life" / name / "experience") for name in sorted(owners))
    if total != 298:
        raise ValueError(f"Expected 298 numerical references, found {total}")
    print(json.dumps(dict(passed=True, numeric_checks=total, objects=len(owners))))


if __name__ == "__main__":
    main()
