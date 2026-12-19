"""Audit the recorded contacts and compare all reference fields for a run."""
from pathlib import Path
import json
import sys

from analyse import audit, load


def check(dest, key):
    record, *_ = audit(dest / "runs" / (key + ".npz"), *load(dest))
    expected = json.loads((Path(__file__).resolve().parents[1] / "expected.json").read_text())
    if key not in expected:
        print("New comparison", key, record["end_width_mm"], "mm")
        return
    for label, target in expected[key].items():
        if record[label] != target:
            raise ValueError((key, label, record[label], target))
    print("Matched", len(expected[key]), "reference fields for", key)


if __name__ == "__main__":
    check(Path(sys.argv[1]), sys.argv[2])
