#!/usr/bin/env bash
# Run an independent mechanical regression or a matched friction comparison.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
export SX="$root/String_World/solvers/FEM/extensions/filament_contact"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONNOUSERSITE=1
py="${PYTHON_EXE:-python3}"
if [[ "${1:-}" == --all ]]; then
    if [[ $# != 2 || -z "$2" || -e "$2" || -L "$2" ]]; then
        echo "Use --all with a new output directory." >&2
        exit 2
    fi
    out="$2"
    case_id=both
    depth=3
    count=132
else
    case_id="${1:-both}"
    depth="${2:-3}"
    count="${3:-132}"
    out="${4:-${SW_OUT:?Set SW_OUT outside the checkout}/surgery}"
fi
"$py" -B - "$root" "$out" "$case_id" "$depth" "$count" <<'PY'
from pathlib import Path
import sys
if not __debug__:
    raise SystemExit("Run without PYTHONOPTIMIZE so all numerical checks execute")
root, out, name, depth, count = sys.argv[1:]
if Path(out).resolve().is_relative_to(Path(root).resolve()):
    raise SystemExit("Choose an external work directory")
sys.path.insert(0, str(Path(root) / "tasks/daily_life/surgery/friction_study"))
import numpy, scipy
from solve import CASES
if name not in CASES or depth not in {"2", "3", "4", "5", "6"} or not 5 <= int(count) <= 132:
    raise SystemExit("Choose a supported case, depth 2 to 6 and 5 to 132 frames")
if (numpy.__version__, scipy.__version__) != ("1.26.4", "1.15.3"):
    raise SystemExit("Install tasks/daily_life/surgery/requirements.txt for the reference hashes")
PY
mkdir -p "$out"
out="$(cd "$out" && pwd -P)"
key="$case_id"
if [[ "$depth" != 3 ]]; then key="${case_id}_d$depth"; fi
if [[ -e "$out/runs/$key.npz" ]]; then
    echo "Run already exists. Choose a fresh output folder." >&2
    exit 2
fi
mkdir -p "$out/tmp" "$out/cache"
export TMPDIR="$out/tmp" TMP="$out/tmp" TEMP="$out/tmp" XDG_CACHE_HOME="$out/cache"
export X="$out/input" P12="$out/input" PYTHONPATH="$out/build:$here:$SX${PYTHONPATH:+:$PYTHONPATH}"
cd "$here"
"$py" -B friction_study/prepare.py "$out/input"
"$py" -B friction_study/build_probe.py "$out/build"
"$py" -B "$SX/test_contact.py"
"$py" -B "$SX/test_guides.py"
if [[ "${1:-}" == --all ]]; then
    # Keep native solver state separate for each branch, reuse the checked build and input.
    "$py" -B -c 'import json; print(*json.load(open("expected.json")), sep="\n")' |
    while IFS= read -r name; do
        branch="${name%_d[2-6]}"
        level=3
        if [[ "$name" != "$branch" ]]; then level="${name##*_d}"; fi
        "$py" -Bu friction_study/solve.py "$out/input" "$out/build" "$out/runs" "$branch" --depth "$level" --count 132 </dev/null
        "$py" -B friction_study/check.py "$out" "$name" </dev/null
    done
    "$py" -B friction_study/analyse.py "$out" --require-all
    exit 0
fi
"$py" -Bu friction_study/solve.py "$out/input" "$out/build" "$out/runs" "$case_id" --depth "$depth" --count "$count"
if [[ "$count" == 132 ]]; then
    "$py" -B friction_study/check.py "$out" "$key"
fi
