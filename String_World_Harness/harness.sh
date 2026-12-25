#!/usr/bin/env bash
set -euo pipefail
h4d_root="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$h4d_root${PYTHONPATH:+:$PYTHONPATH}"
# Keep the caller's cwd (relative task paths depend on it), but select this
# checkout even when an older task-local h4d package shadows PYTHONPATH.
exec "${H4D_PYTHON:-python3}" -B -c \
  'import runpy, sys; sys.path.insert(0, sys.argv.pop(1)); runpy.run_module("h4d", run_name="__main__", alter_sys=True)' \
  "$h4d_root" "$@"
