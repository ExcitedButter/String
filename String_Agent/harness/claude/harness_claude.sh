#!/usr/bin/env bash
# Claude Code entry: `new` adds .claude/ and CLAUDE.md; every other command is the shared harness.
set -euo pipefail
here="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
if [[ "${1:-}" == "new" ]]; then
  shift
  export PYTHONDONTWRITEBYTECODE=1
  exec "${H4D_PYTHON:-python3}" -B "$here/scaffold_claude.py" "$@"
fi
exec bash "$here/../../harness.sh" "$@"
