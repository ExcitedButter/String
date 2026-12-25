#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
source "$here/env.sh"
if [[ "${1:-}" == build-aero ]]; then
    shift
    exec "$SW_PY" -B "$here/harness/aero/build.py" "$@"
fi
if [[ "${1:-}" == build-fem ]]; then
    shift
    exec "$SW_PY" -B "$here/harness/fem/build.py" "$@"
fi
exec "$SW_PY" -B -c \
    'import sys; sys.path.insert(0, sys.argv.pop(1)); from String_World.harness.__main__ import main; sys.exit(main())' \
    "$SW_REPO" "$@"
