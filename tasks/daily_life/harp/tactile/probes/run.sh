#!/usr/bin/env bash
# Prepare one contact fixture and optionally recover its sensor signal.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../../../String_World/env.sh"
probe=${1:?Supply a probe ID}
mode=${2:-measure}
case "$mode" in
    prepare|measure) ;;
    *) echo "Choose prepare or measure" >&2; exit 2 ;;
esac
"$SW_PY" -B "$SW_TACTILE_FEM/probes/gen_string_task.py" "$probe"
if [[ "$mode" == prepare ]]; then exit 0; fi
cfg="$SW_OUT/harp/tactile/probes/inputs/$probe.json"
run="$SW_FEM_OUTPUT/tactile_task_$probe"
out="$SW_OUT/harp/tactile/out"
if [[ -e "$run" || -L "$run" ]]; then echo "Select a fresh SW_OUT directory" >&2; exit 2; fi
mkdir -p "$SW_FEM_OUTPUT" "$out"
(cd "$SW_FEM" && "$SW_CS_RUN" "$cfg" --output "$run")
"$SW_PY" -B "$SW_SOLVER/sensors/tactile/backends/fem/tactile_from_run.py" "$run" \
    --out "$out/task_${probe}_tacmap.npz"
