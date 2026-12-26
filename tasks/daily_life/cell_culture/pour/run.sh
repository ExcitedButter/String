#!/usr/bin/env bash
# pipette_pour: re-simulate the pour and mesh its water at the replay's own timing (README.md).
#
#   bash tasks/daily_life/cell_culture/pour/run.sh simulate mesh   # about 40 min (simulate) + 1 min (mesh) on an RTX 5090
#   RUN=/path/to/run bash tasks/daily_life/cell_culture/pour/run.sh mesh   # mesh another run
#
# The settings are those of configs/pour.json. Outputs go under POUR_OUT
# (default $SW_OUT/cell_culture/pour). Overrides: RUN (the run to mesh), ROOT (the
# replay folder with the rebuilt water), JOBS.
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)/String_World/env.sh"
HERE="$SW_REPO/tasks/daily_life/cell_culture/pour"
OUT="${POUR_OUT:-$SW_OUT/cell_culture/pour}"
RUN="${RUN:-$OUT/run}"
ROOT="${ROOT:-$OUT/root}"
JOBS="${JOBS:-12}"

simulate() {
    "$SW_PY" "$HERE/run_pipette.py" --out "$RUN" --t-start 61 --t-end 83 --volume 3.901e-5 --save all \
        --surface-tension 0.072 --contact-angle 50 --tube-contact-angle 90 "$@"
}

mesh() {
    "$SW_PY" "$HERE/mesh_pipette.py" "$RUN" --root "$ROOT" --pitch 0.0005 --sigma 3.0 --max-cells 140e6 \
        --jobs "$JOBS"
}

[[ $# -gt 0 ]] || { sed -n '2,9p' "$0"; exit 2; }
if [[ $1 == simulate && ${2:-} == --quarter-ticks && ( $# == 4 ||
      ( $# == 6 && ${5:-} == --wall-tick ) ||
      ( $# == 6 && ${5:-} == --per-cell && ${6:-} =~ ^[12]$ ) ) ]]; then
    simulate "${@:2}"
    exit
fi
for stage in "$@"; do
    case "$stage" in
        simulate|mesh) "$stage" ;;
        *) echo "unknown stage: $stage (simulate, mesh)" >&2; exit 2 ;;
    esac
done
