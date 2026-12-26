#!/usr/bin/env bash
# Small entry point for the O01 suite. Every manifest goes through the humanoid runner.
set -euo pipefail
family="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
root="$(cd "$family/../../.." && pwd)"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export H4D_PYTHON="${H4D_PYTHON:-python3}" SW_SOLVER="${SW_SOLVER:-$root/String_World}"
usage() {
    printf '%s\n' 'bash tasks/Olympics/basketball/olympics.sh run|change|pullup|chain|duel|all' \
        'bash tasks/Olympics/basketball/olympics.sh verify SUITE_DIRECTORY [--replay-court FRESH_DIRECTORY]' \
        'Set SW_OUT outside the checkout, MJ_WASM to @mujoco/mujoco 3.7.0. O01_MODEL optionally selects an unkeyed O01-B.xml.'
}
case "${1:-}" in
    all|run|change|pullup|chain|duel)
        [[ $# -eq 1 ]] || { usage >&2; exit 2; }
        : "${SW_OUT:?Set SW_OUT to a fresh external output directory}" "${MJ_WASM:?Set MJ_WASM to the JS package directory}"
        model="${O01_MODEL:-$root/inputs/O01-B.xml}"
        if [[ -z "${O01_MODEL:-}" && ! -f "$model" ]]; then
            model="$("$H4D_PYTHON" -B "$family/court.py")"
        fi
        exec "$H4D_PYTHON" -B "$family/olympics/play.py" "$1" "$model" "$SW_OUT/O01/olympics/$1" ;;
    verify)
        shift
        exec "$H4D_PYTHON" -B "$family/olympics/verify.py" "$@" ;;
    --help|-h) usage ;;
    *) usage >&2; exit 2 ;;
esac
