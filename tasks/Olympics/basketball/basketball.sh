#!/usr/bin/env bash
# O01 family entry point. Model-specific scoring stays outside the generic harness.
set -euo pipefail
root="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"
cd "$root"
mode=${1:-}
delivery=${2:-scheduled}
usage() {
    printf '%s\n' 'bash tasks/Olympics/basketball/basketball.sh walk|run|advance|crossover|between' \
        'bash tasks/Olympics/basketball/basketball.sh olympics run|change|pullup|chain|duel|all' \
        'bash tasks/Olympics/basketball/basketball.sh gather [stable|hold]' \
        'bash tasks/Olympics/basketball/basketball.sh drive [hold]' \
        'bash tasks/Olympics/basketball/basketball.sh drive-feedback|drive-fixed [SEED]' \
        'bash tasks/Olympics/basketball/basketball.sh drive-net-feedback|drive-net-fixed [SEED]' \
        'bash tasks/Olympics/basketball/basketball.sh drive-control|drive-control-arm|drive-control-fixed [SEED]' \
        'bash tasks/Olympics/basketball/basketball.sh drive-coupled [SEED]  (default 42)' \
        'bash tasks/Olympics/basketball/basketball.sh shot [scheduled|direct|cushioned]' \
        'bash tasks/Olympics/basketball/basketball.sh advance-feedback|advance-fixed' \
        'The last two use one common displacement. A failed task score exits nonzero.'
}
case "$mode" in
    olympics) shift; exec bash tasks/Olympics/basketball/olympics.sh "$@" ;;
    walk|run|advance|advance-feedback|advance-fixed|crossover|between)
        [[ $# -eq 1 ]] || { usage >&2; exit 2; } ;;
    gather) [[ $# -eq 1 || ( $# -eq 2 && "$delivery" =~ ^(stable|hold)$ ) ]] || { usage >&2; exit 2; } ;;
    drive) [[ $# -eq 1 || ( $# -eq 2 && "$delivery" = hold ) ]] || { usage >&2; exit 2; } ;;
    drive-feedback|drive-fixed|drive-net-feedback|drive-net-fixed|drive-control|drive-control-arm|drive-control-fixed|drive-coupled)
        [[ $# -eq 1 || ( $# -eq 2 && "$2" =~ ^(0|[1-9][0-9]{0,9})$ ) ]] || { usage >&2; exit 2; }
        seed=${2:-7}
        if [[ "$mode" = drive-coupled ]]; then seed=${2:-42}; fi
        (( seed < 4294967296 )) || { usage >&2; exit 2; } ;;
    shot) [[ $# -le 2 && "$delivery" =~ ^(scheduled|direct|cushioned)$ ]] || { usage >&2; exit 2; } ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac
: "${SW_OUT:?Set SW_OUT to an external output folder}" "${MJ_WASM:?Set MJ_WASM to the JS package directory}"
export H4D_PYTHON="${H4D_PYTHON:-python3}"
export SW_SOLVER="${SW_SOLVER:-$root/String_World}" PYTHONDONTWRITEBYTECODE=1
model="${O01_MODEL:-$root/inputs/O01-B.xml}"
if [[ -z "${O01_MODEL:-}" && ! -f "$model" ]]; then
    model="$("$H4D_PYTHON" -B tasks/Olympics/basketball/court.py)"
fi
tool=String_Agent/harness.sh
subdir="$mode"
if [[ "$mode" = shot ]]; then subdir="shot-$delivery"; fi
if [[ "$mode" = gather && $# -gt 1 ]]; then subdir="gather-$delivery"; fi
if [[ "$mode" = drive && "$delivery" = hold ]]; then subdir="drive-hold"; fi
if [[ "$mode" = drive-* ]]; then subdir="$mode-$seed"; fi
d="$SW_OUT/O01/$subdir"
if [[ -e "$d" || -L "$d" ]]; then
    printf '%s\n' "Existing output $d. Set SW_OUT to a new directory." >&2
    exit 2
fi
task=tasks/Olympics/basketball/drills
score=score.py
case "$mode" in
    shot)
        if [[ "$delivery" = cushioned ]]; then
            "$H4D_PYTHON" -B "$task/soft_shot.py" build "$model" "$d"
        else
            "$H4D_PYTHON" -B tasks/Olympics/basketball/shot/build.py "$model" "$d" --delivery "$delivery"
        fi ;;
    drive)
        score=score_drive.py
        options=()
        if [[ "$delivery" = hold ]]; then options+=(--hold); fi
        "$H4D_PYTHON" -B "$task/drive.py" "$model" "$d" "${options[@]}" ;;
    drive-control|drive-control-arm|drive-control-fixed)
        score=drive_control.py
        "$H4D_PYTHON" -B "$task/$score" generate "$model" "$d" --seed "$seed" --variant "$mode" ;;
    drive-coupled)
        score=drive_coupled.py
        "$H4D_PYTHON" -B "$task/$score" generate "$model" "$d" --seed "$seed" ;;
    drive-feedback|drive-fixed|drive-net-feedback|drive-net-fixed)
        score=drive_response.py
        if [[ "$mode" = drive-net-* ]]; then score=drive_net.py; fi
        options=(--seed "$seed")
        if [[ "$mode" = *-fixed ]]; then options+=(--fixed); fi
        "$H4D_PYTHON" -B "$task/$score" generate "$model" "$d" "${options[@]}" ;;
    gather)
        score=score_gather.py
        if [[ $# -eq 1 ]]; then
            "$H4D_PYTHON" -B "$task/gather.py" "$model" "$d"
        else
            "$H4D_PYTHON" -B "$task/sustain.py" "$model" "$d" "$delivery"
            if [[ "$delivery" = hold ]]; then score=score_hold.py; fi
        fi ;;
    advance)
        "$H4D_PYTHON" -B "$task/advance.py" "$model" "$d" ;;
    crossover|between)
        "$H4D_PYTHON" -B "$task/respond.py" generate "$model" "$mode" "$d"
        score=score_exchange.py ;;
    advance-feedback|advance-fixed)
        # One matched initial position for the paired demonstration. Units are millimetres.
        options=(--offset-mm 0.19393308065736425 0.14145822087823057 -0.3713557756823638)
        if [[ "$mode" = advance-fixed ]]; then options+=(--fixed); fi
        "$H4D_PYTHON" -B "$task/respond.py" generate "$model" advance "$d" "${options[@]}" ;;
    walk|run)
        "$H4D_PYTHON" -B "$task/build.py" "$model" "$mode" "$d" ;;
esac
bash "$tool" --out "$d/rig.json" humanoid inspect "$d/task.json"
bash "$tool" --out "$d/execution.json" humanoid run "$d/task.json" "$d/trial"
bash "$tool" --out "$d/verification.json" humanoid verify "$d/trial"
cmp "$d/execution.json" "$d/verification.json"
case "$mode" in
    crossover|between|advance-feedback|advance-fixed)
        "$H4D_PYTHON" -B "$task/respond.py" check "$d" > "$d/policy-receipt.json" ;;
esac
if [[ "$mode" = shot ]]; then
    "$H4D_PYTHON" -B tasks/Olympics/basketball/shot/check.py "$d/trial" --score --out "$d/evidence"
    "$H4D_PYTHON" -B "$task/soft_shot.py" report "$d"
else
    status=0
    grading=()
    if [[ "$score" = drive_response.py || "$score" = drive_net.py || "$score" = drive_control.py || "$score" = drive_coupled.py ]]; then grading+=(score); fi
    "$H4D_PYTHON" -B "$task/$score" "${grading[@]}" "$d/trial" > "$d/score.json" || status=$?
    cat "$d/score.json"
    if (( status )); then
        printf 'Task score did not pass in %s\n' "$d" >&2
        exit "$status"
    fi
fi
printf 'Complete %s\n' "$d"
