#!/usr/bin/env bash
# run_guarded.sh SCENE SUBDIR [--no-wait] [--wait-max MINUTES] [aero_run options...]   (S5 Task 2, cleaned for reuse)
#
# One coupled run with its stop rules, from the repository root or anywhere:
#   tool/plane/run_guarded.sh app/config/aero/launch_e2.json s5/launch/E2
# 1. waits until no other simulation process (aero_run, cs_run, air_run, test_air*, test_aero*, test_couple*) is in the process list on
#    three polls 30 s apart (the GPU rule: one simulation at a time on the idle GPU); --no-wait skips it, --wait-max M starts anyway
#    after M minutes of waiting (the process list at the start is in run.txt either way);
# 2. dry-checks the scene (aero_run <scene> --check, into check.log; a failure ends it, exit 2);
# 3. runs aero_run <scene> --output SUBDIR --quiet [options] into output/SUBDIR with aero_run.log, run.txt (the command, the git hash
#    and the tracked changes, the start, the other simulation processes at the start, then the end, the exit code and the wall
#    time), gpu.csv (nvidia-smi every 10 s) and the guard beside it: tool/plane/run_guard.py, the stop rules, kept alive while the
#    run is (a stray `taskkill /IM python.exe` once killed it); a rule that fires stops the run and says why in guard_stop.txt.
# AERO_RUN names another binary (default build/win-release-double/Release/aero_run.exe; the guard's stop rule still looks for an aero_run.exe
# process, so a binary of another name is not stopped). Exit code: aero_run's.
(set -o igncr) 2>/dev/null && set -o igncr   # a checkout with core.autocrlf=true gives this file CRLF line ends: bash must ignore the CRs
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
cd "$ROOT" || exit 1
SCENE=${1:?usage: run_guarded.sh SCENE SUBDIR [--no-wait] [--wait-max MINUTES] [aero_run options...]}
SUB=${2:?usage: run_guarded.sh SCENE SUBDIR [--no-wait] [--wait-max MINUTES] [aero_run options...]}
shift 2
WAIT=1; WAIT_MAX=0
while [ $# -gt 0 ]; do
  case "$1" in
    --no-wait) WAIT=0; shift ;;
    --wait-max) WAIT_MAX=${2:?--wait-max needs minutes}; shift 2 ;;
    *) break ;;
  esac
done
AERO_RUN=${AERO_RUN:-build/win-release-double/Release/aero_run.exe}
OUT=output/$SUB
SIM='aero_run|cs_run|air_run|test_air|test_aero|test_couple'
mkdir -p "$OUT"
WAITLOG=$OUT/wait.log
if [ "$WAIT" = 1 ]; then
  quiet=0; polls=0
  while [ "$quiet" -lt 3 ]; do
    others=$(tasklist | grep -Ei "$SIM" | tr -s ' ' | cut -d' ' -f1,2 | tr '\n' ';')
    echo "$(date '+%H:%M:%S') others: ${others:-none}" >> "$WAITLOG"
    if [ -z "$others" ]; then quiet=$((quiet + 1)); else quiet=0; fi
    if [ "$WAIT_MAX" != 0 ] && [ $((polls / 2)) -ge "$WAIT_MAX" ]; then
      echo "$(date '+%H:%M:%S') waited $WAIT_MAX minutes: starting with another simulation process on the GPU" >> "$WAITLOG"
      break
    fi
    [ "$quiet" -lt 3 ] && sleep 30
    polls=$((polls + 1))
  done
fi
rm -f "$OUT/guard_stop.txt" "$OUT/guard.log"
"$AERO_RUN" "$SCENE" --check > "$OUT/check.log" 2>&1
RC=$?
if [ $RC -ne 0 ]; then echo "$(date '+%H:%M:%S') the dry run failed (exit $RC): not started" >> "$WAITLOG"; exit 2; fi
{
  echo "command: $AERO_RUN $SCENE --output $SUB --quiet $*"
  echo "git: $(git rev-parse --short HEAD) $(git status --short | grep -v '^??' | tr '\n' ' ')"
  echo "start: $(date '+%Y-%m-%d %H:%M:%S %Z')"
  echo "other simulation processes at start: $(tasklist | grep -Ei "$SIM" | tr -s ' ' | tr '\n' ';')"
} > "$OUT/run.txt"
nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,memory.total --format=csv -l 10 > "$OUT/gpu.csv" 2>/dev/null &
SMI=$!
T0=$(date +%s)
"$AERO_RUN" "$SCENE" --output "$SUB" --quiet "$@" > "$OUT/aero_run.log" 2>&1 &
RUNPID=$!
sleep 15
guard() { uv run --frozen --project tool/plane python tool/plane/run_guard.py "$OUT" --poll 30 >> "$OUT/guard.out" 2>&1; }
guard &
(
  while kill -0 $RUNPID 2>/dev/null; do
    sleep 30
    if ! powershell -NoProfile -Command "if (Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" | Where-Object { \$_.CommandLine -like '*run_guard.py*$SUB*' }) { exit 0 } else { exit 1 }"; then
      echo "$(date '+%Y-%m-%d %H:%M:%S') the guard is not running: starting it" >> "$OUT/guard.out"
      guard &
      sleep 30
    fi
  done
) &
KEEPER=$!
wait $RUNPID
RC=$?
T1=$(date +%s)
kill $SMI 2>/dev/null
{
  echo "end: $(date '+%Y-%m-%d %H:%M:%S %Z')"
  echo "exit: $RC"
  echo "wall_s: $((T1 - T0))"
  [ -f "$OUT/guard_stop.txt" ] && echo "guard: $(head -1 "$OUT/guard_stop.txt")"
} >> "$OUT/run.txt"
sleep 40
kill $KEEPER 2>/dev/null
exit $RC
