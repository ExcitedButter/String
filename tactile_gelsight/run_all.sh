#!/bin/bash
# run_all.sh [scene ...] : simulate the scenes one after another (two solver processes on one GPU slow each other about 20 times), then read them.
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); PY=${PY:-$H/../String_World_Solver/env/bin/python}; cd "$H"
for s in "${@:-pusht rope board}"; do for n in $s; do $PY scenes.py $n > /dev/null && bash ../audio_signal/sim.sh configs/gs_$n.json out/gs_$n.log && $PY read_run.py $n; done; done
