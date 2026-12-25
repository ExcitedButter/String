#!/bin/bash
# wait_runs.sh CONFIG.json ... : return once every config's run has written its last step
A=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); R=$A/../String_World_Solver/FEM/output/output
for C in "$@"; do N=$(basename $C .json); F=$(grep -o '"frames": [0-9]*' $C | head -1 | grep -o '[0-9]*$'); until [ -f $R/$N/x_$F.npy ]; do sleep 20; done; done; sleep 5
