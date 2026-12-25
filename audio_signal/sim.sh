#!/bin/bash
# sim.sh CONFIG.json [LOG] : run one scene config with the repository's FEM solver (String_World_Solver/FEM/build/release/cs_run).
# The run's positions go to String_World_Solver/FEM/output/output/<name>/ (x_<step>.npy, surface_faces.npy). GPU: $GPU (default 0).
A=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); FEM=${SW_FEM:-$A/../String_World_Solver/FEM}; CFG=$(realpath "$1"); N=$(basename "$CFG" .json); LOG=$(realpath -m "${2:-/dev/null}")
cd "$FEM" && rm -rf "output/output/$N" && CUDA_DEVICE_ORDER=PCI_BUS_ID CUDA_VISIBLE_DEVICES=${GPU:-0} build/release/cs_run "$CFG" > "$LOG" 2>&1 && echo "simulated $N" || { echo "FAILED $N (see $LOG)"; exit 1; }
