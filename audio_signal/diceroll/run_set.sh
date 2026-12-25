#!/bin/bash
# run_set.sh [SEEDS...] : simulate one roll per seed (default 0..9), all at once on one GPU
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); PY=${PY:-$H/../../String_World_Solver/env/bin/python}; mkdir -p $H/out/log; CFGS=()
for S in ${@:-0 1 2 3 4 5 6 7 8 9}; do CFGS+=($($PY $H/gen_roll.py --seed $S)); done
for CFG in "${CFGS[@]}"; do bash $H/../sim.sh $CFG $H/out/log/$(basename $CFG .json).sim.log & done; wait
