#!/bin/bash
# run_set.sh [SEEDS...] : simulate one walk per seed (default 0 1 2), all at once on one GPU
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); PY=${PY:-$H/../../String_World_Solver/env/bin/python}; mkdir -p $H/out/log; CFGS=()
for S in ${@:-0 1 2}; do CFGS+=($($PY $H/gen_walk.py --name walk_s$S --seed $S)); done
for CFG in "${CFGS[@]}"; do bash $H/../sim.sh $CFG $H/out/log/$(basename $CFG .json).sim.log & done; wait
