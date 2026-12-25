#!/bin/bash
# run_set.sh [SEEDS...] : simulate left / right / under for each seed (default 0 1 2), all at once on one GPU
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); PY=${PY:-$H/../../String_World_Solver/env/bin/python}; mkdir -p $H/out/log; CFGS=()
for D in left right under; do for S in ${@:-0 1 2}; do CFGS+=($($PY $H/gen_drop.py --name drop_${D}_s$S --dir $D --seed $S)); done; done      # the shared assets are written one run at a time
for CFG in "${CFGS[@]}"; do bash $H/../sim.sh $CFG $H/out/log/$(basename $CFG .json).sim.log & done; wait
