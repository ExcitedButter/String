#!/bin/bash
# run_set.sh : the six orders of the three accidents (L = left, R = right, F = far; acc_LFR = left first, right last), all at once on one GPU
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); PY=${PY:-$H/../../String_World_Solver/env/bin/python}; mkdir -p $H/out/log; CFGS=()
for O in LRF:left,right,far LFR:left,far,right RLF:right,left,far RFL:right,far,left FLR:far,left,right FRL:far,right,left; do CFGS+=($($PY $H/gen_clutter.py --name acc_${O%%:*} --order ${O##*:})); done
for CFG in "${CFGS[@]}"; do bash $H/../sim.sh $CFG $H/out/log/$(basename $CFG .json).sim.log & done; wait
