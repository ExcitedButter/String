#!/bin/bash
# run_set.sh : the six orders of the three accidents (L = left, R = right, F = far; acc_LFR = left first, right last), one GPU each
HERE=/home/ubuntu/av_eval/string_world_audio/clutter; FEM=/home/ubuntu/String_World/String_World_Solver/FEM
source /home/ubuntu/String_World/String_World_Solver/env_local.sh; export CUDA_DEVICE_ORDER=PCI_BUS_ID
run(){ N=acc_$1; CFG=$(python $HERE/gen_clutter.py --name $N --order $2) && (cd $FEM && rm -rf output/output/$N && CUDA_VISIBLE_DEVICES=$3 build/release/cs_run $CFG > $HERE/out/$N.sim.log 2>&1) && echo simulated $N; }
run LRF left,right,far 1 & run LFR left,far,right 2 & run RLF right,left,far 3 & run RFL right,far,left 4 & run FLR far,left,right 5 & run FRL far,right,left 6 & wait
