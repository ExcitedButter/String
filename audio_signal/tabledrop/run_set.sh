#!/bin/bash
# run_set.sh [SEEDS...] : simulate left / right / back for each seed (default 0 1 2), spread over GPUs 1-7
HERE=/home/ubuntu/av_eval/string_world_audio/tabledrop; FEM=/home/ubuntu/String_World/String_World_Solver/FEM
source /home/ubuntu/String_World/String_World_Solver/env_local.sh; export CUDA_DEVICE_ORDER=PCI_BUS_ID
run(){ N=drop_$1_s$2; CFG=$(python $HERE/gen_drop.py --name $N --dir $1 --seed $2) && (cd $FEM && rm -rf output/output/$N && CUDA_VISIBLE_DEVICES=$3 build/release/cs_run $CFG > $HERE/out/$N.sim.log 2>&1) && echo simulated $N; }
i=0; for D in left right back; do for S in ${@:-0 1 2}; do i=$((i % 7 + 1)); run $D $S $i & done; done; wait
