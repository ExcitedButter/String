#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World_Solver/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World_Solver/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/tabledrop/out" "$SW_AUDIO_OUT/tabledrop/out_phys" "$SW_FEM_OUTPUT"
# run_set.sh [SEEDS...] : simulate left / right / back for each seed (default 0 1 2), spread over GPUs 1-7
HERE=$SW_AUDIO/tabledrop; FEM=$SW_FEM
source "$SW_SOLVER/extensions_env.sh"; export CUDA_DEVICE_ORDER=PCI_BUS_ID
run(){ N=drop_$1_s$2; CFG=$(python $HERE/gen_drop.py --name $N --dir $1 --seed $2) && (cd $FEM && rm -rf $SW_FEM_OUTPUT/$N && CUDA_VISIBLE_DEVICES=$3 build/release/cs_run $CFG > $SW_AUDIO_OUT/tabledrop/out/$N.sim.log 2>&1) && echo simulated $N; }
i=0; for D in left right back; do for S in ${@:-0 1 2}; do i=$((i % 7 + 1)); run $D $S $i & done; done; wait
