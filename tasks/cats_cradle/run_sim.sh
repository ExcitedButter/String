#!/bin/bash
# run_sim.sh <name> [root] : run the spring-build FEM solver (solver_patches/springs.diff) on <root>/configs/<name>.json; log <root>/logs/<name>.log
# root default $SW_OUT/cradle_open (stage 2, s2c). Stage 1 used the same command with root $SW_OUT/render_audit/cats_cradle/sim (fd1r)
# and the cats_cradle root (fd1, gen_pick.py --root).
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
n=$1; O=${2:-$SW_OUT/cradle_open}; mkdir -p $O/logs
echo "host $(hostname) gpu ${CUDA_VISIBLE_DEVICES:-} start $(date -u)" > $O/logs/$n.log
rm -rf $O/runs/$n; cd $SW_SPRING_SRC && timeout 7200 $SW_CS_RUN_SPRING $O/configs/$n.json >> $O/logs/$n.log 2>&1; rc=$?
echo "$n exit=$rc $(date -u)" >> $O/logs/$n.log; exit $rc
