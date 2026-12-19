#!/bin/bash
# Cat's cradle with an elastic band (open loop): exact commands of the run on the page, stage 1 fd1 -> fd1r (first pick,
# opening figure) and stage 2 s2c (second pick, Opening A).    run.sh <step>   (steps below, in order; each is one stage)
# Solver: the spring build (solver_patches/springs.diff) at $SW_CS_RUN_SPRING, run in $SW_SPRING_SRC (run_sim.sh).
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T=$SW_BT/cats_cradle; P="$SW_PY"
R0=${CC_ROOT0:-$SW_OUT/cats_cradle}            # stage 1 base run fd1 (originally a separate cats_cradle/ workspace folder)
S1=$SW_OUT/render_audit/cats_cradle/sim       # stage 1 re-simulation fd1r (render audit: hand-hand overlap removed)
O=$SW_OUT/cradle_open                         # stage 2 s2c
LR=${LR:-$SW_OUT/lab_render}                  # Lab-render work dir (captures, PNGs, videos)
export CUDA_VISIBLE_DEVICES=${CUDA_VISIBLE_DEVICES-}
case "$1" in
  s1gen)    # CPU: first pick fd1 (loop on thumbs + little fingers, right index picks the left palmar string); needs the e1 reference
    mkdir -p $R0/assets/e1 $R0/runs/e1 $R0/logs; cp $T/ref/e1/meta.json $R0/assets/e1/; cp $T/ref/e1/x_2300.npy $R0/runs/e1/
    cd $T && CUDA_VISIBLE_DEVICES= PYTHONUNBUFFERED=1 $P gen_pick.py --root $R0 --name fd1 --ref e1 --ref-t 4.6 --a1 6.58 --tp 4.8 6.2 7.0 8.0 12.0 --t-end 13.0 --pull 0 --set pinky_PIP=1.5 pinky_DIP=1.3 index_MCP_FE=-0.15 middle_MCP_FE=-0.15 ring_MCP_FE=-0.15 pinky_MCP_FE=0.8 thumb_CMC_AA=-0.33 thumb_CMC_FE=0.5 --rest-len 45 --hold 1.0 --fold index_PIP=0.6 index_DIP=0.4 index_MCP_FE=0.8 --curl index_PIP=1.6 index_DIP=1.2 --E 1.5e5 --fc 8 > $R0/logs/gen_fd1.log 2>&1 ;;
  s1sim)    # GPU, ~18 min: simulate fd1
    bash $T/run_sim.sh fd1 $R0 ;;
  s1fix)    # CPU: re-pose the middle/ring fingers (no string contact) where the commanded hands overlapped, then build fd1r
    mkdir -p $S1/logs; cd $T && CUDA_VISIBLE_DEVICES= $P ns_opt.py --src fd1 --name fd1r --root $R0 > $S1/logs/ns_fd1.log 2>&1
    cd $T && CUDA_VISIBLE_DEVICES= $P cradle_resim.py --src fd1 --name fd1r --root $R0 --q $S1/assets/fd1r_nsq.npy > $S1/logs/resim_fd1r.log 2>&1 ;;
  s1resim)  # GPU, ~18 min: simulate fd1r (same string, solver settings and motion as fd1 except the re-posed fingers)
    bash $T/run_sim.sh fd1r $S1 ;;
  s2gen)    # CPU: second pick s2c from fd1r's end state (plan + exact commanded hand-hand clearance check, bake, config)
    mkdir -p $O/logs; cd $T && CUDA_VISIBLE_DEVICES= $P gen_s2.py --name s2c --De 18 -1 -4 --lead 4.5 --back 7 0 -4 --t-back 6.6 > $O/logs/gen_s2c.log 2>&1 ;;
  s2sim)    # GPU, ~29 min: simulate s2c
    bash $T/run_sim.sh s2c ;;
  truth)    # CPU: ground truth OA1-OA4 over the last 4 s, string stretch, interpenetration audits
    cd $T
    CUDA_VISIBLE_DEVICES= $P truth.py $O s2c --hold 4.0 --every 1 --json $O/logs/truth_s2c_final.json
    CUDA_VISIBLE_DEVICES= $P stretch.py $S1 fd1r --json $O/logs/stretch_fd1r.json; CUDA_VISIBLE_DEVICES= $P stretch.py $O s2c --json $O/logs/stretch_s2c.json
    CUDA_VISIBLE_DEVICES= $P audit.py $O s2c --every 1 && CUDA_VISIBLE_DEVICES= $P audit.py $S1 fd1r --every 1
    CUDA_VISIBLE_DEVICES= $P selfcheck.py $O s2c && CUDA_VISIBLE_DEVICES= $P tubecheck.py $O s2c ;;
  video)    # GL tri-view check video of fd1r -> s2c (GL/EGL-capable GPU node) -> $O/renders/
    NOTE="string: simulated FEM ribbon (drawn as 1.2 mm tube) | orange: force-controlled finger links | grey: rigid hand colliders"
    cd $SW_FEM && $P -B $T/render_cradle_open.py openA_fd1r_s2c_full $S1:fd1r $O:s2c --stride 1 "--note=$NOTE" ;;
  capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (lab_render/README.md renders and encodes it)
    n=cradle_s2c; rm -rf $LR/cap/$n
    cd $SW_FEM && CUDA_VISIBLE_DEVICES= $P -B $SW_RENDERING/capture.py --cpu --fps 25 --out $LR/cap/$n -- $T/render_cradle_open.py openA_cap $S1:fd1r $O:s2c --stride 2 --out-dir $LR/cap/$n/_out ;;
  *) echo "usage: run.sh s1gen|s1sim|s1fix|s1resim|s2gen|s2sim|truth|video|capture"; exit 1 ;;
esac
