#!/bin/bash
# make_pair.sh [TAG] [GPU] [gen_shake args...] : one matched pair of clips, loose parts vs fixed counterweight.
#   out/TAG_loose_opaque.mp4 / out/TAG_fixed_opaque.mp4 : the SAME rendered frames (box only, from the fixed run), different sound
#   out/TAG_{loose,fixed}_cut.mp4                       : front wall removed, to check what happened inside
#   out/TAG_{loose,fixed}.wav, *_sound.json             : stereo sound and the impact list
set -e
TAG=${1:-shake}; GPU=${2:-1}; shift || true; shift || true
HERE=/home/ubuntu/av_eval/string_world_audio/shakebox
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
export CUDA_DEVICE_ORDER=PCI_BUS_ID CUDA_VISIBLE_DEVICES=$GPU EGL_DEVICE=$GPU
FEM=/home/ubuntu/String_World/String_World_Solver/FEM; mkdir -p $HERE/out
for M in loose fixed; do
  CFG=$(python $HERE/gen_shake.py $M --name ${TAG}_$M "$@")
  (cd $FEM && rm -rf output/output/${TAG}_$M && build/release/cs_run $CFG > $HERE/out/${TAG}_$M.sim.log 2>&1)
done
python $HERE/impact_sound.py $FEM/output/output/${TAG}_loose --config $HERE/configs/${TAG}_loose.json --out $HERE/out/${TAG}_loose.wav > $HERE/out/${TAG}_loose.sound.log
python $HERE/impact_sound.py $FEM/output/output/${TAG}_fixed --config $HERE/configs/${TAG}_fixed.json --out $HERE/out/${TAG}_fixed.wav \
  --gain-from $HERE/out/${TAG}_loose_sound.json > $HERE/out/${TAG}_fixed.sound.log
R() { (cd $FEM && python tool/render_run_npy.py --run output/output/$1 --config $HERE/configs/$1.json --out $2 --up z --cam-pos 0.0 -0.12 0.42 \
      --cam-target 0 0.3 0.3 --fov 35 --size 960 540 --every 20 --fps 50 "${@:3}" > $HERE/out/$1.render.log 2>&1); }
R ${TAG}_fixed $HERE/out/${TAG}_opaque_silent.mp4
for M in loose fixed; do
  R ${TAG}_$M $HERE/out/${TAG}_${M}_cut_silent.mp4 --cut "y<0.27"
  ffmpeg -y -loglevel error -i $HERE/out/${TAG}_opaque_silent.mp4 -i $HERE/out/${TAG}_$M.wav -c:v copy -c:a aac -b:a 192k $HERE/out/${TAG}_${M}_opaque.mp4
  ffmpeg -y -loglevel error -i $HERE/out/${TAG}_${M}_cut_silent.mp4 -i $HERE/out/${TAG}_$M.wav -c:v copy -c:a aac -b:a 192k $HERE/out/${TAG}_${M}_cut.mp4
  rm $HERE/out/${TAG}_${M}_cut_silent.mp4
done
rm $HERE/out/${TAG}_opaque_silent.mp4
python - <<P
import json
for m in ("loose", "fixed"):
    r = json.load(open("$HERE/out/${TAG}_%s_sound.json" % m)); print(m, r["n_events"], "impacts,", "signal %.1f dBFS RMS" % r["signal_rms_dbfs"], r["events_per_wall"])
P
