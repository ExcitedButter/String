#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/robot/out" "$SW_AUDIO_OUT/robot/out_phys" "$SW_FEM_OUTPUT"
# render_all.sh : every scene's videos again with the robot drawn in (two YAM arms with Sharpa hands), with the out_phys/ audio.
#   -> <scene>/out_robot/ (same file names as out/ and out_phys/). Test clips that must be identical are rendered once and shared.
#   GPUS="1 2" JOBS=4 bash robot/render_all.sh
R=$SW_AUDIO_OUT; source "$SW_SOLVER/env.sh"
GPUS=(${GPUS:-1 2}); JOBS=${JOBS:-4}; k=0
mux() { d=$(ffprobe -loglevel error -select_streams v -show_entries stream=duration -of csv=p=0 "$1"); ffmpeg -y -loglevel error -i "$1" -i "$2" -map 0:v -map 1:a -c:v copy -af "apad=whole_dur=$d" -c:a aac -b:a 192k "$3"; }
run() { # log, command...
  local log=$1; shift; while [ $(jobs -rp | wc -l) -ge $JOBS ]; do sleep 2; done
  local g=${GPUS[$((k % ${#GPUS[@]}))]}; k=$((k + 1)); ( "$@" --gpu $g > $log 2>&1 && echo "ok $(basename $log .log)" || echo "FAILED $(basename $log .log)" ) &
}
for s in tabledrop clutter shakebox basketball/audio; do mkdir -p $R/$s/out_robot/tmp; done
T=$R/tabledrop/out_robot; C=$R/clutter/out_robot; S=$R/shakebox/out_robot; B=$R/basketball/audio/out_robot
run $T/tmp/front.log python $SW_REPO/Rendering/harness/audio/scenes/tabledrop.py drop_left_s0 --view front --robot --out $T/tmp/front.mp4
for f in $R/tabledrop/out_phys/drop_*.wav; do n=$(basename $f .wav); run $T/tmp/$n.log python $SW_REPO/Rendering/harness/audio/scenes/tabledrop.py $n --view top --robot --label "$n" --out $T/tmp/${n}_verify.mp4; done
run $C/tmp/front.log python $SW_REPO/Rendering/harness/audio/scenes/clutter.py acc_LFR --view front --robot --out $C/tmp/front.mp4
for f in $R/clutter/out_phys/acc_*.wav; do n=$(basename $f .wav); run $C/tmp/$n.log python $SW_REPO/Rendering/harness/audio/scenes/clutter.py $n --view verify --robot --out $C/tmp/${n}_verify.mp4; done
run $S/tmp/opaque.log python $SW_REPO/Rendering/harness/audio/scenes/shakebox.py shake_fixed --robot --out $S/tmp/opaque.mp4
for m in loose fixed; do run $S/tmp/cut_$m.log python $SW_REPO/Rendering/harness/audio/scenes/shakebox.py shake_$m --robot --cut --out $S/tmp/shake_${m}_cut.mp4; done
for a in 120 180 240; do run $B/tmp/bb$a.log python $SW_REPO/Rendering/harness/audio/scenes/basketball.py bb $a --robot --out $B/tmp/bb_az${a}_view.mp4; done
wait
for f in $R/tabledrop/out_phys/drop_*.wav; do n=$(basename $f .wav); mux $T/tmp/front.mp4 $f $T/${n}_front.mp4; mux $T/tmp/${n}_verify.mp4 $f $T/${n}_verify.mp4; done
for f in $R/clutter/out_phys/acc_*.wav; do n=$(basename $f .wav); mux $C/tmp/front.mp4 $f $C/${n}_front.mp4; mux $C/tmp/${n}_verify.mp4 $f $C/${n}_verify.mp4; done
for m in loose fixed; do mux $S/tmp/opaque.mp4 $R/shakebox/out_phys/shake_$m.wav $S/shake_${m}_opaque.mp4; mux $S/tmp/shake_${m}_cut.mp4 $R/shakebox/out_phys/shake_$m.wav $S/shake_${m}_cut.mp4; done
for a in 120 180 240; do mux $B/tmp/bb_az${a}_view.mp4 $R/basketball/audio/out_phys/bb_az$a.wav $B/bb_az${a}_view.mp4; done
cp $R/tabledrop/out_phys/labels.json $T/; cp $R/clutter/out_phys/labels.json $C/; cp $R/basketball/audio/out_phys/bb_labels.json $B/; cp $R/shakebox/out_phys/*_sound.json $S/
grep -h "^wrote" $R/*/out_robot/tmp/*.log | sed 's|.*/out_robot/tmp/||' > $R/robot/ik_report.txt; echo "done: $(ls $R/*/out_robot/*.mp4 | wc -l) videos"
