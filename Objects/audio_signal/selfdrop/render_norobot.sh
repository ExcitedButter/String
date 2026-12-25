#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World_Solver/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World_Solver/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/selfdrop/out" "$SW_AUDIO_OUT/selfdrop/out_phys" "$SW_FEM_OUTPUT"
# render_norobot.sh : the self-side drop without the robot (the hand is the blue marker block), for comparison:
#   out_phys/  with the physically based audio,  out/  with the first version's audio (assumed modes, no room).
H=$SW_AUDIO/selfdrop; source "$SW_SOLVER/extensions_env.sh"
GPUS=(${GPUS:-1 2}); JOBS=${JOBS:-4}; k=0; O=$SW_AUDIO_OUT/selfdrop/out_norobot_tmp; mkdir -p $O
mux() { d=$(ffprobe -loglevel error -select_streams v -show_entries stream=duration -of csv=p=0 "$1"); ffmpeg -y -loglevel error -i "$1" -i "$2" -map 0:v -map 1:a -c:v copy -af "apad=whole_dur=$d" -c:a aac -b:a 192k "$3"; }
run() { local log=$1; shift; while [ $(jobs -rp | wc -l) -ge $JOBS ]; do sleep 2; done; local g=${GPUS[$((k % ${#GPUS[@]}))]}; k=$((k + 1)); ( "$@" --gpu $g > $log 2>&1 && echo "ok $(basename $log .log)" || echo "FAILED $(basename $log .log)" ) & }
run $O/front.log python $H/render_scene.py drop_left_s0 --view front --out $O/front.mp4
for f in $SW_AUDIO_OUT/selfdrop/out_phys/drop_*.wav; do n=$(basename $f .wav); run $O/$n.log python $H/render_scene.py $n --view top --label "$n" --out $O/${n}_verify.mp4; done
wait
for f in $SW_AUDIO_OUT/selfdrop/out_phys/drop_*.wav; do n=$(basename $f .wav)
  mux $O/front.mp4 $f $SW_AUDIO_OUT/selfdrop/out_phys/${n}_front.mp4; mux $O/${n}_verify.mp4 $f $SW_AUDIO_OUT/selfdrop/out_phys/${n}_verify.mp4
  mux $O/front.mp4 $SW_AUDIO_OUT/selfdrop/out/$n.wav $SW_AUDIO_OUT/selfdrop/out/${n}_front.mp4; mux $O/${n}_verify.mp4 $SW_AUDIO_OUT/selfdrop/out/$n.wav $SW_AUDIO_OUT/selfdrop/out/${n}_verify.mp4; done
echo "done: $(ls $SW_AUDIO_OUT/selfdrop/out_phys/*.mp4 | wc -l) + $(ls $SW_AUDIO_OUT/selfdrop/out/*.mp4 | wc -l) videos"
