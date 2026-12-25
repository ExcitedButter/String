#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World_Solver/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World_Solver/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/tabledrop/out" "$SW_AUDIO_OUT/tabledrop/out_phys" "$SW_FEM_OUTPUT"
# render_drop.sh : front view rendered ONCE (from drop_left_s0; until it drops behind the table the ball moves the same in every
# run, and afterwards it is hidden) and muxed with each run's binaural track -> out/NAME_front.mp4 (identical video streams);
# side view of every run with the same track -> out/NAME_verify.mp4, to verify where the ball went.
HERE=$SW_AUDIO/tabledrop
source "$SW_SOLVER/extensions_env.sh"
python $HERE/render_scene.py drop_left_s0 --view front --out $SW_AUDIO_OUT/tabledrop/out/front_silent.mp4 --gpu 1 > $SW_AUDIO_OUT/tabledrop/out/render_front.log 2>&1 || echo "FRONT RENDER FAILED"
i=0
for CFG in $HERE/configs/drop_*_s*.json; do
  N=$(basename $CFG .json); i=$((i % 7 + 1))
  ( python $HERE/render_scene.py $N --view top --out $SW_AUDIO_OUT/tabledrop/out/${N}_side_silent.mp4 --gpu $i --label "$N" > $SW_AUDIO_OUT/tabledrop/out/${N}_render.log 2>&1 \
    && ffmpeg -y -loglevel error -i $SW_AUDIO_OUT/tabledrop/out/${N}_side_silent.mp4 -i $SW_AUDIO_OUT/tabledrop/out/$N.wav -c:v copy -c:a aac -b:a 192k $SW_AUDIO_OUT/tabledrop/out/${N}_verify.mp4 \
    && ffmpeg -y -loglevel error -i $SW_AUDIO_OUT/tabledrop/out/front_silent.mp4 -i $SW_AUDIO_OUT/tabledrop/out/$N.wav -c:v copy -c:a aac -b:a 192k $SW_AUDIO_OUT/tabledrop/out/${N}_front.mp4 \
    && rm $SW_AUDIO_OUT/tabledrop/out/${N}_side_silent.mp4 $SW_AUDIO_OUT/tabledrop/out/${N}_render.log && echo rendered $N || echo "RENDER FAILED $N" ) &
done; wait
rm -f $SW_AUDIO_OUT/tabledrop/out/front_silent.mp4 $SW_AUDIO_OUT/tabledrop/out/render_front.log
