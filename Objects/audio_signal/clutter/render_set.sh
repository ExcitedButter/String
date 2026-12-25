#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World_Solver/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World_Solver/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/clutter/out" "$SW_AUDIO_OUT/clutter/out_phys" "$SW_FEM_OUTPUT"
# render_set.sh : the head camera's clip rendered ONCE (from acc_LFR: nothing that differs between orders is ever in its picture, and
# the end state is the same) and muxed with each run's binaural track -> out/NAME_front.mp4 (identical video streams);
# out/NAME_verify.mp4: the whole table all the time, to see which block fell when.
HERE=$SW_AUDIO/clutter
source "$SW_SOLVER/extensions_env.sh"
python $HERE/render_clutter.py acc_LFR --view front --out $SW_AUDIO_OUT/clutter/out/front_silent.mp4 --gpu 7 > $SW_AUDIO_OUT/clutter/out/render_front.log 2>&1 || echo "FRONT RENDER FAILED"
i=0
for CFG in $HERE/configs/acc_*.json; do
  N=$(basename $CFG .json); i=$((i % 6 + 1))
  ( python $HERE/render_clutter.py $N --view verify --out $SW_AUDIO_OUT/clutter/out/${N}_verify_silent.mp4 --gpu $i > $SW_AUDIO_OUT/clutter/out/${N}_render.log 2>&1 \
    && ffmpeg -y -loglevel error -i $SW_AUDIO_OUT/clutter/out/${N}_verify_silent.mp4 -i $SW_AUDIO_OUT/clutter/out/$N.wav -c:v copy -c:a aac -b:a 192k $SW_AUDIO_OUT/clutter/out/${N}_verify.mp4 \
    && ffmpeg -y -loglevel error -i $SW_AUDIO_OUT/clutter/out/front_silent.mp4 -i $SW_AUDIO_OUT/clutter/out/$N.wav -c:v copy -c:a aac -b:a 192k $SW_AUDIO_OUT/clutter/out/${N}_front.mp4 \
    && rm $SW_AUDIO_OUT/clutter/out/${N}_verify_silent.mp4 $SW_AUDIO_OUT/clutter/out/${N}_render.log && echo rendered $N || echo "RENDER FAILED $N" ) &
done; wait
rm -f $SW_AUDIO_OUT/clutter/out/front_silent.mp4 $SW_AUDIO_OUT/clutter/out/render_front.log
