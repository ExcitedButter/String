#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/physaudio/out" "$SW_AUDIO_OUT/physaudio/out_phys" "$SW_FEM_OUTPUT"
# Put the out_phys/ audio under the existing videos (video stream copied, so the frames stay identical).   bash mux_phys.sh
R=$SW_AUDIO_OUT
mux() { d=$(ffprobe -loglevel error -select_streams v -show_entries stream=duration -of csv=p=0 "$1"); ffmpeg -y -loglevel error -i "$1" -i "$2" -map 0:v -map 1:a -c:v copy -af "apad=whole_dur=$d" -c:a aac -b:a 192k "$3"; }   # audio padded to the video length: no frame is dropped
for w in $R/tabledrop/out_phys/drop_*.wav; do n=$(basename $w .wav); for v in front verify; do mux $R/tabledrop/out/${n}_$v.mp4 $w $R/tabledrop/out_phys/${n}_$v.mp4; done; done
for w in $R/clutter/out_phys/acc_*.wav; do n=$(basename $w .wav); for v in front verify; do mux $R/clutter/out/${n}_$v.mp4 $w $R/clutter/out_phys/${n}_$v.mp4; done; done
for a in 120 180 240; do mux $R/basketball/audio/out/bb_az${a}_view.mp4 $R/basketball/audio/out_phys/bb_az$a.wav $R/basketball/audio/out_phys/bb_az${a}_view.mp4; done
for m in loose fixed; do for v in opaque cut; do mux $R/shakebox/out/shake_${m}_$v.mp4 $R/shakebox/out_phys/shake_$m.wav $R/shakebox/out_phys/shake_${m}_$v.mp4; done; done
