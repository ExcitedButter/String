#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World_Solver/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World_Solver/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/selfdrop/out" "$SW_AUDIO_OUT/selfdrop/out_phys" "$SW_FEM_OUTPUT"
# stage_page.sh : audio ablations of the self-side drop's test clips (for out/, out_phys/, out_robot/) and a copy of the clips the
# demo page shows, renamed sd_*, into the page folder given as $1 (videos/, videos_phys/, videos_robot/).
H=$SW_AUDIO/selfdrop; P=$1
abl() { local in=$1 o=$2
  ffmpeg -y -loglevel error -i $in -c:v copy -af "volume=0" -c:a aac -b:a 192k ${o}_mute.mp4
  ffmpeg -y -loglevel error -i $in -c:v copy -af "pan=stereo|c0=0.5*c0+0.5*c1|c1=0.5*c0+0.5*c1" -c:a aac -b:a 192k ${o}_mono.mp4
  ffmpeg -y -loglevel error -i $in -c:v copy -af "pan=stereo|c0=c1|c1=c0" -c:a aac -b:a 192k ${o}_swap.mp4; }
for src in out out_phys out_robot; do mkdir -p $H/${src}_ablation; for f in $H/$src/drop_*_front.mp4; do abl $f $H/${src}_ablation/$(basename $f .mp4); done; done
[ -z "$P" ] && exit 0
declare -A DIR=([out]=videos [out_phys]=videos_phys [out_robot]=videos_robot)
for src in out out_phys out_robot; do d=$P/${DIR[$src]}
  for n in left_s0 right_s0 under_s0; do cp $H/$src/drop_${n}_front.mp4 $d/sd_${n}_front.mp4; cp $H/$src/drop_${n}_verify.mp4 $d/sd_${n}_verify.mp4
    for v in mute mono swap; do cp $H/${src}_ablation/drop_${n}_front_$v.mp4 $d/sd_${n}_front_$v.mp4; done; done; done
echo staged
