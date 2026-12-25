#!/bin/bash
# PNG sequences -> 25 fps H.264 (real time: the captures are 25 fps of simulated time). First-batch version: it encodes from
# frame 0, which holds the renderer's warm-up pose; the page videos were encoded with encode_from1.sh instead.
source "$(dirname "${BASH_SOURCE[0]}")/../../Objects/bimanual/common/env.sh"
cd ${LR:-$SW_OUT/lab_render}; mkdir -p videos
for d in png/*_close png/*_wide; do
  n=$(basename $d); c=$(ls $d | grep -c '\.png$'); [ $c -eq 0 ] && continue
  ffmpeg -v error -y -framerate 25 -pattern_type glob -i "$d/*.png" -c:v libx264 -crf 18 -preset slow -pix_fmt yuv420p -movflags +faststart videos/$n.mp4
  echo "$n  $c frames  $(du -h videos/$n.mp4 | cut -f1)"
done
