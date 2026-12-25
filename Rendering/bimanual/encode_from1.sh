#!/bin/bash
# encode_from1.sh <png_dir> <video_name>: 25 fps H.264 from frame 1 on (frame 0 holds the renderer's warm-up robot pose)
# png_dir relative to the work dir $LR (default $SW_OUT/lab_render) or absolute; writes $LR/videos/<video_name>.mp4
source "$(dirname "${BASH_SOURCE[0]}")/../../Objects/bimanual/common/env.sh"
L=${LR:-$SW_OUT/lab_render}; mkdir -p $L/videos; cd $L; d=$1; n=$2
ffmpeg -v error -y -framerate 25 -start_number 1 -i "$d/%05d.png" -c:v libx264 -crf 18 -preset slow -pix_fmt yuv420p -movflags +faststart videos/$n.mp4
echo "$n $(ffprobe -v error -count_frames -select_streams v:0 -show_entries stream=nb_read_frames -of csv=p=0 videos/$n.mp4) frames"
