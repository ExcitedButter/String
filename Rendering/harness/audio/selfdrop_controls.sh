#!/bin/bash
# Create listening controls outside the checkout. Optionally stage seed 0 in a page folder.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
here="$SW_REPO/tasks/daily_life/selfdrop"
source "$SW_REPO/Rendering/harness/audio/stereo.sh"
base="$SW_OUT/selfdrop"
declare -A pages=([out]=videos [out_phys]=videos_phys [out_robot]=videos_robot)
shopt -s nullglob
for group in out out_phys out_robot; do
    input="$base/$group"
    clips=("$input"/drop_*_front.mp4)
    if (( ! ${#clips[@]} )); then
        input="$here/$group"
        clips=("$input"/drop_*_front.mp4)
    fi
    controls="$base/${group}_ablation"
    for movie in "${clips[@]}"; do stereo_controls "$movie" "$controls"; done
    if [[ -n ${1:-} ]]; then
        dest="$1/${pages[$group]}"
        mkdir -p "$dest"
        for id in left_s0 right_s0 under_s0; do
            for view in front verify; do
                cp "$input/drop_${id}_$view.mp4" "$dest/sd_${id}_$view.mp4"
            done
            for control in mute mono swap; do
                cp "$controls/drop_${id}_front_$control.mp4" "$dest/sd_${id}_front_$control.mp4"
            done
        done
    fi
done
