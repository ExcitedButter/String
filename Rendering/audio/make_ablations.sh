#!/bin/bash
# Create three audio controls per clip and write their expected answers.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../../String_World/extensions_env.sh"
source "$here/stereo.sh"
case "${SRC:-out}" in
    out|out_phys|out_robot) export SRC="${SRC:-out}";;
    *) export SRC=out;;
esac
if [[ $SRC == out ]]; then dst=out_ablation; else dst="${SRC}_ablation"; fi
for task in shakebox basketball/audio tabledrop clutter; do
    case "$task" in
        shakebox) names=(shake_loose_opaque shake_fixed_opaque);;
        basketball/audio) names=(bb_az120_view bb_az180_view bb_az240_view);;
        tabledrop) names=('drop_*_front');;
        clutter) names=('acc_*_front');;
    esac
    input="$SW_AUDIO_OUT/$task/$SRC"
    for name in "${names[@]}"; do
        for movie in "$input"/$name.mp4; do
            stereo_controls "$movie" "$SW_AUDIO_OUT/$task/$dst"
        done
    done
done
"$SW_PY" - <<'P'
import json, glob, os
H = os.environ["SW_AUDIO_OUT"]; src = os.environ["SRC"]; out = []
def add(scene, clip, orig, swap, mono):
    out.append(dict(scene=scene, clip=clip, expected={"original": orig, "mute": "chance (no information)", "mono": mono, "swap": swap}))
add("shakebox", "shake_loose_opaque", "loose parts", "loose parts (unchanged)", "loose parts (unchanged)")
add("shakebox", "shake_fixed_opaque", "fixed counterweight", "fixed counterweight (unchanged)", "fixed counterweight (unchanged)")
for az in (120, 180, 240): add("basketball", f"bb_az{az}_view", f"{az} deg", f"{360 - az} deg (mirrored)", "a ball is being dribbled; side unknown")
M = {"left": "right", "right": "left", "back": "back"}
for f in sorted(glob.glob(f"{H}/tabledrop/{src}/drop_*_front.mp4")):
    c = os.path.basename(f)[:-4]; d = c.split("_")[1]; add("tabledrop", c, d, M[d] + (" (mirrored)" if d != "back" else " (unchanged)"), "it fell and bounced away; side unknown (back: still approaching)")
N = {"L": "left", "R": "right", "F": "far"}; S = {"L": "right", "R": "left", "F": "far"}
for f in sorted(glob.glob(f"{H}/clutter/{src}/acc_*_front.mp4")):
    c = os.path.basename(f)[:-4]; last = c.split("_")[1][-1]; add("clutter", c, N[last], S[last] + (" (mirrored; far stays near the middle)" if last != "F" else " (near the middle either way)"), "three accidents heard; place unknown")
json.dump(out, open(f"{H}/ablations.json", "w"), indent=1); print(len(out), "clips x 3 ablations")
P
