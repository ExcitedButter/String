#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/out" "$SW_AUDIO_OUT/out_phys" "$SW_FEM_OUTPUT"
# make_ablations.sh : audio ablations of the test clips (video stream copied untouched).
#   NAME_mute.mp4  silent audio track        -> answers should fall to chance
#   NAME_mono.mp4  both ears get (L + R) / 2 -> what happened and when survive, left/right is gone
#   NAME_swap.mp4  left and right exchanged  -> left/right answers should flip, detection should not change
# Written next to each scene's clips in <scene>/out_ablation/, with ablations.json (expected answer per variant).
#   SRC=out_phys bash make_ablations.sh    the same for the physically based audio: <scene>/out_phys/ -> <scene>/out_phys_ablation/
HERE=$SW_AUDIO_OUT; SRC=${SRC:-out}; if [ $SRC = out ]; then DST=out_ablation; else DST=${SRC}_ablation; fi
source "$SW_SOLVER/extensions_env.sh"
abl() { # scene clip
  local d=$HERE/$1/$DST; mkdir -p $d; local in=$HERE/$1/$SRC/$2.mp4
  ffmpeg -y -loglevel error -i $in -c:v copy -af "volume=0" -c:a aac -b:a 192k $d/$2_mute.mp4
  ffmpeg -y -loglevel error -i $in -c:v copy -af "pan=stereo|c0=0.5*c0+0.5*c1|c1=0.5*c0+0.5*c1" -c:a aac -b:a 192k $d/$2_mono.mp4
  ffmpeg -y -loglevel error -i $in -c:v copy -af "pan=stereo|c0=c1|c1=c0" -c:a aac -b:a 192k $d/$2_swap.mp4
}
for c in shake_loose_opaque shake_fixed_opaque; do abl shakebox $c; done
for c in bb_az120_view bb_az180_view bb_az240_view; do abl basketball/audio $c; done
for f in $HERE/tabledrop/out/drop_*_front.mp4; do abl tabledrop $(basename $f .mp4); done
for f in $HERE/clutter/out/acc_*_front.mp4; do abl clutter $(basename $f .mp4); done
python - <<'P'
import json, glob, os
H = os.environ["SW_AUDIO_OUT"]; out = []
def add(scene, clip, orig, swap, mono):
    out.append(dict(scene=scene, clip=clip, expected={"original": orig, "mute": "chance (no information)", "mono": mono, "swap": swap}))
add("shakebox", "shake_loose_opaque", "loose parts", "loose parts (unchanged)", "loose parts (unchanged)")
add("shakebox", "shake_fixed_opaque", "fixed counterweight", "fixed counterweight (unchanged)", "fixed counterweight (unchanged)")
for az in (120, 180, 240): add("basketball", f"bb_az{az}_view", f"{az} deg", f"{360 - az} deg (mirrored)", "a ball is being dribbled; side unknown")
M = {"left": "right", "right": "left", "back": "back"}
for f in sorted(glob.glob(f"{H}/tabledrop/out/drop_*_front.mp4")):
    c = os.path.basename(f)[:-4]; d = c.split("_")[1]; add("tabledrop", c, d, M[d] + (" (mirrored)" if d != "back" else " (unchanged)"), "it fell and bounced away; side unknown (back: still approaching)")
N = {"L": "left", "R": "right", "F": "far"}; S = {"L": "right", "R": "left", "F": "far"}
for f in sorted(glob.glob(f"{H}/clutter/out/acc_*_front.mp4")):
    c = os.path.basename(f)[:-4]; last = c.split("_")[1][-1]; add("clutter", c, N[last], S[last] + (" (mirrored; far stays near the middle)" if last != "F" else " (near the middle either way)"), "three accidents heard; place unknown")
json.dump(out, open(f"{H}/ablations.json", "w"), indent=1); print(len(out), "clips x 3 ablations")
P
