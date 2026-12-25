#!/bin/bash
# make_clips.sh [NAME ...] : the clips of the finished roll_* runs (run_set.sh). Default: every config.
#   out/NAME_opaque.mp4 head camera, the closed tin (the same frames in every clip) + binaural sound
#   out/NAME_cut.mp4    near wall removed, the die with its caps and the number shown printed + the same sound
#   out/NAME.wav, NAME_sound.json ; out/ref_face<N>.wav reference taps of the six caps ; out/labels.json
#   out_ablation/NAME_opaque_{mute,mono,swap}.mp4
set -e; H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/../g1_common.sh; mkdir -p $H/out/log $H/out_ablation; O=$H/out
N=("$@"); [ ${#N[@]} = 0 ] && N=($(ls $H/configs | sed 's/\.json$//'))
$PY $H/render_roll.py ${N[0]} --stance-only --gpu $GPU --out x > $O/log/stance.log 2>&1
for n in "${N[@]}"; do $PY $H/roll_sound.py $RUNS/$n --config $H/configs/$n.json --out $O/$n.wav > $O/log/$n.sound.log 2>&1 & done; wait
$PY $H/roll_sound.py --refs --config $H/configs/${N[0]}.json --out $O/ref.wav > $O/log/refs.log
$PY $H/render_roll.py ${N[0]} --gpu $GPU --out $O/_opaque.mp4 > $O/log/opaque.render.log 2>&1
for n in "${N[@]}"; do
  $PY $H/render_roll.py $n --cut --gpu $GPU --out $O/_cut.mp4 > $O/log/${n}_cut.render.log 2>&1
  mux $O/_opaque.mp4 $O/$n.wav $O/${n}_opaque.mp4; mux $O/_cut.mp4 $O/$n.wav $O/${n}_cut.mp4; abl $O/${n}_opaque.mp4 $H/out_ablation/${n}_opaque.mp4; echo "clips $n"
done; rm -f $O/_opaque.mp4 $O/_cut.mp4
$PY - <<Q
import json, glob, os
out = []
for f in sorted(glob.glob("$O/roll_s*_sound.json"), key=lambda p: int(os.path.basename(p)[6:-11])):
    r = json.load(open(f)); n = os.path.basename(f)[:-11]; late = [e for e in r["flat_landings_after_shake"] if e["t"] > r["jolts_s"][0]]
    out.append(dict(file=n + ".wav", video=n + "_opaque.mp4", verify_video=n + "_cut.mp4", number_shown=r["number_shown"], face_down=r["face_down"], cap_down=r["cap_down"], jolts_s=r["jolts_s"],
                    flat_landings_after_first_jolt=len(late), faces_landed_on_after_first_jolt=sorted({e["face"] for e in late}), contact_ms_after_first_jolt=[e["contact_ms"] for e in late[:6]]))
    print(n, "shows", r["number_shown"], "| down:", r["face_down"], r["cap_down"], "| flat landings after the first jolt:", len(late), "on faces", sorted({e["face"] for e in late}))
caps = json.load(open("$H/configs/" + out[0]["file"][:-4] + ".json"))["_shake"]["caps"]
json.dump(dict(question="which number does the die show?", rule="the last flat landings are on the face that is down; the number shown is 7 minus that face", caps=caps, references=["ref_face%d.wav" % i for i in range(1, 7)], clips=out), open("$O/labels.json", "w"), indent=1)
Q
