#!/bin/bash
# make_clips.sh : the clips of the dice-box pair, from the two finished runs (gen_shake.py loose|fixed, then ../sim.sh).
#   out/shake_{loose,fixed}_opaque.mp4 : the SAME frames (head camera, box closed, drawn from the fixed run), different sound
#   out/shake_{loose,fixed}_cut.mp4    : near wall removed, to check what happened inside
#   out/shake_{loose,fixed}.wav, *_sound.json ; out_ablation/ : mute / mono / swap of the opaque clips
set -e; H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/../g1_common.sh; mkdir -p $H/out/log $H/out_ablation; O=$H/out
$PY $H/render_shake.py shake_fixed --gpu $GPU --out $O/_opaque.mp4 > $O/log/render_opaque.log 2>&1
$PY $H/impact_sound.py $RUNS/shake_loose --config $H/configs/shake_loose.json --out $O/shake_loose.wav --phys > $O/log/shake_loose.sound.log
$PY $H/impact_sound.py $RUNS/shake_fixed --config $H/configs/shake_fixed.json --out $O/shake_fixed.wav --phys --gain-from $O/shake_loose_sound.json > $O/log/shake_fixed.sound.log
for M in loose fixed; do
  $PY $H/render_shake.py shake_$M --cut --gpu $GPU --out $O/_cut.mp4 > $O/log/render_${M}_cut.log 2>&1
  mux $O/_opaque.mp4 $O/shake_$M.wav $O/shake_${M}_opaque.mp4; mux $O/_cut.mp4 $O/shake_$M.wav $O/shake_${M}_cut.mp4; abl $O/shake_${M}_opaque.mp4 $H/out_ablation/shake_${M}_opaque.mp4
done; rm -f $O/_opaque.mp4 $O/_cut.mp4
$PY - <<Q
import json
for m in ("loose", "fixed"):
    r = json.load(open("$O/shake_%s_sound.json" % m)); print(m, r["n_events"], "impacts,", "signal %.1f dBFS RMS" % r["signal_rms_dbfs"], r.get("events_per_wall"))
Q
