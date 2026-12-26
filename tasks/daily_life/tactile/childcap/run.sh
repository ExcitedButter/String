#!/usr/bin/env bash
set -eo pipefail
# Child-safety cap, closed loop, and its fixed-command control: exact commands of the runs on the page.
#   f5  = closed loop (strict force-only policy), hidden start seed 5
#   rr5 = c2's recorded commands replayed on seed 5 (c2 = closed loop on seed 2)
# Usage: run.sh <step>, steps below in order.
# GPU steps use the spring solver ($SW_CS_RUN_SPRING, built from String_World/solvers/FEM/extensions/bimanual/patches/springs.diff).
# Run outputs: $SW_OUT/sweep/childcap/runs/<name>/; logs: $SW_OUT/sweep/childcap/logs/.
source "$(dirname "${BASH_SOURCE[0]}")/../../../../String_World/env.sh"
T=$SW_BT/childcap; P=("$SW_PY" -B); O=$SW_OUT/sweep/childcap; L=$O/logs; mkdir -p "$L"
# Policy arguments exactly as submitted for f5 and c2 (defaults written out; --preload is overwritten by the --seed draw)
POL=(--mode closed --bottle free --strokes 8 --n-grip 1.2 --n-hold 2.5 --f-push0 1.4 --df 0.5 --f-margin 0.4 --f-fixed 1.0 --tau-on 0.02
 --rho-slip 0.55 --pull-thr 1.2 --omega 50.0 --seg-deg 9.0 --phi-lo -45.0 --phi-hi 36.0 --backlash 24.0 --K 3000.0 --fmax 6.0 --mu-f 0.8
 --mu-table 0.1 --mu-thread 0.3 --k-lift 400.0 --put 12.0 27.0 --pre-unscrew 0.0 --incr 0.005 --inner 20 --eps-v 0.0003)
QFIX="left_ring_MCP_AA+0.2,left_pinky_MCP_AA+0.2"   # render-side only: the idle left ring / little fingers opened slightly
case "$1" in
  prepare) CUDA_VISIBLE_DEVICES= "${P[@]}" "$T/run_cap_force.py" dry_f5 "${POL[@]}" --preload 1.2383581061625277 --seed 5 --dry ;;
  keys)     # CPU, ~30 s: hand key poses -> external keys.npz, checked against the committed poses
    CUDA_VISIBLE_DEVICES= "${P[@]}" "$T/keys.py" ;;
  dry)      # CPU, ~20 s each: IK, scene and command generation without the solver (rr5 needs runs/c2)
    CUDA_VISIBLE_DEVICES= "${P[@]}" "$T/run_cap_force.py" dry_f5 "${POL[@]}" --preload 1.2383581061625277 --seed 5 --dry > "$L/dry_f5.log" 2>&1
    CUDA_VISIBLE_DEVICES= "${P[@]}" "$T/replay_cap.py" dry_rr5 --seed 5 --replay-ref c2 --dry > "$L/dry_rr5.log" 2>&1 ;;
  source)   # GPU: c2, the closed-loop run on seed 2 whose commands the control replays (run_cap.py: exact moment arms)
    "${P[@]}" "$T/run_cap.py" c2 "${POL[@]}" --preload 0.7907538974171536 --seed 2 > "$L/c2.log" 2>&1
    "${P[@]}" "$T/analyze_cap.py" c2 > "$L/c2.ana.log" 2>&1 ;;
  closed)   # GPU, ~1.8 h on one H200 (6452 s wall): the page's closed-loop run
    "${P[@]}" "$T/run_cap_force.py" f5 "${POL[@]}" --preload 1.2383581061625277 --seed 5 > "$L/f5.log" 2>&1
    "${P[@]}" "$T/analyze_cap.py" f5 > "$L/f5.ana.log" 2>&1 ;;
  open)     # GPU, ~1.4 h: c2's commands replayed frame by frame on seed 5, same solver segments, no feedback
    "${P[@]}" "$T/replay_cap.py" rr5 --seed 5 --replay-ref c2 > "$L/rr5.log" 2>&1
    "${P[@]}" "$T/analyze_cap.py" rr5 > "$L/rr5.ana.log" 2>&1 ;;
  truth)    # CPU: ground truth from the simulated vertices (analysis.json, truth.npz, coord_outcome.json in runs/<name>)
    for n in f5 rr5; do "${P[@]}" "$T/analyze_cap.py" "$n" > "$L/$n.ana.log" 2>&1; "${P[@]}" "$T/coord_completed.py" "$n"; done ;;
  audit)    # CPU: per-frame interpenetration check of the geometry as the fixed renderer draws it (--mode flex + the same --qfix);
            # writes <out>.json / <out>.txt
    d=$SW_OUT/render_audit/childcap; mkdir -p "$d"
    for n in f5 rr5; do "${P[@]}" "$T/audit_cap.py" "$n" "$d/${n}_flexspread" --every 8 --mode flex --qfix "$QFIX" > "$d/${n}_flexspread.log" 2>&1; done ;;
  *) echo "usage: run.sh prepare|keys|dry|source|closed|open|truth|audit"; exit 1 ;;
esac
