#!/usr/bin/env bash
set -eo pipefail
# Card table: two cards stood into an A-frame on the table (closed loop) and its open-loop control -- exact commands of the
# run on the page (f0_c7u_hg45) and of the control (f0_o5u_hg45).    run.sh <step>   (steps below, in order)
# GPU steps need the contact-checkpoint solver (String_World/solvers/FEM/extensions/bimanual/patches/springs.diff + ckpt.diff) at $SW_CS_RUN_CKPT
# (default $SW_OUT/cardpyr_table/cs_run_ckpt). Video steps need a GL/EGL-capable GPU node (EGL_DEVICE selects the device).
source "$(dirname "${BASH_SOURCE[0]}")/../../../../String_World/env.sh"
T=$SW_BT/cardtable; P=("$SW_PY" -B)
# The page's pair was simulated into the render-audit layout; unset CPT_ROOT to write to $SW_OUT/cardpyr_table instead.
export CPT_ROOT=${CPT_ROOT:-$SW_OUT/render_audit/cardpyr_table/sim}; mkdir -p "$CPT_ROOT/logs"; L=$CPT_ROOT/logs
COMMON=(--ops f0 --lean-comp 3.0 --du 0.8 --hg 4.5)          # unknown start: each card lies 8 mm off its assumed place
case "$1" in
  dry)      # CPU: IK of the whole commanded motion + clearance of hands vs table / cards, no solver (about 4 min each)
    CUDA_VISIBLE_DEVICES= "${P[@]}" "$T/cpt_build.py" dry_f0_c7u_hg45 "${COMMON[@]}" --mode closed --lean-tactile 0 --dry > "$L/dry_f0_c7u_hg45.log" 2>&1
    CUDA_VISIBLE_DEVICES= "${P[@]}" "$T/cpt_build.py" dry_f0_o5u_hg45 "${COMMON[@]}" --mode open --dry > "$L/dry_f0_o5u_hg45.log" 2>&1
    "${P[@]}" "$T/dryrep.py" dry_f0_c7u_hg45; "${P[@]}" "$T/dryrep.py" dry_f0_o5u_hg45 ;;
  closed)   # GPU, ~2.3 h on one H200: tactile lowering until the fingertips feel the table, nominal lean, release, 3 s watch
    "${P[@]}" "$T/cpt_build.py" f0_c7u_hg45 "${COMMON[@]}" --mode closed --lean-tactile 0 > "$L/f0_c7u_hg45.log" 2>&1
    "${P[@]}" "$T/cp_analyze.py" f0_c7u_hg45 > "$L/f0_c7u_hg45_analysis.txt" 2>&1 ;;
  open)     # GPU, ~2.1 h: the open-loop control lowers by the nominal 8 mm (fixed depth), same lean / release / watch
    "${P[@]}" "$T/cpt_build.py" f0_o5u_hg45 "${COMMON[@]}" --mode open > "$L/f0_o5u_hg45.log" 2>&1
    "${P[@]}" "$T/cp_analyze.py" f0_o5u_hg45 > "$L/f0_o5u_hg45_analysis.txt" 2>&1 ;;
  truth)    # CPU: ground truth from the simulated card vertices (writes runs/<name>/analysis.json)
    "${P[@]}" "$T/cp_analyze.py" f0_c7u_hg45; "${P[@]}" "$T/cp_analyze.py" f0_o5u_hg45
    "${P[@]}" "$T/cp_table.py" f0_c7u_hg45 f0_o5u_hg45; "${P[@]}" "$T/frame_check.py" f0_c7u_hg45 ;;
  audit)    # CPU: per-frame interpenetration audit (driver ra_core.py / audit_run.py / summ_audit.py lives in Rendering/harness/bimanual/audit)
    RA_TOOLS=${RA_TOOLS:-$SW_RENDERING/audit}
    for n in f0_c7u_hg45 f0_o5u_hg45; do d=$SW_OUT/render_audit/cardpyr_table/audit; mkdir -p "$d"
      "${P[@]}" "$RA_TOOLS/audit_run.py" "$T/adapter_cpt.py" "sim:$n" --every 3 --out "$d/${n}_orig.json" > "$d/${n}_orig.log" 2>&1
      "${P[@]}" "$RA_TOOLS/summ_audit.py" "$d/${n}_orig_rows.json" > "$d/${n}_fixed_summary.txt" 2>&1; done ;;
  *) echo "usage: run.sh dry|closed|open|truth|audit"; exit 1 ;;
esac
