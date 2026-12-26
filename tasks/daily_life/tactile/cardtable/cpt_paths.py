"""Paths of the card-table task (the only file here that is new; the other scripts import it instead of hard-coded paths).

ROOT        where runs/<name>/ and logs/ go:  $CPT_ROOT, default swpaths.out("cardpyr_table") = $SW_OUT/cardpyr_table.
            The run on the page (f0_c7u_hg45) and its open-loop control were simulated by the render audit with a copy of
            this code into $SW_OUT/render_audit/cardpyr_table/sim; CPT_ROOT=$SW_OUT/render_audit/cardpyr_table/sim reproduces
            that layout exactly.
CS_RUN_CKPT the contact-checkpoint solver build (String_World/solvers/FEM/extensions/bimanual/patches/springs.diff + String_World/solvers/FEM/extensions/bimanual/patches/ckpt.diff; not committed):
            $SW_CS_RUN_CKPT, default $SW_OUT/cardpyr_table/cs_run_ckpt (where the original copy of the binary lives).
AUDIT       output root of the render-audit renderer and audit: $SW_OUT/render_audit/cardpyr_table.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[4]))
from String_World import paths as SP

ROOT = os.environ.get("CPT_ROOT") or SP.out("cardpyr_table")
CS_RUN_CKPT = SP.CS_RUN_CKPT
AUDIT = os.path.join(SP.OUT_ROOT, "render_audit", "cardpyr_table")


def solver(name):
    """--solver value -> binary. The original resolved it next to the code (cs_run_ckpt / cs_run_spring copies lived there)."""
    return {"cs_run_ckpt": CS_RUN_CKPT, "cs_run_spring": SP.CS_RUN_SPRING}.get(name, name if os.path.isabs(name) else os.path.join(ROOT, name))
