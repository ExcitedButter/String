"""One line per episode for the report: hidden start, policy events (felt), truth at the end, left-hand hold, cost.
  python summarize.py <run> [<run> ...]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
H = SP.out("battery", make=False)   # run directory: $SW_OUT/battery/runs/<name>
for run in sys.argv[1:]:
    R = os.path.join(H, "runs", run)
    try: ep = _sw.load_json(os.path.join(R, "episode.json")); tr = np.load(os.path.join(R, "truth.npz"))
    except Exception as e: print(run, "incomplete:", e); continue
    a = ep["args"]; ev = {}
    for e in ep["events"]: ev.setdefault(e["kind"], []).append(e)
    t = tr["t"]; ins = t >= (ev["hold_tare"][0]["t"] if "hold_tare" in ev else 0)
    felt = []
    if "pushed" in ev: p = ev["pushed"][-1]; felt.append("push: contact %s mm, comp %.1f mm, slope %.2f N/mm%s" % (("%.1f" % p["contact_mm"]) if p.get("contact_mm") is not None else "-", p["comp"], p["k_fit"], ", %d blocked retries" % p["retries"] if p.get("retries") else ""))
    if "click" in ev: c = ev["click"][-1]; felt.append("click %.2f->%.2f N at tilt %.1f" % (c["peak"], c["F_up"], c["tilt"]))
    if "lowered" in ev: l = ev["lowered"][-1]; felt.append("lowered: clicked %s, yaw corr %d, push-more %d, yaw %.1f deg, py %.2f mm" % (l["clicked"], l["yaw_corrections"], l["push_more"], l["yaw"], l["py"]))
    if "tug" in ev: g = ev["tug"][-1]; felt.append("tug %.2f N -> %s" % (g["pull"], "RETAINED" if g["retained"] else "not retained"))
    if "settle_lateral" in ev: felt.append("settle lateral corrections %d" % len(ev["settle_lateral"]))
    fin = {k: float(tr[k][-1]) for k in ("dz_m", "dz_p", "dy_m", "dy_p", "tilt", "plus_gap", "lip_open", "plate_x")}
    box = "box moved during insertion: x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f mm, pitch %.2f..%.2f roll %.2f..%.2f yaw %.2f..%.2f deg; left max T/N %.2f, left N sum %.1f..%.1f" % (
        tr["box_x"][ins].min(), tr["box_x"][ins].max(), tr["box_y"][ins].min(), tr["box_y"][ins].max(), tr["box_z"][ins].min(), tr["box_z"][ins].max(), tr["box_pitch"][ins].min(), tr["box_pitch"][ins].max(),
        tr["box_roll"][ins].min(), tr["box_roll"][ins].max(), tr["box_yaw"][ins].min(), tr["box_yaw"][ins].max(), tr["lratio"][ins].max(), tr["lN"][ins].min(), tr["lN"][ins].max())
    sm = dict(ep["runner"]); own = [r for r in sm["log"] if not r.get("inherited")]
    sm.update(segments=len(own), steps=int(sum(r["end"] - r["start"] for r in own)), solver_wall_s=float(sum(r["solver_wall_s"] for r in own)), solver_steps_s=float(np.nansum([r.get("solver_steps_s", np.nan) for r in own])))
    print("== %s  %s  hidden off %s yaw %s k %s lip %s" % (run, "OPEN-LOOP replay of " + a["replay"] if a.get("replay") else ("branch of " + a["branch"] if a.get("branch") else "closed loop"), a["off"], a["yaw"], a["k_scale"], a["lip_scale"]))
    print("   felt: " + "; ".join(felt))
    print("   TRUTH end: seated %s | dz -/+ %.2f %.2f mm, dy -/+ %.2f %.2f mm, tilt %.2f deg, + end %.2f mm from the post, lips open %.2f mm, plate front %.2f mm" % (bool(tr["seated"][-1]), fin["dz_m"], fin["dz_p"], fin["dy_m"], fin["dy_p"], fin["tilt"], fin["plus_gap"], fin["lip_open"], fin["plate_x"]))
    print("   " + box)
    print("   cost (own segments%s): %d segments, %d steps, solver wall %.0f s (stepping %.0f s)" % (", branched from " + a["branch"] if a.get("branch") else "", sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"]))
