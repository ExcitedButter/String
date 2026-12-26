"""Run a named Sharpa scene and save its numeric traces and sampled states."""
import argparse
from importlib import import_module
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from String_World.paths import task_group
from tasks.tactile_paths import OWNER, output_folder

def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("names", nargs="+", choices=[*OWNER, "all"])
    args = parser.parse_args()
    if "all" in args.names and len(args.names) != 1:
        parser.error("choose all or individual scenes")
    for name in (OWNER if args.names == ["all"] else args.names):
        owner = OWNER[name]
        package = task_group(owner).replace("/", ".")
        scene = import_module(f"tasks.{package}.{owner}.tactile.scene")
        scene.SCENES[name]()


def timing(rec):
    """Measure the actual controller, MuJoCo and sample cadence before serialization."""
    import numpy as np

    dt = float(rec.m.opt.timestep)
    steps = np.asarray(rec.step_ns, dtype=np.int64)
    samples = np.asarray(rec.sample_ns, dtype=np.int64)
    if (not np.isfinite(dt) or dt <= 0 or rec.every <= 0 or len(samples) != len(rec.t)
            or len(steps) != len(samples) * rec.every or not len(steps)
            or not np.all(steps > 0) or not np.all(samples > 0)):
        raise ValueError("Expected complete, timed intervals with one tactile sample each")

    def stats(values, budget):
        return dict(count=len(values), total_s=float(values.sum()/1e9), mean_ms=float(values.mean()/1e6),
                    p99_ms=float(np.percentile(values, 99, method="higher")/1e6),
                    worst_ms=float(values.max()/1e6), budget_ms=budget*1000,
                    over_budget=int((values > budget*1e9).sum()))

    period = dt * rec.every
    combined = steps.reshape(len(samples), rec.every).sum(axis=1) + samples
    return dict(simulated_s=dt*len(steps), sample_hz=1/period, steps_per_sample=rec.every,
                control_and_step=stats(steps, dt), sensing=stats(samples, period),
                combined=stats(combined, period), rtf=float(dt*len(steps)*1e9/combined.sum()))


def finish(name, title, subtitle, m, xml, rec, extra_label=None, tips=None, fps=50, notes=""):
    import numpy as np
    from String_World.sensors.tactile.backends.mujoco import tm
    od = output_folder(name)
    od.mkdir(parents=True, exist_ok=True)
    (od / (name + ".xml")).write_text(xml)
    (od / "timing.json").write_text(json.dumps(timing(rec), indent=2, allow_nan=False) + "\n")
    rec.save(od / "tacmap.npz")
    rec.save_states(od / "states.npz")
    view = dict(title=title, subtitle=subtitle, extra_label=extra_label, fps=fps, tips=tips)
    (od / "view.json").write_text(json.dumps(view, indent=2) + "\n")
    t = np.array(rec.t); dep = np.array(rec.depth); F = np.array(rec.force); fn = F[:, :, 0]; ft = F[:, :, 1]; deform = np.array(rec.deform)
    S = dict(scene=name, title=title, notes=notes, duration_s=float(t[-1]), frames=len(t), fingertips={})
    for i, f in enumerate(tm.FINGERS):
        con = F[:, i, 3] > 0; nz = dep[:, i] > 0
        if not con.any() and not nz.any(): continue
        both = con & (fn[:, i] > 0.02)
        S["fingertips"][f] = dict(peak_normal_N=float(fn[:, i].max()), peak_tangential_N=float(ft[:, i].max()), peak_depth_mm=float(dep[:, i].max()), peak_level=int(deform[:, i].max()),
                                  frames_in_contact=int(con.sum()), corr_depth_force=float(np.corrcoef(dep[both, i], fn[both, i])[0, 1]) if both.sum() > 5 and dep[both, i].std() > 0 else None,
                                  corr_depth_mj_penetration=float(np.corrcoef(dep[con, i], F[con, i, 2])[0, 1]) if con.sum() > 5 and dep[con, i].std() > 0 else None,
                                  max_abs_depth_minus_mj_penetration_mm=float(np.abs(dep[con, i] - F[con, i, 2] * 1e3).max()) if con.any() else None,
                                  nonzero_map_without_contact_frames=int((nz & ~con).sum()), contact_without_map_frames=int((con & ~nz).sum()),
                                  max_force_in_contact_without_map_N=float(fn[con & ~nz, i].max()) if (con & ~nz).any() else 0.0)
    (od / "summary.json").write_text(json.dumps(S, indent=1, allow_nan=False) + "\n")
    for f, v in S["fingertips"].items():
        print("%-18s %-6s peak %.2f N normal, %.2f N tangential, depth %.2f mm (level %d), corr(depth, force) %s, map-without-contact %d, contact-without-map %d" % (
            name, f, v["peak_normal_N"], v["peak_tangential_N"], v["peak_depth_mm"], v["peak_level"], "%.3f" % v["corr_depth_force"] if v["corr_depth_force"] is not None else "n/a",
            v["nonzero_map_without_contact_frames"], v["contact_without_map_frames"]), flush=True)
    return S


if __name__ == "__main__":
    run()
