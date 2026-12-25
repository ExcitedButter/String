"""Measure native task runs. Only the original MPM samplers may change density."""
import json
import math
import re


# Explicit choices keep the default recording, single-note example or shell-only
# control from ever being mistaken for the corresponding physical experiment.
SCENES = {
    "water_pour": ("robot", "MPM with surface tension", 2),
    "snowball": ("simulation", "MPM snow", 3),
    "bread": ("tear", "CD-MPM", None),
    "shuffle": ("simulation", "FEM shells", None),
    "harp": ("performance", "FEM strings", None),
    "paper_plane": ("coupled", "AERO shell and air", None),
}


def settings(task, variant=None, per_cell=None):
    if task not in SCENES:
        raise ValueError("Choose a native benchmark from " + ", ".join(SCENES))
    native, solver, reference = SCENES[task]
    if variant is not None and variant != native:
        raise ValueError(f"{task} timing requires --variant {native}")
    if per_cell is not None:
        if reference is None:
            raise ValueError(f"{task} has no independent particle-count setting")
        if type(per_cell) is not int or not 1 <= per_cell <= reference:
            raise ValueError(f"{task} accepts --per-cell from 1 to {reference}")
    density = reference if per_cell is None else per_cell
    return dict(solver=solver, variant=native, reference_per_cell=reference,
                per_cell=density, sampling_changed=density != reference)


def report(task, work):
    """Read native clocks. Never turn a replay duration into a solver timing."""
    if task == "water_pour":
        data = json.loads((work / "comparison.json").read_text())
        timing = data["timing"]
        simulated, elapsed = timing["simulated_s"], timing["synchronized_compute_s"]
        details = dict(scope="synchronized MPM steps", particles=data["particles"],
                       over_interval_budget=timing["intervals_over_budget"],
                       intervals=timing["source_intervals"])
    elif task in ("bread", "snowball"):
        # The stock runners include per-frame saves in the main loop and round
        # substeps to whole iterations. Report the nominal motion clock explicitly.
        log = (work / "logs/01.log").read_text()
        scene = "snow" if task == "snowball" else "tear"
        count = re.search(rf"^\[{scene}\] (\d+) particles, grid .*? (\d+) substeps, (\d+) frames", log, re.M)
        done = re.search(r"^\[done\] (\d+) frames in ([0-9.]+)s -> ", log, re.M)
        if not count or not done or count[3] != done[1]:
            raise ValueError("Missing complete native MPM loop timing")
        frames = int(done[1])
        simulated, elapsed = frames / 30, float(done[2])
        details = dict(scope="native loop including saves, nominal 30 Hz motion",
                       particles=int(count[1]), frames=frames, substeps_per_frame=int(count[2]))
    else:
        timing = json.loads((work / "timing.json").read_text())
        simulated, elapsed = timing["simulated_s"], timing["step_time_s"]
        details = dict(scope="native steps excluding offline audio", steps=timing["steps"],
                       over_step_budget=timing["over_step_budget"])
    if not all(math.isfinite(x) and x > 0 for x in (simulated, elapsed)):
        raise ValueError("Invalid solver clock")
    return dict(simulated_s=simulated, wall_s=elapsed, rtf=simulated / elapsed,
                meets_average_rate=simulated >= elapsed, **details)
