"""Check complete FEM shuffle and coupled AERO plane outputs on a 30 Hz clock."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

from String_World.harness.aero import verify
from String_World.harness.fem import check_run

HZ = 30
DURATION = {"shuffle": 7.26, "paper_plane": 2.4}
FEM_PHASES = ("ms_elem_cache", "ms_gradient", "ms_assemble", "ms_pcg", "ms_line_search",
              "ms_ccd", "ms_active_set", "ms_contact")


def step_time(row, total_key, phases, step):
    """Catch inconsistent units without double-counting overlapping timers."""
    total = float(row[total_key])
    if not math.isfinite(total) or total <= 0:
        raise ValueError(f"Invalid {total_key} at step {step}")
    for key in phases:
        ms = float(row[key])
        if not math.isfinite(ms) or ms < 0:
            raise ValueError(f"Invalid {key} at step {step}")
        if ms > total and not math.isclose(ms, total, abs_tol=1e-6):
            raise ValueError(f"{key} exceeds {total_key} at step {step}. Check timing units and input files.")
    return total


def frames(steps, duration):
    """Charge a crossing step once, to the first boundary it reaches."""
    costs, cost, end = [], 0., 0.
    for stamp, ms in steps:
        if not (end < stamp <= end + 1 / HZ + 1e-10 and math.isfinite(ms) and ms > 0):
            raise ValueError("Invalid, missing or overlong solver step")
        end = stamp
        cost += ms
        if end * HZ >= len(costs) + 1 - 1e-8:
            costs.append(cost)
            cost = 0.
    if not math.isclose(end, duration, abs_tol=1e-8) or len(costs) != math.floor(duration * HZ + 1e-8):
        raise ValueError("Incomplete 30 Hz timeline")
    return costs, cost


def shuffle(folder, cfg):
    bodies, sim = cfg["bodies"], cfg["simulation"]
    if ({b["name"] for b in bodies} != {f"card_{side}{i:02}" for side in "LR" for i in range(27)}
            or len(bodies) != 54 or len(cfg["colliders"]) != 4
            or any(b["type"] != "cloth" or len(b["dirichlet"]) != 2 for b in bodies)):
        raise ValueError("Expected the full deck, both grips and all four hand colliders")
    dt = sim["dt"]
    for b in bodies:
        for group, release in zip(b["dirichlet"], (1.1, .9), strict=True):
            if not group["select"] or not math.isclose(group["release_frame"] * dt, release):
                raise ValueError("Changed grip or release clock")
    spec = dict(steps=sim["frames"], dt_s=dt, strings=0, save_every=sim["save_every"],
                penetration_check_enabled=cfg["logging"]["debug_check_penetration"])
    report = check_run.measure(folder, spec)
    with (folder / "stats.csv").open(newline="") as stream:
        steps = [(dt * i, step_time(row, "time_ms", FEM_PHASES, i))
                 for i, row in enumerate(csv.DictReader(stream), 1)]
    info = {k: report[k] for k in ("contact_steps", "capped_steps", "prescribed_hits")}
    return steps, info, not (report["capped_steps"] or report["prescribed_hits"])


def plane(folder, cfg):
    body, = cfg["bodies"]
    coupling = cfg["coupling"]
    if not (0 < coupling["eps_r"] <= .01 and 0 < coupling["eps_a"] <= 1e-6):
        raise ValueError("Disabled or relaxed coupling tolerance")
    if (body["type"] != "cloth" or not body["self_collision"] or not body["air_triangles"]
            or not body["mass_scale"] or not math.isclose(body["dirichlet"][0]["release_time"], 1.05)
            or not cfg["air"]["scene"]["box"]["solids"]):
        raise ValueError("Expected the held paper shell, nose weight and coupled jet")
    with (folder / "air_ledger.csv").open() as stream:
        floor = next((float(line.split()[2]) for line in stream if line.startswith("# floor_z ")), None)
    if floor is None or not math.isclose(floor, cfg["planes"][0]["point"][2], abs_tol=1e-9):
        raise ValueError("The air grid and contact plane must have the same floor")
    gaps = [int(r["step"]) for r in verify.read(folder / "ledger.csv", ["step", "sweeps", "n_interface"])
            if r["sweeps"] < 1 or r["n_interface"] < 1]
    if gaps:
        raise ValueError(f"Missing air coupling on {len(gaps)} steps, first at step {gaps[0]}")
    report = verify.check(folder)
    rows = verify.read(folder / "ledger.csv", ["t", "h", "total_ms", "n_interface", "J_norm",
                                               "shell_solves", *verify.PHASES])
    shell = verify.read(folder / "stats.csv", ["frame", "time_ms"])
    steps, peak, impulses = [], 0, 0
    with (folder / "air_ledger.csv").open(newline="") as stream:
        air = csv.DictReader(line for line in stream if not line.startswith("#"))
        for i, (row, gas, stats) in enumerate(zip(rows, air, shell, strict=True), 1):
            if stats["frame"] != i - 1 or stats["time_ms"] != row["shell_ms"]:
                raise ValueError(f"Shell statistics disagree with the coupling ledger at step {i}")
            if (int(gas["step"]) != i or int(gas["n_particles"]) < 0 or int(gas["n_leaf_cells"]) <= 0
                    or any(not math.isclose(float(gas[k]), row[k], abs_tol=1e-8) for k in ("t", "h"))
                    or row["shell_solves"] < 1
                    or min(row[k] for k in verify.PHASES) <= 0):
                raise ValueError(f"Missing or inconsistent shell and air work at step {i}")
            steps.append((row["t"] + row["h"], step_time(row, "total_ms", verify.PHASES, i)))
            peak = max(peak, int(gas["n_particles"]))
            impulses += int(row["n_interface"] > 0 and row["J_norm"] > 0)
    if not peak or not impulses:
        raise ValueError("No seeded air particles or interface impulses")
    info = dict(peak_particles=peak, impulse_steps=impulses, convergence_events=len(report["convergence_events"]))
    return steps, info, bool(report["stop_test"]) and not report["convergence_events"]


def evaluate(task, folder):
    cfg = json.loads((folder / "resolved_config.json").read_text())
    sim, contact = cfg["simulation"], cfg["contact"]
    seconds = DURATION[task]
    if (not math.isclose(sim["dt"] * sim["frames"], seconds, abs_tol=1e-8)
            or not contact["enable"] or not contact["friction"]["enable"]):
        raise ValueError("A complete native trajectory with contact and friction is required")
    linear, newton = cfg["linear_solver"], cfg["newton"]
    material, tolerance = ("card", 5e-4) if task == "shuffle" else ("paper", 3e-6)
    if (cfg["materials"][material]["model"] != "cloth_stvk"
            or any(body["material"] != material for body in cfg["bodies"])
            or linear["type"] != "pcg" or not 0 < linear["rel_tol"] <= 1e-4
            or not 0 < contact["epsilon"] <= .001 or newton["early_accept_velocity_tol"] != 0
            or not 0 < newton["increment_velocity_tol"] <= tolerance):
        raise ValueError("Unexpected material, linear solve or relaxed convergence checks")
    solver, checker = ("FEM", shuffle) if task == "shuffle" else ("AERO", plane)
    steps, detail, valid = checker(folder, cfg)
    costs, tail = frames(steps, seconds)
    late = sum(ms > 1000 / HZ for ms in costs)
    tail_budget = max(0., 1000 * (seconds - len(costs) / HZ))
    return dict(task=task, solver=solver, steps=len(steps), seconds=seconds, frames=len(costs),
                late=late, mean_ms=statistics.mean(costs), worst_ms=max(costs), tail_ms=tail,
                tail_budget_ms=tail_budget, checks_ok=valid, passed=valid and not late and tail <= tail_budget,
                **detail), costs


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=DURATION)
    parser.add_argument("run", type=Path)
    parser.add_argument("--per-frame", action="store_true", help="Include the individual frame costs")
    args = parser.parse_args()
    try:
        result, timings = evaluate(args.task, args.run)
    except (ValueError, OSError, KeyError, TypeError, IndexError, csv.Error) as error:
        parser.error(str(error))
    if args.per_frame:
        result["frame_ms"] = timings
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["passed"] else 1)
