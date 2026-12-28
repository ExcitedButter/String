"""Check complete FEM and coupled AERO outputs on a 30 Hz clock."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

import numpy as np

from String_World.harness.aero import verify
from String_World.harness.fem import check_run

HZ = 30
DURATION = {"harp": 22.54, "shuffle": 7.26, "paper_plane": 2.4}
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


def audit_shell(folder, cfg, steps):
    """Independently reconstruct all recorded step costs and check every PCG exit."""
    if (not cfg["logging"]["debug_check_penetration"] or cfg["contact"]["K_min"] != 2
            or cfg["newton"]["inner_max_iters"] != 1):
        raise ValueError("Expected per-step penetration checks and the measured Newton schedule")
    stats = verify.read(folder / "stats.csv", ["frame", "hit_cap", "prescribed_hits", "max_penetration",
                                               "stall_adaptations", "inner_newton", "pcg_iters_total", "energy"])
    peak, end = 0., 0
    tolerance = cfg["linear_solver"]["rel_tol"]
    with (folder / "audit.csv").open(newline="") as stream:
        for i, (row, (_, cost), solver) in enumerate(zip(csv.DictReader(stream), steps, stats, strict=True)):
            start, stop = int(row["begin_ns"]), int(row["end_ns"])
            ratio = float(row["max_pcg_ratio"])
            if (solver["frame"] != i or solver["hit_cap"] or solver["prescribed_hits"] or solver["max_penetration"]
                    or solver["stall_adaptations"] or solver["inner_newton"] < 2 or solver["pcg_iters_total"] < 1
                    or int(row["frame"]) != i or start < end or stop <= start or not 0 <= ratio <= tolerance
                    or not math.isclose(cost, (stop - start) / 1e6, rel_tol=1e-10)):
                raise ValueError(f"Invalid shell clock or linear residual at step {i}")
            peak, end = max(peak, ratio), stop
    return {"peak_pcg_ratio": peak, "clock_span_ms": end / 1e6}


def harp(folder, cfg):
    sim, strings = cfg["simulation"], cfg["strings"]
    data = json.loads(Path(strings["file"]).read_text())
    counts = [s["n"] for s in data["strings"]]
    if (len(counts) != 47 or sum(counts) != 807 or min(counts) < 4
            or sim["dt"] != .002 or sim["frames"] != 11270 or sim["save_every"] != 1127
            or set(strings["colliders"]) != {"hand_left", "hand_right"} or strings["audio"]["rate"]):
        raise ValueError("Expected the reduced two-hand harp with its full motion clock")
    spec = dict(steps=sim["frames"], dt_s=sim["dt"], strings=len(counts),
                save_every=sim["save_every"], penetration_check_enabled=cfg["logging"]["debug_check_penetration"])
    report = check_run.measure(folder, spec)
    offsets = np.cumsum([0, *counts])
    ends = np.r_[offsets[:-1], offsets[1:] - 1]
    initial = np.load(folder / "strings_0.npy", allow_pickle=False)
    if initial.shape != (sum(counts), 3):
        raise ValueError("Wrong harp node count")
    for path in folder.glob("strings_*.npy"):
        points = np.load(path, allow_pickle=False)
        if not np.array_equal(points[ends], initial[ends]):
            raise ValueError(f"Moving harp anchor in {path.name}")
    with (folder / "stats.csv").open(newline="") as stream:
        steps = [(sim["dt"] * i, step_time(row, "time_ms", FEM_PHASES, i))
                 for i, row in enumerate(csv.DictReader(stream), 1)]
    failures = ("capped_steps", "prescribed_hits", "inversion_limited_steps")
    info = {k: report[k] for k in (*failures, "contact_steps", "snapshots")}
    info.update(strings=len(counts), nodes=sum(counts))
    return steps, info, not any(report[k] for k in failures)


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
    if "realtime" in cfg or (folder / "audit.csv").exists():
        ext = cfg["realtime"]
        if (ext["backend"] != "FEM shell" or dt != .004 or sim["save_every"] != 5
                or ext["ipc_hessian_weight"] != .75 or ext["velocity_predictor"] != 0):
            raise ValueError("Unexpected shuffle extension or output clock")
        info.update(audit_shell(folder, cfg, steps))
    return steps, info, not (report["capped_steps"] or report["prescribed_hits"])


def dryer_cells(grid, dx):
    """Count transverse cell centres inside the rig's x-directed cylinder."""
    dryer, = grid["box"]["solids"]
    if (dryer["shape"] != "cylinder" or dryer["axis"] != [1, 0, 0]
            or dryer["center"] != [.8, 1, 1] or dryer["radius"] != .02 or dryer["length"] != .15
            or dryer["outlet"]["speed"] != 12 or dryer["outlet"]["ramp"] != .1 or not dryer["intake"]):
        raise ValueError("Unexpected dryer geometry or boundary conditions")
    if grid["fine_level"] not in (1, 2, 3, 4) or not math.isclose(dx, 1 / (8 * 2 ** grid["fine_level"])):
        raise ValueError("Air ledger and configured fine spacing disagree")
    _, y, z = dryer["center"]
    r = dryer["radius"]

    def offsets(c):
        return [(i + .5) * dx - c for i in range(math.floor((c-r)/dx), math.ceil((c+r)/dx))]

    return sum(a*a + b*b <= r*r for a in offsets(y) for b in offsets(z))


def mac_diagnostics(folder, cfg, steps, outlets):
    """Cross-check the extension's full-box projection, transport, jet and substeps."""
    info = audit_shell(folder, cfg, steps)
    dt = cfg["simulation"]["dt"]
    grid = cfg["air"]["scene"]
    dims = cfg["realtime"]["grid_cells"]
    ext = cfg["realtime"]
    if (ext["backend"] != "AERO MAC" or dims != [176, 112, 80]
            or ext["robin_projections"] != 2 or ext["flip_fraction"] != .25
            or ext["ipc_hessian_weight"] != 0 or ext["velocity_predictor"] != 1 or ext["anticipation"] != .14
            or grid["box"]["particles_per_cell"] != 1 or grid["fine_level"] != 3
            or grid["coarse_level"] != 1 or outlets != 4 or dt != .005
            or not cfg["simulation"]["save_bgeo"] or cfg["simulation"]["save_every"] != 1
            or not grid["box"]["solids"][0]["dye"] or cfg["air"]["driver"]["cfl"] != .5):
        raise ValueError("Unexpected MAC grid, air transport or surface output settings")
    columns = ("t h n_walls n_components n_pockets n_sub step_policy window wall_move_cells sheet_cells "
               "J_norm dv r_p r_d shell_solves sweeps shell_newton shell_pcg_iters K_min rel_tol "
               "poisson_iters_min poisson_iters_mean poisson_iters_max commit_iters "
               "increment_velocity_tol poisson_resid_max total_ms").split()
    ledger = verify.read(folder / "ledger.csv", [*columns, *verify.PHASES])
    bounds = dict(poisson_l2=1e-6, float_div_rel=1e-5, sub_cfl=.500001, jet_error=1e-6,
                  boundary_error=5e-8, net_flux=1e-10)
    peaks = dict.fromkeys([*bounds, "wall_move_cells"], 0.)
    probe = dict.fromkeys(["downstream_m_s", "dye"], math.inf)
    peak_prediction = 0.
    second_half = False
    with (folder / "air_ledger.csv").open(newline="") as stream:
        gas = csv.DictReader(line for line in stream if not line.startswith("#"))
        for i, (row, air) in enumerate(zip(ledger, gas, strict=True)):
            parts = row["n_sub"]
            if (parts not in (1, 2) or (second_half and parts != 2) or row["step_policy"] != 3
                    or row["window"] != dt or row["h"] * parts != dt
                    or not 0 <= row["wall_move_cells"] <= 1 or not 0 <= row["sheet_cells"] <= 1):
                raise ValueError(f"Invalid MAC motion or subdivision at step {i}")
            second_half = not second_half and parts == 2
            if (row["n_components"] != 1 or row["n_pockets"] or row["n_walls"] != int(air["n_walls"])
                    or int(air["n_leaf_cells"]) != math.prod(dims) or int(air["n_outlet"]) != outlets
                    or int(air["n_particles"]) <= 0 or int(air["n_solid_faces"]) <= outlets
                    or row["J_norm"] <= 0 or row["shell_solves"] != row["sweeps"]
                    or not 0 < row["shell_pcg_iters"] <= row["shell_newton"]
                    or row["K_min"] != cfg["contact"]["K_min"]
                    or row["rel_tol"] != cfg["linear_solver"]["rel_tol"]
                    or row["increment_velocity_tol"] != cfg["newton"]["increment_velocity_tol"]
                    or row["poisson_resid_max"] > 1e-6
                    or sum(row[k] for k in verify.PHASES) > row["total_ms"] + 1e-6):
                raise ValueError(f"Inconsistent coupled work at step {i}")
            # Two Robin solves at the implicit shell velocity, followed by
            # a third projection with that velocity prescribed.
            k0, k1 = int(air["first_iters"]), int(air["second_iters"])
            first = float(air["robin_predictor"])
            tol = cfg["coupling"]["eps_a"] + cfg["coupling"]["eps_r"] * row["dv"]
            if (not 0 <= first <= tol or not 1 <= row["commit_iters"] <= 15
                    or not 1 <= row["poisson_iters_min"] <= min(k0, k1) <= max(k0, k1) <= row["poisson_iters_max"] <= 15
                    or (row["sweeps"] == 1 and row["poisson_iters_mean"] != .5 * (k0 + k1))
                    or not abs(row["r_p"] - first) - 1e-12 <= row["r_d"] <= row["r_p"] + first + 1e-12):
                raise ValueError(f"Inconsistent Robin projections at step {i}")
            peak_prediction = max(peak_prediction, first)
            peaks["wall_move_cells"] = max(peaks["wall_move_cells"], row["wall_move_cells"])
            for k, limit in bounds.items():
                value = abs(float(air[k])) if k == "net_flux" else float(air[k])
                if not 0 <= value <= limit:
                    raise ValueError(f"Invalid {k} at step {i}")
                peaks[k] = max(peaks[k], value)
            if (not math.isfinite(float(air["div_l2"])) or float(air["div_l2"]) < 0
                    or not math.isfinite(float(air["downstream_m_s"])) or not 0 <= float(air["dye"]) <= 1):
                raise ValueError(f"Invalid divergence or jet probe at step {i}")
            if row["t"] >= .1:
                for k in probe:
                    probe[k] = min(probe[k], float(air[k]))
    if second_half or not all(math.isfinite(v) and v > 0 for v in probe.values()):
        raise ValueError("Incomplete subdivision or absent downstream flow after the ramp")
    info.update(grid_cells=dims, peak=peaks, peak_robin_predictor=peak_prediction,
                minimum_post_ramp_probe=probe, split_windows=len(steps)-cfg["simulation"]["frames"])
    return info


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
        meta = {fields[1]: float(fields[2]) for line in stream if line.startswith(("# floor_z ", "# dx_band "))
                for fields in [line.split()]}
    floor = meta.get("floor_z")
    grid = cfg["air"]["scene"]
    outlet_cells = dryer_cells(grid, meta["dx_band"])
    min_peak = math.inf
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
    steps, particles, cells, impulses = [], [], [], 0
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
            speed = float(gas["max_speed"])
            if not math.isfinite(speed) or speed < 0:
                raise ValueError("Invalid maximum air speed")
            if row["t"] >= .1:
                min_peak = min(min_peak, speed)
            steps.append((row["t"] + row["h"], step_time(row, "total_ms", verify.PHASES, i)))
            particles.append(int(gas["n_particles"]))
            cells.append(int(gas["n_leaf_cells"]))
            impulses += int(row["n_interface"] > 0 and row["J_norm"] > 0)
    if not any(particles) or not impulses:
        raise ValueError("No seeded air particles or interface impulses")
    info = dict(finest_cell_m=meta["dx_band"], min_particles=min(particles), peak_particles=max(particles),
                min_leaf_cells=min(cells), peak_leaf_cells=max(cells),
                impulse_steps=impulses, convergence_events=len(report["convergence_events"]))
    if not math.isfinite(min_peak):
        raise ValueError("Missing post-ramp air velocities")
    jet = outlet_cells > 0 and min_peak >= 12 - 1e-5
    info.update(outlet_cells=outlet_cells, minimum_post_ramp_max_speed=min_peak, jet_ok=jet)
    if "realtime" in cfg or (folder / "audit.csv").exists():
        info.update(mac_diagnostics(folder, cfg, steps, outlet_cells))
    return steps, info, bool(report["stop_test"]) and not report["convergence_events"] and jet


def shell_run(task, folder, cfg, seconds):
    sim, contact = cfg["simulation"], cfg["contact"]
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
    return solver, checker(folder, cfg)


def evaluate(task, folder, *, stock_only=False):
    cfg = json.loads((folder / "resolved_config.json").read_text())
    extension = "realtime" in cfg or (folder / "audit.csv").exists()
    if extension and (stock_only or task == "harp"):
        raise ValueError("Extension output cannot be used for a stock solver measurement")
    seconds = DURATION[task]
    if task == "harp":
        solver, result = "FEM", harp(folder, cfg)
    else:
        solver, result = shell_run(task, folder, cfg, seconds)
    steps, detail, valid = result
    costs, tail = frames(steps, seconds)
    late = sum(ms > 1000 / HZ for ms in costs)
    tail_budget = max(0., 1000 * (seconds - len(costs) / HZ))
    return dict(task=task, solver=solver, extension=extension, steps=len(steps),
                seconds=seconds, frames=len(costs),
                late=late, mean_ms=statistics.mean(costs), worst_ms=max(costs), tail_ms=tail,
                tail_budget_ms=tail_budget, checks_ok=valid, passed=valid and not late and tail <= tail_budget,
                **detail), costs


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=DURATION)
    parser.add_argument("run", type=Path)
    parser.add_argument("--stock-only", action="store_true", help="Reject extension configurations and audit files")
    parser.add_argument("--per-frame", action="store_true", help="Include the individual frame costs")
    args = parser.parse_args()
    try:
        result, timings = evaluate(args.task, args.run, stock_only=args.stock_only)
    except (ValueError, OSError, KeyError, TypeError, IndexError, csv.Error) as error:
        parser.error(str(error))
    if args.per_frame:
        result["frame_ms"] = timings
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["passed"] else 1)
