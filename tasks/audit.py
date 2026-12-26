"""Verify task receipts and summarize coverage, without starting any stored command."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tasks import run

PRODUCTION = {
    "bread": {"selected_grains": 1836386, "crumb_grains": 19697, "depth_checks": 111, "samples": 11447655},
    "paper_plane": {"tracer_samples": 29076840, "camera_frames": 393, "robot_parts": 72},
    "harp": {"node_samples": 8348328, "end_checks": 106032, "panel_frames": 208},
    "shuffle": {"position_samples": 2052540, "force_samples": 2052540, "fitted_hand_links": 60},
    "snowball": {"tracked_particles": 86581, "particle_samples": 29524121},
    "water_pour": {"tracked_particles": 160344, "samples": 61892784, "readouts": 123,
                   "camera_source_frames": 215, "camera_layers": 347},
}


def archive_level(work, receipt):
    """Require the production measurements in addition to the ordinary run checks."""
    task, variant = receipt["task"], receipt["variant"]
    if receipt["preparation"] or variant not in {"film", "trajectory"}:
        return False
    shot = json.loads((run.ROOT / "tasks/daily_life" / task / "shot.json").read_text())
    if variant == "film":
        if "records.json" not in receipt["outputs"]:
            return False
        data = json.loads((work / "records.json").read_text())
        if (data.get("sha256") != shot["records_sha256"] or data.get("clip") != shot["clip"]
                or data.get("readout_frames") != len(shot["panel_frames"])
                or data.get("metadata") != shot["field_readout"] or data.get("solver_steps") != 0):
            raise ValueError("The production source digest, panel or clock changed")
        return True
    name = {"bread": "knife", "paper_plane": "flight"}.get(task, "trajectory")
    data = json.loads((work / (name + ".json")).read_text())
    if data.get("frames", data.get("shot_frames")) != shot["frames"] or data.get("solver_steps") != 0:
        raise ValueError("Incomplete trajectory clock or unexpected solver steps")
    if not any("--records-root" in command for command in receipt["commands"]):
        return False
    for key, expected in PRODUCTION[task].items():
        if data.get(key) != expected:
            raise ValueError(f"Missing or incomplete production measurement {key}")
    return True


def kind(task, variant, prepared):
    if prepared:
        return "inputs"
    if variant == "film":
        return "reference"
    if variant == "recording":
        return "recording"
    if variant == "trajectory":
        return "reconstruction"
    if variant == "tactile":
        return "tactile"
    if (task, variant) == ("robot_arm_lab", "kinematics"):
        return "native_model"
    return "simulation"


def wall_tick(commands):
    """Recover only the numeric option from a paired capture and measurement."""
    values = []
    for command in commands:
        if not isinstance(command, list):
            raise ValueError("Expected an argument list for the water task")
        for i, flag in enumerate(command):
            if flag in ("--wall-tick", "--tick"):
                if i + 1 == len(command):
                    raise ValueError("Missing water wall tick")
                value = command[i + 1]
                if (not isinstance(value, str) or len(value) != 4 or not value.isascii()
                        or not value.isdecimal() or not 8521 <= int(value) < 8865):
                    raise ValueError("Invalid water wall tick")
                values.append((flag, int(value)))
    if not values:
        return None
    tick = values[0][1]
    if values != [("--wall-tick", tick), ("--tick", tick)]:
        raise ValueError("Water capture and comparison ticks differ")
    return tick


def sampling_command(command):
    """Retain solver flags when auditing a run moved to another output root."""
    if not any(arg == "--per-cell" or arg.startswith("--per-cell=") for arg in command):
        return None
    args = list(command[1:])
    if args[:3] == ["-B", "tasks/daily_life/cell_culture/pour/check.py", "result"]:
        args[3] = Path(args[3]).name
    return args


def verify_benchmark(work, receipt):
    task, benchmark = receipt["task"], receipt["realtime"]
    if receipt["preparation"]:
        if "timing" in receipt:
            raise ValueError("Input preparation cannot supply a solver timing")
    elif receipt["timing"] != run.realtime.report(task, work):
        raise ValueError("Native timing disagrees with the run")
    if task == "snowball":
        inputs = json.loads((work / "inputs.json").read_text())
        flags = json.loads((run.ROOT / "tasks/daily_life/snowball/scene.json").read_text())["args"]
        flags[flags.index("--per-cell") + 1] = str(benchmark["per_cell"])
        if inputs["per_cell"] != benchmark["per_cell"] or inputs["solver_args"] != flags:
            raise ValueError("Snowball sampling or solver arguments changed")
    elif task == "water_pour" and not receipt["preparation"]:
        data = json.loads((work / "comparison.json").read_text())
        folder = work / "cell_culture/pour/run"
        solver = json.loads((folder / "run.json").read_text())
        samples = json.loads((folder / "samples.json").read_text())
        ticks = [4 * row["frame"] + row["quarter"] for row in samples]
        expected = [tick for tick in range(8521, 8866) if tick % 4]
        if (data["per_cell"] != benchmark["per_cell"] or data["particles"] != solver["n_particles"]
                or solver["spacing"] * benchmark["per_cell"] != solver["dx"]):
            raise ValueError("Water sampling differs from the recorded run")
        if (ticks != expected or data["boundaries"]["states"] != data["saved_frames"] + len(expected)
                or data["boundaries"]["particle_samples"] != data["boundaries"]["states"] * data["particles"]):
            raise ValueError("Incomplete water observation schedule")


def verify(work, receipt):
    task, variant = receipt["task"], receipt["variant"]
    prepared = receipt["preparation"]
    if variant not in run.VARIANTS.get(task, ()) or type(prepared) is not bool:
        raise ValueError("Unknown task, variant or preparation flag")
    if receipt["status"] != ("prepared" if prepared else "completed"):
        raise ValueError("Run did not complete in its declared mode")

    # Regenerate the expected patterns from the checkout. Never use paths or
    # commands in the report to select executables or search outside the run.
    benchmark = receipt.get("realtime")
    flags = []
    if benchmark is not None:
        density = benchmark["per_cell"]
        if run.realtime.settings(task, variant, density) != benchmark:
            raise ValueError("Inconsistent native benchmark settings")
        flags = ["--realtime"]
        if density is not None:
            flags += ["--per-cell", str(density)]
    args = run.parse([task, "--variant", variant, *flags] + (["--prepare"] if prepared else []))
    args.reuse_device = receipt.get("reuse_device", False)
    if args.reuse_device and (prepared or (task not in run.SEGMENTED and (task, variant) not in run.BATCH)):
        raise ValueError("Unsupported FEM worker option")
    args.replay_root = work / "replays"
    if (task, variant) == ("water_pour", "robot") and not prepared:
        args.wall_tick = wall_tick(receipt["commands"])
    if receipt.get("bundled_scenes", False):
        if variant != "trajectory" or task not in {"water_pour", "bread", "shuffle"}:
            raise ValueError("Unsupported offline scene")
        args.bundled_scenes = True
        args.records_root = work / "records"
    if variant == "film" and "records.json" in receipt["expected"]:
        args.records_root = work / "records"
    runtime = run.runtime(work.parent, task, variant)
    commands, patterns = run.plan(args, runtime.environment(work), work)
    for planned, saved in zip(commands, receipt["commands"]):
        # Check both the solver invocation and its corresponding verification.
        if sampling_command(planned) != sampling_command(saved):
            raise ValueError("Particle sampling command differs from the native task")
    if (patterns != receipt["expected"] or runtime.profile != receipt["profile"]
            or runtime.build != receipt["build"] or len(commands) != len(receipt["commands"])
            or len(commands) != len(receipt["steps"])):
        raise ValueError("Plan, build or required file list differs from this checkout")
    missing_hashes = 0
    for i, step in enumerate(receipt["steps"], 1):
        name = f"logs/{i:02}.log"
        log = work / name
        if (step["status"] != "done" or step["returncode"] != 0 or step["log"] != name
                or not log.is_file() or not log.resolve().is_relative_to(work)):
            raise ValueError(f"Invalid or missing stage {i}")
        if "log_sha256" not in step:
            missing_hashes += 1
        elif run.digest(log) != step["log_sha256"]:
            raise ValueError(f"Stage {i} log changed")
    if not math.isfinite(receipt["elapsed_seconds"]) or receipt["elapsed_seconds"] < 0:
        raise ValueError("Invalid elapsed time")
    results = run.inspect_outputs(args, work, patterns)
    if results != receipt["outputs"]:
        raise ValueError("Output size or SHA-256 mismatch")
    if benchmark is not None:
        verify_benchmark(work, receipt)
    if args.wall_tick is not None:
        measurement = json.loads((work / "wall.json").read_text())
        simulation = json.loads((work / "cell_culture/pour/run/run.json").read_text())
        window = {k: measurement[k] for k in ("first_tick", "first_step", "last_step")}
        if (any(type(v) is not int for v in window.values())
                or window["first_tick"] != args.wall_tick or window != simulation["wall_window"]
                or window["first_step"] >= window["last_step"]
                or window["last_step"] - window["first_step"] != measurement["solver_steps_in_window"]):
            raise ValueError("Recorded water window disagrees with simulation or measurement")
    if variant == "tactile" and not prepared:
        comparisons = json.loads((work / "comparison.json").read_text())
        expected = sorted(k for k, v in run.OWNER.items() if v == task)
        if (sorted(x["scene"] for x in comparisons) != expected
                or any(x["arrays_equal"] is not True for x in comparisons)):
            raise ValueError("Incomplete or different historical tactile arrays")

    drift = []
    if not {"tasks/run.py", "tasks/runtime.py"} <= set(receipt["sources"]):
        raise ValueError("Missing runner hashes")
    for name, sha in receipt["sources"].items():
        src = (run.ROOT / name).resolve()
        if not src.is_relative_to(run.ROOT) or not src.is_file() or run.digest(src) != sha:
            drift.append(name)
    entry = dict(kind=kind(task, variant, prepared), output_files=len(results),
                 production_records=archive_level(work, receipt), source_drift=drift,
                 logs_without_hash=missing_hashes, seconds=receipt["elapsed_seconds"])
    if benchmark is not None:
        entry.update(realtime=benchmark, sampling_changed=benchmark["sampling_changed"])
        if not prepared:
            entry["timing"] = receipt["timing"]
    return entry


def inspect(path, strict_source):
    entry = dict(directory=str(path.parent), status="invalid")
    try:
        if path.is_symlink() or path.parent != path.parent.resolve():
            raise ValueError("Use a direct receipt path")
        receipt = json.loads(path.read_text())
        entry.update(task=receipt["task"], variant=receipt["variant"])
        if receipt["status"] in ("running", "failed"):
            entry.update(status=receipt["status"], error=receipt.get("error", "Unfinished"))
            return entry
        result = verify(path.parent, receipt)
        entry.update(result)
        if strict_source and result["source_drift"]:
            raise ValueError("One or more recorded source files changed")
        entry["status"] = receipt["status"]
    except (KeyError, IndexError, OSError, TypeError, ValueError, AttributeError, EOFError, run.wave.Error) as error:
        entry["error"] = str(error)
    return entry


def summarize(entries):
    targets = {(k, v) for k, vs in run.VARIANTS.items() for v in vs}
    defaults = {(k, vs[0]) for k, vs in run.VARIANTS.items()}
    refs = {(k, "film") for k in run.FILM}
    shots = {(k, json.loads((run.ROOT / "tasks/daily_life" / k / "shot.json").read_text())["task_variant"])
             for k in run.FILM}
    reference = [e for e in entries if not e.get("sampling_changed")]
    done = {(e["task"], e["variant"]) for e in reference if e["status"] == "completed"}
    inputs = {(e["task"], e["variant"]) for e in reference if e["status"] == "prepared"}
    tracks = {(k, "trajectory") for k in run.FILM}
    archive = {(e["task"], e["variant"]) for e in entries
               if e["status"] == "completed" and e.get("production_records") is True}
    groups = {"defaults": defaults, "references": refs, "trajectories": tracks,
              "full-trajectories": tracks, "archive": refs | tracks,
              "shots": shots, "all": targets, "inputs": targets}
    coverage = {}
    for group, required in groups.items():
        eligible = {"archive": archive, "full-trajectories": archive, "inputs": done | inputs}.get(group, done)
        missing = required - eligible
        coverage[group] = dict(covered=len(required) - len(missing), required=len(required),
                               missing=sorted(f"{k}/{v}" for k, v in missing))
    counts = dict(Counter(e["status"] for e in entries))
    return dict(status_counts=counts, coverage=coverage,
                runs_with_source_drift=sum(bool(e.get("source_drift")) for e in entries), runs=entries)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", type=Path, nargs="+", help="One or more external run directories or trees")
    parser.add_argument("--require", action="append",
                        choices=["defaults", "references", "trajectories", "full-trajectories",
                                 "archive", "shots", "all", "inputs"],
                        default=[], help="Require coverage. Only 'inputs' accepts prepared runs.")
    parser.add_argument("--strict-source", action="store_true", help="Reject changed or missing recorded sources")
    parser.add_argument("--out", type=Path, help="Fresh JSON report outside the checkout")
    args = parser.parse_args(argv)
    files = set()
    for directory in args.directories:
        root = run.external(directory)
        if not root.is_dir():
            parser.error(f"Missing run directory {root}")
        found = set(root.rglob("receipt.json"))
        if not found:
            parser.error(f"No receipt.json under {root}")
        files.update(found)
    report = summarize([inspect(p, args.strict_source) for p in sorted(files)])
    if args.out:
        with run.external(args.out).open("x") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write("\n")
        print(json.dumps({k: v for k, v in report.items() if k != "runs"}, indent=2))
    else:
        print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(set(report["status_counts"]) - {"completed", "prepared"})
               or any(report["coverage"][key]["missing"] for key in args.require))


if __name__ == "__main__":
    sys.exit(main())
