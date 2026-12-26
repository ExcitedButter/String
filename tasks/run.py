"""Reproduce one String task in an isolated output directory, without rendering."""
import argparse
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import uuid
import time
import wave
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from String_World.paths import task_group
from tasks import realtime
from tasks.runtime import BINARY, PINS, ROOT, Runtime, external
from tasks.tactile_paths import OWNER

RECORDINGS = set(json.loads((ROOT / "tasks/downloads.json").read_text())["cases"])
TOUCH = set(OWNER.values())
AUDIO = {"selfdrop": 9, "tabledrop": 9, "clutter": 6, "harp": 1, "shakebox": 2}


@dataclass(frozen=True)
class Manipulation:
    build: str
    prepare: str
    execute: str
    inputs: str
    results: str


# Branch/replay jobs require the matching source run, in the same workspace.
MOTION = "motion bake scene"
CONTROL = "source closed open truth"
HANDS = {
    "keylock": Manipulation("stock", MOTION, MOTION + " sim analyze check", "keylock/f000.json",
                            "render_audit/keylock/pen_f000.json"),
    "nut": Manipulation("stock", MOTION, MOTION + " sim analyze check", "nut/screw8_i3.json",
                        "render_audit/nut/pen_screw8_i3.json"),
    "envelope": Manipulation("spring", MOTION, MOTION + " sim analyze check", "envelope/f2.json",
                             "render_audit/envelope/pen_f2_fixed.json"),
    "sewing": Manipulation("spring", MOTION, MOTION + " sim analyze check", "sewing/c4.json",
                           "render_audit/sewing/pen_c4_fixed.json"),
    "necklace": Manipulation("spring", "motion bake scene_f5",
                             "motion bake scene_f5 sim_f5 scene_f7 sim_f7 scene_f8 sim_f8 analyze check",
                             "necklace/f5.json", "render_audit/necklace/pen_f8_fixed.json"),
    "cats_cradle": Manipulation("spring", "s1gen", "s1gen s1sim s1fix s1resim s2gen s2sim truth",
                                "cats_cradle/assets/fd1/meta.json", "cradle_open/logs/truth_s2c_final.json"),
    "button": Manipulation("spring", "hand", "hand closed open summary", "button/hand/asset_tp2/hand_meta.json",
                           "button/v51p3_trace.npz button/ol_shift2_trace.npz"),
    "jenga": Manipulation("spring", "lib", "lib closed open",
                          "render_audit/jenga/resim/lib/L*/motion.npz",
                          "render_audit/jenga/resim/runs/c9r/episode.json render_audit/jenga/resim/runs/o9r/episode.json"),
    "cardtable": Manipulation("checkpoint", "dry", "closed open truth",
                              "render_audit/cardpyr_table/sim/runs/dry_f0_*/motion.npz",
                              "render_audit/cardpyr_table/sim/runs/f0_*/analysis.json"),
    "battery": Manipulation("buckle", "prepare", CONTROL, "battery/runs/dry_v14s4/motion.npz",
                            "battery/runs/v14s4/truth.npz battery/runs/o14s4/truth.npz"),
    "buckle": Manipulation("buckle", "prepare", CONTROL, "buckle/runs/dry_r7_L135/motion.npz",
                           "buckle/runs/r7_L135/truth.npz buckle/runs/r7_open_L135/truth.npz"),
    "childcap": Manipulation("spring", "prepare", CONTROL, "sweep/childcap/runs/dry_f5/motion.npz",
                             "sweep/childcap/runs/f5/truth.npz sweep/childcap/runs/rr5/truth.npz"),
    "lockpick": Manipulation("spring", "prepare", CONTROL, "sweep/lockpick/runs/dry_f5/motion.npz",
                             "sweep/lockpick/runs/f5/truth.npz sweep/lockpick/runs/r15/truth.npz"),
    "onesheet": Manipulation("spring", "prepare", "closed open", "sweep/onesheet/runs/dry_one/motion.npz",
                             "sweep/onesheet/runs/f1/episode.json sweep/onesheet/runs/o1/episode.json"),
    "pageturn": Manipulation("spring", "prepare", "closed open", "pageturn/runs/dry_pt/motion.npz",
                             "pageturn/runs/pt-fD/episode.json pageturn/runs/pt-oD/episode.json"),
}
VARIANTS = {key: ["simulation"] for key in HANDS.keys() | AUDIO.keys()}
VARIANTS.update({key: ["recording"] for key in RECORDINGS})
for key in TOUCH:
    VARIANTS.setdefault(key, []).append("tactile")
VARIANTS.update(robot_arm_lab=["kinematics"], surgery=["friction", "recording"],
                basketball=["recording", "controls", "olympics", "audio"], harp=["simulation", "all47", "probes"])
VARIANTS["cell_culture"].append("pour")
VARIANTS.update(paper_plane=["coupled", "shell"], snowball=["simulation"],
                water_pour=["robot", "scripted"])
VARIANTS["shuffle"].extend(["simulation", "contact"])
VARIANTS["harp"].append("performance")
VARIANTS["bread"].append("tear")
FILM = {"paper_plane", "water_pour", "shuffle", "bread", "snowball", "harp"}
for key in FILM:
    VARIANTS[key].extend(["trajectory", "film"])

PARTICLES = {
    ("snowball", "simulation"): "scene.json",
    ("water_pour", "scripted"): "scripted.json",
    ("bread", "tear"): "tear.json",
}
FEM_SCENES = {("shuffle", "simulation"): "hand_shuffle_phys", ("shuffle", "contact"): "hand_shuffle_phys",
              ("harp", "performance"): "harp_play"}
SEGMENTED = {"battery", "buckle", "button", "cardtable", "childcap", "jenga", "lockpick", "onesheet", "pageturn"}
BATCH = {("clutter", "simulation"), ("selfdrop", "simulation"), ("tabledrop", "simulation"),
         ("harp", "all47"), ("harp", "probes")}


def runtime(base, key, variant):
    if variant == "trajectory":
        return Runtime(base, "numeric")
    if variant == "film":
        return Runtime(base, "film")
    if key == "paper_plane":
        return Runtime(base, "aero", extra=variant)
    if (key, variant) in PARTICLES or (key, variant) == ("water_pour", "robot"):
        return Runtime(base, "mpm")
    if (key, variant) in FEM_SCENES:
        return Runtime(base, "fem", "contact" if variant == "contact" else "stock")
    if key == "surgery":
        return Runtime(base, "filament")
    if key == "basketball":
        if variant == "audio":
            return Runtime(base, "fem", "stock")
        return Runtime(base, "robot", extra="wasm" if variant in {"controls", "olympics"} else None)
    if variant == "pour":
        return Runtime(base, "mpm")
    if key == "robot_arm_lab":
        return Runtime(base, "robot", extra="arm")
    if variant == "tactile":
        return Runtime(base, "touch")
    if key in RECORDINGS:
        return Runtime(base, "recording")
    return Runtime(base, "fem", HANDS[key].build if key in HANDS else "stock")


def replay_inputs(args, py, case):
    fetch = py + ["tasks/fetch_assets.py", case, "--root", str(args.replay_root)]
    source = ["--from-dir", str(args.from_dir.resolve())] if args.from_dir else []
    return [fetch + source, fetch + ["--verify"]]


def trajectory(args, py, work):
    key = args.task
    commands, name = [], "trajectory"
    if key in {"water_pour", "bread", "shuffle"}:
        case = "cell_culture" if key == "water_pour" else key
        if args.bundled_scenes:
            root = args.records_root.resolve()
            commands = [py + ["tasks/shot_archive.py", str(root), "--check-scene", case]]
            replay = root / "scenes" / case / "replay"
        else:
            commands = replay_inputs(args, py, case)
            replay = args.replay_root / case / "replay"
    if key == "bread":
        name = "knife"
        cmd = py + ["tasks/daily_life/bread/knife.py", str(replay), "tasks/daily_life/bread/knife.json"]
        if args.bundled_scenes:
            cmd.append("--archive-positions")
    elif key == "paper_plane":
        name = "flight"
        cmd = py + ["tasks/daily_life/paper_plane/flight.py", "tasks/daily_life/paper_plane/flight.json"]
    elif key in {"harp", "shuffle"}:
        cmd = py + ["tasks/recorded_fem.py", key]
    else:
        cmd = py + [f"tasks/{task_group(key)}/{key}/trajectory.py"]
    cmd.extend(["--out", str(work)])
    if key in {"water_pour", "shuffle"}:
        cmd.extend(["--source", str(replay / "native_sources")])
    if args.records_root:
        cmd.extend(["--records-root", str(args.records_root.resolve())])
    expected = [name + ".json"]
    if args.prepare and key != "paper_plane":
        cmd.append("--prepare")
    else:
        expected.append(name + ".npz")
    return commands + [cmd], expected


def plan(args, env, work):
    """List commands and required outputs relative to a fresh per-run directory."""
    key, variant = args.task, args.variant
    py = [env["SW_PY"], "-B"]
    folder = f"tasks/{task_group(key)}/{key}"
    density = (["--per-cell", str(args.per_cell)] if args.per_cell is not None else [])
    if variant == "trajectory":
        return trajectory(args, py, work)
    if variant == "film":
        cmd = py + ["Rendering/harness/film/check_clip.py", f"{folder}/shot.json",
                    "--out", str(work / "reference.json")]
        if args.film_root:
            cmd.extend(["--film-root", str(args.film_root.resolve())])
        if args.prepare:
            cmd.append("--prepare")
        commands, expected = [cmd], ["reference.json"]
        if args.records_root:
            commands.append(py + ["tasks/check_shots.py", f"{folder}/shot.json",
                                  str(args.records_root.resolve()), str(work / "records.json")])
            expected.append("records.json")
        return commands, expected
    if key == "paper_plane":
        scene = py + [f"{folder}/scene.py"]
        track = py + [f"{folder}/flight.py", f"{folder}/flight.json", "--out", str(work)]
        commands = [scene + ["inputs"], py + [f"{folder}/check_geometry.py", str(work / "geometry")], track]
        expected = ["inputs.json", "geometry/comparison.json", "flight.npz", "flight.json"]
        if not args.prepare:
            opts = ["--shell-only"] if variant == "shell" else []
            commands.append(scene + ["simulate", *opts])
            # Keep the raw comparison even if throw or glide acceptance fails.
            commands.append(track + ["--run", str(work / "run")])
            commands.append(scene + ["verify", *opts])
            expected.extend(["physics.log", "run/stats.csv", "throw.json", "flight_comparison.json"])
            if variant == "coupled":
                expected.extend(["glide.json", "timing.json", "run/ledger.csv"])
            else:
                expected.append("timing.json")
        return commands, expected
    if (key, variant) in PARTICLES:
        spec = PARTICLES[key, variant]
        cmd = py + ["String_World/harness/mpm/trajectory.py", f"{folder}/{spec}"] + density
        if args.prepare:
            return [cmd + ["--prepare"]], ["inputs.json"]
        return [cmd], ["inputs.json", "comparison.json", "run/shells.npz" if variant == "scripted" else "run/log.npz"]
    if (key, variant) in FEM_SCENES:
        name = FEM_SCENES[key, variant]
        source = "String_World/solvers/FEM"
        config = f"{source}/app/config/{name}.json"
        check = py + ["String_World/harness/fem/check_run.py", config]
        run = str(work / "run")
        commands = [check + ["--out", str(work / "inputs.json")]]
        expected = ["inputs.json"]
        if not args.prepare:
            solve = [env["SW_CS_RUN"], config, "--output", run]
            compare = py + ["tasks/fem_shots.py", key, run, str(work / "motion_comparison.json")]
            if variant == "contact":
                solve = [env["SW_CS_RUN_CONTACT"], config, "--output", run, "--contact-samples", "11", "10"]
                compare.append("--contact")
            if args.records_root:
                compare.extend(["--records-root", str(args.records_root.resolve())])
            commands.extend([solve, check + ["--run", run, "--out", str(work / "timing.json")]])
            expected.extend(["timing.json", "run/stats.csv", "motion_comparison.json"])
            if key == "harp":
                commands += [py + [f"{source}/tool/analyze_harp.py", run, "--notes", "tasks/daily_life/harp/arpeggio.json",
                                   "--settle", "0.3", "--channel", "1"],
                             py + [f"{source}/tool/harp_sound.py", run, "--out", str(work / "performance.wav"),
                                   "--report", str(work / "sound.json")]]
                expected += ["run/analysis.json", "run/notes_analysis.json", "performance.wav", "sound.json"]
                compare.extend(["--sound", str(work / "performance.wav")])
            commands.append(compare)
        return commands, expected
    if (key, variant) == ("water_pour", "robot"):
        # Reuse the original source poses and the 61–83 s water task without copying either.
        key, variant = "cell_culture", "pour"
    if key in HANDS:
        recipe = HANDS[key]
        stages = recipe.prepare if args.prepare else recipe.execute
        expected = recipe.inputs if args.prepare else recipe.results
        return [["bash", "-e", f"{folder}/run.sh", s] for s in stages.split()], expected.split()
    if variant == "audio":
        commands = [["bash", "tasks/Olympics/basketball/audio/make_set.sh", "bb"]]
        if args.prepare:
            commands = [py + ["tasks/Olympics/basketball/audio/gen_dribble.py", "--name", "bb"]]
        expected = ["basketball/audio/inputs/bb.json"]
        if not args.prepare:
            expected += ["basketball/audio/out/bb_shoot.json", "basketball/audio/out/bb_labels.json",
                         "basketball/audio/out/bb_az*.wav"]
        return commands, expected
    if variant == "probes":
        names = ["tension", "thickness", "count", "two_strings", "vibration", "loudness", "slip_off"]
        commands = [["bash", "tasks/daily_life/harp/tactile/probes/run.sh", name,
                    "prepare" if args.prepare else "measure"] for name in names]
        inputs = [f"harp/tactile/probes/inputs/{name}.json" for name in names]
        traces = [f"harp/tactile/out/task_{name}_tacmap.npz" for name in names]
        if args.reuse_device:
            commands = [cmd[:-1] + ["prepare"] for cmd in commands]
            commands.append(py + ["String_World/harness/fem/segment_driver.py", "harp/tactile/probes/inputs",
                                  "harp/tactile/out", str(len(names))])
            commands.extend(py + ["String_World/sensors/tactile/backends/fem/tactile_from_run.py",
                                  str(work / "fem" / ("tactile_task_" + name)), "--out", str(work / trace)]
                            for name, trace in zip(names, traces))
        return commands, inputs if args.prepare else inputs + traces
    if key in AUDIO:
        if key == "harp":
            notes = ["A4"]
            if variant == "all47":
                layout = ROOT / "String_World/solvers/FEM/asset/harp/harp_layout.json"
                notes = [s["name"] for s in json.loads(layout.read_text())["strings"]]
            commands = [py + [f"{folder}/make_pluck.py", note] for note in notes]
            if args.reuse_device:
                tools = "String_World/solvers/FEM/tool"
                commands.append(py + ["String_World/harness/fem/segment_driver.py", "harp/inputs",
                                      "harp/out", str(len(notes))])
                for note in notes:
                    stem = "av_pluck_" + note
                    trial = str(work / "fem" / stem)
                    out = str(work / "harp/out" / stem)
                    commands.extend([py + [f"{tools}/harp_sound.py", trial, "--out", out + ".wav",
                                          "--report", out + "_sound.json"],
                                     py + [f"{tools}/analyze_harp.py", trial]])
            elif not args.prepare:
                commands = [["bash", f"{folder}/run_all47.sh"] if variant == "all47"
                            else ["bash", f"{folder}/run_pluck.sh", "A4"]]
        elif key == "shakebox":
            commands = [py + [f"{folder}/gen_shake.py", mode, "--name", "shake_" + mode]
                        for mode in ("loose", "fixed")]
            if not args.prepare:
                commands = [["bash", f"{folder}/make_pair.sh", "shake"]]
        else:
            commands = [["bash", f"{folder}/run_set.sh"]]
            if args.prepare or args.reuse_device:
                commands[0].append("--prepare")
            if args.reuse_device:
                commands.append(py + ["String_World/harness/fem/segment_driver.py", key + "/inputs",
                                      key + "/out", str(AUDIO[key])])
            if not args.prepare:
                sound = "accident_sound" if key == "clutter" else "drop_sound"
                commands.append(py + [f"{folder}/{sound}.py"])
        expected = [key + "/inputs/*.json"]
        if not args.prepare:
            report = "*_sound.json" if key in {"harp", "shakebox"} else "labels.json"
            expected.extend([key + "/out/*.wav", key + "/out/" + report])
        return commands, expected
    if variant == "tactile":
        if args.prepare:
            return [py + ["String_World/sensors/tactile/backends/mujoco/tests/verify.py"]], [
                "validation/tactile_mujoco/verify.json"]
        scenes = [name for name, owner in OWNER.items() if owner == key]
        check = py + ["tasks/check_tactile.py", *scenes, "--out", str(work / "comparison.json")]
        if args.exact:
            check.append("--exact")
        return [py + ["tasks/tactile.py", *scenes], check], ["comparison.json"] + [
            f"{key}/tactile/out/{scene}/{name}" for scene in scenes
            for name in ("summary.json", "tacmap.npz", "states.npz", f"{scene}.xml", "view.json")]
    if key in RECORDINGS:
        root = args.replay_root
        commands = replay_inputs(args, py, key)
        if variant == "pour":
            folder = "tasks/daily_life/cell_culture/pour"
            env["SW_CELL_CULTURE_REPLAY"] = str(root / key / "replay")
            commands += [py + [f"{folder}/check.py", "inputs", str(work / "inputs.json")]]
            robot = args.task == "water_pour"
            expected = ["inputs.json"]
            measure = py + ["tasks/daily_life/water_pour/measure.py", str(root / key / "replay/native_sources")]
            if robot:
                commands.append(measure + [str(work / "clock.json")])
                expected.append("clock.json")
            if args.prepare:
                return commands, expected
            env["RUN"] = str(work / "cell_culture/pour/run")
            capture = ["--quarter-ticks", "8521", "8865"] if robot else []
            if args.wall_tick is not None:
                capture += ["--wall-tick", str(args.wall_tick)]
            commands += [["bash", f"{folder}/run.sh", "simulate", *capture, *density],
                         py + [f"{folder}/check.py", "result", str(work / "comparison.json"), *density]]
            expected.extend(["cell_culture/pour/run/run.json", "comparison.json"])
            if robot:
                expected.append("cell_culture/pour/run/samples.json")
                # The film traces refer to specific IDs and particle volumes from
                # the original lattice. Keep all solver samples and cup checks.
                if not density:
                    commands.append(measure + [str(work / "transport.json"), "--run", env["RUN"]])
                    commands.append(py + ["tasks/daily_life/water_pour/trajectory.py", "--source",
                                          str(root / key / "replay/native_sources"), "--out", str(work),
                                          "--run", env["RUN"]])
                    expected.extend(["transport.json", "flow_comparison.json"])
                if args.wall_tick is not None:
                    commands.append(py + ["tasks/daily_life/water_pour/check_window.py", "--source",
                                          str(root / key / "replay/native_sources"), "--run", env["RUN"],
                                          "--tick", str(args.wall_tick), "--out", str(work / "wall.json")])
                    expected.extend(["cell_culture/pour/run/wall.npy", "wall.json"])
            return commands, expected
        if args.prepare:
            return commands, []
        commands.append(py + ["String_World/harness/adapters/surface_replay.py", str(root / key),
                              "--out", str(work / "frames.json")])
        return commands, ["frames.json"]
    if key == "robot_arm_lab":
        return [py + [f"{folder}/verify.py", "--assets", env["SW_ARM_ASSETS"],
                      "--output", str(work / "report.json")]], ["report.json"]
    if key == "surgery":
        commands = [py + [f"{folder}/inspect_replay.py", "--report", str(work / "recording.json")],
                    py + [f"{folder}/test_replay.py"]]
        if args.prepare or variant == "recording":
            return commands, ["recording.json"]
        commands.append(["bash", f"{folder}/replay.sh", "both", "3", "132", str(work / "surgery")])
        return commands, ["recording.json", "surgery/runs/both.npz"]
    if key == "basketball":
        commands = [py + [f"{folder}/verify.py", "--kinematics", "--report", str(work / "recording.json")]]
        if args.prepare or variant == "recording":
            return commands, ["recording.json"]
        if variant == "olympics":
            suite = work / "O01/olympics/all"
            commands.extend([["bash", f"{folder}/olympics.sh", "all"],
                             ["bash", f"{folder}/olympics.sh", "verify", str(suite)]])
            return commands, ["recording.json", "O01/olympics/all/suite.json"]
        commands.extend([["bash", f"{folder}/basketball.sh", mode] for mode in ("walk", "shot")])
        return commands, ["recording.json", "O01/walk/score.json", "O01/shot-scheduled/evidence/check.json"]
    raise ValueError(f"Unknown task {key}")


def digest(path):
    with path.open("rb") as stream:
        hash_ = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            hash_.update(block)
        return hash_.hexdigest()


def inspect_outputs(args, work, patterns):
    results = {}
    for pattern in patterns:
        files = sorted(work.glob(pattern))
        count = 1
        if "*" in pattern:
            if args.task in AUDIO:
                count = 47 if args.variant == "all47" else AUDIO[args.task]
            elif args.variant == "audio":
                count = 7
            elif args.task == "cardtable":
                count = 2
            elif args.task == "jenga":
                count = 5
        if len(files) != count:
            raise ValueError(f"Expected {count} files for {pattern}, got {len(files)}")
        for file in files:
            if not file.is_file() or not file.stat().st_size or not file.resolve().is_relative_to(work):
                raise ValueError(f"Missing, empty or external output {file}")
            if file.suffix == ".json":
                data = json.loads(file.read_text())
                if file.name == "reference.json" and args.variant == "film" and not args.prepare:
                    shot = json.loads((ROOT / "tasks" / task_group(args.task) / args.task / "shot.json").read_text())
                    if (data.get("verified_reference") is not True or data.get("solver_steps") != 0
                            or any(data.get(k) != shot[k] for k in ("clip", "frames", "fps", "sha256",
                                                                     "decoded_sha256", "frame_sha256", "panel_sha256"))):
                        raise ValueError("Film reference differs from its task's shot record")
                if file.name == "frames.json" and (data["frames"], data["fps"], data["dynamics_steps"]) != (900, 30, 0):
                    raise ValueError(f"Unexpected recording timeline in {file}")
                if file.name == "recording.json":
                    check_capture(args.task, data)
                if file.name == "suite.json" and (not data["passed"] or len(data["tasks"]) != 5):
                    raise ValueError("Incomplete basketball suite")
                if file.name == "bb_labels.json" and len(data["clips"]) != 7:
                    raise ValueError("Incomplete dribble audio")
                if file.name == "labels.json" and len(data["clips"]) != AUDIO[args.task]:
                    raise ValueError(f"Incomplete label set in {file}")
                if args.variant == "performance":
                    check_performance(file.name, data)
            if file.suffix == ".wav":
                with wave.open(str(file), "rb") as clip:
                    if clip.getnframes() == 0 or clip.getframerate() <= 0:
                        raise ValueError(f"Empty audio in {file}")
            if file.suffix == ".npz":
                try:
                    with zipfile.ZipFile(file) as archive:
                        names = archive.namelist()
                        if (not names or len(set(names)) != len(names)
                                or not all(key.endswith(".npy") for key in names) or archive.testzip()):
                            raise ValueError(f"Missing or corrupt arrays in {file}")
                except zipfile.BadZipFile as error:
                    raise ValueError(f"Invalid array archive {file}") from error
            results[str(file.relative_to(work))] = {"bytes": file.stat().st_size, "sha256": digest(file)}
    return results


def check_capture(task, data):
    if data.get("dynamics_steps") != 0:
        raise ValueError("A recorded motion must report zero dynamics steps")
    if task == "basketball":
        clips = data.get("clips", {})
        heights = [row["max_height_error_mm"] for row in clips.values()]
        if (set(clips) != {"Special", *(f"A{i}" for i in range(1, 9))}
                or data.get("kinematics") is not True or data.get("fps") != 50
                or sum(row["frames"] for row in clips.values()) != 2915
                or clips["Special"]["frames"] != 608 or not all(0 <= h <= .501 for h in heights)
                or round(max(heights), 6) != data.get("max_height_error_mm")):
            raise ValueError("Incomplete basketball kinematics or excessive height error")
    elif task == "surgery":
        scene = json.loads((ROOT / "tasks/daily_life/surgery/replay/scene.json").read_text())
        if (tuple(data.get(k) for k in ("frames", "fps", "nodes", "parts")) != (15284, 24, 988, 243)
                or data.get("trace_sha256") != scene["traceHash"]):
            raise ValueError("Incomplete surgery capture or incorrect trace")
    else:
        raise ValueError("Unexpected capture report")


def check_performance(name, data):
    if name not in {"analysis.json", "notes_analysis.json"}:
        return
    score = json.loads((ROOT / "tasks/daily_life/harp/arpeggio.json").read_text())["notes"]
    events = [(hand, item["note"], item["t_pluck"]) for hand in ("left", "right") for item in score[hand]]
    if name == "notes_analysis.json":
        actual = [(row["hand"], row["note"], row["t"]) for row in data]
        if (len(actual) != 56 or actual != events
                or not all(math.isfinite(row[k]) and row[k] > 0 for row in data for k in ("force_N", "target_mm"))):
            raise ValueError("Missing or invalid pluck events")
    else:
        if not {event[1] for event in events}.issubset(data):
            raise ValueError("A played string has no spectrum")
        for key, note in data.items():
            if (not all(math.isfinite(note[k]) and note[k] > 0 for k in ("f0", "peak", "T60", "fmax", "amp_mm"))
                    or not math.isfinite(note["cents"])):
                raise ValueError(f"Invalid spectrum or decay for {key}")


def execute(args, work, env, receipt):
    work.mkdir(parents=True, exist_ok=False)
    (work / "logs").mkdir()
    path = work / "receipt.json"
    print(f"Run directory {work}", flush=True)

    def save():
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(receipt, indent=2, allow_nan=False) + "\n")
        temporary.replace(path)

    start = time.monotonic()
    receipt.update(status="running", steps=[])
    save()
    try:
        for i, command in enumerate(receipt["commands"], start=1):
            log = work / "logs" / f"{i:02}.log"
            step = {"log": str(log.relative_to(work)), "status": "running"}
            receipt["steps"].append(step)
            save()
            print(f"[{i}/{len(receipt['commands'])}] {shlex.join(command)}", flush=True)
            step_start = time.monotonic()
            with log.open("x") as output:
                result = subprocess.run(command, cwd=ROOT, env=env, stdout=output, stderr=subprocess.STDOUT)
            step["elapsed_seconds"] = round(time.monotonic() - step_start, 3)
            step["log_sha256"] = digest(log)
            step.update(returncode=result.returncode, status="failed" if result.returncode else "done")
            if result.returncode:
                raise ValueError(f"Stage {i} exited with {result.returncode}. See {log}")
        receipt["outputs"] = inspect_outputs(args, work, receipt["expected"])
        if args.realtime and not args.prepare:
            receipt["timing"] = realtime.report(args.task, work)
        if args.variant == "tactile" and (work / "comparison.json").is_file():
            receipt["arrays_equal"] = all(r["arrays_equal"] for r in json.loads((work / "comparison.json").read_text()))
            if not receipt["arrays_equal"]:
                print(f"Historical sensor arrays differ. See {work / 'comparison.json'}")
        receipt["status"] = "prepared" if args.prepare else "completed"
    except BaseException as error:
        receipt.update(status="failed", error=str(error))
        # A complete native solve can fail a later physical gate. Preserve
        # its measured cost, without promoting that run to a successful one.
        if args.realtime and not args.prepare:
            try:
                receipt["timing"] = realtime.report(args.task, work)
            except (OSError, ValueError, KeyError, TypeError):
                pass
        raise
    finally:
        receipt["elapsed_seconds"] = round(time.monotonic() - start, 3)
        save()
        if "timing" in receipt:
            print("Native timing", json.dumps(receipt["timing"]), flush=True)
    print(receipt["status"], path)


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("task", nargs="?", choices=sorted(VARIANTS))
    p.add_argument("--variant", help="See --list for choices. The first variant is the default.")
    p.add_argument("--realtime", action="store_true",
                   help="Time the original physics task with its native solver and clock")
    p.add_argument("--per-cell", type=int, help="With --realtime only. Particles per axis in each MPM cell")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--list", action="store_true", help="List stable task IDs and variants")
    mode.add_argument("--plan", action="store_true", help="Print inputs, commands and outputs without writing")
    mode.add_argument("--check", action="store_true", help="Check installed prerequisites without running")
    mode.add_argument("--setup", action="store_true", help="Install pinned dependencies only")
    p.add_argument("--prepare", action="store_true", help="Only prepare or inspect inputs. Skip CUDA builds and solves.")
    p.add_argument("--out", type=Path, help="Fresh external run directory")
    p.add_argument("--replay-root", type=Path, help="External replay cache, with a directory per ID")
    p.add_argument("--film-root", type=Path, help="Existing W2 clips for offline reference checks")
    p.add_argument("--records-root", type=Path, help="Optional original W2 production records")
    p.add_argument("--from-dir", type=Path, help="Offline archive parts")
    p.add_argument("--exact", action="store_true", help="Require identical historical tactile arrays")
    p.add_argument("--wall-tick", type=int, help="water_pour robot only. Capture one full quarter interval at solver rate")
    p.add_argument("--python", help="Interpreter for uv. Defaults to 3.12 for touch and AERO, 3.11 otherwise.")
    p.add_argument("--wasm-archive", type=Path)
    p.add_argument("--jobs", type=int, default=4, help="FEM compilation parallelism")
    p.add_argument("--arch", type=int, help="CUDA architecture, for example 90")
    p.add_argument("--deps", type=Path, help="Offline FEM build dependency directory")
    p.add_argument("--no-device-probe", action="store_true", help="Cross-compile FEM without querying GPU hardware")
    p.add_argument("--reuse-device", action="store_true",
                   help="Keep one CUDA process per segmented policy or supported FEM batch")
    args = p.parse_args(argv)
    if args.per_cell is not None and not args.realtime:
        p.error("--per-cell requires --realtime")
    if args.list:
        return args
    if not args.task:
        p.error("Choose a task or --list")
    if args.realtime:
        if args.wall_tick is not None:
            p.error("Use a separate reference run for --wall-tick")
        try:
            args.benchmark = realtime.settings(args.task, args.variant, args.per_cell)
        except ValueError as error:
            p.error(str(error))
        args.variant = args.benchmark["variant"]
        if not args.benchmark["sampling_changed"]:
            args.per_cell = None
    options = VARIANTS[args.task]
    args.variant = args.variant or options[0]
    if args.task == "bread" and args.variant == "knife":
        args.variant = "trajectory"
    if args.variant not in options:
        p.error(f"{args.task} supports {', '.join(options)}")
    if args.exact and (args.variant != "tactile" or args.prepare):
        p.error("--exact applies to a full tactile run")
    if args.wall_tick is not None and ((args.task, args.variant) != ("water_pour", "robot")
                                      or args.prepare or not 8521 <= args.wall_tick < 8865):
        p.error("--wall-tick needs a full water_pour robot run and a tick from 8521 through 8864")
    if args.film_root and args.variant != "film":
        p.error("--film-root requires --variant film")
    if args.records_root and args.variant not in {"film", "trajectory"} and (
            (args.task, args.variant) not in FEM_SCENES or args.prepare):
        p.error("--records-root requires film, trajectory, or a full harp performance or shuffle simulation")
    if (args.from_dir or args.replay_root) and not (
            (args.task in RECORDINGS and args.variant in {"recording", "pour"})
            or (args.task in {"shuffle", "bread"} and args.variant == "trajectory")
            or (args.task == "water_pour" and args.variant in {"robot", "trajectory"})):
        p.error("Replay caches apply only to downloaded surface recordings")
    if args.no_device_probe and args.arch is None:
        p.error("--no-device-probe needs --arch")
    if args.reuse_device and (args.prepare or (args.task not in SEGMENTED and (args.task, args.variant) not in BATCH)):
        p.error("--reuse-device requires a segmented bimanual run, drop set, clutter, harp all47 or harp probes")
    if args.jobs < 1:
        p.error("--jobs must be positive")
    args.bundled_scenes = bool(args.records_root and args.variant == "trajectory"
                               and args.task in {"water_pour", "bread", "shuffle"}
                               and not (args.from_dir or args.replay_root)
                               and (args.records_root / "scenes").is_dir())
    return args


def main(argv=None):
    args = parse(argv)
    if args.list:
        if args.realtime:
            for key, (variant, solver, reference) in realtime.SCENES.items():
                option = f"--per-cell 1..{reference} (default {reference})" if reference else "fixed"
                print(f"{key:16} {variant:12} {solver:28} {option}")
            return
        for key, options in sorted(VARIANTS.items()):
            print(f"{key:16} {' '.join(options)}")
        return
    base = external(os.environ.get("SW_OUT") or ROOT.parent / "String_World_runs")
    args.replay_root = external(args.replay_root or base / "replays")
    engine = runtime(base, args.task, args.variant)
    dirname = "RUN" if args.plan or args.check or args.setup else f"{args.variant}-{uuid.uuid4().hex[:12]}"
    work = external(args.out or base / "reproductions" / args.task / dirname)
    if args.setup:
        engine.install(args)
    env = engine.environment(work)
    env["SW_FEM_REUSE"] = "1" if args.reuse_device else "0"
    commands, expected = plan(args, env, work)
    receipt = dict(task=args.task, variant=args.variant, preparation=args.prepare, profile=engine.profile,
                   python=engine.python_version, pins=PINS[engine.profile], build=engine.build, commands=commands, expected=expected)
    if args.realtime:
        receipt["realtime"] = args.benchmark
    if args.task in SEGMENTED or (args.task, args.variant) in BATCH:
        receipt["reuse_device"] = args.reuse_device
    if args.bundled_scenes:
        receipt["bundled_scenes"] = True
    if args.plan:
        print(json.dumps(receipt, indent=2))
        return
    preparation = args.prepare or (args.task == "surgery" and args.variant == "recording")
    versions, issues = engine.inspect(env, preparation=preparation, hardware=not args.setup)
    if issues:
        detail = "\n".join(issues)
        if not args.setup:
            detail += "\nRun --setup with the same task, variant and preparation options."
        raise ValueError(detail)
    if args.setup:
        print("Installed", engine.profile, engine.python)
        return
    if args.check:
        print(json.dumps(versions, indent=2))
        return
    receipt["runtime"] = versions
    sources = {Path(__file__).resolve(), ROOT / "tasks/runtime.py", ROOT / "tasks" / task_group(args.task) / args.task / "README.md"}
    task = ROOT / "tasks" / task_group(args.task) / args.task
    if args.realtime:
        sources.add(ROOT / "tasks/realtime.py")
        if engine.profile == "mpm":
            mpm = ROOT / "String_World/solvers/MPM"
            sources.update(mpm.glob("*.py"))
            if args.task == "water_pour":
                sources.update((mpm / "extensions").glob("*.py"))
                sources.add(ROOT / "tasks/daily_life/cell_culture/pour/configs/pour.json")
    # Include controllers imported by shell recipes even when they are absent
    # from the top-level command line. Offline numerical readers use a subset.
    if args.variant not in {"trajectory", "film", "recording"}:
        sources.update(p for p in task.rglob("*") if p.is_file() and p.suffix in {".py", ".sh", ".cpp", ".cmake"})
    if engine.profile == "fem":
        fem = ROOT / "String_World/harness/fem"
        sources.update(fem / name for name in ("meshes.py", "fc_util.py", "segments.py", "audio.sh"))
        sources.add(ROOT / "String_World/env.sh")
    if args.task == "harp" and args.variant in {"simulation", "all47"}:
        stock = ROOT / "String_World/solvers/FEM"
        sources.update((stock / "asset/harp/harp_layout.json", stock / "app/config/harp_pluck_angled.json"))
        if args.variant == "simulation":
            sources.add(task / "configs/av_pluck_A4.json")
        else:
            sources.update((task / "configs").glob("av_pluck_*.json"))
    if args.bundled_scenes:
        case = "cell_culture" if args.task == "water_pour" else args.task
        sources.add(ROOT / "tasks/daily_life" / case / "replay/files.json")
    sources.update(path for path in task.glob("*.json") if path.name in {
        "shot.json", "flight.json", "observations.json", "arpeggio.json", "knife.json", "flow.json"})
    if args.task == "water_pour" and args.variant in {"trajectory", "film", "robot"}:
        sources.update((ROOT / "tasks/daily_life/water_pour/measure.py", ROOT / "tasks/daily_life/cell_culture/pour/sampling.py"))
    if args.task == "paper_plane":
        sources.update((task / "flight.py", task / "loads.py", task / "dryer.py", task / "housing.json"))
        aero = ROOT / "String_World/solvers/AERO"
        models = aero / "asset/aero"
        sources.add(aero / "app/config/aero/teaser_rig_h100.json")
        sources.update(models / name for name in ("throw_motion_rig_h100.npz", "dryer_arm_pose_rig.npz",
                                                  "plane_a4.obj", "dryer_rig.obj"))
        sources.update(p for p in (models / "robot").rglob("*") if p.suffix.lower() in {".stl", ".urdf"})
    if args.task == "bread" and args.variant == "trajectory":
        sources.update((task / "playback.py", ROOT / "Rendering/harness/film/sampling.py"))
    if args.task in {"shuffle", "harp", "snowball", "water_pour"} and args.variant == "trajectory":
        sources.update((task / "camera.json", ROOT / "Rendering/harness/film/camera.py"))
    if args.task == "paper_plane":
        sources.add(ROOT / "Rendering/harness/film/camera.py")
        if args.variant in {"coupled", "shell"}:
            sources.add(ROOT / "String_World/harness/aero/verify.py")
            if args.variant == "shell":
                sources.add(ROOT / "String_World/solvers/AERO/app/config/aero/teaser_rig_h100_shell_only.json")
    if args.task in {"harp", "shuffle"} and args.variant in {"trajectory", "film"}:
        sources.add(ROOT / "tasks/fem_shots.py")
    if args.task in {"harp", "shuffle"} and args.variant in {"trajectory", "contact", "performance"}:
        sources.add(task / "motion.py")
        if args.task == "harp":
            sources.add(ROOT / "String_World/harness/measurements/pitch.py")
            sources.update(ROOT / "String_World/solvers/FEM/asset/harp" / file
                           for file in ("harp_strings.json", "motion.npz"))
        else:
            sources.add(ROOT / "String_World/harness/measurements/surface_gap.py")
    if args.variant == "pour" or args.task == "water_pour" and args.variant == "robot":
        sources.update((ROOT / "tasks/daily_life/cell_culture/pour").glob("*.py"))
    if args.wall_tick is not None:
        sources.add(ROOT / "String_World/harness/measurements/cup_path.py")
    if args.variant == "pour" or args.task == "water_pour" and args.variant in {"trajectory", "robot"}:
        sources.update((ROOT / "String_World/harness/measurements/cup.py",
                        ROOT / "tasks/daily_life/cell_culture/pour/containment.py",
                        ROOT / "tasks/daily_life/cell_culture/pour/out/run/run.json"))
    if args.task in SEGMENTED or args.reuse_device:
        sources.update(ROOT / "String_World/harness/fem" / name
                       for name in ("segments.py", "segment_driver.py", "segments.cpp", "segments.cmake"))
    for command in commands:
        sources.update(ROOT / value for value in command if value.endswith((".py", ".sh", ".json"))
                       and value.startswith(("String_World/", "Rendering/", "tasks/")))
    receipt["sources"] = {str(p.relative_to(ROOT)): digest(p) for p in sorted(sources)}
    if (ROOT / ".git").exists() and shutil.which("git"):
        git = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, capture_output=True)
        if not git.returncode:
            receipt["base_revision"] = git.stdout.strip()
    if engine.build and not args.prepare:
        receipt["solver"] = {"sha256": digest(Path(env[BINARY[engine.build]])), "gpu": env["CUDA_VISIBLE_DEVICES"]}
        if args.reuse_device:
            driver = Path(env[BINARY[engine.build]]).with_name("cs_segments")
            receipt["solver"]["segment_driver_sha256"] = digest(driver)
    if engine.profile == "aero" and not args.prepare:
        binary = Path(env["SW_AERO_RUN"])
        if args.variant == "shell":
            binary = binary.with_name("cs_run")
        receipt["solver"] = {"sha256": digest(binary), "gpu": env["CUDA_VISIBLE_DEVICES"]}
    if engine.profile == "mpm" and not args.prepare:
        receipt["solver"] = {"gpu": env["CUDA_VISIBLE_DEVICES"], "lock": digest(ROOT / "String_World/solvers/MPM/uv.lock")}
    execute(args, work, env, receipt)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error))
