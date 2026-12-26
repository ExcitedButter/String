"""Check every supported task plan and the fail-closed launcher using the standard library."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tasks import run, runtime, suite, verify_experience


class Plans(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.base = Path(folder.name).resolve()
        self.env = patch.dict(os.environ, {"SW_OUT": str(self.base), "SW_PY": sys.executable})
        self.env.start()
        self.addCleanup(self.env.stop)

    def invoke(self, *argv):
        out = StringIO()
        with redirect_stdout(out):
            run.main(argv)
        return out.getvalue()

    def test_hand_stages_keep_output_paths_intact(self):
        output = self.base / "双手 trial" / "results"
        executable = self.base / "python probe"
        executable.write_text('#!/bin/bash\nprintf "%s\\0" "$@" >> "$SW_OUT/calls"\n')
        executable.chmod(0o700)
        output.mkdir(parents=True)
        trace = output / "calls"
        env = dict(PATH=os.environ["PATH"], SW_OUT=str(output), SW_PY=str(executable))
        folders = {"battery": "prepare", "buckle": "prepare", "cardtable": "dry",
                   "cats_cradle": "s1gen", "childcap": "dry", "lockpick": "dry"}
        for task, stage in folders.items():
            with self.subTest(task=task):
                trace.write_bytes(b"")
                script = run.ROOT / "tasks" / run.task_group(task) / task / "run.sh"
                subprocess.run(["bash", "-e", script, stage], env=env, cwd=self.base, check=True,
                               capture_output=True)
                args = trace.read_text().split("\0")
                self.assertIn("-B", args)
                self.assertTrue(any(argument.endswith(".py") and (run.ROOT / "tasks" / run.task_group(task) / task / argument).is_file()
                                    for argument in args))
                self.assertFalse(any(argument.startswith("--") and " " in argument for argument in args))
                if task == "cats_cradle":
                    self.assertEqual(args[args.index("--root") + 1], str(output / task))

    def test_cradle_preserves_previous_results_and_solver_status(self):
        root = self.base / "绳子 test"
        script = run.ROOT / "tasks/daily_life/tactile/cats_cradle/run_sim.sh"
        solver = self.base / "spring probe"
        solver.write_text('#!/bin/bash\nprintf "%s\\n" "$1"\nexit 7\n')
        solver.chmod(0o700)
        env = dict(PATH=os.environ["PATH"], SW_OUT=str(self.base), SW_CS_RUN_SPRING=str(solver),
                   SW_SPRING_SRC=str(self.base))
        config = root / "configs/fd1.json"
        config.parent.mkdir(parents=True)
        config.write_text("{}\n")

        def stage(name):
            return subprocess.run(["bash", script, name, root], env=env, cwd=self.base,
                                  capture_output=True).returncode

        self.assertEqual(stage("../fd1"), 2)
        self.assertEqual(stage("missing"), 2)
        sentinel = root / "runs/fd1/original"
        sentinel.parent.mkdir(parents=True)
        sentinel.write_bytes(b"saved")
        self.assertEqual(stage("fd1"), 2)
        self.assertEqual(sentinel.read_bytes(), b"saved")
        sentinel.parent.rename(root / "runs/first")
        self.assertEqual(stage("fd1"), 7)
        log = root / "logs/fd1.log"
        contents = log.read_bytes()
        self.assertIn(os.fsencode(config), contents)
        self.assertEqual(stage("fd1"), 2)
        self.assertEqual(log.read_bytes(), contents)


    def test_pour_wall_capture_is_optional_and_bounded(self):
        plain = json.loads(self.invoke("water_pour", "--plan"))
        self.assertNotIn("--wall-tick", str(plain["commands"]))
        for tick in ("8521", "8730", "8864"):
            plan = json.loads(self.invoke("water_pour", "--plan", "--wall-tick", tick))
            command, = [c for c in plan["commands"] if "--quarter-ticks" in c]
            self.assertEqual(command[-2:], ["--wall-tick", tick])
            self.assertIn("tasks/daily_life/water_pour/check_window.py", plan["commands"][-1])
            self.assertIn("wall.json", str(plan))
        for opts in (("bread",), ("water_pour", "--prepare"), ("water_pour", "--variant", "scripted"),
                     ("water_pour", "--variant", "trajectory")):
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                self.invoke(*opts, "--plan", "--wall-tick", "8730")
        for tick in ("8520", "8865"):
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                self.invoke("water_pour", "--plan", "--wall-tick", tick)

    def test_registered_ids_and_readmes(self):
        tasks = runtime.ROOT / "tasks"
        nested = tasks / "daily_life/tactile"
        gallery = tasks / "daily_life/precise_force_control"
        ids = {p.parent.name for p in tasks.glob("*/*/README.md") if p.parent not in (nested, gallery)}
        tactile = {p.parent.name for p in nested.glob("*/README.md")}
        self.assertEqual(len(tactile), 19)
        self.assertTrue(ids.isdisjoint(tactile))
        ids.update(tactile)
        self.assertEqual(len(ids), 37)
        self.assertEqual(set(run.VARIANTS), ids)
        self.assertEqual({line.split()[0] for line in self.invoke("--list").splitlines()}, ids)
        for key in ids:
            guide = (runtime.ROOT / "tasks" / run.task_group(key) / key / "README.md").read_text()
            self.assertIn(f"tasks/run.py {key} --setup", guide)
            self.assertIn(f"tasks/run.py {key} --check", guide)
            self.assertIn(f"tasks/run.py {key}\n", guide)
            self.assertIn("receipt.json", guide)

    def test_daily_life_demo_folders(self):
        tasks = runtime.ROOT / "tasks"
        daily = tasks / "daily_life"
        videos = json.loads((tasks / "videos.json").read_text())
        force = (daily / "precise_force_control/README.md").read_text()
        tactile = (daily / "tactile/README.md").read_text()
        for text, start, stop in ((force, 1, 14), (tactile, 14, 33)):
            self.assertEqual(re.findall(r"\[Demo (\d+)\]", text),
                             [f"{i:02d}" for i in range(start, stop)])
        self.assertIn("dressing.mp4) | Put on a shirt", force)
        self.assertNotIn("Put on a shirt", tactile)
        for row in videos.values():
            if row["group"].split("/")[0] != "daily_life":
                continue
            n = int(row["demo"].split()[1])
            if n < 13:
                self.assertEqual(row["section"], "Precise Force Control")
            elif n <= 32:
                self.assertGreater(n, 13)  # Reserved for the archived film.
                self.assertEqual(row["section"], "Tactile")

    def test_release_clips_and_groups(self):
        import hashlib

        tasks = runtime.ROOT / "tasks"
        videos = json.loads((tasks / "videos.json").read_text(encoding="utf-8"))
        self.assertEqual({v["task"] for v in videos.values()}, set(run.VARIANTS))
        self.assertEqual(len(videos), 42)
        self.assertEqual(videos["foldplane"]["task"], "paper_plane")
        self.assertEqual({k for k, v in videos.items() if "alternate" in v},
                         {"box", "cloth", "rope", "shoelace", "cell_culture"})
        numbers = {(v["group"].split("/")[0], v["demo"]) for v in videos.values()}
        self.assertEqual(len(numbers), len(videos))
        self.assertEqual({v["demo"] for v in videos.values() if v["group"] == "daily_life/tactile"},
                         {f"Demo {i:02d}" for i in range(14, 33)})
        self.assertEqual({k for k, v in videos.items() if v["task"] == "basketball"},
                         {"A1", "A2", "A3", "A4", "A5"})
        for clip, item in videos.items():
            with self.subTest(clip=clip):
                key = item["task"]
                group = run.task_group(key)
                self.assertEqual(item["group"], group)
                self.assertRegex(item["demo"], r"^Demo [0-9]{2}$")
                if "alternate" in item:
                    alternate = item["alternate"]
                    replay = tasks / alternate["video"]
                    self.assertTrue(replay.resolve().is_relative_to(tasks / group / key))
                    self.assertEqual(hashlib.sha256(replay.read_bytes()).hexdigest(), alternate["sha256"])
                    self.assertEqual(alternate["frames"], 900)
                target = tasks / item["video"]
                self.assertTrue(target.resolve().is_relative_to(tasks / group / key))
                self.assertFalse(target.is_symlink())
                self.assertEqual(hashlib.sha256(target.read_bytes()).hexdigest(), item["sha256"])
                self.assertGreater(item["frames"], 0)
                for field in ("title", "description", "categories", "materials", "solver", "evidence"):
                    self.assertTrue(item[field])

    def test_review_lists_each_variant_once(self):
        index = (runtime.ROOT / "tasks/README.md").read_text(encoding="utf-8")
        section = index.split("## Task directory\n", 1)[1].split("\n## ", 1)[0]
        rows = [line for line in section.splitlines() if line.startswith("| [")]
        self.assertEqual(len(rows), len(run.VARIANTS))
        for row in rows:
            task, goal, rerun, earlier, pending = (s.strip() for s in row.strip("|").split("|"))
            key = task.split("]")[0].removeprefix("[")
            with self.subTest(task=key):
                self.assertIn(key, run.VARIANTS)
                self.assertTrue(goal)
                variants = []
                for cell in (rerun, earlier, pending):
                    if cell != "—":
                        self.assertRegex(cell, r"^`\w+`(, `\w+`)*$")
                        variants.extend(re.findall(r"`(\w+)`", cell))
                self.assertCountEqual(variants, run.VARIANTS[key])

    def test_grouped_recipes_use_the_same_contract_as_single_tasks(self):
        for name, count in (("trajectories", 6), ("archive", 12), ("cpu", 65), ("all", 65)):
            flags = [name, "--out", str(self.base / "results"), "--setup", "--records-root", str(self.base)]
            if name != "trajectories":
                flags.extend(["--replay-root", str(self.base), "--film-root", str(self.base)])
            if name == "all":
                flags.append("--reuse-device")
            setup, jobs, checks = suite.recipes(suite.parse(flags), self.base)
            self.assertEqual(len(jobs), count)
            self.assertTrue(setup)
            self.assertEqual(len({run.parse(job).out for job in jobs}), count)
            self.assertEqual(sum("--prepare" in job for job in jobs), 33 if name == "cpu" else 0)
            self.assertEqual(sum("--exact" in job for job in jobs), 7 if name in {"cpu", "all"} else 0)
            self.assertIn("full-trajectories" if name == "trajectories" else "archive", checks)
            for flags in setup + jobs:
                run.parse(flags)
        self.assertEqual(list(self.base.iterdir()), [])

    def test_suite_plans_avoid_execution_and_refuse_overwrites(self):
        flags = ["trajectories", "--plan", "--out", str(self.base / "test")]
        with redirect_stdout(StringIO()) as commands, patch("subprocess.run") as execute:
            self.assertEqual(suite.main(flags), 0)
            execute.assert_not_called()
        self.assertEqual(len(commands.getvalue().splitlines()), 7)
        self.assertIn("--require trajectories", commands.getvalue())
        self.assertFalse((self.base / "test").exists())
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
            suite.parse(["cpu", "--out", str(self.base)])

    def test_all_plans_resolve_without_running_commands(self):
        for key, variants in run.VARIANTS.items():
            for variant in variants:
                for extra in ([], ["--prepare"]):
                    with self.subTest(key=key, variant=variant, extra=extra):
                        data = json.loads(self.invoke(key, "--variant", variant, "--plan", *extra))
                        self.assertEqual(data["task"], key)
                        self.assertEqual(data["variant"], variant)
                        self.assertEqual(data["pins"], runtime.PINS[data["profile"]])
                        self.assertTrue(data["commands"])
                        for cmd in data["commands"]:
                            self.assertFalse(set(cmd) & {
                                "render", "capture", "video", "--viewer", "ffmpeg", "blender",
                            }, cmd)
                            self.assertFalse(any(arg.endswith((".mp4", ".html")) for arg in cmd), cmd)
                            for arg in cmd:
                                if arg.endswith((".py", ".sh")):
                                    self.assertTrue((runtime.ROOT / arg).is_file(), arg)
                            if key in run.HANDS:
                                recipe = (runtime.ROOT / cmd[2]).read_text()
                                self.assertRegex(recipe, r"(?m)^\s*" + re.escape(cmd[-1]) + r"\)")
                                self.assertNotRegex(recipe, r"(?m)^\s*(?:capture|video|render)\)")
                        for name in data["expected"]:
                            self.assertFalse(Path(name).is_absolute())
                            self.assertNotIn("..", Path(name).parts)
        self.assertEqual(list(self.base.iterdir()), [])

    def test_no_build_or_driver_for_input_generation(self):
        engine = runtime.Runtime(self.base, "fem", "buckle")
        env = engine.environment(self.base)
        env["CUDA_VISIBLE_DEVICES"] = ""
        with patch.object(runtime, "run", return_value=subprocess.CompletedProcess(
                [], 0, json.dumps({"python": "3.11.14", "packages": runtime.PINS["fem"]}))):
            self.assertFalse(engine.inspect(env, preparation=True)[1])
            env["SW_CS_RUN_PATCHED"] = str(self.base / "missing")
            messages = engine.inspect(env)[1]
            self.assertTrue(any("CUDA_VISIBLE_DEVICES" in message for message in messages))
            self.assertTrue(any("executable" in message for message in messages))

    def test_python_version_and_segment_driver(self):
        engine = runtime.Runtime(self.base, "fem", "buckle")
        env = engine.environment(self.base)
        env["SW_FEM_REUSE"] = "1"
        with patch.object(runtime, "run", return_value=subprocess.CompletedProcess(
                [], 0, json.dumps({"python": "3.12.3", "packages": runtime.PINS["fem"]}))):
            messages = engine.inspect(env, hardware=False)[1]
            self.assertTrue(any("Python 3.11" in issue for issue in messages))
            self.assertTrue(any("cs_segments" in issue for issue in messages))
        for key in run.SEGMENTED:
            self.assertTrue(json.loads(self.invoke(key, "--plan", "--reuse-device"))["reuse_device"])
            self.assertFalse(json.loads(self.invoke(key, "--plan"))["reuse_device"])
        for key, variant in run.BATCH:
            options = [key, "--variant", variant, "--plan"]
            standard = json.loads(self.invoke(*options))
            batch = json.loads(self.invoke(*options, "--reuse-device"))
            self.assertEqual(batch["expected"], standard["expected"])
            self.assertEqual(sum("String_World/harness/fem/segment_driver.py" in c
                                 for c in batch["commands"]), 1)

    def test_renderer_and_solver_ownership(self):
        def dirs(base):
            return {p.name for p in (runtime.ROOT / base).iterdir()
                    if p.is_dir() and not p.name.startswith((".", "__"))}

        self.assertEqual(dirs("String_Agent"), {"harness"})
        self.assertEqual(dirs("String_World"), {"solvers", "harness", "sensors"})
        self.assertEqual(dirs("String_World/harness"), {"adapters", "aero", "fem", "mpm", "measurements", "self_evolution"})
        self.assertEqual(dirs("String_World/sensors"), {"audio", "tactile"})
        self.assertEqual(dirs("String_World/sensors/tactile/backends"), {"fem", "mujoco"})
        self.assertEqual(dirs("Rendering"), {"source", "harness", "viewers", "CAD"})
        for entry in ("README.md", "preset.py", "finish.py", "render.py"):
            self.assertTrue((runtime.ROOT / "Rendering" / "CAD" / entry).is_file())
        self.assertTrue({"humanoid", "robot_arm", "manipulation", "subagents"} <= dirs("String_Agent/harness"))
        self.assertFalse(dirs("String_Agent/harness") & {"solver_adapters", "self_evolution", "soft_body"})

    def test_reject_unsafe_paths_and_invalid_combinations(self):
        (self.base / "link").symlink_to(runtime.ROOT, target_is_directory=True)
        for name in (runtime.ROOT, self.base / "link" / "subdir"):
            with self.assertRaisesRegex(ValueError, "external"):
                self.invoke("rope", "--plan", "--out", str(name))
        with redirect_stderr(StringIO()):
            for argv in (["basketball", "--variant", "tactile"], ["nut", "--exact"],
                         ["nut", "--from-dir", "."], ["rope", "--jobs", "0"]):
                with self.assertRaises(SystemExit):
                    self.invoke(*argv)

    def test_failed_stage_leaves_diagnostic_receipt_and_cannot_overwrite(self):
        work = self.base / "run"
        args = run.parse(["box"])
        receipt = {"commands": [[sys.executable, "-B", "-c", "print('input missing'); raise SystemExit(9)"],
                                [sys.executable, "-B", "-c", "raise AssertionError()"]], "expected": []}
        with redirect_stdout(StringIO()):
            with self.assertRaisesRegex(ValueError, "exited with 9"):
                run.execute(args, work, os.environ.copy(), receipt)
            with self.assertRaises(FileExistsError):
                run.execute(args, work, os.environ.copy(), receipt)
        saved = json.loads((work / "receipt.json").read_text())
        self.assertEqual(saved["status"], "failed")
        self.assertEqual(len(saved["steps"]), 1)
        self.assertEqual(saved["steps"][0]["returncode"], 9)
        self.assertIn("input missing", (work / "logs/01.log").read_text())

    def test_successful_process_alone_cannot_pass(self):
        args = run.parse(["box"])
        work = self.base / "missing"
        with redirect_stdout(StringIO()), self.assertRaisesRegex(ValueError, "frames.json"):
            run.execute(args, work, os.environ.copy(),
                        {"commands": [[sys.executable, "-B", "-c", "pass"]], "expected": ["frames.json"]})
        self.assertEqual(json.loads((work / "receipt.json").read_text())["status"], "failed")
        (work / "frames.json").write_text(json.dumps(dict(frames=899, fps=30, dynamics_steps=0)))
        with self.assertRaisesRegex(ValueError, "timeline"):
            run.inspect_outputs(args, work, ["frames.json"])

    def test_sensor_names_and_independent_recording_mode(self):
        for key in ("rope", "shoelace", "cell_culture"):
            plain = json.loads(self.invoke(key, "--plan"))
            touch = json.loads(self.invoke(key, "--variant", "tactile", "--exact", "--plan"))
            self.assertEqual(plain["profile"], "recording")
            self.assertEqual(touch["profile"], "touch")
            self.assertIn("--exact", touch["commands"][-1])
            self.assertEqual({k for k, v in run.OWNER.items() if v == key}, set(touch["commands"][0][3:]))

    def test_measurement_validation_detects_gaps_and_changed_values(self):
        data = {"sample_indices_inclusive": [10, 12], "channels": {"z": {"values": [1, 2, 4]}}}
        ref = dict(start_index=10, end_index=12, channel="z", statistic="delta", event_id="A", value=3)
        verify_experience.measure(data, ref)
        for field, value in (("value", 4), ("start_index", 8), ("end_index", 13)):
            with self.assertRaises(ValueError):
                verify_experience.measure(data, {**ref, field: value})
        data["channels"]["z"]["values"].pop()
        with self.assertRaisesRegex(ValueError, "samples"):
            verify_experience.measure(data, ref)

    def test_recording_reports_are_required_and_bound_to_a_task(self):
        for task in ("basketball", "surgery"):
            plan = json.loads(self.invoke(task, "--variant", "recording", "--plan"))
            self.assertEqual(plan["expected"], ["recording.json"])
            self.assertIn("--report", plan["commands"][0])
        scene = json.loads((runtime.ROOT / "tasks/daily_life/surgery/replay/scene.json").read_text())
        data = dict(frames=15284, fps=24, nodes=988, parts=243, dynamics_steps=0, trace_sha256=scene["traceHash"])
        run.check_capture("surgery", data)
        for changes in [dict(frames=15283), dict(dynamics_steps=1), dict(trace_sha256="wrong")]:
            with self.assertRaises(ValueError):
                run.check_capture("surgery", {**data, **changes})
        with self.assertRaises(ValueError):
            run.check_capture("basketball", data)


if __name__ == "__main__":
    unittest.main()
