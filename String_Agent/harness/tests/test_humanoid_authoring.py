"""Short tasks start from explicit inputs, outside the reusable harness."""

from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from harness.humanoid.authoring import ROOT, create, prepare, fresh
from harness.humanoid.model import inspect_task
from harness.humanoid.program import load_task
from harness.io import atomic_json, read_json
from harness.scaffold import create_task

from test_humanoid import fixture


class Authoring(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.root = self.base / "new task"
        _, self.names, _ = fixture(self.base)
        self.spec = dict(
            task_id="new",
            dt_s=0.002,
            joints=["left_arm", "right_leg"],
            time_s=[0, 0.01, 0.02],
            angles_rad=[[0, 0], [0.09, -0.14], [0, 0]],
        )
        self.inputs = dict(rig=self.base / "rig.json", scene=self.base / "scene.xml")

    def cli(self, *args, cwd=None, error=False):
        command = ROOT / "harness.sh" if cwd is None else cwd / "harness.sh"
        p = subprocess.run(
            ["bash", command, *args],
            cwd=cwd or self.base,
            env=dict(os.environ, H4D_PYTHON=sys.executable),
            text=True,
            capture_output=True,
            timeout=30,
        )
        self.assertEqual(p.returncode, 2 if error else 0, p.stderr)
        return p.stderr if error else p.stdout

    def test_shared_new_preserves_bimanual_default(self):
        data = json.loads(self.cli("new", "arm", "--object-id", "test"))
        self.assertEqual(data["profile"], "human_object_transfer")
        self.assertEqual(read_json(self.base / "arm/task.json")["pipeline"]["robot_setup_kind"], "yam_box")
        self.cli("new", "bad", "--object-id", "test", "--scene", "scene.xml", error=True)
        self.assertFalse((self.base / "bad").exists())

    def test_g1_defaults_without_loading_nearby_scene_or_answers(self):
        self.cli(
            "--out=created.json", "new", self.root, "--object-id", "new", "--profile", "humanoid_short"
        )
        data = read_json(self.base / "created.json")
        self.assertEqual((data["status"], data["axes"]), ("NEEDS_SCENE", 71))
        task = read_json(self.root / "task.json")
        self.assertEqual(task["pipeline"], {"profile": "humanoid_short"})
        self.assertFalse(
            {"scene.xml", "u.npz", "actions.npz", "trial", "research"}
            & {p.name for p in self.root.iterdir()}
        )
        self.assertIn("scene.xml", self.cli("humanoid", "prepare", ".", "rev", cwd=self.root, error=True))
        self.assertFalse((self.root / "rev").exists())
        self.assertEqual(create_task(self.base / "blank", "new", "humanoid_short")["axes"], 71)

    def test_custom_rig_uses_actual_home_targets_and_physics_clock(self):
        xml = self.base / "scene.xml"
        xml.write_text(
            xml.read_text()
            .replace('name="home"', 'name="home" ctrl=".1 .2 -.3 .15"')
            .replace('timestep=".001"', 'timestep=".0004"')
        )
        self.cli(
            "humanoid", "new", self.root, "--task-id", "new", "--rig", "rig.json", "--scene", "scene.xml"
        )
        result = json.loads(self.cli("humanoid", "prepare", ".", "rev01", cwd=self.root))
        self.assertEqual((result["samples"], result["axes"], result["stride"]), (100, 4, 5))
        _, records = load_task(result["manifest"])
        _, _, u = inspect_task(records)
        np.testing.assert_array_equal(u, np.tile([0.1, 0.2, -0.3, 0.15], (100, 1)))
        self.assertEqual(json.loads(self.cli("humanoid", "inspect", result["manifest"]))["axes"], 4)

    def test_no_scene_then_prepare_with_local_scene(self):
        create(self.root, "new", rig=self.inputs["rig"])
        (self.root / "scene.xml").write_bytes(self.inputs["scene"].read_bytes())
        out = prepare(self.root, self.root / "rev01")
        self.assertEqual(read_json(Path(out["snapshot"]) / "keys.json")["joints"], self.names)
        self.assertNotIn("joints", read_json(self.root / "keys.json"))

    def test_revisions_preserve_inputs_after_editing_the_draft(self):
        keys = self.base / "keys.json"
        atomic_json(keys, self.spec)
        create(self.root, "new", keys=keys, **self.inputs)
        one = prepare(self.root, self.root / "rev01")
        self.assertEqual(one["samples"], 10)
        self.assertEqual(one["held"], ["left_leg", "right_arm"])
        atomic_json(self.root / "keys.json", self.spec | {"angles_rad": [[0, 0], [0.01, 0.02], [0, 0]]})
        two = prepare(self.root, self.root / "rev02")
        for case, expected in ((one, [0, -0.14, 0.09, 0]), (two, [0, 0.02, 0.01, 0])):
            _, records = load_task(case["manifest"])
            _, _, u = inspect_task(records)
            np.testing.assert_array_equal(u[5], expected)
        atomic_json(self.root / "rev02/inputs/keys.json", {})
        with self.assertRaises((ValueError, RuntimeError)):
            load_task(two["manifest"])
        load_task(one["manifest"])

    def test_bad_keys_rollback_and_mismatched_id(self):
        for changes in [
            dict(task_id="other"),
            dict(dt_s=0.0015),
            dict(extra_free_body=[1]),
            dict(joints=["base", "right_arm"]),
            dict(angles_rad=[[0, 0], [0, 0], [0, 2]]),
        ]:
            with self.subTest(changes=changes):
                keys = self.base / "keys.json"
                atomic_json(keys, self.spec | changes)
                with self.assertRaises(ValueError):
                    create(self.root, "new", keys=keys, **self.inputs)
                self.assertFalse(self.root.exists())
        self.assertFalse(list(self.base.glob(".draft-*")))
        create(self.root, "new", **self.inputs)
        atomic_json(self.root / "keys.json", self.spec | dict(task_id="changed"))
        with self.assertRaises(ValueError):
            prepare(self.root, self.root / "rev01")
        self.assertFalse((self.root / "rev01").exists())

    def test_no_clobber_symlink_and_no_repository_output(self):
        with self.assertRaises(ValueError):
            fresh(ROOT / "must-not-exist")
        dest = self.base / "link"
        dest.symlink_to(self.root, target_is_directory=True)
        with self.assertRaises(FileExistsError):
            create(dest, "other")
        self.assertFalse(self.root.exists())
        create(self.root, "new", **self.inputs)
        with self.assertRaises(FileExistsError):
            create(self.root, "other")
        prepare(self.root, self.root / "rev01")
        with self.assertRaises(FileExistsError):
            prepare(self.root, self.root / "rev01")
        self.assertEqual(read_json(self.root / "task.json")["task_id"], "new")
        self.cli("--out", "empty/task.json", "humanoid", "new", "empty", "--task-id", "bad", error=True)
        self.assertFalse((self.base / "empty").exists())

    def test_direct_compile_help_and_receipts(self):
        help_text = self.cli("humanoid", "--help")
        for command in ("new", "prepare", "compile", "bind", "run", "inspect", "verify", "trace"):
            self.assertIn(command, help_text)
        atomic_json(self.base / "keys.json", self.spec)
        self.cli(
            "--out", "compiled.json", "humanoid", "compile", "rig.json", "scene.xml", "keys.json", "bound"
        )
        result = read_json(self.base / "compiled.json")
        self.assertEqual(result["samples"], 10)
        self.assertEqual(result["stride"], 2)
        self.assertEqual(load_task(result["manifest"])[0]["task_id"], "new")
        self.cli("--out", "compiled.json", "humanoid", "new", "bad", "--task-id", "bad", error=True)
        self.assertEqual(read_json(self.base / "compiled.json"), result)
        self.assertFalse((self.base / "bad").exists())
