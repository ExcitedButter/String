"""Transfer isolation, name-level binding and floating-base model rejection."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from harness.__main__ import parser
from harness.humanoid import bind_task, from_keyframes, write_targets
from harness.humanoid.job import job
from harness.humanoid.model import inspect_task
from harness.humanoid.planning import pressure_correction, rate_project
from harness.humanoid.program import RIG, load_task, read_targets
from harness.physics_gate import authorize

HERE = Path(__file__).resolve().parents[1]


def fixture(root):
    # Deliberately different from the 71-axis rig. Only four powered limbs.
    names = ["left_leg", "right_leg", "left_arm", "right_arm"]
    branches = ""
    drives = ""
    for n in names:
        y = 0.14 if n.startswith("left") else -0.14
        z = -0.2 if n.endswith("leg") else 0.12
        branches += (
            f'<body pos="0 {y} {z}"><joint name="{n}" axis="0 1 0" range="-.6 .6"/>'
            f'<geom name="{n}" type="sphere" size=".05" mass=".2"/></body>'
        )
        drives += f'<position joint="{n}" kp="35" kv="1.2" ctrlrange="-.5 .5" forcerange="-4 4"/>'
    scene = f"""<mujoco>
      <compiler angle="radian"/><option timestep=".001"/>
      <worldbody><geom type="plane" size="1 1 .1"/>
        <body name="trunk" pos="0 0 .25"><freejoint name="base"/>
          <geom type="box" size=".06 .05 .10" mass="1"/>
          <site name="ref"/>{branches}</body>
      </worldbody><actuator>{drives}</actuator>
      <keyframe><key name="home"/></keyframe>
    </mujoco>"""
    (root / "rig.json").write_text(
        json.dumps(
            dict(
                format=RIG,
                model="test",
                floating_joint="base",
                tcp_site="ref",
                feet=dict(left=["left_leg"], right=["right_leg"]),
                groups={name: [name] for name in names},
            )
        )
    )
    (root / "scene.xml").write_text(scene)
    targets = np.tile([0.01, 0.02, 0.03, 0.04], (10, 1))
    write_targets(root / "u.npz", names[::-1], targets[:, ::-1], 0.002)
    task = bind_task(
        root / "task.json",
        task_id="fixture",
        controller="test",
        rig=root / "rig.json",
        scene=root / "scene.xml",
        targets=root / "u.npz",
        sources=[__file__],
    )
    return task, names, targets


class HumanoidTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.task, self.names, self.u = fixture(self.root)

    def test_preserves_default_transfer_and_bimanual_setup(self):
        new = parser().parse_args(["new", "sample", "--object-id", "sample"])
        self.assertEqual(new.profile, "human_object_transfer")
        old = json.loads((HERE / "config/dual_hand_yam_box.json").read_text())
        self.assertEqual((old["robot_setup_kind"], old["end_effectors"]), ("yam_box", "Sharpa"))
        rig = json.loads((HERE / "config/unitree_g1_w02.json").read_text())
        self.assertEqual(len(set(sum(rig["groups"].values(), []))), 71)
        self.assertEqual([len(rig["groups"][s + "_hand"]) for s in ["left", "right"]], [21, 21])

    def test_keyframes_and_channel_reordering(self):
        keys = from_keyframes(["x"], [0, 0.008, 0.016], [[0], [1], [0]], 0.002)
        np.testing.assert_array_equal(keys[::2, 0], [0.0, 0.5, 1.0, 0.5])
        with self.assertRaises(ValueError):
            from_keyframes(["x"], [0, 0.005], [[0], [1]], 0.002)
        u, dt = read_targets(self.root / "u.npz", self.names)
        np.testing.assert_array_equal(u, self.u)
        self.assertEqual(dt, 0.002)

    def test_reject_missing_duplicate_nonfinite_and_extra_channels(self):
        with self.assertRaises(ValueError):
            read_targets(self.root / "u.npz", self.names[:-1] + ["head"])
        for fields in [
            (["a", "a"], [[0, 1]], 0.002),
            (["a"], [[np.inf]], 0.002),
            (["a"], [[0]], 0),
            (["a"], [[]], 0.002),
        ]:
            with self.assertRaises(ValueError):
                write_targets(self.root / "bad.npz", *fields)
        np.savez(
            self.root / "bad.npz",
            dt_s=0.002,
            joints=self.names,
            targets_rad=self.u,
            qpos=np.zeros((10, 20)),
        )
        with self.assertRaises(ValueError):
            read_targets(self.root / "bad.npz", self.names)
        with self.assertRaises(FileExistsError):
            write_targets(self.root / "u.npz", self.names, self.u, 0.002)

    def test_compiled_model_and_command_contract(self):
        _, files = load_task(self.task)
        m, info, u = inspect_task(files)
        self.assertEqual((m.nu, info["stride"]), (4, 2))
        np.testing.assert_array_equal(u, self.u)
        for dt, val in ((0.0015, 0), (0.002, 0.51)):
            np.savez(self.root / "u.npz", dt_s=dt, joints=self.names, targets_rad=np.full_like(u, val))
            with self.assertRaises(ValueError):
                inspect_task(files)

    def test_reject_cross_tree_support_and_unbounded_drives(self):
        _, files = load_task(self.task)
        scene = self.root / "scene.xml"
        xml = scene.read_text()
        for old, new in [
            ('forcerange="-4 4"', ""),
            ('<freejoint name="base"/>', ""),
            ('<site name="ref"/>', '<include file="missing.xml"/>'),
            ('<key name="home"/>', '<key name="other"/>'),
        ]:
            scene.write_text(xml.replace(old, new))
            with self.assertRaises((ValueError, KeyError)):
                inspect_task(files)
        scene.write_text(xml)
        rig = json.loads((self.root / "rig.json").read_text())
        rig["feet"]["right"] = ["left_leg"]
        (self.root / "rig.json").write_text(json.dumps(rig))
        with self.assertRaises(ValueError):
            inspect_task(files)

    def test_immutable_model_and_task_scope(self):
        (self.root / "scene.xml").write_text("changed")
        with self.assertRaisesRegex(ValueError, "changed"):
            load_task(self.task)
        t = json.loads(self.task.read_text())
        t["origin"] = "interaction_transfer"
        self.task.write_text(json.dumps(t))
        with self.assertRaisesRegex(ValueError, "authored rigid"):
            load_task(self.task)

    def test_rate_projection_keeps_endpoints(self):
        raw = np.array([[0.0], [1.0], [-4.0], [2.0], [0.1]])
        out = rate_project(raw[None], raw, 0.1)[0]
        np.testing.assert_allclose(out[[0, -1]], raw[[0, -1]], atol=1.0e-12)
        self.assertLessEqual(float(np.max(abs(np.diff(out, axis=0)))), 0.1000001)
        raw[-1, 0] = 0.6
        with self.assertRaises(ValueError):
            rate_project(raw[None], raw, 0.1)

    def test_pressure_preview_balanced_support_and_flight(self):
        pose = np.zeros((8, 3))
        pose[:, 2] = 0.8
        wrench = np.zeros((8, 6))
        wrench[1:5, 2] = 98.1
        correction, error = pressure_correction(pose, wrench, np.zeros((8, 2)), 10.0, 0.01, 0.75)
        np.testing.assert_array_equal(correction, error)
        np.testing.assert_array_equal(error, np.zeros((8, 2)))

    def test_canonical_runner_request(self):
        with patch(
            "harness.humanoid.job.dependencies", return_value={"session": str(Path(__file__).resolve())}
        ):
            spec = job(self.task)
            gate = authorize(spec)
            self.assertEqual(gate, authorize(spec, verify_files=False))
            for update in (
                {"argv": ["true"]},
                {"workspace": str(self.root)},
                {"files": []},
                {"task_revision": 99},
                {"expected_outputs": []},
            ):
                with self.assertRaises(ValueError):
                    authorize(dict(spec, **update))


if __name__ == "__main__":
    unittest.main()
