"""Small invariants and negative controls. Use olympics.sh all for the physical tests."""

from pathlib import Path
import os
import unittest
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from play import IDEA, read_json, home, ROOT, MODEL_SHA256, sha256, mj, np
from olympic_checks import rhythm, scene_digest
from match_court import paired, groups
from defense_motion import skeleton

MODEL = Path(os.environ.get("O01_MODEL", ROOT / "inputs/O01-B.xml"))


class Schedule(unittest.TestCase):
    def test_clock(self):
        tasks = read_json(IDEA)["tasks"]
        self.assertEqual(len(tasks), 5)
        self.assertEqual(
            [tasks[k]["stage"] for k in ("run", "change", "pullup", "chain", "duel")], list(range(1, 6))
        )
        for k, info in tasks.items():
            self.assertEqual(info["id"], "O01.olympics." + k)
            self.assertEqual((info["end"] - info["first"]) % 10, 0)
            self.assertEqual(bool(info["first"]), bool(info["setup_sha256"]))
        self.assertEqual(tasks["chain"]["target_sha256"], tasks["duel"]["target_sha256"])

    def test_reject_broken_rhythm(self):
        rows = [
            dict(type=v, begin_s=t, peak_s=t + 0.01, end_s=t + 0.02)
            for v, t in zip(("right", "floor", "left", "floor", "right"), (0.0, 0.17, 0.38, 0.57, 0.83))
        ]
        self.assertTrue(rhythm(rows, [], 2, True)[0])
        for i in [1, 2, 3]:
            self.assertFalse(rhythm(rows[:i] + rows[i + 1 :], [], 2, True)[0])
        self.assertFalse(rhythm(rows, [], 2, False)[0])

    def test_keyframe(self):
        xml = '<mujoco><keyframe><key name="home" /></keyframe></mujoco>'
        a = home(xml, np.ones(85), None, np.ones(71))
        b = home(xml, np.zeros(85), None, np.zeros(71))
        self.assertNotEqual(a, b)
        self.assertEqual(scene_digest(a), scene_digest(b))
        self.assertNotEqual(scene_digest(a), scene_digest(a.replace("<keyframe>", "<option /><keyframe>")))


@unittest.skipUnless(MODEL.is_file(), "Set O01_MODEL to test the original MJCF")
class Rig(unittest.TestCase):
    def test_duplicated_drives_and_contacts(self):
        raw = MODEL.read_bytes()
        self.assertEqual(sha256(raw).hexdigest(), MODEL_SHA256)
        one = mj.MjModel.from_xml_string(skeleton(raw.decode()))
        two = mj.MjModel.from_xml_string(paired(raw.decode()))
        self.assertEqual((one.nq, one.nu, one.ntendon), (78, 71, 14))
        self.assertEqual((two.nq, two.nu, two.ntendon), (163, 142, 28))
        np.testing.assert_array_equal(one.actuator_forcerange, two.actuator_forcerange[71:])
        np.testing.assert_array_equal(one.tendon_frictionloss, two.tendon_frictionloss[-14:])
        np.testing.assert_array_equal(one.tendon_range, two.tendon_range[-14:])
        a, b, ball = groups(two)
        self.assertTrue(np.all(two.geom_contype[np.r_[a, ball], None] & two.geom_conaffinity[b]))
        self.assertTrue(np.all(two.geom_contype[b] & 4096 == 0))


if __name__ == "__main__":
    unittest.main()
