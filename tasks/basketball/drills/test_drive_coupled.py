"""Check the dribble actuator map, future-only windows and calibration contract."""

import copy
import unittest
import numpy as np
import drive_coupled as control
from drive_coupled import body, read_json


class Dribble(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.recipe = read_json(control.base.RESPONSE)
        cls.extra = read_json(control.CALIBRATION)
        cls.config = read_json(control.CONFIG)
        cls.schedule = []
        for s in cls.recipe["strokes"]:
            cls.schedule.append(
                dict(at=s["start"], end=s["end"], sensor="ball", groups=body.GROUPS.copy())
            )
        for a, b in ((3250, 3317), (3317, 3374)):
            cls.schedule.append(dict(at=a, end=b, sensor="ball", groups=["right_arm"]))
        for a, b in [(3428, 3510)] + [(t, t + 15) for t in range(3510, 4410, 15)]:
            cls.schedule.append(dict(at=a, end=b, sensor="body", groups=body.GROUPS[:3]))

    def test_calibration(self):
        body.validate_calibration(self.extra, self.recipe, self.config)
        self.assertEqual(self.config["receive"], 0)
        for a in self.extra["strokes"]:
            self.assertEqual(np.shape(a["pulse"]), (80, 66))
            self.assertTrue(np.all(np.max(abs(np.asarray(a["pulse"])), axis=0) > 1.0e-12))

    def test_bad_basis(self):
        b = copy.deepcopy(self.extra)
        b["strokes"][3]["knots"][0] += 1
        with self.assertRaises(ValueError):
            body.validate_calibration(b, self.recipe, self.config)
        b = copy.deepcopy(self.extra)
        b["strokes"][6]["pulse"][1][14] = float("nan")
        with self.assertRaises(ValueError):
            body.validate_calibration(b, self.recipe, self.config)

    def test_bad_parameters(self):
        for k, v in [("iterations", 0), ("gain", 2), ("reg", 0), ("cap", 0.0301), ("leg_factor", -1)]:
            with self.subTest(key=k), self.assertRaises(ValueError):
                body.validate_calibration(self.extra, self.recipe, dict(self.config, **{k: v}))
        for k in ("command", "scene"):
            with self.subTest(key=k), self.assertRaises(ValueError):
                body.validate_calibration(dict(self.extra, **{k: ""}), self.recipe, self.config)

    def test_no_fingers(self):
        allowed = control.mask(self.schedule)
        self.assertEqual(allowed.shape, (4450, 71))
        self.assertEqual(np.where(allowed.any(0))[0].tolist(), list(range(22)) + list(range(43, 50)))
        self.assertFalse(allowed[:, 22:43].any())
        self.assertFalse(allowed[:, 50:].any())
        self.assertFalse(allowed[2212:3250].any())
        self.assertEqual(allowed[:2212].sum(), 904 * 29)
        self.assertEqual(allowed[3250:3374].sum(), 124 * 7)
        self.assertEqual(allowed[3428:].sum(), 982 * 15)
        self.assertEqual(allowed.sum(), 41814)

    def test_order_matters(self):
        joints = list(range(71))
        groups = dict(
            zip(
                body.GROUPS,
                [joints[:6], joints[6:12], joints[12:15], joints[15:22], joints[43:50]],
                strict=True,
            )
        )
        control.check_channels(joints, groups)
        with self.assertRaises((ValueError, AssertionError, RuntimeError)):
            control.check_channels(joints, dict(groups, right_arm=joints[44:51]))
        for i in (0, 9, 11, 71):
            test = copy.deepcopy(self.schedule)
            test[i]["groups"] = ["right_hand"]
            with self.subTest(index=i), self.assertRaises((ValueError, AssertionError, RuntimeError)):
                control.mask(test)


if __name__ == "__main__":
    unittest.main()
