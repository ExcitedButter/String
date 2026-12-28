"""Offline synthetic tests. None of the numbers describe the installed device."""
import unittest

from fit import FIELDS, assess


def sample(**changes):
    values = dict(diameter_mm=8, clear_band_height_mm=9, finger_height_mm=4,
                  min_opening_mm=2, max_opening_mm=14,
                  left_clearance_mm=6, right_clearance_mm=7,
                  left_thickness_mm=3, right_thickness_mm=4,
                  uncertainty_mm=0.1, alignment_error_mm=0.2)
    values.update(changes)
    return values


class Geometry(unittest.TestCase):
    def test_no_positive_authorization(self):
        self.assertEqual(assess(sample()), {"blockers": [], "unknowns": []})
        self.assertEqual(set(sample()), set(FIELDS))

    def test_unknown_never_defaults_to_zero(self):
        self.assertEqual(len(assess({})["unknowns"]), len(FIELDS))
        self.assertTrue(assess(None)["unknowns"])
        self.assertTrue(assess(sample(typo=1))["unknowns"])
        for field in FIELDS:
            data = sample()
            del data[field]
            self.assertIn("missing:" + field, assess(data)["unknowns"])
            self.assertIn("missing:" + field, assess(sample(**{field: None}))["unknowns"])

    def test_invalid_dimensions(self):
        for field in FIELDS:
            for x in (True, False, "1", -1, float("nan"), float("inf"), [], {}):
                with self.subTest(field=field, value=x):
                    self.assertIn("invalid:" + field, assess(sample(**{field: x}))["unknowns"])
        for field in ("diameter_mm","uncertainty_mm","alignment_error_mm","finger_height_mm"):
            self.assertIn("invalid:" + field, assess(sample(**{field: 0}))["unknowns"])
        self.assertIn("unresolved:diameter_mm", assess(sample(diameter_mm=0.1))["unknowns"])

    def test_strict_margins_even_at_decimal_equality(self):
        for key, value, why in [
            ("min_opening_mm", 7.4, "closure_margin"),
            ("max_opening_mm", 8.6, "opening_margin"),
            ("clear_band_height_mm", 4.6, "height_margin"),
            ("left_clearance_mm", 3.7, "left_margin"),
            ("right_clearance_mm", 4.7, "right_margin")
        ]:
            with self.subTest(key=key):
                self.assertEqual(assess(sample(**{key:value}))["blockers"], [why])
                delta = -0.001 if key == "min_opening_mm" else 0.001
                self.assertFalse(assess(sample(**{key:value+delta}))["blockers"])
                self.assertIn(why, assess(sample(**{key:value-delta}))["blockers"])

    def test_uncertain_opening_range(self):
        for lo in (10, 14, 15):
            self.assertIn("opening_range", assess(sample(min_opening_mm=lo, max_opening_mm=10.2))["blockers"])

    def test_independent_sides_and_partial_data(self):
        result = assess(sample(left_clearance_mm=0, right_thickness_mm=None))
        self.assertEqual(result["blockers"], ["left_margin"])
        self.assertEqual(result["unknowns"], ["missing:right_thickness_mm"])
        self.assertFalse(assess(sample(min_opening_mm=0))["unknowns"])


if __name__ == "__main__":
    unittest.main()
