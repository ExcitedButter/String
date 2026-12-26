"""Data-only checks that do not require Blender."""
import math
import unittest

from Rendering.CAD import COATED, LIGHTS, PAINT, linear_rgba


class PaletteTest(unittest.TestCase):
    def test_roles(self):
        self.assertEqual(len(PAINT), 42)
        self.assertEqual(PAINT['steel'], ('a2a5a8', .88, .218))
        self.assertEqual(PAINT['shell'], ('535762', .74, .267))
        self.assertIn('shell', COATED)
        self.assertTrue(COATED < PAINT.keys())
        for code, metal, roughness in PAINT.values():
            self.assertRegex(code, r'^[a-f0-9]{6}$')
            self.assertTrue(0 <= metal <= 1 and 0 < roughness <= 1)
            rgb = linear_rgba(code)
            self.assertEqual(rgb[3], 1.)
            self.assertTrue(all(0. <= v <= 1. for v in rgb))

    def test_colour_transfer(self):
        self.assertEqual(linear_rgba('ffffff'), (1.,) * 4)
        self.assertAlmostEqual(linear_rgba('808080')[0], .21586050011389926)
        for invalid in ('#ffffff', 'fff', 'gggggg'):
            with self.assertRaises(ValueError):
                linear_rgba(invalid)

    def test_studio_geometry(self):
        self.assertEqual(len(LIGHTS), 9)
        self.assertEqual(len(set(x[0] for x in LIGHTS)), 9)
        for _, start, end, width, height, energy, rgb, roll in LIGHTS:
            self.assertTrue(all(math.isfinite(v) for v in (*start, *end, *rgb, roll)))
            self.assertGreater(math.dist(start, end), .1)
            self.assertGreater(min(width, height, energy), 0.)
            self.assertTrue(all(0. < v <= 1. for v in rgb))


if __name__ == '__main__':
    unittest.main()
