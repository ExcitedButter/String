"""Exercise the actual shader sockets, shared meshes and world in a factory scene."""
from math import isclose
from pathlib import Path
import sys
import unittest

import bpy

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from lighting import PANELS, SURFACES, apply, surface


class BlenderTests(unittest.TestCase):
    def test_sockets(self):
        for role, spec in SURFACES.items():
            m = surface(role)
            nodes = m.node_tree.nodes
            shader = next(n for n in nodes if n.type == "BSDF_PRINCIPLED")
            self.assertAlmostEqual(shader.inputs["Transmission Weight"].default_value, spec.transmission)
            self.assertAlmostEqual(shader.inputs["Metallic"].default_value, spec.metal)
            self.assertAlmostEqual(shader.inputs["Anisotropic"].default_value, spec.anisotropy)
            self.assertEqual(shader.inputs["Normal"].is_linked, role == "brushed")
            self.assertEqual(shader.inputs["Roughness"].is_linked, role == "brushed")

    def test_rig(self):
        scene = bpy.data.scenes.new("Rig test")
        data = bpy.data.meshes.new("Shared")
        original = bpy.data.materials.new("Original")
        data.materials.append(original)
        selected = bpy.data.objects.new("Selected", data)
        untouched = bpy.data.objects.new("Untouched", data)
        scene.collection.objects.link(selected)
        scene.collection.objects.link(untouched)
        selected["bench_role"] = "shell"
        result = apply(scene, units_per_metre=2)
        self.assertEqual(result["replaced_slots"], {"shell": 1})
        self.assertEqual(untouched.material_slots[0].material, original)
        self.assertNotEqual(selected.material_slots[0].material, original)
        lamps = [o.data for o in scene.objects if o.type == "LIGHT"]
        self.assertEqual(len(lamps), len(PANELS))
        self.assertTrue(isclose(sum(d.energy for d in lamps), sum(p.watts*4 for p in PANELS), rel_tol=1e-6))
        self.assertEqual(scene.view_settings.view_transform, "AgX")
        with self.assertRaises(ValueError):
            apply(scene)


if __name__ == "__main__":
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(BlenderTests))
    if not result.wasSuccessful():
        raise RuntimeError("Blender smoke tests failed")
