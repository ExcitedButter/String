"""Headless Blender integration tests. No asset, renderer or GPU initialization required."""
from pathlib import Path
import sys
import unittest

import bpy
from mathutils import Vector

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from Rendering.CAD import LIGHTS
from Rendering.CAD.finish import apply, sampling


class FinishTests(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.scene = bpy.context.scene
        self.world = self.scene.world = bpy.data.worlds.new('Field')
        self.light = self.create('Key', bpy.data.lights.new('Key', 'SUN'))
        self.camera = self.scene.camera = self.create('Lens', bpy.data.cameras.new('Lens'))
        mesh = bpy.data.meshes.new('Linked')
        mesh.from_pydata([(0., 0., 0.), (1., 0., 0.), (0., 1., 0.)], [], [(0, 1, 2)])
        self.a, self.b = self.create('A', mesh), self.create('B', mesh)

    def create(self, name, data):
        obj = bpy.data.objects.new(name, data)
        self.scene.collection.objects.link(obj)
        return obj

    def test_linked_mesh_without_slots_and_per_instance_colour(self):
        a, b = self.a, self.b
        a['cad_role'] = 'steel'
        with self.assertRaises(ValueError):
            apply(self.scene)
        self.assertEqual(len(a.material_slots), 0)
        b['cad_role'] = 'shell'
        a.location.x = 1.5
        a.keyframe_insert('location', frame=1)
        motion = a.animation_data.action
        result = apply(self.scene, mode='materials', opacity=.4)
        self.assertEqual(result.count, 2)
        self.assertIsNone(result.rig)
        self.assertEqual(a.active_material, result.materials['steel'])
        self.assertEqual(b.active_material, result.materials['shell'])
        self.assertEqual(len(result.materials), 42)
        self.assertAlmostEqual(result.reveal.default_value, .4)
        self.assertEqual(a.data, b.data)
        self.assertEqual(a.animation_data.action, motion)
        self.assertEqual(a.location.x, 1.5)
        self.assertEqual(self.scene.world, self.world)
        self.assertFalse(self.light.hide_render)
        self.assertEqual(self.scene.camera, self.camera)

    def test_original_slots_and_unselected_instance(self):
        mesh = self.a.data
        old = [bpy.data.materials.new(role) for role in ('mat1', 'mat2')]
        for mat in old:
            mesh.materials.append(mat)
        for bad in (['steel'], ['steel', 'missing']):
            with self.assertRaises(ValueError):
                apply(self.scene, lambda obj: bad if obj == self.b else 'steel')
            self.assertEqual(list(mesh.materials), old)
            self.assertEqual(self.a.material_slots[0].link, 'DATA')
        result = apply(self.scene, lambda obj: ['steel', 'bolt'] if obj == self.a else None,
                       mode='materials')
        self.assertEqual(result.count, 1)
        self.assertEqual([x.material for x in self.b.material_slots], old)
        self.assertEqual([x.material for x in self.a.material_slots],
                         [result.materials[k] for k in ('steel', 'bolt')])

    def test_scaled_studio(self):
        origin = Vector((1., 3., -.1))
        result = apply(self.scene, lambda _: 'joint', origin=origin, scale=.5)
        self.assertTrue(self.light.hide_render)
        self.assertNotEqual(self.scene.world, self.world)
        self.assertEqual(self.scene.camera, self.camera)
        self.assertEqual(self.scene.view_settings.view_transform, 'AgX')
        self.assertEqual(len(result.rig.objects), 10)
        for name, pos, _, width, height, energy, _, _ in LIGHTS:
            lamp = result.rig.objects[name]
            self.assertLess((lamp.location - origin - .5 * Vector(pos)).length, 1e-5)
            self.assertAlmostEqual(lamp.data.size, width * .5, places=5)
            self.assertAlmostEqual(lamp.data.size_y, height * .5, places=5)
            self.assertAlmostEqual(lamp.data.energy, energy * .25)
        sampling(self.scene, 4)
        self.assertEqual(self.scene.cycles.samples, 4)
        self.assertEqual(self.scene.cycles.adaptive_min_samples, 4)
        self.assertEqual(self.scene.cycles.seed, 1222)
        with self.assertRaises(ValueError):
            sampling(self.scene, 0)

    def test_validation(self):
        with self.assertRaises(ValueError):
            apply(self.scene)
        for opts in ({'opacity': -1.}, {'mode': 'unknown'}, {'opacity': 2.}):
            with self.assertRaises(ValueError):
                apply(self.scene, lambda _: 'steel', **opts)
        self.assertFalse(self.light.hide_render)


if __name__ == '__main__':
    result = unittest.TextTestRunner(verbosity=2).run(
        unittest.defaultTestLoader.loadTestsFromTestCase(FinishTests))
    if not result.wasSuccessful():
        raise RuntimeError('CAD integration checks failed')
