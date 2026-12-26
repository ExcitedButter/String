"""Reusable Blender 4.3 Cycles finish. No operators, remeshing or animation edits."""
from dataclasses import dataclass
from math import isfinite, radians

import bpy
from mathutils import Vector

from .preset import COATED, LIGHTS, PAINT, linear_rgba


@dataclass
class Finish:
    materials: dict
    reveal: object
    count: int
    rig: object = None


def material(role, spec=None, opacity=1.0):
    """Make a separate object-slot material. Only the shell has an opacity control."""
    if not 0 <= opacity <= 1:
        raise ValueError('Expected opacity between 0 and 1')
    code, metal, rough = PAINT[role] if spec is None else spec
    mat = bpy.data.materials.new('装配  /  ' + role)
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    link = mat.node_tree.links.new
    surface = nodes['Principled BSDF']
    p = surface.inputs
    mat.diffuse_color = p['Base Color'].default_value = linear_rgba(code)
    p['Metallic'].default_value = metal
    p['Roughness'].default_value = rough
    if role in COATED:
        p['Coat Weight'].default_value = .173
        p['Coat Roughness'].default_value = .225
    p['Specular IOR Level'].default_value = .45
    if role == 'shell':
        mix = nodes.new('ShaderNodeMixShader')
        mix.name = 'Reveal'
        mix.inputs[0].default_value = opacity
        clear = nodes.new('ShaderNodeBsdfTransparent')
        clear.inputs[0].default_value = (1., 1., 1., 1.)
        link(clear.outputs[0], mix.inputs[1])
        link(surface.outputs[0], mix.inputs[2])
        link(mix.outputs[0], nodes['Material Output'].inputs[0])
    return mat


def _floor(group, center, scale):
    mesh = bpy.data.meshes.new('展示面')
    r = 260. * scale
    mesh.from_pydata([(-r, -r, 0.), (r, -r, 0.), (r, r, 0.), (-r, r, 0.)],
                     [], [(0, 1, 2, 3)])
    floor = bpy.data.objects.new('展示面', mesh)
    floor.location = center
    group.objects.link(floor)
    mat = material('地台', ('303032', .025, .674))
    mesh.materials.append(mat)
    nodes = mat.node_tree.nodes
    link = mat.node_tree.links.new
    geo = nodes.new('ShaderNodeNewGeometry')
    dist = nodes.new('ShaderNodeVectorMath')
    dist.operation = 'DISTANCE'
    dist.inputs[1].default_value = center + scale * Vector((1.1, -.62, .0))
    link(geo.outputs['Position'], dist.inputs[0])
    fade = nodes.new('ShaderNodeMapRange')
    fade.interpolation_type = 'SMOOTHERSTEP'
    fade.inputs[1].default_value = 2.9 * scale
    fade.inputs[2].default_value = 19. * scale
    link(dist.outputs['Value'], fade.inputs[0])
    surface = nodes['Principled BSDF']
    surface.inputs['Specular IOR Level'].default_value = .172
    mix = nodes.new('ShaderNodeMixShader')
    black = nodes.new('ShaderNodeEmission')
    black.inputs[0].default_value = (.012, .012, .0124, 1.)
    link(fade.outputs[0], mix.inputs[0])
    link(surface.outputs[0], mix.inputs[1])
    link(black.outputs[0], mix.inputs[2])
    link(mix.outputs[0], nodes['Material Output'].inputs[0])


def studio(scene, origin=(0., 0., 0.), scale=1.):
    """Place the original nine area lights and shadow floor about a ground origin."""
    center = Vector(origin)
    if len(center) != 3 or not all(map(isfinite, center)) or not isfinite(scale) or scale <= 0:
        raise ValueError('Invalid ground origin or scale')
    for obj in scene.objects:
        if obj.type == 'LIGHT':
            obj.hide_render = obj.hide_viewport = True
    group = bpy.data.collections.new('CAD · 结构展示')
    scene.collection.children.link(group)
    scene.world = bpy.data.worlds.new('暗棚')
    scene.world.use_nodes = True
    scene.world.color = (.04, .04, .042)
    tree = scene.world.node_tree
    bg = tree.nodes['Background']
    bg.inputs[0].default_value = (1., 1., 1., 1.)
    rays = tree.nodes.new('ShaderNodeLightPath')
    strength = tree.nodes.new('ShaderNodeMapRange')
    strength.inputs[3].default_value = .212
    strength.inputs[4].default_value = .012
    tree.links.new(rays.outputs['Is Camera Ray'], strength.inputs[0])
    tree.links.new(strength.outputs[0], bg.inputs[1])
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Medium High Contrast'
    scene.view_settings.exposure = -.52
    _floor(group, center, scale)
    for name, p, q, w, h, energy, color, twist in LIGHTS:
        data = bpy.data.lights.new(name, 'AREA')
        data.shape = 'RECTANGLE'
        data.size = w * scale
        data.size_y = h * scale
        data.energy = energy * scale ** 2
        data.color = color
        obj = bpy.data.objects.new(name, data)
        group.objects.link(obj)
        obj.location = center + scale * Vector(p)
        angle = (Vector(q) - Vector(p)).to_track_quat('-Z', 'Y').to_euler()
        if twist:
            angle.rotate_axis('Z', radians(twist))
        obj.rotation_euler = angle
    return group


def apply(scene, resolve=None, *, mode='studio', opacity=1., origin=(0., 0., 0.), scale=1.):
    """Use object roles or a task resolver. Return the shell socket for keyframing.

    A resolver returns None to leave an object untouched, a role for all slots,
    or one role per slot. Assignment stays local to each object even when meshes
    are linked. A slot is created for a bare mesh only if all its users opt in.
    """
    if mode not in ('studio', 'materials') or not 0 <= opacity <= 1:
        raise ValueError('Invalid finish mode or shell opacity')
    if resolve is None:
        resolve = lambda obj: obj.get('cad_role')
    plan = []
    for obj in scene.objects:
        if obj.type != 'MESH':
            continue
        roles = resolve(obj)
        if roles is None:
            continue
        count = max(1, len(obj.material_slots))
        if isinstance(roles, str):
            roles = (roles,) * count
        roles = tuple(roles)
        if len(roles) != count or any(k not in PAINT for k in roles):
            raise ValueError(f'Invalid CAD slot assignment on {obj.name!r}: {roles!r}')
        plan.append((obj, roles))
    if not plan:
        raise ValueError('No CAD mesh roles found')
    bare = {}
    for obj, _ in plan:
        if not obj.material_slots:
            bare[obj.data] = bare.get(obj.data, 0) + 1
    if any(mesh.users > count for mesh, count in bare.items()):
        raise ValueError('Give shared, unassigned meshes a slot before applying a partial finish')
    paints = {k: material(k, spec, opacity) for k, spec in PAINT.items()}
    for obj, roles in plan:
        if not obj.material_slots:
            obj.data.materials.append(None)
        for entry, k in zip(obj.material_slots, roles):
            entry.link = 'OBJECT'
            entry.material = paints[k]
    scene.cycles.sample_clamp_indirect = 4.
    scene.cycles.blur_glossy = .468
    scene.cycles.transparent_max_bounces = 8
    rig = studio(scene, origin, scale) if mode == 'studio' else None
    return Finish(paints, paints['shell'].node_tree.nodes['Reveal'].inputs[0], len(plan), rig)


def sampling(scene, samples=20):
    """Set the CAD Cycles sampling defaults without picking a device or a camera."""
    if not isinstance(samples, int) or samples < 1:
        raise ValueError('Expected a positive sample count')
    scene.render.engine = 'CYCLES'
    c = scene.cycles
    c.samples = samples
    c.max_bounces = 5
    c.diffuse_bounces = 2
    c.glossy_bounces = 3
    c.transmission_bounces = 2
    c.use_denoising = True
    c.use_adaptive_sampling = True
    c.adaptive_threshold = .033
    c.adaptive_min_samples = min(10, samples)
    c.seed = 1222
    c.use_animated_seed = False
    scene.render.use_persistent_data = True
    scene.render.use_motion_blur = False
