"""A small motor assembly to check reflections, edge highlights and shell reveal."""
from math import cos, pi, sin

import bpy
from mathutils import Vector


def motor():
    """Build a material reference in an empty scene. Dimensions are illustrative."""
    if bpy.data.filepath:
        raise ValueError('Use factory startup for the reference motor')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene

    def finish(name, role, bevel):
        part = bpy.context.object
        part.name = name
        part['cad_role'] = role
        if bevel:
            fillet = part.modifiers.new('Edge radius', 'BEVEL')
            fillet.width, fillet.segments = bevel, 4
            fillet.harden_normals = True
            part.modifiers.new('Face normals', 'WEIGHTED_NORMAL')
        return part

    def plate(name, role, xyz, dims, bevel=.025):
        bpy.ops.mesh.primitive_cube_add(size=1., location=xyz)
        bpy.context.object.dimensions = dims
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        return finish(name, role, bevel)

    def shaft(name, role, x, radius, length, y=0., z=1.34, n=128, bevel=.012):
        bpy.ops.mesh.primitive_cylinder_add(vertices=n, radius=radius, depth=length,
                                            location=(x, y, z), rotation=(0., pi / 2, 0.))
        return finish(name, role, bevel)

    for x in (-1.15, .72):
        plate('Foot', 'mount', (x, 0., .072), (.53, 2.22, .144))
        plate('Saddle', 'joint', (x, 0., .41), (.4, 1.11, .56), .045)
        for sign in (-1, 1):
            bpy.ops.mesh.primitive_cylinder_add(vertices=6, radius=.095, depth=.088,
                                                location=(x, sign * .877, .188))
            finish('Hold-down', 'bolt', .007)
    shaft('Rotor', 'brass', -.22, .675, 2.42)
    shaft('Housing', 'shell', -.22, .971, 2.53, bevel=.048)
    for i in range(36):
        a = 2 * pi * i / 36
        if abs(cos(a)) < .32:
            continue
        fin = plate('Cooling fin', 'shell', (-.22, 1.011 * cos(a), 1.34 + 1.011 * sin(a)),
                    (2.31, .135, .045), .012)
        fin.rotation_euler.x = a
    plate('Connector', 'joint', (-.7, 0., 2.348), (.87, .741, .38), .064)
    plate('Lid', 'forearm', (-.7, 0., 2.597), (.89, .769, .122), .027)
    shaft('End bell', 'joint', -1.572, 1.006, .28, bevel=.064)
    shaft('Seal', 'wire', 1.084, .947, .083)
    shaft('Flange', 'brushed', 1.204, 1.092, .204, bevel=.022)
    shaft('Register', 'base', 1.364, .754, .137)
    shaft('Spacer', 'edge', 1.444, .646, .042, bevel=.005)
    shaft('Retainer', 'joint', 1.491, .613, .069)
    shaft('Oil seal', 'insulated', 1.537, .372, .033, bevel=.006)
    shaft('Output shaft', 'polished', 1.982, .25, .903)
    shaft('Centre bore', 'dark', 2.434, .071, .004, bevel=.001)
    plate('Key', 'steel', (1.99, 0., 1.607), (.54, .099, .061), .007)
    for i in range(12):
        a = 2 * pi * i / 12
        y, z = .912 * cos(a), 1.34 + .912 * sin(a)
        shaft('Washer', 'metal', 1.318, .097, .027, y, z, n=48, bevel=.003)
        shaft('Cap screw', 'steel', 1.378, .071, .097, y, z, n=48, bevel=.009)
        shaft('Socket', 'dark', 1.427, .039, .002, y, z, n=6, bevel=0.)

    cam = bpy.data.objects.new('Reference view', bpy.data.cameras.new('Reference view'))
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.location = (7.29, -9.283, 5.643)
    cam.rotation_euler = (Vector((.13, 0., 1.187)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
    cam.data.lens = 62
    scene.render.resolution_x, scene.render.resolution_y = 1280, 720
    return scene
