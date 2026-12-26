"""Render one CAD still inside Blender. Preserve the source file and motion."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.dont_write_bytecode = True
from Rendering.CAD import PAINT
from Rendering.CAD.finish import apply, sampling
from Rendering.harness.studio import cycles_device, devices


def resolver(scene, path):
    if path is None:
        return None
    mapping = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(mapping, dict) or not mapping:
        raise ValueError('Expected a non-empty object-to-role map')
    for name, spec in mapping.items():
        obj = scene.objects.get(name)
        if obj is None or obj.type != 'MESH':
            raise ValueError(f'Unknown mesh {name!r}')
        if not (isinstance(spec, str) or
                isinstance(spec, list) and all(isinstance(k, str) for k in spec)):
            raise ValueError(f'Provide a role or a list of roles for {name!r}')
    return lambda obj: mapping.get(obj.name)


def parse(args):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--demo', action='store_true', help='Build a reference motor at factory startup')
    p.add_argument('--mode', choices=('studio', 'materials'), default='studio')
    p.add_argument('--roles', type=Path, help='JSON map of Blender mesh object names to CAD roles')
    p.add_argument('--opacity', type=float, default=1.)
    p.add_argument('--origin', nargs=3, type=float, default=(0., 0., 0.))
    p.add_argument('--scale', type=float, default=1.)
    p.add_argument('--samples', type=int, default=20)
    p.add_argument('--frame', type=int)
    p.add_argument('--width', type=int)
    p.add_argument('--device', type=str.upper, choices=devices.POLICIES)
    p.add_argument('--save-copy', action='store_true', help='Also write the finished Blender file')
    p.add_argument('--name', default='reference', help='New directory below $SW_OUT/Rendering/CAD')
    a = p.parse_args(args)
    if a.demo and (a.roles or a.mode != 'studio' or bpy.data.filepath):
        p.error('--demo requires factory startup, studio mode and built-in roles')
    if a.samples <= 0 or (a.width is not None and a.width < 16):
        p.error('Use positive samples and a width of at least 16 pixels')
    if not (0 <= a.opacity <= 1 and all(map(math.isfinite, [a.scale, *a.origin])) and a.scale > 0):
        p.error('Use finite coordinates, positive scale and opacity between 0 and 1')
    if not a.name or a.name in ('.', '..') or Path(a.name).name != a.name:
        p.error('Use a single new directory name')
    if not os.environ.get('SW_OUT'):
        p.error('Set SW_OUT to an output directory outside the checkout')
    return a


def main(argv):
    a = parse(argv)
    out = (Path(os.environ['SW_OUT']).expanduser() / 'Rendering' / 'CAD' / a.name).resolve()
    if ROOT == out or ROOT in out.parents or out.exists():
        raise ValueError(f'Choose a new directory outside the checkout: {out}')
    if a.demo:
        from Rendering.CAD.example import motor
        scene = motor()
    else:
        scene = bpy.context.scene
    if a.frame is not None:
        scene.frame_set(a.frame)
    if not scene.camera:
        raise ValueError('Set a scene camera or run --demo')
    result = apply(scene, resolver(scene, a.roles), mode=a.mode, opacity=a.opacity,
                   origin=a.origin, scale=a.scale)
    sampling(scene, a.samples)
    if os.getenv('STUDIO_MANAGED_CYCLES') == '1':
        if a.device is not None:
            raise ValueError('A Studio parent already selected the device')
        cycles_device.assigned(scene)
    else:
        cycles_device.standalone(scene, a.device)
    r = scene.render
    r.resolution_percentage = 100
    if a.width:
        r.resolution_y = max(4, round(a.width * r.resolution_y / r.resolution_x))
        r.resolution_x = a.width
    r.use_border = False
    r.use_multiview = False
    r.image_settings.file_format = 'PNG'
    r.image_settings.color_mode = 'RGB'
    r.image_settings.color_depth = '8'
    r.film_transparent = False
    # Keep camera, transforms and animation intact. Bypass any input movie edit.
    r.use_sequencer = r.use_compositing = False
    r.use_file_extension = False
    out.mkdir(parents=True)
    image = out / 'still.png'
    r.filepath = str(image)
    if 'FINISHED' not in cycles_device.render_still(scene) or not image.is_file():
        raise RuntimeError('Cycles did not write the still')
    if a.save_copy:
        saved = bpy.ops.wm.save_as_mainfile(filepath=str(out / 'scene.blend'), copy=True,
                                             compress=True, relative_remap=True)
        if 'FINISHED' not in saved:
            raise RuntimeError('Blender did not write the scene copy')
    receipt = dict(mode=a.mode, frame=scene.frame_current, meshes=result.count, roles=len(PAINT),
                   lamps=len(result.rig.objects) - 1 if result.rig else 0, opacity=a.opacity,
                   origin=a.origin, scale=a.scale, samples=scene.cycles.samples,
                   device=scene.cycles.device, blender=bpy.app.version_string,
                   camera=scene.camera.name, width=r.resolution_x, height=r.resolution_y,
                   sha256=hashlib.sha256(image.read_bytes()).hexdigest())
    (out / 'receipt.json').write_text(json.dumps(receipt, indent=2, ensure_ascii=False) + '\n',
                                     encoding='utf-8')
    print(out, flush=True)


if __name__ == '__main__':
    main(sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else [])
