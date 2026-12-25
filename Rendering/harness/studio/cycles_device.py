"""Bind Cycles to exactly one allocated card. Import inside Blender."""
import atexit
from contextlib import ExitStack
import os
import sys

from . import devices

_leases = ExitStack()
atexit.register(_leases.close)
_standalone = None


def configure(scene, backend, pci=''):
    import bpy
    scene.render.engine = 'CYCLES'
    if backend == 'CPU':
        scene.cycles.device = 'CPU'
        if hasattr(scene.cycles, 'denoising_use_gpu'):
            scene.cycles.denoising_use_gpu = False
        return 'CPU'
    if backend not in ('CUDA', 'OPTIX') or not pci:
        raise RuntimeError('Expected one allocated GPU')
    prefs = bpy.context.preferences.addons['cycles'].preferences
    prefs.compute_device_type = backend
    # Avoid refreshing other vendor APIs on the shared host.
    available = prefs.get_devices_for_type(backend)
    candidates = [d for d in available if d.type == backend and d.id.lower().endswith('_'+pci.lower())]
    if len(candidates) != 1:
        raise RuntimeError(f'Cannot confirm {backend} on PCI {pci}')
    chosen = candidates[0]
    for entry in prefs.devices:
        entry.use = entry.type == backend and entry.id == chosen.id
    if not chosen.use or sum(bool(d.use) for d in prefs.devices) != 1:
        raise RuntimeError('Expected one enabled Cycles GPU')
    scene.cycles.device = 'GPU'
    print(f'@Studio device {backend} {chosen.name} {pci}', flush=True)
    return backend


def assigned(scene):
    """Managed workers exit on an unusable card. Their owner can retry a fresh process."""
    try:
        return configure(scene, os.environ['STUDIO_RENDER_BACKEND'], os.getenv('STUDIO_RENDER_PCI', ''))
    except Exception as exc:
        print('@Studio device error', str(exc)[:260], file=sys.stderr, flush=True)
        raise


def standalone(scene, request=None):
    """Single Blender process rendering one or more scenes without a Studio parent."""
    global _standalone
    mode = devices.policy(request)
    if _standalone is None:
        target = _leases.enter_context(devices.reserve(mode))[0]
        os.environ.update(target.environment(os.environ))
        _standalone = (mode, target)
    old, target = _standalone
    if old != mode:
        raise ValueError('Use a separate process to switch GPU policy')
    try:
        return configure(scene, target.backend, target.card.pci if target.card else '')
    except Exception as exc:
        if mode != 'AUTO' or not target.card:
            raise
        print(f'Studio falling back to CPU after device setup failed ({exc})', file=sys.stderr, flush=True)
        _standalone = (mode, devices.Target('CPU', reason='device setup failed'))
        return configure(scene, 'CPU')


def render_still(scene):
    """Standalone renders only. Retry an explicit GPU error once on the CPU in AUTO."""
    import bpy
    global _standalone
    try:
        return bpy.ops.render.render(write_still=True)
    except RuntimeError as exc:
        if not (_standalone and _standalone[0] == 'AUTO' and _standalone[1].card
                and devices.gpu_error(str(exc))):
            raise
        print(f'Studio falling back to CPU after GPU error ({exc})', file=sys.stderr, flush=True)
        _standalone = ('AUTO', devices.Target('CPU', reason='GPU render failed'))
        configure(scene, 'CPU')
        return bpy.ops.render.render(write_still=True)
