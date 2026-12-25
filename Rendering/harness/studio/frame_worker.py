"""One persistent Cycles worker, executed inside Blender."""
import os
import sys
from pathlib import Path
import json
import bpy
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from Rendering.harness.studio.cycles_device import assigned

scene = bpy.context.scene
initial_camera = scene.camera
scene.render.engine = 'CYCLES'
scene.render.use_persistent_data = True
scene.render.threads_mode = 'FIXED'
scene.render.threads = int(os.environ['STUDIO_WORKER_THREADS'])
scene.render.use_motion_blur = False
scene.render.resolution_percentage = 100
backend = assigned(scene)
scene.cycles.use_denoising = True
scene.cycles.denoiser = 'OPENIMAGEDENOISE'
scene.cycles.denoising_use_gpu = False
scene.cycles.denoising_input_passes = 'RGB_ALBEDO_NORMAL'
scene.render.image_settings.file_format = 'PNG'
scene.render.image_settings.color_mode = 'RGB'
scene.render.image_settings.compression = 8
scene.render.image_settings.color_depth = '8'
out = Path(os.environ['STUDIO_FRAME_ROOT'])
print('@Studio ready', flush=True)
for message in sys.stdin:
    job = json.loads(message)
    frame = job['frame']
    if not scene.frame_start <= frame <= scene.frame_end:
        raise ValueError('Picture outside the chosen scene clock')
    scene.frame_set(frame)
    scene.render.resolution_x, scene.render.resolution_y = job['width'], job['height']
    scene.cycles.samples = job['samples']
    cam = job['camera']
    if cam != 'main':
        scene.camera = scene.objects[cam]
    elif not any(marker.camera for marker in scene.timeline_markers):
        scene.camera = initial_camera
    if not scene.camera or scene.camera.type != 'CAMERA':
        raise ValueError('Expected a Blender camera')
    path = out / job['file']
    if path.parent != out:
        raise ValueError('Unexpected output name')
    scene.render.filepath = str(path)
    if 'FINISHED' not in bpy.ops.render.render(write_still=True):
        raise RuntimeError('Cycles did not finish rendering the frame')
    print('@Studio rendered', flush=True)
