# Studio renderers

Use [Blender](blender.py) to light and frame an embedded GLB or inspect an editable scene. Use [browser capture](capture.cjs) for a WebGL still, a movie frame or a comparison of responsive layouts. The [WebGL stage](../../viewers/studio.js) creates the camera, lights, environment, shadows and orbit controls.

Browser capture expects an offline page with `window.Studio`, a local installation
of `playwright` and its Chromium browser. The viewport module imports `three`
and its addons. A capture accepts `still`, `video` or `check` as its action.

Call the scheduler from the repository root with Python 3.11. Pass your
workspace, a Blender executable and the path to an external shot manifest.
The example checks the job configuration. Set `verify_only=False` to render or resume.

```python
from pathlib import Path
from Rendering.harness.studio.frames import export

home = Path.home()
config = home / "shots" / "job.json"
blender = Path("/opt/blender/blender")
report = export(config, home, blender, verify_only=True)
```

Run `python3 -B -m unittest discover -s Rendering/harness/studio/tests` to
check device selection and frame validation without rendering.

[The scheduler](frames.py) dispatches paired views and independent frames to [persistent Cycles workers](frame_worker.py). The default `AUTO` policy prefers NVIDIA CUDA. Each worker uses a separate available GPU for path tracing. CPU threads prepare geometry, denoise and write the RGB image. The [device selector](devices.py) respects the inherited visibility mask. The [Blender binding](cycles_device.py) checks the PCI address and enables one matching card. A machine without an available NVIDIA driver can render on CPU.

Use `--device CUDA` or `--device OPTIX` to require that backend and `--device CPU` for a CPU comparison. A live job with all eligible cards busy waits for a free one. The progress marker reports this wait. In automatic mode a recognized device failure retries unfinished work on CPU. Bad scenes and output errors still fail the job. The job result records the actual devices and frame counts. The worker logs record the Cycles device and timings.

For CPU renders, the scheduler can load an available CUDA toolkit stub. This keeps Blender from blocking on driver initialization after the CPU has been selected. GPU workers use the original driver. Other commands keep their existing library search path.

Resume with the same command. The scheduler checks input hashes, image settings, PNG dimensions and checksums. Use a fresh destination after changing render inputs or when comparing backends. Keep experimental scene code in the task.
