# Bread cutting

Cut and serve bread. The task ID is `bread`.

## Replay the recorded scene

Start from the repository root with Python 3 and the [MuJoCo replay dependencies](../../Rendering/replay/README.md).
Set `SW_OUT` to an external work directory. The download supplies geometry, saved states and the Lab rig.

```sh
python -B tasks/fetch_assets.py bread
python -B tasks/fetch_assets.py bread --verify
mkdir -p "$SW_OUT/bread"
python -B Rendering/replay/replay.py bread --frames 0,450,899 --output "$SW_OUT/bread/preview.mp4"
```

The [frame map](replay/frames.json) covers 900 display frames at 30 fps.
Check the three views and the `preview.render.json` receipt for three frames and zero dynamics steps.
Review the [Events and proposed Schemas](experience/README.md) or open the [interactive view](experience/index.html).
These observations concern the recorded run. Replay does not simulate a new attempt.
