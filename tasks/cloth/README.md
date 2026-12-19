# T-shirt folding

Fold a T-shirt. The task ID is `cloth`.

## Replay the recorded scene

Start from the repository root with Python 3 and the [MuJoCo replay dependencies](../../Rendering/replay/README.md).
Set `SW_OUT` to an external work directory. The download supplies geometry, saved states and the Lab rig.

```sh
python -B tasks/fetch_assets.py cloth
python -B tasks/fetch_assets.py cloth --verify
mkdir -p "$SW_OUT/cloth"
python -B Rendering/replay/replay.py cloth --frames 0,450,899 --output "$SW_OUT/cloth/preview.mp4"
```

The [frame map](replay/frames.json) covers 900 display frames at 30 fps.
Check the three views and the `preview.render.json` receipt for three frames and zero dynamics steps.
Review the [Events and proposed Schemas](experience/README.md) or open the [interactive view](experience/index.html).
These observations concern the recorded run. Replay does not simulate a new attempt.
