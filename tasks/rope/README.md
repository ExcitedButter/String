# Rope manipulation

Knot a rope or inspect contact during a twirl. The task ID is `rope`.

## Replay the recorded scene

Start from the repository root with Python 3 and the [MuJoCo replay dependencies](../../Rendering/replay/README.md).
Set `SW_OUT` to an external work directory. The download supplies geometry, saved states and the Lab rig.

```sh
python -B tasks/fetch_assets.py rope
python -B tasks/fetch_assets.py rope --verify
mkdir -p "$SW_OUT/rope"
python -B Rendering/replay/replay.py rope --frames 0,450,899 --output "$SW_OUT/rope/preview.mp4"
```

The [frame map](replay/frames.json) covers 900 display frames at 30 fps.
Check the three views and the `preview.render.json` receipt for three frames and zero dynamics steps.
Review the [Events and proposed Schemas](experience/README.md) or open the [interactive view](experience/index.html).
These observations concern the recorded run. Replay does not simulate a new attempt.

## Fingertip contact

The [scene code](tactile/scene.py) uses MuJoCo and the external Sharpa Wave hand.
Follow the [sensor setup](../../Rendering/tactile/README.md) and set `SW_PY`, `SW_SHARPA_WAVE` and `SW_OUT`.
Run from the repository root.

```sh
source Rendering/tactile/env.sh
"$PY" -B tasks/tactile.py rope_twirl
```

Inspect `summary.json`, `tacmap.npz` and the clip in `$SW_OUT/rope/tactile/out/<scene>/`.
Inspect changes in fingertip force across the circular motion. The sensor model estimates contact from the simulation.
The [archived summaries](tactile/out/) document earlier runs.
