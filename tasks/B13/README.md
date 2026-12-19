# Pipette transfer

Inspect the pipette transfer, pour, tactile stops and replay evidence. The task ID is `B13`.

## Replay the recorded scene

Start from the repository root with Python 3 and the [MuJoCo replay dependencies](../../Rendering/replay/README.md).
Set `SW_OUT` to an external work directory. The download supplies geometry, saved states and the Lab rig.

```sh
python -B tasks/fetch_assets.py B13
python -B tasks/fetch_assets.py B13 --verify
mkdir -p "$SW_OUT/B13"
python -B Rendering/replay/replay.py B13 --frames 0,450,899 --output "$SW_OUT/B13/preview.mp4"
```

The [frame map](replay/frames.json) covers 900 display frames at 30 fps.
Check the three views and the `preview.render.json` receipt for three frames and zero dynamics steps.
Review the [Events and proposed Schemas](experience/README.md) or open the [interactive view](experience/index.html).
These observations concern the recorded run. Replay does not simulate a new attempt.

## Transfer scene

The [transfer folder](transfer/) fits a geometric scene to two locally supplied reference videos.
It uses the image landmarks and nominal shape priors in [config.json](transfer/config.json).
Use a new work directory and clips matching those landmarks. Other cameras require new landmarks.
Install NumPy, SciPy, Pillow, OpenCV, Trimesh and FFmpeg with ffprobe.

```sh
python -B tasks/B13/transfer/prepare.py --video1 "$CLIP1" --video2 "$CLIP2" --out "$SW_OUT/B13/fit"
python -B tasks/B13/transfer/reconstruct.py --out "$SW_OUT/B13/fit"
```

Compare the contact sheets and projected landmarks in `reconstruction_report.json` with the source images.
The fit is approximate. The videos, hardware logs and working files stay local.
For the simulated water surface at the recorded timing, use the [MPM pour](pour/README.md).
Earlier recordings and the release archive use the identifier `pipette`. The downloader accepts that spelling for B13.

## Fingertip contact

The [scene code](tactile/scene.py) uses MuJoCo and the external Sharpa Wave hand.
Follow the [sensor setup](../../Rendering/tactile/README.md) and set `SW_PY`, `SW_SHARPA_WAVE` and `SW_OUT`.
Run from the repository root.

```sh
source Rendering/tactile/env.sh
"$PY" -B tasks/tactile.py pipette_first_stop pipette_second_stop
```

Inspect `summary.json`, `tacmap.npz` and the clip in `$SW_OUT/B13/tactile/out/<scene>/`.
Compare the two travel limits with the recorded fingertip force. The sensor model estimates contact from the simulation.
The [archived summaries](tactile/out/) document earlier runs.
