# Paper box folding

[Demo 05 · Original render](render.mp4) · [Full replay](video.mp4) · [Run review](../../README.md#task-directory)

Fold a paper box. The task ID is `box`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py box --setup
python3 -B tasks/run.py box --check
python3 -B tasks/run.py box
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/box/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.

## Measure the lid angle

After the replay, run the [angle calculation](lid_angle.py) with the recording
environment to reproduce the plot in the [agent demo](../../../README.md#quick-start-with-agent).

```sh
"$SW_OUT/envs/recording/bin/python" -B tasks/daily_life/box/lid_angle.py \
  "$SW_OUT/replays/box/replay" > "$SW_OUT/box-angle.csv"
```

The script averages triangle normals by area for the lid and base at each
recorded pose. The opening angle is 180° for a flat blank and 0° when
the lid lies parallel to the base with its inner face down. It first
drops below 10° at zero-based frame 522 (17.40 s) and stays below that
threshold to the end. This is a geometric measurement. It does not test
whether the lid has latched.
