# Rope manipulation

[Demo 01 · Original render](render.mp4) · [Full replay](video.mp4) · [Run review](../../README.md#task-directory)

Knot a rope or inspect contact during a twirl. The task ID is `rope`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py rope --setup
python3 -B tasks/run.py rope --check
python3 -B tasks/run.py rope
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/rope/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.

## Fingertip contact

Add `--variant tactile` to setup, check and run. This is an independent
MuJoCo 4.0.1 contact experiment with a Wave hand.

The [scene code](tactile/scene.py) runs [rope_twirl](../../TACTILE.md#rope_twirl).
Check the grip forces during twirling.
Inspect `rope/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.

Use the [pinned touch environment](../../TACTILE.md#results) for the exact comparison.
