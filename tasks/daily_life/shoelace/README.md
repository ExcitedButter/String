# Shoelace tying

[Demo 02 · Original render](render.mp4) · [Full replay](video.mp4) · [Run review](../../README.md#task-directory)

Tie a shoelace or inspect fingertip contact during a pull. The task ID is `shoelace`.

[Shoelace diagnostics](../../../String_Agent/harness/manipulation/README.md#shoelace) measure crossing order and drift at a marked section. When a loop slides under load, use `neck_band_m` in `lace_threading` to check whether nearby cuts change the passage count.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py shoelace --setup
python3 -B tasks/run.py shoelace --check
python3 -B tasks/run.py shoelace
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/shoelace/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.

## Fingertip contact

Add `--variant tactile` to setup, check and run. This is an independent
MuJoCo 4.0.1 contact experiment with a Wave hand.

The [scene code](tactile/scene.py) runs [lace_pull](../../TACTILE.md#lace_pull).
Inspect the fingertip loads as the lace is pulled.
Inspect `shoelace/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.

Use the [pinned touch environment](../../TACTILE.md#results) for the exact comparison.
