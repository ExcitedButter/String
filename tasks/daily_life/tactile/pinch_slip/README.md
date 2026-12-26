# Pinch and slip

[Demo 14 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

Inspect slip during a thumb and index finger pinch. The task ID is `pinch_slip`.

## Reproduce

Use Python 3.12 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py pinch_slip --setup
python3 -B tasks/run.py pinch_slip --check
python3 -B tasks/run.py pinch_slip
```

The [touch profile](../../../TACTILE.md) installs MuJoCo 4.0.1 and checks the
pinned Wave hand model. Add `--prepare` for the independent registration and
press tests. The full run records the task and compares every sensor array.

Read `receipt.json` and `logs/` in the printed run directory.

## Fingertip contact

The [scene code](tactile/scene.py) runs [pinch_slip](../../../TACTILE.md#pinch_slip).
Compare plate height against the grip force as the plate slips.
Inspect `pinch_slip/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.

Use the [pinned touch environment](../../../TACTILE.md#results) for the exact comparison.
