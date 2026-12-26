# Switch press

[Demo 13 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

Press a switch through its click point with a fingertip. The task ID is `button_press`.

## Reproduce

Use Python 3.12 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py button_press --setup
python3 -B tasks/run.py button_press --check
python3 -B tasks/run.py button_press
```

The [touch profile](../../../TACTILE.md) installs MuJoCo 4.0.1 and checks the
pinned Wave hand model. Add `--prepare` for the independent registration and
press tests. The full run records the task and compares every sensor array.

Read `receipt.json` and `logs/` in the printed run directory.

## Fingertip contact

The [scene code](tactile/scene.py) runs [button_click](../../../TACTILE.md#button_click).
Check the click, peak normal force and contact timing.
Inspect `button_press/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.
