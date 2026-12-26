# Push a T-shaped block

[Demo 16 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

Compare centred and off-centre pushes of a T-shaped block. The task ID is `push_t`.

## Reproduce

Use Python 3.12 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py push_t --setup
python3 -B tasks/run.py push_t --check
python3 -B tasks/run.py push_t
```

The [touch profile](../../../TACTILE.md) installs MuJoCo 4.0.1 and checks the
pinned Wave hand model. Add `--prepare` for the independent registration and
press tests. The full run records the task and compares every sensor array.

Read `receipt.json` and `logs/` in the printed run directory.

## Fingertip contact

The [scene code](tactile/scene.py) runs [push_t_centred](../../../TACTILE.md#push_t_centred), [push_t_off_centre](../../../TACTILE.md#push_t_off_centre).
Compare translation and rotation under the centred and offset pushes.
Inspect `push_t/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.
