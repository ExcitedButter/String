# Winged screw cap

[Demo 17 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

Compare tightening and loosening a winged cap by touch. The task ID is `screw_cap`.

## Reproduce

Use Python 3.12 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py screw_cap --setup
python3 -B tasks/run.py screw_cap --check
python3 -B tasks/run.py screw_cap
```

The [touch profile](../../../TACTILE.md) installs MuJoCo 4.0.1 and checks the
pinned Wave hand model. Add `--prepare` for the independent registration and
press tests. The full run records the task and compares every sensor array.

Read `receipt.json` and `logs/` in the printed run directory.

## Fingertip contact

The [scene code](tactile/scene.py) runs [cap_unscrew](../../../TACTILE.md#cap_unscrew), [cap_tighten](../../../TACTILE.md#cap_tighten).
Compare cap rotation and tangential load during unscrewing and tightening.
Inspect `screw_cap/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.
