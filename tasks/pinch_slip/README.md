# Pinch and slip

Inspect slip during a thumb and index finger pinch. The task ID is `pinch_slip`.

## Fingertip contact

The [scene code](tactile/scene.py) uses MuJoCo and the external Sharpa Wave hand.
Follow the [sensor setup](../../Rendering/tactile/README.md) and set `SW_PY`, `SW_SHARPA_WAVE` and `SW_OUT`.
Run from the repository root.

```sh
source Rendering/tactile/env.sh
"$PY" -B tasks/tactile.py pinch_slip
```

Inspect `summary.json`, `tacmap.npz` and the clip in `$SW_OUT/pinch_slip/tactile/out/<scene>/`.
Compare tangential force, slip and the change in pad deformation. The sensor model estimates contact from the simulation.
The [archived summaries](tactile/out/) document earlier runs.
