# Winged screw cap

Compare tightening and loosening a winged cap by touch. The task ID is `screw_cap`.

## Fingertip contact

The [scene code](tactile/scene.py) uses MuJoCo and the external Sharpa Wave hand.
Follow the [sensor setup](../../Rendering/tactile/README.md) and set `SW_PY`, `SW_SHARPA_WAVE` and `SW_OUT`.
Run from the repository root.

```sh
source Rendering/tactile/env.sh
"$PY" -B tasks/tactile.py cap_unscrew cap_tighten
```

Inspect `summary.json`, `tacmap.npz` and the clip in `$SW_OUT/screw_cap/tactile/out/<scene>/`.
Check cap angle and fingertip loading in both directions. The sensor model estimates contact from the simulation.
The [archived summaries](tactile/out/) document earlier runs.
