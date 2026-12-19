# Switch press

Press a switch through its click point with a fingertip. The task ID is `button_press`.

## Fingertip contact

The [scene code](tactile/scene.py) uses MuJoCo and the external Sharpa Wave hand.
Follow the [sensor setup](../../Rendering/tactile/README.md) and set `SW_PY`, `SW_SHARPA_WAVE` and `SW_OUT`.
Run from the repository root.

```sh
source Rendering/tactile/env.sh
"$PY" -B tasks/tactile.py button_click
```

Inspect `summary.json`, `tacmap.npz` and the clip in `$SW_OUT/button_press/tactile/out/<scene>/`.
Inspect force before and after the snap-through. The garment task is [button](../button/README.md). The sensor model estimates contact from the simulation.
The [archived summaries](tactile/out/) document earlier runs.
