# Push a T-shaped block

Compare centred and off-centre pushes of a T-shaped block. The task ID is `push_t`.

## Fingertip contact

The [scene code](tactile/scene.py) uses MuJoCo and the external Sharpa Wave hand.
Follow the [sensor setup](../../Rendering/tactile/README.md) and set `SW_PY`, `SW_SHARPA_WAVE` and `SW_OUT`.
Run from the repository root.

```sh
source Rendering/tactile/env.sh
"$PY" -B tasks/tactile.py push_t_centred push_t_off_centre
```

Inspect `summary.json`, `tacmap.npz` and the clip in `$SW_OUT/push_t/tactile/out/<scene>/`.
Compare the block’s translation and rotation across the two pushes. The sensor model estimates contact from the simulation.
The [archived summaries](tactile/out/) document earlier runs.
