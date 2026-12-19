# Falling objects

Identify which occluded object fell last. The task ID is `clutter`.

## Audio

The [FEM workflow](../AUDIO.md#clutter) uses `gen_clutter.py` and the six accident order configurations.
Build `cs_run`, select the required devices as described in the audio guide and set `SW_OUT` outside the repository.
From the repository root, use the following commands.

```sh
source String_World/extensions_env.sh
export SW_FEM_OUTPUT="$SW_OUT/clutter/fem"
bash tasks/clutter/run_set.sh
```

To generate only the inputs on CPU, put `--prepare` after `run_set.sh`.
New configurations and meshes go under `$SW_OUT/clutter/inputs/`.
Inspect the simulation under `$SW_FEM_OUTPUT` and generated media under `$SW_AUDIO_OUT/clutter/`.
Check time order against the impact labels in each camera view. The committed `out` folders contain historical results.
Synthetic sound alone does not demonstrate human localization accuracy.
