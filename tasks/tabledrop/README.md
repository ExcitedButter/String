# Ball drop beyond the table

Localize a ball after it rolls off the far edge of a table. The task ID is `tabledrop`.

## Audio

The [FEM workflow](../AUDIO.md#tabledrop) uses `gen_drop.py` and the left, right and back configurations.
Build `cs_run`, select the required devices as described in the audio guide and set `SW_OUT` outside the repository.
From the repository root, use the following commands.

```sh
source String_World/extensions_env.sh
export SW_FEM_OUTPUT="$SW_OUT/tabledrop/fem"
bash tasks/tabledrop/run_set.sh 0
```

Inspect the simulation under `$SW_FEM_OUTPUT` and generated media under `$SW_AUDIO_OUT/tabledrop/`.
Compare bounce times, visibility and the hidden ramp direction with the generated labels. The committed `out` folders contain historical results.
Synthetic sound alone does not demonstrate human localization accuracy.
