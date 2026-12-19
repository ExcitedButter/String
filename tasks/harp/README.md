# Harp

Pluck a harp string and inspect sound, vibration and tactile signals. The task ID is `harp`.

## Audio

The [FEM workflow](../AUDIO.md#harp_pluck) uses `make_pluck.py` and the 47 note configurations in `configs/`.
Build `cs_run`, select the required devices as described in the audio guide and set `SW_OUT` outside the repository.
From the repository root, use the following commands.

```sh
source String_World/extensions_env.sh
export SW_FEM_OUTPUT="$SW_OUT/harp/fem"
bash tasks/harp/run_pluck.sh A4 0
```

Inspect the simulation under `$SW_FEM_OUTPUT` and generated media under `$SW_AUDIO_OUT/harp/`.
Compare the simulated note and the requested pitch. Inspect the generated audio and the string vibration trace. The committed `out` folders contain historical results.
Synthetic sound alone does not demonstrate human localization accuracy.

## Tactile variants

Follow [harp sensing](tactile/README.md) for a saved run and [string probes](tactile/probes/README.md)
for the seven configurations. The [console](console/) presents the recorded results.
