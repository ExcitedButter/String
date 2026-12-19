# Shake a box

Tell a loose object from a fixed one by shaking the box. The task ID is `shakebox`.

## Audio

The fixed and loose conditions share one box mesh, trajectory, pose record
and part mesh in [assets](assets/). The fixed parts have their own prescribed motions.

The [FEM workflow](../AUDIO.md#shakebox) uses `gen_shake.py` and the fixed and loose configurations.
Build `cs_run`, select the required devices as described in the audio guide and set `SW_OUT` outside the repository.
From the repository root, use the following commands.

```sh
source String_World/extensions_env.sh
export SW_FEM_OUTPUT="$SW_OUT/shakebox/fem"
bash tasks/shakebox/make_pair.sh shake 0
```

New configurations and meshes go under `$SW_OUT/shakebox/inputs/`.
Inspect the simulation under `$SW_FEM_OUTPUT` and generated media under `$SW_AUDIO_OUT/shakebox/`.
Compare contact impulses against the sound events for both controls. The committed `out` folders contain historical results.
Synthetic sound alone does not demonstrate human localization accuracy.
