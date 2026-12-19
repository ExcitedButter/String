# Ball drop toward the robot

Localize a ball that falls toward the robot, out of view. The task ID is `selfdrop`.

## Audio

The [FEM workflow](../AUDIO.md#selfdrop) uses `gen_drop.py` and the left, right and under configurations.
All nine cases share the same ball, gripper trajectory and table in [assets](assets/).
The ramp and case configuration retain the direction and seed.
Build `cs_run`, select the required devices as described in the audio guide and set `SW_OUT` outside the repository.
From the repository root, use the following commands.

```sh
source String_World/extensions_env.sh
export SW_FEM_OUTPUT="$SW_OUT/selfdrop/fem"
bash tasks/selfdrop/run_set.sh 0
```

To generate only the inputs on CPU, put `--prepare` after `run_set.sh`.
New configurations and meshes go under `$SW_OUT/selfdrop/inputs/`.
Inspect the simulation under `$SW_FEM_OUTPUT` and generated media under `$SW_AUDIO_OUT/selfdrop/`.
Check which bounce leaves the head camera view and compare its direction with the labels. The committed `out` folders contain historical results.
Synthetic sound alone does not demonstrate human localization accuracy.
