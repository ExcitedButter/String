# Ball drop toward the robot

[Demo 33 · Archived simulation](video.mp4) · [Run review](../../README.md#task-directory)

Localize a ball that falls toward the robot, out of view. The task ID is `selfdrop`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py selfdrop --setup
python3 -B tasks/run.py selfdrop --check
python3 -B tasks/run.py selfdrop
```

The [stock FEM solver](../../BIMANUAL.md#building-the-solver) runs left, right and under, each with three seeds.
Add `--prepare` to all three commands for CPU-only input generation.
Inspect `selfdrop/inputs/`, `fem/` and `selfdrop/out/` under the run directory.
Read `labels.json` for the bounce direction and timing, then compare all nine stereo WAVs.

Read `receipt.json` and `logs/` in the printed run directory.

## Inputs and interpretation

The [FEM workflow](../../AUDIO.md#task-index) uses `gen_drop.py` and the left, right and under configurations.
All nine cases share the same ball, gripper trajectory and table in [assets](assets/).
The ramp and case configuration retain the direction and seed.

The committed `out/` folders retain historical measurements.
The generated signal is synthetic. Human perception requires a listening experiment.
