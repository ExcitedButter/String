# Ball drop beyond the table

[Demo 34 · Archived simulation](video.mp4) · [Run review](../../README.md#task-directory)

Localize a ball after it rolls off the far edge of a table. The task ID is `tabledrop`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py tabledrop --setup
python3 -B tasks/run.py tabledrop --check
python3 -B tasks/run.py tabledrop
```

The [stock FEM solver](../../BIMANUAL.md#building-the-solver) runs left, right and back, each with three seeds.
Add `--prepare` to all three commands for CPU-only input generation.
Inspect `tabledrop/inputs/`, `fem/` and `tabledrop/out/` under the run directory.
Check all nine bounce directions and arrival times in `labels.json` alongside the WAVs.

Read `receipt.json` and `logs/` in the printed run directory.

## Inputs and interpretation

The [FEM workflow](../../AUDIO.md#task-index) uses `gen_drop.py` and the left, right and back configurations.
All nine ball trials share the ball, gripper trajectory and table in [assets](assets/).
The four block drop trials share one paddle trajectory. The four slide trials
use an initial velocity. Both sets use the same block mesh.

The committed `out/` folders retain historical measurements.
The generated signal is synthetic. Human perception requires a listening experiment.
