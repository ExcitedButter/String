# Shake a box

[Demo 36 · Archived simulation](video.mp4) · [Run review](../../README.md#task-directory)

Tell a loose object from a fixed one by shaking the box. The task ID is `shakebox`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py shakebox --setup
python3 -B tasks/run.py shakebox --check
python3 -B tasks/run.py shakebox
```

The [stock FEM solver](../../BIMANUAL.md#building-the-solver) runs matched loose and fixed controls.
Add `--prepare` to all three commands for CPU-only input generation.
Inspect `shakebox/inputs/`, `fem/` and `shakebox/out/` under the run directory.
Compare both `*_sound.json` event counts and WAV levels using the shared gain.

Read `receipt.json` and `logs/` in the printed run directory.

## Inputs and interpretation

The fixed and loose conditions share one box mesh, trajectory, pose record
and part mesh in [assets](assets/). The fixed parts have their own prescribed motions.

The [FEM workflow](../../AUDIO.md#task-index) uses `gen_shake.py` and the fixed and loose configurations.

The committed `out/` folders retain historical measurements.
The generated signal is synthetic. Human perception requires a listening experiment.
