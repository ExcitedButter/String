# Falling objects

[Demo 35 · Archived simulation](video.mp4) · [Run review](../../README.md#task-directory)

Identify which occluded object fell last. The task ID is `clutter`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py clutter --setup
python3 -B tasks/run.py clutter --check
python3 -B tasks/run.py clutter
```

The [stock FEM solver](../../BIMANUAL.md#building-the-solver) runs six event orders.
Add `--prepare` to all three commands for CPU-only input generation.
Inspect `clutter/inputs/`, `fem/` and `clutter/out/` under the run directory.
Check the order and latest location in `labels.json` alongside the six stereo WAVs.
Use the [audio checks](../../AUDIO.md#check-recorded-or-newly-generated-sound)
with `--task clutter --run "$RUN" --strict --require-events --require-identical`
to compare baseline recordings. The optional `--phys` model also reports
`contact_ms` for each impact. Baseline events omit that field.

Read `receipt.json` and `logs/` in the printed run directory.

## Inputs and interpretation

The [FEM workflow](../../AUDIO.md#task-index) uses `gen_clutter.py` and the six accident order configurations.

The committed `out/` folders retain historical measurements.
The generated signal is synthetic. Human perception requires a listening experiment.
