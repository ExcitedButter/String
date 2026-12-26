# T-shirt folding

[Demo 03 · Original render](render.mp4) · [Full replay](video.mp4) · [Run review](../../README.md#task-directory)

Fold a T-shirt. The task ID is `cloth`.

[Folding and dressing methods](../../../String_Agent/harness/manipulation/README.md#folding) cover material tracking and protected garment edits.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py cloth --setup
python3 -B tasks/run.py cloth --check
python3 -B tasks/run.py cloth
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/cloth/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.
