# Cell culture · simulated pipette transfer

[Demo 06 · Original render](render.mp4) · [Full replay](video.mp4) · [Run review](../../README.md#task-directory)

Inspect the pipette transfer, pour, tactile stops and replay evidence. The task ID is `cell_culture`. The original replay archive uses the case name `pipette`.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py cell_culture --setup
python3 -B tasks/run.py cell_culture --check
python3 -B tasks/run.py cell_culture
```

The `recording` profile downloads the checksummed payload into
`$SW_OUT/replays/cell_culture/replay/`. `frames.json` must report 900 frames,
30 Hz and zero dynamics steps. The reader checks every recorded surface and
pose. See the [frame map](replay/frames.json) and [Events and Schemas](experience/README.md).
This measures playback integrity. A physical trial requires a separate experiment.

Read `receipt.json` and `logs/` in the printed run directory.

## Liquid simulation

Use `--variant pour` on all three commands for the [MPM water task](pour/README.md).
Add `--prepare` for a CPU check of source poses, timing and the aspiration
record. A full run uses CUDA, solves the water over 61–83 s and checks 661
particle frames. The tube, tip and beaker follow recorded motion. Compare
`comparison.json` with the archived volumes.

## Transfer scene

The [transfer folder](transfer/) fits a geometric scene to two locally supplied reference videos.
It uses the image landmarks and nominal shape priors in [config.json](transfer/config.json).
Use a new work directory and clips matching those landmarks. Other cameras require new landmarks.
Install NumPy, SciPy, Pillow, OpenCV, Trimesh and FFmpeg with ffprobe.

```sh
python -B tasks/daily_life/cell_culture/transfer/prepare.py --video1 "$CLIP1" --video2 "$CLIP2" --out "$SW_OUT/cell_culture/fit"
python -B tasks/daily_life/cell_culture/transfer/reconstruct.py --out "$SW_OUT/cell_culture/fit"
```

Compare the contact sheets and projected landmarks in `reconstruction_report.json` with the source images.
The fit is approximate. The videos, hardware logs and working files stay local.
For the simulated water surface at the recorded timing, use the [MPM pour](pour/README.md).
Earlier recordings and the release archive use the identifier `pipette`. The downloader accepts that spelling for cell_culture.

## Fingertip contact

Add `--variant tactile` to setup, check and run. This is an independent
MuJoCo 4.0.1 contact experiment with a Wave hand.

The [scene code](tactile/scene.py) runs [pipette_first_stop](../../TACTILE.md#pipette_first_stop), [pipette_second_stop](../../TACTILE.md#pipette_second_stop).
Compare the two travel stops with the recorded fingertip forces.
Inspect `cell_culture/tactile/out/<scene>/summary.json`, `states.npz` and `tacmap.npz`.
Use `comparison.json` for differences against the [archived measurements](tactile/out/).
`--exact` requires identical arrays. These signals depend on the simulated contact model.
