# Real-time requirements

See [the six measured configurations](../../../README.md#real-time-requirements).
All runs used one NVIDIA H100 80 GB. The first four rows report one
trajectory each. The last two pool three complete runs per scene with
[dedicated CUDA models](../../harness/realtime/README.md). These measurements test
physics throughput at reduced resolution. They do not establish maximum
particle counts, task success or fidelity to the full-resolution scenes.

## Timing

Each complete 30 Hz frame has a budget of 1/30 second. Mean time and late
frame count cover the same frames. A frame is late if it exceeds that budget.
Timing excludes setup, file output, rendering and audio.

- **MPM** uses synchronized wall time on the 30 Hz motion clock. The first
  frame advances the simulation and warms up the GPU. Timing covers the
  rest of each trajectory.
- **Harp** uses recorded FEM step times through each 1/30-second boundary.
  The run covers 22.54 s with a partial final frame omitted.
- **Card shuffle and paper plane** use synchronized wall time, including
  graph launches and all integration, contact and coupling steps from
  time zero. The card run has 217 complete frames plus a final 26.67 ms
  interval. We check that interval separately against its shorter budget.
  The plane run has 72 complete frames. No trajectory frames are replayed.

## Settings

The experimental MPM runs use Warp 1.16, CUDA graphs, active grid tiles and
time steps adjusted for the grid. Sample counts below are per cell axis.
Harp uses stock FEM with a coarser string mesh.

- **Bread tear** uses two samples and 198 substeps per frame in the two-hand
  tear task. The damage model uses the reference softening length.
  The knife-cutting clip in the overview is a separate scene.
- **Water pour** uses two samples, 8.5 mm cells and about 236 substeps per frame.
- **Snowball** uses two samples and 114 substeps per frame. The driver
  skips hand spheres outside each grid node’s reach over the next frame.
  The substep lasts 292.4 µs, compared with 195.4 µs at the default
  time step for the same 48³ grid.
- **Harp** retains all 47 strings. Each string uses one segment for every
  12 original segments, rounded up, with at least four nodes per string.
  The outer step is 2 ms. Audio capture is off.
- **Card shuffle** uses 54 elastic strips with eight nodes apiece, two
  prescribed columns, moving finger contacts and three substeps per 2 ms.
- **Paper plane** couples the folded sheet's rigid motion and two bending
  modes to 875,000 air cells at 40 mm spacing. The air solver uses a
  lattice Boltzmann grid, so there is no separate particle count.

## Stock solver comparison

With the original executables, reducing resolution alone left every frame
late in the first 0.4 s. FEM averaged 877.02 ms per frame on its fastest
card mesh (10 vertices per card out of 6, 9, 10, 15 and 21 tested).
AERO averaged 2,121.78 ms with 62.5 mm cells, up to 3,666 particles and
a 1/600 s step. The 31.25 mm runs also missed every deadline.

The [native benchmark](benchmark.py) keeps the original grids and clocks.
See [native timings](TIMING.md) for those runs. The reduced models change
the equations and discretization. Their timings apply only to the listed
configurations.
