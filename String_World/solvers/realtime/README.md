# Real-time requirements

See [the six measured configurations](../../../README.md#real-time-requirements).
Each row describes one run on an NVIDIA H100 80 GB. These measurements test
physics throughput at reduced resolution. They do not establish maximum
particle counts, task success or fidelity to the full-resolution scenes.

## Timing

Each complete 30 Hz frame has a budget of 1/30 second. Mean time and late
frame count cover the same frames. A frame is late if it exceeds that budget.
Timing excludes setup, file output, rendering and audio.

- **MPM** uses synchronized wall time on the 30 Hz motion clock. The first
  frame advances the simulation and warms up the GPU. Timing covers the
  rest of each trajectory.
- **FEM and AERO** use recorded solver step times. Each frame includes the
  steps through the next 1/30-second boundary. The harp run covers 22.54 s,
  with a partial final frame omitted. Card shuffle and paper plane each
  cover the first 0.4 s. Both exceeded the budget in this short test.

## Settings

The experimental MPM runs use Warp 1.16, CUDA graphs, active grid tiles and
time steps adjusted for the grid. Sample counts below are per cell axis.
The mesh runs use the stock FEM and AERO executables with coarser inputs.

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
- **Card shuffle** retains all 54 cards and both held columns. Each card
  has a 2 × 5 mesh. The solver step is 2 ms. We tested 6, 9, 10, 15 and
  21 vertices per card. The 10-vertex run had the lowest mean step cost
  per 30 Hz frame. All five runs missed every deadline.
- **Paper plane** keeps the shell and air coupled. The finest air cells are
  62.5 mm wide with one particle per seeded cell. The step is 1/600 s.
  The run peaked at 3,666 air particles. Both this grid and the 31.25 mm
  grid missed every deadline.

The [native benchmark](benchmark.py) keeps the original grids and clocks.
It does not include the experimental drivers used for the reduced settings.
See [native timings](TIMING.md) for the standard task measurements.
